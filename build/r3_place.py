"""Arrange basic blocks so that the common path falls through.

A taken branch costs an R3 about 8 cycles and an unconditional jump about 11,
while a branch that is not taken costs one. The compiler has to guess which
way its branches go. r3_place.json holds, for the functions where it matters,
an order of blocks chosen from the instruction counts of whole voices.

Moving or copying a block can remove a jump. Follow both versions from the
entry to check that every path still runs the same instructions with the
same operands. Ignore a hint if the shape of the function has changed.
"""
import hashlib
import json
import re
from pathlib import Path

from r3_order import BRANCH, function, read

HINTS = Path(__file__).with_suffix('.json')
SYMBOL = re.compile(r'[A-Za-z_][.$\w]*')
HERE = re.compile(r'(?<![.$\w])\.(?![.$\w])')
OPPOSITE = {'==': '!=', '!=': '==', '<': '>=', '>=': '<', '>': '<=', '<=': '>'}
# Comparisons of floats: the u forms are also true when an operand is NaN.
FLOAT = {'==': 'u!=', 'u!=': '==', '<': 'u>=', 'u>=': '<', '>': 'u<=',
         'u<=': '>', '>=': 'u<', 'u<': '>=', '<=': 'u>', 'u>': '<='}


def invert(text):
    """The condition of a branch with the opposite sense, or None."""
    m = re.fullmatch(r'(if|iff|ifs) \((.*) (u?[<>=!]=?) (\S+)\) goto (\S+)',
                     text)
    if not m or m[2].startswith('--'):
        return None
    other = (FLOAT if m[1] == 'iff' else OPPOSITE).get(m[3])
    return other and f'{m[1]} ({m[2]} {other} {m[4]})'


class Block:
    """Labels and lines, then what ends the block.

    kind is 'branch' (to target, else next), 'jump' (to target), 'next' or
    'end' (a return or a jump out of the function, part of the lines).
    """
    __slots__ = 'labels lines kind text target next shape nodes'.split()


def written(lines, nodes):
    """Lines of these nodes, with the marks around code written by hand."""
    out, hand = [], False
    for n in nodes:
        if bool(n.by_hand) != hand:
            hand = not hand
            out.append('\t;APP' if hand else '\t;NO_APP')
        out += lines[n.lines[0]:n.lines[1]]
    return out + ['\t;NO_APP'] * hand


def blocks(text):
    """Split a function. Returns its blocks, or None to leave it alone."""
    lines, nodes, labels = read(text)
    # Keep indirect jumps, jump tables, hardware loops and code that
    # inspects the processor flags or PC entirely outside this pass.
    if any(n.text.startswith(('rep ', 'tb')) or
           re.search(r'\bgoto r\d+$|\b(?:psr|c)\b|= pc\b', n.text)
           for n in nodes):
        return None
    code = [x for x, n in enumerate(nodes)
            if n.kind not in ('label', 'directive')]
    if len(labels) != sum(n.kind == 'label' for n in nodes):
        return None
    if not code or nodes[0].kind != 'label':
        return None
    end, starts, depth = code[-1] + 1, {0}, 0
    enders = {}
    for x, n in enumerate(nodes[:end]):
        t = n.text
        if n.kind == 'label' and x and (depth or not n.label.startswith('.L')):
            return None
        if n.kind == 'directive' and x:
            return None
        depth += t.endswith(') {')
        branch = BRANCH.fullmatch(t)
        jump = re.fullmatch(r'goto (\S+)', t)
        leave = t == 'rts' or re.fullmatch(r'(\{pc, .*\}|pc) = \[sp\+\+\]', t)
        # Offsets and numeric destinations can point into a moved block
        # even if their spelling is identical after the rewrite.
        if re.search(r'\bcall\b', t) and not re.fullmatch(
                r'call (?:[A-Za-z_][.$\w]*|\[r\d+\])', t):
            return None
        if jump and jump[1] not in labels and not SYMBOL.fullmatch(jump[1]):
            return None
        if branch or jump or leave:
            target = branch[2] if branch else jump[1] if jump else None
            if target in labels:
                if labels[target] >= end:
                    return None
                starts.add(labels[target])
            elif branch:
                return None
            if depth:  # no exits from inside a predicated part
                return None
            enders[x] = ('branch' if branch else 'jump', target) if (
                target in labels) else ('end', None)
            if x + 1 < end:
                starts.add(x + 1)
        elif 'goto' in t:
            return None
        depth -= t == '}'
    if depth or end - 1 not in enders or enders[end - 1][0] == 'branch':
        return None
    # Labels that stand together name one block.
    def group(x):
        while x and nodes[x - 1].kind == 'label':
            x -= 1
        return x
    starts = sorted({group(x) for x in starts})
    number = {x: k for k, x in enumerate(starts)}
    out = []
    for k, x in enumerate(starts):
        stop = starts[k + 1] if k + 1 < len(starts) else end
        b, kind = Block(), enders.get(stop - 1)
        if any(y in enders for y in range(x, stop - 1)):
            return None
        b.nodes = x, stop
        b.kind, target = kind or ('next', None)
        b.target = number[group(labels[target])] if target else None
        b.next = k + 1 if b.kind in ('branch', 'next') else None
        b.text = nodes[stop - 1].text if b.kind in ('branch', 'jump') else ''
        y = x
        while nodes[y].kind == 'label':
            y += 1
        b.labels = [n.label for n in nodes[x:y]]
        b.lines = written(lines, nodes[y:stop - bool(b.text)])
        calls = sum(n.text.startswith('call ') for n in nodes[x:stop])
        tests = sum(n.text.endswith(') {') for n in nodes[x:stop])
        b.shape = (b.kind, b.target, re.sub(r'\br\d+\b', 'r', b.text.split(
            ' goto ')[0]) if b.kind == 'branch' else '', calls, tests)
        out.append(b)
    tail = nodes[end - 1].lines[1]
    return lines[:nodes[0].lines[0]], out, lines[tail:]


def shape(parts):
    """A short name for the control flow, the same after r3_order.py."""
    return hashlib.sha256(repr([b.shape for b in parts]).encode()
                          ).hexdigest()[:12]


def place(head, parts, tail, order, tag):
    """The function's text with its blocks in this order.

    A block may appear more than once: later copies are reached only by
    falling into them. ~k is block k with its test inverted.
    """
    used, placed, pieces = set(), set(), []

    def name(k):
        if parts[k].labels:
            return parts[k].labels[0]
        used.add(k)
        return f'.Lplace{tag}_{k}'

    for x, k in enumerate(order):
        flip, k = k < 0, k if k >= 0 else ~k
        b, end = parts[k], []
        after = order[x + 1] if x + 1 < len(order) else None
        after = after if after is None or after >= 0 else ~after
        if b.kind == 'branch':
            test, to, other = b.text.split(' goto ')[0], b.target, b.next
            if (after == to != other and invert(b.text)) or flip:
                test, to, other = invert(b.text), other, to
                assert test, b.text
            end.append(f'{test} goto {name(to)}')
            if after != other:
                end.append(f'goto {name(other)}')
        elif b.kind in ('jump', 'next'):
            to = b.target if b.kind == 'jump' else b.next
            if after != to:
                end.append(f'goto {name(to)}')
        body = b.lines if k not in placed else [
            line for line in b.lines if not re.match(r'\s*[.\w$]+:', line)]
        pieces.append((k, k not in placed, body, end))
        placed.add(k)
    out = list(head)
    for k, first, lines, end in pieces:
        if first:
            out += [n + ':' for n in parts[k].labels]
            if k in used:
                out.append(f'.Lplace{tag}_{k}:')
        out += lines + ['\t\t' + t for t in end]
    return '\n'.join(out + tail)


def same_paths(old, new):
    """Follow two versions together. True if no path can tell them apart."""
    sides = []
    for text in (old, new):
        _, nodes, labels = read(text)
        sides.append((nodes, labels))

    def skip(side, x):
        """The position after the part of a predicated block that ends at x
        or later: its closing brace, or the else between its parts."""
        nodes, deep = sides[side][0], 0
        while deep or not nodes[x].text.startswith('}'):
            deep += nodes[x].text.endswith(') {') - (nodes[x].text == '}')
            x += 1
        return x

    def settle(side, x):
        """The next thing that is run, past labels, jumps and braces."""
        nodes, labels = sides[side]
        for _ in range(2 * len(nodes) + 1):
            if x >= len(nodes):
                return None
            t = nodes[x].text
            m = re.fullmatch(r'goto (\S+)', t)
            if m and m[1] in labels:
                x = labels[m[1]]
            elif nodes[x].kind == 'label' or t == '}':
                x += 1
            elif t == '} else {':
                x = skip(side, x + 1) + 1
            else:
                return x
        return None

    todo, seen = [(0, 0)], set()
    while todo:
        a, b = todo.pop()
        a, b = settle(0, a), settle(1, b)
        if a is None or b is None:
            return False
        if (a, b) in seen:
            continue
        seen.add((a, b))
        (one, here), (two, there) = sides
        s, t = one[a].text, two[b].text
        m, n = BRANCH.fullmatch(s), BRANCH.fullmatch(t)
        if m or n:
            if not (m and n and m[2] in here and n[2] in there):
                return False
            x, y = (here[m[2]], a + 1), (there[n[2]], b + 1)
            if s.split(' goto ')[0] != t.split(' goto ')[0]:
                if invert(s) != t.split(' goto ')[0]:
                    return False
                y = y[::-1]
            todo += zip(x, y)
        elif s != t or one[a].kind == 'directive':
            return False
        elif s.endswith(') {'):  # run the first part, or go past it
            todo += (a + 1, b + 1), (skip(0, a + 1) + 1, skip(1, b + 1) + 1)
        elif not (s == 'rts' or re.fullmatch(
                r'(goto \S+|(\{pc, .*\}|pc) = \[sp\+\+\])', s)):
            todo.append((a + 1, b + 1))
    return True


def rewrite(text, hints=None):
    """New assembly text and the number of functions rearranged."""
    if hints is None:
        hints = json.loads(HINTS.read_text()) if HINTS.exists() else {}
    count = 0
    assert '.Lplace' not in text
    forbidden, fixed = set(), set()
    for line in text.splitlines():
        code = line.split(';')[0].strip()
        if code.startswith('.size') or code.endswith(':'):
            continue
        # The location counter and arithmetic on an entry address may refer
        # to any byte in a function, including from a separate data section.
        if HERE.search(code):
            return text, 0
        fixed.update(re.findall(r'(?<![.$\w])([A-Za-z_][.$\w]*)\s*[-+]', code))
        fixed.update(re.findall(r'[-+]\s*([A-Za-z_][.$\w]*)', code))
        if not re.search(r'\bgoto \S+$', code):
            forbidden.update(re.findall(r'[.$\w]+', code))

    def one(match):
        nonlocal count
        if match[1] in fixed:
            return match[0]
        known = hints.get(match[1])
        found = known and blocks(match[0])
        if not found:
            return match[0]
        head, parts, tail = found
        order = known.get(shape(parts))
        if not order:
            return match[0]
        # A local address taken as data, or an entry from another function,
        # would make the proof from the entry label insufficient.
        _, _, labels = read(match[0])
        local = set(labels) - {match[1]}
        if local & forbidden:
            return match[0]
        if local.intersection(re.findall(
                r'[.$\w]+', text[:match.start()] + text[match.end():])):
            return match[0]
        assert {k if k >= 0 else ~k for k in order} == set(range(len(parts)))
        assert order[0] in (0, ~0)
        new = place(head, parts, tail, order, count)
        assert same_paths(match[0], new), match[1]
        count += 1
        return new
    return function.sub(one, text), count
