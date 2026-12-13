"""Prove and fold counted loops in scheduled R3 objects."""

import re

_DECREMENT = re.compile(r'(r\d+) = \1 \+ -1')
_BACK_EDGE = re.compile(r'if \((r\d+) != 0\) goto @(\d+)')
_TARGET = re.compile(r'@(\d+)')
# Only compare registers or immediates, never a saved condition code.
_BRANCH = re.compile(
    r'(?:(?:if|ifs|iff) \((?:--)?r\d+ (?:u)?(?:==|!=|>=|<=|<|>) '
    r'(?:r\d+|-?\d+)\) )?goto @(\d+)')
_WRITER = re.compile(r'r\d+ = r\d+ [+-] (?:r\d+|-?[1-9]\d*)')


# The R3 C calling convention does not preserve PSR on return. Ordinary
# epilogues can discard the counter flags, but callees and inline asm
# are opaque. Only follow decoded instructions with known semantics.
_RETURN = re.compile(r'rts|\{pc, r\d+(?:-r4)?\} = \[sp\+\+\]')
_PASS = re.compile(
    r'sp \+= -?\d+|\{(?:rets, )?r\d+(?:-r4)?\} = \[sp\+\+\]'
    r'|(?:b|h)?\[\+\+r\d+=(?:r\d+|-?\d+)\] = r\d+'
    r'|r\d+ = (?:-?\d+|0x[0-9a-fA-F]+) - r\d+'
    r'|r\d+ \*= r\d+|r\d+ = r\d+ \* -?\d+')


# A leaf with only direct register tests and no PSR readers needs no
# path-sensitive proof. Reject indirect transfers and unfamiliar opcodes.
_LEAF = re.compile(
    r'\[--sp\] = \{r\d+(?:-r4)?\}'
    r'|(?:if|ifs|iff) \(r\d+ u?(?:==|!=|>=|<=|<|>) (?:r\d+|-?\d+)\) \{'
    r'|if \(\(r\d+ & (?:0x[0-9A-Fa-f]+|\d+|r\d+)\) (?:==|!=) 0\) (?:\{|goto @\d+)')


def flag_independent(body, classify):
    return all(not reloc and (classify(op) or _PASS.fullmatch(op)
               or _BRANCH.fullmatch(op) or _RETURN.fullmatch(op) or _LEAF.fullmatch(op))
               for _, op, reloc, _ in body)


def flags_dead(seq, first, omitted, classify):
    """All reachable paths must overwrite NZCV before any possible read.

    A visited cycle with no read is safe. Follow both fall-through and the
    target of each register comparison. Stop on calls, condition
    blocks, unknown instructions and relocations. Never count a decrement
    that could itself disappear as a replacement flag writer.
    """
    section = seq[first][0]
    pending = [first]
    seen = set()
    while pending:
        i = pending.pop()
        if i in seen:
            continue
        seen.add(i)
        if not 0 <= i < len(seq):
            return False
        block, op, reloc, paired = seq[i]
        if block != section or reloc is not None:
            return False
        if _RETURN.fullmatch(op):
            continue
        if i not in omitted and (_WRITER.fullmatch(op) or classify(op) == 'minmax'):
            continue
        m = _BRANCH.fullmatch(op)
        if m:
            pending.append(int(m[1]))
            if op.startswith('goto '):
                continue
        elif not (classify(op) or _PASS.fullmatch(op)):
            return False
        pending.append(i + 1)
    return True


def find_loops(seq, positions, src, classify):
    """Use decoded register numbers and reject any alternate entry."""
    assert len(seq) == len(positions)
    targets = set()
    for _, op, reloc, _ in seq:
        targets.update(int(i) for i in _TARGET.findall(op))
        if isinstance(reloc, tuple):
            targets.update(reloc)
    lines = src.splitlines()
    excluded = set()
    depth = 0
    inline = False
    for lineno, line in enumerate(lines):
        stripped = line.strip()
        if stripped == ';APP':
            inline = True
        code = stripped.split(';')[0].strip()
        if code.endswith('{') and code.startswith(('if', 'rep')):
            depth += 1
        if inline or depth:
            excluded.add(lineno)
        if code == '}' and depth:
            depth -= 1
        if stripped == ';NO_APP':
            inline = False
    candidates = {}
    for j, (section, op, reloc, paired) in enumerate(seq):
        edge = _BACK_EDGE.fullmatch(op)
        if (not edge or int(edge[2]) >= j or reloc is not None or paired
                or positions[j][0] in excluded):
            continue
        r = edge[1]
        for i in range(j - 1, int(edge[2]) - 1, -1):
            sec, text, rel, pair = seq[i]
            if sec != section or i + 1 in targets or rel is not None or not classify(text):
                break
            if r not in re.findall(r'\br\d+\b', text):
                continue
            if text == f'{r} = {r} + -1':
                # If the decrement starts a packet, leave the memory half
                # alone. We already excluded any use of the counter there.
                # No labels, assembler directives, inline asm markers or
                # conditional boundaries between counter and branch.
                start, stop = positions[i][0], positions[j][0]
                if start not in excluded and stop - start == j - i and all(
                        not line.lstrip().startswith(('.', ';'))
                        for line in lines[start:stop]):
                    candidates[i] = j
            break
    kept = {}
    independent = {}
    for i, j in candidates.items():
        section = seq[i][0]
        if not flags_dead(seq, i + 1, candidates, classify):
            if section not in independent:
                body = [op for op in seq if op[0] == section]
                independent[section] = flag_independent(body, classify)
            if not independent[section]:
                continue
        kept[i] = j
    return kept


def fold(src, positions, changes):
    lines = src.splitlines(keepends=True)
    for i, j in changes.items():
        start, end = positions[i][0], positions[j][0]
        lines[start] = ''
        assert 'if (r' in lines[end]
        lines[end] = lines[end].replace('if (r', 'if (--r', 1)
    return ''.join(lines)


def verify(before, after, changes):
    """Compare every decoded operation, pairing bit, relocation and edge."""
    def adjust(t):
        assert not any(i < t <= j for i, j in changes.items())
        return t - sum(i < t for i in changes)

    branches = set(changes.values())
    assert len(branches) == len(changes)
    assert len(before) - len(after) == len(changes)
    expected = []
    for i, (section, op, reloc, pair) in enumerate(before):
        if i in changes:
            dec = _DECREMENT.fullmatch(op)
            edge = _BACK_EDGE.fullmatch(before[changes[i]][1])
            assert dec and edge and dec[1] == edge[1]
            if pair:
                assert not before[i + 1][3] and '[' in before[i + 1][1]
            assert not i or not before[i - 1][3]
            continue
        if i in branches:
            op = op.replace('if (r', 'if (--r', 1)
        op = _TARGET.sub(lambda m: '@' + str(adjust(int(m[1]))), op)
        if isinstance(reloc, tuple):
            reloc = tuple(adjust(t) for t in reloc)
        expected.append((section, op, reloc, pair))
    assert expected == after
