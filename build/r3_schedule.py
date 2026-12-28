"""Local Plaits R3 scheduling experiment for the verified pairfix3 build.

Optimize only whitelisted straight-line arithmetic and memory operations.
Control flow and unknown instructions stop scheduling. Only empty operand
constraints and single recognized math instructions may cross asm markers.
The register allocation pass is for the static R3 ABI, never PIC or interrupt
handlers. It renames only registers in a function's saved register range.
All decisions are checked again before replacing an object. The optimizer
requires Python assertions, verified first-pass assembly and llvm-objdump.
"""
import re
import sys
from bisect import bisect_right
from pathlib import Path
from functools import lru_cache
from collections import deque, Counter, defaultdict
import itertools
from contextvars import ContextVar
import subprocess as sp
reg = 'r(?:1[0-5]|[0-9])'
num = '-?(?:0x[0-9a-fA-F]+|[0-9]+)'
addr = f'(?:b|h)?\\[(?:{reg}|sp)(?:\\+(?:{num}|{reg}(?:<<[0-2])?)|\\+\\+=[124])?\\]'

# A pre-indexed load reads both address operands, writes the base and
# loads from the updated address. It always occupies a whole issue slot.
preload = re.compile(
    rf'({reg}) = (?:b|h)?\[\+\+({reg})=(?:{reg}|{num})\](?: \([us]\))?')

# The wider search and store forwarding are useful in different proportions
# across R3 kernels. Keep the compact search for units where its measured
# dual-output cost was lower or its held path was substantially cheaper.
FORWARDING_UNITS = frozenset({
    'virtual_analog_vcf_engine', 'phase_distortion_engine', 'six_op_engine',
    'algorithms', 'wave_terrain_engine', 'string_machine_engine',
    'virtual_analog_engine', 'additive_engine', 'wavetable_engine',
    'swarm_engine', 'particle_engine', 'voice',
})
_forwarding = ContextVar('forwarding', default=True)


def parse(s):
    return _parse(s, _forwarding.get())


@lru_cache(None)
def _parse(s, forwarding):
    # Treat these integer operations as ordered condition-code writers.
    # None can prove all four flags dead for a counted-loop substitution.
    if forwarding and re.fullmatch(rf'{reg} = (?:sat16\({reg}\) \(s\)|[us](?:min|max)\({reg}, {reg}\)|sextra\({reg}, p:\d+, l:\d+\))|{reg} \*= {reg}', s):
        return 'alu'
    m = preload.fullmatch(s)
    if m and m[1] != m[2]:
        return 'load'
    if re.fullmatch(f'{reg} = _Z[a-zA-Z0-9_]+', s):
        return 'symbol'
    if re.fullmatch(f'{reg} = (?:ftoi|ftof)\\({reg}\\) \\(floor\\)', s):
        return 'fp'
    if re.fullmatch(f'{reg} = f(?:max|min)\\({reg}, {reg}\\)', s):
        return 'minmax'
    if re.fullmatch(f'{reg} = (?:{reg} [|^&] ~{reg}|~{reg}|-{reg})', s):
        return 'alu'
    if re.fullmatch(f'{reg} (?:<<|>>|>>>)= (?:{reg}|{num})', s):
        return 'alu'
    if re.fullmatch(f'{reg} = (?:[iu]tof\\({reg}\\)|fto[iu]\\({reg}\\) \\(trunc\\))', s):
        return 'fp'
    if re.fullmatch(f'{reg} = (?:{reg} (?:>>|>>>|<<) (?:{num}|{reg})|uextra\\({reg}, p:\\d+, l:\\d+\\))', s):
        return 'alu'
    if re.fullmatch(f'{reg} [-+]= {reg} \\* {reg} \\(f\\)', s):
        return 'fp'
    if re.fullmatch(f'{reg} = {reg} / {reg} \\(f\\)', s):
        return 'div'
    if re.fullmatch(f'{reg} = {reg} \\* {reg}', s):
        return 'alu'
    if re.fullmatch(f'{reg} = {reg}\\.[bh]0 \\([su]\\)', s):
        return 'alu'
    if re.fullmatch(f'{reg} = {reg} [-+*] {reg} \\(f\\)', s):
        return 'fp'
    if re.fullmatch(f'{reg} = {addr}(?: \\([us]\\))?', s):
        return 'load'
    if re.fullmatch(f'{addr} = {reg}', s):
        return 'store'
    if re.fullmatch(f'{reg} = (?:{reg}|{num})', s):
        return 'mov'
    if re.fullmatch(f'{reg} (?:= {reg} [-+^&|]|[-+^&|]=) (?:{reg}|{num})', s):
        return 'alu'
    return ''

def packet(lines):
    reads = set()
    writes = {}
    mem = False
    for line in lines:
        op = line.split(';')[0].strip().rstrip('#').strip()
        cat = parse(op)
        if not cat:
            return None
        regs = re.findall('\\br\\d+\\b', op)
        if cat != 'store':
            d = regs[0]
            writes[d] = dict(symbol=1, div=3, fp=3, minmax=3, load=2, alu=1, mov=1)[cat]
            if ' = ' in op:
                regs.pop(0)
        if '++=' in op or '[++' in op:
            writes[regs[0]] = 1
        if cat in ('alu', 'minmax'):
            writes['cc'] = 1
        if cat in ('store', 'load'):
            mem = True
        reads.update(regs)
    if mem:
        writes['mem'] = 1
    return (reads, writes)

def kind(line):
    """Classify candidate packet slots. Require the decoder to confirm all widths."""
    s = line.split(';')[0].strip()
    c = parse(s)
    # R3 prints negative displacements as [r3+-4].
    s = s.replace('+-', '-')
    if c == 'mov':
        m = re.fullmatch('r\\d+ = (0x[0-9a-fA-F]+|\\d+)', s)
        if m and int(m[1], 0):
            v = int(m[1], 0)
            if v <= 4294967295 and v // (v & -v) < 256:
                return 'a'
    if c in ('alu', 'minmax'):
        return 'a'
    if c in ('fp', 'mov', 'alu', 'div'):
        if all((-32768 <= int(x, 0) <= 32767 for x in re.findall('(?<!\\w)' + num, s))):
            return 'a'
    if c in ('load', 'store'):
        if re.search('b\\[r[0-7]\\+0\\]', s) and '(s)' not in s and (not re.search('r(?:[89]|1\\d)', s)):
            return 'b'
        if '[sp' not in s and '(s)' not in s and (not any((int(x) > 7 for x in re.findall('r(\\d+)', s)))):
            m = re.search('([bh]?)\\[r\\d([+-]\\d+|\\+\\+=\\d+)?\\]', s)
            if m:
                scale = {'b': 1, 'h': 2, '': 4}[m[1]]
                v = m[2] or '0'
                if v.startswith('++='):
                    if int(v[3:]) == scale:
                        return 'b'
                elif int(v) % scale == 0 and -16 * scale <= int(v) < 16 * scale:
                    return 'b'
        if '[sp' in s:
            m = re.search('\\[sp(?:\\+(\\d+))?\\]', s)
            limit = 252
        else:
            if any((int(x) > 7 for x in re.findall('r(\\d+)', s))):
                return ''
            m = re.search('\\[r\\d(?:\\+(\\d+)|\\+\\+=4)?\\]', s)
            limit = 60
        if m and (not re.search('[bh]\\[', s)) and ('(u)' not in s):
            offset = int(m.group(1) or '0')
            if offset <= limit and offset % 4 == 0:
                return 'b'
    return ''

def verify(seq, idx, orig):
    """For each register compare all write IDs and each read's reaching definition.

    Each operation has a distinct ID, even repeated instructions. Each packet
    reads the previous register values before committing either side's writes.
    """

    def record(idx):
        last = {}
        ops = {}
        writes = {}
        for p in idx:
            todo = {}
            for i in p:
                (r, w) = seq[i]
                assert todo.keys().isdisjoint(w)
                ops[i] = {k: last.get(k) for k in r}
                for k in w:
                    writes.setdefault(k, []).append(i)
                    todo[k] = i
            last.update(todo)
        return (ops, writes)
    assert sorted((i for p in idx for i in p)) == list(range(len(seq)))
    assert record(idx) == record(orig)

def private_frame(fn):
    """Return the size of a fixed frame whose address never escapes.

    Only admit the R3 prologue, matching frame adjustments and direct
    stack references. In particular, reject sp copied into a register,
    used for indirect addressing or passed as a call argument.
    """
    ops = [line.split(';')[0].strip().rstrip('#').strip()
           for line in fn.splitlines()]
    ops = [op for op in ops if re.search(r'\bsp\b', op)]
    if len(ops) < 4 or not saved.fullmatch(ops[0]):
        return 0
    m = re.fullmatch(r'sp \+= -(\d+)', ops[1])
    if not m:
        return 0
    size = int(m[1])
    if not size or size % 4 or ops[-2] != f'sp += {size}':
        return 0
    if not re.fullmatch(r'\{(?:pc, |rets, )?r\d+-r4\} = \[sp\+\+\]', ops[-1]):
        return 0
    for op in ops[2:-2]:
        if not re.fullmatch(r'(?:r\d+ = \[sp(?:\+\d+)?\]|\[sp(?:\+\d+)?\] = r\d+)', op):
            return 0
    return size


def verify_memory(parts, idx, frame=0):
    """Independently check store ordering from original operation IDs."""
    changed = set()
    for lines in parts:
        changed.update(packet(lines)[1])
    # The R3 DSP units use ordinary data memory. Each packet contains at
    # most one memory operation, in its last slot. Do not assume that two
    # different base registers designate disjoint storage.
    accesses = []
    for packet_ids in idx:
        for i in packet_ids:
            op = parts[i][-1].split(';')[0].strip()
            kind = parse(op)
            if kind in ('load', 'store'):
                slot = re.search(r'(?<![bh])\[(sp|r\d+)(?:\+(-?\d+))?\]', op)
                offset = None
                if slot and slot[1] not in changed:
                    offset = (slot[1], int(slot[2] or 0))
                accesses.append((i, kind, offset))
    for n, (i, a, x) in enumerate(accesses):
        for j, b, y in accesses[:n]:
            if j < i or a == b == 'load':
                continue
            # Allow a register access past a word in a private frame.
            if frame and any(
                    slot and slot[0] == 'sp' and 0 <= slot[1] <= frame - 4
                    and slot[1] % 4 == 0 and '[sp' not in parts[other][-1]
                    for slot, other in ((x, j), (y, i))):
                continue
            assert x is not None and y is not None
            assert x[0] == y[0] and x[1] % 4 == y[1] % 4 == 0 and x != y



def emit(group, parts, result, next_reads=(), frame=0):
    """Try alternate packets and orders within one short straight-line region.

    RAW and WAW dependencies require a previous cycle. WAR can share a packet.
    Allow independent DSP loads to change order. Preserve the order of
    every store against all other accesses except between aligned words
    at different offsets from a common, unchanged base register, or
    between an unexposed frame word and register-based memory.
    """
    forwarding = _forwarding.get()
    width = 50 if forwarding else 26
    load_use, alu_use, fp_use, fp_gap, convert = (
        (98, 4, 39, 11, 14) if forwarding else (65, 6, 5, 5, 10))
    orig = []
    flat = []
    lst = []
    kinds = []
    for (w, lines) in zip(group, parts):
        i = len(flat)
        if len(lines) == 2:
            (a, b) = lines
            a = a.split(';')[0].rstrip()[:-1].rstrip() + '\n'
            pieces = [[a], [b]]
            (x, y) = map(packet, pieces)
            if kind(b) == 'b' and x[1].keys().isdisjoint(y[1]):
                orig.append((i, i + 1))
                flat.extend(pieces)
                lst.extend([x, y])
                kinds.extend(['a', 'b'])
                continue
        orig.append((i,))
        flat.append(lines)
        lst.append(w)
        kinds.append(kind(lines[0]) if len(lines) == 1 else '')
    parts = flat
    group = lst
    n = len(group)

    def write(idx):
        for p in idx:
            if len(p) == 2:
                result.append(parts[p[0]][0].split(';')[0].rstrip() + '  #\n')
            result.extend(parts[p[-1]])
    if n < 2:
        write(orig)
        return 0
    # Disjoint direct word offsets from the same invariant base can
    # move past each other. Separate registers can point at the same
    # location. Each named slot aliases all slots on every other base.
    changed = {k for _, w in group for k in w}
    accesses = {}
    for i, lines in enumerate(parts):
        if 'mem' not in group[i][1]:
            continue
        op = lines[-1].split(';')[0].strip()
        match = re.search(r'(?<![bh])\[(sp|r\d+)(?:\+(-?\d+))?\]', op)
        slot = None
        if match and match[1] not in changed and int(match[2] or 0) % 4 == 0:
            slot = (match[1], int(match[2] or 0))
        accesses[i] = (slot, parse(op))
    slots = {s for s, cat in accesses.values() if s and cat == 'store'}
    # No register can address this function's unexposed local storage.
    # Treat frame slots as independent of indirect memory, while keeping
    # ordering between reads and writes to each individual stack location.
    local = {s for s, _ in accesses.values()
             if s and s[0] == 'sp' and 0 <= s[1] <= frame - 4}
    if any(not s and '[sp' in parts[i][-1] for i, (s, _) in accesses.items()):
        local.clear()
    for i, (slot, cat) in accesses.items():
        r, w = group[i]
        if slot is None and cat == 'store':
            continue
        del w['mem']
        if slot not in local:
            r.add('mem')
        if cat == 'store':
            w[slot] = 1
        if slot not in local:
            r.update(k for k in slots if k not in local and (not slot or slot[0] != k[0]))
        if slot in slots and cat == 'load':
            r.add(slot)
    # No admitted instruction reads flags. An unconditional register add,
    # subtract or floating min/max overwrites all four low flags. Require it
    # to follow every earlier flag writer and preserve all later writers.
    last = None
    for (i, lines) in enumerate(parts):
        if 'cc' not in group[i][1]:
            continue
        text = lines[0].split(';')[0].rstrip().rstrip('#').strip()
        if re.fullmatch(f'{reg} (?:= {reg} [-+]|[-+]=) {reg}', text) or parse(text) == 'minmax':
            last = i
    if last is not None:
        for i in range(last):
            w = group[i][1]
            if 'cc' not in w:
                continue
            key = 'cc' + str(i)
            w[key] = w.pop('cc')
            group[last][0].add(key)
    deps = [0] * n
    war = [0] * n
    prev = {}
    seen = {}
    for pair in orig:
        for i in pair:
            (r, w) = group[i]
            for k in r | w.keys():
                deps[i] |= prev.get(k, 0)
            for k in r:
                seen[k] = seen.get(k, 0) | 1 << i
        for i in pair:
            (r, w) = group[i]
            for k in w:
                war[i] |= seen.pop(k, 0) & ~(1 << i)
                prev[k] = 1 << i

    # Distinguish data from address generation and arithmetic from conversions.
    def classify(i):
        read = group[i][0]
        fp, ld, alu, cvt, addr, ptr, data = (set() for _ in range(7))
        lines = parts[i]
        for line in lines:
            op = line.split(';')[0].strip().rstrip('#').strip()
            cat = parse(op)
            regs = [m[0] for m in regno.finditer(op)]
            if cat in ('load', 'store'):
                mem = op[op.index('['):op.index(']')]
                addr.update(m[0] for m in regno.finditer(mem))
                if '++=' in mem or '[++' in mem:
                    ptr.add(regno.search(mem)[0])
                if cat == 'load':
                    ld.add(regs[0])
                elif regs[-1] not in addr:
                    data.add(regs[-1])
            elif cat in ('fp', 'div', 'minmax'):
                if 'tof(' in op or 'fto' in op or cat == 'minmax':
                    cvt.add(regs[0])
                else:
                    fp.add(regs[0])
            else:
                alu.add(regs[0])
        return read, fp, ld, alu, cvt, addr, ptr, data
    iss = [classify(i) for i in range(n)]
    empty = (set(),) * 8

    def issue(p):
        if len(p) == 1:
            return iss[p[0]]
        return tuple(x | y for x, y in zip(iss[p[0]], iss[p[1]]))

    def cost(last, a, b):
        (_, f, l, o, c, _, ptr, _) = a
        (r, _, _, _, _, addr, _, data) = b
        # Forwarding store data costs less than using the same value as
        # an address. This discount affects ranking only. The dependency
        # graph and reaching-definition checks still use every operand.
        if forwarding:
            r = r - data
        stale = f | l | o | c | ptr
        old = r - stale
        # Relative ranking from earlier FM-1 passes. In particular, leave
        # space before using a new address, including an address loaded
        # indirectly or obtained via a conversion. The weights rank
        # alternatives and do not represent instruction latencies.
        risk = max(
            load_use if l & r else 0,
            alu_use if o & r else 0,
            fp_use if f & r else 0,
            fp_gap if last[1] & old else 0,
            convert if c & r else 0,
            165 if (l | o | c) & addr else 0,
            110 if (last[2] | last[3] | last[4]) & old & addr else 0)
        return 110 + risk

    def tail_cost(prev, last):
        if not next_reads:
            return 0
        return cost(prev, last, (set(next_reads),) + empty[1:]) - 110

    def total(idx):
        last = prev = empty
        t = 0
        for p in idx:
            a = issue(p)
            t += cost(prev, last, a)
            (prev, last) = (last, a)
        return t + tail_cost(prev, last)
    initial = total(orig)
    if initial == 110 * len(orig) and ('a' not in kinds or 'b' not in kinds):
        write(orig)
        return 0
    full = (1 << n) - 1
    pools = [{} for i in range(n + 1)]
    pools[0][0, ()] = (0, [], empty, empty)
    for (level, pool) in enumerate(pools[:-1]):
        for ((state, _), (t, cur, a, prev)) in sorted(pool.items(), key=lambda x: x[1][0])[:width]:
            missing = full ^ state
            first = (missing & -missing).bit_length() - 1
            elig = [i for i in range(first, min(first + 18, n)) if missing >> i & 1 and (not deps[i] & missing)]

            def push(p, b, after):
                key = (after, p)
                q = pools[level + len(p)]
                val = t + cost(prev, a, b)
                if after == full and next_reads:
                    val += tail_cost(a, b)
                if key not in q or q[key][0] > val:
                    q[key] = (val, cur + [p], b, a)
            for i in elig:
                after = state | 1 << i
                if not war[i] & missing:
                    push((i,), iss[i], after)
                if kinds[i] == 'b':
                    for j in elig:
                        if kinds[j] == 'a' and (not (war[i] | war[j]) & (missing ^ 1 << i ^ 1 << j)):
                            push((j, i), issue((j, i)), after | 1 << j)
        pool.clear()
    if not pools[-1]:
        write(orig)
        return 0
    (best, idx, _, _) = min(pools[-1].values(), key=lambda a: a[0])
    if best >= initial or len(idx) > len(orig):
        write(orig)
        return 0
    verify(group, idx, orig)
    verify_memory(parts, idx, frame)
    write(idx)
    return 1

def reorder(src, frame=0):
    result = []
    group = []
    parts = []
    changes = 0

    def flush(next_reads=()):
        nonlocal changes
        changes += emit(group, parts, result, next_reads, frame)
        group.clear()
        parts.clear()
    inside = False
    cond = False
    it = iter(src.splitlines(keepends=True))
    for line in it:
        s = line.split(';')[0].strip()
        if line.strip() == ';APP':
            inside = True
        if s.endswith('{'):
            cond = True
        if inside or cond or (not s):
            flush([m[0] for m in regno.finditer(s)] if s.startswith(('if ', 'iff ', 'ifs ')) else ())
            result.append(line)
            if line.strip() == ';NO_APP':
                inside = False
            if s == '}':
                cond = False
            continue
        lines = [line, next(it)] if s.endswith('#') else [line]
        p = packet(lines)
        if not p:
            flush(re.findall(r'\br[0-9]+\b', s) if s.startswith(('if ', 'ifs ', 'iff ', 'cmp', 'cc = ')) else ())
            result.extend(lines)
        else:
            group.append(p)
            parts.append(lines)
    flush()
    return (''.join(result), changes)

def tables(asm):
    """Pair every table entry with the instruction its source label names."""
    if '.Ljts' not in asm:
        return deque()
    instructions = [line for line, _, _ in positions(asm)]
    labels = {}
    for i, line in enumerate(asm.splitlines()):
        text = line.partition(';')[0].strip()
        if text.endswith(':'):
            labels[text[:-1]] = bisect_right(instructions, i)
    pending = []
    pattern = r'(?ms)^\s*(tbb|tbh) \[r\d+\]\n(\.Ljts\d+):\n(.*?)^\s*\.p2align'
    for kind, base, text in re.findall(pattern, asm):
        directive = 'byte' if kind == 'tbb' else 'short'
        targets = []
        for line in text.strip().splitlines():
            row = line.partition(';')[0].strip().split(None, 1)
            assert len(row) == 2 and row[0] == '.' + directive, (base, line)
            for item in row[1].split(','):
                entry = re.fullmatch(rf'\(([\w.$]+)-{re.escape(base)}\)/2',
                                     item.strip())
                assert entry and entry[1] in labels, (base, item)
                targets.append(labels[entry[1]])
        assert targets, base
        pending.append((kind, tuple(targets)))
    return deque(pending)

def filter_tables(records, asm):
    """Interpret embedded table data from raw bytes and check each destination by instruction index."""
    queue = tables(asm)
    rows = []
    addresses = {}
    jump_tables = {}
    all_rows = iter(records)
    for src in all_rows:
        (section, pc, w, op, reloc, data) = src
        addresses[section, pc] = len(rows)
        rows.append(src[:5])
        if not op.startswith(('tbb ', 'tbh ')):
            continue
        (kind, expected) = queue.popleft()
        assert op.startswith(kind + ' ')
        base = pc + w
        width = 1 if kind == 'tbb' else 2
        size = width * len(expected)
        raw = b''
        while len(raw) < size:
            (sec, addr, _, _, rel, part) = next(all_rows)
            assert sec == section and addr == base + len(raw) and (rel is None)
            raw += part
        assert len(raw) == size + size % 2, (len(raw), size)
        targets = [(section, base + 2 * int.from_bytes(raw[i:i + width], 'little'))
                   for i in range(0, size, width)]
        jump_tables[len(rows) - 1] = (targets, expected)
    assert not queue
    for seq, (targets, expected) in jump_tables.items():
        # An overflowing byte offset can wrap to another valid instruction
        # in both objects. Comparing the two disassemblies alone misses it.
        actual = tuple(addresses.get(target) for target in targets)
        assert actual == expected, ('jump table destinations', seq, expected, actual)
        rows[seq][-1] = actual
    return (rows, addresses)

def decode(tc, obj, source):
    listing = sp.check_output([tc / 'llvm-objdump', '-drz', obj], text=True)
    names = []
    records = []
    addresses = {}
    pending = False
    for line in listing.splitlines():
        if line.startswith('Disassembly of section'):
            names.append(line)
        reloc = re.search('([0-9a-f]+):\\s+(R_PI32V2_.*)', line)
        if reloc:
            assert records[-1][1] == int(reloc[1], 16)
            records[-1][-2] = reloc[2]
            continue
        m = re.match('^\\s*([a-f0-9]+): ((?:[a-f0-9]{2} )+)\\s*(.*)$', line)
        if not m:
            continue
        pc = int(m[1], 16)
        op = m[3].split(' <_')[0].strip()
        size = len(m[2].split())
        assert not pending or (size == 2 and '[' in op and (not op.endswith('#'))), (pc, op)
        pending = op.endswith('#')
        if pending:
            assert size in (2, 4)
        addresses[len(names), pc] = len(records)
        records.append([len(names), pc, size, op, None, bytes.fromhex(m[2])])
    assert not pending and len(records) > 0
    (records, addresses) = filter_tables(records, source)
    seq = []
    for (section, pc, w, op, reloc) in records:
        br = re.search('(goto|call) (-?[0-9]+)$', op)
        if br and (not reloc):
            target = pc + w + int(br[2])
            op = op[:br.start(2)] + '@' + str(addresses[section, target])
        op = re.sub('^(r\\d+) ([-+^&|])= ', '\\1 = \\1 \\2 ', op)
        seq.append((section, op.rstrip('#').strip(), reloc, op.endswith('#')))
    return (names, seq)

def positions(s):
    rows = []
    for (i, line) in enumerate(s.splitlines()):
        a = line.split(';')[0].strip()
        if not a or a.startswith('.') or a.endswith(':') or (a in ('}', '} else {')):
            continue
        rows.append((i, a.rstrip('#').strip(), a.endswith('#')))
    return rows
regno = re.compile('\\br(1[0-5]|[0-9])\\b')
func = re.compile('(?ms)^([_a-zA-Z][.$\\w]*):[^\\n]*\\n.*?^\\s*\\.size\\s+\\1,.*?$')
saved = re.compile('\\[--sp\\] = \\{(?:rets, )?r(\\d+)-r4\\}')

def remap(op, swap):
    if '[--sp]' in op or '[sp++]' in op:
        return op
    return regno.sub(lambda m: 'r' + str(swap.get(int(m[1]), int(m[1]))), op)

def split_order(a, b):
    """A packet reads the old values. Only split if one serial order does too."""
    (x, y) = (packet([a]), packet([b]))
    if x is None or y is None:
        return 0
    if not x[1].keys().isdisjoint(y[1]):
        return 0
    if x[1].keys().isdisjoint(y[0]):
        return 1
    if y[1].keys().isdisjoint(x[0]):
        return 2
    return 0

def choose(fn):
    """Select four low registers for the original r4 through rN live ranges.

    The R3 ABI preserves r4-r15. Require one explicit save of a contiguous
    range. Never change the caller-saved bank, the save/restore sequence,
    register pairs or any low register required by an unsplittable packet.
    The static weights favor short memory instructions in loop bodies.
    """
    entry = saved.findall(fn)
    if len(entry) != 1 or int(entry[0]) < 8:
        return {}
    hi = int(entry[0])
    body = [line.split(';')[0].strip() for line in fn.splitlines()[1:]]
    body = [op for op in body if op and not op.startswith('.')]
    restores = [op for op in body if '[sp++]' in op]
    if hi > 15 or not body or not saved.fullmatch(body[0]) or not restores:
        return {}
    if any(not re.fullmatch(r'\{(?:pc, |rets, )?r' + str(hi) + r'-r4\} = \[sp\+\+\]', op)
           for op in restores):
        return {}
    # Never reinterpret an inline register pair, opaque opcode or interrupt frame.
    for chunk in re.findall(r'(?ms)^[ \t]*;APP\n(.*?)^[ \t]*;NO_APP', fn):
        for op in chunk.splitlines():
            op = op.split(';')[0].strip()
            if op and not parse(op) and not re.fullmatch(
                    rf'{reg} = (?:cnum|sat16\({reg}\) \(s\))', op):
                return {}

    if re.search('\\br\\d+_r\\d+\\b', fn):
        return {}
    hard = set()
    count = Counter()
    second = False
    weight = 1
    prev = ''
    for line in fn.splitlines():
        if line.lstrip().startswith(('.LBB', '; %bb.')):
            weight = 1
        if 'Loop' in line and 'Depth=' in line:
            weight = 6
        op = line.split(';')[0].strip()
        if not op or op.startswith('.') or op.endswith(':'):
            continue
        regs = frozenset((int(x) for x in regno.findall(op) if int(x) >= 4))
        if regs and max(regs) > hi:
            return {}
        if second and '[sp' not in op:
            if split_order(prev, op):
                count[regs] += weight * 2
            else:
                hard.update(regs)
        # Subword extracts only encode r0-r7 for source and destination.
        if re.search(r'\.(?:[bh][0-9]|l)\b', op):
            hard.update((v for v in regs if v < 8))
        if regs and '[r' in op and (kind(regno.sub('r0', op)) == 'b'):
            count[regs] += weight
        prev = op
        second = op.endswith('#')
    if not count:
        return {}
    current = frozenset(range(4, 8))
    if len(hard) > 3 or not hard <= current:
        return {}

    def score(k):
        return 4 * sum((v for (key, v) in count.items() if key <= k)) - len(k - current)
    other = [v for v in range(4, hi + 1) if v not in hard]
    best = max((hard | set(z) for z in itertools.combinations(other, 4 - len(hard))), key=score)
    if score(best) <= score(current):
        return {}
    swap = {}
    for (old, new) in zip(sorted(current - best), sorted(best - current)):
        swap[old] = new
        swap[new] = old
    assert all(4 <= a <= hi and swap[b] == a for a, b in swap.items())
    return swap

def rename(src):

    def apply(m):
        fn = m[0]
        swap = choose(fn)
        if not swap:
            return fn
        lines = []
        for ln in fn.splitlines(keepends=True):
            (op, sep, tail) = ln.partition(';')
            if not op.strip().startswith('.') and (not op.strip().endswith(':')):
                t = remap(op, swap)
                assert remap(t, swap) == op
                op = t
            lines.append(op + sep + tail)
        return ''.join(lines)
    return func.sub(apply, src)

def fix_pairs(src):
    lines = iter(src.splitlines(keepends=True))
    out = []
    for a in lines:
        if not a.split(';')[0].strip().endswith('#'):
            out.append(a)
            continue
        b = next(lines)
        t = b.split(';')[0]
        if '[sp' in t or not any((int(k) > 7 for k in regno.findall(t))):
            out.extend([a, b])
            continue
        k = split_order(a, b)
        assert k
        a = a.split(';')[0].rstrip()[:-1].rstrip() + '\n'
        out.extend([a, b] if k == 1 else [b, a])
    return ''.join(out)

# RenderPrepared starts its interior path by reading the output word and
# advancing the first drawbar gain. A spilled step for a later gain can
# share the gain packet. Limit this to the known nonvolatile output load.
# Both loads read ordinary memory, and no label or store may intervene.
_DRAWBAR = re.compile(
    r'(?m)^[ \t]*(r\d+ = \[sp\+\d+\])[ \t]+; 4-byte Folded Reload\n'
    r'([ \t]*;APP\n)[ \t]*(r\d+ = \[r\d+\+0\])\n\n'
    r'[ \t]*(r\d+ = r\d+ \+ r\d+ \(f\))\n\n'
    r'(?=[ \t]*r\d+ = r\d+ \+ r\d+ \(f\)[ \t]+#\n)')


def pair_drawbar_load(match):
    reload, marker, output, gain = match.groups()
    if kind(reload) != 'b' or kind(gain) != 'a':
        return match[0]
    # No dependence on the reload in either instruction. The other two
    # keep their original order. Verify all register versions as well.
    dest = reload.split()[0]
    if dest in {m[0] for m in regno.finditer(output + ' ' + gain)}:
        return match[0]
    ops = [packet([s]) for s in (reload, output, gain)]
    for i in (0, 1):
        reads, writes = ops[i]
        del writes['mem']
        reads.add('mem')
    order = [(1,), (2, 0)]
    verify(ops, order, [(0,), (1,), (2,)])
    verify_memory([[reload], [output], [gain]], order)
    return f'{marker}\t\t{output}\n\n\t\t{gain}  #\n\t\t{reload}\n\n'


def rewrite(src):
    s = fix_pairs(rename(src))
    s = re.sub('(?m)^[ \\t]*;APP\\n[ \\t]*;NO_APP\\n', '', s)
    s = re.sub('(?m)^[ \\t]*;APP\\n([ \\t]*r\\d+ = (?:f(?:min|max)\\(r\\d+, r\\d+\\)|f(?:toi|tof)\\(r\\d+\\) \\(floor\\))\\n)\\n?[ \\t]*;NO_APP\\n', '\\1', s)
    # Math-only inline R3 operations have register operands, with no
    # hidden reads, memory side effects, or changes to the rounding mode.
    def unwrap(m):
        line = m[1]
        return line if (parse(line.strip()) in ('fp', 'minmax')
                        or _forwarding.get() and re.fullmatch(rf'{reg} = sat16\({reg}\) \(s\)', line.strip())) else m[0]
    s = re.sub(r'(?m)^[ \t]*;APP\n([ \t]*r\d+ [^;\n]+\n)\n?^[ \t]*;NO_APP\n', unwrap, s)
    if not func.search(s):
        v, count = reorder(s)
        return v, count + int(v != src)

    c = 0

    def schedule_function(m):
        nonlocal c
        # String Machine and Chords instantiate this same weak function.
        # Give it the compact schedule regardless of which copy is linked.
        shared = m[1].startswith('_ZN6plaits21StringSynthOscillator14RenderPreparedE')
        token = _forwarding.set(False) if shared else None
        try:
            text, count = reorder(m[0], private_frame(m[0]))
        finally:
            if token is not None:
                _forwarding.reset(token)
        if shared:
            text = _DRAWBAR.sub(pair_drawbar_load, text)
        c += count
        return text

    v = func.sub(schedule_function, s)
    return (v, c + int(v != src))

def canon(op):
    """Match equivalent immediate spellings and commutative integer forms."""
    op = re.sub('^(r\\d+) (<<|>>|>>>)= ', '\\1 = \\1 \\2 ', op)
    op = re.sub('\\b0x[0-9a-fA-F]+\\b', lambda m: str(int(m[0], 16)), op)
    # LLVM 23.1.6 can print a 32-bit complement as XOR with all ones
    # when the same instruction is paired with a load or store.
    op = re.sub(rf'^({reg} = )({reg}) \^ 4294967295$', r'\1~\2', op)
    m = re.fullmatch('(r\\d+ = )(r\\d+) ([+&^|]) (r\\d+)', op)
    if m:
        (a, b) = sorted([m[2], m[4]])
        op = m[1] + a + ' ' + m[3] + ' ' + b
    return op

def check(tc, obj, orig, final, new):
    """Compare final disassembly to original instructions under a per-function bijection."""
    maps = {}
    for m in func.finditer(orig):
        swap = choose(m[0])
        if not swap:
            continue
        start = orig.count('\n', 0, m.start())
        end = start + m[0].count('\n') + 1
        for i in range(start, end):
            maps[i] = swap
    (a, b) = (positions(orig), positions(final))
    (names, x) = decode(tc, obj, orig)
    (other, y) = decode(tc, new, final)
    assert names == other and len(a) == len(x) == len(b) == len(y), (new, len(a), len(b), len(x), len(y))
    q = defaultdict(deque)
    for ((j, s, paired), (sec, op, reloc, flag)) in zip(a, x):
        assert paired == flag
        mp = maps.get(j, {})
        q[remap(s, mp)].append((sec, canon(remap(op, mp)), reloc))
    for ((j, s, paired), row) in zip(b, y):
        want = q[s].popleft()
        assert paired == row[-1] and want == (row[0], canon(row[1]), row[2]), (new, j, s, want, row)
    return names, y

UNITS = {
    'additive_engine',
    'algorithms',
    'bass_drum_engine',
    'chiptune_engine',
    'chord_bank',
    'chord_engine',
    'fm_engine',
    'grain_engine',
    'hi_hat_engine',
    'lpc_speech_synth',
    'lpc_speech_synth_controller',
    'modal_engine',
    'modal_voice',
    'naive_speech_synth',
    'noise_engine',
    'particle_engine',
    'phase_distortion_engine',
    'resonator',
    'sam_speech_synth',
    'six_op_engine',
    'snare_drum_engine',
    'speech_engine',
    'string',
    'string_engine',
    'string_machine_engine',
    'string_voice',
    'swarm_engine',
    'virtual_analog_engine',
    'virtual_analog_vcf_engine',
    'voice',
    'wave_terrain_engine',
    'waveshaping_engine',
    'wavetable_engine',
}


def schedule(tc, obj, stem):
    """Check the original assembler round trip, register versions and decoded result."""
    if stem not in UNITS:
        return
    if not __debug__:
        raise RuntimeError('Requires assertion checks')
    token = _forwarding.set(stem in FORWARDING_UNITS)
    try:
        _schedule(tc, obj, stem)
    finally:
        _forwarding.reset(token)


def _schedule(tc, obj, stem):
    folder = obj.parent
    src = folder / (stem + '.s')
    original = src.read_text()
    (revised, count) = rewrite(original)
    temp = folder / (stem + '.paired.s')
    plain = folder / (stem + '.before.o.bin')
    final = folder / (stem + '.paired.o.bin')

    def assemble(source, dest):
        sp.run([tc / 'clang', '-cc1as', '-triple', 'pi32v2', '-filetype', 'obj', '-main-file-name', stem + '.cc', '-target-cpu', 'r3', '-dwarf-version=5', '-mrelocation-model', 'static', '-mllvm', '-verify-machineinstrs', '-o', dest, source], check=True)
    assemble(src, plain)
    assert obj.read_bytes() == plain.read_bytes(), stem
    if not count:
        # The caller reads this file as the source of the finished object.
        temp.write_text(original)
        names, checked = decode(tc, obj, original)
        plain.replace(final)
    else:
        temp.write_text(revised)
        assemble(temp, final)
        names, checked = check(tc, plain, original, revised, final)

    # Run after scheduling so that the flag and counter proofs see the
    # actual packet order. The second decode checks every adjusted target.
    import r3_loops
    layout = positions(revised)
    loops = r3_loops.find_loops(checked, layout, revised, parse)
    if loops:
        revised = r3_loops.fold(revised, layout, loops)
        temp.write_text(revised)
        assemble(temp, final)
        sections, result = decode(tc, final, revised)
        assert names == sections
        r3_loops.verify(checked, result, loops)

    # Then the order of blocks, checked by following every path.
    import r3_place
    revised, placed = r3_place.rewrite(revised)

    # Last, because it needs the finished loops and packets. It checks each
    # run on its own, and every encoded instruction is read back here.
    import r3_order
    revised, ordered = r3_order.rewrite(revised)
    if placed or ordered:
        temp.write_text(revised)
        assemble(temp, final)
        sections, result = decode(tc, final, revised)
        assert names == sections
        r3_order.check(positions(revised), result, revised)
    final.replace(obj)
    print(f'R3 Plaits {stem} checked {len(checked)} instructions, '
          f'{count} rescheduled regions, {len(loops)} counted loops, '
          f'{placed} functions laid out, {ordered} reordered runs', flush=True)
if __name__ == '__main__':
    schedule(Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3])
