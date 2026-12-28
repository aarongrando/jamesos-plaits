"""Order, pair and assign registers in straight R3 code by measured timing.

r3_schedule.py works with fixed scores and a short window. This pass reads its
finished assembly, takes every run of plain instructions between labels and
branches, and searches for a faster arrangement with r3_order.c. The pipeline
constants below were fitted to whole-voice and single-instruction readings on
an FM-1. The pass also removes repeated constants and loads, and moves that a
better choice of registers makes unnecessary.

Arithmetic is never changed: each result still comes from the same operation
on the same values. Before a run is replaced, both versions are executed
symbolically. They must leave the same value in every register that is still
needed, and perform the same stores in the same order wherever two accesses
could touch. Code this module cannot describe is left as it is.

The search needs a C compiler for the machine that runs the build.
"""
from bisect import bisect_right
import ctypes
import hashlib
import os
import re
import stat
import subprocess
import tempfile
from functools import lru_cache
from pathlib import Path

KINDS = ('FP FMAC FDIV F2I I2F FMM ALU ALU4 C6 SAT IMUL IMUL64 MAC SH64 IDIV '
         'LOAD STORE RMW BR CNT IF').split()
K = {name: i for i, name in enumerate(KINDS)}

# Cycles at 396 MHz: first the issue cost of each kind, then the names that
# r3_order.c gives to the remaining constants, in its order.
PIPELINE = (
    1.987, 3.982, 3.987, .962, 1.016, 1.474, .959, .983, 1.156, .851,
    1.884, 1.626, .969, .994, 10.217, 1.123, .956, 4.083, 1.174, 1.007, 1.141,
    1.983,  # load to value
    4.755,  # load to value used as an address
    1.926,  # memory port busy after a load
    1.484,  # and after a store
    2.872,  # integer result to address
    .321, .965, .975, .687, .996, .986,  # added latency: float conversion,
    # minimum and saturation, product, long product, short product, pair shift
    2.002,  # multiplier busy
    .068, .438, .232,  # pair: float and store, integer and load, and store
    .786,  # start of the memory half of a pair
    1.018,  # a float result delays pending addresses
    .547,  # store data may arrive this much later
    3.0,  # float result to address
    1.0,  # port time hidden behind a float operation
    .035, .955,  # value and loaded value to a branch
    .186, -.218, .593,  # load before a float, an integer and a branch
    .05,  # integer and load pair before an integer
    .072,  # unpaired float before a branch
)
LEAVE = .5  # weight of results that are not ready at the end of a run
BYTE = .0005  # cycles per sample one byte is worth
LEAST = .02  # smallest gain worth a change
# Beam width, window, weight of a byte, of remaining work, cost of a memory
# operation that can still be paired. The best result is kept.
SEARCHES = ((240, 40, 1, .5, .3), (120, 40, 4, 1, .3))

ALL = 0xffff
MAX_OPS, WORDS, MAX_USES, MAX_RESULTS = 512, 8, 6, 4
Int = ctypes.c_int32
Real = ctypes.c_double


class Op(ctypes.Structure):
    _fields_ = [('kind', Int), ('first', Int), ('second', Int), ('last', Int),
                ('nu', Int), ('u', Int * MAX_USES),
                ('address', Int * MAX_USES), ('nd', Int),
                ('d', Int * MAX_RESULTS), ('step', Int * MAX_RESULTS),
                ('tied', Int * MAX_RESULTS), ('low', Int), ('carry', Int),
                ('carries', Int), ('size2', Int), ('size4', Int),
                ('two', Int), ('swap', Int)]


class Value(ctypes.Structure):
    _fields_ = [(n, Int) for n in ('entry', 'exit', 'allow', 'orig', 'low')]


@lru_cache(None)
def library():
    """Compile r3_order.c for this machine once per version of the source."""
    source = Path(__file__).with_name('r3_order.c')
    cc = os.environ.get('HOST_CC', 'cc')
    target = os.uname().machine + ':' + cc
    name = hashlib.sha256(target.encode() + b'\0' + source.read_bytes()).hexdigest()
    folder = Path(tempfile.gettempdir()) / f'jamesos-plaits-{os.getuid()}'
    folder.mkdir(mode=0o700, exist_ok=True)
    info = folder.lstat()
    if (not stat.S_ISDIR(info.st_mode) or info.st_uid != os.getuid() or
            info.st_mode & 0o077):
        raise PermissionError(f'Expected a private build directory at {folder}')
    path = folder / ('r3_order-' + name + '.so')
    if not path.exists():
        # Several Plaits objects may start their first search in parallel.
        # Publish only finished libraries and clean up failed compilations.
        with tempfile.TemporaryDirectory(dir=folder) as output:
            temp = Path(output) / 'order.so'
            subprocess.run([cc, '-O2', '-shared', '-fPIC', '-ffp-contract=off',
                            source, '-o', temp], check=True)
            temp.replace(path)
    lib = ctypes.CDLL(str(path))
    lib.price.restype = Real
    assert lib.op_bytes() == ctypes.sizeof(Op)
    assert lib.value_bytes() == ctypes.sizeof(Value)
    assert lib.parameters() == len(PIPELINE)
    return lib


# Instructions

REG = 'r(1[0-5]|[0-9])'
NUM = r'(-?(?:0x[0-9a-fA-F]+|\d+))'
STEP = re.compile(rf'r\d+ (?:= r\d+ \+|\+=) {NUM}')


class Ins:
    """One instruction: registers read and written and how to write it.

    address marks reads used as an address, step the updated base register.
    tied gives the read whose register a result must take. first and second
    say which half of a pair it may be. low has a bit for each read, and from
    bit 8 for each result, that must be in r0-r7 as the second half.
    """
    __slots__ = ('text kind u address d step tied first second low flags sums '
                 'carries size2 size4 two swap put mem fixed move').split()

    def __init__(self, text, kind, u, d, put, size4=4, size2=None,
                 first=True, tied=None, flags=False, two=-1, swap=-1,
                 carries=False, fixed=False, move=False, mem=None):
        self.text, self.kind, self.put = text, K[kind], put
        self.u, self.d = tuple(map(int, u)), tuple(map(int, d))
        self.address = (0,) * len(self.u)
        self.step = (0,) * len(self.d)
        self.tied = tied or (-1,) * len(self.d)
        self.first, self.second, self.low = first, False, 0
        # flags: may change the carry. sums: sets it from its operands alone.
        self.flags, self.carries = flags, carries
        self.sums = re.match(r'r\d+ (= \S+ [-+] \S+( \+ c)?|[-+]= \S+)$',
                             text) is not None and 'sp' not in text
        self.size4, self.size2 = size4, size4 if size2 is None else size2
        self.two, self.swap = two, swap
        self.mem, self.fixed, self.move = mem, fixed, move

    def bytes(self):
        high = any(r > 7 for r in self.u + self.d)
        if self.mem or self.size2 == self.size4:
            stack = self.mem and self.mem['base'] == 'sp'
            return self.size4 if high and not stack else self.size2
        if self.move or re.match(r'r\d+ [+*]= r', self.text):
            return 2
        return self.size4 if high else self.size2


def short_constant(v):
    if -32768 <= v <= 32767:
        return True
    v &= 0xffffffff
    return v == 0 or v // (v & -v) < 256


@lru_cache(None)
def parse(t):
    """Describe one instruction, or None if this pass must not touch it."""
    m = re.fullmatch(rf'{REG} = {REG} ([-+*/]) {REG} \(f\)', t)
    if m:
        o = m[3]
        return Ins(t, 'FDIV' if o == '/' else 'FP', (m[2], m[4]), (m[1],),
                   lambda d, u: f'r{d[0]} = r{u[0]} {o} r{u[1]} (f)')
    m = re.fullmatch(rf'{REG} ([-+])= {REG} \* {REG} \(f\)', t)
    if m:
        o = m[2]
        return Ins(t, 'FMAC', (m[1], m[3], m[4]), (m[1],),
                   lambda d, u: f'r{d[0]} {o}= r{u[1]} * r{u[2]} (f)',
                   tied=(0,))
    m = re.fullmatch(rf'{REG} = (fmin|fmax)\({REG}, {REG}\)', t)
    if m:
        o = m[2]
        return Ins(t, 'FMM', (m[3], m[4]), (m[1],),
                   lambda d, u: f'r{d[0]} = {o}(r{u[0]}, r{u[1]})', flags=True)
    m = re.fullmatch(rf'{REG} = (utof|itof)\({REG}\)', t)
    if m:
        o = m[2]
        return Ins(t, 'I2F', (m[3],), (m[1],),
                   lambda d, u: f'r{d[0]} = {o}(r{u[0]})')
    m = re.fullmatch(rf'{REG} = (ftoi|ftou|ftof)\({REG}\) \((trunc|floor)\)',
                     t)
    if m:
        o, p = m[2], m[4]
        return Ins(t, 'F2I', (m[3],), (m[1],),
                   lambda d, u: f'r{d[0]} = {o}(r{u[0]}) ({p})')
    m = re.fullmatch(rf'{REG} = {REG} \+ {REG} \+ c', t)
    if m:
        return Ins(t, 'ALU4', (m[2], m[3]), (m[1],),
                   lambda d, u: f'r{d[0]} = r{u[0]} + r{u[1]} + c',
                   flags=True, carries=True, first=False)
    m = re.fullmatch(rf'{REG} = {REG} ([-+&|^]|<<|>>>?|\*) {REG}', t)
    if m:
        o = m[3]

        def put(d, u):
            if o == '*' and d[0] in u:
                return f'r{d[0]} *= r{u[1] if d[0] == u[0] else u[0]}'
            return f'r{d[0]} = r{u[0]} {o} r{u[1]}'
        return Ins(t, 'IMUL' if o == '*' else 'ALU', (m[2], m[4]), (m[1],),
                   put, flags=True, size2=2 if o in '+-' else 4)
    m = re.fullmatch(rf'{REG} = {REG} & ?~ ?{REG}', t)
    if m:
        return Ins(t, 'ALU', (m[2], m[3]), (m[1],),
                   lambda d, u: f'r{d[0]} = r{u[0]} & ~r{u[1]}', flags=True)
    m = re.fullmatch(rf'{REG} ([+*])= {REG}', t)
    if m:
        o = m[2]

        def put(d, u):
            if d[0] in u:
                return f'r{d[0]} {o}= r{u[1] if d[0] == u[0] else u[0]}'
            return f'r{d[0]} = r{u[0]} {o} r{u[1]}'
        return Ins(t, 'IMUL' if o == '*' else 'ALU', (m[1], m[3]), (m[1],),
                   put, flags=True, size2=2, two=0, swap=1)
    m = re.fullmatch(rf'{REG} (&|\||\^|<<|>>|>>>|-)= {REG}', t)
    if m:
        o = m[2]

        def put(d, u):
            if d[0] == u[0] and o != '-':
                return f'r{d[0]} {o}= r{u[1]}'
            return f'r{d[0]} = r{u[0]} {o} r{u[1]}'
        return Ins(t, 'ALU', (m[1], m[3]), (m[1],), put, flags=True, size2=2)
    m = re.fullmatch(rf'{REG} = {REG} (<<|>>>?|<>|\*|[-+&|^]) {NUM}', t)
    if m:
        o, n = m[3], m[4]
        short = o in ('<<', '>>', '>>>') or o == '+' and 1 <= int(n, 0) <= 31
        return Ins(t, 'IMUL' if o == '*' else 'ALU', (m[2],), (m[1],),
                   lambda d, u: f'r{d[0]} = r{u[0]} {o} {n}',
                   flags=True, size2=2 if short else 4)
    m = re.fullmatch(rf'{REG} = {NUM} - {REG}', t)
    if m:
        n = m[2]
        return Ins(t, 'ALU', (m[3],), (m[1],),
                   lambda d, u: f'r{d[0]} = {n} - r{u[0]}', flags=True)
    m = re.fullmatch(rf'{REG} (\+|<<|>>|>>>)= {NUM}', t)
    if m:
        o, n = m[2], m[3]

        def put(d, u):
            if d[0] == u[0]:
                return f'r{d[0]} {o}= {n}'
            return f'r{d[0]} = r{u[0]} {o} {n}'
        return Ins(t, 'ALU', (m[1],), (m[1],), put, flags=True, size2=2)
    m = re.fullmatch(rf'{REG} ([&|^])= {NUM}', t)
    if m:
        o, n = m[2], m[3]
        wide = {('&', '2147483647'): '0x7FFFFFFF',
                ('^', '2147483648'): '0x80000000',
                ('|', '2147483648'): '0x80000000'}.get((o, n))
        if wide:
            def put(d, u):
                if d[0] == u[0] < 8:
                    return f'r{d[0]} {o}= {n}'
                return f'r{d[0]} = r{u[0]} {o} {wide}'
            return Ins(t, 'ALU', (m[1],), (m[1],), put, flags=True, size2=2)
        return Ins(t, 'ALU', (m[1],), (m[1],),
                   lambda d, u: f'r{d[0]} {o}= {n}',
                   flags=True, size2=2, tied=(0,), first=False)
    m = re.fullmatch(rf'{REG} = (uextra|sextra)\({REG}, p:(\d+), l:(\d+)\)', t)
    if m:
        o, p, n = m[2], m[4], m[5]
        return Ins(t, 'ALU4', (m[3],), (m[1],),
                   lambda d, u: f'r{d[0]} = {o}(r{u[0]}, p:{p}, l:{n})',
                   flags=True)
    m = re.fullmatch(rf'{REG} <= insert\({REG}, p:(\d+), l:(\d+)\)', t)
    if m:
        p, n = m[3], m[4]
        return Ins(t, 'ALU4', (m[1], m[2]), (m[1],),
                   lambda d, u: f'r{d[0]} <= insert(r{u[1]}, p:{p}, l:{n})',
                   flags=True, tied=(0,))
    m = re.fullmatch(rf'{REG} = {REG}\.(b0|l) \(([us])\)', t)
    if m:
        o, p = m[3], m[4]

        def put(d, u):
            if d[0] < 8 and u[0] < 8:
                return f'r{d[0]} = r{u[0]}.{o} ({p})'
            n = 8 if o == 'b0' else 16
            return f'r{d[0]} = {p}extra(r{u[0]}, p:0, l:{n})'
        return Ins(t, 'ALU', (m[2],), (m[1],), put, flags=True, size2=2)
    m = re.fullmatch(rf'{REG} = (~|abs\(|clz\(|sat16\(){REG}(\)?)( \(s\))?', t)
    if m:
        o, p = m[2], m[4] + (m[5] or '')
        return Ins(t, 'SAT' if o in ('sat16(', 'abs(') else 'ALU', (m[3],),
                   (m[1],), lambda d, u: f'r{d[0]} = {o}r{u[0]}{p}',
                   flags=True, size2=2 if o == '~' else 4, first=o != 'clz(')
    m = re.fullmatch(rf'{REG} = ([su](?:min|max))\({REG}, {REG}\)', t)
    if m:
        o = m[2]
        return Ins(t, 'SAT', (m[3], m[4]), (m[1],),
                   lambda d, u: f'r{d[0]} = {o}(r{u[0]}, r{u[1]})', flags=True)
    m = re.fullmatch(rf'{REG} = {REG} / {REG} \(([us])\)', t)
    if m:
        o = m[4]
        return Ins(t, 'IDIV', (m[2], m[3]), (m[1],),
                   lambda d, u: f'r{d[0]} = r{u[0]} / r{u[1]} ({o})',
                   flags=True, first=False)
    m = re.fullmatch(rf'{REG} = {REG}', t)
    if m:
        return Ins(t, 'ALU', (m[2],), (m[1],),
                   lambda d, u: f'r{d[0]} = r{u[0]}',
                   size4=2, flags=True, move=True)
    m = re.fullmatch(rf'{REG} = {NUM}', t)
    if m:
        n, v = m[2], int(m[2], 0)
        ok = short_constant(v)
        size = 4 if ok else 6
        return Ins(t, 'ALU' if ok else 'C6', (), (m[1],),
                   lambda d, u: f'r{d[0]} = {n}', first=ok, flags=True,
                   size4=size, size2=2 if -32 <= v <= 255 else size)
    # Only accept C++ symbols. Names like macl, reti and seqstat are
    # machine registers, not constant addresses.
    m = re.fullmatch(rf'{REG} = (_Z[\w.$]+(?:[+-]\d+)?)', t)
    if m:
        n = m[2]
        return Ins(t, 'C6', (), (m[1],), lambda d, u: f'r{d[0]} = {n}',
                   size4=6, flags=True, first=False)
    m = re.fullmatch(rf'{REG} = sp \+ {NUM}', t)
    if m:
        n = m[2]
        return Ins(t, 'ALU', (), (m[1],), lambda d, u: f'r{d[0]} = sp + {n}',
                   size2=2, flags=True, first=False)
    m = re.fullmatch(rf'{REG} = {REG}\.([lh]) \* {REG}\.([lh]) '
                     r'\(ssat(,x2)?\)', t)
    if m:
        a, b, x = m[3], m[5], m[6] or ''
        return Ins(t, 'MAC', (m[2], m[4]), (m[1],), lambda d, u:
                   f'r{d[0]} = r{u[0]}.{a} * r{u[1]}.{b} (ssat{x})')
    m = re.fullmatch(rf'{REG} \+= {REG}\.([lh]) \* {REG}\.([lh]) '
                     r'\(ssat(,x2)?\)', t)
    if m:
        a, b, x = m[3], m[5], m[6] or ''
        return Ins(t, 'MAC', (m[1], m[2], m[4]), (m[1],), lambda d, u:
                   f'r{d[0]} += r{u[1]}.{a} * r{u[2]}.{b} (ssat{x})',
                   tied=(0,))
    m = re.fullmatch(rf'{REG}_{REG} (?:<<|>>|>>>)= {NUM}', t)
    if m:
        return Ins(t, 'SH64', (m[1], m[2]), (m[1], m[2]), lambda d, u: t,
                   flags=True, first=False, tied=(0, 1), fixed=True)
    m = re.fullmatch(rf'{REG}_{REG} = {REG} \* {REG} \(([us])\)', t)
    if m:
        o = m[5]
        return Ins(t, 'IMUL64', (m[3], m[4]), (m[1], m[2]),
                   lambda d, u: f'r{d[0]}_r{d[1]} = r{u[0]} * r{u[1]} ({o})',
                   flags=True, first=False, fixed=True)
    return memory(t)


def memory(t):
    """Loads and stores. The second half of a pair is always one of these."""
    a = re.fullmatch(rf'{REG} = (b|h)?\[(.*)\](?: \(([us])\))?', t)
    b = a or re.fullmatch(rf'(b|h)?\[(.*)\] = (?:{REG}|{NUM})', t)
    if not b:
        return None
    load = a is not None
    width, body = (a[2] or '', a[3]) if load else (b[1] or '', b[2])
    sign = f' ({a[4]})' if load and a[4] else ''
    data = int(a[1]) if load else int(b[3]) if b[3] else None
    size = {'': 4, 'h': 2, 'b': 1}[width]
    u = [data] if not load and data is not None else []
    d = [data] if load else []
    base = len(u)

    def make(where, u, d, address, step=(), tied=(), second=False, low=0,
             **mem):
        def put(d, u):
            place = f'{width}[{where(u)}]'
            if load:
                return f'r{d[0]} = {place}{sign}'
            return f'{place} = ' + (b[4] if data is None else f'r{u[0]}')
        i = Ins(t, 'LOAD' if load else 'STORE', u, d, put, first=False,
                size2=2 if second else 4)
        i.mem = dict(store=not load, size=size, post=0, data=data is not None,
                     mode=sign, **mem)
        i.address = (0,) * base + address
        i.step = (0,) * (len(d) - len(step)) + step
        i.tied = (-1,) * (len(d) - len(tied)) + tied
        i.second, i.low = second, low
        return i

    pair = sign != ' (s)' and (load or data is not None)
    m = re.fullmatch(rf'sp(?:\+{NUM})?', body)
    if m:
        n = int(m[1] or '0', 0)
        i = make(lambda u: body, u, d, (), base='sp', off=n,
                 second=pair and size == 4 and 0 <= n <= 252 and n % 4 == 0)
        i.size4 = i.size2
        return i
    m = re.fullmatch(rf'{REG}(?:\+{NUM})?', body)
    if m:
        n, tail = int(m[2] or '0', 0), '' if m[2] is None else '+' + m[2]
        ok = {4: -64 <= n <= 60 and n % 4 == 0, 2: -32 <= n <= 30 and
              n % 2 == 0, 1: -16 <= n <= 15}[size]
        u.append(m[1])
        return make(lambda u: f'r{u[base]}{tail}', u, d, (1,), base=base,
                    off=n, second=pair and ok,
                    low=(1 << len(u)) - 1 | load << 8)
    m = re.fullmatch(rf'{REG}\+\+={NUM}', body)
    if m:
        n = m[2]
        u.append(m[1])
        d.append(m[1])
        i = make(lambda u: f'r{u[base]}++={n}', u, d, (1,), (1,), (base,),
                 base=base, off=0,
                 second=pair and int(n, 0) == size and (load or size > 1),
                 low=(1 << len(u)) - 1 | ((1 << len(d)) - 1) << 8)
        i.mem['post'] = int(n, 0)
        return i
    m = re.fullmatch(rf'{REG}\+\+={REG}', body)
    if m:
        u += [m[1], m[2]]
        d.append(m[1])
        return make(lambda u: f'r{u[base]}++=r{u[base + 1]}', u, d, (1, 1),
                    (1,), (base,), base=base, off=None)
    m = re.fullmatch(rf'\+\+{REG}={NUM}', body)
    if m:
        n = m[2]
        u.append(m[1])
        d.append(m[1])
        i = make(lambda u: f'++r{u[base]}={n}', u, d, (1,), (1,), (base,),
                 base=base, off=int(n, 0))
        i.mem['post'] = int(n, 0)
        return i
    m = re.fullmatch(rf'\+\+{REG}={REG}', body)
    if m:
        u += [m[1], m[2]]
        d.append(m[1])
        return make(lambda u: f'++r{u[base]}=r{u[base + 1]}', u, d, (1, 1),
                    (1,), (base,), base=base, off=None)
    m = re.fullmatch(rf'{REG}\+{REG}(<<[0-3])?', body)
    if m:
        s = m[3] or ''
        u += [m[1], m[2]]
        return make(lambda u: f'r{u[base]}+r{u[base + 1]}{s}', u, d, (1, 1),
                    base=base, off=None)
    return None


def canon(i):
    """The operation without its registers, equal for both spellings."""
    t = i.text
    m = re.fullmatch(r'r\d+ (\+|\*|&|\||\^|<<|>>|>>>|-)= (r\d+|-?\w+)', t)
    if m:
        t = f'r0 = r0 {m[1]} {m[2]}'
    m = re.fullmatch(r'r\d+ = r\d+\.(b0|l) \(([us])\)', t)
    if m:
        t = f'r0 = {m[2]}extra(r0, p:0, l:{8 if m[1] == "b0" else 16})'
    t = re.sub(r'\br\d+\b', 'R', re.sub(r'r\d+_r\d+', 'R', t))
    return re.sub(r'\b0x[0-9a-fA-F]+\b', lambda m: str(int(m[0], 16)), t)


def symmetric(i):
    return re.fullmatch(r'R = R [+*&|^] R', canon(i)) is not None


# Control flow

function = re.compile(r'(?ms)^([_a-zA-Z][.$\w]*):[^\n]*\n'
                      r'.*?^\s*\.size\s+\1,.*?$')
# Set-up and state code runs once: keep it small.
once = re.compile(r'Init|Reset|SaveState|RestoreState|LoadUserData|Unpack|'
                  r'Allocate|Compile|LoadPatch|LoadNextWord|KeepCubics|waves')


def clean(line):
    return re.sub(r'\s+', ' ', line.split(';')[0].strip().rstrip('#').strip())


def registers(s):
    """Mask of the registers named in s, with ranges such as r7-r4."""
    mask = 0
    for a, b in re.findall(r'\br(\d+)-r(\d+)\b', s):
        for r in range(min(int(a), int(b)), max(int(a), int(b)) + 1):
            mask |= 1 << r
    for a in re.findall(r'\br(\d+)', s.replace('_r', ' r')):
        if int(a) < 16:
            mask |= 1 << int(a)
    return mask


class Node:
    """A packet, label, directive or control line."""
    __slots__ = 'text kind lines ins use define next label by_hand'.split()

    def __init__(self, text, kind, first, last):
        self.text, self.kind, self.lines = text, kind, (first, last)
        self.ins, self.label = None, None
        self.use = self.define = 0
        self.next = []


def read(text):
    """The function's lines as nodes, and the position of each label."""
    lines, nodes, labels = text.split('\n'), [], {}
    i = by_hand = 0
    while i < len(lines):
        t = clean(lines[i])
        if not t:
            mark = lines[i].strip().strip('; #')
            by_hand = mark == 'APP' or by_hand and mark != 'NO_APP'
            i += 1
            continue
        n = Node(t, 'other', i, i + 1)
        n.by_hand = by_hand
        if t.endswith(':') and ' ' not in t:
            n.kind, n.label = 'label', t[:-1]
            labels[n.label] = len(nodes)
        elif t.startswith('.'):
            n.kind = 'directive'
        elif lines[i].split(';')[0].rstrip().endswith('#'):
            j = i + 1
            while not clean(lines[j]):
                j += 1
            second = clean(lines[j])
            pair = parse(t), parse(second)
            n.text, n.lines = f'{t} # {second}', (i, j + 1)
            if all(pair):
                n.kind, n.ins = 'ins', pair
        elif parse(t):
            n.kind, n.ins = 'ins', (parse(t),)
        nodes.append(n)
        i = n.lines[1]
    return lines, nodes, labels


BRANCH = re.compile(r'(?:if|iff|ifs) \((.*)\) goto (\S+)')
BLOCK = re.compile(r'(?:if|iff|ifs) \((.*)\) \{')


def table_targets(nodes, index, labels):
    """Every destination of a table jump, or none for an unknown table."""
    if index + 1 >= len(nodes) or nodes[index + 1].kind != 'label':
        return []
    base = re.escape(nodes[index + 1].label)
    width = '.byte' if nodes[index].text.startswith('tbb') else '.short'
    targets = []
    for node in nodes[index + 2:]:
        if node.kind == 'label' or node.text.startswith('.p2align'):
            return targets
        directive, _, args = node.text.partition(' ')
        if directive != width:
            return []
        for arg in args.split(','):
            entry = re.fullmatch(rf'\(([\w.$]+)-{base}\)/2', arg.strip())
            if not entry or entry[1] not in labels:
                return []
            targets.append(labels[entry[1]])
    return []


def connect(nodes, labels):
    """Fill in successors, uses and definitions.

    An unknown line reads every register. A call written by hand may take and
    return values anywhere. Returns False if the blocks do not match.
    """
    opened, after = [], {}
    for x, n in enumerate(nodes):
        if n.text.startswith('rep '):
            return False
        if n.kind == 'other' and BLOCK.fullmatch(n.text):
            opened.append([x])
        elif n.text == '} else {' and opened:
            opened[-1].append(x)
        elif n.text == '}' and opened:
            start = opened.pop()
            after[start[0]] = (start[1] if len(start) > 1 else x) + 1
            if len(start) > 1:
                after[start[1]] = x + 1
        elif n.text in ('}', '} else {'):
            return False
    if opened:
        return False
    for x, n in enumerate(nodes):
        t = n.text
        n.next = [x + 1] if x + 1 < len(nodes) else []
        if n.kind == 'ins':
            for i in n.ins:
                for r in i.u:
                    n.use |= 1 << r
                for r in i.d:
                    n.define |= 1 << r
            continue
        if n.kind != 'other':
            continue
        branch, block = BRANCH.fullmatch(t), BLOCK.fullmatch(t)
        jump, call = (re.fullmatch(rf'{w} (\S+)', t) for w in
                      ('goto', 'call'))
        pop = re.fullmatch(r'(\{.*\}|pc|rets) = \[sp\+\+\]', t)
        table = re.fullmatch(r'tb[bh] \[r(\d+)\]', t)
        core = re.fullmatch(r'r(\d+) = cnum', t)
        if branch:
            n.kind, n.use = 'branch', registers(branch[1])
            if branch[2] in labels:
                n.next = n.next + [labels[branch[2]]]
            else:
                n.use = ALL
        elif jump:
            n.kind = 'jump'
            if jump[1] in labels:
                n.next = [labels[jump[1]]]
            else:
                n.next, n.use = [], ALL
        elif block:
            n.kind, n.use = 'if', registers(block[1])
            n.next = n.next + [after[x]]
        elif t in ('}', '} else {'):
            n.kind = 'close'
            if t != '}':
                n.next = [after[x]]
        elif t == 'rts':
            n.kind, n.use, n.next = 'return', ALL, []
        elif pop:
            n.define = registers(pop[1])
            if 'pc' in pop[1]:
                n.kind, n.use, n.next = 'return', ALL & ~n.define, []
        elif t.startswith('[--sp] = '):
            n.use = registers(t[9:])
        elif re.fullmatch(r'sp \+= \S+', t):
            pass
        elif call and not n.by_hand:
            n.kind, n.define = 'call', 15
            n.use = 15 | registers(call[1] if call[1][1:].isdigit() else '')
        elif table:
            targets = table_targets(nodes, x, labels)
            n.kind, n.next = 'jump', targets
            n.use = 1 << int(table[1]) if targets else ALL
        elif core:
            n.define = 1 << int(core[1])
        else:
            n.use = ALL
    return True


def needed(nodes):
    """Registers still needed on entry to each node."""
    live = [0] * len(nodes) + [ALL]
    changed = True
    while changed:
        changed = False
        for x in range(len(nodes) - 1, -1, -1):
            n, out = nodes[x], 0
            for y in n.next:
                out |= live[y]
            mask = n.use | out & ~n.define
            if mask != live[x]:
                live[x], changed = mask, True
    return live


def runs(nodes):
    """Stretches of described packets outside predicated blocks."""
    found, run, depth = [], [], 0
    for x, n in enumerate(nodes):
        depth += n.kind == 'if'
        if n.kind == 'ins' and not depth:
            run.append(x)
        elif run:
            found.append(run)
            run = []
        depth -= n.text == '}'
    return found + [run] if run else found


def frequency(nodes, name):
    """Rough runs per sample from the nesting of loops."""
    if once.search(name):
        return [.001] * len(nodes)
    loops = {}
    for x, n in enumerate(nodes):
        for y in n.next:
            if y <= x and n.kind in ('branch', 'jump'):
                loops[y] = max(loops.get(y, 0), x)
    depth = [0] * len(nodes)
    for a, b in loops.items():
        for x in range(a, b + 1):
            depth[x] += 1
    return [(.02, .08, .12)[min(d, 2)] for d in depth]


# One run as values

class Skip(Exception):
    """This combination cannot be expressed; try another or leave the run."""


class Values:
    """A run in terms of values instead of registers."""

    def __init__(self, packets, live):
        self.ops = [i for p in packets for i in p]
        self.entry, self.exit, self.allow, self.orig = [], [], [], []
        self.low, self.uses, self.results = [], [], []
        self.carried = set()  # instructions whose carry is read
        now, flags = {}, None
        for x, i in enumerate(self.ops):
            if i.carries:
                if flags is None or not self.ops[flags].sums:
                    raise Skip
                self.carried.add(flags)
            if i.flags:
                flags = x

        def value(r, entry=-1):
            self.entry.append(entry)
            self.exit.append(-1)
            self.allow.append(ALL if entry < 0 else 1 << entry)
            self.orig.append(r)
            self.low.append(0)
            return len(self.entry) - 1

        for p in packets:
            for i in p:
                for r in i.u:
                    if r not in now:
                        now[r] = value(r, r)
                self.uses.append([now[r] for r in i.u])
            made = {}
            for i in p:
                self.results.append([value(r) for r in i.d])
                for r, v in zip(i.d, self.results[-1]):
                    if r in made:
                        raise Skip
                    made[r] = v
            now.update(made)
        for r in range(16):
            if live >> r & 1:
                v = now[r] if r in now else value(r, r)
                if self.exit[v] >= 0:
                    raise Skip
                self.exit[v] = r
                self.allow[v] &= 1 << r
                if not self.allow[v]:
                    raise Skip

    def merge(self, same):
        """Drop instructions whose result another value already holds."""
        drop = set()
        for x, source in same:
            d = self.results[x][0]
            s = self.uses[x][0] if source is None else source
            if d == s:
                raise Skip
            r = self.exit[d]
            if r >= 0:
                if self.entry[s] >= 0 or self.exit[s] >= 0:
                    raise Skip
                self.exit[s] = self.orig[s] = r
                self.allow[s] &= 1 << r
                self.exit[d] = -1
            for y, uses in enumerate(self.uses):
                if y != x and y not in drop:
                    self.uses[y] = [s if v == d else v for v in uses]
            drop.add(x)
        while True:  # results that nothing reads
            needed = {v for y, uses in enumerate(self.uses) if y not in drop
                      for v in uses}
            dead = {x for x, i in enumerate(self.ops) if x not in drop and
                    x not in self.carried and i.d and
                    not (i.mem and i.mem['store']) and
                    all(v not in needed and self.exit[v] < 0
                        for v in self.results[x])}
            if not dead:
                break
            drop |= dead
        self.keep = [x for x in range(len(self.ops)) if x not in drop]

    def pin(self):
        """Fixed registers, and one register for a result and its source."""
        for x in self.keep:
            i = self.ops[x]
            if not i.fixed:
                continue
            fixed = list(zip(i.d, self.results[x]))
            if i.kind == K['SH64']:
                fixed += zip(i.u, self.uses[x])
            for r, v in fixed:
                self.allow[v] &= 1 << r
        changed = True
        while changed:
            changed = False
            for x in self.keep:
                for j, t in enumerate(self.ops[x].tied):
                    if t < 0:
                        continue
                    a, b = self.uses[x][t], self.results[x][j]
                    both = self.allow[a] & self.allow[b]
                    if not both or self.exit[a] >= 0:
                        raise Skip
                    if self.allow[a] != both or self.allow[b] != both:
                        self.allow[a] = self.allow[b] = both
                        changed = True
        if not all(self.allow):
            raise Skip


class Addresses:
    """Tells which accesses of a run cannot touch each other."""

    def __init__(self, private):
        self.private, self.root = private, {}

    def base(self, v):
        n = 0
        while v in self.root:
            v, k = self.root[v]
            n += k
        return v, n

    def note(self, i, uses, results):
        """Record a sum or move. Returns the place of a memory access."""
        m, place = STEP.fullmatch(i.text), None
        if m:
            self.root[results[0]] = uses[0], int(m[1], 0)
        if i.move:
            self.root[results[0]] = uses[0], 0
        if i.mem:
            b = i.mem['base']
            if b == 'sp':
                place = 'sp', i.mem['off']
            elif i.mem['off'] is not None:
                v, n = self.base(uses[b])
                place = v, n + i.mem['off']
                if i.mem['post']:
                    self.root[results[-1]] = uses[b], i.mem['post']
        return place

    def apart(self, a, b, i, j):
        """a and b are the places of the accesses i and j."""
        if self.private and (i.mem['base'] == 'sp') != (j.mem['base'] == 'sp'):
            return True
        return bool(a and b and a[0] == b[0] and
                    (a[1] + i.mem['size'] <= b[1] or
                     b[1] + j.mem['size'] <= a[1]))


def repeated(values, private):
    """(instruction, value) pairs that compute what a register already has.

    A value of None stands for the source of a move.
    """
    where, found, known, held, same = Addresses(private), [], {}, [], {}
    for x, i in enumerate(values.ops):
        u = []
        for v in values.uses[x]:
            while v in same:
                v = same[v]
            u.append(v)
        d = values.results[x]
        place = where.note(i, u, d)
        if i.move:
            del where.root[d[0]]
            found.append((x, None))
            same[d[0]] = u[0]
        elif i.mem and i.mem['store']:
            held = [h for h in held if where.apart(place, h[0], i, h[1])]
            if place and i.mem['size'] == 4 and i.mem['data']:
                held.append((place, i, u[0], ''))
        elif i.mem and place:
            for at, j, v, mode in held:
                if (at == place and j.mem['size'] == i.mem['size'] and
                        mode == i.mem['mode'] and len(d) == 1):
                    found.append((x, v))
                    same[d[0]] = v
                    break
            else:
                held.append((place, i, d[0], i.mem['mode']))
        elif not (i.mem or i.carries or x in values.carried or
                  len(d) != 1 or max(i.tied) >= 0):
            key = canon(i), tuple(sorted(u) if symmetric(i) else u)
            if key in known:
                found.append((x, known[key]))
                same[d[0]] = known[key]
            else:
                known[key] = d[0]
    return found


def order_needed(values, private):
    """For each kept instruction, a mask of those it must follow."""
    where, seen, made = Addresses(private), [], {}
    need, carry = [], None
    for k, x in enumerate(values.keep):
        i, u, d = values.ops[x], values.uses[x], values.results[x]
        mask = 0
        for v in u:
            if v in made:
                mask |= 1 << made[v]
        place = where.note(i, u, d)
        if i.mem:
            for y, at, j in seen:
                if ((i.mem['store'] or j.mem['store']) and
                        not where.apart(place, at, i, j)):
                    mask |= 1 << y
            seen.append((k, place, i))
        if i.carries:
            mask |= 1 << carry
        if i.flags:
            carry = k
        for v in d:
            made[v] = k
        need.append(mask)
    return need


def search(values, need, branch, state, byte, best):
    """Try each search setting. Returns (cost, packets, state) or best."""
    n, lib = len(values.keep), library()
    total = n + bool(branch)
    if not n or total > MAX_OPS - 2:
        return best
    ops, carry = (Op * total)(), None
    for k, x in enumerate(values.keep):
        i, o = values.ops[x], ops[k]
        o.kind, o.first, o.second = i.kind, i.first, i.second
        o.nu, o.nd, o.low, o.carry = len(i.u), len(i.d), i.low, -1
        o.size2, o.size4, o.two, o.swap = i.size2, i.size4, i.two, i.swap
        for j, v in enumerate(values.uses[x]):
            o.u[j], o.address[j] = v, i.address[j]
            values.low[v] |= i.second and i.low >> j & 1
        for j, v in enumerate(values.results[x]):
            o.d[j], o.step[j] = v, i.step[j]
            o.tied[j] = values.uses[x][i.tied[j]] if i.tied[j] >= 0 else -1
            values.low[v] |= i.second and i.low >> (8 + j) & 1
        if i.carries:
            o.carries = 1
            ops[carry].carry = k
            # Keep both halves of a carry chain on their own. In particular,
            # do not introduce a simultaneous address update on the setter.
            ops[carry].first = 0
        if i.flags:
            carry = k
    if branch:
        o = ops[n]
        o.kind, o.last, o.carry, o.two, o.swap = branch[0], 1, -1, -1, -1
        for r in branch[1]:
            if r in values.exit:
                o.u[o.nu] = values.exit.index(r)
                o.nu += 1
        need = need + [(1 << n) - 1]
    table = (Value * len(values.entry))(*zip(
        values.entry, values.exit, values.allow, values.orig, values.low))
    masks = (ctypes.c_uint64 * (total * WORDS))(*(
        m >> 64 * w & 0xffffffffffffffff for m in need for w in range(WORDS)))
    order, regs = (Int * (2 * total + 2))(), (Int * (total * MAX_RESULTS))()
    for width, window, weight, ahead, memory in SEARCHES:
        packets = lib.search(
            total, ops, len(values.entry), table, masks, state.q, state.value,
            state.address, Real(state.port.value), state.previous, width,
            window, Real(max(byte, BYTE) * weight), Real(LEAVE), Real(ahead),
            Real(memory), order, regs)
        if packets:
            new = write(values, order[:2 * packets], regs, n)
            cost, after = state.price(new, branch, best.live)
            cost += byte * sum(i.bytes() for p in new for i in p)
            if cost < best.cost - 1e-6:
                best = Best(cost, new, after, best.live)
    return best


def write(values, order, regs, n):
    """The instructions of a search result in its registers."""
    where = {v: r for v, r in enumerate(values.entry) if r >= 0}
    new = []
    for p in range(0, len(order), 2):
        packet, made = [], {}
        for k in order[p:p + 2]:
            if k < 0 or k == n:
                continue
            x = values.keep[k]
            i, d = values.ops[x], values.results[x]
            to = [regs[k * MAX_RESULTS + j] for j in range(len(d))]
            packet.append(parse(i.put(to, [where[v] for v in values.uses[x]])))
            made.update(zip(d, to))
        where.update(made)
        if packet:
            new.append(tuple(packet))
    return new


class Best:
    def __init__(self, cost, packets, state, live):
        self.cost, self.packets = cost, packets
        self.state, self.live = state, live


class State:
    """What earlier packets leave pending: ready times, port and last kind."""
    q = (Real * len(PIPELINE))(*PIPELINE)

    def __init__(self, other=None):
        self.value = (Real * 16)(*(other.value if other else ()))
        self.address = (Real * 16)(*(other.address if other else ()))
        self.port = Real(other.port.value if other else 0)
        self.previous = other.previous if other else 0

    def price(self, packets, branch, live):
        """Cycles of packets as written, and the state they leave."""
        flat = [i for p in packets for i in p]
        ops, order, k = (Op * (len(flat) + 1))(), [], 0
        for o, i in zip(ops, flat):
            o.kind, o.nu, o.nd = i.kind, len(i.u), len(i.d)
            o.u[:len(i.u)], o.d[:len(i.d)] = i.u, i.d
            o.address[:len(i.u)], o.step[:len(i.d)] = i.address, i.step
        for p in packets:
            order += [k, k + 1 if len(p) > 1 else -1]
            k += len(p)
        if branch:
            ops[k].kind, ops[k].nu = branch[0], len(branch[1])
            ops[k].u[:len(branch[1])] = branch[1]
            order += [k, -1]
        after, last = State(self), Int(self.previous)
        cost = library().price(
            len(order) // 2, (Int * len(order))(*order), ops, self.q,
            after.value, after.address, ctypes.byref(after.port),
            ctypes.byref(last), Real(LEAVE), ctypes.c_uint32(live))
        after.previous = last.value
        return cost, after


# Independent check

class Expressions:
    """Numbers for expressions, the same number for the same expression."""

    def __init__(self):
        self.ids, self.sums, self.stored = {}, {}, {}

    def node(self, *key):
        return self.ids.setdefault(key, len(self.ids))

    def plus(self, v, n):
        v, m = self.sums.get(v, (v, 0))
        if n + m == 0:
            return v
        x = self.node('sum', v, n + m)
        self.sums[x] = v, n + m
        return x

    def execute(self, packets, private):
        """Registers and stores after packets. Both halves read old values."""
        reg = [self.node('entry', r) for r in range(16)]
        seen, stores, carry = [], [], None
        for p in packets:
            made, late, flags = {}, [], carry
            for i in p:
                u = [reg[r] for r in i.u]
                assert not i.carries or carry is not None, i.text
                if i.move:
                    out = [u[0]]
                elif i.mem:
                    out = self.access(i, u, seen, late, stores, private)
                elif STEP.fullmatch(i.text):
                    out = [self.plus(u[0], int(STEP.fullmatch(i.text)[1], 0))]
                else:
                    if symmetric(i):
                        u.sort()
                    out = [self.node(canon(i), j, carry if i.carries else None,
                                     *u) for j in range(len(i.d))]
                assert len(out) == len(i.d), i.text
                if i.flags:
                    flags = self.node('flags', canon(i), carry if i.carries
                                      else None, *u) if i.sums else None
                for r, v in zip(i.d, out):
                    assert r not in made, i.text
                    made[r] = v
            for r, v in made.items():
                reg[r] = v
            seen += late
            carry = flags
        return reg, sorted(stores)

    def access(self, i, u, seen, late, stores, private):
        b, size = i.mem['base'], i.mem['size']
        stack, known = b == 'sp', i.mem['off'] is not None
        if stack:
            place = 'sp', i.mem['off']
        elif known:
            v, n = self.sums.get(u[b], (u[b], 0))
            place = v, n + i.mem['off']
        else:
            form = re.sub(r'\br\d+\b', 'R', re.search(r'\[.*\]', i.text)[0])
            place = '?', self.node('place', form, *u[b:])
        before = []
        for at, width, exact, on_stack, x in seen:
            if private and stack != on_stack:
                continue
            if (known and exact and place[0] == at[0] and
                    (place[1] + size <= at[1] or at[1] + width <= place[1])):
                continue
            before.append((x, at, width))
        order = tuple(sorted(x for x, _, _ in before))
        out = []
        if i.mem['store']:
            v = u[0] if i.mem['data'] else self.node(i.text.split(' = ')[1])
            x = self.node('store', place, size, v, order)
            self.stored[x] = v
            late.append((place, size, known, stack, x))
            stores.append(x)
        elif before and known and size == 4 and before[-1][1:] == (place, 4):
            out = [self.stored[before[-1][0]]]
        else:
            out = [self.node('load', place, size, i.mem['mode'], order)]
        if i.mem['post']:
            out.append(self.plus(u[b], i.mem['post']))
        elif len(i.d) > len(out):
            out.append(self.node('step', re.sub(r'\br\d+\b', 'R', i.text),
                                 *u[b:]))
        return out


def equal(old, new, live, private):
    e = Expressions()
    (a, stores), (b, others) = (e.execute(p, private) for p in (old, new))
    return stores == others and all(
        a[r] == b[r] for r in range(16) if live >> r & 1)


# Whole functions

def control(n):
    """The branch that ends a run, as its last instruction."""
    m = BRANCH.fullmatch(n.text) or BLOCK.fullmatch(n.text)
    if not m:
        return None
    kind = 'CNT' if m[1].startswith('--') else 'IF' if n.kind == 'if' else 'BR'
    return K[kind], [int(r) for r in re.findall(r'\br(\d+)\b', m[1])]


def improve(packets, live, branch, state, byte, private):
    """The best version of one run, or the packets themselves."""
    cost, after = state.price(packets, branch, live)
    size = sum(i.bytes() for p in packets for i in p)
    best = Best(cost + byte * size, packets, after, live)
    if sum(map(len, packets)) < 2:
        return best, 0

    def attempt(same, best):
        try:
            values = Values(packets, live)
            values.merge(same)
            values.pin()
            need = order_needed(values, private)
        except Skip:
            return best
        return search(values, need, branch, state, byte, best)

    best = attempt((), best)
    try:
        extra = repeated(Values(packets, live), private)
    except Skip:
        extra = []
    if extra:
        other = attempt(extra, best)
        chosen = extra if other is not best else []
        best = other
        for e in extra[:14] if len(extra) > 1 else ():
            trial = [z for z in chosen if z != e] if e in chosen else sorted(
                chosen + [e], key=lambda z: z[0])
            if trial:
                other = attempt(trial, best)
                if other is not best:
                    best, chosen = other, trial
    if best.packets is packets:
        return best, 0
    saved = cost - (best.cost - byte * sum(
        i.bytes() for p in best.packets for i in p))
    if saved < LEAST and best.cost >= cost + byte * size - byte * 2:
        return Best(cost, packets, after, live), 0
    assert equal(packets, best.packets, live, private), packets
    return best, saved


def private_stack(nodes):
    """An escaped frame address can alias a load through any register."""
    for n in nodes:
        if 'sp' not in n.text:
            continue
        for text in n.text.split(' # '):
            if not re.search(r'\bsp\b', text):
                continue
            if re.fullmatch(r'sp \+= -?\d+', text):
                continue
            if re.fullmatch(r'\[--sp\] = (?:rets|\{[^}]+\})|'
                            r'(?:rets|pc|\{[^}]+\}) = \[sp\+\+\]', text):
                continue
            i = parse(text)
            if not (i and i.mem and i.mem['base'] == 'sp'):
                return False
    return True


def rewrite_function(match):
    text, name = match
    lines, nodes, labels = read(text)
    if re.search(r'[-+]\s*!c\b|\bpsr\b', text) or not connect(nodes, labels):
        return text, 0
    live, parts = needed(nodes), runs(nodes)
    # A carry reader in an opaque packet or predicated block would be
    # invisible to the run's dependency check. Leave that function alone.
    readers = sum(i.carries for run in parts for x in run for i in nodes[x].ins)
    if readers != sum(len(re.findall(r'\+\s*c\b', n.text)) for n in nodes):
        return text, 0
    for run in parts:  # a carry may not cross from one run to the next
        known = False
        for i in (i for x in run for i in nodes[x].ins):
            if i.carries and not known:
                return text, 0
            known = i.sums or known and not i.flags
    private = private_stack(nodes)
    entered = {y for x, n in enumerate(nodes) for y in n.next if y <= x}
    weight, state, last, edits = frequency(nodes, name), None, -1, []
    for run in parts:
        # What the run before left pending counts if only it leads here.
        between = nodes[last + 1:run[0]]
        if state is None or any(
                n.kind not in ('label', 'branch', 'directive') or
                n.kind == 'label' and last + 1 + j in entered
                for j, n in enumerate(between)):
            state = State()
        end = run[-1] + 1
        follows = nodes[end] if end < len(nodes) else None
        branch = control(follows) if follows is not None else None
        packets = [nodes[x].ins for x in run]
        best, saved = improve(packets, live[end], branch, state,
                              BYTE / weight[run[0]], private)
        state, last = best.state, run[-1]
        if best.packets is not packets:
            edits.append((nodes[run[0]].lines[0], nodes[last].lines[1],
                          best.packets))
    out, at = [], 0
    for first, end, packets in edits:
        out += lines[at:first]
        for p in packets:
            out += ['\t\t' + i.text + '  #' for i in p[:-1]]
            out.append('\t\t' + p[-1].text)
        at = end
    return '\n'.join(out + lines[at:]), len(edits)


def rewrite(text):
    """New assembly text and the number of runs that changed."""
    count = 0

    def one(match):
        nonlocal count
        new, changed = rewrite_function((match[0], match[1]))
        count += changed
        return new
    return function.sub(one, text), count


def spelled(t):
    """One spelling for operations that the assembler prints differently."""
    t = re.sub(r'\b0x([0-9a-fA-F]+)\b', lambda m: str(int(m[1], 16)),
               re.sub(r'\s+', ' ', t)).replace('~ ', '~')
    t = re.sub(r'^(r\d+) (<<|>>|>>>|[-+*&|^])= ', r'\1 = \1 \2 ', t)
    m = re.fullmatch(r'(r\d+) = (-?\d+)', t)
    if m:
        t = f'{m[1]} = {int(m[2]) & 0xffffffff}'
    m = re.fullmatch(r'(r\d+) = (r\d+) \^ 4294967295', t)
    if m:
        t = f'{m[1]} = ~{m[2]}'
    m = re.fullmatch(r'(r\d+) = (r\d+) ([+*&|^]) (r\d+)', t)
    if m and m[2] > m[4]:
        t = f'{m[1]} = {m[4]} {m[3]} {m[2]}'
    return re.sub(r'(?<= )-\d+\b', lambda m: str(int(m[0]) & 0xffffffff), t)


def check(layout, records, source):
    """Check every decoded packet against its source, including control flow."""
    assert len(layout) == len(records)
    lines = [line for line, _, _ in layout]
    labels = {}
    for line, s in enumerate(source.splitlines()):
        t = clean(s)
        if t.endswith(':'):
            labels[t[:-1]] = bisect_right(lines, line)
    for (line, text, paired), (_, op, reloc, flag) in zip(layout, records):
        assert paired == flag, (line, text, op)
        if isinstance(reloc, tuple):
            # decode() has already compared every embedded jump table entry.
            assert text.startswith(('tbb ', 'tbh ')), (line, text, reloc)
        elif reloc:
            kind, name = reloc.split()
            jump = text.startswith(('call ', 'goto '))
            expected = ('R_PI32V2_LONG_JUMP_23M2' if jump
                        else 'R_PI32V2_MOV_ABS32')
            assert kind == expected and spelled(text.split()[-1]) == spelled(name), (
                line, text, reloc)
            text = text.rsplit(' ', 1)[0] + ' 0'
        else:
            dest = re.search(r'\b(?:goto|call) (\S+)$', text)
            if dest and not re.fullmatch(REG, dest[1]):
                assert dest[1] in labels, (line, text, op)
                text = text[:dest.start(1)] + '@' + str(labels[dest[1]])
        assert spelled(text) == spelled(op), (line, text, op)
