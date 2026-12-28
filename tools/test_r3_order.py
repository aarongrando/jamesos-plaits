"""Tests of the R3 ordering pass: spelling, search and independent check."""
from pathlib import Path
import random
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'build'))
import r3_order as order
import r3_schedule as s


def packets(*rows):
    return [tuple(order.parse(t) for t in row.split(' # ')) for row in rows]


def equal(a, b, live=order.ALL, private=True):
    return order.equal(packets(*a), packets(*b), live, private)


def body(*rows):
    lines = ''.join('\t\t' + r.replace(' # ', '  #\n\t\t') + '\n'
                    for r in rows)
    return f'f:\n{lines}\t\trts\n\t.size\tf, .Lend-f\n'


class Order(unittest.TestCase):
    forms = '''r1 = r2 + r3 (f)|r1 = r2 / r9 (f)|r1 += r2 * r3 (f)
        r1 = fmin(r2, r3)|r1 = itof(r2)|r1 = ftoi(r2) (trunc)|r1 = r2 + r3
        r1 = r2 & ~r3|r1 += r3|r1 *= r3|r1 <<= 4|r1 = r2 >>> 31|r1 = 5 - r2
        r1 &= 2147483647|r1 = uextra(r2, p:3, l:7)|r1 = r2.b0 (u)
        r1 <= insert(r2, p:0, l:16)|r1 = sat16(r2) (s)|r1 = smin(r2, r3)
        r1 = r2|r1 = 70000|r1 = -12345678|r1 = _Z5table+8|r1 = sp + 16
        r1_r0 >>= 7|r1_r0 = r2 * r3 (u)|r1 = [r2+4]|r1 = h[r2++=2] (u)
        r1 = r2.l * r3.h (ssat)|r1 += r2.h * r3.l (ssat,x2)
        [sp+8] = r1|b[r2+3] = r1|[r2++=r3] = r1|r1 = [r2+r3<<2]
        [r2+4] = 0'''

    def test_forms_keep_their_registers(self):
        for t in (t.strip() for r in self.forms.split('\n')
                  for t in r.split('|')):
            i = order.parse(t)
            self.assertIsNotNone(i, t)
            again = order.parse(i.put(i.d, i.u))
            self.assertEqual((again.u, again.d), (i.u, i.d), t)
            self.assertEqual(order.canon(again), order.canon(i), t)
            if i.fixed:
                continue
            # Other registers must appear in the text and nowhere else.
            to = {r: (r + 8) % 16 for r in range(16)}
            other = i.put([to[r] for r in i.d], [to[r] for r in i.u])
            other = order.parse(other)
            self.assertEqual(other.u, tuple(to[r] for r in i.u), t)
            self.assertEqual(other.d, tuple(to[r] for r in i.d), t)
        for t in ('rts', 'r1 = cnum', 'r1 = psr', 'r1 = macl', 'r1 = seqstat',
                  'r1 = reti', 'call r3', 'custom'):
            self.assertIsNone(order.parse(t), t)

    def test_check_rejects_changed_results(self):
        a = ('r1 = r2 - r3 (f)', '[r4] = r1', 'r5 = [r4+4]')
        self.assertTrue(equal(a, ('r1 = r2 - r3 (f) # r5 = [r4+4]',
                                  '[r4] = r1')))
        for b in (('r1 = r3 - r2 (f)', '[r4] = r1', 'r5 = [r4+4]'),
                  ('r1 = r2 - r3 (f) # [r4] = r1', 'r5 = [r4+4]'),
                  ('r1 = r2 - r3 (f)', '[r4] = r1', 'r5 = [r4]'),
                  ('r1 = r2 - r3 (f)', 'r5 = [r4+4]'),
                  ('r6 = r2 - r3 (f)', '[r4] = r6', 'r5 = [r4+4]')):
            self.assertFalse(equal(a, b), b)
        self.assertTrue(equal(a, ('r6 = r2 - r3 (f)', '[r4] = r6',
                                  'r5 = [r4+4]'), live=1 << 5))

    def test_check_keeps_memory_order(self):
        a = ('[r1] = r2', 'r3 = [r4]')
        self.assertFalse(equal(a, a[::-1]))
        self.assertTrue(equal(('[r1] = r2', 'r3 = [r1+4]'),
                              ('r3 = [r1+4]', '[r1] = r2')))
        self.assertFalse(equal(('h[r1] = r2', 'r3 = h[r1+1] (s)'),
                               ('r3 = h[r1+1] (s)', 'h[r1] = r2')))
        stack = ('[r1] = r2', 'r3 = [sp+4]')
        self.assertTrue(equal(stack, stack[::-1]))
        self.assertFalse(equal(stack, stack[::-1], private=False))
        self.assertTrue(equal(('r3 = [r1++=4]', 'r4 = [r1++=4]'),
                              ('r4 = [r1+4]', 'r3 = [r1]', 'r1 += 8')))

    def test_check_follows_the_carry(self):
        add = 'r1 = r2 + r3'
        a = (add, 'r4 = r5 * r6 (f)', 'r7 = r8 + r9 + c')
        self.assertTrue(equal(a, (a[1], add, a[2])))
        b = add, a[2], 'r4 = r5 + r6'
        self.assertFalse(equal(b, (add, b[2], a[2])))
        self.assertTrue(equal(b, (b[2], add, a[2])))
        with self.assertRaises(AssertionError):
            equal((add, 'r4 = r5 & r6', a[2]), a)

    def test_search_fills_waiting_time(self):
        rows = ['r1 = [r0+4]', 'r1 = r1 * r9 (f)', 'r2 = [r0+8]',
                'r2 = r2 * r9 (f)', 'r3 = r1 + r2 (f)', '[r0] = r3',
                'r4 = [r0+12]', 'r5 = [r0+16]', 'r4 = r4 + r5 (f)',
                '[r0+20] = r4']
        old = packets(*rows)
        live, state = 1 << 0 | 1 << 9, order.State()
        best, saved = order.improve(old, live, None, state, 0, True)
        self.assertGreater(saved, 5)
        self.assertTrue(order.equal(old, best.packets, live, True))
        again, _ = order.improve(old, live, None, order.State(), 0, True)
        text = [[i.text for i in p] for p in best.packets]
        self.assertEqual(text, [[i.text for i in p] for p in again.packets])

    def test_search_drops_repeats(self):
        rows = ['r1 = 1065353216', 'r2 = r3 + r1 (f)', 'r4 = 1065353216',
                'r5 = r6 + r4 (f)', 'r7 = [sp+4]', 'r8 = r7 * r2 (f)',
                'r9 = [sp+4]', 'r10 = r9 * r5 (f)']
        old, live = packets(*rows), 1 << 8 | 1 << 10
        self.assertEqual(order.repeated(order.Values(old, live), True),
                         [(2, 0), (6, 6)])
        best, _ = order.improve(old, live, None, order.State(), 0, True)
        text = [i.text for p in best.packets for i in p]
        self.assertEqual(sum('1065353216' in t for t in text), 1)
        # A store that may touch the slot in between keeps the second load.
        old = packets('r7 = [sp+4]', '[r1] = r7', 'r9 = [sp+4]')
        self.assertFalse(order.repeated(order.Values(old, 1 << 9), False))
        self.assertTrue(order.repeated(order.Values(old, 1 << 9), True))

    def test_random_runs(self):
        rng = random.Random(12)
        make = (lambda r: f'r{r()} = r{r()} * r{r()} (f)',
                lambda r: f'r{r()} = r{r()} - r{r()} (f)',
                lambda r: f'r{r()} = r{r()} + r{r()}',
                lambda r: f'r{r()} = r{r()} + r{r()}|'
                          f'r{r()} = r{r()} + r{r()} + c',
                lambda r: f'r{r()} = [r{r()}+{4 * rng.randrange(8)}]',
                lambda r: f'[r{r()}+{4 * rng.randrange(8)}] = r{r()}',
                lambda r: f'r{r()} = [sp+{4 * rng.randrange(4)}]',
                lambda r: f'r{r()} = ftoi(r{r()}) (trunc)',
                lambda r: f'r{r()} >>= 3', lambda r: f'r{r()} = r{r()}')
        for _ in range(60):
            rows = [t for _ in range(14) for t in rng.choice(make)(
                lambda: rng.randrange(10)).split('|')]
            old, live = packets(*rows), rng.randrange(1, 1 << 16)
            best, _ = order.improve(old, live, None, order.State(), 0, True)
            self.assertTrue(order.equal(old, best.packets, live, True), rows)

    def test_whole_function(self):
        rows = ('r1 = [r0+4]', 'r1 = r1 * r2 (f)', 'r3 = [r0+8]',
                'r3 = r3 * r2 (f)', 'r0 = r1 + r3 (f)')
        new, count = order.rewrite(body(*rows))
        self.assertEqual(count, 1)
        self.assertEqual(new.splitlines()[-2:], body(*rows).splitlines()[-2:])
        for keep in ('rep 4 {', 'r4 = psr', 'r4 = r4 - r5 - !c', '}'):
            text = body(*rows, keep)
            self.assertEqual(order.rewrite(text), (text, 0), keep)

    def test_carry_in_predicated_code(self):
        # A conditional consumer is outside both straight-line runs.
        source = body('r1 = [r0+4]', 'r1 = r1 * r2 (f)', 'r3 = [r0+8]',
                      'r3 = r3 * r2 (f)', 'r7 = r8 + r9', 'if (r6 == 0) {',
                      'r4 = r5 + r10 + c', '}', 'r0 = r1 + r3 (f)')
        self.assertEqual(order.rewrite(source), (source, 0))

    def test_carry_setter_issues_alone(self):
        old = packets('r1 = r2 + r3', 'r4 = r5 + r6 + c',
                      '[r7++=4] = r0', 'r0 = r1 + r4 (f)')
        best, _ = order.improve(old, order.ALL, None, order.State(), 0, True)
        for index, row in enumerate(best.packets):
            if row[0].carries:
                self.assertEqual(len(best.packets[index - 1]), 1)
                self.assertTrue(best.packets[index - 1][0].sums)

    def test_stack_aliases(self):
        def private(*rows):
            return order.private_stack(order.read(body(*rows))[1])
        self.assertTrue(private('[--sp] = {r5-r4}', 'sp += -8',
                                'r2 = r3 * r4 (f) # r1 = [sp+4]',
                                'sp += 8', '{r5-r4} = [sp++]'))
        for row in ('r1 = sp + 8', 'r1 = r2 + sp', 'r2 = sp', 'r2 = [sp+r4]'):
            self.assertFalse(private(row), row)

    def test_table_liveness(self):
        for mode, size in (('tbb', 'byte'), ('tbh', 'short')):
            source = (f'{mode} [r1]\n.Ljts0:\n'
                      f'.{size} (.La-.Ljts0)/2, (.Lb-.Ljts0)/2\n'
                      '.p2align 1\n.La:\nr8 = 0\nr12 = 0\nrts\n'
                      '.Lb:\n[r8] = r12\nrts\n')
            _, nodes, labels = order.read(source)
            self.assertTrue(order.connect(nodes, labels))
            self.assertEqual(nodes[0].next, [labels['.La'], labels['.Lb']])
            self.assertEqual(s.tables(source).popleft(), (mode, (1, 4)))
            _, nodes, labels = order.read(source.replace('(.Lb-', '(.Lother-'))
            self.assertTrue(order.connect(nodes, labels))
            self.assertEqual(nodes[0].use, order.ALL)
            self.assertFalse(nodes[0].next)

    def test_branch_and_relocation_checks(self):
        source = ('if (r3 == 0) goto .Lend\nr4 = _Z5table+8\n'
                  'call _Z4workv\n.Lend:\nrts\n')
        layout = s.positions(source)
        load = 'R_PI32V2_MOV_ABS32\t_Z5table+0x8'
        call = 'R_PI32V2_LONG_JUMP_23M2\t_Z4workv'
        rows = [(1, 'if (r3 == 0) goto @3', None, False),
                (1, 'r4 = 0', load, False), (1, 'call 0', call, False),
                (1, 'rts', None, False)]
        order.check(layout, rows, source)
        for i, op, rel in ((0, 'if (r4 == 0) goto @3', None),
                           (0, 'if (r3 == 0) goto @2', None),
                           (1, 'r5 = 0', load), (1, 'r4 = 0', load[:-1] + '9'),
                           (1, 'r4 = 0', None), (2, 'call 0', call + 'x'),
                           (2, 'goto 0', call), (3, 'nop', None)):
            bad = rows.copy()
            bad[i] = (1, op, rel, False)
            with self.assertRaises(AssertionError):
                order.check(layout, bad, source)

    def test_encoding_check(self):
        source = 'r1 += r2 * r3 (f) #\nr4 = [r5+4]\nr6 = -1\n'
        layout = s.positions(source)
        rows = [(1, 'r1 = r1 + r2 * r3 (f)', None, True),
                (1, 'r4 = [r5+4]', None, False),
                (1, 'r6 = 4294967295', None, False)]
        order.check(layout, rows, source)
        for x, bad in ((0, (1, 'r1 = r1 + r2 * r4 (f)', None, True)),
                       (0, (1, rows[0][1], None, False)),
                       (1, (1, 'r4 = [r5+8]', None, False)),
                       (2, (1, 'r6 = 255', None, False))):
            with self.assertRaises(AssertionError):
                order.check(layout, rows[:x] + [bad] + rows[x + 1:], source)


if __name__ == '__main__':
    unittest.main()
