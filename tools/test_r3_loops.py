"""Tests of the R3 counter, condition-code and decoded-edge checks."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'build'))
import r3_loops as loops
import r3_schedule as s


def sequence(ops):
    return [(1, text.rstrip(' #'), None, text.endswith('#')) for text in ops]


def plan(ops):
    src = '\n'.join(ops) + '\n'
    return loops.find_loops(sequence(ops), s.positions(src), src, s.parse)


class CountedLoops(unittest.TestCase):
    dec = 'r3 = r3 + -1'
    edge = 'if (r3 != 0) goto @0'
    carry = 'r5 = r5 + r6 + c'
    kill = 'r8 = r5 - r6'

    def test_carry_and_successors(self):
        for op in (self.kill, 'r2 = r4 + 16', 'r4 = fmin(r8, r5)'):
            self.assertEqual(plan([self.dec, op, self.edge, self.carry]), {0: 2})
        for op in ('r4 = r5 & r6', 'r4 = r5 << 2', 'r4 = r5 * r6',
                   'r4 = r5 + r6 (f)', 'r4 = r5', 'r0 = [r1+4]'):
            self.assertFalse(plan([self.dec, op, self.edge, self.carry]))
        for bad in (self.carry, 'r6 = r3', 'r3 = r8', 'r1 = [r3+4]',
                    'call @1', 'r2 = r2 - r3 - !c', 'custom'):
            self.assertFalse(plan([self.dec, bad, self.kill, self.edge]))
        self.assertFalse(plan([self.carry, self.dec, self.edge, self.kill]))
        self.assertFalse(plan([self.dec, self.edge, 'goto @3', self.carry]))
        self.assertFalse(plan([self.dec, self.edge, 'if (r2 == 0) goto @4',
                               self.kill, self.carry]))
        self.assertEqual(plan([self.kill, self.dec, self.edge, 'rts']), {1: 2})

    def test_nested_removals(self):
        ops = [self.dec, self.edge, 'r5 = r5 + -1',
               'if (r5 != 0) goto @2', self.carry]
        self.assertFalse(plan(ops))

    def test_packet_and_labels(self):
        self.assertFalse(plan([self.dec + ' #', 'r1 = [r3]', self.kill, self.edge]))
        self.assertFalse(plan([self.dec, 'r1 = r3 #', '[sp] = r2', self.kill, self.edge]))
        self.assertFalse(plan([self.dec, self.kill, self.edge, 'goto @1']))
        ops = [self.dec, self.kill, self.edge]
        for wrapper in (';APP\n{};NO_APP\n', 'rep 2 {{\n{}}}\n', 'if (r4 == 0) {{\n{}}}\n'):
            src = wrapper.format('\n'.join(ops) + '\n')
            rows = [v for v in src.splitlines() if v and v[0] != ';' and v != '}']
            self.assertFalse(loops.find_loops(sequence(rows), s.positions(src), src, s.parse))
        for barrier in ('.Ltarget:', ';APP', '.p2align 1'):
            src = '\n'.join([self.dec, barrier, self.kill, self.edge])
            self.assertFalse(loops.find_loops(sequence(ops), s.positions(src), src, s.parse))

    def test_old_packet_reads_and_fallthrough(self):
        ops = [self.dec + ' #', '[r1+4] = r5', self.kill, self.edge]
        self.assertEqual(plan(ops), {0: 3})
        out = sequence(ops[1:3] + ['if (--r3 != 0) goto @0'])
        loops.verify(sequence(ops), out, {0: 3})
        for unknown in ('call r4', 'cc = 1', 'if (cc) goto @0',
                        'r4 = r5 - r6 - !c', 'r4 = r5 + r6 + c'):
            self.assertFalse(plan([self.dec, self.edge, unknown, 'rts']))

    def test_leaf_with_conditional_blocks(self):
        code = [self.dec, self.edge, 'iff (r1 < r3) {', 'r4 = r2', 'rts']
        self.assertTrue(loops.flag_independent(sequence(code), s.parse))
        self.assertFalse(loops.flag_independent(sequence(code + [self.carry]), s.parse))
        with_reloc = sequence(code)
        with_reloc[3] = (1, 'r4 = r2', 'opaque', False)
        self.assertFalse(loops.flag_independent(with_reloc, s.parse))

    def test_jump_table(self):
        original = sequence([self.dec, self.kill, self.edge, 'rts'])
        folded = sequence([self.kill, 'if (--r3 != 0) goto @0', 'rts'])
        original.append((1, 'tbb [r0]', (0, 3), False))
        folded.append((1, 'tbb [r0]', (0, 2), False))
        loops.verify(original, folded, {0: 2})
        original[-1] = (1, 'tbb [r0]', (0, 1), False)
        with self.assertRaises(AssertionError):
            loops.verify(original, folded, {0: 2})

    def test_decoded_proof(self):
        ops = [self.dec, self.kill, self.edge, 'goto @4', 'rts']
        original = sequence(ops)
        folded = sequence([self.kill, 'if (--r3 != 0) goto @0', 'goto @3', 'rts'])
        loops.verify(original, folded, {0: 2})
        for index, wrong in [(0, 'r8 = r6 - r5'), (1, 'if (--r1 != 0) goto @0'),
                             (2, 'goto @4'), (0, self.kill + ' #')]:
            bad = folded.copy()
            bad[index] = sequence([wrong])[0]
            with self.assertRaises(AssertionError):
                loops.verify(original, bad, {0: 2})
        for op in ('r3 = r2 + -1', 'r3 = r3 + -2'):
            with self.assertRaises(AssertionError):
                loops.verify(sequence([op] + ops[1:]), folded, {0: 2})


if __name__ == '__main__':
    unittest.main()
