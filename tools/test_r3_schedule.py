"""Focused checks on the local R3 assembly experiment. No compiler required."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'build'))
import r3_schedule as s


class PacketTests(unittest.TestCase):
    def test_old_register_values(self):
        self.assertEqual(s.split_order("r4 = r5 #", "r5 = [r4+0]"), 0)
        self.assertEqual(s.split_order("r4 = r5 #", "r5 = [r6+0]"), 1)
        self.assertEqual(s.split_order("r4 = r5 #", "[r6+0] = r4"), 2)
        self.assertEqual(s.split_order("r4 = r5 #", "r4 = [r6+0]"), 0)
        self.assertEqual(s.split_order("r4 = r5 #", "[r4++=4] = r7"), 0)

    def test_dependency_check(self):
        group = [s.packet([op]) for op in ("r6 = r1", "r1 = r2", "r3 = r6")]
        s.verify(group, [(0, 1), (2,)], [(0,), (1,), (2,)])
        for bad in [[(1,), (0,), (2,)], [(0, 2), (1,)], [(0,), (1,)]]:
            with self.assertRaises(AssertionError):
                s.verify(group, bad, [(0,), (1,), (2,)])

    def test_memory_order(self):
        swapped = [(1,), (0,)]
        s.verify_memory([["r4 = [r0]"], ["r5 = [r1]"]], swapped)
        s.verify_memory([["[sp] = r3"], ["r4 = [sp+4]"]], swapped)
        for op in ("r4 = [sp+0]", "r4 = [sp+2]", "r4 = h[sp+4] (s)",
                   "r4 = [r0]", "[r1+4] = r5", "r4 = [r1++=4]"):
            seq = [["r5 = r4 #", "[sp] = r3"], [op]]
            s.verify_memory(seq, [(0,), (1,)])
            with self.assertRaises(AssertionError):
                s.verify_memory(seq, swapped)

    def test_stack_run_and_indirect_reads(self):
        for load in ("r9 = [r5]", "r9 = b[r0] (u)", "r9 = [r3++=4]"):
            for store in ("[sp+4] = r2", "[r0] = r2"):
                for before in (True, False):
                    ops = [load, store, "[sp+8] = r7", "r4 = r9 * r6 (f)"]
                    if not before:
                        ops.insert(2, ops.pop(0))
                    reordered = s.reorder("\n".join(ops) + "\n")[0]
                    self.assertEqual(reordered.index(load) < reordered.index(store), before)

    def test_unknown_and_conditional_barriers(self):
        for middle in ("call external", "if (r4 == 0) {\nr6 = r1\n}",
                       ".Lloop:", ";APP\ncustom r6\n;NO_APP"):
            src = "r6 = r9 * r10 (f)\n" + middle + "\nr4 = [sp+4]\n"
            self.assertEqual(s.rewrite(src)[0], src)

    def test_compare_latency(self):
        before = "r3 = r7\nr9 = [r8+0]\n"
        branch = "if (r9 != 0) goto .LBB0_1\n"
        after = "r9 = [r8+0]\nr3 = r7\n"
        self.assertEqual(s.rewrite(before)[0], before)
        self.assertEqual(s.rewrite(before + branch)[0], after + branch)
        for cond in ("iff (r9 < r4) goto .LBB0_1", "ifs (r9 < 0) goto .LBB0_1",
                     "iff (r9 >= r4) {\nr2 = r4\n}"):
            self.assertEqual(s.rewrite(before + cond)[0], after + cond)
        self.assertEqual(s.rewrite(before + ".LBB0_2:\n" + branch)[0],
                         before + ".LBB0_2:\n" + branch)

    def test_constant_address(self):
        self.assertEqual(s.packet(["r9 = _ZN6plaits8lut_sineE"]), (set(), {"r9": 1}))
        self.assertEqual(s.kind("r9 = _ZN6plaits8lut_sineE"), "")
        self.assertIsNone(s.packet(["r9 = _ZN6plaits8lut_sineE+4"]))
        before = "r4 = r0\nr5 = r0 + 4\nr8 = [r5+0]\n"
        self.assertEqual(s.rewrite(before)[0], "r5 = r0 + 4\nr4 = r0\nr8 = [r5+0]\n")

    def test_math_only(self):
        for line in ("r8 = utof(r3)", "r0 = r5 * r6 (f)", "r5 += r2 * r3 (f)"):
            self.assertEqual(s.rewrite(";APP\n" + line + "\n\n;NO_APP\n")[0], line + "\n")
        for line in ("r8 = cnum", "r3 = [r4+0]", "r5 = r6 * r2 (f)\nr4 = r2 + r3 (f)"):
            seq = ";APP\n" + line + "\n\n;NO_APP\n"
            self.assertEqual(s.rewrite(seq)[0], seq)

    def test_bank_permissions(self):
        body = """test:
[--sp] = {r9-r4}
r9 = [r0+4]
[r0+8] = r9
{r9-r4} = [sp++]
rts
.size test, .-test
"""
        swap = s.choose(body)
        self.assertIn(9, swap)
        self.assertLess(swap[9], 8)
        self.assertEqual(s.remap("r0 = r9", swap), "r0 = r" + str(swap[9]))
        self.assertEqual(s.remap("{r9-r4} = [sp++]", swap), "{r9-r4} = [sp++]")
        for change in ("r2 = r9_r8", ";APP\ncustom r9\n;NO_APP", "r4 = r15"):
            self.assertFalse(s.choose(body.replace("rts", change + "\nrts")))
        self.assertFalse(s.choose(body.replace("{r9-r4} = [sp++]", "{r7-r4} = [sp++]")))
        self.assertFalse(s.choose(body.replace("test:", "test:\nr1 = r8")))

    def test_canonical_forms(self):
        self.assertEqual(s.canon('r2 = r2 & 0xFF00'), s.canon('r2 = r2 & 65280'))
        self.assertEqual(s.canon('r9 = r1 + r9'), s.canon('r9 = r9 + r1'))
        for op in ('-', '/'):
            self.assertNotEqual(s.canon(f'r4 = r2 {op} r6'), s.canon(f'r4 = r6 {op} r2'))


if __name__ == '__main__':
    unittest.main()
