"""Focused checks on the local R3 assembly experiment. No compiler required."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'build'))
import r3_schedule as s


class JumpTableTests(unittest.TestCase):
    def table(self, kind, raw, distance):
        directive = '.byte' if kind == 'tbb' else '.short'
        # Both a valid short target and a target 256 halfwords farther on
        # have the same low byte. The overflow still lands on an instruction.
        asm = (f'\t{kind} [r0]\n.Ljts0:\n'
               f'\t{directive}\t(.LBB0_1-.Ljts0)/2\n\t.p2align\t1, 0x0\n'
               + '\tr0 = r1\n' * distance + '.LBB0_1: ; target\n\trts\n')
        rows = [[1, 0, 2, kind + ' [r0]', None, b'\0\0'],
                [1, 2, 2, '<unknown>', None, raw]]
        rows.extend([1, 4 + 2 * i, 2, 'r0 = r1', None, b'\0\0']
                    for i in range(distance))
        rows.append([1, 4 + 2 * distance, 2, 'rts', None, b'\0\0'])
        return s.filter_tables(rows, asm)[0][0][-1]

    def test_byte_and_halfword_targets(self):
        self.assertEqual(self.table('tbb', b'\x01\x00', 0), (1,))
        self.assertEqual(self.table('tbb', b'\xff\x00', 254), (255,))
        self.assertEqual(self.table('tbh', b'\x01\x01', 256), (257,))

    def test_wrapped_target_is_not_a_valid_short_jump(self):
        with self.assertRaisesRegex(AssertionError, 'jump table destinations'):
            self.table('tbb', b'\x01\x00', 256)


class PacketTests(unittest.TestCase):
    def test_schedule_profiles_do_not_share_cached_classifications(self):
        op = 'r3 = sat16(r1) (s)'
        self.assertLessEqual(s.FORWARDING_UNITS, s.UNITS)
        self.assertEqual(s.parse(op), 'alu')
        token = s._forwarding.set(False)
        try:
            self.assertEqual(s.parse(op), '')
            self.assertEqual(s.parse('r3 = r3 + r1 (f)'), 'fp')
        finally:
            s._forwarding.reset(token)
        self.assertEqual(s.parse(op), 'alu')

    def test_drawbar_reload_pair(self):
        src = ("\t\tr10 = [sp+32]    ; 4-byte Folded Reload\n"
               "\t;APP\n\t\tr0 = [r7+0]\n\n\t\tr2 = r2 + r12 (f)\n\n"
               "\t\tr1 = r0 + r1 (f)  #\n\t\tr0 = [r4+12]\n")
        pair = lambda text: s._DRAWBAR.sub(s.pair_drawbar_load, text)
        self.assertIn("r2 = r2 + r12 (f)  #\n\t\tr10 = [sp+32]", pair(src))
        for a, b in (("r10", "r0"), ("r10", "r7"), ("r10", "r12"),
                     ("r10", "r2"), ("sp+32", "sp+256"),
                     (";APP", ".LBB0_1:\n;APP"), ("r7+0", "r7++=4")):
            unsafe = src.replace(a, b)
            self.assertEqual(pair(unsafe), unsafe)

    def test_integer_packet_dependencies(self):
        for op, operands in [('r1 *= r2', {'r1', 'r2'}),
                             ('r1 = umin(r2, r3)', {'r2', 'r3'}),
                             ('r1 = sat16(r2) (s)', {'r2'}),
                             ('r1 = sextra(r2, p:23, l:1)', {'r2'})]:
            reads, writes = s.packet([op])
            self.assertEqual(reads, operands)
            self.assertEqual(set(writes), {'r1', 'cc'})
            self.assertEqual(s.kind(op), 'a')
        self.assertIsNone(s.packet(['r1 = sat16(r2) (u)']))

    def test_forwarding_preserves_store_inputs(self):
        for store in ('[r1+0] = r1', '[r2++=4] = r1', '[sp+8] = r1'):
            ops = ['r1 = r2 + r3 (f)', store, 'r1 = r4']
            group = [s.packet([op]) for op in ops]
            original = [(0,), (1,), (2,)]
            for bad in ([(0, 1), (2,)], [(0,), (2,), (1,)]):
                with self.assertRaises(AssertionError):
                    s.verify(group, bad, original)
            s.reorder('\n'.join(ops) + '\n')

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

    def test_preindexed_loads(self):
        for load, inputs in (("r4 = [++r1=72]", {"r1"}),
                             ("r4 = h[++r1=r6] (s)", {"r1", "r6"})):
            reads, writes = s.packet([load])
            self.assertEqual(reads, inputs)
            self.assertEqual(set(writes), {"r1", "r4", "mem"})
            self.assertEqual(s.kind(load), "")
            for op in ("r5 = r1", "r6 = r4", "r3 = [r1+8]", "[sp+8] = r0"):
                for before in (True, False):
                    seq = [load, op] if before else [op, load]
                    text = "\n".join([seq[0], "r2 = r7", seq[1]]) + "\n"
                    result = s.reorder(text)[0]
                    self.assertEqual(result.index(load) < result.index(op), before)
        for opaque in ("r1 = [++r1=4]", "r2 = [++sp=4]", "[++r1=8] = r4"):
            self.assertIsNone(s.packet([opaque]))

    def test_signed_displacements(self):
        for width, scale in (("", 4), ("h", 2), ("b", 1)):
            for offset in (-16, -1, 0, 15, -17, 16):
                addr = f"{width}[r6+{offset * scale}]"
                want = "b" if -16 <= offset <= 15 else ""
                self.assertEqual(s.kind(addr + " = r3"), want)
                self.assertEqual(s.kind("r3 = " + addr), want)
        for op in ("r8 = [r1+-4]", "r1 = [r8+-4]", "r3 = h[r1+-2] (s)",
                   "r1 = [r2+-1]", "r3 = [sp+-4]"):
            self.assertEqual(s.kind(op), "")
        swapped = [(1,), (0,)]
        s.verify_memory([["[r2+-4] = r1"], ["r4 = [r2+0]"]], swapped)
        with self.assertRaises(AssertionError):
            s.verify_memory([["[r2+-4] = r1"], ["r4 = [r2+-4]"]], swapped)

    def test_private_frame(self):
        fn = """sample:
[--sp] = {r9-r4}
sp += -20
r1 = [sp+16]
[sp] = r0
sp += 20
{r9-r4} = [sp++]
rts
.size sample, .-sample
"""
        self.assertEqual(s.private_frame(fn), 20)
        for unsafe in ("r2 = sp", "r2 = sp + 4", "r0 = [sp+r1]", "sp += -8",
                       "r1 = [++sp=4]", "r1 = b[sp+8] (u)", "[r0] = sp"):
            self.assertEqual(s.private_frame(fn.replace("[sp] = r0", unsafe)), 0)
        self.assertEqual(s.private_frame(fn.replace("sp += 20", "sp += 16")), 0)
        self.assertEqual(s.private_frame(fn.replace("[--sp] = {r9-r4}", "")), 0)

    def test_frame_alias(self):
        swapped = [(1,), (0,)]
        for a, b in (("[sp+16] = r3", "r0 = [r1]"),
                     ("r3 = [sp+16]", "[r1++=4] = r0")):
            s.verify_memory([[a], [b]], swapped, 20)
            for frame in (0, 16):
                with self.assertRaises(AssertionError):
                    s.verify_memory([[a], [b]], swapped, frame)
        for b in ("r4 = [sp+16]", "r4 = [sp+14]", "r4 = b[sp+16] (u)"):
            with self.assertRaises(AssertionError):
                s.verify_memory([["[sp+16] = r3"], [b]], swapped, 20)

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

    def test_invariant_base(self):
        swapped = [(1,), (0,)]
        store = ["[r1] = r3"]
        for independent in ("r6 = [r1+4]", "[r1+8] = r7"):
            s.verify_memory([store, [independent]], swapped)
            with self.assertRaises(AssertionError):
                s.verify_memory([store, [independent], ["r1 = r2"]],
                                swapped + [(2,)])
        for conflict in ("r4 = [r1+0]", "r4 = [r1+2]", "r4 = [r2+4]",
                         "r4 = h[r1+4] (s)", "[r1++=4] = r3", "[sp+4] = r5"):
            with self.assertRaises(AssertionError):
                s.verify_memory([store, [conflict]], swapped)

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

    def test_halfword_extract_stays_in_low_bank(self):
        # The R3 assembler encodes both operands of a .l extract in 3 bits.
        # The loads would otherwise promote r8 and evict one of r4-r7.
        for sign in ('s', 'u'):
            for operands in ('r4 = r5.l', 'r5 = r4.l'):
                body = f"""test:
[--sp] = {{r8-r4}}
{operands} ({sign})
r6 = r7.b0 (u)
r8 = [r0+4]
[r0+8] = r8
{{r8-r4}} = [sp++]
rts
.size test, .-test
"""
                self.assertFalse(s.choose(body), body)
                free = body.replace(f"{operands} ({sign})", "r4 = r5")
                self.assertIn(8, s.choose(free))

    def test_canonical_forms(self):
        self.assertEqual(s.canon('r2 = r2 & 0xFF00'), s.canon('r2 = r2 & 65280'))
        self.assertEqual(s.canon('r9 = r1 + r9'), s.canon('r9 = r9 + r1'))
        for op in ('-', '/'):
            self.assertNotEqual(s.canon(f'r4 = r2 {op} r6'), s.canon(f'r4 = r6 {op} r2'))

    def test_paired_complement(self):
        complement = s.canon('r9 = ~r1')
        self.assertEqual(s.canon('r9 = r1 ^ 0xFFFFFFFF'), complement)
        for op in ('r9 = r1 ^ 0xFFFFFFFE', 'r9 = r1 ^ 0xFFFF',
                   'r9 = r2 ^ 0xFFFFFFFF', 'r8 = r1 ^ 0xFFFFFFFF'):
            self.assertNotEqual(s.canon(op), complement)


if __name__ == '__main__':
    unittest.main()
