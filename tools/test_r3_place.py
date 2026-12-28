"""Check R3 basic-block placement and deliberately broken rewrites."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'build'))
import r3_place as place


def branch(condition='if (r0 == r1)'):
    return '\n'.join((
        'f:', condition + ' goto .Ltrue', 'r2 = 3', 'goto .Ldone',
        '.Ltrue:', 'r2 = 42', '.Ldone:', 'r0 = r2', 'rts', '.size f, .-f'))


def plan(text, order):
    _, blocks, _ = place.blocks(text)
    return {'f': {place.shape(blocks): order}}


class Placement(unittest.TestCase):
    def test_invert_and_copy_tail(self):
        # Floating comparisons must still take the right path for an
        # unordered operand. Only the matching pair may trade successors.
        for cond, opposite in [
                ('if (r0 == r1)', 'if (r0 != r1)'),
                ('ifs (r0 < r1)', 'ifs (r0 >= r1)'),
                ('if ((r0 & 1) != 0)', 'if ((r0 & 1) == 0)'),
                ('iff (r0 < r1)', 'iff (r0 u>= r1)'),
                ('iff (r0 u<= r1)', 'iff (r0 > r1)')]:
            with self.subTest(cond=cond):
                old = branch(cond)
                new, count = place.rewrite(old, plan(old, [0, 2, 3, 1, 3]))
                self.assertEqual(count, 1)
                self.assertIn(opposite, new)
                self.assertEqual(new.count('r0 = r2'), 2)
                self.assertTrue(place.same_paths(old, new))
                for bad in (new.replace('r2 = 42', 'r2 = 3'),
                            new.replace('r0 = r2', 'r0 = r1', 1),
                            new.replace(opposite, cond)):
                    self.assertFalse(place.same_paths(old, bad))

    def test_wrong_target_and_cycle(self):
        old = branch()
        self.assertFalse(place.same_paths(old, old.replace(
            'goto .Ltrue', 'goto .Ldone')))
        self.assertFalse(place.same_paths(old, old.replace(
            'r0 = r2', 'goto .Ldone')))

    def test_predicate_arms(self):
        old = branch().replace('r2 = 3', '\n'.join((
            'if (r1 == 0) {', 'r2 = 7', '} else {', 'r2 = 5', '}')))
        new, count = place.rewrite(old, plan(old, [0, 2, 3, 1]))
        self.assertEqual(count, 1)
        for value in ['7', '5']:
            self.assertFalse(place.same_paths(old, new.replace(
                'r2 = ' + value, 'r2 = 8')))

    def test_shared_entry_and_address_taken(self):
        old = branch()
        order = plan(old, [0, 2, 3, 1])
        for extra in ('g:\ngoto .Ltrue', '.long .Ldone', 'r4 = .Ltrue+4'):
            text = old + '\n' + extra
            self.assertEqual(place.rewrite(text, order), (text, 0))

    def test_reject_unsafe_or_inapplicable_layout(self):
        old = branch()
        order = plan(old, [0, 2, 3, 1])
        for op in ('goto r3', 'r2 = pc', 'r2 = r3 + r4 + c', 'rep 4',
                   '.long 3', 'r2 = psr', 'r2 = .Ldone'):
            text = old.replace('r2 = 3', op)
            self.assertEqual(place.rewrite(text, order), (text, 0))
        changed = old.replace('goto .Ldone', 'goto .Ltrue')
        self.assertEqual(place.rewrite(changed, order), (changed, 0))

    def test_relative_destinations(self):
        # An identical instruction at a different address can now jump to a
        # different block. Check both incoming references and internal ones.
        old = branch()
        hints = plan(old, [0, 2, 3, 1])
        for extra in ('goto f+8', 'call f - 4', '.long f+8', '.long 8 + f',
                      '.long . + 8'):
            text = old + '\n' + extra
            self.assertEqual(place.rewrite(text, hints), (text, 0))
        for op in ('call .+4', 'call other+4', 'r1 = . + 8', 'r1 = f+8'):
            text = old.replace('r2 = 3', op)
            # Calls have a different shape, so supply a matching hint.
            parts = place.blocks(text)
            if parts:
                self.assertEqual(place.rewrite(
                    text, plan(text, [0, 2, 3, 1])), (text, 0))
        for target in ('.+4', '.Ltrue+2', '4', 'f+8', '[r2]'):
            text = old.replace('goto .Ldone', 'goto ' + target)
            self.assertIsNone(place.blocks(text))

    def test_keep_predicate_that_reads_flags(self):
        old = branch().replace('r2 = 3', 'if (c) {\nr2 = 3\n}')
        self.assertIsNone(place.blocks(old))

    def test_counted_branch_cannot_reverse(self):
        old = branch('if (--r0 != 0)')
        new, count = place.rewrite(old, plan(old, [0, 2, 3, 1]))
        self.assertEqual(count, 1)
        self.assertEqual(new.count('--r0'), 1)
        self.assertIn('if (--r0 != 0) goto .Ltrue', new)
        self.assertTrue(place.same_paths(old, new))


if __name__ == '__main__':
    unittest.main()
