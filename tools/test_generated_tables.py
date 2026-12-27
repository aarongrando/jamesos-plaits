#!/usr/bin/env python3
"""Check every generated lookup word before audio starts on either product."""

import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def tables(tmp, target):
    exe = Path(tmp) / target
    flags = [
        '-DFM1_PLAITS_PACK_SINE=0', '-DFM1_SIX_OP_SINE_SLOPE_TABLE=0',
    ] if target == 'reference' else [
        f'-DBR_PRODUCT_{target}=1', '-DFM1_TOOLCHAIN_PI32V2_LLVM=1',
    ]
    subprocess.run([
        'c++', '-std=c++14', '-DTEST', '-Dstmlib=plaits_stmlib', '-I.', '-Iupstream',
        '-include', 'profiles/fm1_smk37.h', '-DPLAITS_PORT_HEADER="port/default/plaits_port.h"',
        '-O2', '-ffp-contract=off', *flags, 'tools/test_generated_tables.cc',
        'upstream/plaits/resources.cc', 'upstream/stmlib/dsp/units.cc', '-o', exe,
    ], cwd=ROOT, check=True)
    return subprocess.check_output([exe])


class GeneratedTablesTest(unittest.TestCase):
    def test_all_coefficients(self):
        with tempfile.TemporaryDirectory() as tmp:
            reference = tables(tmp, 'reference')
            self.assertEqual(len(reference), (641 + 130) * 4 + 257 * 6 + 512 * 8 + 513 * 16)
            for product in ('FM1', 'SMK37'):
                with self.subTest(product=product):
                    actual = tables(tmp, product)
                    self.assertEqual(len(actual), len(reference))
                    if actual != reference:
                        offset = next(i for i, (a, b) in enumerate(zip(actual, reference)) if a != b)
                        self.fail(f'lookup bytes first differ at offset {offset}')


if __name__ == '__main__':
    unittest.main()
