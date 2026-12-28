#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Keep both filter states exact during gaps between particle impulses."""

from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class ParticleGateTest(unittest.TestCase):
    def test_filter_state_and_pcm(self):
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / 'particle_gate'
            subprocess.run([
                'c++', '-std=c++14', '-DTEST', '-I.', '-Iupstream',
                '-include', 'profiles/fm1_smk37.h',
                '-DPLAITS_PORT_HEADER="port/default/plaits_port.h"',
                '-O2', '-ffp-contract=off', 'tools/test_particle_gate.cc',
                '-o', exe,
            ], cwd=ROOT, check=True)
            subprocess.run([exe], check=True)


if __name__ == '__main__':
    unittest.main()
