#!/usr/bin/env python3
"""Differential host check for raw records, PCM, AUX, envelope flags and RNG."""

from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
FLAGS = [
    'c++', '-std=c++14', '-DTEST', '-Dstmlib=plaits_stmlib', '-I.', '-Iupstream',
    '-include', 'profiles/fm1_smk37.h', '-fwrapv', '-fno-rtti', '-fno-exceptions',
    '-fno-threadsafe-statics', '-DPLAITS_PORT_HEADER="port/default/plaits_port.h"',
]
SOURCES = [
    'tools/test_fm_banks.cc', 'upstream/plaits/dsp/engine2/six_op_engine.cc',
    'upstream/plaits/dsp/fm/algorithms.cc', 'upstream/plaits/dsp/fm/dx_units.cc',
    'upstream/stmlib/utils/random.cc', 'upstream/stmlib/dsp/units.cc',
    'upstream/plaits/resources.cc',
]
PROFILES = {
    'strict': ['-O2', '-ffp-contract=off'],
    'device-fp': ['-Os', '-fno-fast-math', '-fno-builtin', '-ffp-contract=fast',
                  '-fno-signed-zeros', '-fno-trapping-math', '-fassociative-math'],
}


def run(name, flags, packed, tmp):
    exe = Path(tmp) / f'{name}-{packed}'
    subprocess.run([*FLAGS, *flags, f'-DFM1_SIX_OP_PACK_BANKS={packed}',
                    *SOURCES, '-o', exe], cwd=ROOT, check=True)
    return subprocess.check_output([exe])


if __name__ == '__main__':
    for target in ('fm1', 'smk37'):
        flags = subprocess.check_output([sys.executable, 'build/profile.py', target], cwd=ROOT, text=True)
        packed = [f for f in flags.split() if f.startswith('-DFM1_SIX_OP_PACK_BANKS=')]
        if packed != ['-DFM1_SIX_OP_PACK_BANKS=1']:
            raise SystemExit(f'{target} bank profile mismatch: {packed}')
    for macros, expected in [
        ([], 0),
        (['-DBR_PRODUCT_FM1=1', '-DBR_PRODUCT_SMK37=0'], 1),
        (['-DBR_PRODUCT_FM1=0', '-DBR_PRODUCT_SMK37=1'], 1),
        (['-DBR_PRODUCT_SMK37=1', '-DFM1_SIX_OP_PACK_BANKS=0'], 0),
    ]:
        source = ('#include "plaits/wavetable_pack.h"\n'
                  f'static_assert(FM1_SIX_OP_PACK_BANKS == {expected}, "bank profile mismatch");\n')
        subprocess.run([*FLAGS, *macros, '-fsyntax-only', '-x', 'c++', '-'],
                       cwd=ROOT, text=True, input=source, check=True)
    subprocess.run([sys.executable, 'tools/pack_fm_banks.py'], cwd=ROOT, check=True)
    with tempfile.TemporaryDirectory() as tmp:
        for name, flags in PROFILES.items():
            raw = run(name, flags, 0, tmp)
            packed = run(name, flags, 1, tmp)
            if raw[:12288] != packed[:12288]:
                raise SystemExit(f'{name} factory SysEx mismatch')
            if len(raw) <= 12288 or raw != packed:
                raise SystemExit(f'{name} render mismatch')
            print(f'{name} matched all 96 patches and 18,432 rendered blocks',
                  flush=True)
