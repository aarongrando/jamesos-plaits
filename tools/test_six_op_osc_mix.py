#!/usr/bin/env python3
"""Check that OSC MIX leaves the six-operator banks' one signal alone, at every setting and on the move."""

from concurrent.futures import ThreadPoolExecutor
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
SOURCES = ['tools/test_six_op_osc_mix.cc', 'plaits_c_api.cc'] + sorted(
    str(p.relative_to(ROOT)) for sub in ('plaits', 'stmlib')
    for p in (ROOT / 'upstream' / sub).rglob('*.cc'))
PROFILES = {
    'strict': ['-O2', '-ffp-contract=off'],
    'device-fp': ['-O3', '-fno-fast-math', '-fno-builtin', '-ffp-contract=fast',
                  '-fno-signed-zeros', '-fno-trapping-math', '-fassociative-math'],
    'separate post-process': ['-O2', '-ffp-contract=off',
                              '-DFM1_PLAITS_SIX_OP_SHARE_POSTPROCESS=0'],
}


def run(flags, tmp):
    def compile_one(item):
        obj = tmp / f'{item[0]}.o'
        subprocess.run([*FLAGS, *flags, '-c', item[1], '-o', obj], cwd=ROOT, check=True)
        return obj

    with ThreadPoolExecutor() as pool:
        objects = list(pool.map(compile_one, enumerate(SOURCES)))
    exe = tmp / 'test'
    subprocess.run(['c++', *objects, '-o', exe], check=True)
    return subprocess.run([exe]).returncode


if __name__ == '__main__':
    failed = 0
    for name, flags in PROFILES.items():
        print(f'{name}:', flush=True)
        with tempfile.TemporaryDirectory() as tmp:
            failed |= run(flags, Path(tmp))
    sys.exit(1 if failed else 0)
