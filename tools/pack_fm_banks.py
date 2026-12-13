#!/usr/bin/env python3
"""Generate or check Plaits' independently addressable 128-byte FM patches."""

import argparse
from collections import Counter
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1] / 'upstream/plaits'
TARGET = ROOT / 'syx_patches.inc'
PATCH = 128
COUNT = 32


def source_banks():
    source = (ROOT / 'resources.cc').read_text()
    for i in range(3):
        body = source.split(f'const uint8_t syx_bank_{i}[] = {{')[1].split('};')[0]
        data = bytes(int(x) for x in body.split(',') if x.strip())
        if len(data) != COUNT * PATCH:
            raise ValueError(f'Unexpected size of factory bank {i}')
        yield [data[j:j + PATCH] for j in range(0, len(data), PATCH)]


def pack(bank, defaults):
    # A little-endian byte offset per patch, then 16 mask/literal groups.
    data = bytearray(2 * COUNT)
    for i, patch in enumerate(bank):
        data[2*i:2*i+2] = len(data).to_bytes(2, 'little')
        for j in range(0, PATCH, 8):
            group = patch[j:j+8]
            mask = sum((v != defaults[j+k]) << k for k, v in enumerate(group))
            data.append(mask)
            data.extend(v for k, v in enumerate(group) if mask & (1 << k))
    return data


def table(name, values):
    lines = [f'static const uint8_t {name}[] = {{']
    for i in range(0, len(values), 16):
        lines.append('  ' + ', '.join(str(v) for v in values[i:i+16]) + ',')
    lines.append('};\n')
    return '\n'.join(lines)


def generate():
    banks = list(source_banks())
    columns = zip(*(p for bank in banks for p in bank))
    defaults = bytes(Counter(col).most_common(1)[0][0] for col in columns)
    result = ['// Generated from resources.cc by tools/pack_fm_banks.py --write.\n',
              table('syx_defaults', defaults)]
    for i, bank in enumerate(banks):
        result.append(table(f'syx_packed_{i}', pack(bank, defaults)))
    return '\n'.join(result)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--write', action='store_true')
    if parser.parse_args().write:
        TARGET.write_text(generate())
    elif TARGET.read_text() != generate():
        raise SystemExit('Stale syx_patches.inc. Regenerate with --write.')
