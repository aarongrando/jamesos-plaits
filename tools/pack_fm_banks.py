#!/usr/bin/env python3
"""Generate or check Plaits' independently addressable 128-byte FM patches."""

import argparse
from collections import Counter
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1] / 'upstream/plaits'
TARGET = ROOT / 'syx_patches.inc'
PATCH = 128
COUNT = 32
STEP = 72  # Predict each offset from the patch number.


def source_banks():
    source = (ROOT / 'resources.cc').read_text()
    for i in range(3):
        body = source.split(f'const uint8_t syx_bank_{i}[] = {{')[1].split('};')[0]
        data = bytes(int(x) for x in body.split(',') if x.strip())
        if len(data) != COUNT * PATCH or max(data) > 127:
            raise ValueError(f'Unexpected data of factory bank {i}')
        yield [data[j:j + PATCH] for j in range(0, len(data), PATCH)]


def pack(bank, defaults):
    # High bit first. A zero selects the default. 1111 copies the
    # corresponding field of the previous operator, within this patch.
    data = bytearray(COUNT)
    for i, patch in enumerate(bank):
        # Store the signed distance from the predicted byte position.
        offset = len(data) - i * STEP
        if not -128 <= offset <= 127:
            raise ValueError(f'Patch {i} offset does not fit a signed byte')
        data[i] = offset & 255
        bits = ''
        for j, value in enumerate(patch):
            if value == defaults[j]:
                bits += '0'
            elif 17 <= j < 102 and value == patch[j-17]:
                bits += '1111'
            elif value < 96:
                bits += f'1{value:07b}'
            else:
                bits += f'1110{value-96:05b}'
        for start in range(0, len(bits), 8):
            data.append(int(bits[start:start+8].ljust(8, '0'), 2))
    data.append(0)  # The last code also has a two-byte window.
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
              f'enum {{ kSyxStep = {STEP} }};\n',
              # Align the defaults like the 32-byte index that follows them.
              'alignas(32) ' + table('syx_defaults', defaults)]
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
