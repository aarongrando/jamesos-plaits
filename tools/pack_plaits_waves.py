#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Generate or verify the lossless packed Plaits integrated wavetable."""

from __future__ import annotations

import argparse
import re
import struct
import zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "upstream/plaits/resources.cc"
OUTPUT = ROOT / "upstream/plaits/wav_integrated_waves_packed.inc"
SAMPLES = 25344
CHUNK = 3840
MAX_DELTA_BYTES = 7756


def read_samples() -> list[int]:
    source = SOURCE.read_text()
    match = re.search(
        r"const int16_t wav_integrated_waves\[\] FM1_FAST_CONST = \{(.*?)\};",
        source,
        re.S,
    )
    if not match:
        raise SystemExit(f"cannot find canonical wav_integrated_waves initializer in {SOURCE}")
    values = [int(x) for x in re.findall(r"-?\d+", match.group(1))]
    if len(values) != SAMPLES or any(x < -32768 or x > 32767 for x in values):
        raise SystemExit(f"expected {SAMPLES} signed 16-bit samples, got {len(values)}")
    return values


def zigzag(value: int) -> int:
    return value * 2 if value >= 0 else -value * 2 - 1


# One 64-sample run is half a period. Choose a finite-difference order
# per run and a Rice parameter per 32 samples. Five leading ones escape
# to a 16-bit literal, so a discontinuity costs at most 21 bits.
RUN = 64
GROUP = 32
ESCAPE = 5


def signed16(x: int) -> int:
    return (x + 32768) % 65536 - 32768


def rice_cost(values: list[int], width: int) -> int:
    return sum(
        ESCAPE + 16 if x >> width >= ESCAPE else (x >> width) + 1 + width
        for x in values
    )


def prediction(samples: list[int], i: int, coefficient: int) -> int:
    # A sinusoid obeys x[i] = 2*cos(w)*x[i-1] - x[i-2]. Quantize
    # the coefficient alone. The residual carries all rounding errors.
    return ((coefficient * samples[i - 1] + 128) >> 8) - samples[i - 2]


def choose_predictor(samples: list[int]):
    # Keep the first n residuals intact on each difference pass. Also
    # try removing a periodic component from the resulting sequence.
    best = None
    for order in range(8):
        if order:
            samples = samples[:order] + [
                signed16(samples[i] - samples[i - 1]) for i in range(order, RUN)
            ]

        def candidate(coefficient):
            values = [zigzag(x) for x in samples]
            widths = []
            cost = 0
            if coefficient is not None:
                cost += 10
                for i in range(order + 2, RUN):
                    residual = samples[i] - prediction(samples, i, coefficient)
                    values[i] = zigzag(signed16(residual))
            for start in range(0, RUN, GROUP):
                group = values[max(start, 2):start + GROUP]
                bits, width = min((rice_cost(group, k), k) for k in range(16))
                cost += bits
                widths.append(width)
            return cost, order, coefficient, widths, values

        direct = candidate(None)
        if best is None or direct[0] < best[0]:
            best = direct
        # Use a coarse grid first, then refine around the best point.
        fitted = min(candidate(k) for k in range(-512, 512, 64))
        for step in (32, 16, 8, 4, 2, 1):
            center = fitted[2]
            for k in (center - step, center + step):
                if -512 <= k <= 511:
                    fitted = min(fitted, candidate(k))
        if fitted[0] < best[0]:
            best = fitted
    return best[1:]


def encode_delta(samples: list[int]) -> bytes:
    if len(samples) % RUN or not 0 < len(samples) <= CHUNK:
        raise ValueError("wrong sample block size")
    data = bytearray()
    bits = have = 0

    def put(value: int, width: int):
        nonlocal bits, have
        bits |= value << have
        have += width
        while have >= 8:
            data.append(bits & 255)
            bits >>= 8
            have -= 8

    for pos in range(0, len(samples), RUN):
        order, coefficient, widths, values = choose_predictor(samples[pos:pos + RUN])
        put(values[0], 16)
        put(values[1], 16)
        for index, k in enumerate(widths):
            put(k, 4)
            start = index * GROUP
            for x in values[max(start, 2):start + GROUP]:
                q = x >> k
                if q >= ESCAPE:
                    put((1 << ESCAPE) - 1, ESCAPE)
                    put(x, 16)
                else:
                    put((1 << q) - 1, q + 1)
                    put(x & ((1 << k) - 1), k)
        put(order | (8 if coefficient is not None else 0), 4)
        if coefficient is not None:
            put(coefficient + 512, 10)
    if have:
        data.append(bits)
    return bytes(data)


def decode_delta(src: bytes, count: int) -> list[int]:
    if count % RUN or not 0 < count <= CHUNK:
        raise ValueError("wrong sample block size")
    pos = bits = have = 0

    def get(width: int):
        nonlocal pos, bits, have
        while have < width:
            if pos == len(src):
                raise ValueError("truncated wave block")
            bits |= src[pos] << have
            pos += 1
            have += 8
        value = bits & ((1 << width) - 1)
        bits >>= width
        have -= width
        return value

    out = []
    for _ in range(0, count, RUN):
        values = [get(16), get(16)]
        for start in range(0, RUN, GROUP):
            k = get(4)
            for i in range(max(start, 2), start + GROUP):
                q = 0
                while q < ESCAPE and get(1):
                    q += 1
                x = get(16) if q == ESCAPE else (q << k) | get(k)
                if x > 65535:
                    raise ValueError("wave residual overflow")
                values.append(x)
        order = get(3)
        coefficient = get(10) - 512 if get(1) else None
        run = [(x >> 1) ^ -(x & 1) for x in values]
        if coefficient is not None:
            for i in range(order + 2, RUN):
                run[i] = signed16(run[i] + prediction(run, i, coefficient))
        for n in range(order, 0, -1):
            for i in range(n, RUN):
                run[i] = signed16(run[i] + run[i - 1])
        out.extend(run)
    if pos != len(src) or bits:
        raise ValueError("extra bytes or bad wave padding")
    return out


def fold(samples: list[int]) -> tuple[list[int], list[int]]:
    """Keep one half only when a whole period mirrors exactly about a gap."""
    keys, data = [], []
    for pos in range(0, SAMPLES, 132):
        row = samples[pos:pos + 132]
        if len(row) != 132 or row[128:] != row[:4]:
            raise ValueError(f"unexpected wave guard at sample {pos}")
        for start in range(1, 65):
            right = row[start:start + 64]
            left = [row[(start - 1 - k) % 128] for k in range(64)]
            if left == right:
                keys.append(start)
                break
            if all(x == -y for x, y in zip(left, right)):
                keys.append(-start)
                break
        else:
            keys.append(0)
            right = row[:128]
        data.extend(right)
    return keys, data


def unfold(keys: list[int], data: list[int]) -> list[int]:
    samples = []
    pos = 0
    for key in keys:
        start = abs(key)
        width = 64 if start else 128
        if start > 64 or pos + width > len(data):
            raise ValueError("invalid wave reflection or truncated data")
        row = [0] * 128
        for i in range(width):
            x = data[pos + i]
            row[start + i] = x
            if start:
                row[(start - 1 - i) % 128] = x if key > 0 else -x
        samples.extend(row + row[:4])
        pos += width
    if pos != len(data) or len(samples) != SAMPLES:
        raise ValueError("invalid wave geometry")
    return samples


def get_blocks(include: str | None = None):
    text = include if include is not None else OUTPUT.read_text()
    sizes_match = re.search(r"fm1_waves_block_sizes\[[^]]*\].*?=\s*\{(.*?)\};", text, re.S)
    packed_match = re.search(r"fm1_waves_packed\[[^]]*\].*?=\s*\{(.*?)\};", text, re.S)
    crc_match = re.search(r"FM1_PLAITS_WAVES_PACKED_CRC32\s+UINT32_C\(0x([0-9a-fA-F]+)\)", text)
    max_match = re.search(r"FM1_PLAITS_WAVES_MAX_DELTA_BYTES\s+(\d+)u", text)
    if not (sizes_match and packed_match and crc_match and max_match):
        raise ValueError("packed include is missing generated metadata")
    sizes = [int(x) for x in re.findall(r"\d+", sizes_match.group(1))]
    packed = bytes(int(x, 16) for x in re.findall(r"0x([0-9a-fA-F]{2})", packed_match.group(1)))
    return sizes, packed, int(crc_match.group(1), 16), int(max_match.group(1))


def verify() -> tuple[int, int, int]:
    samples = read_samples()
    include = OUTPUT.read_text()
    sizes, packed, expected_crc, declared_max = get_blocks(include)
    table = re.search(r"fm1_waves_reflections\[\]\s*=\s*\{(.*?)\};", include, re.S)
    count = re.search(r"FM1_PLAITS_WAVES_STORED_SAMPLES\s+(\d+)u", include)
    if not table or not count:
        raise ValueError("missing reflection metadata")
    keys = [int(x) for x in re.findall(r"-?\d+", table.group(1))]
    stored = int(count.group(1))
    offset = 0
    reconstructed = []
    max_delta_size = 0
    for block_index, compressed_size in enumerate(sizes):
        compressed = packed[offset : offset + compressed_size]
        if len(compressed) != compressed_size:
            raise ValueError(f"block {block_index}: truncated packed source")
        offset += compressed_size
        expected_samples = min(CHUNK, stored - len(reconstructed))
        if 2 * expected_samples > declared_max or declared_max > MAX_DELTA_BYTES:
            raise ValueError("delta exceeds bounded workspace")
        max_delta_size = max(max_delta_size, 2 * expected_samples)
        reconstructed.extend(decode_delta(compressed, expected_samples))
    if offset != len(packed) or len(reconstructed) != stored:
        raise ValueError("packed stream has extra bytes or wrong sample count")
    reconstructed = unfold(keys, reconstructed)
    source_crc = zlib.crc32(b"".join(struct.pack("<h", x) for x in samples)) & 0xFFFFFFFF
    packed_crc = zlib.crc32(b"".join(struct.pack("<h", x) for x in reconstructed)) & 0xFFFFFFFF
    if reconstructed != samples:
        mismatch = next(i for i, (a, b) in enumerate(zip(samples, reconstructed)) if a != b)
        raise ValueError(f"sample mismatch at {mismatch}: source={samples[mismatch]}, packed={reconstructed[mismatch]}")
    if packed_crc != expected_crc or source_crc != expected_crc:
        raise ValueError(f"CRC mismatch: source={source_crc:08x} packed={packed_crc:08x} expected={expected_crc:08x}")
    if max_delta_size != declared_max:
        raise ValueError(f"declared max delta size {declared_max} != measured {max_delta_size}")
    return len(packed), max_delta_size, packed_crc


def generate() -> tuple[int, int, int]:
    samples = read_samples()
    keys, data = fold(samples)
    blocks: list[bytes] = []
    max_delta_size = 0
    for start in range(0, len(data), CHUNK):
        block = data[start:start + CHUNK]
        max_delta_size = max(max_delta_size, 2 * len(block))
        if max_delta_size > MAX_DELTA_BYTES:
            raise SystemExit("delta block exceeds bounded decoder buffer")
        blocks.append(encode_delta(block))
    crc = zlib.crc32(b"".join(struct.pack("<h", x) for x in samples)) & 0xFFFFFFFF
    lines = [
        "/* Generated by tools/pack_plaits_waves.py; do not edit by hand. */",
        f"#define FM1_PLAITS_WAVES_PACKED_CRC32 UINT32_C(0x{crc:08x})",
        f"#define FM1_PLAITS_WAVES_PACKED_SIZE {sum(map(len, blocks))}u",
        f"#define FM1_PLAITS_WAVES_MAX_DELTA_BYTES {max_delta_size}u",
        f"#define FM1_PLAITS_WAVES_STORED_SAMPLES {len(data)}u",
        "static const int8_t fm1_waves_reflections[] = {",
        *["  " + ", ".join(map(str, keys[i:i + 16])) + "," for i in range(0, len(keys), 16)],
        "};",
        "static const uint16_t fm1_waves_block_sizes[FM1_PLAITS_WAVE_BLOCK_COUNT] = {",
        "  " + ", ".join(str(len(b)) for b in blocks),
        "};",
        "static const uint8_t fm1_waves_packed[FM1_PLAITS_WAVES_PACKED_SIZE] = {",
    ]
    for block in blocks:
        lines.append("  /* block */")
        for i in range(0, len(block), 16):
            lines.append("  " + ", ".join(f"0x{x:02x}" for x in block[i : i + 16]) + ",")
    lines.append("};")
    OUTPUT.write_text("\n".join(lines) + "\n")
    return verify()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--generate", action="store_true", help="regenerate packed include using bounded Rice codes")
    args = parser.parse_args()
    try:
        size, scratch, crc = generate() if args.generate else verify()
    except (OSError, ValueError) as exc:
        raise SystemExit(str(exc)) from exc
    print(f"verified {SAMPLES} samples, packed={size} bytes, max_delta={scratch}, crc32={crc:08x}")


if __name__ == "__main__":
    main()
