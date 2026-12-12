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


def encode_delta(samples: list[int]) -> bytes:
    # Integrated waves have small third differences. Store the low
    # bytes first so DEFLATE sees long runs of zero high bytes.
    low, high = bytearray(), bytearray()
    prev = velocity = acceleration = 0
    for sample in samples:
        v = sample - prev
        a = v - velocity
        residual = (a - acceleration + 32768) % 65536 - 32768
        value = zigzag(residual)
        low.append(value & 255)
        high.append(value >> 8)
        prev, velocity, acceleration = sample, v, a
    return bytes(low + high)


def decode_delta(src: bytes, count: int) -> list[int]:
    if not 0 < count <= CHUNK or len(src) != 2 * count:
        raise ValueError("wrong delta plane size")
    out = []
    sample = velocity = acceleration = 0
    for i in range(count):
        value = src[i] | (src[count + i] << 8)
        residual = (value >> 1) ^ -(value & 1)
        acceleration = (acceleration + residual) & 0xFFFF
        velocity = (velocity + acceleration) & 0xFFFF
        sample = (sample + velocity) & 0xFFFF
        out.append(sample if sample < 32768 else sample - 65536)
    return out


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
    sizes, packed, expected_crc, declared_max = get_blocks()
    offset = 0
    reconstructed = []
    max_delta_size = 0
    for block_index, compressed_size in enumerate(sizes):
        compressed = packed[offset : offset + compressed_size]
        if len(compressed) != compressed_size:
            raise ValueError(f"block {block_index}: truncated packed source")
        offset += compressed_size
        expected_samples = min(CHUNK, SAMPLES - len(reconstructed))
        delta_bytes = zlib.decompress(compressed, -15)
        if len(delta_bytes) > declared_max:
            raise ValueError("delta exceeds declared maximum")
        max_delta_size = max(max_delta_size, len(delta_bytes))
        reconstructed.extend(decode_delta(delta_bytes, expected_samples))
    if offset != len(packed) or len(reconstructed) != SAMPLES:
        raise ValueError("packed stream has extra bytes or wrong sample count")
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
    blocks: list[bytes] = []
    max_delta_size = 0
    for start in range(0, SAMPLES, CHUNK):
        raw = encode_delta(samples[start : start + CHUNK])
        max_delta_size = max(max_delta_size, len(raw))
        if len(raw) > MAX_DELTA_BYTES:
            raise SystemExit(f"delta block exceeds bounded decoder buffer: {len(raw)}")
        compressor = zlib.compressobj(9, zlib.DEFLATED, -15)
        blocks.append(compressor.compress(raw) + compressor.flush())
    crc = zlib.crc32(b"".join(struct.pack("<h", x) for x in samples)) & 0xFFFFFFFF
    lines = [
        "/* Generated by tools/pack_plaits_waves.py; do not edit by hand. */",
        f"#define FM1_PLAITS_WAVES_PACKED_CRC32 UINT32_C(0x{crc:08x})",
        f"#define FM1_PLAITS_WAVES_PACKED_SIZE {sum(map(len, blocks))}u",
        f"#define FM1_PLAITS_WAVES_MAX_DELTA_BYTES {max_delta_size}u",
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
    parser.add_argument("--generate", action="store_true", help="regenerate packed include using raw DEFLATE")
    args = parser.parse_args()
    try:
        size, scratch, crc = generate() if args.generate else verify()
    except (OSError, ValueError) as exc:
        raise SystemExit(str(exc)) from exc
    print(f"verified {SAMPLES} samples, packed={size} bytes, max_delta={scratch}, crc32={crc:08x}")


if __name__ == "__main__":
    main()
