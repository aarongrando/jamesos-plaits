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
    if len(samples) != STORED:
        raise ValueError("wrong sample count")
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
    if count != STORED:
        raise ValueError("wrong sample count")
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


# The bank holds 192 waves of 128 samples, each followed by its first four
# samples. Every wave is the running sum of a source wave with its mean
# removed and its peak scaled to 1024, centred and rounded.
#
# Rows 0-127 are recalculated at boot from the formulas in the original
# plaits/resources/wavetables.py: sines, organ mixtures, saws, triangles,
# bursts, formants, pulses and powers. Rows 176-183 start from 8-bit waves.
# Four of rows 184-191 read the same waves twice as fast, and the other four
# have 64 steps of their own.
# The remaining rows are sampled. They keep the packed samples themselves.
SAMPLED_HALF = range(128, 176)  # mirrored about the gap before sample 4
EIGHT_BIT = range(176, 184)
EIGHT_BIT_SHORT = (184, 185, 186, 188)
LONG_START = len(SAMPLED_HALF) * 64
SHORT_START = LONG_START + len(EIGHT_BIT) * 128
STORED = SHORT_START + len(EIGHT_BIT_SHORT) * 64

PARTIALS = (1, 3, 2, 4, 6, 8, 10, 12, 16)
FORMULA = [
    # Sines, in half cycles per wave.
    2, 4, 6, 8, 10, 12, 14, 16, 4, 6, 8, 12, 16, 24, 32, 48,
    # The lowest of four odd harmonics.
    10, 14, 18, 26, 34, 50, 66, 98,
    # The number of equal harmonics.
    2, 3, 5, 8, 13, 21, 34, 55,
    # The number of rising harmonics.
    2, 4, 6, 8, 10, 12, 14, 16,
    # Triangles from the low nibble to the sum of both.
    0x01, 0x31, 0x52, 0x72, 0x93, 0xb4, 0xd4, 0xf5,
    # Pitch of the second wave of a triangle and saw pair.
    2, 3, 4, 6, 8, 9, 10, 16,
    # Bursts and fading sines, in half cycles per wave.
    4, 5, 6, 8, 10, 16, 32, 64, 6, 9, 12, 18, 24, 27, 30, 48,
    # Widths of the bursts, then of the pulses.
    92, 82, 75, 65, 59, 47, 33, 23, 65, 53, 44, 33, 27, 17, 9, 5,
]
DRAWBARS = (
    "344300000", "343020000", "333403000", "655550600", "665560060",
    "688500888", "330000444", "030000023", "867000006", "888876788",
    "668744354", "448644054", "327645222", "204675300", "002478500",
    "002050321",
)


def read_sines() -> list[int]:
    # The boot code converts the finished 512-step float table to Q30.
    body = re.search(r"const float lut_sine\[\][^{;]*\{(.*?)\};", SOURCE.read_text(), re.S)
    return [int(struct.unpack("<f", struct.pack("<f", float(x)))[0] * 2**30)
            for x in body.group(1).split(",") if x.strip()][:512]


def normalize(x: list[int]) -> list[int]:
    """Remove the mean, scale the peak to 1024, sum, centre and round."""
    mean = sum(x) >> 7
    x = [v - mean for v in x]
    peak = max(map(abs, x))
    # The boot divider takes the upper 17 bits of twice the peak.
    if not 2**16 <= peak * 2 < 2**48:
        raise ValueError("wave peak outside the boot divider range")
    y, total = [], 0
    for v in x:
        total += v
        y.append(total)
    mean = sum(y) >> 7
    row = [0] * 128
    for n, v in enumerate(y):
        v -= mean
        # The original rounds one near tie down that a float32 sine table
        # places just above the middle. Raise the threshold by 1/8192.
        q = (abs(v) * 2048 + peak - (peak >> 12)) // (2 * peak)
        if q >= 32768:
            raise ValueError("wave overflow")
        row[(n + 4) & 127] = q if v >= 0 else -q
    return row


# Pitch and level of the three formants, plain and distorted.
FORMANTS = (((28, 17), (40, 15), (30, 10)), ((29, 7), (41, 7), (32, 10)))


def fifth_root(n: int) -> int:
    # (n / 128) ** 0.2 in Q28
    y, z = 0, 1 << 28
    for _ in range(11):
        z2 = z * z >> 28
        y = (z2 * n >> 7) * z2 >> 28
        z = z * (((6 << 28) - (y * z >> 28)) // 5) >> 28
    return y


def fine_sine(phase: int, sines: list[int]) -> int:
    # Q30, for a full turn of 2 ** 32
    phase &= 2**32 - 1
    i = (phase + 2**22) >> 23
    s, c = sines[i & 511], sines[(i + 128) & 511]
    r = (phase - (i << 23)) * 1686629713 >> 24
    return s + (r * (c - (r * s >> 37)) >> 36)


def distort(x: int, sines: list[int]) -> int:
    # atan(8 * x) / pi in Q30, matching the boot code.
    a, i = abs(x), 0
    for bit in (64, 32, 16, 8, 4, 2, 1):
        if a * sines[i + bit + 128] >> 30 > sines[i + bit] >> 3:
            i += bit
    s, c = sines[i], sines[i + 128]
    num = (a * c >> 27) - s
    den = (a * s >> 30) + (c >> 3)
    inv = (2**31 - 1) // (den >> 14)
    t = num * inv >> 12
    t = t * (2**30 - (den * inv >> 16)) >> 29
    t -= ((t * t >> 36) * t >> 36) // 3
    y = (i << 22) + (t * 683565276 >> 37)
    return y if x >= 0 else -y


def formants(row: int, sines: list[int]) -> list[int]:
    k, distorted = (row & 7) + 1, row >= 104
    first = k * 104689828
    second = first - (first * fine_sine(k * 837518623 + 2**30, sines) >> 30)
    x, decay = [], 1 << 30
    for n in range(128):
        envelope = fifth_root(128 - n) * decay >> 30
        total = 0
        for i, (pitch, level) in enumerate(FORMANTS[distorted]):
            f = (first + second, second, first)[i]
            v = fine_sine((f * pitch + 2**31) * n >> 6, sines)
            if distorted:
                v = distort(v, sines)
            if i == 2:
                envelope = envelope * decay >> 30
            total += (v * envelope >> 28) * level
        x.append(total)
        decay = decay * 2114190000 >> 31
    return x


def powers(sines: list[int]) -> list[list[int]]:
    # A sine plus the first 16 harmonics of a saw. The fundamental
    # contributes once in each.
    x = [sines[4 * n] << 24 for n in range(128)]
    for k in range(1, 17):
        for n in range(128):
            x[n] += sines[(4 * k * n) & 511] * ((1 << 24) // k)
    x = [v >> 16 for v in x]
    rows = [normalize(x)]
    for _ in range(7):
        # The boot code recovers the source from the running sum.
        mean = sum(x) >> 7
        x = [0] + [(v - mean) >> 8 for v in x[1:]]
        if any(not -2**31 <= v < 2**31 for v in x):
            raise ValueError("wave exceeds the signed 32-bit input of SquareWave")
        x = [(v * v >> 23) * (1 if v >= 0 else -1) for v in x]
        rows.append(normalize(x))
    return rows


def calculate(row: int, sines: list[int]) -> list[int]:
    """Calculate one independent wave from rows 0 through 119."""
    x = [0] * 128
    group, i = row >> 3, row & 7
    if group in (12, 13):
        return normalize(formants(row, sines))

    def sine(pitch, weight):
        for n in range(128):
            x[n] += sines[(2 * pitch * n) & 511] * weight

    def series(pitch, power, weight, limit=128):
        k = 1
        while pitch * k < limit:
            sine(pitch * k, (weight << 24) // k**power)
            k += power

    if group < 6:
        a = FORMULA[row]
    elif group < 8:
        a = 0
    elif group < 10:
        a = FORMULA[48 + i]
    else:
        a = FORMULA[56 + row - 80] if group < 12 else 0

    if group < 2 or group in (10, 11):
        sine(a, 1 << 16)
    elif group == 2:
        for k in range(4):
            sine(a + 4 * k, (2 - (k & 1)) << 16)
    elif group in (3, 4):
        for k in range(1, a + 1):
            sine(2 * k, (1 if group == 3 else 4 * k - 2) << 16)
            if group == 4:
                sine(8 * k, (2 * k - 1) << 16)
    elif group == 5:
        for k in range(a & 15, (a & 15) + (a >> 4) + 1):
            series(2 * k, 2, 1, 128 if i else 100)
    elif group < 8:
        for partial, level in zip(PARTIALS, DRAWBARS[row - 48]):
            sine(2 * partial, int(level) << 16)
    elif group == 8:
        series(2, 2, 2 if i else 8)
        series(a, 1, 1)
    elif group == 9:
        series(2, 1, 1 if i else 2)
        series(a, 2, 2 if i else 1)
    x = [v >> 16 for v in x]
    if group in (10, 14):
        width = FORMULA[72 + i + (8 if group == 14 else 0)]
        for n in range(128):
            if group == 14:
                x[n] = 1 << 24
            if (n + 1) & 127 >= width:
                x[n] = 0
    elif group == 11:
        x = [v * (128 - n) for n, v in enumerate(x)]
    return normalize(x)


def read_rows() -> list[list[int]]:
    samples = read_samples()
    rows = [samples[pos:pos + 132] for pos in range(0, SAMPLES, 132)]
    if any(row[128:] != row[:4] for row in rows):
        raise ValueError("unexpected wave guard")
    return [row[:128] for row in rows]


def eight_bit_source(row: list[int]) -> list[int]:
    # Undo the sum, then look for the peak level that makes every step an
    # integer. The mean is lost, so a few offsets are tried as well.
    steps = [row[(n + 4) & 127] - row[(n + 3) & 127] for n in range(128)]
    for peak in range(400, 520):
        for offset in range(16):
            x = [round(v * peak / 4096 + offset / 16) for v in steps]
            if normalize([v << 24 for v in x]) == row:
                return x
    raise ValueError("no 8-bit source")


def fold(rows: list[list[int]]) -> list[int]:
    data = []
    for r in SAMPLED_HALF:
        half = rows[r][4:68]
        if half != [rows[r][(3 - k) & 127] for k in range(64)]:
            raise ValueError(f"row {r} is not mirrored")
        data.extend(half)
    for r in EIGHT_BIT:
        data.extend(eight_bit_source(rows[r]))
    for r in EIGHT_BIT_SHORT:
        source = eight_bit_source(rows[r])
        if source[:64] != source[64:]:
            raise ValueError(f"row {r} does not repeat")
        data.extend(source[:64])
    return data


def unfold(data: list[int]) -> list[int]:
    sines = read_sines()
    generated = [calculate(r, sines) for r in range(120)] + powers(sines)
    samples = []
    for r in range(192):
        if r < len(generated):
            row = generated[r]
        elif r in SAMPLED_HALF:
            start = (r - SAMPLED_HALF.start) * 64
            half = data[start:start + 64]
            row = half[3::-1] + half + half[:3:-1]
        else:
            if r in EIGHT_BIT_SHORT:
                start = SHORT_START + EIGHT_BIT_SHORT.index(r) * 64
                source = 2 * data[start:start + 64]
            else:
                start = LONG_START + (r & 7) * 128
                source = data[start:start + 128]
                if r >= 184:
                    source = 2 * source[::2]
            row = normalize([v << 24 for v in source])
        samples.extend(row + row[:4])
    return samples


def crc(samples: list[int]) -> int:
    return zlib.crc32(struct.pack(f"<{len(samples)}h", *samples))


def include(packed: bytes, checksum: int) -> str:
    def rows(values, form="{}"):
        return ["  " + ", ".join(form.format(x) for x in values[i:i + 16]) + ","
                for i in range(0, len(values), 16)]
    levels = [sum(int(c) << 4 * i for i, c in enumerate(bars[:8])) for bars in DRAWBARS]
    return "\n".join([
        "/* Generated by tools/pack_plaits_waves.py; do not edit by hand. */",
        f"#define FM1_PLAITS_WAVES_PACKED_CRC32 UINT32_C(0x{checksum:08x})",
        f"#define FM1_PLAITS_WAVES_STORED_SAMPLES {STORED}u",
        "static const uint8_t fm1_waves_formula[] = {", *rows(FORMULA), "};",
        "static const uint32_t fm1_waves_drawbars[] = {", *rows(levels, "0x{:08x}"), "};",
        "static const uint8_t fm1_waves_top_drawbar[] = {",
        *rows([int(bars[8]) for bars in DRAWBARS]), "};",
        "static const uint8_t fm1_waves_packed[] = {", *rows(packed, "0x{:02x}"), "};",
    ]) + "\n"


def verify() -> tuple[int, int]:
    text = OUTPUT.read_text()
    body = re.search(r"fm1_waves_packed\[\] = \{(.*?)\};", text, re.S)
    if not body:
        raise ValueError("missing packed waves")
    packed = bytes(int(x, 16) for x in re.findall(r"0x([0-9a-f]{2})", body[1]))
    samples = read_samples()
    if text != include(packed, crc(samples)):
        raise ValueError("stale tables. Regenerate with --generate")
    actual = unfold(decode_delta(packed, STORED))
    if actual != samples:
        at = next(i for i, (a, b) in enumerate(zip(samples, actual)) if a != b)
        raise ValueError(f"row {at // 132} sample {at % 132}: {samples[at]} became {actual[at]}")
    return len(packed), crc(samples)


def generate() -> tuple[int, int]:
    OUTPUT.write_text(include(encode_delta(fold(read_rows())), crc(read_samples())))
    return verify()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--generate", action="store_true", help="regenerate the packed include")
    args = parser.parse_args()
    try:
        size, checksum = generate() if args.generate else verify()
    except (OSError, ValueError) as exc:
        raise SystemExit(str(exc)) from exc
    print(f"verified {SAMPLES} samples, packed={size} bytes, crc32={checksum:08x}")


if __name__ == "__main__":
    main()
