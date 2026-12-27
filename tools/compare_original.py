#!/usr/bin/env python3
"""Compare JamesOS with a local Plaits 1.2 source tree, including stmlib.

Run python3 tools/compare_original.py /path/to/eurorack (Plaits 1.2, e.g.
pichenettes/eurorack at f4cfa76 with its stmlib submodule). Temporary headers
avoid two zero-weight reads beyond the original tables. The default clock
is 44.1 kHz on both sides. --original-clock instead runs JamesOS at the
original module's clock. Neither checkout is modified. Non-finite values
and missing samples always fail.

The default checks every bit, including on switches with the FM click fix.
It also repeats the switches against the original shared workspace to
locate and count the effects of that fix. Use --shared-fm-buffer to make
even those differences fail. For comparisons with a JamesOS checkout, both
builds use the same voice adapter. --allow-rounding is only for diagnosing
older versions against Plaits 1.2.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def reference_headers(tree, tmp, original_clock=False):
    header = Path("plaits/dsp/dsp.h")
    text = (tree / header).read_text()
    for name, value in (("kSampleRate", "48000.0f"), ("kCorrectedSampleRate", "47872.34f")):
        pattern = rf"\b{name}\s*=\s*([^;]+);"
        values = re.findall(pattern, text)
        if len(values) != 1:
            raise ValueError(f"Expected one {name} definition in {tree / header}")
        if original_clock:
            if values[0].strip() != value:
                raise ValueError(f"Expected {name} = {value} in the original Plaits tree")
        else:
            text = re.sub(pattern, f"{name} = 44100.0f;", text)
    if not original_clock:
        (tmp / header).parent.mkdir(parents=True)
        (tmp / header).write_text(text)

    # Plaits fetches both neighbours even when the second has no weight.
    # At the last consonant and velocity 127 it lies outside the table.
    guards = [
        ("speech/lpc_speech_synth.h", "frames[frame_integral + 1],",
         "frames[frame_integral + (interpolate ? 1 : 0)],"),
        ("fm/dx_units.h", "stmlib::Interpolate(lut_cube_root, velocity, 16);",
         "velocity == 1.0f ? lut_cube_root[16] : "
         "stmlib::Interpolate(lut_cube_root, velocity, 16);"),
    ]
    for path, before, after in guards:
        header = Path("plaits/dsp") / path
        text = (tree / header).read_text()
        if text.count(before) != 1:
            raise ValueError(f"Expected the Plaits 1.2 lookup in {tree / header}")
        (tmp / header).parent.mkdir(parents=True, exist_ok=True)
        (tmp / header).write_text(text.replace(before, after))


def build(tree, tmp, original, fifo, *, exact=False, emit=False, original_clock=False):
    flags = ["c++", "-std=c++14", "-O2", "-ffp-contract=off", "-fwrapv",
             "-fno-rtti", "-fno-exceptions", "-fno-threadsafe-statics", "-DTEST"]
    sources = [ROOT / "tools/compare_original.cc", tree / "plaits/resources.cc"]
    sources += sorted((tree / "plaits/dsp").rglob("*.cc"))
    sources += [tree / "stmlib" / f for f in
                ("dsp/atan.cc", "dsp/units.cc", "utils/random.cc")]
    if original:
        reference_headers(tree, tmp, original_clock)
        flags += ["-DPLAITS_ORIGINAL", "-I", str(tmp)]
    else:
        package = tree.parent
        sources.append(package / "plaits_c_api.cc")
        flags += ["-I", str(package), "-include", str(package / "profiles/fm1_smk37.h"),
                  "-Dstmlib=plaits_stmlib", '-DPLAITS_PORT_HEADER="port/default/plaits_port.h"']
        if fifo:
            flags.append("-DFM1_PLAITS_DIRECT_OUTPUT=0")
        if original_clock:
            flags += ["-DPLAITS_ORIGINAL_CLOCK=1", "-DPLAITS_INTERNAL_SAMPLE_RATE=48000",
                      "-DFM1_AUDIO_RATE_HZ=48000u"]
    if exact:
        flags.append("-DPLAITS_COMPARE_EXACT")
    if emit and not original:
        flags.append("-DPLAITS_COMPARE_EMIT")
    flags += ["-I", str(tree)]

    def compile_one(item):
        index, source = item
        obj = tmp / f"{index}.o"
        subprocess.run([*flags, "-c", source, "-o", obj], check=True)
        return obj

    with ThreadPoolExecutor(max_workers=8) as pool:
        objects = list(pool.map(compile_one, enumerate(sources)))
    program = tmp / "compare"
    subprocess.run(["c++", *objects, "-o", program], check=True)
    return program


def compare(original, candidate, options):
    with subprocess.Popen([original, *options], stdout=subprocess.PIPE) as stream:
        try:
            result = subprocess.run([candidate, *options], stdin=stream.stdout)
        finally:
            stream.stdout.close()
        return result.returncode or stream.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path, help="Plaits 1.2 tree or JamesOS root")
    precision = parser.add_mutually_exclusive_group()
    precision.add_argument("--exact", action="store_true", default=True,
                           help="compare every bit (default)")
    precision.add_argument("--allow-rounding", action="store_false", dest="exact",
                           help="diagnose differences up to one 16-bit step")
    parser.add_argument("--fifo", action="store_true", help="exercise the fallback voice adapter")
    parser.add_argument("--original-clock", action="store_true",
                        help="use the original Plaits 1.2 clock on both sides")
    parser.add_argument("--shared-fm-buffer", action="store_true",
                        help="include other models' writes to the original FM buffer "
                             "in round trips (can cause large differences)")
    args = parser.parse_args()
    tree = args.reference.resolve()
    jamesos = (tree / "plaits_c_api.cc").is_file()
    if jamesos:
        if args.original_clock:
            parser.error("--original-clock requires the original Plaits 1.2 reference")
        if not args.exact:
            parser.error("Use --exact for a JamesOS Plaits checkout")
        if args.shared_fm_buffer:
            parser.error("--shared-fm-buffer requires the original Plaits 1.2 reference")
        if not all((tree / f).is_file() for f in (
                "profiles/fm1_smk37.h",
                "upstream/plaits/dsp/voice.cc", "upstream/stmlib/stmlib.h")):
            parser.error("Provide a JamesOS Plaits checkout for --exact")
        tree /= "upstream"
    elif not (tree / "plaits/dsp/voice.cc").is_file() or not (tree / "stmlib/stmlib.h").is_file():
        parser.error("Provide a Plaits 1.2 checkout with its stmlib submodule")
    with tempfile.TemporaryDirectory() as tmp:
        ref = Path(tmp) / "original"
        dut = Path(tmp) / "jamesos"
        dut.mkdir()
        if jamesos:
            ref.mkdir()
        try:
            original = build(tree, ref, not jamesos, args.fifo, emit=True,
                             original_clock=args.original_clock)
        except ValueError as exc:
            parser.error(str(exc))
        candidate = build(ROOT / "upstream", dut, False, args.fifo, exact=args.exact,
                          original_clock=args.original_clock)
        options = ["--shared-fm-buffer"] if args.shared_fm_buffer else []
        status = compare(original, candidate, options)
        if status or jamesos or not args.exact or args.shared_fm_buffer:
            return status
        return compare(original, candidate, ["--audit-fm-switches"])


if __name__ == "__main__":
    raise SystemExit(main())
