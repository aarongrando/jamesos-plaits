#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Check R3 profiles and the flags emitted by a mounted or specified JamesOS tree."""
import importlib.util
import json
import os
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
DEFAULT = ROOT / "build/pi32v2.json"
LEGACY = ROOT / "build/pi32v2-23.1.6.json"


def firmware_root():
    if "JAMESOS_ROOT" in os.environ:
        return Path(os.environ["JAMESOS_ROOT"]).resolve()
    if ROOT.name == "plaits" and ROOT.parent.name == "firmware":
        return ROOT.parents[1]
    return None


class R3Profiles(unittest.TestCase):
    def test_profiles(self):
        for path in (DEFAULT, LEGACY):
            with self.subTest(profile=path.name):
                profile = json.loads(path.read_text())
                self.assertEqual(profile["cpu"], "r3")
                self.assertEqual(profile["dsp_optimization"], "-O3")
                self.assertTrue(profile["dsp_fp_flags"])
                self.assertTrue(profile["source_options"])
                for source, options in profile["source_options"].items():
                    self.assertTrue((ROOT / source).is_file(), source)
                    self.assertEqual(options[-1], "-post-RA-scheduler", source)
                    self.assertEqual(len(set(options)), len(options), source)
                    if path == LEGACY:
                        self.assertFalse(any(opt.startswith("-pi32v2-enable-pair-sched")
                                             for opt in options), source)

    def test_jamesos_flags(self):
        root = firmware_root()
        if root is None:
            self.skipTest("Set JAMESOS_ROOT to compare against JamesOS")
        script = root / "tools/build.py"
        self.assertTrue(script.is_file(), f"Missing JamesOS build script at {script}")
        spec = importlib.util.spec_from_file_location("jamesos_build", script)
        build = importlib.util.module_from_spec(spec)
        with patch.object(sys, "path", sys.path.copy()):
            spec.loader.exec_module(build)

        profile = json.loads(DEFAULT.read_text())
        self.assertEqual(profile["dsp_optimization"], "-" + build.DSP_OPT)
        self.assertEqual(profile["dsp_fp_flags"], build.DSP_RELAXED_FP_FLAGS)
        # The kit wrapper and target-specific size and unroll overrides live outside
        # this shared schedule. Compare the ordered compiler arguments for every
        # package unit, including units with no special flags on either side.
        sources = {build.plaits_relative(src) for src in build.PLAITS_CPP
                   if src != build.PLAITS_KIT_CPP}
        scheduled = {"upstream/plaits/dsp/" + key for key in build.PLAITS_SCHEDULE}
        self.assertFalse((scheduled | profile["source_options"].keys()) - sources)
        with patch.object(build, "llvm_toolchain", return_value=True):
            for source in sorted(sources):
                with self.subTest(source=source):
                    options = profile["source_options"].get(source, [])
                    expected = [arg for option in options for arg in ("-mllvm", option)]
                    self.assertEqual(expected, build.plaits_source_dsp_flags([], source, False))


if __name__ == "__main__":
    unittest.main()
