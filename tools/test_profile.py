#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Compare the switches build/profile.py prints with those the header sets for each product."""
import os
from pathlib import Path
import re
import subprocess
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
PRODUCTS = {"fm1": "BR_PRODUCT_FM1", "smk37": "BR_PRODUCT_SMK37"}


def printed(profile, *args):
    return subprocess.check_output(
        [sys.executable, "build/profile.py", profile, *args], cwd=ROOT, text=True).rstrip("\n")


def preprocessed(product, *args):
    """NAME=VALUE for each macro, in definition order. Nothing is compiled."""
    text = subprocess.check_output(
        [os.environ.get("HOST_CC", "cc"), "-E", "-dD", "-x", "c", f"-D{product}=1",
         "-DFM1_TOOLCHAIN_PI32V2_LLVM=1", *args, os.devnull], cwd=ROOT, text=True)
    return [f"{name}={value}" for name, value in re.findall(r"^#define (\S+) (.+)$", text, re.M)]


class ProfileTest(unittest.TestCase):
    def test_printed_switches_match_header(self):
        for profile, product in PRODUCTS.items():
            with self.subTest(profile=profile):
                header = printed(profile, "--format", "header")
                self.assertEqual(header, "profiles/fm1_smk37.h")
                before = set(preprocessed(product))
                expected = [item for item in preprocessed(product, "-include", header)
                            if item not in before]
                self.assertTrue(expected)
                self.assertEqual(printed(profile, "--format", "lines").splitlines(), expected)
                flags = " ".join("-D" + item for item in expected)
                self.assertEqual(printed(profile), flags)
                self.assertEqual(printed(profile, "--format", "D"), flags)
                self.assertEqual(printed(profile, "--format", "define-args"),
                                 " ".join("--define " + item for item in expected))


if __name__ == "__main__":
    unittest.main()
