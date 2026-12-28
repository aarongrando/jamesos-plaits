#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Print a device profile (build/profiles.json) as compiler or build-script arguments.

    profile.py fm1|smk37 [--format D|define-args|lines|header]

--format D            -DNAME=VALUE ...           (for a compiler command line; the default)
--format define-args  --define NAME=VALUE ...    (for JamesOS's tools/build.py)
--format lines        one NAME=VALUE per line
--format header       the path of the profile's header, relative to the package

The header is the source: a firmware normally includes it. The printed forms are for
build systems that cannot, and for host tests.
"""
import argparse
import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def load():
    return json.loads((ROOT / "build" / "profiles.json").read_text(encoding="utf-8"))


def header(profile):
    data = load()
    if profile not in data["profiles"]:
        raise SystemExit("unknown profile %r: use one of %s" % (profile, ", ".join(sorted(data["profiles"]))))
    return data["profiles"][profile]["header"]


def defines(profile):
    text = (ROOT / header(profile)).read_text(encoding="utf-8")
    # Join continued lines first. Product-specific switches in this header
    # have a positive BR_PRODUCT_* condition just above their definition.
    text = text.replace("\\\n", " ")
    items = []
    for condition, name, value in re.findall(
            r"^(?:#if (.*)\n)?#define (\w+)[ \t]+(\S+)", text, re.M):
        products = re.findall(r"\bBR_PRODUCT_(\w+)", condition)
        if not products or profile.upper() in products:
            items.append(f"{name}={value}")
    return items


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("profile")
    ap.add_argument("--format", choices=("D", "define-args", "lines", "header"), default="D")
    a = ap.parse_args()
    if a.format == "header":
        print(header(a.profile))
        return
    items = defines(a.profile)
    if a.format == "D":
        print(" ".join("-D" + item for item in items))
    elif a.format == "define-args":
        print(" ".join("--define " + item for item in items))
    else:
        print("\n".join(items))


if __name__ == "__main__":
    main()
