#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Print a device profile of build/profiles.json as compiler or build-script arguments.

    profile.py fm1|smk37 [--part common|tuned|all] [--format D|define-args|lines]

--format D            -DNAME=VALUE ...           (for a compiler command line; the default)
--format define-args  --define NAME=VALUE ...    (for JamesOS's tools/build.py)
--format lines        one NAME=VALUE per line
--part common is the set both units share, tuned the unit's own additions, all both (the default).
"""
import argparse
import json
from pathlib import Path


def load():
    return json.loads((Path(__file__).resolve().parent / "profiles.json").read_text(encoding="utf-8"))


def defines(profile, part="all"):
    data = load()
    if profile not in data["profiles"]:
        raise SystemExit("unknown profile %r: use one of %s" % (profile, ", ".join(sorted(data["profiles"]))))
    common = [*data["common"]["source"], *data["common"]["engines"]]
    tuned = list(data["profiles"][profile]["tuned"])
    return {"common": common, "tuned": tuned, "all": common + tuned}[part]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("profile")
    ap.add_argument("--part", choices=("common", "tuned", "all"), default="all")
    ap.add_argument("--format", choices=("D", "define-args", "lines"), default="D")
    a = ap.parse_args()
    items = defines(a.profile, a.part)
    if a.format == "D":
        print(" ".join("-D" + item for item in items))
    elif a.format == "define-args":
        print(" ".join("--define " + item for item in items))
    else:
        print("\n".join(items))


if __name__ == "__main__":
    main()
