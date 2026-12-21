#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Compare runtime section bytes, flags, relocations and external symbols."""
import argparse
from pathlib import Path
import re
import subprocess


def tool_output(tool, options, obj):
    return subprocess.check_output([tool, *options, str(obj.resolve())], text=True)


def runtime_record(obj, objdump, nm):
    sections = {}
    listing = tool_output(objdump, ["-h"], obj).splitlines()
    for line, flags in zip(listing, listing[1:]):
        match = re.match(r"\s+\d+\s+(\S+)\s+([\da-f]+)\s+\S+\s+\S+\s+\S+\s+(\S+)", line)
        if match and "ALLOC" in flags.strip().split(", "):
            name, size, alignment = match.groups()
            sections[name] = (size, alignment, flags.strip())

    contents = []
    included = False
    for line in tool_output(objdump, ["-s"], obj).splitlines():
        match = re.match(r"Contents of section (\S+):", line)
        if match:
            included = match[1] in sections
        if included and line.strip():
            contents.append(line)

    relocations = []
    included = False
    for line in tool_output(objdump, ["-r"], obj).splitlines():
        match = re.match(r"RELOCATION RECORDS FOR \[(\S+)\]:", line)
        if match:
            included = match[1] in sections
        if included and line.strip():
            relocations.append(line)

    symbols = tool_output(nm, ["-g", "-S", "-P"], obj)
    return sections, contents, relocations, symbols


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("rebuilt", type=Path)
    parser.add_argument("--objdump", default="arm-none-eabi-objdump")
    parser.add_argument("--nm", default="arm-none-eabi-nm")
    args = parser.parse_args()

    names = {
        "codebookd", "codec2_lean", "interp", "kiss_fft", "kiss_fftr", "lpc",
        "lsp", "pack", "phase", "postfilter", "quantise", "rx89_tables", "sine", "wave",
    }
    all_match = True
    for name in sorted(names):
        filename = name + ".o"
        reference = runtime_record(args.reference / filename, args.objdump, args.nm)
        rebuilt = runtime_record(args.rebuilt / filename, args.objdump, args.nm)
        if not reference[0] or not rebuilt[0]:
            raise SystemExit(f"No allocatable sections parsed for {filename}")
        problems = [
            label for label, old, new in zip(
                ("section metadata", "section bytes", "relocations", "external symbols"),
                reference, rebuilt
            ) if old != new
        ]
        print(f"{filename}: {', '.join(problems) if problems else 'match'}")
        all_match = all_match and not problems
    print("14/14 matching objects" if all_match else "Object comparison failed")
    return 0 if all_match else 1


if __name__ == "__main__":
    raise SystemExit(main())
