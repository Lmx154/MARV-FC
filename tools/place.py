#!/usr/bin/env python3
"""The code manifest of .ram_text: one linker input-section pattern per function that must run from SRAM
(_plan/decision-placement-20261129.md in MARV-V2-drivers, increment I0).

Usage: tools/place.py (--write | --check) <elf> [--map <map>] [--manifest <file>]

  --write   writes the manifest (default memory-ram-code.x, next to memory.x) from the ELF and its link map
            (default <elf>.map, written by build.rs): one `*(.text.<section>*)` line per function of the core-1
            closure (without its panic terminals) and of the XIP-off closure, tools/check-ram-code.py's `reach`;
            sorted, under a header that names the ELF and its sha256.
  --check   exit 1 when the manifest's lines differ from what --write would write (the header aside).
Both print the closure, the lines, and the over-capture: input sections of the link that a line matches but that hold
no closure function (the trailing `*` absorbs `.llvm.<n>` suffixes, and also longer names).

The section of each function comes from the map, not from its symbol: a function rustc merged into another keeps the
other's section. Functions of the closures located in .data (the XIP-off routines) and the linker's thunks have no
.text input section and get no line. Exit 0 ok, 1 --check differs, 2 tool error.

Needs python3 (stdlib only) and arm-none-eabi-binutils, as check-ram-code.py.
"""

import sys

sys.dont_write_bytecode = True
import bisect
import fnmatch
import hashlib
import importlib.util
import os
import re

HERE = os.path.dirname(os.path.abspath(__file__))
_spec = importlib.util.spec_from_file_location("check_ram_code", os.path.join(HERE, "check-ram-code.py"))
crc = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(crc)

MANIFEST = os.path.join(os.path.dirname(HERE), "memory-ram-code.x")
LINE = re.compile(r"^\s*\*\((\S+)\)\s*$")


def fail(msg):
    print(f"place: ERROR: {msg}", file=sys.stderr)
    sys.exit(2)


def closure(path):
    """The functions of the core-1 closure (data roots included, panic terminals not) and of the XIP-off closure."""
    elf = crc.Elf(path)
    calls, drefs, _ = crc.scan_code(elf, path)
    _, parent, _, _, terms = crc.reach(elf, calls, drefs)
    _, dparent, _, _, dterms = crc.reach(elf, calls, drefs, roots=[], droots=crc.data_roots(elf))
    _, xparent, _, _, _ = crc.reach(elf, calls, drefs, roots=crc.xip_off_roots(elf), terminal=None)
    core1 = (set(parent) - terms) | (set(dparent) - dterms)
    return elf, core1, set(xparent)


def manifest_lines(elf, funcs, map_path):
    """(lines, stats): the sorted patterns, and what was left out and over-captured."""
    ins, outs = crc.read_map(map_path)
    for n, s in elf.secs.items():
        if n in outs and s["size"] and outs[n] != (s["vma"], s["size"]):
            fail(f"{map_path}: section {n} is {outs[n][1]} B at {outs[n][0]:#x} there, {s['size']} B at {s['vma']:#x} in the ELF (stale map?)")
    starts = [r[0] for r in ins]
    pats = {}  # pattern -> set of input-section indices holding closure functions
    skipped = {"in .data": [], "linker thunk": []}
    for f in sorted(funcs):
        i = bisect.bisect_right(starts, f) - 1
        if i < 0 or not (f < ins[i][0] + ins[i][1]):
            fail(f"{f:#x} {elf.funcs[f][2]}: in no input section of {map_path}")
        vma, size, archive, member, sec = ins[i]
        if elf.sec_of(f) == ".data" and sec.startswith(".data"):
            skipped["in .data"].append(f)
            continue
        if archive == "<internal>":
            skipped["linker thunk"].append(f)
            continue
        m = re.match(r"^\.text\.([A-Za-z0-9_$.]+?)(?:\.llvm\.\d+)?$", sec)
        if not m:
            fail(f"{elf.funcs[f][2]}: input section {sec} of {archive}({member}) has no function name to match")
        pats.setdefault(f"*(.text.{m.group(1)}*)", set()).add(i)
    # Over-capture: every input section of the link a pattern matches, outside the sections of the closure.
    own = set().union(*pats.values()) if pats else set()
    over = {}
    globs = [(p, p[2:-1]) for p in pats]
    for i, (vma, size, archive, member, sec) in enumerate(ins):
        if i in own or not sec.startswith(".text."):
            continue
        for p, g in globs:
            if fnmatch.fnmatchcase(sec, g):
                over[i] = p
                break
    stats = dict(
        funcs=len(funcs),
        code=sum(elf.funcs[f][0] for f in funcs),
        sections=len(own),
        section_bytes=sum(ins[i][1] for i in own),
        skipped=skipped,
        over=[(ins[i][1], ins[i][4], p) for i, p in sorted(over.items())],
    )
    return sorted(pats), stats


def read_manifest(path):
    try:
        text = open(path).read()
    except OSError as e:
        fail(f"{path}: {e}")
    return [m.group(0).strip() for m in map(LINE.match, text.splitlines()) if m]


def main():
    args = sys.argv[1:]
    opts = {"--map": None, "--manifest": MANIFEST}
    for k in list(opts):
        if k in args:
            i = args.index(k)
            if i + 1 >= len(args):
                fail(f"{k} needs a file")
            opts[k] = args[i + 1]
            del args[i : i + 2]
    modes = [a for a in args if a in ("--write", "--check")]
    args = [a for a in args if a not in ("--write", "--check")]
    if len(modes) != 1 or len(args) != 1:
        fail("usage: tools/place.py (--write | --check) <elf> [--map <map>] [--manifest <file>]")
    path, mode = args[0], modes[0]
    map_path = opts["--map"] or path + ".map"
    elf, core1, xoff = closure(path)
    lines, st = manifest_lines(elf, core1 | xoff, map_path)
    sha = hashlib.sha256(open(path, "rb").read()).hexdigest()
    print(f"place: {path} (sha256 {sha[:16]})")
    print(f"  closure: {st['funcs']} functions ({st['code']} B): core 1 {len(core1)}, XIP-off {len(xoff)}, both {len(core1 & xoff)}")
    print(f"  lines {len(lines)}: {st['sections']} input sections, {st['section_bytes']} B; no line: "
          + ", ".join(f"{len(v)} {k}" for k, v in st["skipped"].items()))
    print(f"  over-capture: {len(st['over'])} more input sections, {sum(s for s, _, _ in st['over'])} B")
    for size, sec, p in sorted(st["over"], reverse=True)[:20]:
        print(f"    {size:6d} {sec[:110]}  (by {p[:60]})")
    manifest = opts["--manifest"]
    if mode == "--write":
        with open(manifest, "w") as f:
            f.write(
                "/* GENERATED by tools/place.py --write: do not edit; regenerate, and review the diff.\n"
                f" * From the ELF {os.path.basename(path)}, sha256 {sha}, and its link map.\n"
                f" * The core-1 closure and the XIP-off closure (tools/check-ram-code.py): {st['funcs']} functions, {st['code']} B;\n"
                f" * one input-section pattern per function, {len(lines)} lines. */\n"
            )
            for p in lines:
                f.write(p + "\n")
        print(f"  wrote {manifest}")
        return 0
    have = read_manifest(manifest)
    missing = sorted(set(lines) - set(have))
    extra = sorted(set(have) - set(lines))
    dup = len(have) - len(set(have))
    if not (missing or extra or dup or have != sorted(have)):
        print(f"  PASS: {manifest} is the closure ({len(have)} lines)")
        return 0
    print(f"  FAIL: {manifest} is not the closure: {len(missing)} lines missing, {len(extra)} extra, {dup} repeated"
          + ("" if have == sorted(have) else ", not sorted") + "; run tools/place.py --write")
    for p in missing[:40]:
        print(f"    missing {p}")
    for p in extra[:40]:
        print(f"    extra   {p}")
    return 1


if __name__ == "__main__":
    sys.exit(main())
