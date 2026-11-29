#!/usr/bin/env python3
"""The code manifest of .ram_text: one linker input-section pattern per function that must run from SRAM
(_plan/decision-placement-20261129.md in MARV-V2-drivers, increments I0 and I1). memory.x INCLUDEs it, then sram-keep.x.

Usage: tools/place.py --write (--build <name>:<elf>[:<map>])... [--manifest <file>]
       tools/place.py --check <elf> [--map <map>] [--manifest <file>] [--keep <file>]

  --write   writes the manifest (default memory-ram-code.x, next to memory.x): the union, over the builds given, of one
            `*(.text.<section>*)` line per function of the core-1 closure (without its panic terminals) and of the
            XIP-off closure, tools/check-ram-code.py's `reach`; each build's link map defaults to <elf>.map (build.rs
            writes it). Every crate disambiguator `Cs<hash>_` is written `Cs*_`: Cargo features change the hashes, so
            one line serves every feature build. Sorted, under a header that names each build (its features) and its
            ELF's sha256. Give it the positive builds only (docs/resources.md lists them), never a negative control.
  --check   exit 1 when, for this build: a closure function's input section matches no line of the manifest or of
            sram-keep.x (it would be in flash); a sram-keep.x line matches no input section (stale); the over-capture
            exceeds 2 048 B; or the manifest is not sorted and unique.
The over-capture: input sections of the link a manifest line matches that hold no closure function and that no
sram-keep.x line matches (the trailing `*` absorbs `.llvm.<n>` suffixes, and also longer names).

The section of each function comes from the map, not from its symbol: a function rustc merged into another keeps the
other's section. Functions of the closures located in .data (the XIP-off routines) and the linker's thunks have no
.text input section and get no line. Exit 0 ok, 1 --check fails, 2 tool error.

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
KEEP = os.path.join(os.path.dirname(HERE), "sram-keep.x")
DISAMBIGUATOR = re.compile(r"Cs[0-9A-Za-z]+_(?=[0-9])")
OVER_MAX = 2048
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
    """(patterns, stats, ins): {pattern: set of input-section indices holding closure functions}, what was left out,
    and the map's input sections."""
    ins, outs = crc.read_map(map_path)
    for n, s in elf.secs.items():
        if n in outs and s["size"] and outs[n] != (s["vma"], s["size"]):
            fail(f"{map_path}: section {n} is {outs[n][1]} B at {outs[n][0]:#x} there, {s['size']} B at {s['vma']:#x} in the ELF (stale map?)")
    starts = [r[0] for r in ins]
    pats = {}  # pattern -> set of input-section indices holding closure functions
    forms = {}  # demangled function -> its pattern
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
        p = f"*(.text.{DISAMBIGUATOR.sub('Cs*_', m.group(1))}*)"
        pats.setdefault(p, set()).add(i)
        forms[elf.funcs[f][2]] = p
    stats = dict(
        funcs=len(funcs),
        code=sum(elf.funcs[f][0] for f in funcs),
        sections=len(set().union(*pats.values())) if pats else 0,
        skipped=skipped,
        forms=forms,
    )
    stats["section_bytes"] = sum(ins[i][1] for i in set().union(*pats.values())) if pats else 0
    return pats, stats, ins


def globs(lines):
    """One compiled regex for the input-section names a list of `*(<glob>)` lines matches (None for no line)."""
    return re.compile("|".join(f"(?:{fnmatch.translate(p[2:-1])})" for p in lines)) if lines else None


def over_capture(ins, own, lines, keep):
    """[(size, section)]: the .text input sections the lines match, outside `own` and outside what `keep` matches."""
    g, k = globs(lines), globs(keep)
    return [
        (size, sec)
        for i, (vma, size, archive, member, sec) in enumerate(ins)
        if i not in own and sec.startswith(".text.") and g and g.match(sec) and not (k and k.match(sec))
    ]


def read_manifest(path):
    try:
        text = open(path).read()
    except OSError as e:
        fail(f"{path}: {e}")
    return [m.group(0).strip() for m in map(LINE.match, text.splitlines()) if m]


def main():
    args = sys.argv[1:]
    opts = {"--map": None, "--manifest": MANIFEST, "--keep": KEEP}
    builds = []
    while "--build" in args:
        i = args.index("--build")
        if i + 1 >= len(args):
            fail("--build needs <name>:<elf>[:<map>]")
        parts = args[i + 1].split(":")
        if len(parts) not in (2, 3) or not all(parts):
            fail(f"--build {args[i + 1]}: <name>:<elf>[:<map>] wanted")
        builds.append((parts[0], parts[1], parts[2] if len(parts) == 3 else parts[1] + ".map"))
        del args[i : i + 2]
    for k in list(opts):
        if k in args:
            i = args.index(k)
            if i + 1 >= len(args):
                fail(f"{k} needs a file")
            opts[k] = args[i + 1]
            del args[i : i + 2]
    modes = [a for a in args if a in ("--write", "--check")]
    args = [a for a in args if a not in ("--write", "--check")]
    usage = ("usage: tools/place.py --write (--build <name>:<elf>[:<map>])... [--manifest <file>] | "
             "--check <elf> [--map <map>] [--manifest <file>] [--keep <file>]")
    if len(modes) != 1 or (modes[0] == "--write" and (args or not builds)) or (modes[0] == "--check" and (builds or len(args) != 1)):
        fail(usage)
    manifest = opts["--manifest"]
    keep = read_manifest(opts["--keep"])
    if modes[0] == "--write":
        union, per, forms = set(), [], {}
        for name, path, map_path in builds:
            elf, core1, xoff = closure(path)
            pats, st, ins = manifest_lines(elf, core1 | xoff, map_path)
            sha = hashlib.sha256(open(path, "rb").read()).hexdigest()
            print(f"place: build {name}: {path} (sha256 {sha[:16]})")
            print(f"  closure: {st['funcs']} functions ({st['code']} B): core 1 {len(core1)}, XIP-off {len(xoff)}, both {len(core1 & xoff)}")
            print(f"  lines {len(pats)}: {st['sections']} input sections, {st['section_bytes']} B; no line: "
                  + ", ".join(f"{len(v)} {k}" for k, v in st["skipped"].items()))
            for fn, p in st["forms"].items():
                forms.setdefault(fn, set()).add(p)
            union |= set(pats)
            per.append((name, path, map_path, sha, len(pats), set().union(*pats.values()) if pats else set(), ins))
        lines = sorted(union)
        for name, path, map_path, sha, n, own, ins in per:
            over = over_capture(ins, own, lines, keep)
            print(f"  build {name}: over-capture of the union {len(over)} input sections, {sum(s for s, _ in over)} B")
        variants = sorted(fn for fn, ps in forms.items() if len(ps) > 1)
        print(f"  union: {len(lines)} lines; functions with more than one line form across the builds: {len(variants)}")
        for fn in variants[:20]:
            print(f"    {fn[:120]}")
        with open(manifest, "w") as f:
            f.write(
                "/* GENERATED by tools/place.py --write: do not edit; regenerate, and review the diff.\n"
                " * The union over the builds below of the core-1 closure and the XIP-off closure (tools/check-ram-code.py):\n"
                " * one input-section pattern per function, crate hashes written Cs*_; positive builds only.\n"
            )
            for name, path, map_path, sha, n, own, ins in per:
                f.write(f" * build {name}: ELF sha256 {sha}, {n} lines\n")
            f.write(f" * {len(lines)} lines; {len(variants)} functions with more than one line form. */\n")
            for p in lines:
                f.write(p + "\n")
        print(f"  wrote {manifest}")
        return 0
    path = args[0]
    map_path = opts["--map"] or path + ".map"
    have = read_manifest(manifest)
    elf, core1, xoff = closure(path)
    pats, st, ins = manifest_lines(elf, core1 | xoff, map_path)
    sha = hashlib.sha256(open(path, "rb").read()).hexdigest()
    own = set().union(*pats.values()) if pats else set()
    print(f"place: {path} (sha256 {sha[:16]})")
    print(f"  closure: {st['funcs']} functions ({st['code']} B): core 1 {len(core1)}, XIP-off {len(xoff)}, both {len(core1 & xoff)}")
    print(f"  {st['sections']} input sections, {st['section_bytes']} B; no line needed: "
          + ", ".join(f"{len(v)} {k}" for k, v in st["skipped"].items()))
    g = globs(have + keep)
    uncovered = sorted((ins[i][1], ins[i][4]) for i in own if not (g and g.match(ins[i][4])))
    stale = [k for k in keep if not any(globs([k]).match(r[4]) for r in ins)]
    over = over_capture(ins, own, have, keep)
    kg = globs(keep)
    kept = [(r[1], r[4]) for i, r in enumerate(ins) if i not in own and r[4].startswith(".text.") and kg and kg.match(r[4])]
    over_b = sum(s for s, _ in over)
    print(f"  manifest {len(have)} lines, sram-keep.x {len(keep)} lines ({len(kept)} input sections, {sum(s for s, _ in kept)} B)")
    print(f"  over-capture: {len(over)} input sections, {over_b} B (at most {OVER_MAX})")
    for size, sec in sorted(over, reverse=True)[:20]:
        print(f"    {size:6d} {sec[:120]}")
    bad = []
    if uncovered:
        bad.append(f"{len(uncovered)} closure input sections ({sum(s for s, _ in uncovered)} B) match no line: they are in flash")
    if stale:
        bad.append(f"{len(stale)} sram-keep.x lines match no input section (stale)")
    if over_b > OVER_MAX:
        bad.append(f"over-capture {over_b} B > {OVER_MAX} B")
    if have != sorted(set(have)):
        bad.append("the manifest is not sorted and unique")
    if not bad:
        print(f"  PASS: every closure function is in a line of {os.path.basename(manifest)} or {os.path.basename(opts['--keep'])}")
        return 0
    print("  FAIL: " + "; ".join(bad) + "; run tools/place.py --write (docs/resources.md)")
    for size, sec in uncovered[:40]:
        print(f"    no line {size:6d} {sec[:120]}")
    for k in stale:
        print(f"    stale   {k[:120]}")
    return 1


if __name__ == "__main__":
    sys.exit(main())
