#!/usr/bin/env python3
"""The code manifest of .ram_text: one linker input-section pattern per function that must run from SRAM
(_plan/decision-placement-20261129.md in MARV-V2-drivers, increments I0 and I1). memory.x INCLUDEs it, then sram-keep.x.
And its constants by archive (I3, R3'): the archives whose `.rodata` stays in .ram_text; memory.x INCLUDEs that after the code.

Usage: tools/place.py --write (--build <name>:<elf>[:<map>])... [--manifest <file>] [--rodata <file>]
       tools/place.py --check <elf> [--map <map>] [--manifest <file>] [--keep <file>] [--rodata <file>] [--est NAME]

  --write   writes the manifest (default memory-ram-code.x, next to memory.x): the union, over the builds given, of one
            `*(.text.<section>*)` line per function of the core-1 closure (without its panic terminals) and of the
            XIP-off closure, tools/check-ram-code.py's `reach`; each build's link map defaults to <elf>.map (build.rs
            writes it). Every crate disambiguator `Cs<hash>_` is written `Cs*_`: Cargo features change the hashes, so
            one line serves every feature build. Sorted, under a header that names each build (its features) and its
            ELF's sha256. Give it the positive builds only (docs/resources.md lists them), never a negative control.
            A build named with a feature est-<NAME> takes the data roots of tools/cores.toml [est.<NAME>], another
            [est] default; --check takes them from --est NAME (as tools/check-ram-code.py).
  --check   exit 1 when, for this build: a closure function's input section matches no line of the manifest or of
            sram-keep.x (it would be in flash); a sram-keep.x line matches no input section (stale); the over-capture
            exceeds 2 048 B; or the manifest is not sorted and unique.
The over-capture: input sections of the link a manifest line matches that hold no closure function and that no
sram-keep.x line matches (the trailing `*` absorbs `.llvm.<n>` suffixes, and also longer names).

The rodata archive set (default memory-ram-rodata.x, next to memory.x), one `<file pattern>(.rodata .rodata.*)` line per
archive: every input file (an rlib, or the binary crate's objects) that owns a function of the core-1 closure (data
roots included, panic terminals not) or of the XIP-off closure, or a constant those closures reach; plus fw_settings
(KEPT: in SRAM, measured at I5). A reached constant in a merged section (the linker's `<internal>` `.rodata.str1.1`, `.cst*`)
belongs to the archive of whatever refers to it (the function that forms its address, or the object holding a pointer
to it): the linker keeps each output section's merged strings apart, so it lies where its referrer's archive's
constants go. Every other archive's constants go to cortex-m-rt's `.rodata` in flash.
  --write   also writes it: the union over the builds, sorted, KEPT lines last.
  --check   also exit 1 when, for this build: an archive of the set has no line (its constants are in flash); the
            lines name archives outside the set holding more than 2 048 B of constants; a `.rodata` input section of the
            link map lies on the wrong side (an archive of the lines outside .ram_text, another archive inside); or the
            lines are not sorted and unique.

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
RODATA = os.path.join(os.path.dirname(HERE), "memory-ram-rodata.x")
# Archives whose constants stay in SRAM though no closure needs them, with the reason.
KEPT = {"*/libfw_settings-*.rlib:*": "fw_settings: kept in SRAM by placement I5 (R3'-b): in flash, a cold TABLE lengthens store::with's critical section, spinlock 31, which core 1 takes too (docs/resources.md)"}
RLINE = re.compile(r"^\s*(\S+)\(\.rodata \.rodata\.\*\)\s*$")
DISAMBIGUATOR = re.compile(r"Cs[0-9A-Za-z]+_(?=[0-9])")
OVER_MAX = 2048
LINE = re.compile(r"^\s*\*\((\S+)\)\s*$")


def fail(msg):
    print(f"place: ERROR: {msg}", file=sys.stderr)
    sys.exit(2)


def closures(path):
    """closure()'s three, and the address constants each function forms and the data extents of the three closures."""
    elf = crc.Elf(path)
    calls, drefs, _ = crc.scan_code(elf, path)
    _, parent, _, seen, terms = crc.reach(elf, calls, drefs)
    _, dparent, _, dseen, dterms = crc.reach(elf, calls, drefs, roots=[], droots=crc.data_roots(elf))
    _, xparent, _, xseen, _ = crc.reach(elf, calls, drefs, roots=crc.xip_off_roots(elf), terminal=None)
    core1 = (set(parent) - terms) | (set(dparent) - dterms)
    return elf, core1, set(xparent), drefs, {**seen, **dseen, **xseen}


def closure(path):
    """The functions of the core-1 closure (data roots included, panic terminals not) and of the XIP-off closure."""
    elf, core1, xoff, _, _ = closures(path)
    return elf, core1, xoff


def archive_pattern(archive):
    """The linker file pattern of an input file of the map: `*/lib<crate>-*.rlib:*` for an rlib's members,
    `*/<crate>-*.rcgu.o` for the binary crate's objects (the hash changes with the features)."""
    base = archive.rsplit("/", 1)[-1]
    m = re.match(r"^lib([A-Za-z0-9_]+)-[0-9a-f]{16}\.rlib$", base)
    if m:
        return f"*/lib{m.group(1)}-*.rlib:*"
    m = re.match(r"^([A-Za-z0-9_]+)-[0-9a-f]{16}\.[A-Za-z0-9_]+\.[0-9a-f]+-cgu\.\d+\.rcgu\.o$", base)
    if m:
        return f"*/{m.group(1)}-*.rcgu.o"
    fail(f"input file {archive}: neither an rlib nor an object of the binary crate")


def rodata_set(elf, funcs, drefs, seen, ins):
    """{file pattern: the first reason} of the archives whose constants stay in SRAM (the module docstring), KEPT
    included; and the merged-section constants reached, with the patterns of their referrers."""
    starts = [r[0] for r in ins]

    def at(a):
        i = bisect.bisect_right(starts, a) - 1
        return ins[i] if i >= 0 and a < ins[i][0] + ins[i][1] else None

    def merged(r):
        return r is not None and r[2] == "<internal>" and r[4].startswith(".rodata")

    names = {a: n for n, starts_ in elf.onames.items() for a in starts_}
    why = {}

    def add(r, reason):
        if r is not None and r[2] != "<internal>":
            why.setdefault(archive_pattern(r[2]), reason)

    for f in sorted(funcs):
        r = at(f)
        if r is None:
            fail(f"{f:#x} {elf.funcs[f][2]}: in no input section of the map")
        add(r, f"function {elf.funcs[f][2]}")
    for lo in sorted(seen):
        r = at(lo)
        if r is not None and r[4].startswith(".rodata"):
            add(r, f"constant {names.get(lo, hex(lo))}")
    refs = {}  # merged-section constant -> patterns of its referrers
    for f in sorted(funcs):
        for v in sorted(drefs[f]):
            if merged(at(v)):
                add(at(f), f"merged constant {v:#x} formed in {elf.funcs[f][2]}")
                if at(f)[2] != "<internal>":
                    refs.setdefault(v, set()).add(archive_pattern(at(f)[2]))
    for lo in sorted(seen):
        r = at(lo)
        for a in range((lo + 3) & ~3, lo + seen[lo] - 3, 4):
            w = elf.word(a)
            if w is not None and merged(at(w)):
                add(r, f"merged constant {w:#x} pointed to from {names.get(lo, hex(lo))}")
                if r is not None and r[2] != "<internal>":
                    refs.setdefault(w, set()).add(archive_pattern(r[2]))
    for lo in sorted(seen):
        if merged(at(lo)) and not any(lo <= v < lo + seen[lo] for v in refs):
            fail(f"reached merged constant {lo:#x}: no referrer found, so no archive to keep it in SRAM")
    for p, reason in KEPT.items():
        why.setdefault(p, reason)
    return why, refs


def rodata_layout(ins, outs, lines):
    """The `.rodata` input sections of the map by side: [(size, input file, in .ram_text, matched by a line)] for the
    archives' sections, and the merged (`<internal>`) bytes {in .ram_text: bytes}."""
    if ".ram_text" not in outs:
        fail("the map has no .ram_text output section")
    lo, size = outs[".ram_text"]
    g = globs_files(lines)
    rows, merged = [], {True: 0, False: 0}
    for vma, sz, archive, member, sec in ins:
        if not sec.startswith(".rodata"):
            continue
        inside = lo <= vma < lo + size
        if archive == "<internal>":
            merged[inside] += sz
            continue
        name = archive + (":" + member if member else "")
        rows.append((sz, name, inside, bool(g and g.match(name))))
    return rows, merged


def globs_files(lines):
    """One compiled regex for the input files (`<archive>:<member>` or `<object>`) a list of file patterns matches."""
    return re.compile("|".join(f"(?:{fnmatch.translate(p)})" for p in lines)) if lines else None


def read_rodata(path):
    try:
        text = open(path).read()
    except OSError as e:
        fail(f"{path}: {e}")
    return [m.group(1) for m in map(RLINE.match, text.splitlines()) if m]


def write_rodata(path, union, per):
    main_lines = sorted(p for p in union if p not in KEPT)
    with open(path, "w") as f:
        f.write(
            "/* GENERATED by tools/place.py --write: do not edit; regenerate, and review the diff.\n"
            " * The constants that stay in .ram_text (SRAM), by archive (placement I3, R3'): every rlib, or the binary crate's\n"
            " * objects, that owns a function of the core-1 closure (data roots included) or of the XIP-off closure, or a\n"
            " * constant those closures reach; the union over the builds below, positive builds only. memory.x INCLUDEs it in\n"
            " * .ram_text after the code; every other archive's constants go to .rodata in flash (cortex-m-rt's link.x).\n"
        )
        for name, sha, n in per:
            f.write(f" * build {name}: ELF sha256 {sha}, {n} archives\n")
        f.write(f" * {len(main_lines)} archives from the closures, {len(KEPT)} kept. */\n")
        for p in main_lines:
            f.write(p + "(.rodata .rodata.*)\n")
        for p, reason in KEPT.items():
            f.write(f"/* KEPT, not from the closures: {reason}. */\n{p}(.rodata .rodata.*)\n")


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
    opts = {"--map": None, "--manifest": MANIFEST, "--keep": KEEP, "--rodata": RODATA}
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
    if "--est" in args:
        i = args.index("--est")
        if i + 1 >= len(args):
            fail("--est needs a variant name")
        del args[i : i + 2]
    modes = [a for a in args if a in ("--write", "--check")]
    args = [a for a in args if a not in ("--write", "--check")]
    usage = ("usage: tools/place.py --write (--build <name>:<elf>[:<map>])... [--manifest <file>] [--rodata <file>] | "
             "--check <elf> [--map <map>] [--manifest <file>] [--keep <file>] [--rodata <file>] [--est NAME]")
    if len(modes) != 1 or (modes[0] == "--write" and (args or not builds)) or (modes[0] == "--check" and (builds or len(args) != 1)):
        fail(usage)
    manifest = opts["--manifest"]
    keep = read_manifest(opts["--keep"])
    if modes[0] == "--write":
        union, per, forms = set(), [], {}
        runion, rper = set(), []
        for name, path, map_path in builds:
            crc.set_est(next((f[len("est-"):] for f in name.split(",") if f.startswith("est-")), crc.CORES["est"]["default"]))
            elf, core1, xoff, drefs, seen = closures(path)
            pats, st, ins = manifest_lines(elf, core1 | xoff, map_path)
            sha = hashlib.sha256(open(path, "rb").read()).hexdigest()
            print(f"place: build {name}: {path} (sha256 {sha[:16]})")
            print(f"  closure: {st['funcs']} functions ({st['code']} B): core 1 {len(core1)}, XIP-off {len(xoff)}, both {len(core1 & xoff)}")
            print(f"  lines {len(pats)}: {st['sections']} input sections, {st['section_bytes']} B; no line: "
                  + ", ".join(f"{len(v)} {k}" for k, v in st["skipped"].items()))
            why, _ = rodata_set(elf, core1 | xoff, drefs, seen, ins)
            print(f"  rodata archives {len(why)}:")
            for p in sorted(why):
                print(f"    {p:40s} {why[p][:110]}")
            runion |= set(why)
            rper.append((name, sha, len(why)))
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
        write_rodata(opts["--rodata"], runion, rper)
        print(f"  rodata union: {len(runion)} archives; wrote {opts['--rodata']}")
        return 0
    path = args[0]
    map_path = opts["--map"] or path + ".map"
    have = read_manifest(manifest)
    elf, core1, xoff, drefs, seen = closures(path)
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
        bad.append((f"{len(uncovered)} closure input sections ({sum(s for s, _ in uncovered)} B) match no line: they are in flash",
                    f"{uncovered[0][1][:120]} vs {os.path.basename(manifest)}, {os.path.basename(opts['--keep'])}"))
    if stale:
        bad.append((f"{len(stale)} sram-keep.x lines match no input section (stale)", f"{stale[0][:120]} in {os.path.basename(opts['--keep'])}"))
    if over_b > OVER_MAX:
        bad.append((f"over-capture {over_b} B > {OVER_MAX} B", f"{max(over)[1][:120]} in {os.path.basename(manifest)}"))
    if have != sorted(set(have)):
        bad.append(("the manifest is not sorted and unique", os.path.basename(manifest)))

    # The constants, by archive.
    rlines = read_rodata(opts["--rodata"])
    why, refs = rodata_set(elf, core1 | xoff, drefs, seen, ins)
    _, outs = crc.read_map(map_path)
    rows, merged = rodata_layout(ins, outs, rlines)
    missing = sorted(set(why) - set(rlines))
    extra = sorted(set(rlines) - set(why))
    gx = globs_files(extra)
    extra_b = sum(sz for sz, name, inside, matched in rows if gx and gx.match(name))
    wrong = [(sz, archive, inside) for sz, archive, inside, matched in rows if inside != matched]
    ram_b = sum(sz for sz, _, inside, _ in rows if inside)
    flash_b = sum(sz for sz, _, inside, _ in rows if not inside)
    print(f"  rodata: {os.path.basename(opts['--rodata'])} {len(rlines)} archives, the closures need {len(why) - len(KEPT)} + {len(KEPT)} kept; "
          f"missing {len(missing)}, extra {len(extra)} ({extra_b} B, at most {OVER_MAX})")
    print(f"  rodata input sections: in .ram_text {ram_b} B, in flash {flash_b} B; merged (<internal>): in .ram_text {merged[True]} B, "
          f"in flash {merged[False]} B; reached merged constants {len(refs)}; on the wrong side {len(wrong)}")
    main_r = [p for p in rlines if p not in KEPT]
    if missing:
        bad.append((f"{len(missing)} archives of the closures have no line in {os.path.basename(opts['--rodata'])}: their constants are in flash",
                    f"{missing[0]} in {os.path.basename(opts['--rodata'])}"))
    if extra_b > OVER_MAX:
        bad.append((f"the rodata lines name archives outside the set with {extra_b} B > {OVER_MAX} B of constants",
                    f"{extra[0]} in {os.path.basename(opts['--rodata'])}"))
    if wrong:
        bad.append((f"{len(wrong)} .rodata input sections on the wrong side of .ram_text (the lines and the link disagree)",
                    f"{wrong[0][1].rsplit('/', 1)[-1]} in {map_path}"))
    if main_r != sorted(set(main_r)) or len(rlines) != len(set(rlines)):
        bad.append((f"{os.path.basename(opts['--rodata'])} is not sorted and unique", os.path.basename(opts["--rodata"])))
    if not bad:
        print(f"  PASS: every closure function is in a line of {os.path.basename(manifest)} or {os.path.basename(opts['--keep'])}; "
              f"{os.path.basename(opts['--rodata'])} is the archive set of this build's closures")
        return 0
    print("  FAIL: " + "; ".join(m for m, _ in bad) + "; run tools/place.py --write (docs/resources.md)")
    for size, sec in uncovered[:40]:
        print(f"    no line {size:6d} {sec[:120]}")
    for k in stale:
        print(f"    stale   {k[:120]}")
    for p in missing:
        print(f"    missing {p}  ({why[p][:110]})")
    for p in extra:
        print(f"    extra   {p}")
    for sz, archive, inside in wrong[:20]:
        print(f"    wrong side {sz:6d} {archive.rsplit('/', 1)[-1]} {'in .ram_text' if inside else 'in flash'}")
    for m, where in bad:
        what, _, why = m.partition(": ")
        print(f"FAIL place: {what} | {where} | {why or 'the generated placement no longer matches this build'}; run tools/place.py --write")
    return 1


if __name__ == "__main__":
    sys.exit(main())
