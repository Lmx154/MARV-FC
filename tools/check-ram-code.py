#!/usr/bin/env python3
"""The guard of invariant R1 (_plan/decision-ram-code-20261115.md in MARV-V2-drivers, Q5): after
`core1_main` starts, the flight core makes no XIP access. Checked from core 1's entry, embassy-rp's `core1_startup`
(it runs `spawn_core1`'s closure, which calls `core1_main`), so the code before `core1_main` is held to it too.

Usage: tools/check-ram-code.py <elf> [--by-archive [--map <map>]] [--entry-task REGEX]

A static may-reach closure over the linked Thumb ELF, from the flight core's roots:
  roots      tools/cores.toml [core1]: `entry` (core1_startup), each of `interrupts`, and each of `optional` (the park
             function of the feature `xip-park`) when present; each must match exactly once.
  edges      direct branches that leave the function (long-branch thunks included); constants formed
             by movw/movt pairs; pc-relative literal loads; adr; and the code and data pointers in every
             aligned word wholly inside each constant or data object reached that way.
  terminals  the panic machinery (not followed, may stay in flash).
It FAILS (exit 1) when a non-terminal function, a data object or a constant address formed by
reached code lies in the XIP window 0x10000000-0x1FFFFFFF, and prints each with its call chain.
The same check, with no terminals, over two more closures:
  XIP-off    from every function located in .data (found in the ELF): what runs while XIP is off,
             so nothing it reaches may be in the window, a panic included ("FAIL: XIP-off closure").
  data roots from the statics core 0 hands to core 1 by pointer (DATA_ROOTS, shared with
             tools/mem-ledger.py): they and what their contents reach must not be in the window.
--by-archive also prints, per archive of the link map (default <elf>.map, written by build.rs),
the functions, code bytes and data bytes of the core-1 closure and of the XIP-off closure.
A constant in the window but beyond the end of the flash image (a register value such as
0x19444412, not the address of anything linked) is printed as a note.
Tool errors exit 2. PASS exits 0.

Blind spot: a function pointer formed only by core 0 and called on core 1 (none today); the board
check of the feature `xip-park` covers it. A pointer core 0 forms at run time into a constant of an archive whose
constants are in flash (R3', since I3), and hands to core 1, is an instance of it: no static edge leads there.

Needs python3 (stdlib only) and arm-none-eabi-binutils (readelf, objdump). Symbol types come from
`readelf -sW` (FUNC/OBJECT): `.ram_text` holds code and constants, so nm's section-based letters
cannot tell them apart.
"""

import bisect
import collections
import os
import re
import struct
import subprocess
import sys
import tomllib

XIP_LO, XIP_HI = 0x1000_0000, 0x2000_0000

CORES_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "cores.toml")
try:
    with open(CORES_PATH, "rb") as _f:
        CORES = tomllib.load(_f)
    ROOTS = ([(CORES["core1"]["entry"], True)] + [("^" + re.escape(n) + "$", True) for n in CORES["core1"]["interrupts"]]
             + [(p, False) for p in CORES["core1"]["optional"]])
    TIMER_QUEUE = re.compile("|".join(CORES["core1"]["timer_queue"]))
    CORE1_ONLY = [n for n in CORES["core1"]["interrupts"] if n not in CORES["core0"]["shared"]]
except (OSError, KeyError, TypeError, tomllib.TOMLDecodeError) as _e:
    print(f"check-ram-code: ERROR: {CORES_PATH}: {_e!r}", file=sys.stderr)
    sys.exit(2)

# The data roots: the statics core 0 builds and hands to core 1 by pointer at run time (src/flight.rs), which
# no static edge reaches; demangled `flight::<name>`, each must match exactly once. tools/mem-ledger.py uses this list.
DATA_ROOTS = ["STEER_CORE", "VERT", "STEER", "LEARNER"]
DATA_ROOT_RE = r"(?<!\w)flight::(" + "|".join(DATA_ROOTS) + r")$"

TERMINAL = re.compile(
    r"4core9panicking|13unwrap_failed|13expect_failed|^rust_begin_unwind$|5defmt6export|^_defmt_"
    r"|^__defmt_default_panic$|11panic_probe|^HardFault|^DefaultHandler"
    r"|4core5slice5index\w*_fail|4core3str\w*slice_error_fail|4core4cell\w*panic_already"
)


def fail(msg):
    print(f"check-ram-code: ERROR: {msg}", file=sys.stderr)
    sys.exit(2)


def tool(*args):
    try:
        out = subprocess.run(args, capture_output=True, text=True, check=True)
    except (OSError, subprocess.CalledProcessError) as e:
        fail(f"{' '.join(args[:2])}: {e}")
    return out.stdout


class Elf:
    def __init__(self, path):
        self.data = open(path, "rb").read()
        self.secs = {}  # name -> dict(size, vma, off, contents, code)
        lines = tool("arm-none-eabi-objdump", "-h", path).splitlines()
        for i, line in enumerate(lines):
            p = line.split()
            if len(p) >= 7 and p[0].isdigit() and i + 1 < len(lines):
                flags = lines[i + 1]
                if "ALLOC" not in flags:
                    continue
                self.secs[p[1]] = dict(
                    size=int(p[2], 16),
                    vma=int(p[3], 16),
                    lma=int(p[4], 16),
                    off=int(p[5], 16),
                    contents="CONTENTS" in flags and "LOAD" in flags,
                    code="CODE" in flags,
                )
        if not self.secs:
            fail("no allocated sections")
        # The flash image: every loaded section's load address range, .ram_text's and .data's too.
        self.image_end = max(
            (s["lma"] + s["size"] for s in self.secs.values() if s["contents"] and XIP_LO <= s["lma"] < XIP_HI),
            default=XIP_LO,
        )
        raw = tool("arm-none-eabi-readelf", "-sW", path).splitlines()
        dem = tool("arm-none-eabi-readelf", "-sW", "-C", path).splitlines()
        if len(raw) != len(dem):
            fail("readelf symbol tables differ in length")
        self.funcs = {}  # start -> [size, mangled, demangled]
        self.objs = {}  # start -> size
        self.names = collections.defaultdict(list)  # mangled -> [starts], FUNC only
        self.onames = collections.defaultdict(list)  # demangled -> [starts], OBJECT only
        sym = re.compile(r"^\s*\d+:\s+([0-9a-f]+)\s+(\d+)\s+(\w+)\s+\w+\s+\w+\s+(\w+)\s+(\S.*)$")
        for r, d in zip(raw, dem):
            m, md = sym.match(r), sym.match(d)
            if not m or not md or m.group(4) in ("UND", "ABS"):
                continue
            val, size, typ, name = int(m.group(1), 16), int(m.group(2)), m.group(3), m.group(5)
            if typ == "FUNC":
                a = val & ~1
                if self.sec_of(a) is None:
                    continue
                self.names[name].append(a)
                if a not in self.funcs or (size and not self.funcs[a][0]):
                    self.funcs[a] = [size, name, md.group(5)]
            elif typ == "OBJECT" and self.sec_of(val) is not None:
                self.objs[val] = max(self.objs.get(val, 0), size)
                self.onames[md.group(5)].append(val)
        if not self.funcs:
            fail("no function symbols")
        self.fstarts = sorted(self.funcs)
        # Size 0 (LLD's long-branch thunks, assembly without .size): up to the next symbol.
        for i, a in enumerate(self.fstarts):
            if self.funcs[a][0] == 0:
                nxt = self.fstarts[i + 1] if i + 1 < len(self.fstarts) else a + 16
                self.funcs[a][0] = max(2, min(nxt - a, 64))
        self.ostarts = sorted(self.objs)

    def sec_of(self, a):
        for n, s in self.secs.items():
            if s["vma"] <= a < s["vma"] + s["size"]:
                return n
        return None

    def word(self, a):
        n = self.sec_of(a)
        if n is None or not self.secs[n]["contents"] or a + 4 > self.secs[n]["vma"] + self.secs[n]["size"]:
            return None
        return struct.unpack_from("<I", self.data, self.secs[n]["off"] + a - self.secs[n]["vma"])[0]

    def func_of(self, a):
        a &= ~1
        i = bisect.bisect_right(self.fstarts, a) - 1
        if i >= 0 and a < self.fstarts[i] + self.funcs[self.fstarts[i]][0]:
            return self.fstarts[i]
        return None


def scan_code(elf, path):
    """Per function: functions it reaches directly, data addresses it forms, XIP constants it forms."""
    calls = collections.defaultdict(set)
    drefs = collections.defaultdict(set)
    xconst = collections.defaultdict(set)
    ins = re.compile(r"^\s*([0-9a-f]+):\s+(\S+)\s*(.*)$")
    target = re.compile(r"(?:^|, )([0-9a-f]+) <[^>]*>$")
    imm = re.compile(r"^(r\d+|sb|sl|fp|ip|lr), #(\d+)")
    comment_addr = re.compile(r"@ \(([0-9a-f]+)")
    adr = re.compile(r"(?:^|@ \()adr(?:\.w|\.n)?\s+\S+, ([0-9a-f]+)|@ \(adr\S*\s+\S+, ([0-9a-f]+)")
    for name, s in elf.secs.items():
        if not s["contents"] or not any(s["vma"] <= a < s["vma"] + s["size"] for a in elf.fstarts):
            continue
        dis = tool("arm-none-eabi-objdump", "-d" if s["code"] else "-D", "--no-show-raw-insn", "-j", name, path)
        cur = None
        movw = {}
        for line in dis.splitlines():
            m = ins.match(line)
            if not m:
                continue
            a = int(m.group(1), 16)
            f = elf.func_of(a)
            if f is None:
                continue
            if f != cur:
                cur, movw = f, {}
            mn, ops = m.group(2), m.group(3)

            def ref(v, f=f):
                g = elf.func_of(v)
                if g is not None:
                    if g != f:
                        calls[f].add(g)
                elif elf.sec_of(v) is not None:
                    drefs[f].add(v)
                if XIP_LO <= v < XIP_HI and g is None:
                    xconst[f].add(v)

            if mn.startswith(("b", "cb")):
                t = target.search(ops)
                if t:
                    ref(int(t.group(1), 16))
                continue
            if mn.startswith("movw"):
                mm = imm.match(ops)
                if mm:
                    movw[mm.group(1)] = int(mm.group(2))
                continue
            if mn.startswith("movt"):
                mm = imm.match(ops)
                if mm and mm.group(1) in movw:
                    ref((int(mm.group(2)) << 16) | movw.pop(mm.group(1)))
                continue
            if mn.startswith("ldr") and "[pc" in ops:
                mm = comment_addr.search(ops)
                if mm:
                    lit = int(mm.group(1), 16)
                    for k in range(2 if mn.startswith("ldrd") else 1):
                        w = elf.word(lit + 4 * k)
                        if w is not None:
                            ref(w)
                continue
            mm = adr.search(mn + " " + ops)
            if mm:
                ref(int(mm.group(1) or mm.group(2), 16))
    return calls, drefs, xconst


def reach(elf, calls, drefs, roots=None, terminal=TERMINAL, droots=()):
    """The may-reach closure from the flight core's roots: (roots, parent, dparent, seen_d, terminals).
    parent: function -> the function it was reached from; seen_d: data object start -> size; dparent: data object -> the
    function that reached it; terminals: the panic functions reached and not followed.
    roots: function addresses instead of ROOTS; terminal: the pattern of the functions not followed (None: every
    function is followed); droots: data object addresses the closure also starts from (their dparent is None)."""
    bounds = sorted(set(elf.ostarts) | set(elf.fstarts) | {v for s in drefs.values() for v in s})

    def extent(v):
        i = bisect.bisect_right(elf.ostarts, v) - 1
        if i >= 0 and elf.objs[elf.ostarts[i]] and v < elf.ostarts[i] + elf.objs[elf.ostarts[i]]:
            return elf.ostarts[i], elf.ostarts[i] + elf.objs[elf.ostarts[i]]
        s = elf.secs[elf.sec_of(v)]
        j = bisect.bisect_right(bounds, v)
        end = bounds[j] if j < len(bounds) else s["vma"] + s["size"]
        return v, max(v + 4, min(end, s["vma"] + s["size"], v + 4096))

    if roots is None:
        roots = []
        for pat, required in ROOTS:
            hits = sorted(
                {a for n, starts in elf.names.items() if re.search(pat, n) and "Thunk_" not in n for a in starts}
            )
            if len(hits) > 1 or (required and not hits):
                fail(f"root /{pat}/ matched {len(hits)} functions (exactly one wanted)")
            roots += hits
    roots = list(roots)

    # Breadth first, so that each chain printed is a shortest one.
    parent = {r: None for r in roots}
    dparent = {}
    queue = collections.deque(roots)
    seen_d = {}
    terminals = set()

    def walk(f, nxt, stack):
        for v in stack:
            dparent.setdefault(extent(v)[0], f)
        while stack:
            lo, hi = extent(stack.pop())
            if lo in seen_d:
                continue
            seen_d[lo] = hi - lo
            for p in range((lo + 3) & ~3, hi - 3, 4):
                w = elf.word(p)
                if w is None or elf.sec_of(w) is None:
                    continue
                g = elf.func_of(w)
                if g is not None and w & 1:
                    nxt.append(g)
                elif g is None:
                    d = extent(w)[0]
                    if d not in seen_d:
                        dparent.setdefault(d, dparent.get(lo, f))
                        stack.append(w)

    first = []
    walk(None, first, sorted(droots))
    for g in first:
        if g not in parent:
            parent[g] = None
            queue.append(g)
    while queue:
        f = queue.popleft()
        if terminal is not None and terminal.search(elf.funcs[f][1]):
            terminals.add(f)
            continue
        nxt = sorted(calls[f])
        walk(f, nxt, sorted(drefs[f]))
        for g in nxt:
            if g not in parent:
                parent[g] = f
                queue.append(g)
    return roots, parent, dparent, seen_d, terminals


def xip_off_roots(elf):
    """The XIP-off roots: every function located in .data (the flash routines, qmi-psram's), found from the ELF."""
    return sorted(f for f in elf.funcs if elf.sec_of(f) == ".data")


def data_roots(elf):
    """DATA_ROOTS' objects (start addresses), each matched exactly once."""
    out = []
    for n in DATA_ROOTS:
        pat = re.compile(r"(?<!\w)flight::" + n + "$")
        hits = sorted({a for name, starts in elf.onames.items() if pat.search(name) for a in starts})
        if len(hits) != 1:
            fail(f"data root flight::{n} matched {len(hits)} objects (exactly one wanted)")
        out += hits
    return out


def read_map(path):
    """The input sections of an LLD link map: [(vma, size, archive, member, section)], sorted by vma, sized ones only;
    and the output sections {name: (vma, size)}."""
    ins = []
    outs = {}
    row = re.compile(r"^\s*([0-9a-f]+)\s+([0-9a-f]+)\s+([0-9a-f]+)\s+\d+ (\s*)(\S.*)$")
    try:
        lines = open(path, errors="replace").read().splitlines()
    except OSError as e:
        fail(f"{path}: {e}")
    for line in lines[1:]:
        m = row.match(line)
        if not m:
            continue
        vma, size, ind, rest = int(m.group(1), 16), int(m.group(3), 16), len(m.group(4)), m.group(5)
        if ind == 0:
            outs[rest] = (vma, size)
            continue
        mm = re.match(r"^(.*):\((\S+)\)$", rest)
        if ind != 8 or not mm or not size:
            continue
        obj, sec = mm.group(1), mm.group(2)
        am = re.match(r"^(.*)\((.*)\)$", obj)
        archive, member = (am.group(1), am.group(2)) if am else (obj, "")
        ins.append((vma, size, archive, member, sec))
    if not outs:
        fail(f"{path}: not an LLD link map")
    ins.sort()
    return ins, outs


def archive_name(archive, member):
    """A short name for an input file: the crate of an rlib or of a crate's object, `<internal>` for the linker's."""
    m = re.search(r"/lib([A-Za-z0-9_]+?)(?:-[0-9a-f]{16})?\.(?:rlib|a)$", archive)
    if m:
        return m.group(1)
    m = re.search(r"/([A-Za-z0-9_]+)-[0-9a-f]{16}\.[^/]*$", archive)
    if m:
        return m.group(1) + " (binary)"
    return archive.rsplit("/", 1)[-1]


def by_archive(elf, map_path, closures):
    """Per archive (from the link map): each closure's functions (number, bytes), and the bytes of its data extents in
    the archive's constants (input sections .rodata*) and in its statics (the other input sections)."""
    ins, outs = read_map(map_path)
    for n, s in elf.secs.items():
        if n in outs and outs[n] != (s["vma"], s["size"]) and s["size"]:
            fail(f"{map_path}: section {n} is {outs[n][1]} B at {outs[n][0]:#x} there, {s['size']} B at {s['vma']:#x} in the ELF (stale map?)")
    starts = [r[0] for r in ins]

    def owner(a):
        i = bisect.bisect_right(starts, a) - 1
        if i >= 0 and a < ins[i][0] + ins[i][1]:
            return archive_name(ins[i][2], ins[i][3])
        return "(no input section)"

    W = 4
    table = collections.defaultdict(lambda: [0] * (W * len(closures)))
    for k, (_, funcs, seen_d) in enumerate(closures):
        for f in funcs:
            t = table[owner(f)]
            t[W * k] += 1
            t[W * k + 1] += elf.funcs[f][0]
        for lo, size in seen_d.items():
            i = max(bisect.bisect_right(starts, lo) - 1, 0)
            left = size
            while i < len(ins) and ins[i][0] < lo + size:
                a, sz = ins[i][0], ins[i][1]
                o = min(a + sz, lo + size) - max(a, lo)
                if o > 0:
                    table[archive_name(ins[i][2], ins[i][3])][W * k + (2 if ins[i][4].startswith(".rodata") else 3)] += o
                    left -= o
                i += 1
            if left > 0:
                table["(no input section)"][W * k + 3] += left
    head = "".join(f" | {label + ' fns':>14s} {'code B':>7s} {'const B':>7s} {'static B':>8s}" for label, _, _ in closures)
    print(f"  by archive ({map_path}):")
    print(f"    {'archive':40s}{head}")
    def row(name, t):
        print(f"    {name[:40]:40s}" + "".join(
            f" | {t[W * k]:14d} {t[W * k + 1]:7d} {t[W * k + 2]:7d} {t[W * k + 3]:8d}" for k in range(len(closures))))

    for name in sorted(table, key=lambda n: (-sum(table[n][1::W]) - sum(table[n][2::W]), n)):
        row(name, table[name])
    row("total", [sum(t[j] for t in table.values()) for j in range(W * len(closures))])


def verdict(elf, xconst, parent, dparent, seen_d, terminals, fail_head, pass_line):
    """Prints the closure's notes and its PASS line, or its FAIL lines with the chains; True when it fails."""

    def chain(f):
        out = []
        while f is not None:
            out.append(elf.funcs[f][2])
            f = parent[f]
        return " <- ".join(out) or "a data root"

    def short(name):
        return name if len(name) <= 140 else name[:137] + "..."

    reached = [f for f in parent if f not in terminals]
    bad_f = sorted(f for f in reached if XIP_LO <= f < XIP_HI)
    bad_d = sorted(d for d in seen_d if XIP_LO <= d < XIP_HI)
    bad_c = sorted((v, f) for f in reached for v in xconst[f] if v < elf.image_end)
    beyond = sorted((v, f) for f in reached for v in xconst[f] if v >= elf.image_end)
    for v, f in beyond[:20]:
        print(f"  note: constant {v:#010x} (in the XIP window, beyond the flash image) formed in {short(elf.funcs[f][2])}")
    if not (bad_f or bad_d or bad_c):
        print(pass_line)
        return False
    print(f"  FAIL: {fail_head}{len(bad_f)} functions, {len(bad_d)} data objects, {len(bad_c)} constant addresses in XIP")
    for f in bad_f[:40]:
        print(f"  function {f:#010x} {short(chain(f))}")
    names = {a: n for n, starts in elf.onames.items() for a in starts}
    for d in bad_d[:20]:
        print(f"  data     {d:#010x} {names.get(d, '(no symbol)')} ({seen_d[d]} B) used by {short(chain(dparent[d]))}")
    for v, f in bad_c[:20]:
        print(f"  constant {v:#010x} formed in {short(chain(f))}")
    shown = min(len(bad_f), 40) + min(len(bad_d), 20) + min(len(bad_c), 20)
    if shown < len(bad_f) + len(bad_d) + len(bad_c):
        print(f"  ... {len(bad_f) + len(bad_d) + len(bad_c) - shown} more")
    first = (short(elf.funcs[bad_f[0]][2]) if bad_f else f"{names.get(bad_d[0], '(no symbol)')} ({bad_d[0]:#010x})" if bad_d
             else f"constant {bad_c[0][0]:#010x} formed in {short(elf.funcs[bad_c[0][1]][2])}")
    print(f"FAIL check-ram-code: {fail_head.rstrip(': ') or 'core 1 closure'} | {first} | "
          f"{len(bad_f)} functions, {len(bad_d)} data objects, {len(bad_c)} constant addresses reached in XIP 0x10000000-0x1FFFFFFF, 0 allowed (R1, R3')")
    return True


def timer_verdict(elf, parent):
    hits = sorted(f for f in parent if TIMER_QUEUE.search(elf.funcs[f][2]))
    if not hits:
        print(f"  PASS: the flight core's closure reaches no timer-queue code (/{TIMER_QUEUE.pattern}/, tools/cores.toml [core1] timer_queue)")
        return False
    print(f"  FAIL: timer queue: the flight core's closure reaches {len(hits)} timer-queue functions")
    for f in hits[:10]:
        chain = []
        while f is not None:
            chain.append(elf.funcs[f][2])
            f = parent[f]
        print(f"FAIL check-ram-code timer-queue: {chain[0][:120]} | {' -> '.join(n[:70] for n in reversed(chain))} | "
              f"core 1 may not use the timer queue (/{TIMER_QUEUE.pattern}/, tools/cores.toml [core1] timer_queue)")
    return True


def main():
    args = sys.argv[1:]
    archives = "--by-archive" in args
    args = [a for a in args if a != "--by-archive"]
    map_path = None
    if "--map" in args:
        i = args.index("--map")
        if i + 1 >= len(args):
            fail("--map needs a file")
        map_path = args[i + 1]
        del args[i : i + 2]
    entry_task = None
    if "--entry-task" in args:
        i = args.index("--entry-task")
        if i + 1 >= len(args):
            fail("--entry-task needs a regex")
        entry_task = args[i + 1]
        del args[i : i + 2]
    if len(args) != 1:
        fail("usage: tools/check-ram-code.py <elf> [--by-archive [--map <map>]] [--entry-task REGEX]")
    path = args[0]
    elf = Elf(path)
    if entry_task:
        hits = sorted(a for a in elf.funcs
                      if re.search(r"^<embassy_executor::raw::TaskStorage<.*(?:" + entry_task + r").*>>::poll$", elf.funcs[a][2]))
        if len(hits) != 1:
            fail(f"--entry-task /{entry_task}/ matched {len(hits)} task polls (exactly one wanted)")
        ROOTS[0] = ("^" + re.escape(elf.funcs[hits[0]][1]) + "$", True)
    calls, drefs, xconst = scan_code(elf, path)

    roots, parent, dparent, seen_d, terminals = reach(elf, calls, drefs)
    reached = [f for f in parent if f not in terminals]
    code = sum(elf.funcs[f][0] for f in reached)
    const = sum(seen_d.values())
    print(
        f"check-ram-code: {path}\n"
        f"  roots {len(roots)}: {', '.join(elf.funcs[r][2] for r in roots)}\n"
        f"  reached {len(reached)} functions ({code} B), {len(seen_d)} data objects ({const} B), "
        f"{len(terminals)} panic terminals"
    )
    bad = verdict(elf, xconst, parent, dparent, seen_d, terminals, "",
                  "  PASS: nothing the flight core can reach from its entry (core1_startup) lies in XIP (0x10000000-0x1FFFFFFF)")

    # The XIP-off closure: what runs while XIP is off. No terminal: a panic there would fetch from flash.
    xroots = xip_off_roots(elf)
    if not xroots:
        fail("no function in .data (the XIP-off roots)")
    _, xparent, xdparent, xseen, _ = reach(elf, calls, drefs, roots=xroots, terminal=None)
    print(
        f"  XIP-off roots {len(xroots)} (the functions in .data): {', '.join(elf.funcs[r][2] for r in xroots)}\n"
        f"  XIP-off reached {len(xparent)} functions ({sum(elf.funcs[f][0] for f in xparent)} B), "
        f"{len(xseen)} data objects ({sum(xseen.values())} B), no panic terminal"
    )
    bad |= verdict(elf, xconst, xparent, xdparent, xseen, set(), "XIP-off closure: ",
                   "  PASS: nothing the XIP-off routines can reach lies in XIP (0x10000000-0x1FFFFFFF)")

    # The data roots: the statics core 0 builds and hands to core 1 by pointer at run time.
    droots = data_roots(elf)
    _, dparent2, ddparent, dseen, dterms = reach(elf, calls, drefs, roots=[], droots=droots)
    dreached = [f for f in dparent2 if f not in dterms]
    print(
        f"  data roots {len(droots)}: {', '.join(f'flight::{n} ({elf.objs[a]} B)' for n, a in zip(DATA_ROOTS, droots))}\n"
        f"  data roots reached {len(dreached)} functions ({sum(elf.funcs[f][0] for f in dreached)} B), "
        f"{len(dseen)} data objects ({sum(dseen.values())} B), {len(dterms)} panic terminals"
    )
    bad |= verdict(elf, xconst, dparent2, ddparent, dseen, dterms, "data roots: ",
                   "  PASS: no data root, and nothing it reaches, lies in XIP (0x10000000-0x1FFFFFFF)")
    bad |= timer_verdict(elf, parent)

    if archives:
        by_archive(elf, map_path or path + ".map", [
            ("core 1", set(reached) | set(dreached), {**seen_d, **dseen}),
            ("XIP-off", set(xparent), xseen),
        ])
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
