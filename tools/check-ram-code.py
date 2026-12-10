#!/usr/bin/env python3
"""The guard of invariant R1 (_plan/decision-ram-code-20261115.md in MARV-V2-drivers, Q5): after
`core1_main` starts, the flight core makes no XIP access. Checked from core 1's entry, embassy-rp's `core1_startup`
(it runs `spawn_core1`'s closure, which calls `core1_main`), so the code before `core1_main` is held to it too.

Usage: tools/check-ram-code.py <elf> [--by-archive [--map <map>]] [--entry-task REGEX] [--cores FILE] [--hil] [--est NAME] [--ctl NAME] [--panic-ratchet]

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
             They are the estimator variant's: tools/cores.toml [est.<NAME>] data_roots, NAME from --est (the build's
             feature est-<NAME>; tools/mem-ledger.py and tools/place.py --check take it too) or [est] default; a data root
             of another variant present in the ELF fails as well (a wrong --est).
--hil applies tools/cores.toml [hil] (the build of the feature hil has no DShot driver: PIO2_IRQ_0 is no core 1 interrupt and
the DShot critical-section callers are gone, so a vector for PIO2_IRQ_0 fails the ownership check) and fails on any symbol
matching [hil] forbidden_symbols, or on no symbol of [hil] code_symbol; without --hil a symbol of code_symbol fails.
Controls-lab code (I1): tools/cores.toml [lab] code_symbol, fw-flight's lab module (its feature lab), by the estimator variant's
[est.<NAME>] lab and the controller variant's [ctl.<NAME>] lab (NAME from --ctl, the build's feature ctl-<NAME>, or [ctl]
default): when both are false any such symbol fails (the default image and every non-lab variant; the negative control
lab-negative links it into the default image); when either is true (a lab estimator or a lab controller, flown in HIL only) the
image must hold at least one, and no build of another variant may. A controller lives inside the flight step, so its [ctl.<NAME>]
data_roots must be empty.
Software double precision (I5): a function of the core-1 closure that calls a routine of [core1.double] routines
(compiler_builtins' __aeabi_d*, __adddf3 and kin) must match one of [core1.double.callers], at most as many callers per entry
as declared (a ratchet, every build); with --panic-ratchet (the default build) also exactly as many.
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
if __name__ == "__main__" and "--cores" in sys.argv[1:-1]:
    CORES_PATH = sys.argv[sys.argv.index("--cores") + 1]
HIL = __name__ == "__main__" and "--hil" in sys.argv[1:]
EST_ARG = sys.argv[sys.argv.index("--est") + 1] if "--est" in sys.argv[1:-1] else None
CTL_ARG = sys.argv[sys.argv.index("--ctl") + 1] if "--ctl" in sys.argv[1:-1] else None
CORES_SHOWN = os.path.relpath(CORES_PATH, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if CORES_SHOWN.startswith(".."):
    CORES_SHOWN = os.path.abspath(CORES_PATH)


def _typed(table, section, key, kind):
    v = table[key]
    ok = (isinstance(v, str) if kind == "str" else isinstance(v, int) and not isinstance(v, bool) if kind == "int"
          else isinstance(v, list) and all(isinstance(x, str) for x in v))
    if not ok:
        raise TypeError(f"[{section}] {key} must be {'a list of strings' if kind == 'strs' else 'a string' if kind == 'str' else 'an integer'}, got {v!r}")


try:
    with open(CORES_PATH, "rb") as _f:
        CORES = tomllib.load(_f)
    for _sec, _keys in (("core1", (("entry", "str"), ("interrupts", "strs"), ("optional", "strs"), ("timer_queue", "strs"),
                                   ("log_transport", "strs"), ("log_panic", "strs"), ("critical_section", "str"),
                                   ("critical_section_callers", "strs"))),
                        ("core0", (("interrupts", "strs"), ("shared", "strs"), ("default_priority", "int"),
                                   ("boot_task", "str")))):
        if not isinstance(CORES[_sec], dict):
            raise TypeError(f"[{_sec}] must be a table")
        for _k, _kind in _keys:
            _typed(CORES[_sec], _sec, _k, _kind)
    if not isinstance(CORES["core0"]["priority"], dict) or not all(
            isinstance(v, int) and not isinstance(v, bool) for v in CORES["core0"]["priority"].values()):
        raise TypeError("[core0.priority] must be a table of integers")
    if not isinstance(CORES["core0"]["executor"], dict):
        raise TypeError("[core0.executor] must be a table of tables")
    for _n, _e in CORES["core0"]["executor"].items():
        if not isinstance(_e, dict):
            raise TypeError(f"[core0.executor.{_n}] must be a table")
        _typed(_e, f"core0.executor.{_n}", "irq", "str")
        _typed(_e, f"core0.executor.{_n}", "task", "str")
    _pt = CORES["core1"]["panic"]
    if not isinstance(_pt, dict):
        raise TypeError("[core1.panic] must be a table")
    _typed(_pt, "core1.panic", "handlers", "strs")
    if not isinstance(_pt["callers"], dict) or not all(
            isinstance(v, int) and not isinstance(v, bool) and v >= 0 for v in _pt["callers"].values()):
        raise TypeError("[core1.panic.callers] must be a table of non-negative integers")
    _hil = CORES["hil"]
    if not isinstance(_hil, dict):
        raise TypeError("[hil] must be a table")
    for _k, _kind in (("remove_interrupts", "strs"), ("remove_critical_section_callers", "strs"),
                      ("forbidden_symbols", "strs"), ("code_symbol", "str")):
        _typed(_hil, "hil", _k, _kind)
    HIL_FORBIDDEN = [re.compile(p) for p in _hil["forbidden_symbols"]]
    HIL_CODE = re.compile(re.escape(_hil["code_symbol"]))
    if HIL:
        for _n in _hil["remove_interrupts"]:
            if _n not in CORES["core1"]["interrupts"]:
                raise TypeError(f"[hil] remove_interrupts {_n} is not in [core1] interrupts")
        for _p in _hil["remove_critical_section_callers"]:
            if _p not in CORES["core1"]["critical_section_callers"]:
                raise TypeError(f"[hil] remove_critical_section_callers {_p} is not in [core1] critical_section_callers")
        CORES["core1"]["interrupts"] = [n for n in CORES["core1"]["interrupts"] if n not in _hil["remove_interrupts"]]
        CORES["core1"]["critical_section_callers"] = [
            p for p in CORES["core1"]["critical_section_callers"] if p not in _hil["remove_critical_section_callers"]]
    _est = CORES["est"]
    if not isinstance(_est, dict):
        raise TypeError("[est] must be a table")
    _typed(_est, "est", "default", "str")
    EST_VARIANTS = {_n: _v for _n, _v in _est.items() if isinstance(_v, dict)}
    for _n, _v in EST_VARIANTS.items():
        _typed(_v, f"est.{_n}", "data_roots", "strs")
        if not isinstance(_v.get("lab"), bool):
            raise TypeError(f"[est.{_n}] lab must be true or false, got {_v.get('lab')!r}")
        if not _v["data_roots"]:
            raise TypeError(f"[est.{_n}] data_roots is empty")
    if _est["default"] not in EST_VARIANTS:
        raise TypeError(f"[est] default {_est['default']!r} has no [est.{_est['default']}] table")
    EST = EST_ARG or _est["default"]
    if EST not in EST_VARIANTS:
        raise TypeError(f"--est {EST!r}: no [est.{EST}] table (variants: {', '.join(sorted(EST_VARIANTS))})")
    _ctl = CORES["ctl"]
    if not isinstance(_ctl, dict):
        raise TypeError("[ctl] must be a table")
    _typed(_ctl, "ctl", "default", "str")
    CTL_VARIANTS = {_n: _v for _n, _v in _ctl.items() if isinstance(_v, dict)}
    for _n, _v in CTL_VARIANTS.items():
        _typed(_v, f"ctl.{_n}", "data_roots", "strs")
        if not isinstance(_v.get("lab"), bool):
            raise TypeError(f"[ctl.{_n}] lab must be true or false, got {_v.get('lab')!r}")
        if _v["data_roots"]:
            raise TypeError(f"[ctl.{_n}] data_roots is not empty: a controller lives inside the flight step")
    if _ctl["default"] not in CTL_VARIANTS:
        raise TypeError(f"[ctl] default {_ctl['default']!r} has no [ctl.{_ctl['default']}] table")
    CTL = CTL_ARG or _ctl["default"]
    if CTL not in CTL_VARIANTS:
        raise TypeError(f"--ctl {CTL!r}: no [ctl.{CTL}] table (variants: {', '.join(sorted(CTL_VARIANTS))})")
    PANIC_HANDLERS = [re.compile(p) for p in _pt["handlers"]]
    PANIC_ENTRIES = {re.compile(k): v for k, v in _pt["callers"].items()}
    ROOTS = ([(CORES["core1"]["entry"], True)] + [("^" + re.escape(n) + "$", True) for n in CORES["core1"]["interrupts"]]
             + [(p, False) for p in CORES["core1"]["optional"]])
    TIMER_QUEUE = re.compile("|".join(CORES["core1"]["timer_queue"]))
    CORE1_ONLY = [n for n in CORES["core1"]["interrupts"] if n not in CORES["core0"]["shared"]]
    LOG_TRANSPORT = [re.compile(p) for p in CORES["core1"]["log_transport"]]
    LOG_PANIC = [re.compile(p) for p in CORES["core1"]["log_panic"]]
    CS_ACQUIRE = CORES["core1"]["critical_section"]
    CS_CALLERS = [re.compile(p) for p in CORES["core1"]["critical_section_callers"]]
    CORE0_IRQS = list(CORES["core0"]["interrupts"])
    _dt = CORES["core1"]["double"]
    if not isinstance(_dt, dict):
        raise TypeError("[core1.double] must be a table")
    _typed(_dt, "core1.double", "routines", "strs")
    if not isinstance(_dt["callers"], dict) or not all(
            isinstance(v, int) and not isinstance(v, bool) and v >= 0 for v in _dt["callers"].values()):
        raise TypeError("[core1.double.callers] must be a table of non-negative integers")
    DOUBLE_ROUTINES = [re.compile(p) for p in _dt["routines"]]
    DOUBLE_CALLERS = {re.compile(k): v for k, v in _dt["callers"].items()}
    if not isinstance(CORES["lab"], dict):
        raise TypeError("[lab] must be a table")
    _typed(CORES["lab"], "lab", "code_symbol", "str")
    LAB_CODE = re.compile(re.escape(CORES["lab"]["code_symbol"]))
except (OSError, KeyError, TypeError, re.error, tomllib.TOMLDecodeError) as _e:
    print(f"check-ram-code: ERROR: {CORES_PATH}: {_e!r}", file=sys.stderr)
    sys.exit(2)

# The data roots: the statics core 0 builds and hands to core 1 by pointer at run time (src/flight.rs), which
# no static edge reaches; demangled `flight::<name>`, each must match exactly once. tools/mem-ledger.py uses this list.
# They are the estimator variant's (tools/cores.toml [est.<EST>]); set_est() selects another (tools/place.py --write).
DATA_ROOTS = []
DATA_ROOT_RE = ""
OTHER_ROOTS = []


def set_est(name):
    global EST, DATA_ROOTS, DATA_ROOT_RE, OTHER_ROOTS
    if name not in EST_VARIANTS:
        fail(f"estimator variant {name!r}: no [est.{name}] table in {CORES_SHOWN} (variants: {', '.join(sorted(EST_VARIANTS))})")
    EST = name
    DATA_ROOTS = list(EST_VARIANTS[name]["data_roots"])
    DATA_ROOT_RE = r"(?<!\w)flight::(" + "|".join(DATA_ROOTS) + r")$"
    OTHER_ROOTS = sorted({n for v in EST_VARIANTS.values() for n in v["data_roots"]} - set(DATA_ROOTS))

TERMINAL = re.compile(
    r"4core9panicking|13unwrap_failed|13expect_failed|^rust_begin_unwind$|5defmt6export|^_defmt_"
    r"|^__defmt_default_panic$|11panic_probe|^HardFault|^DefaultHandler"
    r"|4core5slice5index\w*_fail|4core3str\w*slice_error_fail|4core4cell\w*panic_already"
)


def fail(msg):
    print(f"check-ram-code: ERROR: {msg}", file=sys.stderr)
    sys.exit(2)


set_est(EST)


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
    """DATA_ROOTS' objects (start addresses), each matched exactly once; no data root of another variant present."""
    out = []
    for n in DATA_ROOTS:
        pat = re.compile(r"(?<!\w)flight::" + n + "$")
        hits = sorted({a for name, starts in elf.onames.items() if pat.search(name) for a in starts})
        if len(hits) != 1:
            fail(f"data root flight::{n} of the estimator variant {EST} ({CORES_SHOWN} [est.{EST}]) matched {len(hits)} objects "
                 f"(exactly one wanted)")
        out += hits
    for n in OTHER_ROOTS:
        pat = re.compile(r"(?<!\w)flight::" + n + "$")
        if any(pat.search(name) for name in elf.onames):
            fail(f"data root flight::{n} of another estimator variant is in the ELF checked as the variant {EST} "
                 f"({CORES_SHOWN} [est.{EST}]): give --est the build's est-* feature")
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
    entries = CORES["core1"]["timer_queue"]
    unmatched = [p for p in entries if not any(re.search(p, v[2]) for v in elf.funcs.values())]
    if not entries or unmatched:
        what = "empty: the check would hold for any code" if not entries else "matches no function of the ELF"
        for p in unmatched or ["timer_queue"]:
            print(f"FAIL check-ram-code timer-queue: {p} | tools/cores.toml [core1] timer_queue | {what}")
        return True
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


def through(elf, calls, g):
    for _ in range(4):
        if "Thunk_" not in elf.funcs[g][1] or len(calls[g]) != 1:
            break
        g = next(iter(calls[g]))
    return g


def path_of(elf, parent, f):
    chain = []
    while f is not None:
        chain.append(elf.funcs[f][2])
        f = parent[f]
    return " -> ".join(n[:70] for n in reversed(chain))


def vector_irqs(elf, path):
    sec = elf.secs.get(".vector_table")
    if sec is None:
        fail("no .vector_table section")
    lo, hi = sec["vma"], sec["vma"] + sec["size"]
    sym = {}
    for line in tool("arm-none-eabi-nm", path).splitlines():
        p = line.split()
        if len(p) == 3 and p[2] in ("__vector_table", "__eexceptions", "__vector_table_end"):
            sym[p[2]] = int(p[0], 16)
    if (len(sym) != 3 or sym["__vector_table"] != lo or sym["__vector_table_end"] != hi
            or not lo < sym["__eexceptions"] <= hi or (hi - sym["__eexceptions"]) % 4):
        fail(f".vector_table {lo:#x}-{hi:#x} and its symbols {sym} disagree (__vector_table, __eexceptions, __vector_table_end wanted)")
    default = set(elf.names.get("DefaultHandler", ()))
    if len(default) != 1:
        fail(f"DefaultHandler matched {len(default)} functions (exactly one wanted)")
    out = []
    for p in range(sym["__eexceptions"], hi, 4):
        v = elf.word(p)
        if v and v & ~1 not in default:
            out.append(((p - sym["__eexceptions"]) // 4, p, v & ~1))
    return out, sym["__eexceptions"], hi


def ownership_verdict(elf, path):
    irqs, lo, hi = vector_irqs(elf, path)
    c0, c1, shared = CORE0_IRQS, CORES["core1"]["interrupts"], CORES["core0"]["shared"]
    lists = f"{CORES_SHOWN} [core0] interrupts, [core0] shared, [core1] interrupts"
    installed = {}
    fails = []
    for slot, p, a in irqs:
        aliases = sorted(n for n, starts in elf.names.items() if a in starts)
        hit = [n for n in aliases if n in c0 or n in c1 or n in shared]
        for n in hit:
            installed[n] = slot
        if not hit:
            fails.append(f"{aliases[0] if aliases else hex(a)} | interrupt {slot}, vector entry {p:#x} in {path} | "
                         f"installed and declared nowhere ({lists})")
    for table, names in (("[core0] interrupts", c0), ("[core1] interrupts", c1), ("[core0] shared", shared),
                         ("[core0.priority]", CORES["core0"]["priority"]),
                         ("[core0.executor] irq", [e["irq"] for e in CORES["core0"]["executor"].values()])):
        for n in names:
            if n not in installed:
                fails.append(f"{n} | {CORES_SHOWN} {table} | declared, not installed in the vector table of {path}")
    for n in c0:
        if n in c1 or n in shared:
            fails.append(f"{n} | {CORES_SHOWN} [core0] interrupts | also in [core1] interrupts or [core0] shared: one owner per interrupt")
    for n in shared:
        if n not in c1:
            fails.append(f"{n} | {CORES_SHOWN} [core0] shared | not in [core1] interrupts: a shared interrupt is core 1's too")
    for table, names in (("[core0.priority]", CORES["core0"]["priority"]),
                         ("[core0.executor] irq", [e["irq"] for e in CORES["core0"]["executor"].values()])):
        for n in names:
            if n not in c0 and n not in shared:
                fails.append(f"{n} | {CORES_SHOWN} {table} | not core 0's ([core0] interrupts or [core0] shared)")
    if not fails:
        print(f"  PASS: each of the {len(irqs)} installed interrupt handlers of the vector table ({lo:#x}-{hi:#x}, __eexceptions to "
              f"__vector_table_end) is declared in {CORES_SHOWN} (core 0 {len(c0)}, core 1 {len(c1)} of them shared {len(shared)}); "
              f"core 1's table is a copy of the same one, so the core each runs on is as declared, not verified")
        return False
    print(f"  FAIL: interrupt ownership: {len(fails)} mismatches between the vector table and {CORES_SHOWN}")
    for line in fails:
        print(f"FAIL check-ram-code interrupts: {line}")
    return True


def hil_verdict(elf):
    where = f"{CORES_SHOWN} [hil]"
    names = [v[2] for v in elf.funcs.values()] + list(elf.onames)
    code = sorted({n for n in names if HIL_CODE.search(n)})
    if not HIL:
        if code:
            print(f"  FAIL: HIL code in a build without --hil: {len(code)} symbols")
            for n in code[:10]:
                print(f"FAIL check-ram-code hil: {n[:120]} | {where} code_symbol | HIL code in an ELF checked without --hil: only a build with the feature hil may carry it")
            return True
        print(f"  PASS: no symbol of this ELF is HIL code (/{HIL_CODE.pattern}/, {where} code_symbol)")
        return False
    fails = []
    for p in HIL_FORBIDDEN:
        hits = sorted({n for n in names if p.search(n)})
        fails += [f"{n[:120]} | {where} forbidden_symbols /{p.pattern}/ | DShot motor output code in a HIL ELF: the HIL build must not drive the motors"
                  for n in hits[:10]]
    if not code:
        fails.append(f"{HIL_CODE.pattern} | {where} code_symbol | no symbol of the ELF: --hil on a build without the feature hil")
    if not fails:
        print(f"  PASS: no DShot symbol (/{'|'.join(p.pattern for p in HIL_FORBIDDEN)}/) and {len(code)} HIL symbols ({where})")
        return False
    print(f"  FAIL: HIL no-motor invariant: {len(fails)} violations")
    for line in fails:
        print(f"FAIL check-ram-code hil: {line}")
    return True


def lab_verdict(elf):
    where = f"{CORES_SHOWN} [lab] code_symbol"
    names = [v[2] for v in elf.funcs.values()] + list(elf.onames)
    code = sorted({n for n in names if LAB_CODE.search(n)})
    est_lab, ctl_lab = EST_VARIANTS[EST]["lab"], CTL_VARIANTS[CTL]["lab"]
    rule = f"[est.{EST}] lab = {str(est_lab).lower()}, [ctl.{CTL}] lab = {str(ctl_lab).lower()}"
    if est_lab or ctl_lab:
        if not code:
            print("  FAIL: no controls-lab code in a lab variant's image")
            print(f"FAIL check-ram-code lab: {LAB_CODE.pattern} | {where}, {rule} | no symbol of the ELF: --est {EST} --ctl {CTL} on a build without its lab code")
            return True
        print(f"  PASS: {len(code)} controls-lab symbols, allowed by {rule} (/{LAB_CODE.pattern}/, {where}): a lab image, HIL only")
        return False
    if code:
        print(f"  FAIL: controls-lab code in the image: {len(code)} symbols")
        for n in code[:10]:
            print(f"FAIL check-ram-code lab: {n[:120]} | {where}, {rule} | lab code in an image of a variant that is no lab estimator or controller")
        return True
    print(f"  PASS: no symbol of this ELF is controls-lab code (/{LAB_CODE.pattern}/, {where}, {rule})")
    return False


def double_verdict(elf, calls, parent, terminals, ratchet):
    where = f"{CORES_SHOWN} [core1.double] routines, [core1.double.callers]"
    fails = []
    if not DOUBLE_ROUTINES:
        fails.append(f"routines | {where} | empty: the check would hold for any code")
    routines = {f for f in parent if any(p.search(elf.funcs[f][2]) for p in DOUBLE_ROUTINES)}
    callers = {}
    for f in parent:
        if f in routines or f in terminals or "Thunk_" in elf.funcs[f][1]:
            continue
        hit = {through(elf, calls, g) for g in calls[f]} & routines
        if hit:
            callers[f] = hit
    owners = collections.defaultdict(list)
    for f in callers:
        for p in DOUBLE_CALLERS:
            if p.search(elf.funcs[f][2]):
                owners[f].append(p)
    for f in sorted(callers):
        if not owners[f]:
            fails.append(f"{elf.funcs[f][2][:120]} | {path_of(elf, parent, f)} | calls "
                         f"{', '.join(sorted(elf.funcs[g][2] for g in callers[f]))[:120]}, software double precision, "
                         f"and is no declared caller ({where})")
        elif len(owners[f]) > 1:
            fails.append(f"{elf.funcs[f][2][:120]} | {where} | matched by {len(owners[f])} entries, one wanted")
    counts = {p: sum(1 for f in callers if p in owners[f]) for p in DOUBLE_CALLERS}
    for p, want in DOUBLE_CALLERS.items():
        if counts[p] > want:
            fails.append(f"{p.pattern} | {where} | {counts[p]} flight-core callers, {want} declared")
        elif ratchet and counts[p] < want:
            fails.append(f"{p.pattern} | {where} | {counts[p]} flight-core callers, {want} declared: lower the figure to {counts[p]}")
    if not fails:
        shown = ", ".join(f"{p.pattern} {n}" for p, n in counts.items() if n)
        print(f"  PASS: {len(callers)} functions of the flight core's closure call software double precision ({len(routines)} "
              f"routines reached), each a declared caller ({'counts as declared' if ratchet else 'counts at most as declared'}, "
              f"{where}): {shown or 'no callers'}")
        return False
    print(f"  FAIL: software double precision: {len(fails)} mismatches between the flight core's closure and {CORES_SHOWN}")
    for line in fails:
        print(f"FAIL check-ram-code double: {line}")
    return True


LOG_TRANSPORT_SHARE = 0.05


def log_verdict(elf, calls, parent, terminals):
    where = f"{CORES_SHOWN} [core1] log_transport, log_panic"
    total = len(elf.funcs)
    count = {p.pattern: sum(1 for v in elf.funcs.values() if p.search(v[2])) for p in LOG_TRANSPORT + LOG_PANIC}
    fails = [f"{p.pattern} | {where} | matches no function of the ELF" for p in LOG_TRANSPORT + LOG_PANIC if not count[p.pattern]]
    fails += [f"{p.pattern} | {where} | matches {count[p.pattern]} functions of the ELF, exactly one wanted" for p in LOG_PANIC
              if count[p.pattern] > 1]
    fails += [f"{p.pattern} | {where} | matches {count[p.pattern]} of the ELF's {total} functions, more than {LOG_TRANSPORT_SHARE:.0%}"
              for p in LOG_TRANSPORT if count[p.pattern] > LOG_TRANSPORT_SHARE * total]
    if not LOG_TRANSPORT:
        fails.append(f"log_transport | {where} | empty: the check would hold for any code")
    if not LOG_PANIC:
        fails.append(f"log_panic | {where} | empty: the check would hold for any code")
    loggers = []
    bad = []
    for f in parent:
        name = elf.funcs[f][2]
        if f in terminals or "Thunk_" in elf.funcs[f][1] or any(p.search(name) for p in LOG_TRANSPORT):
            continue
        callees = {elf.funcs[through(elf, calls, g)][2] for g in calls[f]}
        if any(p.search(c) for p in LOG_TRANSPORT for c in callees):
            loggers.append(f)
            if not any(p.search(c) for p in LOG_PANIC for c in callees):
                bad.append(f)
    fails += [f"{elf.funcs[f][2][:120]} | {path_of(elf, parent, f)} | calls the log transport and not the panic terminal: "
              f"every function of the flight core's closure that calls the log transport also calls the panic terminal ({where})" for f in bad[:10]]
    if not fails:
        print(f"  PASS: each of the {len(loggers)} functions of the flight core's closure that call the log transport also calls "
              f"the panic terminal ({where})")
        return False
    print(f"  FAIL: logging: {len(bad)} functions of the flight core's closure call the log transport and not the panic terminal")
    for line in fails:
        print(f"FAIL check-ram-code log: {line}")
    return True


def cs_verdict(elf, calls, parent, terminals):
    where = f"{CORES_SHOWN} [core1] critical_section, critical_section_callers"
    acquire = set(elf.names.get(CS_ACQUIRE, ()))
    if len(acquire) != 1:
        print(f"FAIL check-ram-code critical-section: {CS_ACQUIRE} | {where} | matched {len(acquire)} functions (exactly one wanted)")
        return True
    callers = [f for f in parent if f not in terminals and "Thunk_" not in elf.funcs[f][1]
               and any(through(elf, calls, g) in acquire for g in calls[f])]
    bad = [f for f in callers if not any(p.search(elf.funcs[f][2]) for p in CS_CALLERS)]
    fails = [f"{elf.funcs[f][2][:120]} | {path_of(elf, parent, f)} | calls {CS_ACQUIRE} and is no declared caller ({where})"
             for f in bad[:10]]
    owners = collections.defaultdict(list)
    for p in CS_CALLERS:
        hits = [f for f in callers if p.search(elf.funcs[f][2])]
        if not hits:
            fails.append(f"{p.pattern} | {where} | matches no caller of {CS_ACQUIRE} in the flight core's closure")
        elif len(hits) > 1:
            fails.append(f"{p.pattern} | {where} | matches {len(hits)} callers of {CS_ACQUIRE} in the flight core's closure, "
                         f"exactly one wanted")
        for f in hits:
            owners[f].append(p.pattern)
    fails += [f"{elf.funcs[f][2][:120]} | {where} | matched by {len(pats)} entries ({', '.join(pats)}), one wanted"
              for f, pats in owners.items() if len(pats) > 1]
    if not fails:
        print(f"  PASS: each of the {len(callers)} functions of the flight core's closure that call {CS_ACQUIRE} is a declared "
              f"caller ({where})")
        return False
    print(f"  FAIL: critical sections: {len(bad)} functions of the flight core's closure enter one undeclared")
    for line in fails:
        print(f"FAIL check-ram-code critical-section: {line}")
    return True


PANIC_PATHS_SHOWN = 10


def panic_verdict(elf, calls, parent, terminals, ratchet):
    where = f"{CORES_SHOWN} [core1.panic] handlers, [core1.panic.callers]"
    fails = []
    handlers = {f for f, v in elf.funcs.items() if any(p.search(v[2]) for p in PANIC_HANDLERS)}
    fails += [f"{p.pattern} | {where} | handler matches no function of the ELF" for p in PANIC_HANDLERS
              if not any(p.search(v[2]) for v in elf.funcs.values())]
    if not PANIC_HANDLERS:
        fails.append(f"handlers | {where} | empty: the check would hold for any code")
    if not PANIC_ENTRIES:
        fails.append(f"callers | {where} | empty: the check would hold for any code")
    entries = {}
    owners = collections.defaultdict(list)
    for p in PANIC_ENTRIES:
        entries[p] = {f for f, v in elf.funcs.items() if p.search(v[2])}
        if not entries[p]:
            fails.append(f"{p.pattern} | {where} | entry matches no function of the ELF")
        for f in entries[p]:
            owners[f].append(p.pattern)
    fails += [f"{elf.funcs[f][2][:120]} | {where} | matched by {len(pats)} entries ({', '.join(pats)}), one wanted"
              for f, pats in sorted(owners.items()) if len(pats) > 1]
    declared = set(owners) | handlers
    direct = {f: {through(elf, calls, g) for g in calls[f]} for f in parent
              if f not in declared and "Thunk_" not in elf.funcs[f][1]}
    undeclared = sorted(f for f, c in direct.items() if c & handlers)
    fails += [f"{elf.funcs[f][2][:120]} | {path_of(elf, parent, f)} | calls a panic handler directly and is no declared entry "
              f"({where})" for f in undeclared[:PANIC_PATHS_SHOWN]]
    if len(undeclared) > PANIC_PATHS_SHOWN:
        fails.append(f"... | {where} | {len(undeclared) - PANIC_PATHS_SHOWN} more undeclared entries")
    callers_of = collections.defaultdict(set)
    for f, c in calls.items():
        for g in c:
            callers_of[g].add(f)
    to_handler = set(handlers)
    todo = list(handlers)
    while todo:
        for g in callers_of[todo.pop()]:
            if g not in to_handler:
                to_handler.add(g)
                todo.append(g)
    routes = {}
    for f in sorted(direct):
        for c in sorted(calls[f] & terminals):
            t = through(elf, calls, c)
            if t in to_handler and t not in declared:
                routes.setdefault(t, f)
    fails += [f"{elf.funcs[t][2][:120]} | {path_of(elf, parent, f)} -> {elf.funcs[t][2][:70]} | leads to a panic handler and is "
              f"no declared entry ({where})" for t, f in sorted(routes.items())[:PANIC_PATHS_SHOWN]]
    if len(routes) > PANIC_PATHS_SHOWN:
        fails.append(f"... | {where} | {len(routes) - PANIC_PATHS_SHOWN} more undeclared entries")
    callers = {p: sorted(f for f, c in direct.items() if c & entries[p]) for p in PANIC_ENTRIES}
    if ratchet:
        for p, want in PANIC_ENTRIES.items():
            got = callers[p]
            if len(got) > want:
                fails.append(f"{p.pattern} | {where} | {len(got)} flight-core callers, {want} declared: the callers follow")
                fails += [f"{elf.funcs[f][2][:120]} | {path_of(elf, parent, f)} | calls /{p.pattern}/, one of {len(got)} callers, "
                          f"{want} declared ({where})" for f in got[:PANIC_PATHS_SHOWN]]
                if len(got) > PANIC_PATHS_SHOWN:
                    fails.append(f"... | {where} | {len(got) - PANIC_PATHS_SHOWN} more callers of /{p.pattern}/")
            elif len(got) < want:
                fails.append(f"{p.pattern} | {where} | {len(got)} flight-core callers, {want} declared: lower the figure to {len(got)}")
    if not fails:
        every = {f for c in callers.values() for f in c}
        crates = collections.Counter(
            (re.match(r"^[^A-Za-z_]*([A-Za-z_]\w*)::", elf.funcs[f][2]) or [None, "(no crate)"])[1] for f in every)
        shown = ", ".join(f"{p.pattern} {len(c)}" for p, c in callers.items() if c)
        print(f"  PASS: {len(every)} functions of the flight core's closure call a declared panic entry, none a panic handler "
              f"({len(PANIC_ENTRIES)} entries, {'counts as declared' if ratchet else 'counts not compared: no --panic-ratchet'}, "
              f"{where}): {shown or 'no callers'}")
        print("    by crate: " + ", ".join(f"{c} {n}" for c, n in sorted(crates.items(), key=lambda x: (-x[1], x[0]))))
        return False
    print(f"  FAIL: panic paths: {len(fails)} mismatches between the flight core's closure and {CORES_SHOWN}")
    for line in fails:
        print(f"FAIL check-ram-code panic: {line}")
    return True


def main():
    args = sys.argv[1:]
    ratchet = "--panic-ratchet" in args
    args = [a for a in args if a != "--panic-ratchet"]
    args = [a for a in args if a != "--hil"]
    if "--est" in args:
        i = args.index("--est")
        if i + 1 >= len(args):
            fail("--est needs a variant name")
        del args[i : i + 2]
    if "--ctl" in args:
        i = args.index("--ctl")
        if i + 1 >= len(args):
            fail("--ctl needs a variant name")
        del args[i : i + 2]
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
    if "--cores" in args:
        i = args.index("--cores")
        if i + 1 >= len(args):
            fail("--cores needs a file")
        del args[i : i + 2]
    if len(args) != 1:
        fail("usage: tools/check-ram-code.py <elf> [--by-archive [--map <map>]] [--entry-task REGEX] [--cores FILE] [--hil] [--est NAME] [--ctl NAME] [--panic-ratchet]")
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
        f"  data roots {len(droots)} (estimator variant {EST}): {', '.join(f'flight::{n} ({elf.objs[a]} B)' for n, a in zip(DATA_ROOTS, droots))}\n"
        f"  data roots reached {len(dreached)} functions ({sum(elf.funcs[f][0] for f in dreached)} B), "
        f"{len(dseen)} data objects ({sum(dseen.values())} B), {len(dterms)} panic terminals"
    )
    bad |= verdict(elf, xconst, dparent2, ddparent, dseen, dterms, "data roots: ",
                   "  PASS: no data root, and nothing it reaches, lies in XIP (0x10000000-0x1FFFFFFF)")
    bad |= timer_verdict(elf, parent)
    bad |= ownership_verdict(elf, path)
    bad |= hil_verdict(elf)
    bad |= lab_verdict(elf)
    bad |= log_verdict(elf, calls, parent, terminals)
    bad |= cs_verdict(elf, calls, parent, terminals)
    bad |= panic_verdict(elf, calls, parent, terminals, ratchet)
    bad |= double_verdict(elf, calls, parent, terminals, ratchet)

    if archives:
        by_archive(elf, map_path or path + ".map", [
            ("core 1", set(reached) | set(dreached), {**seen_d, **dseen}),
            ("XIP-off", set(xparent), xseen),
        ])
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
