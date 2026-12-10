#!/usr/bin/env python3
"""The SRAM ledger of the release ELF: every byte of the 532 480 B (0x20000000 to _stack_start) in one class.

Usage: tools/mem-ledger.py <elf> [--budget tools/mem-budget.toml] [--audit] [--est NAME]

  (no option)  prints the class table; exit 0.
  --budget F   also checks it against F (tools/mem-budget.toml): exit 1 when a class exceeds its `max` or the
               unallocated SRAM (the core-0 stack minus its required size) is under `reserve_min`.
  --audit      prints the placement audit (docs/memory-audit-20261129.md's tables): every SRAM-resident symbol
               of 256 B or more with its section, size, who reaches it and its placement class.
It also prints "closure constants in XIP": the data extents of the core-1, data-root and XIP-off closures that lie in
the XIP window (R3': 0; tools/check-ram-code.py fails on any); with --budget a figure above 0 fails (exit 1).
--est NAME: the build's estimator variant (feature est-<NAME>), whose data roots tools/cores.toml [est.<NAME>] names (as
tools/check-ram-code.py --est); without it [est] default.
Exit 2: tool error, or the classes do not add up to the SRAM.

Classes (see docs/resources.md R1 to R5 for the layout):
  code core 1          functions of .ram_text that tools/check-ram-code.py's closure reaches from core 1's roots
                       (the long-branch thunks to panic and defmt functions that sit in .ram_text count: core 1 calls them)
  code core 0          the other functions in .ram_text (sram-keep.x and the linker's thunks; core 0 only)
  rodata core 1        constants (the .rodata memory-ram-rodata.x keeps in .ram_text) in the closure's data extents
  rodata core 0        the rest of the constants in .ram_text (fw_settings, and the archives core 1 uses); the
                       other archives' constants are in flash (R3') and not in the ledger
  ram_text gaps        alignment bytes between the symbols of .ram_text's code
  .data                the whole section: the flash-operation routines and qmi-psram's, the flight log ring, the statics with a non-zero start value
  .bss pools           the task pools, `<task>::POOL` (the futures, with the executor's task header)
  .bss estimators      the data roots of the estimator variant (tools/cores.toml [est.<NAME>]: flight::STEER_CORE, VERT, STEER for eskf3)
  .bss core 1 stack    CORE1_STACK
  .bss settings        settings::BUFS
  .bss other           the rest of .bss
  .uninit              defmt-rtt's buffer
  padding              alignment between .ram_text, .data, .bss, .uninit and the stack
  core 0 stack         _stack_start - _stack_end: everything left over

The closure is check-ram-code.py's `reach`: a static may-reach over direct branches, address constants and the
pointers inside the constants it reaches. Blind spot (as there): a pointer handed over at run time, so the
estimators' storage, which core 0 builds and core 1 uses, is not in the closure; the audit classes them by hand.

Needs python3 (stdlib only: tomllib for --budget) and arm-none-eabi-binutils (readelf, objdump, nm).
"""

import sys

sys.dont_write_bytecode = True
import bisect
import collections
import importlib.util
import os
import re

HERE = os.path.dirname(os.path.abspath(__file__))
_spec = importlib.util.spec_from_file_location("check_ram_code", os.path.join(HERE, "check-ram-code.py"))
crc = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(crc)

THRESHOLD = 256

# .bss classes, by the demangled symbol name; first match wins.
BSS_RULES = [
    ("bss_pools", r"::POOL$"),
    ("bss_estimators", crc.DATA_ROOT_RE),
    ("bss_core1_stack", r"::CORE1_STACK$"),
    ("bss_settings_bufs", r"settings::BUFS$"),
]

# name, label, reference ledger (Fable, M5 ELF 5d43f3e), for the report only
CLASSES = [
    ("code_core1", "code, core 1 closure", 196892),
    ("code_core0", "code, core 0 only (sram-keep)", 19342),
    ("ram_text_gaps", "code alignment gaps", None),
    ("rodata_core1", "constants, core 1 closure", 12086),
    ("rodata_core0", "constants, core 0 only", 51962),
    ("data", ".data", 29504),
    ("bss_pools", ".bss task pools", 97000),
    ("bss_estimators", ".bss estimators", 40824),
    ("bss_core1_stack", ".bss CORE1_STACK", 16416),
    ("bss_settings_bufs", ".bss settings::BUFS", 12289),
    ("bss_other", ".bss other", None),
    ("uninit_defmt", ".uninit (defmt buffer)", 8192),
    ("padding", "padding between sections", 392),
    ("stack_core0", "core 0 stack (the residual)", 31936),
]


def fail(msg):
    print(f"mem-ledger: ERROR: {msg}", file=sys.stderr)
    sys.exit(2)


class Ctx:
    pass


def symbols(path, elf, lo, hi):
    """All sized FUNC and OBJECT symbols in SRAM: (addr, size, type, demangled name), sorted, one per address (the largest)."""
    raw = crc.tool("arm-none-eabi-readelf", "-sW", path).splitlines()
    dem = crc.tool("arm-none-eabi-readelf", "-sW", "-C", path).splitlines()
    pat = re.compile(r"^\s*\d+:\s+([0-9a-f]+)\s+(\d+)\s+(\w+)\s+\w+\s+\w+\s+(\w+)\s+(\S.*)$")
    best = {}
    for r, d in zip(raw, dem):
        m, md = pat.match(r), pat.match(d)
        if not m or not md or m.group(3) not in ("FUNC", "OBJECT") or m.group(4) in ("UND", "ABS"):
            continue
        a, s = int(m.group(1), 16) & ~1, int(m.group(2))
        if s and lo <= a < hi:
            if a not in best or s > best[a][0]:
                best[a] = (s, m.group(3), md.group(5))
    return sorted((a, s, t, n) for a, (s, t, n) in best.items())


def nm_symbols(path, names):
    out = {}
    for line in crc.tool("arm-none-eabi-nm", path).splitlines():
        p = line.split()
        if len(p) == 3 and p[2] in names:
            out[p[2]] = int(p[0], 16)
    missing = [n for n in names if n not in out]
    if missing:
        fail(f"symbols not in the ELF: {', '.join(missing)}")
    return out


def closure_roots(patterns):
    old = crc.ROOTS
    crc.ROOTS = [(p, True) for p in patterns]
    return old


def load(path):
    c = Ctx()
    c.path = path
    c.elf = elf = crc.Elf(path)
    c.calls, c.drefs, c.xconst = crc.scan_code(elf, path)
    c.sym = nm_symbols(
        path,
        ["__sram_text", "__eram_code", "__eram_text", "__sdata", "__edata", "__sbss", "__ebss", "__suninit", "__euninit",
         "_stack_end", "_stack_start", "__sram_base", "__sram_top", "__stack_floor_core0", "__stack_margin"],
    )
    c.syms = symbols(path, elf, c.sym["__sram_base"], c.sym["__sram_top"])
    # core 1's closure: check-ram-code.py's own roots
    roots, parent, dparent, seen, terms = crc.reach(elf, c.calls, c.drefs)
    c.c1_roots, c.c1_parent, c.c1_terms, c.c1_data = roots, parent, terms, seen
    c.c1_funcs = set(parent)  # the terminals are reached (called); they just are not followed
    # the XIP-off path: the functions kept in .data (the flash routines, qmi-psram's), and what they reach
    xo_roots = sorted(f for f in elf.funcs if elf.sec_of(f) == ".data")
    c.xo_roots = xo_roots
    c.xo_funcs, c.xo_data = closure_from(elf, c.calls, c.drefs, xo_roots)
    # core 0's interrupt handlers and the interrupt executors' tasks
    default = [a for a in elf.funcs if re.search(r"^DefaultHandler$", elf.funcs[a][1])]
    irq_roots = []
    for i in range(16, 16 + 64):
        v = elf.word(0x1000_0000 + 4 * i)
        if v is None:
            break
        a = v & ~1
        if a in elf.funcs and a not in default and elf.funcs[a][1] not in crc.CORE1_ONLY:
            irq_roots.append(a)
    for a in elf.funcs:
        if re.search(r"TaskStorage<marv_v2_firmware::(" + "|".join(e["task"] for e in crc.CORES["core0"]["executor"].values()) + ")",
                     elf.funcs[a][2]) and a not in default:
            if re.search(r"::poll$", elf.funcs[a][2]):
                irq_roots.append(a)
    c.irq_funcs, c.irq_data = closure_from(elf, c.calls, c.drefs, sorted(set(irq_roots)))
    # R3': the constants (data extents) the core-1, data-root and XIP-off closures reach that lie in the XIP window
    _, _, _, droot_data, _ = crc.reach(elf, c.calls, c.drefs, roots=[], droots=crc.data_roots(elf))
    c.xip_consts = sorted({a: s for d in (c.c1_data, droot_data, c.xo_data) for a, s in d.items()
                           if crc.XIP_LO <= a < crc.XIP_HI}.items())
    return c


def closure_from(elf, calls, drefs, roots):
    """The same closure as check-ram-code.py's, from other roots (it is `reach` with the roots replaced)."""
    old = crc.ROOTS
    crc.ROOTS = [(r"^" + re.escape(elf.funcs[r][1]) + r"$", True) for r in roots]
    try:
        # names that are not unique (aliases at one address) still resolve to the one address
        hits_ok = all(len({a for a in elf.names[elf.funcs[r][1]]}) == 1 for r in roots)
        if not hits_ok:
            fail("a root of the XIP-off or interrupt closure has a name shared by several functions")
        _, parent, _, seen, _ = crc.reach(elf, calls, drefs)
    finally:
        crc.ROOTS = old
    return set(parent), seen


def overlaps(sorted_keys, lo, hi):
    i = bisect.bisect_left(sorted_keys, lo)
    return i < len(sorted_keys) and sorted_keys[i] < hi


def extent_bytes(seen, lo, hi):
    return sum(min(k + sz, hi) - max(k, lo) for k, sz in seen.items() if k < hi and k + sz > lo)


def ledger(c):
    sy, elf = c.sym, c.elf
    SR, EC, ET = sy["__sram_text"], sy["__eram_code"], sy["__eram_text"]
    total = sy["__sram_top"] - sy["__sram_base"]
    L = collections.OrderedDict()
    code = [(a, s) for a, s, t, n in c.syms if t == "FUNC" and SR <= a < EC]
    code_bytes = sum(s for a, s in code)
    c1 = sum(s for a, s in code if a in c.c1_funcs)
    L["code_core1"] = c1
    L["code_core0"] = code_bytes - c1
    L["ram_text_gaps"] = (EC - SR) - code_bytes
    r1 = extent_bytes(c.c1_data, EC, ET)
    L["rodata_core1"] = r1
    L["rodata_core0"] = (ET - EC) - r1
    L["data"] = sy["__edata"] - sy["__sdata"]
    bss = collections.Counter()
    for a, s, t, n in c.syms:
        if sy["__sbss"] <= a < sy["__ebss"] and t == "OBJECT":
            for cls, pat in BSS_RULES:
                if re.search(pat, n):
                    bss[cls] += s
                    break
    for cls, _ in BSS_RULES:
        L[cls] = bss[cls]
    L["bss_other"] = (sy["__ebss"] - sy["__sbss"]) - sum(bss.values())
    L["uninit_defmt"] = sy["__euninit"] - sy["__suninit"]
    L["padding"] = (sy["__sdata"] - ET) + (sy["__sbss"] - sy["__edata"]) + (sy["_stack_end"] - sy["__euninit"])
    L["stack_core0"] = sy["_stack_start"] - sy["_stack_end"]
    order = [k for k, _, _ in CLASSES]
    L = collections.OrderedDict((k, L[k]) for k in order)
    if sum(L.values()) != total or ET != SR + c.elf.secs[".ram_text"]["size"] or SR != sy["__sram_base"]:
        fail(f"the classes add up to {sum(L.values())} B, the SRAM is {total} B (or .ram_text is not {sy['__sram_base']:#x}..__eram_text)")
    return L, total


def print_ledger(c, L, total):
    print(f"mem-ledger: {c.path}")
    print(f"  SRAM {c.sym['__sram_base']:#x}..{c.sym['__sram_top']:#x} = {total} B; core 1 closure: {len(c.c1_funcs)} functions, check-ram-code's")
    print(f"  {'class':34s} {'bytes':>8s} {'%':>6s}   reference (Fable)")
    for k, label, ref in CLASSES:
        r = "" if ref is None else f"{ref:8d}  {100.0 * (L[k] - ref) / ref:+6.2f} %"
        print(f"  {label:34s} {L[k]:8d} {100.0 * L[k] / total:5.1f}%   {r}")
    print(f"  {'total':34s} {sum(L.values()):8d} {100.0:5.1f}%")
    print(f"  closure constants in XIP = {len(c.xip_consts)} ({sum(s for _, s in c.xip_consts)} B; core 1, data roots and XIP-off closures; R3')")
    for a, s in c.xip_consts[:20]:
        print(f"    {a:#010x} ({s} B)")


def check_budget(c, L, total, path):
    import tomllib

    try:
        with open(path, "rb") as f:
            b = tomllib.load(f)
    except (OSError, tomllib.TOMLDecodeError) as e:
        fail(f"{path}: {e}")
    bad = []
    print(f"  budget {path}:")
    for k, label, _ in CLASSES:
        mx = b.get("class", {}).get(k, {}).get("max")
        if k == "stack_core0":
            continue
        if mx is None:
            bad.append((f"class {k} has no max in the budget", f"budget: class {k} | {path} | no max in [class.{k}]"))
            continue
        ok = L[k] <= mx
        print(f"    {label:34s} {L[k]:8d} <= {mx:8d}  {'ok' if ok else 'OVER by %d' % (L[k] - mx)}")
        if not ok:
            bad.append((f"{label}: {L[k]} B over its budget {mx} B by {L[k] - mx} B",
                        f"budget: class {k} | {label} in {c.path} | {L[k]} B > max {mx} B by {L[k] - mx} B, max from {path} [class.{k}]"))
    floor, margin = c.sym["__stack_floor_core0"], c.sym["__stack_margin"]
    need = floor + margin
    unalloc = L["stack_core0"] - need
    mn = b.get("sram", {}).get("reserve_min")
    if mn is None:
        fail(f"{path}: no reserve_min in [sram]")
    ok = unalloc >= mn
    print(f"    {'unallocated (stack - required)':34s} {unalloc:8d} >= {mn:8d}  {'ok' if ok else 'UNDER by %d' % (mn - unalloc)}"
          f"   (core 0 stack {L['stack_core0']} - required {need})")
    if not ok:
        bad.append((f"unallocated SRAM {unalloc} B is under the reserve {mn} B",
                    f"budget: unallocated SRAM | core 0 stack _stack_start - _stack_end in {c.path} | {L['stack_core0']} - required {need} "
                    f"(memory.x __stack_floor_core0 {floor} + __stack_margin {margin}) = {unalloc} B < reserve_min {mn} B, from {path} [sram]"))
    if c.xip_consts:
        bad.append((f"closure constants in XIP = {len(c.xip_consts)}, 0 required (R3')",
                    f"budget: closure constants in XIP | {c.xip_consts[0][0]:#010x} in {c.path} | {len(c.xip_consts)} constants "
                    f"({sum(s for _, s in c.xip_consts)} B) in XIP, 0 required (R3')"))
    if bad:
        print("mem-ledger: FAIL")
        for m, _ in bad:
            print(f"  {m}")
        for _, f in bad:
            print(f"FAIL mem-ledger {f}")
        return 1
    print("mem-ledger: budget ok")
    return 0


# ----------------------------------------------------------------------------------------------------------------
# The audit

MUST, FLASH, PSRAM, UNK = "MUST-SRAM", "FLASH-OK", "PSRAM-CANDIDATE", "UNKNOWN"

# Mutable statics, by demangled name: (regex, placement, who reaches it, reason). First match wins. Written from
# the source of 5d43f3e (src/*.rs) and psram.rs's rules P1 to P6: only core 0's thread-mode tasks may use PSRAM, nothing
# in it is atomic or initialised, no access during or just after a flash operation, no DMA, never from core 1.
DATA_RULES = [
    (r"::POOL$", MUST, "task pool",
     "TaskStorage header: its state word is updated atomically (an atomic RMW outside 0x20000000-0x20082000 hangs, RP2350 2.1.6.2); the futures hold the task's DMA and interrupt-shared buffers"),
    (r"::CORE1_STACK$", MUST, "core 1 stack", "core 1's stack: core 1 may not touch XIP or PSRAM (R1)"),
    (r"::CORE1_VECTOR_TABLE$", MUST, "core 1 NVIC vectors", "core 1's vector table, fetched by hardware at each interrupt entry; XIP-free (R1)"),
    (crc.DATA_ROOT_RE, MUST, "core 1 (pointer handed over by core 0)",
     "the estimators' state: built by core 0, then read and written by core 1 at every IMU sample; the closure cannot see a pointer handed over at run time"),
    (r"flight::LOG$", MUST, "cross-core ring (core 1 writes, core 0 reads)", "the flight log ring: head and tail atomics, core 1 the producer"),
    (r"flight::FLIGHT_[A-Z_]+$", MUST, "cross-core triple buffer / seqlock", "core 0 publishes, core 1 reads (or the reverse) through atomics"),
    (r"(imu1|imu2)::CELLS$", MUST, "cross-core cells (core 1 task, core 0)", "ImuCells: atomics between core 0 and the IMU task"),
    (r"esc::ESC$", MUST, "cross-core seqlock (core 1 writes)", "Seqlock<EscStatus>: the esc task on core 1 publishes"),
    (r"settings::BUFS$", MUST, "XIP-off path: boot-ROM buffer",
     "the three staging sectors handed to the boot ROM's flash erase and program with XIP off; PSRAM is unreachable then (QMI in direct mode, P4)"),
    (r"gnss::GnssAdapter>::new::RX_BUF$", MUST, "IRQ-written (UART1_IRQ)", "BufferedUart's receive ring, written by the UART1 interrupt"),
    (r"rc::(RX_BUF|TX_BUF)$", MUST, "IRQ-written (UART0_IRQ)", "BufferedUart's rings, written by the UART0 interrupt"),
    (r"rc::(SLOTS|SHARED)$", MUST, "SWI_IRQ_0 (interrupt executor) and thread mode", "rc_link runs in the SWI_IRQ_0 handler; PSRAM is for thread mode only (P2)"),
    (r"::(TEXTS)$", MUST, "SWI_IRQ_0 and thread mode", "rc.rs calls text() and take_text() on SWI_IRQ_0; PSRAM is for thread mode only (P2)"),
    (r"store::PARAMS$", MUST, "SWI_IRQ_0 and thread mode", "rc.rs reads and writes parameters through store::with on SWI_IRQ_0 (P2)"),
    (r"mission::STATE$", MUST, "SWI_IRQ_0 and thread mode", "rc.rs calls mission::message and sample on SWI_IRQ_0 (P2)"),
    (r"calibration::CORE0$", MUST, "SWI_IRQ_0 and thread mode", "radio commands call calibration::start and cancel on SWI_IRQ_0 (actions.rs); a critical-section Mutex (P2)"),
    (r"device::(IMU1|IMU2|BARO|MAG|BATT|GNSS|SD)$", MUST, "atomics, cross-task (and cross-core for IMU1/2)", "Device rows: AtomicU32/AtomicBool/AtomicU8 fields, a Watch and a Signal"),
    (r"sd::SIZES$", PSRAM, "core 0 SD task (thread mode)",
     "the SD task is off without PSRAM already; ConstStaticCell's taken flag is atomic and the initial value u32::MAX is in .data, so it needs a PsramBuf and a runtime fill (P3)"),
    (r"sd::(HEADER|READ_BUF)$", UNK, "core 0 SD task (thread mode)",
     "CPU-only if embedded-fatfs copies through its own sector buffer; a DMA target (P5) if BufStream reads or writes whole aligned sectors straight into the caller's slice; not verified"),
    (r"embassy_rp::(gpio::BANK0_WAKERS|dma::CHANNEL_WAKERS|usb::EP_(IN|OUT)_WAKERS)$", MUST, "IRQ-written wakers (IO_IRQ_BANK0, DMA_IRQ_0, USBCTRL_IRQ)", "AtomicWaker slots the interrupt handlers write; BANK0_WAKERS is in core 1's closure"),
    (r"____embassy_main_task.*::(CONFIG_DESC|BOS_DESC)$", UNK, "core 0 USB task (thread mode)",
     "USB descriptor buffers (StaticCell, 257 B each): CPU copies into the USB DPRAM in thread mode; PSRAM only if the USB device may start before PSRAM is ready; 514 B in all"),
    (r"defmt_rtt::BUFFER$", MUST, "debug probe (RTT up-buffer), both cores, interrupts", "the probe reads it over SWD by the _SEGGER_RTT control block; written under a critical section from any context"),
]

def audit(c):
    elf, sy = c.elf, c.sym
    SR, EC, ET = sy["__sram_text"], sy["__eram_code"], sy["__eram_text"]
    c1d = sorted(c.c1_data)
    xod = sorted(c.xo_data)
    ird = sorted(c.irq_data)
    rows = []  # (addr, size, section, name, kind, reach, placement, reason)
    for a, s, t, n in c.syms:
        sec = elf.sec_of(a)
        if sec is None:
            continue
        if sec == ".ram_text" and a < EC:
            kind = "code"
        elif sec == ".ram_text":
            kind = "rodata"
        elif t == "FUNC":
            kind = "code"
        else:
            kind = "data"
        if kind == "code":
            in_c1 = a in c.c1_funcs
            in_xo = a in c.xo_funcs
            in_irq = a in c.irq_funcs
            if sec == ".data":
                rows.append((a, s, sec, n, kind, "XIP-off routine", MUST, "runs while XIP is off: flash erase/program, the PSRAM window re-programming"))
                continue
            if in_c1:
                rows.append((a, s, sec, n, kind, "core-1 closure", MUST, "core 1 runs it with no XIP access (R1)"))
            elif in_xo:
                rows.append((a, s, sec, n, kind, "XIP-off path", MUST, "reached from the routines that run while XIP is off"))
            else:
                rows.append((a, s, sec, n, kind, "core 0 only" + ("; core-0 interrupt path" if in_irq else ""), FLASH,
                             "core 0 only, not on the XIP-off path" + ("; runs in a core-0 interrupt, so XIP-cache misses add latency there" if in_irq else "")))
        elif kind == "rodata":
            hit1 = overlaps(c1d, a, a + s)
            hitx = overlaps(xod, a, a + s)
            hiti = overlaps(ird, a, a + s)
            if hit1:
                rows.append((a, s, sec, n, kind, "core-1 closure", MUST, "constant core 1 reads with no XIP access (R1)"))
            elif hitx:
                rows.append((a, s, sec, n, kind, "XIP-off path", MUST, "read by a routine that runs while XIP is off"))
            else:
                rows.append((a, s, sec, n, kind, "core 0 only" + ("; core-0 interrupt path" if hiti else ""), FLASH,
                             "read-only, core 0 only, not read on the XIP-off path"))
        else:
            reach = "core-1 closure" if overlaps(c1d, a, a + s) else "not in the closure"
            for pat, pl, who, why in DATA_RULES:
                if re.search(pat, n):
                    rows.append((a, s, sec, n, kind, f"{who} ({reach})" if reach == "core-1 closure" else who, pl, why))
                    break
            else:
                rows.append((a, s, sec, n, kind, f"{reach}", UNK, "no rule in tools/mem-ledger.py's DATA_RULES"))
    return rows


def md_audit(c, L, total):
    rows = audit(c)
    big = [r for r in rows if r[1] >= THRESHOLD]
    out = []
    P = out.append
    sy = c.sym
    EC, ET = sy["__eram_code"], sy["__eram_text"]
    cls = collections.Counter()
    for r in big:
        cls[r[6]] += r[1]
    code_rows = [r for r in rows if r[4] == "code" and r[2] == ".ram_text"]
    code_must = sum(r[1] for r in code_rows if r[6] == MUST)
    code_flash = sum(r[1] for r in code_rows if r[6] == FLASH)
    if code_must + code_flash != L["code_core1"] + L["code_core0"]:
        fail("the code rows do not add up to the code classes")
    c1sorted = sorted(c.c1_data)
    ro_xo = extent_bytes({k: v for k, v in c.xo_data.items() if not overlaps(c1sorted, k, k + 1)}, EC, ET)
    ro_must = L["rodata_core1"] + ro_xo
    ro_flash = L["rodata_core0"] - ro_xo
    data_rows = [r for r in rows if r[2] in (".data", ".bss", ".uninit")]
    d_big = {pl: sum(r[1] for r in data_rows if r[1] >= THRESHOLD and r[6] == pl) for pl in (MUST, PSRAM, UNK)}
    d_total = (sy["__edata"] - sy["__sdata"]) + (sy["__ebss"] - sy["__sbss"]) + (sy["__euninit"] - sy["__suninit"])
    d_small = d_total - sum(d_big.values())
    must = code_must + ro_must + d_big[MUST] + d_small
    rest = L["ram_text_gaps"] + L["padding"] + L["stack_core0"]
    if must + code_flash + ro_flash + d_big[PSRAM] + d_big[UNK] + rest != total:
        fail("the audit classes do not add up to the SRAM")
    P(f"ELF `{c.path}`; SRAM {total} B; {len(big)} symbols of {THRESHOLD} B or more, {sum(r[1] for r in big)} B.")
    P("")
    P(f"Symbols of {THRESHOLD} B or more, by placement class:")
    P("")
    P("| Placement class | Symbols | Bytes |")
    P("|---|---:|---:|")
    for pl in (MUST, FLASH, PSRAM, UNK):
        P(f"| {pl} | {sum(1 for r in big if r[6] == pl)} | {cls[pl]} |")
    P(f"| total | {len(big)} | {sum(cls.values())} |")
    P("")
    P("Every byte of the SRAM, by placement class (the symbols above, and the rest of each region by the same rule; a mutable static below 256 B is counted MUST-SRAM, not audited one by one):")
    P("")
    P("| Placement class | Bytes | Of which |")
    P("|---|---:|---|")
    P(f"| MUST-SRAM | {must} | code in .ram_text {code_must} (core 1's closure {L['code_core1']}, the XIP-off path {code_must - L['code_core1']}), constants {ro_must} (core 1's {L['rodata_core1']}, the XIP-off path {ro_xo}), .data/.bss/.uninit {d_big[MUST] + d_small} (the .data routines of the XIP-off path included) ({d_big[MUST]} in symbols of 256 B or more, {d_small} below) |")
    P(f"| FLASH-OK | {code_flash + ro_flash} | code {code_flash}, constants {ro_flash} (core 0 only, not on the XIP-off path) |")
    P(f"| PSRAM-CANDIDATE | {d_big[PSRAM]} | mutable core-0 thread-mode data |")
    P(f"| UNKNOWN | {d_big[UNK]} | mutable data whose DMA or timing use is not verified |")
    P(f"| not a symbol | {rest} | alignment gaps in .ram_text {L['ram_text_gaps']}, padding between sections {L['padding']}, core 0 stack {L['stack_core0']} (the residual) |")
    P(f"| total | {total} | |")
    P("")
    for pl in (MUST, FLASH, PSRAM, UNK):
        sel = sorted((r for r in big if r[6] == pl), key=lambda r: (-r[1], r[0]))
        P(f"### {pl}: {len(sel)} symbols, {sum(r[1] for r in sel)} B")
        P("")
        P("| Size | Section | Symbol | Who reaches it | Why |")
        P("|---:|---|---|---|---|")
        for a, s, sec, n, kind, reach, pl_, why in sel:
            nn = n.replace("|", "\\|")
            nn = nn if len(nn) <= 110 else nn[:107] + "..."
            P(f"| {s} | {sec} {kind} | `{nn}` | {reach} | {why} |")
        P("")
    return "\n".join(out)


def main():
    args = sys.argv[1:]
    budget = None
    do_audit = "--audit" in args
    if "--budget" in args:
        i = args.index("--budget")
        if i + 1 >= len(args):
            fail("--budget needs a file")
        budget = args[i + 1]
        del args[i : i + 2]
    args = [a for a in args if a != "--audit"]
    if "--est" in args:
        i = args.index("--est")
        if i + 1 >= len(args):
            fail("--est needs a variant name")
        del args[i : i + 2]
    if len(args) != 1:
        fail("usage: tools/mem-ledger.py <elf> [--budget FILE] [--audit] [--est NAME]")
    c = load(args[0])
    L, total = ledger(c)
    if do_audit:
        print(md_audit(c, L, total))
        return 0
    print_ledger(c, L, total)
    if budget:
        return check_budget(c, L, total, budget)
    return 0


if __name__ == "__main__":
    sys.exit(main())
