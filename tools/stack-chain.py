#!/usr/bin/env python3
"""Static worst-case stack depth of the release ELF, per root, for both cores.

Usage: tools/stack-chain.py <elf> [--all] [--root REGEX] [--strict] [--gate | --gate-res | --gate-arch] [--budget FILE]
  --all, --root   also print the worst chain of every root (or of those whose id matches REGEX), with frame sizes
  --strict        exit 1 when any root has an UNBOUNDED site (default: exit 0; tool errors exit 2)
  --gate          exit 1 when a stack gate fails (tools/run.sh flashes nothing then); --gate-res only G3, core-0 floor
                  and rc, --gate-arch only S4; --budget the file of rc's limit (default tools/mem-budget.toml):
                    G3, core 1: its computed chain + __stack_margin > its stack (the SIZE of `spawn_core1::<_, SIZE>`);
                    core-0 floor: core 0's larger computed figure (after start-up, or the boot sequence) >
                    __stack_floor_core0, the floor memory.x's stack ASSERT uses, so the floor cannot go stale below the chain;
                    rc: the radio's executor interrupt (tools/cores.toml [core0.executor.rc], with its 108 B frame) >
                    the budget's [stack] rc_irq_max;
                    S4: a function of the settings flash work (settings::save, reload, guarded, load_from_flash,
                    their closures) reachable from any interrupt root of either core, over the edges below with the
                    dispatch resolved to that interrupt's task (none of those functions in the ELF is a tool error);
                    its negative control is the feature save-irq-negative

How a depth is computed
  Per function, the bytes it holds on the stack: sp's delta from its prologue, followed through the function's
  control flow (push, stmdb, vpush, sub sp, str [sp,#-n]! add; pop, ldm, add sp, ldr [sp],#n subtract; a branch
  target takes the delta of the branch that reaches it). So a frame popped before a tail call is not counted, and
  the delta at each call site is what the callee's depth is added to:
  depth(f) = max(deepest point of f, max over call sites of delta at the site + depth(callee)).
  Call sites: bl; a b or b<cc> that leaves the function (a tail call); bx/blx through a register that movw/movt
  or a literal load set to a constant in the same function (this resolves the linker's long-branch thunks).
  Only DIRECT calls are edges. A function whose address is merely formed (a spawn, a vtable) is not a callee.
  The panic machinery (as check-ram-code.py's TERMINAL, but not defmt) is not followed: the core resets there.

Roots (assignments and priorities as set, from tools/cores.toml; a lower P preempts a higher one):
  the thread executor's base, i.e. the stack at the executor's task dispatch (Reset, main, Executor::run, poll),
  plus each task's own poll chain; each interrupt executor of [core0.executor] with its one task; every other core-0
  interrupt handler of the vector table (its [core0.priority], else default_priority; [core1] interrupts that are not
  [core0] shared are not enabled on core 0); the boot sequence (main's own code, then [core0] boot_task); core 1: its
  entry [core1] entry, core1_startup (with the 8 B of its arguments spawn_core1 pushes), spawn_core1's closure,
  core1_main with its executor and tasks, and [core1] interrupts (core 1's NVIC priorities are never set: all P0).
  Each interrupt carries a 108 B exception frame (8 words + 18 FP words = 104 B, counted 108 as memory.x does).
  The deepest nesting of core 0 is the thread chain + the worst interrupt of each priority level (equal
  priorities do not nest).

What it cannot bound, it says so: UNBOUNDED lists every indirect call (blx, or bx through a register that it
cannot resolve) and every recursion reachable from a root, by function and address, with the most stack in use
at the site. The one indirect call it resolves is the executor's task dispatch (`(task.poll_fn)(task)`):
resolved to the tasks of the root in question. A root's printed depth with UNBOUNDED sites is a lower bound.
The memory.x margin of 2 KiB is what stands for them (waker and critical-section calls, core::fmt, the USB
handlers, the boot ROM's flash routines, device callbacks).

Needs python3 (stdlib only) and arm-none-eabi-binutils (readelf, objdump); symbols from check-ram-code.py.
"""

import sys

sys.dont_write_bytecode = True
import importlib.util
import collections
import os
import re
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
_spec = importlib.util.spec_from_file_location("check_ram_code", os.path.join(HERE, "check-ram-code.py"))
crc = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(crc)

EXC_FRAME = 108  # B: 104 B hardware frame with the FP context, as memory.x counts it

COND = "eq ne cs hs cc lo mi pl vs vc hi ls ge lt gt le".split()
BCOND = {"b"} | {"b" + c for c in COND}
REG = re.compile(r"^(r\d+|sb|sl|fp|ip|sp|lr|pc)$")


def reglist(ops):
    inner = ops[ops.index("{") + 1 : ops.index("}")]
    out = []
    for part in inner.split(","):
        part = part.strip()
        if part:
            out.append(part)
    return out


def fpcount(ops):
    n = 0
    inner = ops[ops.index("{") + 1 : ops.index("}")]
    for part in inner.split(","):
        part = part.strip()
        if not part:
            continue
        w = 2 if part[0] == "d" else 1
        if "-" in part:
            lo, hi = part.split("-")
            n += (int(hi[1:]) - int(lo[1:]) + 1) * w
        else:
            n += w
    return 4 * n


class Func:
    __slots__ = ("addr", "maxd", "calls", "indirect", "unknown", "disp")

    def __init__(self, addr):
        self.addr = addr
        self.maxd = 0
        self.calls = []  # (delta at the site, callee start, site address)
        self.indirect = []  # (site address, delta, text)
        self.unknown = []  # (site address, text)
        self.disp = []  # site addresses of the executor dispatch (indirect), filled by the resolver


def disassemble(path):
    out = subprocess.run(
        ["arm-none-eabi-objdump", "-d", "--no-show-raw-insn", path], capture_output=True, text=True, check=True
    ).stdout
    per = collections.defaultdict(list)  # filled by caller with function lookup
    rows = []
    for line in out.splitlines():
        if "\t" not in line:
            continue
        p = line.split("\t")
        if len(p) < 2 or not p[0].strip().endswith(":"):
            continue
        try:
            a = int(p[0].strip()[:-1], 16)
        except ValueError:
            continue
        mn = p[1].strip()
        ops = p[2].strip() if len(p) > 2 else ""
        rows.append((a, mn, ops))
    return rows


def analyse(elf, rows):
    """Per function: Func."""
    per = collections.defaultdict(list)
    for a, mn, ops in rows:
        if mn.startswith("."):
            continue
        f = elf.func_of(a)
        if f is not None:
            per[f].append((a, mn, ops))
    res = {}
    for f, ins in per.items():
        res[f] = analyse_function(elf, f, ins)
    return res


def analyse_function(elf, f, ins):
    fn = Func(f)
    fend = f + elf.funcs[f][0]
    tdelta = {}
    done = False
    it = 0
    while not done and it < 4:
        it += 1
        before = dict(tdelta)
        fn.maxd = 0
        fn.calls, fn.indirect, fn.unknown = [], [], []
        cur = 0
        prev_term = True
        dispatch_delta = None
        rc = {}
        for a, mn, ops in ins:
            if a in tdelta:
                cur = tdelta[a] if prev_term else max(cur, tdelta[a])
                rc = {}
            elif prev_term and a != f:
                cur = dispatch_delta if dispatch_delta is not None else fn.maxd
                rc = {}
            prev_term = False
            m = mn[:-2] if mn.endswith((".n", ".w")) else mn
            ops_c = ops.split("@")[0].split(";")[0].strip()
            # ---- sp effects
            if m in ("push", "stmdb") and "{" in ops_c and (m == "push" or ops_c.startswith("sp!")):
                cur += 4 * len(reglist(ops_c))
            elif m in ("vpush",) or (m == "vstmdb" and ops_c.startswith("sp!")):
                cur += fpcount(ops_c)
            elif m in ("pop", "ldmia", "ldm") and "{" in ops_c and (m == "pop" or ops_c.startswith("sp!")):
                regs = reglist(ops_c)
                cur -= 4 * len(regs)
                if "pc" in regs:
                    prev_term = True
            elif m in ("vpop",) or (m == "vldmia" and ops_c.startswith("sp!")):
                cur -= fpcount(ops_c)
            elif m in ("sub", "subw") and ops_c.startswith("sp,"):
                mm = re.match(r"sp, (?:sp, )?#(\d+)$", ops_c)
                if mm:
                    cur += int(mm.group(1))
                else:
                    mm = re.match(r"sp, (?:sp, )?(\w+)$", ops_c)
                    if mm and mm.group(1) in rc:
                        cur += rc[mm.group(1)]
                    else:
                        fn.unknown.append((a, f"{mn} {ops_c}"))
            elif m in ("add", "addw") and ops_c.startswith("sp,"):
                mm = re.match(r"sp, (?:sp, )?#(\d+)$", ops_c)
                if mm:
                    cur -= int(mm.group(1))
                elif re.match(r"sp, (?:sp, )?\w+$", ops_c):
                    fn.unknown.append((a, f"{mn} {ops_c}"))
            elif m in ("str", "strd") and re.search(r"\[sp, #-(\d+)\]!", ops_c):
                cur += int(re.search(r"\[sp, #-(\d+)\]!", ops_c).group(1))
            elif m in ("ldr", "ldrd") and re.search(r"\[sp\], #(\d+)", ops_c):
                cur -= int(re.search(r"\[sp\], #(\d+)", ops_c).group(1))
                if ops_c.startswith("pc,"):
                    prev_term = True
            elif m in ("mov", "movs") and ops_c.startswith("sp,"):
                fn.unknown.append((a, f"{mn} {ops_c}"))
            elif m in ("bic", "and") and ops_c.startswith("sp,"):
                fn.unknown.append((a, f"{mn} {ops_c}"))
            # ---- constants in registers (thunks, literal function pointers)
            elif m == "movw":
                mm = re.match(r"(\w+), #(\d+)", ops_c)
                if mm:
                    rc[mm.group(1)] = int(mm.group(2))
            elif m == "movt":
                mm = re.match(r"(\w+), #(\d+)", ops_c)
                if mm and mm.group(1) in rc:
                    rc[mm.group(1)] = (int(mm.group(2)) << 16) | (rc[mm.group(1)] & 0xFFFF)
            elif m == "ldr" and "[pc" in ops_c:
                mm = re.match(r"(\w+), ", ops_c)
                ca = re.search(r"@ \(([0-9a-f]+)", ops)
                w = elf.word(int(ca.group(1), 16)) if ca else None
                if mm and w is not None:
                    rc[mm.group(1)] = w
            elif not m.startswith(("b", "cb", "cmp", "cmn", "tst", "teq", "str", "it", "nop", "udf", "dmb", "dsb", "isb", "vstr", "vcmp")):
                mm = re.match(r"(\w+),", ops_c)
                if mm and mm.group(1) in rc:
                    del rc[mm.group(1)]
                if m.startswith(("ldm", "pop", "ldrd", "bl")):
                    for r in re.findall(r"\b(r\d+|ip)\b", ops_c):
                        rc.pop(r, None)
            fn.maxd = max(fn.maxd, cur)
            # ---- control flow
            tgt = None
            mt = re.search(r"(?:^|, |\s)([0-9a-f]{6,8}) <", ops)
            if mt:
                tgt = int(mt.group(1), 16)

            def callee_of(t):
                g = elf.func_of(t)
                return g

            if m == "bl" or (len(m) == 4 and m.startswith("bl") and m[2:] in COND):
                g = callee_of(tgt) if tgt is not None else None
                if g is not None:
                    fn.calls.append((cur, g, a))
                else:
                    fn.unknown.append((a, f"{mn} {ops_c}: target not in a function"))
            elif m in BCOND or m in ("cbz", "cbnz"):
                t = tgt
                if t is None:
                    fn.unknown.append((a, f"{mn} {ops_c}"))
                else:
                    g = callee_of(t)
                    if g is not None and g != f and (t == g or not (f <= t < fend)):
                        fn.calls.append((cur, g, a))  # tail call
                    elif f <= t < fend:
                        tdelta[t] = max(tdelta.get(t, -1), cur)
                    if m == "b":
                        prev_term = True
            elif m in ("blx", "bx") or (len(m) == 5 and m[:3] in ("blx", "bx") ) or (m.startswith("bx") and m[2:] in COND):
                r = ops_c.split(",")[0].strip()
                if m.startswith("bx") and r == "lr":
                    prev_term = prev_term or (m == "bx")
                    if m == "bx":
                        prev_term = True
                elif r in rc:
                    g = elf.func_of(rc[r])
                    if g is not None:
                        fn.calls.append((cur, g, a))
                    else:
                        fn.unknown.append((a, f"{mn} {r}: constant {rc[r]:#x} not in a function"))
                    if m.startswith("bx"):
                        prev_term = True
                else:
                    fn.indirect.append((a, cur, f"{mn} {r}"))
                    if m.startswith("bx"):
                        prev_term = True
            elif m in ("tbb", "tbh"):
                dispatch_delta = cur
                prev_term = True
        done = tdelta == before
    return fn

# Panic machinery: not followed (the core stops and resets there). check-ram-code.py's TERMINAL without defmt,
# whose logging calls are on the ordinary paths and are followed here.
PANIC = re.compile(
    r"4core9panicking|13unwrap_failed|13expect_failed|^rust_begin_unwind$|^__defmt_default_panic$|11panic_probe"
    r"|^HardFault|^DefaultHandler|4core5slice5index\w*_fail|4core3str\w*slice_error_fail|4core4cell\w*panic_already"
)

# The executor's task dispatch, `(task.poll_fn)(task)`: the one indirect call this tool resolves. rustc merged
# `raw::Executor::poll` with `InterruptExecutor::on_interrupt`, so one function serves every executor.
DISPATCH_FN = re.compile(
    r"embassy_executor::(raw::(Sync)?Executor>::poll|platform::interrupt::InterruptExecutor>::on_interrupt)"
)

TASK_POLL = re.compile(r"<embassy_executor::raw::TaskStorage<(.*)>>::poll$")

try:
    CORE0_PRIO = crc.CORES["core0"]["priority"]
    CORE0_DEFAULT_PRIO = crc.CORES["core0"]["default_priority"]
    CORE0_NOT_ENABLED = set(crc.CORE1_ONLY)
    CORE1_IRQS = crc.CORES["core1"]["interrupts"]
    IRQ_EXEC = {e["irq"]: e["task"] for e in crc.CORES["core0"]["executor"].values()}
    RC_IRQ = crc.CORES["core0"]["executor"]["rc"]["irq"]
    BOOT_TASK = crc.CORES["core0"]["boot_task"]
    CORE1_ENTRY = crc.CORES["core1"]["entry"]
except (KeyError, TypeError, AttributeError) as e:
    print(f"stack-chain: ERROR: {crc.CORES_PATH}: {e!r}", file=sys.stderr)
    sys.exit(2)
# Core 1's entry: spawn_core1 starts core 1 in core1_startup with sp 8 B below the stack's top (its two stack
# arguments); the stack's size is spawn_core1's const generic SIZE (embassy-rp 0.10.0 multicore.rs:190, 246-264).
CORE1_ENTRY_ARGS = 8
SPAWN_CORE1 = re.compile(r"^embassy_rp::multicore::spawn_core1::<.*, (\d+)>$")
# S4: the settings flash work, which runs only in thread mode (the flash saver task, main at boot, save-loop's task).
SAVE_FNS = re.compile(r"(?<!\w)marv_v2_firmware::settings::(save|reload|guarded|load_from_flash)(::|$)")

SITE_KIND = [
    (r"core::fmt|core::panic::panic_info|core::char|debug_(struct|tuple)", "dyn core::fmt::Write / Debug (formatting)"),
    (r"AtomicWaker|WakerRegistration|waker::wake|embassy_time_queue|Queue>::|Watch|watch::", "Waker vtable (wake/register)"),
    (r"defmt_rtt|_defmt_|defmt::", "defmt logger"),
    (r"flash::ram_helpers", "boot ROM function pointer (flash routines)"),
    (r"critical_section|CriticalSection|blocking_mutex", "critical-section impl"),
    (r"embassy_usb|usb_cdc|Handler", "dyn embassy_usb::Handler / driver"),
]


def site_kind(name):
    for pat, kind in SITE_KIND:
        if re.search(pat, name):
            return kind
    return "other"


class Walk:
    def __init__(self, elf, F):
        self.elf, self.F = elf, F
        self.panic = {a for a in elf.funcs if PANIC.search(elf.funcs[a][1])}
        self.dispatch = set()  # indirect call sites that are the executor's dispatch
        self.dispatch_fns = set()
        for a, f in F.items():
            if DISPATCH_FN.search(elf.funcs[a][2]):
                self.dispatch_fns.add(a)
                for s, d, t in f.indirect:
                    self.dispatch.add(s)

    def name(self, a):
        return self.elf.funcs[a][2]

    def deepest(self, root, targets):
        """Deepest chain from root with the executor dispatch resolved to `targets` (None: depth to the dispatch).
        Returns (bytes, path [(function, bytes this function holds at its call to the next)], unbounded) or None
        when targets is None and the dispatch is not reachable from root. unbounded: {(kind, site, function): the
        most stack in use at that site, counted from root's entry}."""
        memo, onpath = {}, set()
        sys.setrecursionlimit(20000)

        def merge(dst, src, off):
            for k, v in src.items():
                if dst.get(k, -1) < v + off:
                    dst[k] = v + off

        def go(f):
            if f in memo:
                return memo[f]
            fn = self.F.get(f)
            if f in self.panic or fn is None:
                return (0, [], {}) if targets is not None else None
            onpath.add(f)
            unb = {}
            best = (fn.maxd, [(f, fn.maxd)]) if targets is not None else None
            for d, g, s in fn.calls:
                if g in onpath:
                    merge(unb, {("RECURSION", s, f): 0}, d)
                    continue
                sub = go(g)
                if sub is None:
                    continue
                merge(unb, sub[2], d)
                if best is None or d + sub[0] > best[0]:
                    best = (d + sub[0], [(f, d)] + sub[1])
            for s, d, t in fn.indirect:
                if s in self.dispatch:
                    if targets is None and (best is None or d > best[0]):
                        best = (d, [(f, d)])
                    for tg in targets or ():
                        if tg in onpath:
                            continue
                        sub = go(tg)
                        merge(unb, sub[2], d)
                        if best is None or d + sub[0] > best[0]:
                            best = (d + sub[0], [(f, d)] + sub[1])
                else:
                    merge(unb, {("INDIRECT", s, f): 0}, d)
            for s, t in fn.unknown:
                merge(unb, {("SP", s, f): 0}, fn.maxd)
            onpath.discard(f)
            res = None if best is None else (best[0], best[1], unb)
            memo[f] = res
            return res

        return go(root)

    def path_to(self, root, targets, goal):
        """A call path from root to a function in `goal` over the same edges as `deepest` (the dispatch resolved to
        `targets`), or None."""
        prev, todo = {root: None}, [root]
        while todo:
            f = todo.pop()
            if f in goal:
                out = []
                while f is not None:
                    out.append(f)
                    f = prev[f]
                return out[::-1]
            fn = self.F.get(f)
            if f in self.panic or fn is None:
                continue
            nxt = [g for d, g, s in fn.calls]
            if any(s in self.dispatch for s, d, t in fn.indirect):
                nxt += list(targets)
            for g in nxt:
                if g not in prev:
                    prev[g] = f
                    todo.append(g)
        return None


def find_one(elf, pat, what, required=True):
    hits = sorted({a for n, st in elf.names.items() if re.search(pat, n) and "Thunk_" not in n for a in st})
    if len(hits) != 1:
        if required or hits:
            raise SystemExit(f"stack-chain: ERROR: {what} /{pat}/ matched {len(hits)} functions (exactly one wanted)")
        return None
    return hits[0]


def resolve_thunk(elf, F, a):
    """A long-branch thunk's real target (the only call it makes), else a itself."""
    seen = 0
    while a in F and "Thunk_" in elf.funcs[a][1] and len(F[a].calls) == 1 and seen < 4:
        a = F[a].calls[0][1]
        seen += 1
    return a


def fmt_chain(w, bytes_, path, indent="      "):
    out = []
    for f, d in path:
        out.append(f"{indent}{d:6d}  {w.name(f)[:150]}")
    return "\n".join(out)


def fmt_unb(unb):
    if not unb:
        return ""
    return f"  UNBOUNDED({len(unb)} site(s), deepest at {max(unb.values())} B)"


def main():
    args = sys.argv[1:]
    strict = "--strict" in args
    gate_res = "--gate" in args or "--gate-res" in args
    gate_arch = "--gate" in args or "--gate-arch" in args
    gate = gate_res or gate_arch
    budget = os.path.join(HERE, "mem-budget.toml")
    if "--budget" in args:
        i = args.index("--budget")
        if i + 1 >= len(args):
            print("stack-chain: ERROR: --budget needs a file", file=sys.stderr)
            return 2
        budget = args[i + 1]
        del args[i : i + 2]
    allpaths = "--all" in args
    only = None
    if "--root" in args:
        i = args.index("--root")
        only = re.compile(args[i + 1])
        del args[i + 1]
    args = [a for a in args if not a.startswith("--")]
    if len(args) != 1:
        print("usage: tools/stack-chain.py <elf> [--all] [--strict] [--gate | --gate-res | --gate-arch] [--budget FILE] [--root REGEX]", file=sys.stderr)
        return 2
    path = args[0]
    elf = crc.Elf(path)
    c0cfg = crc.CORES["core0"]
    named = ([("[core1] interrupts", n) for n in crc.CORES["core1"]["interrupts"]]
             + [("[core0] shared", n) for n in c0cfg["shared"]]
             + [("[core0.priority]", n) for n in c0cfg["priority"]]
             + [(f"[core0.executor.{k}] irq", e["irq"]) for k, e in c0cfg["executor"].items()])
    for table, nm in named:
        hits = {a for n, st in elf.names.items() if n == nm and "Thunk_" not in n for a in st}
        if len(hits) != 1:
            print(f"stack-chain: ERROR: {table} name {nm} matched {len(hits)} functions (exactly one wanted) in {path}, from {crc.CORES_PATH}", file=sys.stderr)
            return 2
    F = analyse(elf, disassemble(path))
    w = Walk(elf, F)
    if not w.dispatch:
        raise SystemExit("stack-chain: ERROR: the executor dispatch (the indirect call in raw::Executor::poll) not found")
    sites = {}  # unbounded site -> {root: deepest}
    chains = []  # (id, bytes, path) for --all / --root

    def reach(rid, res):
        if res is not None:
            for k, v in res[2].items():
                sites.setdefault(k, {})[rid] = max(v, sites.get(k, {}).get(rid, 0))
            chains.append((rid, res[0], res[1]))
        return res

    # Tasks: every TaskStorage<...>::poll. In .ram_text: core 1's, else core 0's.
    tasks = {}
    for a in elf.funcs:
        m = TASK_POLL.search(elf.funcs[a][2])
        if m:
            nm = re.sub(r"marv_v2_firmware::", "", m.group(1))
            tasks[a] = re.sub(r"::\w*inner_function::\{closure#0\}$", "", nm)
    core1_tasks = {a: n for a, n in tasks.items() if elf.sec_of(a) == ".ram_text"}
    c0 = {a: n for a, n in tasks.items() if a not in core1_tasks}
    irq_task = {}
    for irq, pat in IRQ_EXEC.items():
        hit = [a for a, n in c0.items() if re.search(pat, n)]
        if len(hit) != 1:
            raise SystemExit(f"stack-chain: ERROR: the task of {irq} /{pat}/ matched {len(hit)} tasks")
        irq_task[irq] = hit[0]
    boot = [a for a, n in c0.items() if re.search(BOOT_TASK, n)]
    if len(boot) != 1:
        raise SystemExit("stack-chain: ERROR: the boot task not found")
    boot = boot[0]
    thread_tasks = {a: n for a, n in c0.items() if a not in irq_task.values() and a != boot}

    # Interrupt handlers: the vector table's device entries that are not DefaultHandler.
    default = find_one(elf, r"^DefaultHandler$", "DefaultHandler")
    irq = {}
    for i in range(16, 16 + 64):
        v = elf.word(0x1000_0000 + 4 * i)
        if v is None:
            break
        a = v & ~1
        if a != default and a in F:
            irq[elf.funcs[a][1]] = a
    reset = find_one(elf, r"^Reset$", "Reset")
    main_f = find_one(elf, r"^main$", "main")
    sym = {}
    for line in crc.tool("arm-none-eabi-nm", "-S", path).splitlines():
        p = line.split()
        if len(p) >= 3 and p[-1] in ("_stack_start", "_stack_end", "__stack_margin", "__stack_floor_core0"):
            sym[p[-1]] = int(p[0], 16)

    print(f"stack-chain: {path}")
    print(f"  {len(F)} functions with a body; the executor dispatch: {len(w.dispatch)} indirect call(s) in {len(w.dispatch_fns)} function(s), resolved per root; {len(w.panic)} panic functions not followed")
    print(f"  tasks: core 0 thread {len(thread_tasks)}, interrupt executors {len(irq_task)}, boot 1; core 1 {len(core1_tasks)}")
    print("  frames: bytes of sp the function holds at the call to the next one in the chain (the last: its deepest point)")
    print()

    print("== CORE 0 ==")
    base = reach("base", w.deepest(reset, None))
    if base is None:
        raise SystemExit("stack-chain: ERROR: Reset does not reach the executor dispatch")
    print(f"thread base (Reset to the executor's task dispatch): {base[0]} B")
    print(fmt_chain(w, base[0], base[1]))
    T = {}
    for a, n in thread_tasks.items():
        T[a] = reach("T0:" + n, w.deepest(a, (a,)))
    print("thread-mode task polls, deepest first (the poll's own chain, then base + chain):")
    for a, b in sorted(T.items(), key=lambda x: -x[1][0]):
        print(f"  {thread_tasks[a][:44]:44s} {b[0]:6d} B  {b[0] + base[0]:6d} B{fmt_unb(b[2])}")
    wt = max(T, key=lambda a: T[a][0])
    print(f"worst: {thread_tasks[wt]}")
    print(fmt_chain(w, T[wt][0], T[wt][1]))
    print()
    bt = reach("boot", w.deepest(main_f, (boot,)))
    print(f"boot (main's own code, then the executor and the main task): {bt[0]} B{fmt_unb(bt[2])}")
    print(fmt_chain(w, bt[0], bt[1]))
    print()
    levels = collections.defaultdict(list)
    for nm, a in sorted(irq.items()):
        if nm in CORE0_NOT_ENABLED:
            continue
        pr = CORE0_PRIO.get(nm, CORE0_DEFAULT_PRIO)
        res = reach("IRQ0:" + nm, w.deepest(a, (irq_task[nm],) if nm in irq_task else ()))
        if res is not None:
            levels[pr].append((nm, res[0] + EXC_FRAME, res[2]))
    rc_bytes = next((b for nm, b, u in levels.get(CORE0_PRIO.get(RC_IRQ, CORE0_DEFAULT_PRIO), []) if nm == RC_IRQ), None)
    print(f"core 0 interrupts, each with its {EXC_FRAME} B exception frame (equal priorities do not nest):")
    worst_level = {}
    for pr in sorted(levels):
        for nm, b, unb in sorted(levels[pr], key=lambda x: -x[1]):
            print(f"  P{pr}  {nm:14s} {b:6d} B{fmt_unb(unb)}")
        worst_level[pr] = max(levels[pr], key=lambda x: x[1])
    print()
    total0 = base[0] + T[wt][0] + sum(v[1] for v in worst_level.values())
    unb0 = set(T[wt][2]) | set(base[2])
    for v in worst_level.values():
        unb0 |= set(v[2])
    print("core 0 after start-up, deepest nesting = base + worst thread task + the worst interrupt of each level (P3, P1, P0):")
    print(f"  {base[0]} + {T[wt][0]} " + " ".join(f"+ {v[1]}" for pr, v in sorted(worst_level.items(), reverse=True))
          + f" = {total0} B ({', '.join('P%d %s' % (pr, v[0]) for pr, v in sorted(worst_level.items(), reverse=True))})")
    if unb0:
        print(f"  UNBOUNDED: {len(unb0)} site(s) on the roots of this sum: the bound is a lower bound")
    if boot and bt:
        print(f"  boot sequence instead: {bt[0]} + the worst P0 interrupt {worst_level[0][1]} = {bt[0] + worst_level[0][1]} B")
    worst0 = max(total0, bt[0] + worst_level[0][1])
    if "_stack_start" in sym and "_stack_end" in sym:
        avail = sym["_stack_start"] - sym["_stack_end"]
        print(f"  the stack (_stack_start - _stack_end): {avail} B; headroom over the larger bounded figure: {avail - max(total0, bt[0] + worst_level[0][1])} B")
    print()

    print("== CORE 1 ==")
    c1root = find_one(elf, CORE1_ENTRY, "core1_startup")
    tg1 = tuple(sorted(core1_tasks))
    b1 = reach("core1_startup", w.deepest(c1root, tg1))
    b1 = (CORE1_ENTRY_ARGS + b1[0], b1[1], b1[2])
    print(f"core1_startup, core 1's entry ({CORE1_ENTRY_ARGS} B of its arguments, then core1_main's init, or the executor with the worst task): {b1[0]} B{fmt_unb(b1[2])}")
    print(fmt_chain(w, b1[0], b1[1]))
    base1 = w.deepest(c1root, None)
    base1 = (CORE1_ENTRY_ARGS + base1[0],) + base1[1:]
    print(f"  thread base (core 1's entry to the dispatch, with the {CORE1_ENTRY_ARGS} B): {base1[0]} B")
    for a, n in sorted(core1_tasks.items(), key=lambda x: x[1]):
        b = reach("T1:" + n, w.deepest(a, (a,)))
        print(f"  task {n[:40]:40s} {b[0]:6d} B  {b[0] + base1[0]:6d} B{fmt_unb(b[2])}")
    c1irq = []
    for nm in CORE1_IRQS:
        if nm not in irq:
            print(f"  note: {nm} is not in the vector table")
            continue
        res = reach("IRQ1:" + nm, w.deepest(irq[nm], ()))
        c1irq.append((nm, res[0] + EXC_FRAME, res[2]))
        print(f"  P0 {nm:14s} {res[0] + EXC_FRAME:6d} B{fmt_unb(res[2])}   (core 1's NVIC priorities are never set: all P0, no nesting)")
    wi = max(c1irq, key=lambda x: x[1])
    unb1 = set(b1[2]) | set(wi[2])
    total1 = b1[0] + wi[1]
    print(f"core 1 after start-up, deepest = the chain from its entry + the worst interrupt: {b1[0]} + {wi[1]} ({wi[0]}) = {total1} B"
          + (f"; UNBOUNDED: {len(unb1)} site(s): a lower bound" if unb1 else ""))
    sizes = sorted({int(m.group(1)) for a, f in elf.funcs.items() if (m := SPAWN_CORE1.match(f[2]))})
    stack1 = [a for n, st in elf.onames.items() if re.search(r"(?<!\w)marv_v2_firmware::CORE1_STACK$", n) for a in st]
    if len(sizes) != 1 or len(stack1) != 1 or elf.objs[stack1[0]] < sizes[0]:
        raise SystemExit(f"stack-chain: ERROR: core 1's stack size: spawn_core1::<_, SIZE> gave {sizes}, "
                         f"CORE1_STACK {[elf.objs[a] for a in stack1]} B (one size, held by the one CORE1_STACK, wanted)")
    size1 = sizes[0] // 8 * 8
    print(f"  the stack (spawn_core1::<_, {sizes[0]}>, CORE1_STACK {elf.objs[stack1[0]]} B): {size1} B; headroom: {size1 - total1} B")
    print()

    if allpaths or only:
        for rid, b, p in chains:
            if only and not only.search(rid):
                continue
            print(f"-- {rid}: {b} B")
            print(fmt_chain(w, b, p))
        print()

    if sites:
        print(f"UNBOUNDED: {len(sites)} site(s) in the roots above that this tool cannot bound (indirect calls through a register it cannot resolve; recursion):")
        print("  per function: sites, kind, and the most stack in use at a site (from the entry of the root where that is deepest)")
        byfn = collections.defaultdict(list)
        for (kind, s, f), rts in sites.items():
            byfn[(f, kind)].append((s, rts))
        for (f, kind), lst in sorted(byfn.items(), key=lambda x: (-max(max(r.values()) for s, r in x[1]), x[0][0])):
            ins = ", ".join(sorted({t.split()[0] for a2, d, t in F[f].indirect if a2 in {s for s, _ in lst}})) if kind == "INDIRECT" else ""
            deepest = max(max(r.values()) for s, r in lst)
            nroots = len({rid for s, r in lst for rid in r})
            k = site_kind(w.name(f)) if kind == "INDIRECT" else kind
            print(f"  {len(lst):2d} x {ins or kind:12s} deepest {deepest:6d} B, {nroots:2d} root(s)  [{k}]  {w.name(f)[:100]}")
    else:
        print("UNBOUNDED: none")
    bad = False
    if gate:
        print("gates:")
    if gate_res:
        need = [n for n in ("__stack_margin", "__stack_floor_core0") if n not in sym]
        if need:
            raise SystemExit(f"stack-chain: ERROR: symbols not in the ELF (memory.x defines them): {', '.join(need)}")
        import tomllib

        try:
            with open(budget, "rb") as fh:
                rc_max = tomllib.load(fh)["stack"]["rc_irq_max"]
        except (OSError, KeyError, tomllib.TOMLDecodeError) as e:
            raise SystemExit(f"stack-chain: ERROR: {budget}: [stack] rc_irq_max: {e}")
        margin, floor = sym["__stack_margin"], sym["__stack_floor_core0"]
        g3 = total1 + margin <= size1
        f0 = worst0 <= floor
        rc_ok = rc_bytes is not None and rc_bytes <= rc_max
        print(f"  G3 core 1: chain {total1} + margin {margin} = {total1 + margin} B <= its stack {size1} B: {'PASS' if g3 else 'FAIL'}")
        print(f"  core-0 floor: computed {worst0} B (after start-up {total0}, boot {bt[0] + worst_level[0][1]}) <= memory.x's floor {floor} B: {'PASS' if f0 else 'FAIL'}")
        print(f"  rc: {RC_IRQ} {rc_bytes} B (with its {EXC_FRAME} B frame) <= {rc_max} B: {'PASS' if rc_ok else 'FAIL'}")
        if not g3:
            print(f"FAIL stack-chain G3: chain core1_startup + {wi[0]} | CORE1_STACK, spawn_core1::<_, {sizes[0]}> in {path} | "
                  f"{total1} + margin {margin} = {total1 + margin} B > stack {size1} B (src/main.rs CORE1_STACK_BYTES, memory.x __stack_margin)")
        if not f0:
            which = "after start-up" if total0 >= bt[0] + worst_level[0][1] else "boot"
            print(f"FAIL stack-chain core-0 floor: core 0 chain {which} | _stack_start - _stack_end in {path} | "
                  f"computed {worst0} B > floor {floor} B (memory.x __stack_floor_core0)")
        if not rc_ok:
            print(f"FAIL stack-chain rc: chain {RC_IRQ} | {RC_IRQ} and its task {c0[irq_task[RC_IRQ]]} in {path} | "
                  f"{rc_bytes} B with its {EXC_FRAME} B frame > {rc_max} B ({budget} [stack] rc_irq_max)")
        bad = not (g3 and f0 and rc_ok)
    if gate_arch:
        save_fns = {a for a in F if SAVE_FNS.search(w.name(a))}
        if not save_fns:
            raise SystemExit(f"stack-chain: ERROR: S4: no function matches /{SAVE_FNS.pattern}/")
        irq_roots = [("IRQ0:" + nm, a, (irq_task[nm],) if nm in irq_task else ()) for nm, a in sorted(irq.items())
                     if nm not in CORE0_NOT_ENABLED]
        irq_roots += [("IRQ1:" + nm, irq[nm], ()) for nm in CORE1_IRQS if nm in irq]
        s4 = [(rid, p) for rid, a, tg in irq_roots if (p := w.path_to(a, tg, save_fns))]
        print(f"  S4: settings flash work ({len(save_fns)} functions) from the {len(irq_roots)} interrupt roots: "
              f"{'PASS, reached from none' if not s4 else 'FAIL, reached from ' + str(len(s4))}")
        for rid, p in s4:
            print(f"    {rid}: " + " -> ".join(w.name(f)[:70] for f in p))
        for rid, p in s4:
            print(f"FAIL stack-chain S4: interrupt root {rid} | {w.name(p[-1])[:120]} in {path} | "
                  f"settings flash work reachable from an interrupt over {len(p) - 1} calls; it runs in thread mode only (SAVE_FNS in tools/stack-chain.py)")
        bad = bad or bool(s4)
    if gate:
        print(f"stack-chain: gates {'FAIL' if bad else 'ok'}")
    return 1 if bad or (strict and sites) else 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except SystemExit as e:
        if isinstance(e.code, str):  # a tool error (raise SystemExit(<message>)): exit 2, not 1, the gates' failure
            print(e.code, file=sys.stderr)
            sys.exit(2)
        raise
