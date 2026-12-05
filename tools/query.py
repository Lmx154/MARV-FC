#!/usr/bin/env python3

import sys

sys.dont_write_bytecode = True
import argparse
import collections
import importlib.util
import json
import os
import re
import subprocess

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)


def load(name):
    spec = importlib.util.spec_from_file_location(name.replace("-", "_"), os.path.join(HERE, name + ".py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


crc = load("check-ram-code")


def die(msg, code=1):
    print(f"query: {msg}", file=sys.stderr)
    sys.exit(code)


def run(*args, cwd=None):
    try:
        return subprocess.run(args, capture_output=True, text=True, check=True, cwd=cwd).stdout
    except (OSError, subprocess.CalledProcessError) as e:
        die(f"{' '.join(args[:2])}: {e}", 2)


def short(s, n=110):
    return s if len(s) <= n else s[: n - 3] + "..."


def resolve(elf, query):
    cands = []
    for a, (_, mangled, dem) in elf.funcs.items():
        if not mangled.startswith("__Thumb"):
            cands.append(("function", a, dem))
    for dem, starts in elf.onames.items():
        for a in starts:
            cands.append(("static", a, dem))
    try:
        rx = re.compile(query)
    except re.error:
        rx = re.compile(re.escape(query))
    hits = [c for c in cands if query in c[2] or rx.search(c[2])]
    exact = [c for c in hits if c[2] == query]
    if not exact:
        exact = [c for c in hits if c[2].endswith("::" + query)]
    if len(exact) == 1:
        return exact[0]
    if not exact and len(hits) == 1:
        return hits[0]
    pool = exact or hits
    if not pool:
        die(f"no function or static matches '{query}'")
    for kind, a, dem in sorted(pool, key=lambda c: c[2])[:40]:
        print(f"  {kind:8s} {a:#010x} {short(dem, 140)}", file=sys.stderr)
    if len(pool) > 40:
        print(f"  ... {len(pool) - 40} more", file=sys.stderr)
    die(f"'{query}' matches {len(pool)} symbols and none is exact; give a longer name", 1)


def symbol_values(path):
    out = {}
    for line in run("arm-none-eabi-nm", path).splitlines():
        p = line.split()
        if len(p) == 3 and p[2] in ("_ram_end", "__sram_text"):
            out[p[2]] = int(p[0], 16)
    return out


def region(elf, syms, a):
    sec = elf.sec_of(a)
    ps = elf.secs.get(".psram")
    if ps and ps["vma"] <= a < ps["vma"] + ps["size"]:
        return f"PSRAM (uncached XIP alias, section .psram {ps['vma']:#x}..{ps['vma'] + ps['size']:#x})"
    if crc.XIP_LO <= a < crc.XIP_HI:
        lo = min(s["vma"] for s in elf.secs.values() if crc.XIP_LO <= s["vma"] < crc.XIP_HI and s["contents"])
        return f"flash/XIP (image {lo:#x}..{elf.image_end:#x})"
    lo = syms.get("__sram_text", min(s["vma"] for s in elf.secs.values() if s["vma"] >= 0x2000_0000))
    hi = syms.get("_ram_end", max(s["vma"] + s["size"] for s in elf.secs.values() if 0x2000_0000 <= s["vma"] < 0x2100_0000))
    if lo <= a < hi:
        return f"internal SRAM ({lo:#x}..{hi:#x})"
    return f"outside the known regions (section {sec})"


def source_of(path, a):
    out = run("arm-none-eabi-addr2line", "-e", path, "-i", f"{a:#x}").split()
    if not out or out[-1].startswith("??"):
        return None
    loc = out[-1]
    base = path.split("/target/")[0] + "/" if "/target/" in path else None
    if base and loc.startswith(base):
        loc = loc[len(base):]
    loc = re.sub(r"^.*/registry/src/[^/]+/", "", loc)
    loc = re.sub(r"^.*/git/checkouts/[^/]+/[^/]+/", "", loc)
    return re.sub(r"^/rustc/[0-9a-f]+/", "", loc)


def metadata():
    out = run("cargo", "metadata", "--format-version", "1", "--offline", "--locked",
              "--filter-platform", "thumbv8m.main-none-eabihf", cwd=ROOT)
    return json.loads(out)


def crate_of(name, loc, meta):
    pk = {p["name"].replace("-", "_"): p for p in meta["packages"]}
    m = re.search(r"([A-Za-z_]\w*)::", name)
    if m and m.group(1) in pk:
        return pk[m.group(1)]
    if m and m.group(1) in ("core", "alloc", "std", "compiler_builtins"):
        return m.group(1)
    if loc:
        full = os.path.join(ROOT, loc) if not loc.startswith("/") else loc
        best = None
        for p in meta["packages"]:
            d = os.path.dirname(p["manifest_path"]) + "/"
            if (full.startswith(d) or loc.startswith(p["name"] + "-")) and (best is None or len(d) > len(best[0])):
                best = (d, p)
        if best:
            return best[1]
    return m.group(1) if m else None


def crate_deps(meta, pkg):
    rev = collections.defaultdict(set)
    for n in meta["resolve"]["nodes"]:
        for d in n["deps"]:
            rev[d["pkg"]].add(n["id"])
    names = {p["id"]: p["name"] for p in meta["packages"]}
    members = set(meta["workspace_members"])
    direct = {names[i] for i in rev[pkg["id"]] if i in members}
    seen, todo = set(), [pkg["id"]]
    while todo:
        for u in rev[todo.pop()]:
            if u not in seen:
                seen.add(u)
                todo.append(u)
    return sorted(direct), sorted(names[i] for i in seen if i in members and names[i] not in direct)


def bfs(start, edges):
    seen, todo = set(), list(start)
    while todo:
        for g in edges.get(todo.pop(), ()):
            if g not in seen:
                seen.add(g)
                todo.append(g)
    return seen


def lsif_refs(elf_name, lim):
    toks = [t for t in re.findall(r"[A-Za-z_]\w*", elf_name) if t not in ("as", "mut", "dyn")]

    def subseq(mon):
        it = iter(toks)
        return mon[0] == toks[0] and mon[-1] == toks[-1] and all(t in it for t in mon)

    docs, rng, mon_id, mon_of, ref_of, items = {}, {}, {}, collections.defaultdict(list), {}, collections.defaultdict(list)
    root = None
    try:
        cache = os.path.join(os.environ.get("XDG_CACHE_HOME") or os.path.expanduser("~/.cache"), "marv-v2-query", "target")
        proc = subprocess.Popen(["rust-analyzer", "lsif", ROOT], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True,
                                env={**os.environ, "CARGO_TARGET_DIR": cache})
    except OSError as e:
        die(f"rust-analyzer: {e}", 2)
    for line in proc.stdout:
        i = line.find('"label":"')
        lab = line[i + 9 : line.find('"', i + 9)]
        if lab not in ("range", "document", "moniker", "item", "textDocument/references", "metaData"):
            continue
        o = json.loads(line)
        if lab == "range":
            rng[o["id"]] = o["start"]["line"] + 1
        elif lab == "document":
            docs[o["id"]] = o["uri"]
        elif lab == "metaData":
            root = o["projectRoot"] + "/"
        elif lab == "moniker":
            if o["type"] == "vertex":
                mon_id[o["id"]] = o["identifier"]
            else:
                mon_of[o["inV"]].append(o["outV"])
        elif lab == "item":
            items[o["outV"]].append((o["document"], o["inVs"], o.get("property")))
        elif lab == "textDocument/references":
            ref_of[o["outV"]] = o["inV"]
    proc.stdout.close()
    if proc.wait() != 0:
        die(f"rust-analyzer lsif exited {proc.returncode}", 2)
    mons = {i: m for i, m in mon_id.items() if subseq(m.split("::"))}
    exact = {i: m for i, m in mons.items() if m == elf_name}
    if exact:
        mons = exact
    elif mons:
        top = max(len(m.split("::")) for m in mons.values())
        mons = {i: m for i, m in mons.items() if len(m.split("::")) == top}
    defs, uses = set(), set()
    for mi in mons:
        for rs in mon_of[mi]:
            for doc, ids, prop in items.get(ref_of.get(rs), ()):
                uri = docs[doc]
                f = uri[len(root):] if root and uri.startswith(root) else uri
                for r in ids:
                    (defs if prop == "definitions" else uses).add((f, rng[r]))
    return sorted(set(mons.values())), sorted(defs), sorted(uses - defs)


def main():
    ap = argparse.ArgumentParser(description="Query a function or static of the firmware ELF: where it is, what it calls and what calls it, "
                                 "which interrupts and core reach it, which crates depend on it, which checks apply.")
    ap.add_argument("elf")
    ap.add_argument("name", help="substring or regex of the demangled name; an exact name or an exact path suffix wins")
    ap.add_argument("--refs", action="store_true", help="also list the source references from `rust-analyzer lsif` (about 40 s)")
    ap.add_argument("-n", "--limit", type=int, default=12, help="entries shown per list (0: all)")
    args = ap.parse_args()
    lim = args.limit or 10**9

    elf = crc.Elf(args.elf)
    kind, a, name = resolve(elf, args.name)
    syms = symbol_values(args.elf)
    calls, drefs, _ = crc.scan_code(elf, args.elf)
    meta = metadata()

    size = elf.funcs[a][0] if kind == "function" else elf.objs[a]
    loc = source_of(args.elf, a)
    pkg = crate_of(name, loc, meta)
    pname = pkg["name"] if isinstance(pkg, dict) else pkg
    print(f"{kind} {name}")
    print(f"  where   {loc or 'no line info'}   crate {pname or 'unknown'}")
    print(f"  placed  {a:#010x}  {size} B  section {elf.sec_of(a)}  {region(elf, syms, a)}")

    def label(f):
        return elf.funcs[f][2]

    def through(f, edges):
        out = set()
        for g in edges.get(f, ()):
            if elf.funcs[g][1].startswith("__Thumb"):
                out |= through(g, edges)
            else:
                out.add(g)
        return out

    callers = collections.defaultdict(set)
    for f, gs in calls.items():
        for g in gs:
            callers[g].add(f)

    def show(title, items):
        items = sorted(items)
        head = f"  {title} ({len(items)})"
        if not items:
            print(head + ": none")
            return
        print(head + ":")
        for s in items[:lim]:
            print(f"    {short(s)}")
        if len(items) > lim:
            print(f"    ... {len(items) - lim} more")

    if kind == "function":
        direct_out = through(a, calls)
        direct_in = set()
        for f in callers.get(a, ()):
            if elf.funcs[f][1].startswith("__Thumb"):
                direct_in |= bfs([f], callers)
            else:
                direct_in.add(f)
        direct_in = {f for f in direct_in if not elf.funcs[f][1].startswith("__Thumb")}
        show("callees, direct (calls and address constants)", {label(f) for f in direct_out})
        show("callers, direct", {label(f) for f in direct_in})
        seeds = [a]
    else:
        users = {f for f, vs in drefs.items() if any(a <= v < a + max(size, 1) for v in vs)}
        show("referenced by (functions that form its address; a pointer read from another object is not seen)", {label(f) for f in users})
        seeds = sorted(users)

    roots, parent, _, seen_d, terms = crc.reach(elf, calls, drefs)
    _, dparent, _, dseen, _ = crc.reach(elf, calls, drefs, roots=[], droots=crc.data_roots(elf))
    handlers = []
    for irq in crc.CORES["core0"]["priority"]:
        for r in elf.names.get(irq, ()):
            if r not in roots and r not in [h[0] for h in handlers]:
                handlers.append((r, "core 0"))
    rootset = [(r, "core 1") for r in roots] + handlers
    names = {r: ("core 1's entry (core1_startup)" if re.search(crc.CORES["core1"]["entry"], elf.funcs[r][1]) else label(r)) for r, _ in rootset}

    def in_data(closure):
        return any(lo <= a < lo + sz for lo, sz in closure.items())

    ctx = []
    for r, core in rootset:
        _, p, _, sd, _ = crc.reach(elf, calls, drefs, roots=[r])
        if kind == "function" and r == a:
            ctx.append((r, core, "is this root"))
        elif (a in p) if kind == "function" else in_data(sd):
            ctx.append((r, core, "reaches it"))
    in_core1 = (a in parent or a in dparent) if kind == "function" else (in_data(seen_d) or in_data(dseen))
    is_irq = lambda r: label(r) in crc.CORES["core0"]["priority"] or label(r) in crc.CORES["core1"]["interrupts"]
    print("  contexts (static may-reach from tools/check-ram-code.py ROOTS and the core 0 handlers of tools/stack-chain.py;")
    print("            calls through the executor's task dispatch are not followed)")
    if ctx:
        for r, core, how in ctx:
            print(f"    {core}: {names[r]} ({how})")
    else:
        print("    reached from no root: not core 1's entry, not an interrupt handler")
    print(f"    core 1 closure: {'yes' if in_core1 else 'no'}  (tools/check-ram-code.py reaches {len(parent) - len(terms)} functions from its {len(roots)} roots)")

    meta_line = None
    if isinstance(pkg, dict):
        direct, indirect = crate_deps(meta, pkg)
        ws = pkg["id"] in meta["workspace_members"]
        meta_line = (f"  crate dependents (cargo metadata, {'workspace member' if ws else 'dependency'} {pkg['name']} {pkg['version']}): "
                     f"direct {', '.join(direct) or 'none'}; transitive {', '.join(indirect) or 'none'}")
    else:
        meta_line = f"  crate dependents: '{pname}' is not a package in cargo metadata (toolchain library or no crate path); every crate may use it"
    print(meta_line)

    print("  impact")
    sec = elf.sec_of(a)
    if in_core1:
        if crc.XIP_LO <= a < crc.XIP_HI:
            print("    in core 1's closure but placed in XIP: tools/check-ram-code.py FAILS on it")
        else:
            print("    in core 1's closure: tools/check-ram-code.py (R1, no XIP access after core1_main) applies and holds; "
                  "tools/mem-ledger.py counts it as core 1 " + ("code" if kind == "function" else "data"))
    else:
        print("    not in core 1's closure: its placement is not constrained by R1")
    xr = crc.xip_off_roots(elf)
    _, xp, _, _, _ = crc.reach(elf, calls, drefs, roots=xr, terminal=None)
    if kind == "function" and a in xp:
        print("    in the XIP-off closure (runs while XIP is off): must stay out of flash; checked by tools/check-ram-code.py")
    irq_hits = [c for c in ctx if is_irq(c[0])]
    for r, core, how in irq_hits:
        print(f"    reached from interrupt {label(r)} ({core}): its stack chain applies: tools/stack-chain.py <elf> --root '{label(r)}'")
    if not irq_hits:
        print("    not reached from any interrupt")
    if kind == "function":
        up = bfs([a], callers)
        down = bfs([a], calls)
        print(f"    transitive callers {len(up)}, transitive callees {len(down)} (a change here can alter all the callers' code and stack)")
    else:
        up = bfs(seeds, callers) | set(seeds)
        print(f"    {len(seeds)} functions form its address, {len(up)} counting their transitive callers")
    print(f"    placement in {sec}: tools/mem-ledger.py accounts for its {size} B")

    if args.refs:
        idents, defs, uses = lsif_refs(name, lim)
        if not idents:
            print("  source references: rust-analyzer has no moniker for this symbol (generated code or a name it spells differently)")
        else:
            print(f"  source references (rust-analyzer lsif, {', '.join(idents)}): {len(defs)} definition, {len(uses)} other")
            for f, n in (defs + uses)[: lim + len(defs)]:
                print(f"    {f}:{n}{'  (definition)' if (f, n) in defs else ''}")
            if len(uses) > lim:
                print(f"    ... {len(uses) - lim} more")
    return 0


if __name__ == "__main__":
    sys.exit(main())
