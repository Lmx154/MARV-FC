#!/usr/bin/env python3

import sys

sys.dont_write_bytecode = True
import argparse
import bisect
import json
import os
import re
import subprocess
import tomllib

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
KEY = "unit-names"
TABLE = "[package.metadata.marv]"
VOCABULARY = os.path.join(ROOT, "tools", "units.toml")
SUFFIX_KEY = re.compile(r"[a-z0-9]+(_[a-z0-9]+)*")
NODE = re.compile(r'^( *)([A-Z_]+)@(\d+)\.\.(\d+)(?: "(.*)")?$', re.M)
OPEN = {"L_PAREN": "(", "L_BRACK": "[", "L_CURLY": "{"}
CLOSE = {"R_PAREN": "(", "R_BRACK": "[", "R_CURLY": "{"}
FLOATS = {"f32", "f64"}
FORBIDDEN = ("ms", "mss", "ms2")
TEST_ATTRS = ("#[cfg(test)]", "#![cfg(test)]")
SHOWN = 20


class Node:
    def __init__(self, kind, start, end, text):
        self.kind, self.start, self.end, self.text, self.children = kind, start, end, text, []


def run(cmd, data=None):
    try:
        return subprocess.run(cmd, input=data, capture_output=True, check=True, cwd=ROOT).stdout
    except OSError as e:
        print(f"units: ERROR: {cmd[0]}: {e}", file=sys.stderr)
    except subprocess.CalledProcessError as e:
        print(f"units: ERROR: {' '.join(cmd[:3])}: {e.stderr.decode(errors='replace').strip()}", file=sys.stderr)
    sys.exit(2)


def fatal(what):
    print(f"units: ERROR: {what}", file=sys.stderr)
    sys.exit(2)


def load_vocabulary(path):
    try:
        with open(path, "rb") as f:
            table = tomllib.load(f)
    except (OSError, tomllib.TOMLDecodeError) as e:
        fatal(f"{path}: {e}")
    if set(table) != {"suffix"} or not isinstance(table["suffix"], dict) or not table["suffix"]:
        fatal(f"{path}: must be the one non-empty table [suffix]")
    for key, meaning in table["suffix"].items():
        if not SUFFIX_KEY.fullmatch(key):
            fatal(f"{path}: suffix {key!r} is not lower case letters and digits in underscore-separated words")
        if not isinstance(meaning, str) or not meaning.strip():
            fatal(f"{path}: suffix {key!r} meaning must be a non-empty string")
    return set(table["suffix"])


def syntax(path, src, nodes):
    lines = [i for i, b in enumerate(src) if b == 10]
    line_of = lambda pos: bisect.bisect_left(lines, pos) + 1
    for _, kind, start, end, _ in nodes:
        if kind == "ERROR":
            fatal(f"{path}:{line_of(start)}: syntax error, unexpected {src[start:end].decode(errors='replace')!r}")
    depth = {"(": 0, "[": 0, "{": 0}
    for _, kind, start, _, _ in nodes:
        if kind in OPEN:
            depth[OPEN[kind]] += 1
        elif kind in CLOSE:
            opener = CLOSE[kind]
            depth[opener] -= 1
            if depth[opener] < 0:
                fatal(f"{path}:{line_of(start)}: syntax error, unmatched closing delimiter")
    for opener, n in depth.items():
        if n:
            fatal(f"{path}: syntax error, {n} unclosed {opener!r}")
    return line_of


def parse(path):
    try:
        with open(path, "rb") as f:
            src = f.read()
    except OSError as e:
        fatal(f"{path}: {e}")
    tree = run(["rust-analyzer", "parse"], src).decode()
    nodes = [(len(m.group(1)) // 2, m.group(2), int(m.group(3)), int(m.group(4)), m.group(5)) for m in NODE.finditer(tree)]
    line_of = syntax(path, src, nodes)
    stack = []
    for depth, kind, start, end, text in nodes:
        node = Node(kind, start, end, text)
        del stack[depth:]
        if stack:
            stack[-1].children.append(node)
        stack.append(node)
    return src, stack[0], line_of


def named(node, kind):
    return [c for c in node.children if c.kind == kind]


def is_test(node, src):
    return any("".join(src[a.start:a.end].decode(errors="replace").split()) in TEST_ATTRS for a in named(node, "ATTR"))


def idents(node):
    if node.kind == "IDENT":
        yield node.text
    for c in node.children:
        yield from idents(c)


def tuples(node):
    if node.kind == "TUPLE_TYPE" and FLOATS & set(idents(node)):
        return True
    return any(tuples(c) for c in node.children)


def declared_type(node):
    return next((c for c in node.children if c.kind.endswith("_TYPE")), None)


def flat(src, node):
    return " ".join(src[node.start:node.end].decode(errors="replace").split())


def is_float(typ):
    return typ is not None and bool(FLOATS & set(idents(typ)))


def item(node, src, line_of, kind, pub):
    name, typ = (named(node, "NAME") or [None])[0], declared_type(node)
    if name is None or not is_float(typ):
        return None
    return (src[name.start:name.end].decode(), flat(src, typ), line_of(name.start), kind, pub, tuples(typ), "")


def binders(node):
    if node.kind == "IDENT_PAT":
        yield from named(node, "NAME")
    for c in node.children:
        yield from binders(c)


def pattern_of(node):
    return next((c for c in node.children if c.kind.endswith("_PAT")), None)


def typed_binders(node, src, line_of, kind, pub, owner):
    pat, typ = pattern_of(node), declared_type(node)
    if pat is None or not is_float(typ):
        return
    direct = pat.kind == "IDENT_PAT"
    for name in binders(pat):
        yield (src[name.start:name.end].decode(), flat(src, typ), line_of(name.start), kind, pub and direct and kind == "param", False, owner)


def signature(node, src):
    params = named(node, "PARAM_LIST")
    parts = [flat(src, p) for p in (params[0].children if params else []) if p.kind in ("SELF_PARAM", "PARAM")]
    return f"({', '.join(parts)}) -> {flat(src, declared_type(named(node, 'RET_TYPE')[0]))}"


def fn_items(node, src, line_of, ctx):
    name, ret = (named(node, "NAME") or [None])[0], named(node, "RET_TYPE")
    if name is None:
        return
    pub = bool(named(node, "VISIBILITY")) or ctx == "pub_trait"
    if ctx != "trait_impl" and ret and is_float(declared_type(ret[0])):
        yield (src[name.start:name.end].decode(), signature(node, src), line_of(name.start), "fn", pub, tuples(declared_type(ret[0])), "")
    for params in named(node, "PARAM_LIST"):
        for p in named(params, "PARAM"):
            yield from typed_binders(p, src, line_of, "param", pub and ctx != "trait_impl", src[name.start:name.end].decode())


def items(node, src, line_of, enum_pub=None, variant=False, ctx=None):
    if is_test(node, src):
        return
    pub = bool(named(node, "VISIBILITY"))
    if node.kind == "ENUM":
        enum_pub = pub
    elif node.kind == "VARIANT":
        variant = True
    elif node.kind == "TRAIT":
        ctx = "pub_trait" if pub else "trait"
    elif node.kind == "IMPL":
        ctx = "trait_impl" if named(node, "FOR_KW") else "inherent"
    elif node.kind == "FN":
        yield from fn_items(node, src, line_of, ctx)
        ctx = None
    elif node.kind == "LET_STMT":
        yield from typed_binders(node, src, line_of, "let", False, "")
    elif node.kind == "RECORD_FIELD":
        found = item(node, src, line_of, "field", enum_pub if variant else pub)
        if found:
            yield found
    elif node.kind in ("CONST", "STATIC"):
        found = item(node, src, line_of, node.kind.lower(), pub)
        if found:
            yield found
    for c in node.children:
        yield from items(c, src, line_of, enum_pub, variant, ctx)


def has_suffix(name, vocabulary):
    low = name.lower()
    return any(low.endswith("_" + s) and low[: -len(s) - 1].strip("_") for s in vocabulary)


def forbidden(name):
    low = name.lower()
    return next((s for s in FORBIDDEN if low == s or low.endswith("_" + s)), None)


def label(kind, pub):
    vis = "pub" if pub else "private"
    return {"fn": f"a {vis} fn returning a float", "param": "a float parameter", "let": "a float let binding"}.get(kind, f"a {vis} float {kind}")


def tuple_message(kind, pub):
    return "returns a tuple: cannot carry one unit suffix" if kind == "fn" else f"{label(kind, pub)} of tuple type cannot carry one unit suffix"


def missing_message(kind, pub):
    return "no vocabulary suffix on a float parameter of a pub fn" if kind == "param" else f"no vocabulary suffix on {label(kind, pub)}"


def judge(found, vocabulary):
    name, _, _, kind, pub, tuple_typed, _ = found
    bad = forbidden(name)
    if bad:
        return f"forbidden suffix _{bad} on {label(kind, pub)} (float _ms is metres per second: _mps; _mss and _ms2: _mps2)"
    if pub and tuple_typed:
        return tuple_message(kind, pub)
    if pub and not has_suffix(name, vocabulary):
        return missing_message(kind, pub)
    return None


def excluded(path):
    parts = path.split("/")
    return parts[-1].endswith("_tests.rs") or "examples" in parts[:-1]


def check_file(path, shown, vocabulary, who):
    src, root, line_of = parse(path)
    out = []
    for found in items(root, src, line_of):
        why = judge(found, vocabulary)
        if why:
            out.append((shown, found[2], f"{found[6]}::{found[0]}" if found[6] and found[3] == "param" else found[0], found[1], f"{who}: {why}"))
    return out


def report(findings, limit):
    shown = sorted(findings)[:limit] if limit else sorted(findings)
    for path, line, name, typ, why in shown:
        print(f"FAIL units: {name}: {typ} | {path}:{line} | {why}")
    files = len({f[0] for f in findings})
    print(f"units: {len(findings)} float item(s) breaking the unit rule in {files} file(s), {len(shown)} shown")


def packages(meta, survey):
    chosen = []
    for p in sorted(meta["packages"], key=lambda p: p["name"]):
        flag = ((p.get("metadata") or {}).get("marv") or {}).get(KEY)
        if flag is not None and not isinstance(flag, bool):
            fatal(f"{p['name']}: {TABLE} {KEY} must be true or false, found {flag!r}")
        if flag or survey:
            chosen.append(p)
    return chosen


def owner_of(path, dirs):
    return max((d for d in dirs if d == "." or path.startswith(d + "/")), key=lambda d: 0 if d == "." else len(d))


def crate_files(chosen, meta):
    dirs = {os.path.relpath(os.path.dirname(p["manifest_path"]), ROOT): p for p in meta["packages"]}
    tracked = [f for f in run(["git", "ls-files", "-z", "--", "*.rs"]).decode().split("\0") if f]
    out = {}
    for f in tracked:
        p = dirs[owner_of(f, dirs)]
        if p in chosen and not excluded(f):
            out.setdefault(p["name"], []).append(f)
    for p in chosen:
        if p["name"] not in out:
            fatal(f"{p['name']}: no tracked .rs file")
    return out, {p["name"]: os.path.relpath(p["manifest_path"], ROOT) for p in chosen}


def main():
    ap = argparse.ArgumentParser(description=f"Unit names: every workspace package with {TABLE} {KEY} = true has, in its tracked .rs files outside #[cfg(test)], "
                                 "*_tests.rs and examples/, a unit suffix from tools/units.toml on every pub float field, const and static, on every pub fn (or method of a pub trait, "
                                 "but not of a trait impl) returning a float and on every float parameter of one (tokens from `rust-analyzer parse`), "
                                 "no pub fn returning a tuple with a float, "
                                 "and no float field, const, static, fn result, fn parameter or typed let ending in _ms, _mss or _ms2.")
    ap.add_argument("--file", help="ad hoc: this one file as if its crate had opted in")
    ap.add_argument("--vocabulary", default=VOCABULARY, help="the unit vocabulary (default tools/units.toml)")
    ap.add_argument("--survey", action="store_true", help="every workspace package as if it had opted in, every violation printed, exit 0")
    args = ap.parse_args()
    vocabulary = load_vocabulary(args.vocabulary)
    if args.file:
        found = check_file(args.file, args.file, vocabulary, f"{KEY} on the command line")
        report(found, SHOWN)
        return 1 if found else 0
    meta = json.loads(run(["cargo", "metadata", "--format-version", "1", "--no-deps", "--offline", "--locked"]))
    surveying = args.survey
    chosen = packages(meta, surveying)
    if not chosen:
        fatal(f"no workspace package has {TABLE} {KEY} = true")
    files, manifests = crate_files(chosen, meta)
    findings = []
    for crate, paths in sorted(files.items()):
        for f in paths:
            findings += check_file(os.path.join(ROOT, f), f, vocabulary, f"{crate} declares {KEY} in {manifests[crate]}" if not surveying else f"{crate} (survey)")
    if surveying:
        report(findings, 0)
        return 0
    if findings:
        report(findings, SHOWN)
        return 1
    print(f"units: {len(files)} unit-names crate(s), {sum(map(len, files.values()))} tracked .rs file(s), every pub float field, const, static, fn result and fn parameter has a unit suffix, no pub fn returns a tuple of floats")
    return 0


if __name__ == "__main__":
    sys.exit(main())
