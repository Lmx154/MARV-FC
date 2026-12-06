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


def item(node, src, line_of, kind, pub):
    name, typ = (named(node, "NAME") or [None])[0], declared_type(node)
    if name is None or typ is None or not FLOATS & set(idents(typ)):
        return None
    return (src[name.start:name.end].decode(), " ".join(src[typ.start:typ.end].decode(errors="replace").split()), line_of(name.start), kind, pub, tuples(typ))


def items(node, src, line_of, enum_pub=None, variant=False):
    if is_test(node, src):
        return
    pub = bool(named(node, "VISIBILITY"))
    if node.kind == "ENUM":
        enum_pub = pub
    elif node.kind == "VARIANT":
        variant = True
    elif node.kind == "RECORD_FIELD":
        found = item(node, src, line_of, "field", enum_pub if variant else pub)
        if found:
            yield found
    elif node.kind in ("CONST", "STATIC"):
        found = item(node, src, line_of, node.kind.lower(), pub)
        if found:
            yield found
    for c in node.children:
        yield from items(c, src, line_of, enum_pub, variant)


def has_suffix(name, vocabulary):
    low = name.lower()
    return any(low.endswith("_" + s) and low[: -len(s) - 1].strip("_") for s in vocabulary)


def forbidden(name):
    low = name.lower()
    return next((s for s in FORBIDDEN if low == s or low.endswith("_" + s)), None)


def judge(found, vocabulary):
    name, _, _, kind, pub, tuple_typed = found
    bad = forbidden(name)
    if bad:
        return f"forbidden suffix _{bad} on a {'pub' if pub else 'private'} float {kind} (float _ms is metres per second: _mps; _mss and _ms2: _mps2)"
    if pub and tuple_typed:
        return f"a pub float {kind} of tuple type cannot carry one unit suffix"
    if pub and not has_suffix(name, vocabulary):
        return f"no vocabulary suffix on a pub float {kind}"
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
            out.append((shown, found[2], found[0], found[1], f"{who}: {why}"))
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
                                 "*_tests.rs and examples/, a unit suffix from tools/units.toml on every pub float field, const and static (tokens from `rust-analyzer parse`), "
                                 "and no float field, const or static of any visibility ending in _ms, _mss or _ms2.")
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
    chosen = packages(meta, args.survey)
    if not chosen:
        fatal(f"no workspace package has {TABLE} {KEY} = true")
    files, manifests = crate_files(chosen, meta)
    findings = []
    for crate, paths in sorted(files.items()):
        for f in paths:
            findings += check_file(os.path.join(ROOT, f), f, vocabulary, f"{crate} declares {KEY} in {manifests[crate]}" if not args.survey else f"{crate} (survey)")
    if args.survey:
        report(findings, 0)
        return 0
    if findings:
        report(findings, SHOWN)
        return 1
    print(f"units: {len(files)} unit-names crate(s), {sum(map(len, files.values()))} tracked .rs file(s), every pub float field, const and static has a unit suffix")
    return 0


if __name__ == "__main__":
    sys.exit(main())
