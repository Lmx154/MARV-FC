#!/usr/bin/env python3

import sys

sys.dont_write_bytecode = True
import argparse
import bisect
import json
import os
import re
import subprocess

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
KEY = "comment-free"
TABLE = "[package.metadata.marv]"
SAFETY_ID = re.compile(rb"// SAFETY: MARV-S-[0-9]+")
NODE = re.compile(r'^( *)([A-Z_]+)@(\d+)\.\.(\d+)(?: "(.*)")?$', re.M)
OPEN = {"L_PAREN": "(", "L_BRACK": "[", "L_CURLY": "{"}
CLOSE = {"R_PAREN": "(", "R_BRACK": "[", "R_CURLY": "{"}
DOC_PATH = ("PATH", "PATH_SEGMENT", "NAME_REF")
SHOWN = 20
EXCERPT = 50


def run(cmd, data=None):
    try:
        return subprocess.run(cmd, input=data, capture_output=True, check=True, cwd=ROOT).stdout
    except OSError as e:
        print(f"comments: ERROR: {cmd[0]}: {e}", file=sys.stderr)
    except subprocess.CalledProcessError as e:
        print(f"comments: ERROR: {' '.join(cmd[:3])}: {e.stderr.decode(errors='replace').strip()}", file=sys.stderr)
    sys.exit(2)


def comments(path):
    try:
        with open(path, "rb") as f:
            src = f.read()
    except OSError as e:
        print(f"comments: ERROR: {path}: {e}", file=sys.stderr)
        sys.exit(2)
    tree = run(["rust-analyzer", "parse"], src).decode()
    lines = [i for i, b in enumerate(src) if b == 10]
    nodes = [(len(m.group(1)), m.group(2), int(m.group(3)), int(m.group(4)), m.group(5)) for m in NODE.finditer(tree)]
    line_of = lambda pos: bisect.bisect_left(lines, pos) + 1
    for _, kind, start, end, _ in nodes:
        if kind == "ERROR":
            print(f"comments: ERROR: {path}:{line_of(start)}: syntax error, unexpected {src[start:end].decode(errors='replace')!r}", file=sys.stderr)
            sys.exit(2)
    depth = {"(": 0, "[": 0, "{": 0}
    for _, kind, start, _, _ in nodes:
        if kind in OPEN:
            depth[OPEN[kind]] += 1
        elif kind in CLOSE:
            opener = CLOSE[kind]
            depth[opener] -= 1
            if depth[opener] < 0:
                print(f"comments: ERROR: {path}:{line_of(start)}: syntax error, unmatched closing delimiter", file=sys.stderr)
                sys.exit(2)
    for opener, n in depth.items():
        if n:
            print(f"comments: ERROR: {path}: syntax error, {n} unclosed {opener!r}", file=sys.stderr)
            sys.exit(2)
    found = []
    attr = None
    for i, (indent, kind, start, end, text) in enumerate(nodes):
        if kind == "COMMENT":
            body = src[start:end]
            if SAFETY_ID.fullmatch(body):
                continue
            found.append((" ".join(body.decode(errors="replace").split())[:EXCERPT], line_of(start)))
        elif kind == "ATTR":
            attr = (start, end)
        elif kind == "KEY_VALUE_META":
            tail = nodes[i + 1:i + 5]
            if [n[1] for n in tail[:3]] == list(DOC_PATH) and len(tail) == 4 and tail[3][1] == "IDENT" and tail[3][4] == "doc":
                a, b = attr if attr and attr[0] <= start and end <= attr[1] else (start, end)
                found.append((" ".join(src[a:b].decode(errors="replace").split())[:EXCERPT], line_of(a)))
    return found


def report(findings, why):
    for path, excerpt, line in findings[:SHOWN]:
        print(f"FAIL comments: {excerpt} | {path}:{line} | {why(path)}")
    files = len({p for p, _, _ in findings})
    print(f"comments: {len(findings)} comment(s) in {files} file(s), {min(SHOWN, len(findings))} shown")


def main():
    ap = argparse.ArgumentParser(description=f"Comment-free crates: every workspace package with {TABLE} {KEY} = true has no comment "
                                 "token in a tracked .rs file, except `// SAFETY: MARV-S-<digits>` (tokens from `rust-analyzer parse`), and no `doc` attribute.")
    ap.add_argument("--file", help="ad hoc: this one file instead of the opted-in crates")
    args = ap.parse_args()
    if args.file:
        found = [(args.file, e, n) for e, n in comments(args.file)]
        report(found, lambda _: f"{KEY} on the command line")
        return 1 if found else 0
    meta = json.loads(run(["cargo", "metadata", "--format-version", "1", "--no-deps", "--offline", "--locked"]))
    findings, crates, nfiles, why = [], 0, 0, {}
    for p in sorted(meta["packages"], key=lambda p: p["name"]):
        flag = ((p.get("metadata") or {}).get("marv") or {}).get(KEY)
        if flag is None or flag is False:
            continue
        if flag is not True:
            print(f"comments: ERROR: {p['name']}: {TABLE} {KEY} must be true or false, found {flag!r}", file=sys.stderr)
            return 2
        crates += 1
        manifest = os.path.relpath(p["manifest_path"], ROOT)
        crate_dir = os.path.relpath(os.path.dirname(p["manifest_path"]), ROOT)
        files = [f for f in run(["git", "ls-files", "-z", "--", f"{crate_dir}/*.rs"]).decode().split("\0") if f]
        if not files:
            print(f"comments: ERROR: {p['name']}: no tracked .rs file under {crate_dir}", file=sys.stderr)
            return 2
        nfiles += len(files)
        for f in files:
            why[f] = f"{p['name']} declares {KEY} in {manifest}"
            findings += [(f, e, n) for e, n in comments(os.path.join(ROOT, f))]
    if not crates:
        print(f"comments: ERROR: no workspace package has {TABLE} {KEY} = true", file=sys.stderr)
        return 2
    if findings:
        report(findings, why.__getitem__)
        return 1
    print(f"comments: {crates} comment-free crate(s), {nfiles} tracked .rs file(s), no comment")
    return 0


if __name__ == "__main__":
    sys.exit(main())
