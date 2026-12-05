#!/usr/bin/env python3

import sys

sys.dont_write_bytecode = True
import argparse
import json
import os
import subprocess

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TARGET = "thumbv8m.main-none-eabihf"
KEY = "forbidden-deps"
TABLE = "[package.metadata.marv]"


def cargo(*args):
    try:
        return subprocess.run(["cargo", *args, "--offline", "--locked"], capture_output=True, text=True, check=True, cwd=ROOT).stdout
    except OSError as e:
        print(f"deps: ERROR: cargo: {e}", file=sys.stderr)
    except subprocess.CalledProcessError as e:
        print(f"deps: ERROR: cargo {' '.join(args[:3])}: {e.stderr.strip()}", file=sys.stderr)
    sys.exit(2)


def tree(pkg, *extra):
    return cargo("tree", "-p", pkg, "-e", "normal", "--target", TARGET, "-f", "{p}", *extra)


def reached(pkg):
    out = {}
    for line in tree(pkg, "--prefix", "none").splitlines():
        p = line.split()
        if len(p) >= 2:
            out.setdefault(p[0], set()).add(p[1].lstrip("v"))
    return out


def path(pkg, spec):
    stack, best = [], None
    for line in tree(pkg, "-i", spec, "--prefix", "depth").splitlines():
        i = 0
        while i < len(line) and line[i].isdigit():
            i += 1
        if not i:
            continue
        depth, name = int(line[:i]), line[i:].split()[0]
        stack[depth:] = [name]
        if name == pkg and (best is None or depth < len(best) - 1):
            best = list(stack)
    return list(reversed(best)) if best else [pkg, "?", spec]


def check(pkg, forbidden, manifest, why):
    have = reached(pkg)
    bad = [n for n in forbidden if n in have]
    for n in bad:
        for v in sorted(have[n]):
            print(f"FAIL deps: {' -> '.join(path(pkg, f'{n}@{v}'))} | {manifest} | {why}")
    if not bad:
        print(f"deps: {pkg} reaches none of {', '.join(forbidden)} ({len(have)} packages, normal edges, {TARGET})")
    return bool(bad)


def main():
    ap = argparse.ArgumentParser(description=f"Dependency boundaries: each workspace package's {TABLE} {KEY}, checked against "
                                 f"`cargo tree -p <package> -e normal --target {TARGET}` (the package resolved on its own).")
    ap.add_argument("package", nargs="?", help="ad hoc: this package instead of the manifests' lists")
    ap.add_argument("forbidden", nargs="*", help="ad hoc: the names that package must not reach")
    args = ap.parse_args()
    meta = json.loads(cargo("metadata", "--format-version", "1", "--no-deps"))
    pkgs = {p["name"]: p for p in meta["packages"]}
    if args.package:
        if not args.forbidden or args.package not in pkgs:
            ap.error(f"give a workspace package ({', '.join(sorted(pkgs))}) and at least one forbidden name")
        manifest = os.path.relpath(pkgs[args.package]["manifest_path"], ROOT)
        return 1 if check(args.package, args.forbidden, manifest, "forbidden on the command line") else 0
    bad, n = False, 0
    for name, p in sorted(pkgs.items()):
        lst = ((p.get("metadata") or {}).get("marv") or {}).get(KEY)
        if lst is None:
            continue
        n += 1
        manifest = os.path.relpath(p["manifest_path"], ROOT)
        bad |= check(name, lst, manifest, f"forbidden by {TABLE} {KEY} of {name}")
    if not n:
        print(f"deps: ERROR: no workspace package has {TABLE} {KEY}", file=sys.stderr)
        return 2
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
