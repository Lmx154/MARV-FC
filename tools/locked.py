#!/usr/bin/env python3

import sys

sys.dont_write_bytecode = True
import argparse
import os

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CRATE = os.path.join("crates", "fw-flight")
LOCK = "flight-critical.lock"
FOLDER = os.path.join("src", "flight_critical")


def fnv(data):
    h = 0xCBF29CE484222325
    for b in data:
        h = ((h ^ b) * 0x100000001B3) & 0xFFFFFFFFFFFFFFFF
    return "%016x" % h


def current(crate):
    found = []
    for base, _, names in os.walk(os.path.join(crate, FOLDER)):
        for name in names:
            if name.endswith(".rs"):
                found.append(os.path.relpath(os.path.join(base, name), crate).replace(os.sep, "/"))
    return sorted(found)


def digest(crate, rel):
    try:
        with open(os.path.join(crate, rel), "rb") as f:
            return fnv(f.read())
    except OSError:
        return None


def main():
    ap = argparse.ArgumentParser(description=f"Locked flight-critical code: every file listed in {CRATE}/{LOCK} has its recorded FNV-1a-64 hash and every .rs file under {CRATE}/{FOLDER} is listed. --accept rewrites the lock from the folder (owner only).")
    ap.add_argument("--accept", action="store_true", help="rewrite the lock from the current contents of the folder")
    ap.add_argument("--root", default=ROOT, help="the checkout to read (default: this one)")
    args = ap.parse_args()
    crate = os.path.join(args.root, CRATE)
    lock = os.path.join(crate, LOCK)
    files = current(crate)
    if args.accept:
        with open(lock, "w") as f:
            f.write("".join(f"{digest(crate, rel)} {rel}\n" for rel in files))
        print(f"locked: {len(files)} file(s) locked in {CRATE}/{LOCK}")
        return 0
    try:
        with open(lock) as f:
            lines = f.read().splitlines()
    except OSError as e:
        print(f"locked: ERROR: {e}", file=sys.stderr)
        return 2
    listed = {}
    for line in lines:
        want, sep, rel = line.partition(" ")
        if sep:
            listed[rel] = want
    findings = []
    for rel, want in listed.items():
        got = digest(crate, rel)
        if got is None:
            findings.append((rel, "listed in the lock and missing"))
        elif got != want:
            findings.append((rel, "changed since it was locked"))
    for rel in files:
        if rel not in listed:
            findings.append((rel, "in the folder and not in the lock"))
    for rel, why in sorted(findings):
        print(f"FAIL locked: {rel} | {CRATE}/{rel} | {why}; stop and report to the owner")
    if findings:
        print(f"locked: {len(findings)} flight-critical file(s) differ from {CRATE}/{LOCK}")
        return 1
    print(f"locked: {len(files)} flight-critical file(s) match {CRATE}/{LOCK}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
