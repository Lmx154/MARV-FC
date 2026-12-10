#!/usr/bin/env python3
"""The core-0 lab link gate (Phase 4 M0): a ctl-plantest HIL run's `[STAT] LAB0` lines (src/lab_link.rs) against the policy in
tools/lab0-timing.toml. It reads the logs tools/run.sh keeps under logs/ (the defmt lines of a HIL run); it needs the board,
so tools/check.sh does not run it. The figures of a LAB0 line are counted since boot, so each log is judged by its last
LAB0 line (and, with --stall, by the lines before it).

Usage: tools/lab0-timing.py <log> [<log> ...] [--policy FILE] [--stall]   judge each log (default policy tools/lab0-timing.toml)
       tools/lab0-timing.py --self-test                                  the unit tests, on synthetic logs

The rules, per log, on its last LAB0 line:
  solves          at least run.min_solves solves, and at least one fresh plan seen by core 1 (the link ran)
  longest slice   at most core0.slice_cap_us: no lab solver slice held core 0's executor longer between two yields
  plan age        the largest plan age core 1 saw at most plan.age_max_us (2 solve periods; p99 printed, not judged apart)
  overruns        no solve longer than its 20 ms period
  fallbacks       none, and no refused plan: PlanEcho flew on fresh plans throughout
With --stall (the image built with lab-core0-stall, which holds core 0 100 ms once): the longest-slice and plan-age rules are
reported, not judged (the stall breaks both by design); instead the last line must show at least one fallback, and a LAB0 line
after the first one with a fallback must show at least 3 more fresh plans than that line (the gate resumed: not latched).
Prints a [PASS] or [FAIL] line per rule and log. Exit 0 every rule passes, 1 a rule fails, 2 a tool error (no LAB0 line in a
log, an unreadable log or policy, a policy key missing).
"""

import sys

sys.dont_write_bytecode = True
import os
import re
import tempfile
import tomllib

HERE = os.path.dirname(os.path.abspath(__file__))
POLICY = os.path.join(HERE, "lab0-timing.toml")
KEYS = (("core0", "slice_cap_us"), ("plan", "age_max_us"), ("run", "min_solves"))
RESUME_PLANS = 3

LAB0 = re.compile(
    r"\[STAT\] LAB0: solves (\d+), ticks without a new state (\d+); load (\d+) us in slices of (\d+) us: longest slice (\d+) us "
    r"\(cap (\d+) us\), slices over the cap (\d+); solve wall time last (\d+) us, max (\d+) us, overruns of the (\d+) us period "
    r"(\d+); plan age seen by core 1 p99 (\d+) us, max (\d+) us \(limit (\d+) us\), samples (\d+); plans fresh (\d+), refused "
    r"(\d+), fallbacks (\d+)")
FIELDS = ("solves", "idle", "load_us", "slice_us", "slice_max_us", "slice_cap_us", "over_cap", "wall_last_us", "wall_max_us",
          "period_us", "overruns", "age_p99_us", "age_max_us", "age_limit_us", "age_samples", "fresh", "refused", "fallbacks")


class ToolError(Exception):
    pass


def policy(path):
    try:
        with open(path, "rb") as f:
            p = tomllib.load(f)
    except (OSError, tomllib.TOMLDecodeError) as e:
        raise ToolError(f"{path}: {e}")
    out = {}
    for sec, key in KEYS:
        v = p.get(sec, {}).get(key)
        if not isinstance(v, int) or isinstance(v, bool) or v < 0:
            raise ToolError(f"{path}: [{sec}] {key} missing or not a non-negative integer")
        out[f"{sec}.{key}"] = v
    return out


def stats(lines):
    return [dict(zip(FIELDS, map(int, m.groups()))) for l in lines if (m := LAB0.search(l))]


def judge(name, lines, pol, stall):
    rows = stats(lines)
    if not rows:
        raise ToolError(f"{name}: no `[STAT] LAB0` line: not a ctl-plantest run, or it ended before the first [STAT] lines")
    s = rows[-1]
    out = []

    def rule(ok, what):
        out.append((ok, f"{name}: {what}"))

    rule(s["solves"] >= pol["run.min_solves"] and s["fresh"] > 0,
         f"solves {s['solves']} (at least {pol['run.min_solves']}), fresh plans {s['fresh']} (at least 1)")
    slice_text = f"longest slice {s['slice_max_us']} us, cap {pol['core0.slice_cap_us']} us ({s['over_cap']} slices over the firmware's cap)"
    age_text = f"plan age max {s['age_max_us']} us (p99 {s['age_p99_us']} us over {s['age_samples']} steps), at most {pol['plan.age_max_us']} us"
    if stall:
        out.append((True, f"{name}: {slice_text}: reported, not judged with --stall"))
        out.append((True, f"{name}: {age_text}: reported, not judged with --stall"))
        first = next((i for i, r in enumerate(rows) if r["fallbacks"] > 0), None)
        rule(first is not None, f"fallbacks {s['fallbacks']} (at least 1 with --stall)")
        resumed = first is not None and any(r["fresh"] >= rows[first]["fresh"] + RESUME_PLANS for r in rows[first + 1:])
        rule(resumed, f"resumed after the fallback: a later LAB0 line with at least {RESUME_PLANS} more fresh plans"
             + ("" if first is None else f" than {rows[first]['fresh']}"))
    else:
        rule(s["slice_max_us"] <= pol["core0.slice_cap_us"], slice_text)
        rule(s["age_max_us"] <= pol["plan.age_max_us"], age_text)
        rule(s["fallbacks"] == 0 and s["refused"] == 0, f"fallbacks {s['fallbacks']}, refused plans {s['refused']} (0 and 0)")
    rule(s["overruns"] == 0, f"overruns {s['overruns']} of the {s['period_us']} us period (wall time max {s['wall_max_us']} us)")
    return out


def main(argv):
    args = list(argv)
    pol_path = POLICY
    if "--policy" in args:
        i = args.index("--policy")
        if i + 1 >= len(args):
            raise ToolError("--policy needs a file")
        pol_path = args[i + 1]
        del args[i:i + 2]
    stall = "--stall" in args
    args = [a for a in args if a != "--stall"]
    if not args or any(a.startswith("--") for a in args):
        raise ToolError("usage: tools/lab0-timing.py <log> [<log> ...] [--policy FILE] [--stall] | --self-test")
    pol = policy(pol_path)
    results = []
    for path in args:
        try:
            with open(path, errors="replace") as f:
                lines = f.read().splitlines()
        except OSError as e:
            raise ToolError(f"{path}: {e}")
        results += judge(os.path.basename(path), lines, pol, stall)
    for ok, text in results:
        print(f"[{'PASS' if ok else 'FAIL'}] {text}")
    return 0 if all(ok for ok, _ in results) else 1


def line(t, **kw):
    v = dict(solves=600, idle=3, load_us=5000, slice_us=160, slice_max_us=171, slice_cap_us=200, over_cap=0, wall_last_us=6100,
             wall_max_us=7400, period_us=20000, overruns=0, age_p99_us=29000, age_max_us=31500, age_limit_us=40000,
             age_samples=24000, fresh=598, refused=0, fallbacks=0)
    v.update(kw)
    return (f"{t:.6} INFO  [STAT] LAB0: solves {v['solves']}, ticks without a new state {v['idle']}; load {v['load_us']} us in "
            f"slices of {v['slice_us']} us: longest slice {v['slice_max_us']} us (cap {v['slice_cap_us']} us), slices over the cap "
            f"{v['over_cap']}; solve wall time last {v['wall_last_us']} us, max {v['wall_max_us']} us, overruns of the "
            f"{v['period_us']} us period {v['overruns']}; plan age seen by core 1 p99 {v['age_p99_us']} us, max {v['age_max_us']} us "
            f"(limit {v['age_limit_us']} us), samples {v['age_samples']}; plans fresh {v['fresh']}, refused {v['refused']}, "
            f"fallbacks {v['fallbacks']}")


def self_test():
    failures = []

    def check(what, got, want):
        if got != want:
            failures.append(f"{what}: got {got!r}, wanted {want!r}")

    with tempfile.TemporaryDirectory(prefix="lab0-timing-") as d:
        def run(name, lines, *extra, pol=POLICY):
            path = os.path.join(d, name)
            with open(path, "w") as f:
                f.write("\n".join(lines) + "\n")
            try:
                code = main([path, "--policy", pol, *extra])
            except ToolError:
                code = 2
            return code

        boot = ["0.000100 INFO  [INFO] watchdog started"]
        check("parse", stats([line(10.0)])[0]["slice_max_us"], 171)
        check("parse fields", len(stats([line(10.0)])[0]), len(FIELDS))
        check("a clean run passes", run("ok.log", boot + [line(10.0, solves=100, fresh=99), line(20.0)]), 0)
        check("only the last line is judged", run("last.log", [line(10.0, slice_max_us=900), line(20.0)]), 0)
        check("a slice over the cap fails", run("slice.log", [line(20.0, slice_max_us=201)]), 1)
        check("a slice at the cap passes", run("slice-at.log", [line(20.0, slice_max_us=200)]), 0)
        check("a plan age over 2 periods fails", run("age.log", [line(20.0, age_max_us=40001)]), 1)
        check("a plan age at 2 periods passes", run("age-at.log", [line(20.0, age_max_us=40000)]), 0)
        check("a fallback fails", run("fallback.log", [line(20.0, fallbacks=1)]), 1)
        check("a refused plan fails", run("refused.log", [line(20.0, refused=1)]), 1)
        check("an overrun fails", run("overrun.log", [line(20.0, overruns=1)]), 1)
        check("too few solves fail", run("few.log", [line(20.0, solves=499)]), 1)
        check("no fresh plan fails", run("nofresh.log", [line(20.0, fresh=0)]), 1)
        check("no LAB0 line is a tool error", run("none.log", boot), 2)
        check("a truncated LAB0 line is not one", run("cut.log", [line(20.0)[:120]]), 2)
        stall_ok = [line(10.0, solves=300, fresh=298), line(20.0, solves=800, fresh=700, refused=2, fallbacks=1,
                                                             slice_max_us=100200, age_max_us=121000),
                    line(30.0, solves=1300, fresh=1203, refused=2, fallbacks=1, slice_max_us=100200, age_max_us=121000)]
        check("--stall: a fallback then 3 fresh plans passes", run("stall.log", stall_ok, "--stall"), 0)
        check("--stall: the same log fails without --stall", run("stall-plain.log", stall_ok), 1)
        check("--stall: no fallback fails", run("stall-none.log", [line(10.0), line(20.0)], "--stall"), 1)
        check("--stall: no line after the fallback fails",
              run("stall-end.log", stall_ok[:2], "--stall"), 1)
        check("--stall: 2 fresh plans after the fallback fail",
              run("stall-two.log", stall_ok[:2] + [line(30.0, solves=900, fresh=702, refused=2, fallbacks=1)], "--stall"), 1)
        check("--stall: an overrun still fails", run("stall-over.log", stall_ok[:2] + [line(30.0, solves=1300, fresh=1203,
              fallbacks=1, overruns=1)], "--stall"), 1)
        bad = os.path.join(d, "bad.toml")
        with open(bad, "w") as f:
            f.write("[core0]\nslice_cap_us = 200\n[plan]\nage_max_us = 40000\n")
        check("a policy without run.min_solves is a tool error", run("ok2.log", [line(20.0)], pol=bad), 2)
        tight = os.path.join(d, "tight.toml")
        with open(tight, "w") as f:
            f.write("[core0]\nslice_cap_us = 170\n[plan]\nage_max_us = 40000\n[run]\nmin_solves = 1\n")
        check("the policy file is the one judged", run("ok3.log", [line(20.0)], pol=tight), 1)
        with open(os.path.join(os.path.dirname(HERE), "src", "lab_link.rs")) as f:
            fmt = re.search(r'"(\[STAT\] LAB0:[^"]*)"', f.read())
        check("src/lab_link.rs holds the LAB0 format", fmt is not None, True)
        if fmt:
            printed = re.sub(r"\{=u(32|64)\}", "7", fmt.group(1))
            check("the firmware's LAB0 format, its fields filled, is a LAB0 line", LAB0.search(printed) is not None, True)
            check("the firmware's LAB0 format has one field per name", fmt.group(1).count("{="), len(FIELDS))
        real = policy(POLICY)
        check("tools/lab0-timing.toml slice cap", real["core0.slice_cap_us"], 200)
        check("tools/lab0-timing.toml plan age max: 2 solve periods of 20 000 us", real["plan.age_max_us"], 2 * 20000)
    for f in failures:
        print(f"self-test FAIL: {f}")
    print(f"lab0-timing self-test: {len(failures)} failures")
    return 1 if failures else 0


if __name__ == "__main__":
    try:
        sys.exit(self_test() if sys.argv[1:] == ["--self-test"] else main(sys.argv[1:]))
    except ToolError as e:
        print(f"lab0-timing: ERROR: {e}", file=sys.stderr)
        sys.exit(2)
