#!/usr/bin/env python3
"""The HIL timing gate (L3 invariant I6): a HIL image's flight-core timing, over the window after the simulator
connects, is no worse than the default HIL image's, recorded in tools/hil-timing.toml. It reads the logs tools/run.sh
keeps under logs/ (the defmt lines of a HIL run with the simulator connected); it needs the board, so tools/check.sh
does not run it. One run is noise-dominated (the plain SPI verify step stalls to 121-257 us in every image, and the IMU
cadence is the real INT pin), so the rule judges several runs of one image together.

Usage: tools/hil-timing.py <log> <log> <log> [...] [--baseline FILE] [--controller [--strict-esc]]   check the runs against the baseline (default tools/hil-timing.toml)
       tools/hil-timing.py --record <log> <log> <log> [...] [--baseline FILE]   write the baseline from the default HIL image's runs
       tools/hil-timing.py --self-test                                  the unit tests, on synthetic logs

The window of a log: it opens at the first `[STAT] HIL: <n> frames in` line with n > 0 (the simulator connected in the 10 s
before it) and closes at the first `HIL: simulator lost` line after that, or at the end of the log. The `[STAT] IMU1 flight
core` and `[STAT] ESC` lines between the two are the window's; the last of each before the opening line is the reference.
At least gate.min_runs logs are wanted, each a different flight (a repeated log is a tool error) with at least 2 IMU1 windows (fewer is a tool error, exit 2). The rules:
  IMU1 longest run      the `last 10 s window` figures of every run's IMU1 lines pooled (the flight step runs inside the IMU1
                        task's poll; src/flight_latency.rs times each poll): the 2nd-worst at most the baseline
                        imu1.second_worst_us + imu1.margin_us (gate A), and every one at most imu1.cap_us (gate B, the hard
                        real-time cap). --controller, for a lab controller's image (it runs CascadedPid and its own law
                        each step), adds imu1.controller_allowance_us to gate A's limit and to the ESC 2nd-worst limit (the
                        longer step delays the ESC task's paces by the same time); the hard caps are unchanged.
                        --strict-esc keeps the allowance off the ESC gate (the rule before 2026-12-10)
  IMU1 gaps over 1.5 P  per run, the counter at the window's last IMU1 line minus the reference's: 0 in every run
  IMU1 already waiting  `sample already waiting after a step`, the same difference per run: FAIL when it is above 0 in at
                        least gate.waiting_runs_max_plus_one runs
  ESC longest spacing   the `last 10 s window` figures of every run's ESC lines pooled (src/esc.rs: the longest spacing of
                        the ESC task's exchanges since the previous ESC [STAT] line; one per flight step with ESC_SYNC 1,
                        a 2 ms then 1 ms fallback pace without steps, a 1 ms pace with ESC_SYNC 0): the 2nd-worst at most the baseline
                        esc.second_worst_us + esc.margin_us, and every one at most esc.cap_us (the hard cap, 2 missed paces).
                        A log whose ESC lines lack the window figure (firmware before it) is a tool error
Prints a [PASS] or [FAIL] line per gate. Exit 0 every gate passes, 1 a gate fails, 2 a tool error (too few runs, no window,
no [STAT] line in it, no ESC window figure, no baseline recorded).
"""

import sys

sys.dont_write_bytecode = True
import hashlib
import math
import os
import re
import statistics
import tomllib

HERE = os.path.dirname(os.path.abspath(__file__))
BASELINE = os.path.join(HERE, "hil-timing.toml")
MIN_RUNS = 3
MIN_WINDOWS_PER_RUN = 2
WAITING_RUNS_MAX_PLUS_ONE = 2
CAP_US = 1000
ESC_CAP_US = 2500
CONTROLLER_ALLOWANCE_US = 100

TIME = re.compile(r"^\s*(\d+\.\d+)\s")
HIL_STAT = re.compile(r"\[STAT\] HIL: (\d+) frames in")
LOST = re.compile(r"HIL: simulator lost")
IMU1 = re.compile(r"\[STAT\] IMU1 flight core: .*sample already waiting after a step (\d+), gaps over 1\.5 P (\d+) "
                  r"\(\d+ across a step\), (?:edge stamps .*?, )?longest run \d+ us \(last 10 s window (\d+) us\)")
ESC = re.compile(r"\[STAT\] ESC: .*longest spacing (\d+) us(?: \(last 10 s window (\d+) us\))?")
KEYS = (("gate", "min_runs"), ("gate", "waiting_runs_max_plus_one"), ("imu1", "second_worst_us"), ("imu1", "margin_us"),
        ("imu1", "cap_us"), ("imu1", "controller_allowance_us"), ("esc", "second_worst_us"), ("esc", "margin_us"),
        ("esc", "cap_us"))


class ToolError(Exception):
    pass


def window(lines):
    start = next((i for i, l in enumerate(lines) if (m := HIL_STAT.search(l)) and int(m.group(1)) > 0), None)
    if start is None:
        raise ToolError("no `[STAT] HIL: <n> frames in` line with n > 0: the simulator never connected in this log")
    end = next((i for i in range(start + 1, len(lines)) if LOST.search(lines[i])), len(lines))
    imu_ref = [m for l in lines[:start] if (m := IMU1.search(l))]
    imu = [m for l in lines[start + 1:end] if (m := IMU1.search(l))]
    esc = [m for l in lines[start + 1:end] if (m := ESC.search(l))]
    if not imu or not esc:
        raise ToolError(f"the window (lines {start + 1} to {end}) holds {len(imu)} IMU1 and {len(esc)} ESC [STAT] lines, at "
                        "least one of each wanted: run the simulator longer than 10 s")
    if any(m.group(2) is None for m in esc):
        raise ToolError("an ESC [STAT] line in the window has no `longest spacing <n> us (last 10 s window <n> us)` figure: "
                        "the log is of firmware before the ESC window figure (src/esc.rs), the since-boot figure cannot be "
                        "judged per window: rebuild and run again")
    ref_waiting, ref_gaps = (int(imu_ref[-1].group(1)), int(imu_ref[-1].group(2))) if imu_ref else (0, 0)
    times = [float(m.group(1)) for l in (lines[start], lines[end - 1]) if (m := TIME.search(l))]
    return {
        "windows": [int(m.group(3)) for m in imu],
        "gaps": int(imu[-1].group(2)) - ref_gaps,
        "already_waiting": int(imu[-1].group(1)) - ref_waiting,
        "esc_windows": [int(m.group(2)) for m in esc],
        "blocks": len(imu),
        "span": f"{times[0]:.1f} s to {times[1]:.1f} s" if len(times) == 2 else f"lines {start + 1} to {end}",
        "lost": end < len(lines),
    }


def load_baseline(path):
    try:
        with open(path, "rb") as f:
            table = tomllib.load(f)
    except (OSError, tomllib.TOMLDecodeError) as e:
        raise ToolError(f"{path}: {e}")
    values = {}
    for sec, key in KEYS:
        v = table.get(sec, {}).get(key)
        if not isinstance(v, int) or isinstance(v, bool) or v < 0:
            raise ToolError(f"{path}: [{sec}] {key} is {v!r}, a non-negative integer wanted: record the default HIL "
                            "image's runs with --record")
        values[f"{sec}.{key}"] = v
    return values


def second_worst(items):
    return sorted(items, key=lambda x: -x[0])[1]


def verdict(runs, base, controller=False, strict_esc=False):
    n = len(runs)
    if n < base["gate.min_runs"]:
        raise ToolError(f"{n} run(s) given, at least {base['gate.min_runs']} wanted (gate.min_runs): one run is noise")
    pooled = [(v, r["name"], k + 1) for r in runs for k, v in enumerate(r["w"]["windows"])]
    if len(pooled) < 2:
        raise ToolError("fewer than 2 IMU1 windows in all the runs: run the simulator longer than 20 s")
    esc = [(v, r["name"], k + 1) for r in runs for k, v in enumerate(r["w"]["esc_windows"])]
    if len(esc) < 2:
        raise ToolError("fewer than 2 ESC windows in all the runs: run the simulator longer than 20 s")
    out = []

    def gate(ok, text):
        out.append(f"[{'PASS' if ok else 'FAIL'}] hil-timing: {text}")
        return not ok

    bad = False
    v, name, k = second_worst(pooled)
    allowance = base["imu1.controller_allowance_us"] if controller else 0
    lim = base["imu1.second_worst_us"] + base["imu1.margin_us"] + allowance
    bad |= gate(v <= lim, f"IMU1 longest run, 2nd-worst of {len(pooled)} pooled 10 s windows: {v} us <= {lim} us (baseline "
                f"{base['imu1.second_worst_us']} + margin {base['imu1.margin_us']} + controller allowance {allowance}"
                f"{'' if controller else ' (no --controller)'}), run {name} window {k}")
    v, name, k = max(pooled, key=lambda x: x[0])
    cap = base["imu1.cap_us"]
    bad |= gate(v <= cap, f"IMU1 longest run, worst pooled window (hard cap): {v} us <= {cap} us, run {name} window {k}")
    g = max(runs, key=lambda r: r["w"]["gaps"])
    bad |= gate(g["w"]["gaps"] == 0, f"IMU1 gaps over 1.5 P after the simulator connected, every run: "
                f"{g['w']['gaps']} == 0, worst run {g['name']}")
    waiting = [r["name"] for r in runs if r["w"]["already_waiting"] > 0]
    need = base["gate.waiting_runs_max_plus_one"]
    bad |= gate(len(waiting) < need, f"IMU1 sample already waiting after a step above 0 in {len(waiting)} of {n} runs < {need}"
                f"{' (' + ', '.join(waiting) + ')' if waiting else ''}")
    v, name, k = second_worst(esc)
    esc_allowance = 0 if strict_esc else allowance
    lim = base["esc.second_worst_us"] + base["esc.margin_us"] + esc_allowance
    mode = " (--strict-esc: the allowance is not applied here)" if controller and strict_esc else ""
    bad |= gate(v <= lim, f"ESC longest spacing, 2nd-worst of {len(esc)} pooled 10 s windows: {v} us <= {lim} us (baseline "
                f"{base['esc.second_worst_us']} + margin {base['esc.margin_us']} + controller allowance {esc_allowance}{mode}), "
                f"run {name} window {k}")
    v, name, k = max(esc, key=lambda x: x[0])
    cap = base["esc.cap_us"]
    bad |= gate(v <= cap, f"ESC longest spacing, worst pooled window (hard cap): {v} us <= {cap} us, run {name} window {k}")
    return out, bad


def record_text(runs, logs):
    pooled = [(v, r["name"], k + 1) for r in runs for k, v in enumerate(r["w"]["windows"])]
    esc = [(v, r["name"], k + 1) for r in runs for k, v in enumerate(r["w"]["esc_windows"])]
    imu_sw = second_worst(pooled)[0]
    imu_margin = math.ceil(statistics.pstdev([v for v, _, _ in pooled]))
    esc_sw = second_worst(esc)[0]
    esc_margin = math.ceil(statistics.pstdev([v for v, _, _ in esc]))
    names = ", ".join(f"{r['name']} (sha256 {d[:16]})" for r, d in zip(runs, logs))
    text = (f"# The default HIL image's flight-core timing for tools/hil-timing.py, written by tools/hil-timing.py --record from\n"
            f"# {len(runs)} runs: {names}.\n"
            f"# {len(pooled)} pooled IMU1 and {len(esc)} pooled ESC 10 s windows; margins are the population sd of the pooled windows, rounded up to the us.\n"
            f"# imu1.cap_us, esc.cap_us (2 missed 1 ms paces) and imu1.controller_allowance_us (a lab controller runs CascadedPid and its own law each step;\n"
            f"# --controller adds it to gate A only) are fixed policy, not measured. Raising a figure is a decision: say why in the commit.\n"
            f"[gate]\nmin_runs = {MIN_RUNS}\nwaiting_runs_max_plus_one = {WAITING_RUNS_MAX_PLUS_ONE}\n\n"
            f"[imu1]\nsecond_worst_us = {imu_sw}\nmargin_us = {imu_margin}\ncap_us = {CAP_US}\n"
            f"controller_allowance_us = {CONTROLLER_ALLOWANCE_US}\n\n"
            f"[esc]\nsecond_worst_us = {esc_sw}\nmargin_us = {esc_margin}\ncap_us = {ESC_CAP_US}\n")
    return text, (imu_sw, imu_margin, esc_sw, esc_margin)


def read_log(path):
    try:
        with open(path, "rb") as f:
            data = f.read()
    except OSError as e:
        raise ToolError(f"{path}: {e}")
    return data.decode("utf-8", "replace").splitlines(), hashlib.sha256(data).hexdigest()


def main(argv):
    args = list(argv)
    baseline = BASELINE
    if "--baseline" in args:
        i = args.index("--baseline")
        if i + 1 >= len(args):
            raise ToolError("--baseline needs a file")
        baseline = args[i + 1]
        del args[i : i + 2]
    record = "--record" in args
    controller = "--controller" in args
    strict_esc = "--strict-esc" in args
    args = [a for a in args if a not in ("--record", "--controller", "--strict-esc")]
    if not args or any(a.startswith("--") for a in args):
        raise ToolError("usage: tools/hil-timing.py [--record] <log> <log> <log> [...] [--baseline FILE] [--controller] | "
                        "--self-test")
    if record and controller:
        raise ToolError("--controller does not apply to --record: the baseline is the default HIL image's runs")
    min_runs = MIN_RUNS if record else load_baseline(baseline)["gate.min_runs"]
    if len(args) < min_runs:
        raise ToolError(f"{len(args)} log(s) given, at least {min_runs} wanted: one run is noise")
    runs, digests = [], []
    for path in args:
        lines, digest = read_log(path)
        try:
            w = window(lines)
        except ToolError as e:
            raise ToolError(f"{path}: {e}")
        note = ", closed by `simulator lost`" if w["lost"] else ""
        print(f"hil-timing: {path}: window {w['span']}{note}, {w['blocks']} IMU1 and {len(w['esc_windows'])} ESC [STAT] "
              "blocks")
        if digest in digests:
            raise ToolError(f"{path}: the same log as {args[digests.index(digest)]} (sha256 {digest[:16]}): each run must be "
                            "its own flight, or the pooled windows count one run several times")
        if w["blocks"] < MIN_WINDOWS_PER_RUN:
            raise ToolError(f"{path}: {w['blocks']} IMU1 window(s) after the simulator connected, at least "
                            f"{MIN_WINDOWS_PER_RUN} wanted: fly each run for at least {MIN_WINDOWS_PER_RUN + 1}0 s")
        runs.append({"name": os.path.basename(path), "w": w})
        digests.append(digest)
    if record:
        text, (isw, imar, esw, emar) = record_text(runs, digests)
        try:
            with open(baseline, "w") as f:
                f.write(text)
        except OSError as e:
            raise ToolError(f"{baseline}: {e}")
        print(f"hil-timing: recorded {baseline}: IMU1 2nd-worst window {isw} us, margin {imar} us, cap {CAP_US} us, "
              f"controller allowance {CONTROLLER_ALLOWANCE_US} us; ESC 2nd-worst window spacing {esw} us, margin {emar} us, "
              f"cap {ESC_CAP_US} us")
        bad = [r["name"] for r in runs if r["w"]["gaps"] != 0]
        if bad:
            print(f"[FAIL] hil-timing: IMU1 gaps over 1.5 P after the simulator connected: nonzero in {', '.join(bad)}: a "
                  "baseline run must have none")
            return 1
        return 0
    lines, bad = verdict(runs, load_baseline(baseline), controller, strict_esc)
    print("\n".join(lines))
    return 1 if bad else 0


def imu_line(t, waiting, gaps, run_us, window_us, name="IMU1"):
    return (f"{t:.6f} [INFO ] [STAT] {name} flight core: delay count 14 (0 after the start), CHECK kicks taken 0, verify steps 1 "
            f"took last 45 min 0 max 120 us, passes 40, sample already waiting after a step {waiting}, gaps over 1.5 P {gaps} "
            f"(0 across a step), longest run {run_us} us (last 10 s window {window_us} us), polls 130674, |accel| 9.8 m/s^2")


def esc_line(t, spacing_us, esc_window_us):
    window = "" if esc_window_us is None else f" (last 10 s window {esc_window_us} us)"
    return (f"{t:.6f} [INFO ] [STAT] ESC: state Ok error none, 40020 exchanges, 1 starts, longest spacing {spacing_us} us"
            f"{window}, longest exchange 99 us, shortest exchange 4 us; good/bad/dropouts/EDT bursts")


def hil_line(t, frames):
    return f"{t:.6f} [INFO ] [STAT] HIL: {frames} frames in, 0 rejected, 1 motor frames out; fed IMU {str(frames > 0).lower()}"


def block(t, waiting, gaps, run_us, window_us, spacing_us, frames, esc_window_us=1100):
    return [imu_line(t, waiting, gaps, run_us, window_us), imu_line(t, 9, 9, 9999, 9999, "IMU2"),
            esc_line(t, spacing_us, esc_window_us), hil_line(t, frames)]


def self_test():
    import tempfile
    import unittest

    base = {"gate.min_runs": 3, "gate.waiting_runs_max_plus_one": 2, "imu1.second_worst_us": 600, "imu1.margin_us": 50,
            "imu1.cap_us": 1000, "imu1.controller_allowance_us": 100, "esc.second_worst_us": 1500, "esc.margin_us": 50,
            "esc.cap_us": 2500}

    def log(windows, waiting=0, gaps=0, spacing=1500, lost_after=None, esc_windows=None):
        out = ["  PASS: gates (not a [STAT] line)"]
        esc_windows = esc_windows or [1100] * len(windows)
        blocks = [(40, 0, 0, 677, 300, 1381, 0, 2400), (50, 0, 0, 677, 590, 1672, 120, 2400)]
        blocks += [(60 + 10 * k, waiting, gaps, 677, w, spacing, 8000 + k, e)
                   for k, (w, e) in enumerate(zip(windows, esc_windows))]
        for k, b in enumerate(blocks):
            out += block(*b)
            if lost_after == k:
                out.append(f"{b[0] + 5:.6f} [WARN ] [INFO] HIL: simulator lost: last Sense at 1 us, so IMU1 reads Timeout")
        return out

    def runs_of(*logs):
        return [{"name": f"run{i}", "w": window(l)} for i, l in enumerate(logs)]

    clean = (log([500, 520]), log([510, 600]), log([400, 450]))

    def failing(*logs, b=base, controller=False):
        out, bad = verdict(runs_of(*logs), b, controller)
        return bad, [l for l in out if l.startswith("[FAIL]")]

    class T(unittest.TestCase):
        def test_window_skips_the_start_and_the_block_the_simulator_connected_in(self):
            w = window(log([420, 550, 400]))
            self.assertEqual((w["windows"], w["gaps"], w["already_waiting"], w["esc_windows"], w["blocks"]),
                             ([420, 550, 400], 0, 0, [1100, 1100, 1100], 3))
            self.assertEqual(w["span"], "50.0 s to 80.0 s")

        def test_the_imu1_line_with_edge_stamp_counters_is_read(self):
            line = ("10.080336 [INFO ] [STAT] IMU1 flight core: delay count 14 (0 after the start), CHECK kicks taken 0, "
                    "verify steps 333 took last 19 min 18 max 120 us, passes 10, sample already waiting after a step 2, "
                    "gaps over 1.5 P 3 (0 across a step), edge stamps 8002, stamp fallbacks 4 (4 rejected, 0 across a flash "
                    "blackout), last edge minus wake -10 us, longest run 758 us (last 10 s window 741 us), polls 37880")
            self.assertEqual(IMU1.search(line).groups(), ("2", "3", "741"))

        def test_the_esc_line_with_the_step_sync_figures_is_read(self):
            line = ("10.081171 [INFO ] [STAT] ESC: state Ok error none, 8020 exchanges, 1 starts, longest spacing 1311 us "
                    "(last 10 s window 1290 us), longest exchange 52 us, shortest exchange 4 us; good/bad/dropouts/EDT bursts, "
                    "V mV, T degC, I mA: M1 8000/20/0/1, 16000, 38, -1; M2 8000/20/0/1, 16000, 38, -1; M3 8000/20/0/1, 16000, "
                    "38, -1; M4 8000/20/0/1, 16000, 38, -1; throttle frames 0; step to exchange longest 96 us, 1 fallback "
                    "exchanges (last 10 s window)")
            self.assertEqual(ESC.search(line).groups(), ("1311", "1290"))

        def test_clean_runs_pass_every_gate(self):
            out, bad = verdict(runs_of(*clean), base)
            self.assertFalse(bad)
            self.assertEqual([l[:6] for l in out], ["[PASS]"] * 6)
            self.assertIn("520 us <= 650 us", out[0])
            self.assertIn("controller allowance 0 (no --controller)", out[0])
            self.assertIn("run1 window 2", out[1])

        def test_gate_a_second_worst_fails_alone(self):
            bad, f = failing(log([700, 300]), log([700, 300]), log([300, 300]))
            self.assertTrue(bad)
            self.assertEqual(len(f), 1, f)
            self.assertIn("2nd-worst of 6 pooled", f[0])

        def test_one_bad_window_does_not_fail_gate_a(self):
            self.assertFalse(failing(log([900, 300]), log([300, 300]), log([300, 300]))[0])

        def test_cap_fails_alone(self):
            bad, f = failing(log([1001, 300]), log([300, 300]), log([300, 300]))
            self.assertTrue(bad)
            self.assertEqual(len(f), 1, f)
            self.assertIn("hard cap", f[0])
            self.assertIn("run0 window 1", f[0])
            self.assertFalse(failing(log([1000, 300]), log([300, 300]), log([300, 300]))[0])

        def test_gaps_fail_alone_in_one_run(self):
            bad, f = failing(log([500, 500]), log([500, 500], gaps=2), log([500, 500]))
            self.assertTrue(bad)
            self.assertEqual(len(f), 1, f)
            self.assertIn("gaps over 1.5 P", f[0])
            self.assertIn("run1", f[0])

        def test_already_waiting_is_allowed_in_one_run_and_fails_in_two(self):
            self.assertFalse(failing(log([500, 500]), log([500, 500], waiting=3), log([500, 500]))[0])
            bad, f = failing(log([500, 500], waiting=1), log([500, 500], waiting=3), log([500, 500]))
            self.assertTrue(bad)
            self.assertEqual(len(f), 1, f)
            self.assertIn("already waiting", f[0])

        def test_esc_second_worst_window_fails_alone(self):
            self.assertFalse(failing(log([500, 500], esc_windows=[1900, 1100]), log([500, 500]), log([500, 500]))[0])
            self.assertFalse(failing(log([500, 500], esc_windows=[1550, 1100]), log([500, 500], esc_windows=[1100, 1550]),
                                     log([500, 500]))[0])
            bad, f = failing(log([500, 500], esc_windows=[1551, 1100]), log([500, 500], esc_windows=[1100, 1551]),
                             log([500, 500]))
            self.assertTrue(bad)
            self.assertEqual(len(f), 1, f)
            self.assertIn("ESC longest spacing, 2nd-worst of 6 pooled 10 s windows: 1551 us <= 1550 us", f[0])

        def test_esc_since_boot_figure_is_not_judged(self):
            self.assertFalse(failing(log([500, 500], spacing=9000), log([500, 500], spacing=9000), log([500, 500]))[0])

        def test_esc_cap_fails_alone(self):
            bad, f = failing(log([500, 500], esc_windows=[1100, 2501]), log([500, 500]), log([500, 500]))
            self.assertTrue(bad)
            self.assertEqual(len(f), 1, f)
            self.assertIn("ESC longest spacing, worst pooled window (hard cap): 2501 us <= 2500 us, run run0 window 2", f[0])
            self.assertFalse(failing(log([500, 500], esc_windows=[1100, 2500]), log([500, 500]), log([500, 500]))[0])

        def test_esc_line_without_the_window_figure_is_a_tool_error(self):
            with self.assertRaises(ToolError) as cm:
                window(log([500, 500], esc_windows=[None, None]))
            self.assertIn("last 10 s window", str(cm.exception))
            with self.assertRaises(ToolError):
                window(log([500, 500], esc_windows=[1100, None]))
            pre = [l.replace(" (last 10 s window 2400 us)", "") for l in log([500])]
            self.assertEqual(window(pre)["esc_windows"], [1100])

        def test_controller_allowance_widens_gate_a_only(self):
            logs = (log([700, 300]), log([700, 300]), log([300, 300]))
            self.assertTrue(failing(*logs)[0])
            out, bad = verdict(runs_of(*logs), base, True)
            self.assertFalse(bad)
            self.assertIn("700 us <= 750 us (baseline 600 + margin 50 + controller allowance 100), run", out[0])
            self.assertTrue(failing(log([751, 300]), log([751, 300]), log([300, 300]), controller=True)[0])
            bad, f = failing(log([1001, 300]), log([300, 300]), log([300, 300]), controller=True)
            self.assertTrue(bad)
            self.assertEqual(len(f), 1, f)
            self.assertIn("hard cap): 1001 us <= 1000 us", f[0])
            bad, f = failing(log([500, 500], esc_windows=[1100, 2501]), log([500, 500]), log([500, 500]), controller=True)
            self.assertEqual(len(f), 1, f)
            self.assertIn("ESC", f[0])

        def test_the_allowance_widens_the_esc_gate_unless_strict(self):
            logs = (log([500, 500], esc_windows=[1600, 1600]), log([500, 500]), log([500, 500]))
            out, bad = verdict(runs_of(*logs), base)
            self.assertTrue(bad)
            out, bad = verdict(runs_of(*logs), base, True)
            self.assertFalse(bad, out)
            self.assertIn("+ controller allowance 100), run", [l for l in out if "ESC longest spacing, 2nd" in l][0])
            out, bad = verdict(runs_of(*logs), base, True, True)
            self.assertTrue(bad)
            self.assertIn("--strict-esc", [l for l in out if "ESC longest spacing, 2nd" in l][0])

        def test_counters_before_the_simulator_do_not_count(self):
            lines = block(40, 4, 2, 900, 900, 1381, 0) + block(50, 4, 2, 900, 900, 1381, 10) + block(60, 4, 2, 900, 500, 1381, 99)
            w = window(lines)
            self.assertEqual((w["windows"], w["gaps"], w["already_waiting"]), ([500], 0, 0))

        def test_simulator_lost_closes_the_window(self):
            w = window(log([300, 400, 1027], lost_after=3))
            self.assertTrue(w["lost"])
            self.assertEqual((w["windows"], w["gaps"]), ([300, 400], 0))

        def test_no_simulator_or_no_block_in_the_window_is_a_tool_error(self):
            with self.assertRaises(ToolError):
                window(block(40, 0, 0, 677, 300, 1381, 0) + block(50, 0, 0, 677, 300, 1381, 0))
            with self.assertRaises(ToolError):
                window(block(40, 0, 0, 677, 300, 1381, 0) + block(50, 0, 0, 677, 300, 1381, 10))

        def test_fewer_than_two_esc_windows_is_a_tool_error(self):
            with self.assertRaises(ToolError):
                verdict([{"name": f"run{i}", "w": dict(window(log([500, 500])), esc_windows=[])} for i in range(2)] +
                        runs_of(log([500])), base)

        def test_too_few_runs_is_a_tool_error(self):
            with self.assertRaises(ToolError):
                verdict(runs_of(*clean[:2]), base)
            with tempfile.TemporaryDirectory() as d:
                toml = os.path.join(d, "hil-timing.toml")
                paths = []
                for i, l in enumerate(clean[:2]):
                    paths.append(os.path.join(d, f"run{i}.log"))
                    with open(paths[-1], "w") as f:
                        f.write("\n".join(l) + "\n")
                with self.assertRaises(ToolError) as cm:
                    main(["--record"] + paths + ["--baseline", toml])
                self.assertIn("at least 3", str(cm.exception))

        def test_a_repeated_log_is_a_tool_error(self):
            with tempfile.TemporaryDirectory() as d:
                toml = os.path.join(d, "hil-timing.toml")
                paths = []
                for i, l in enumerate([clean[0], clean[1], clean[0]]):
                    paths.append(os.path.join(d, f"run{i}.log"))
                    with open(paths[-1], "w") as f:
                        f.write("\n".join(l) + "\n")
                with self.assertRaises(ToolError) as cm:
                    main(["--record"] + paths + ["--baseline", toml])
                self.assertIn("the same log", str(cm.exception))

        def test_record_then_check_round_trip_and_exit_codes(self):
            with tempfile.TemporaryDirectory() as d:
                toml = os.path.join(d, "hil-timing.toml")
                paths = []
                for i, l in enumerate(clean):
                    paths.append(os.path.join(d, f"run{i}.log"))
                    with open(paths[-1], "w") as f:
                        f.write("\n".join(l) + "\n")
                with open(paths[1], "w") as f:
                    f.write("\n".join(log([510, 600], esc_windows=[1200, 1300])) + "\n")
                self.assertEqual(main(["--record"] + paths + ["--baseline", toml]), 0)
                pooled = [500, 520, 510, 600, 400, 450]
                esc = [1100, 1100, 1200, 1300, 1100, 1100]
                self.assertEqual(load_baseline(toml), {
                    "gate.min_runs": 3, "gate.waiting_runs_max_plus_one": 2, "imu1.second_worst_us": 520,
                    "imu1.margin_us": math.ceil(statistics.pstdev(pooled)), "imu1.cap_us": 1000,
                    "imu1.controller_allowance_us": 100, "esc.second_worst_us": 1200,
                    "esc.margin_us": math.ceil(statistics.pstdev(esc)), "esc.cap_us": 2500})
                self.assertEqual(main(paths + ["--baseline", toml]), 0)
                self.assertEqual(main(paths + ["--baseline", toml, "--controller"]), 0)
                with self.assertRaises(ToolError):
                    main(["--record", "--controller"] + paths + ["--baseline", toml])
                with open(paths[0], "w") as f:
                    f.write("\n".join(log([900, 900])) + "\n")
                self.assertEqual(main(paths + ["--baseline", toml]), 1)
                with self.assertRaises(ToolError):
                    main(paths[:2] + ["--baseline", toml])
                with open(toml, "w") as f:
                    f.write("[imu1]\n[esc]\n")
                with self.assertRaises(ToolError):
                    main(paths + ["--baseline", toml])

        def test_the_example_log_lines_of_the_firmware_parse(self):
            line = ("50.059171 [INFO ] [STAT] IMU1 flight core: delay count 14 (0 after the start), CHECK kicks taken 0, verify "
                    "steps 1672 took last 45 min 18 max 127 us, passes 50, sample already waiting after a step 0, gaps over 1.5 P 0 "
                    "(0 across a step), longest run 655 us (last 10 s window 240 us), polls 162007, |accel| 9.819741 m/s^2, accel "
                    "[0.00071820617, -0.018770542, -9.819723] m/s^2 (marv_v2_firmware MARV-V2-firmware/src/device.rs:977)")
            self.assertEqual(IMU1.search(line).groups(), ("0", "0", "240"))
            esc = ("50.061171 [INFO ] [STAT] ESC: state Absent error none, 50020 exchanges, 1 starts, longest spacing 1311 us "
                   "(last 10 s window 1042 us), longest exchange 52 us, shortest exchange 4 us; good/bad/dropouts/EDT bursts "
                   "(marv_v2_firmware src/esc.rs:267)")
            self.assertEqual(ESC.search(esc).groups(), ("1311", "1042"))
            old = esc.replace(" (last 10 s window 1042 us)", "")
            self.assertEqual(ESC.search(old).groups(), ("1311", None))
            self.assertIsNone(IMU1.search(line.replace("IMU1", "IMU2")))

    result = unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(T))
    return 0 if result.wasSuccessful() else 1


if __name__ == "__main__":
    try:
        sys.exit(self_test() if sys.argv[1:] == ["--self-test"] else main(sys.argv[1:]))
    except ToolError as e:
        print(f"hil-timing: ERROR: {e}", file=sys.stderr)
        sys.exit(2)
