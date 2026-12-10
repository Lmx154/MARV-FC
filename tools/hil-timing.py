#!/usr/bin/env python3
"""The HIL timing gate (L3 invariant I6): a HIL image's flight-core timing, over the window after the simulator
connects, is no worse than the default HIL image's, recorded in tools/hil-timing.toml. It reads the log tools/run.sh
keeps under logs/ (the defmt lines of a HIL run with the simulator connected); it needs the board, so tools/check.sh
does not run it.

Usage: tools/hil-timing.py <log> [--baseline FILE]            check the log against the baseline (default tools/hil-timing.toml)
       tools/hil-timing.py --record <log> [--baseline FILE]   write the baseline from the log (the default HIL image's run)
       tools/hil-timing.py --self-test                        the unit tests, on synthetic logs

The window: it opens at the first `[STAT] HIL: <n> frames in` line with n > 0 (the simulator connected in the 10 s before
it) and closes at the first `HIL: simulator lost` line after that, or at the end of the log. The `[STAT] IMU1 flight core`
and `[STAT] ESC` lines between the two are the window's; the last of each before the opening line is the reference.
  IMU1 longest run      the largest `last 10 s window` figure of the window's IMU1 lines (the flight step runs inside the
                        IMU1 task's poll; src/flight_latency.rs times each poll): at most the baseline
  IMU1 gaps over 1.5 P  the counter at the window's last IMU1 line minus the reference's: 0
  IMU1 already waiting  `sample already waiting after a step`, the same difference: at most the baseline
  ESC longest spacing   `longest spacing` at the window's last ESC line: the line keeps one figure since boot, so it is an
                        upper bound of the window's; at most the baseline
Prints a [PASS] or [FAIL] line per rule. Exit 0 every rule passes, 1 a rule fails, 2 a tool error (no window, no
[STAT] line in it, no baseline recorded).
"""

import sys

sys.dont_write_bytecode = True
import hashlib
import os
import re
import tomllib

HERE = os.path.dirname(os.path.abspath(__file__))
BASELINE = os.path.join(HERE, "hil-timing.toml")

TIME = re.compile(r"^\s*(\d+\.\d+)\s")
HIL_STAT = re.compile(r"\[STAT\] HIL: (\d+) frames in")
LOST = re.compile(r"HIL: simulator lost")
IMU1 = re.compile(r"\[STAT\] IMU1 flight core: .*sample already waiting after a step (\d+), gaps over 1\.5 P (\d+) "
                  r"\(\d+ across a step\), longest run \d+ us \(last 10 s window (\d+) us\)")
ESC = re.compile(r"\[STAT\] ESC: .*longest spacing (\d+) us")
KEYS = (("imu1", "longest_run_us"), ("imu1", "already_waiting"), ("esc", "longest_spacing_us"))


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
    ref_waiting, ref_gaps = (int(imu_ref[-1].group(1)), int(imu_ref[-1].group(2))) if imu_ref else (0, 0)
    times = [float(m.group(1)) for l in (lines[start], lines[end - 1]) if (m := TIME.search(l))]
    return {
        "longest_run_us": max(int(m.group(3)) for m in imu),
        "gaps": int(imu[-1].group(2)) - ref_gaps,
        "already_waiting": int(imu[-1].group(1)) - ref_waiting,
        "longest_spacing_us": int(esc[-1].group(1)),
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
                            "image's run with --record")
        values[key] = v
    return values


def verdict(w, base):
    rules = [
        ("IMU1 longest run (last 10 s windows)", w["longest_run_us"], "<=", base["longest_run_us"], "us"),
        ("IMU1 gaps over 1.5 P after the simulator connected", w["gaps"], "==", 0, ""),
        ("IMU1 sample already waiting after a step, after the simulator connected", w["already_waiting"], "<=",
         base["already_waiting"], ""),
        ("ESC longest spacing (since boot, an upper bound of the window's)", w["longest_spacing_us"], "<=",
         base["longest_spacing_us"], "us"),
    ]
    lines, bad = [], False
    for what, got, op, want, unit in rules:
        ok = got <= want if op == "<=" else got == want
        bad |= not ok
        u = f" {unit}" if unit else ""
        lines.append(f"[{'PASS' if ok else 'FAIL'}] hil-timing: {what}: {got}{u} {op} {want}{u}"
                     f"{' (baseline)' if want is not None and op == '<=' else ''}")
    return lines, bad


def record_text(w, log_name, digest):
    return (f"# The default HIL image's flight-core timing for tools/hil-timing.py, written by tools/hil-timing.py --record from\n"
            f"# {log_name} (sha256 {digest[:16]}): the window after the simulator connected, {w['span']}, {w['blocks']} [STAT] "
            f"blocks. Raising a figure is a decision: say why in the commit.\n"
            f"[imu1]\nlongest_run_us = {w['longest_run_us']}\nalready_waiting = {w['already_waiting']}\n\n"
            f"[esc]\nlongest_spacing_us = {w['longest_spacing_us']}\n")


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
    args = [a for a in args if a != "--record"]
    if len(args) != 1 or args[0].startswith("--"):
        raise ToolError("usage: tools/hil-timing.py [--record] <log> [--baseline FILE] | --self-test")
    lines, digest = read_log(args[0])
    w = window(lines)
    note = ", closed by `simulator lost`" if w["lost"] else ""
    print(f"hil-timing: {args[0]}: window {w['span']}{note}, {w['blocks']} IMU1 [STAT] blocks")
    if record:
        text = record_text(w, os.path.basename(args[0]), digest)
        try:
            with open(baseline, "w") as f:
                f.write(text)
        except OSError as e:
            raise ToolError(f"{baseline}: {e}")
        print(f"hil-timing: recorded {baseline}: IMU1 longest run {w['longest_run_us']} us, already waiting "
              f"{w['already_waiting']}, ESC longest spacing {w['longest_spacing_us']} us (gaps over 1.5 P {w['gaps']})")
        if w["gaps"] != 0:
            print(f"[FAIL] hil-timing: IMU1 gaps over 1.5 P after the simulator connected: {w['gaps']} == 0: a baseline run "
                  "must have none")
            return 1
        return 0
    lines, bad = verdict(w, load_baseline(baseline))
    print("\n".join(lines))
    return 1 if bad else 0


def imu_line(t, waiting, gaps, run_us, window_us, name="IMU1"):
    return (f"{t:.6f} [INFO ] [STAT] {name} flight core: delay count 14 (0 after the start), CHECK kicks taken 0, verify steps 1 "
            f"took last 45 min 0 max 120 us, passes 40, sample already waiting after a step {waiting}, gaps over 1.5 P {gaps} "
            f"(0 across a step), longest run {run_us} us (last 10 s window {window_us} us), polls 130674, |accel| 9.8 m/s^2")


def esc_line(t, spacing_us):
    return (f"{t:.6f} [INFO ] [STAT] ESC: state Ok error none, 40020 exchanges, 1 starts, longest spacing {spacing_us} us, "
            f"longest exchange 99 us, shortest exchange 4 us; good/bad/dropouts/EDT bursts")


def hil_line(t, frames):
    return f"{t:.6f} [INFO ] [STAT] HIL: {frames} frames in, 0 rejected, 1 motor frames out; fed IMU {str(frames > 0).lower()}"


def block(t, waiting, gaps, run_us, window_us, spacing_us, frames):
    return [imu_line(t, waiting, gaps, run_us, window_us), imu_line(t, 9, 9, 9999, 9999, "IMU2"), esc_line(t, spacing_us),
            hil_line(t, frames)]


def self_test():
    import tempfile
    import unittest

    base = {"longest_run_us": 600, "already_waiting": 1, "longest_spacing_us": 1700}

    def log(*blocks, lost_after=None):
        out = ["  PASS: gates (not a [STAT] line)"]
        for k, b in enumerate(blocks):
            out += block(*b)
            if lost_after == k:
                out.append(f"{b[0] + 5:.6f} [WARN ] [INFO] HIL: simulator lost: last Sense at 1 us, so IMU1 reads Timeout")
        return out

    clean = log((40, 0, 0, 677, 300, 1381, 0), (50, 0, 0, 677, 590, 1672, 120), (60, 0, 0, 677, 550, 1672, 8000),
                (70, 1, 0, 677, 420, 1690, 16000))

    class T(unittest.TestCase):
        def test_window_skips_the_start_and_the_block_the_simulator_connected_in(self):
            w = window(clean)
            self.assertEqual((w["longest_run_us"], w["gaps"], w["already_waiting"], w["longest_spacing_us"], w["blocks"]),
                             (550, 0, 1, 1690, 2))
            self.assertEqual(w["span"], "50.0 s to 70.0 s")

        def test_clean_run_passes_every_rule(self):
            lines, bad = verdict(window(clean), base)
            self.assertFalse(bad)
            self.assertEqual([l[:6] for l in lines], ["[PASS]"] * 4)

        def test_each_rule_fails_alone(self):
            cases = {
                "IMU1 longest run": log((40, 0, 0, 677, 300, 1381, 0), (50, 0, 0, 677, 300, 1600, 10), (60, 0, 0, 700, 601, 1600, 99)),
                "IMU1 gaps": log((40, 0, 3, 677, 300, 1381, 0), (50, 0, 3, 677, 300, 1600, 10), (60, 0, 4, 677, 300, 1600, 99)),
                "IMU1 sample already waiting": log((40, 5, 0, 677, 300, 1381, 0), (50, 5, 0, 677, 300, 1600, 10),
                                                    (60, 7, 0, 677, 300, 1600, 99)),
                "ESC longest spacing": log((40, 0, 0, 677, 300, 1381, 0), (50, 0, 0, 677, 300, 1600, 10), (60, 0, 0, 677, 300, 1701, 99)),
            }
            for name, lines in cases.items():
                out, bad = verdict(window(lines), base)
                self.assertTrue(bad, name)
                failing = [l for l in out if l.startswith("[FAIL]")]
                self.assertEqual(len(failing), 1, (name, out))
                self.assertIn(name, failing[0])

        def test_counters_before_the_simulator_do_not_count(self):
            w = window(log((40, 4, 2, 900, 900, 1381, 0), (50, 4, 2, 900, 900, 1381, 10), (60, 4, 2, 900, 500, 1381, 99)))
            self.assertEqual((w["longest_run_us"], w["gaps"], w["already_waiting"]), (500, 0, 0))

        def test_simulator_lost_closes_the_window(self):
            lines = log((40, 0, 0, 677, 300, 1381, 0), (50, 0, 0, 677, 300, 1600, 10), (60, 0, 0, 677, 400, 1600, 99),
                        (70, 0, 9, 1027, 1027, 1793, 120), lost_after=2)
            w = window(lines)
            self.assertTrue(w["lost"])
            self.assertEqual((w["longest_run_us"], w["gaps"], w["longest_spacing_us"], w["blocks"]), (400, 0, 1600, 1))
            self.assertFalse(verdict(w, base)[1])

        def test_no_simulator_or_no_block_in_the_window_is_a_tool_error(self):
            with self.assertRaises(ToolError):
                window(log((40, 0, 0, 677, 300, 1381, 0), (50, 0, 0, 677, 300, 1381, 0)))
            with self.assertRaises(ToolError):
                window(log((40, 0, 0, 677, 300, 1381, 0), (50, 0, 0, 677, 300, 1381, 10)))

        def test_record_then_check_round_trip_and_exit_codes(self):
            with tempfile.TemporaryDirectory() as d:
                path, toml = os.path.join(d, "run.log"), os.path.join(d, "hil-timing.toml")
                with open(path, "w") as f:
                    f.write("\n".join(clean) + "\n")
                self.assertEqual(main(["--record", path, "--baseline", toml]), 0)
                self.assertEqual(load_baseline(toml), {"longest_run_us": 550, "already_waiting": 1, "longest_spacing_us": 1690})
                self.assertEqual(main([path, "--baseline", toml]), 0)
                worse = clean[:-4] + block(70, 1, 0, 677, 551, 1690, 16000)
                with open(path, "w") as f:
                    f.write("\n".join(worse) + "\n")
                self.assertEqual(main([path, "--baseline", toml]), 1)
                with open(toml, "w") as f:
                    f.write("[imu1]\n[esc]\n")
                with self.assertRaises(ToolError):
                    main([path, "--baseline", toml])

        def test_the_example_log_lines_of_the_firmware_parse(self):
            line = ("50.059171 [INFO ] [STAT] IMU1 flight core: delay count 14 (0 after the start), CHECK kicks taken 0, verify "
                    "steps 1672 took last 45 min 18 max 127 us, passes 50, sample already waiting after a step 0, gaps over 1.5 P 0 "
                    "(0 across a step), longest run 655 us (last 10 s window 240 us), polls 162007, |accel| 9.819741 m/s^2, accel "
                    "[0.00071820617, -0.018770542, -9.819723] m/s^2 (marv_v2_firmware MARV-V2-firmware/src/device.rs:977)")
            self.assertEqual(IMU1.search(line).groups(), ("0", "0", "240"))
            esc = ("50.061171 [INFO ] [STAT] ESC: state Absent error none, 50020 exchanges, 1 starts, longest spacing 1311 us, "
                   "longest exchange 52 us, shortest exchange 4 us; good/bad/dropouts/EDT bursts (marv_v2_firmware src/esc.rs:255)")
            self.assertEqual(ESC.search(esc).group(1), "1311")
            self.assertIsNone(IMU1.search(line.replace("IMU1", "IMU2")))

    result = unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(T))
    return 0 if result.wasSuccessful() else 1


if __name__ == "__main__":
    try:
        sys.exit(self_test() if sys.argv[1:] == ["--self-test"] else main(sys.argv[1:]))
    except ToolError as e:
        print(f"hil-timing: ERROR: {e}", file=sys.stderr)
        sys.exit(2)
