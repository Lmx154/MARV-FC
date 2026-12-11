#!/usr/bin/env python3
"""Control-loop latency from a MARV flight log (DataFlash .BIN).

Usage: tools/latency.py <log.BIN>      report per armed span and for the whole flight (all armed spans pooled)
       tools/latency.py --self-test    the unit tests, on a synthetic signal through a known PT1 and pure delay

M1  delay from the raw IMU1 gyro (IMU record I=0, GyrX/Y/Z) to the controller's rate feedback (NAV GX/GY/GZ) and to the
    notch output (NTCH GX/GY/GZ), per axis: the slope of the cross-spectrum phase over 5-20 Hz (a weighted least-squares
    line through the origin, weight the cross-spectrum magnitude), in microseconds; also the phase lag at 30 and 40 Hz in
    degrees. Welch windows of 2048 flight steps with 50 % overlap, the mean removed. The IMU sample is paired with the
    MOT/NAV/NTCH step of the same TimeUS; the share of steps with an exact match is printed.
M2  edge to exchange: the ESC record's XDly, the delay in microseconds from the IMU1 data-ready edge of the newest step to
    the start of the first DShot exchange that carried its command (0: that step had no edge stamp, left out). One value
    per ESC record, so a sample of the steps at the ESC record rate. Per armed span (ESC TimeUS within the span's MOT
    TimeUS) and pooled: count, p50, p99 and max; the ESC holds the whole DShot300 frame 53 us after the exchange starts
    (16 bits of 3.33 us), printed as `+53 us frame`. A log whose ESC record has no XDly prints "M2: not in this log".
An armed span is a run of MOT records with Arm > 0. The estimate uses the airborne steps of a span: DMD Thr above 0.6
of the median Thr over all armed steps (the notch delay grows as the rotors slow, so idle steps on the ground read longer).
A span with fewer than 2 windows of airborne steps in one run is listed without an estimate.
Exit 0 a report was printed, 1 a self-test failed, 2 a tool error.
"""

import sys

sys.dont_write_bytecode = True
import math
import struct

import numpy as np

WINDOW_COUNT = 2048
FIT_LOW_HZ = 5.0
FIT_HIGH_HZ = 20.0
LAG_HZ = (30.0, 40.0)
AIRBORNE_FRAC = 0.6
HEAD = b"\xa3\x95"
FMT_TYPE = 128
FMT_LEN = 89
AXES = ("X", "Y", "Z")
DSHOT300_FRAME_US = 53
CODES = {"b": "i1", "B": "u1", "h": "<i2", "H": "<u2", "i": "<i4", "I": "<u4", "f": "<f4", "d": "<f8", "n": "S4",
         "N": "S16", "Z": "S64", "c": "<i2", "C": "<u2", "e": "<i4", "E": "<u4", "L": "<i4", "M": "u1", "q": "<i8",
         "Q": "<u8"}
ARRAY_CODE_A = "a"


class ToolError(Exception):
    pass


def load(path):
    with open(path, "rb") as f:
        buf = f.read()
    size = len(buf)
    lens = [0] * 256
    lens[FMT_TYPE] = FMT_LEN
    fmts = {}
    offs = {}
    at = 0
    while at + 3 <= size:
        if buf[at : at + 2] != HEAD:
            at += 1
            continue
        kind = buf[at + 2]
        length = lens[kind]
        if length == 0 or at + length > size:
            at += 1
            continue
        if kind == FMT_TYPE:
            ty = buf[at + 3]
            name = buf[at + 5 : at + 9].rstrip(b"\0").decode()
            fmt = buf[at + 9 : at + 25].rstrip(b"\0").decode()
            cols = buf[at + 25 : at + 89].rstrip(b"\0").decode()
            fmts[ty] = (name, buf[at + 4], fmt, cols)
            lens[ty] = buf[at + 4]
        offs.setdefault(kind, []).append(at)
        at += length
    raw = np.frombuffer(buf, dtype=np.uint8)
    out = {}
    for kind, starts in offs.items():
        if kind == FMT_TYPE or kind not in fmts:
            continue
        name, length, fmt, cols = fmts[kind]
        if ARRAY_CODE_A in fmt:
            continue
        dtype = np.dtype([(c, CODES[f]) for c, f in zip(cols.split(","), fmt)])
        if dtype.itemsize != length - 3:
            continue
        starts = np.asarray(starts, dtype=np.int64)
        rows = starts[:, None] + 3 + np.arange(length - 3)[None, :]
        out[name] = np.ascontiguousarray(raw[rows]).view(dtype).reshape(-1)
    return out


def welch_phase(x, y, window_count):
    taper = np.hanning(window_count)
    cross = 0
    power_x = 0
    power_y = 0
    windows = 0
    for seg_x, seg_y in zip(x, y):
        for at in range(0, len(seg_x) - window_count + 1, window_count // 2):
            wx = np.fft.rfft((seg_x[at : at + window_count] - seg_x[at : at + window_count].mean()) * taper)
            wy = np.fft.rfft((seg_y[at : at + window_count] - seg_y[at : at + window_count].mean()) * taper)
            cross = cross + np.conj(wx) * wy
            power_x = power_x + np.abs(wx) ** 2
            power_y = power_y + np.abs(wy) ** 2
            windows += 1
    if windows == 0:
        return None
    return cross, power_x, power_y


def delay_report(x, y, rate_hz, window_count=WINDOW_COUNT):
    est = welch_phase(x, y, window_count)
    if est is None:
        return None
    cross, power_x, power_y = est
    freq_hz = np.fft.rfftfreq(window_count, 1.0 / rate_hz)
    phase_rad = np.angle(cross)
    coherence = np.abs(cross) ** 2 / (power_x * power_y)
    band = (freq_hz >= FIT_LOW_HZ) & (freq_hz <= FIT_HIGH_HZ)
    omega_rads = 2.0 * math.pi * freq_hz[band]
    weight = np.abs(cross[band])
    delay_us = -np.sum(weight * omega_rads * phase_rad[band]) / np.sum(weight * omega_rads**2) * 1e6
    lag_deg = []
    for at_hz in LAG_HZ:
        k = int(np.argmin(np.abs(freq_hz - at_hz)))
        lag_deg.append(-math.degrees(phase_rad[k]))
    return delay_us, lag_deg, float(np.mean(coherence[band]))


def runs(mask):
    edges = np.diff(np.concatenate(([0], mask.astype(np.int8), [0])))
    return list(zip(np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)))


def step_signals(log, start, stop):
    mot = log["MOT"]
    nav = log["NAV"]
    ntch = log["NTCH"]
    imu = log["IMU"]
    imu0 = imu[imu["I"] == 0]
    imu_us = imu0["TimeUS"].astype(np.int64)
    step_us = mot["TimeUS"].astype(np.int64)[start:stop]
    at = np.clip(np.searchsorted(imu_us, step_us), 0, len(imu_us) - 1)
    exact_frac = float(np.mean(imu_us[at] == step_us))
    gyro = {a: imu0["Gyr" + a][at].astype(float) for a in AXES}
    nav_rate = {a: nav["G" + a][start:stop].astype(float) for a in AXES}
    ntch_rate = {a: ntch["G" + a][start:stop].astype(float) for a in AXES}
    period_us = float(np.median(np.diff(step_us)))
    return gyro, nav_rate, ntch_rate, 1e6 / period_us, exact_frac, period_us


def report_group(label, log, spans, lines):
    parts = [step_signals(log, a, b) for a, b in spans]
    if not parts:
        lines.append(f"{label}: no armed steps")
        return
    seconds_s = sum((b - a) for a, b in spans) * parts[0][5] * 1e-6
    exact_frac = float(np.mean([p[4] for p in parts]))
    rate_hz = parts[0][3]
    lines.append(f"{label}: {sum(b - a for a, b in spans)} steps, {seconds_s:.1f} s, step rate {rate_hz:.1f} Hz, "
                 f"IMU-step exact TimeUS match {exact_frac * 100:.1f} %")
    long_parts = [p for p in parts if len(p[0]["X"]) >= WINDOW_COUNT]
    if not long_parts:
        lines.append(f"  shorter than {WINDOW_COUNT} steps: no estimate")
        return
    for name, index in (("IMU->NAV ", 1), ("IMU->NTCH", 2)):
        for a in AXES:
            r = delay_report([p[0][a] for p in long_parts], [p[index][a] for p in long_parts], rate_hz)
            lines.append(f"  M1 {name} {a}: {r[0] / 1000.0:6.3f} ms (5-20 Hz phase slope), lag at {LAG_HZ[0]:.0f} Hz "
                         f"{r[1][0]:6.1f} deg, at {LAG_HZ[1]:.0f} Hz {r[1][1]:6.1f} deg, coherence {r[2]:.2f}")


def report(path):
    log = load(path)
    for need in ("IMU", "MOT", "NAV", "NTCH"):
        if need not in log:
            raise ToolError(f"{path}: no {need} records")
    if not (len(log["MOT"]) == len(log["NAV"]) == len(log["NTCH"])):
        raise ToolError("MOT, NAV and NTCH differ in record count")
    if "DMD" not in log or len(log["DMD"]) != len(log["MOT"]):
        raise ToolError("DMD missing or not one record per MOT step")
    armed = log["MOT"]["Arm"] > 0
    thrust_n = log["DMD"]["Thr"].astype(float)
    airborne = armed & (thrust_n > AIRBORNE_FRAC * np.median(thrust_n[armed]))
    spans = runs(armed)
    lines = [f"latency: {path}", f"armed spans: {len(spans)}"]
    for n, (a, b) in enumerate(spans, 1):
        air = [(a + c, a + d) for c, d in runs(airborne[a:b])]
        t0_s = log["MOT"]["TimeUS"][a] * 1e-6
        t1_s = log["MOT"]["TimeUS"][b - 1] * 1e-6
        report_group(f"span {n} armed {t0_s:.1f}..{t1_s:.1f} s, airborne", log, air, lines)
    if len(spans) > 1:
        report_group("whole flight (airborne steps of all spans pooled)", log, runs(airborne), lines)
    mot_us = log["MOT"]["TimeUS"].astype(np.int64)
    lines.extend(m2_lines(log.get("ESC"), [(mot_us[a], mot_us[b - 1]) for a, b in spans]))
    print("\n".join(lines))
    return 0


def m2_stats(time_us, delay_us, t0_us, t1_us):
    keep = (time_us >= t0_us) & (time_us <= t1_us) & (delay_us > 0)
    d = np.sort(delay_us[keep].astype(np.int64))
    if len(d) == 0:
        return None
    rank = lambda q: int(d[min(len(d) - 1, max(0, math.ceil(q * len(d)) - 1))])
    return len(d), rank(0.50), rank(0.99), int(d[-1])


def m2_text(label, stats):
    if stats is None:
        return f"M2 {label}: no edge-stamped ESC records"
    n, p50, p99, top = stats
    f = DSHOT300_FRAME_US
    return (f"M2 {label}: edge to exchange start, {n} ESC records: p50 {p50} us, p99 {p99} us, max {top} us "
            f"(+{f} us frame: {p50 + f}, {p99 + f}, {top + f} us)")


def m2_lines(esc, spans_us):
    if esc is None or "XDly" not in esc.dtype.names:
        return ["M2: not in this log"]
    time_us = esc["TimeUS"].astype(np.int64)
    delay_us = esc["XDly"].astype(np.int64)
    out = [m2_text(f"span {n}", m2_stats(time_us, delay_us, a, b)) for n, (a, b) in enumerate(spans_us, 1)]
    if len(spans_us) > 1:
        pooled = np.zeros(len(time_us), dtype=bool)
        for a, b in spans_us:
            pooled |= (time_us >= a) & (time_us <= b)
        out.append(m2_text("whole flight", m2_stats(time_us[pooled], delay_us[pooled], 0, np.iinfo(np.int64).max)))
    return out


def synthetic(delay_us, corner_hz, rate_hz=804.0, count=65536, seed=1):
    gen = np.random.default_rng(seed)
    x = gen.standard_normal(count)
    freq_hz = np.fft.rfftfreq(count, 1.0 / rate_hz)
    response = np.exp(-2j * math.pi * freq_hz * delay_us * 1e-6) / (1.0 + 1j * freq_hz / corner_hz)
    y = np.fft.irfft(np.fft.rfft(x) * response, count)
    return x, y, rate_hz


def expected_us(delay_us, corner_hz):
    freq_hz = np.arange(FIT_LOW_HZ, FIT_HIGH_HZ, 0.1)
    omega_rads = 2.0 * math.pi * freq_hz
    weight = 1.0 / np.abs(1.0 + 1j * freq_hz / corner_hz)
    lag_rad = omega_rads * delay_us * 1e-6 + np.arctan(freq_hz / corner_hz)
    return float(np.sum(weight * omega_rads * lag_rad) / np.sum(weight * omega_rads**2) * 1e6)


def self_test():
    import unittest

    tolerance_us = 100.0

    class T(unittest.TestCase):
        def test_recovers_known_delay(self):
            for delay_us, corner_hz in ((0.0, 60.0), (1350.0, 30.0), (2600.0, 60.0), (4000.0, 1000.0)):
                x, y, rate_hz = synthetic(delay_us, corner_hz)
                got_us = delay_report([x], [y], rate_hz)[0]
                self.assertLess(abs(got_us - expected_us(delay_us, corner_hz)), tolerance_us, (delay_us, corner_hz, got_us))

        def test_wrong_delay_fails(self):
            x, y, rate_hz = synthetic(2000.0, 60.0)
            got_us = delay_report([x], [y], rate_hz)[0]
            self.assertGreater(abs(got_us - expected_us(2600.0, 60.0)), tolerance_us)

        def test_lag_in_degrees(self):
            x, y, rate_hz = synthetic(1000.0, 1000000.0)
            lag_deg = delay_report([x], [y], rate_hz)[1]
            self.assertAlmostEqual(lag_deg[0], 360.0 * 30.0 * 1e-3, delta=1.0)

        def test_short_input_has_no_estimate(self):
            self.assertIsNone(delay_report([np.zeros(100)], [np.zeros(100)], 804.0))

        def test_runs(self):
            self.assertEqual(runs(np.array([0, 1, 1, 0, 1], dtype=bool)), [(1, 3), (4, 5)])

        def test_m2_percentiles_in_the_span_without_unstamped_records(self):
            time_us = np.arange(0, 2000, 10)
            delay_us = np.concatenate((np.arange(1, 101), np.zeros(50, dtype=int), np.full(50, 9000)))
            self.assertEqual(m2_stats(time_us, delay_us, 0, 990), (100, 50, 99, 100))
            self.assertIsNone(m2_stats(time_us, delay_us, 1000, 1490))

        def test_m2_wrong_span_fails(self):
            time_us = np.arange(0, 2000, 10)
            delay_us = np.concatenate((np.arange(1, 101), np.zeros(50, dtype=int), np.full(50, 9000)))
            self.assertNotEqual(m2_stats(time_us, delay_us, 0, 1999), (100, 50, 99, 100))

        def test_m2_lines(self):
            esc = np.array([(100, 180), (200, 0), (300, 220), (900, 400)], dtype=[("TimeUS", "<u8"), ("XDly", "<u2")])
            got = m2_lines(esc, [(0, 350), (800, 1000)])
            self.assertEqual(got[0], "M2 span 1: edge to exchange start, 2 ESC records: p50 180 us, p99 220 us, max 220 us "
                                     "(+53 us frame: 233, 273, 273 us)")
            self.assertEqual(got[2], "M2 whole flight: edge to exchange start, 3 ESC records: p50 220 us, p99 400 us, max 400 us "
                                     "(+53 us frame: 273, 453, 453 us)")
            no_field = np.array([(100, 1)], dtype=[("TimeUS", "<u8"), ("Fl", "u1")])
            self.assertEqual(m2_lines(no_field, [(0, 350)]), ["M2: not in this log"])
            self.assertEqual(m2_lines(None, [(0, 350)]), ["M2: not in this log"])

    result = unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(T))
    return 0 if result.wasSuccessful() else 1


def main(argv):
    if len(argv) != 1:
        raise ToolError("usage: tools/latency.py <log.BIN> | --self-test")
    return report(argv[0])


if __name__ == "__main__":
    try:
        sys.exit(self_test() if sys.argv[1:] == ["--self-test"] else main(sys.argv[1:]))
    except ToolError as e:
        print(f"latency: ERROR: {e}", file=sys.stderr)
        sys.exit(2)
