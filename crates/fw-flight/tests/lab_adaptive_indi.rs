#![cfg(feature = "lab")]

use fw_core::calib::GRAVITY_MPS2;
use fw_flight::gnc::{Controller, NavState, RateLog, Refused, Saturation, Setpoint, ThrustTorque, Valid};
use fw_flight::hover_ref::Settings;
use fw_flight::lab::adaptive_indi::{
    AdaptiveIndi, ESTIMATE_MAX_COV, ESTIMATE_START_COV, EXCITE_NM, FORGET_FRAC, GAIN_MAX_RATIO, GAIN_MIN_RATIO, GAIN_START_RATIO,
    SETTLE_S,
};
use fw_flight::lab::ctl::{CtlContract, LawInput, TORQUE_ENVELOPE_NM, Target, TorqueLaw, admissible_torque};
use fw_flight::lab::indi::{Indi, ROTOR_ARM_M, ROTOR_MAX_HZ};
use fw_flight::lab::lqr::{K_ANGLE_NM_PER_RAD, K_LAG_RATIO, LAG_DOWN_MARV_TOML_S, LAG_UP_MARV_TOML_S};
use fw_flight::pid::CascadedPid;
use fw_flight::tuning::{Gains, Tuning};
use marv_card::{K_F, MAX_ROTOR_SPEED, MIX};

const H_S: f64 = 1.25e-3;
const SUB: usize = 5;
const POLES: f32 = 14.0;
const FS_HZ: f32 = 800.0;
const PERIOD_US: u64 = 1_250;
const CARD_GYRO_SIGMA_RADS: [f64; 3] = [1.382e-3, 1.396e-3, 2.057e-3];

fn weight_n() -> f32 {
    Settings::DEFAULT.ref_n
}

fn ground_n() -> f32 {
    Tuning::DEFAULT.ground_thrust_g * (weight_n() / GRAVITY_MPS2) * GRAVITY_MPS2
}

fn all_valid() -> Valid {
    Valid {
        tilt: true,
        heading: true,
        rates: true,
        velocity_ne: true,
        velocity_d: true,
        position_ne: true,
        position_d: true,
    }
}

const NO_LIMIT: Saturation = Saturation {
    roll: false,
    pitch: false,
    yaw: false,
    thrust_low: false,
    thrust_high: false,
};

#[derive(Clone, Copy, Debug, PartialEq)]
enum Telemetry {
    Erpm,
    Stale,
    OneLine,
    Absent,
}

struct Noise(u64);

impl Noise {
    fn unit(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
        ((self.0 >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }

    fn gauss(&mut self) -> f64 {
        let (a, b) = (self.unit(), self.unit());
        (-2.0 * a.ln()).sqrt() * (2.0 * core::f64::consts::PI * b).cos()
    }
}

struct Quad {
    inertia: [f64; 3],
    lag_up_s: f64,
    lag_down_s: f64,
    q: [f64; 4],
    w: [f64; 3],
    rotor_rads: [f64; 4],
    queued: [f32; 3],
    disturbance_nm: [f64; 3],
    limited: Saturation,
    gyro_sigma_rads: [f64; 3],
    erpm_jitter: bool,
    noise: Noise,
}

fn arm(j: usize, i: usize) -> f64 {
    f64::from(ROTOR_ARM_M[j][i])
}

impl Quad {
    fn new(scale: f64, lag_up_s: f64, lag_down_s: f64) -> Self {
        Quad::scaled([scale; 3], lag_up_s, lag_down_s)
    }

    fn card(scale: f64) -> Self {
        Quad::new(scale, f64::from(LAG_UP_MARV_TOML_S), f64::from(LAG_DOWN_MARV_TOML_S))
    }

    fn scaled(scale: [f64; 3], lag_up_s: f64, lag_down_s: f64) -> Self {
        let rotor_rads = core::array::from_fn(|i| (f64::from(MIX[i][0]) * f64::from(weight_n()) / f64::from(K_F)).sqrt());
        let nominal = fw_flight::lab::lqr::INERTIA_MARV_TOML_CAD_NM_PER_RADS2;
        Quad {
            inertia: core::array::from_fn(|j| f64::from(nominal[j]) * scale[j]),
            lag_up_s,
            lag_down_s,
            q: [1.0, 0.0, 0.0, 0.0],
            w: [0.0; 3],
            rotor_rads,
            queued: [0.0; 3],
            disturbance_nm: [0.0; 3],
            limited: NO_LIMIT,
            gyro_sigma_rads: [0.0; 3],
            erpm_jitter: false,
            noise: Noise(0x5eed_1234_abcd_0001),
        }
    }

    fn nav(&mut self, k: u64) -> NavState {
        let sigma = self.gyro_sigma_rads;
        let w = self.w;
        let rates_rads = core::array::from_fn(|j| (w[j] + if sigma[j] > 0.0 { sigma[j] * self.noise.gauss() } else { 0.0 }) as f32);
        NavState {
            t_us: 1_000_000 + k * PERIOD_US,
            attitude_quat: self.q.map(|v| v as f32),
            rates_rads,
            velocity_mps: [0.0; 3],
            position_m: [0.0; 3],
            valid: all_valid(),
            sigma: None,
        }
    }

    fn rotor_hz(&mut self) -> [Option<f32>; 4] {
        let speeds = self.rotor_rads;
        speeds.map(|w| {
            let jitter = if self.erpm_jitter { (self.noise.unit() * 3.0).floor() - 1.0 } else { 0.0 };
            let erpm = ((w / (2.0 * core::f64::consts::PI) * f64::from(POLES) * 60.0 / 2.0).round() + jitter).max(0.0) as u32;
            Some(erpm as f32 * 2.0 / (POLES * 60.0))
        })
    }

    fn rotor_torque_nm(&self) -> [f64; 3] {
        core::array::from_fn(|j| (0..4).map(|i| arm(j, i) * f64::from(K_F) * self.rotor_rads[i] * self.rotor_rads[i]).sum())
    }

    fn advance(&mut self, command_nm: [f32; 3]) {
        let applied = self.queued.map(f64::from);
        self.queued = command_nm;
        let t_max = f64::from(K_F) * f64::from(MAX_ROTOR_SPEED).powi(2);
        let wanted: [f64; 4] = core::array::from_fn(|i| {
            let m = MIX[i].map(f64::from);
            m[0] * f64::from(weight_n()) + m[1] * applied[0] + m[2] * applied[1] + m[3] * applied[2]
        });
        let thrust = wanted.map(|t| t.clamp(0.0, t_max));
        let got: [f64; 3] = core::array::from_fn(|j| (0..4).map(|i| arm(j, i) * thrust[i]).sum());
        let short = |j: usize| (got[j] - applied[j]).abs() > 1e-6;
        self.limited = Saturation {
            roll: short(0),
            pitch: short(1),
            yaw: short(2),
            ..NO_LIMIT
        };
        let target = thrust.map(|t| (t / f64::from(K_F)).sqrt());
        let dt = H_S / SUB as f64;
        let (gu, gd) = (1.0 - (-dt / self.lag_up_s).exp(), 1.0 - (-dt / self.lag_down_s).exp());
        for _ in 0..SUB {
            for (w, t) in self.rotor_rads.iter_mut().zip(target) {
                *w += if t > *w { gu } else { gd } * (t - *w);
            }
            let r = self.rotor_torque_nm();
            let tau: [f64; 3] = core::array::from_fn(|j| r[j] + self.disturbance_nm[j]);
            let [jx, jy, jz] = self.inertia;
            let [p, q, r] = self.w;
            let wdot = [
                (tau[0] - (jz - jy) * q * r) / jx,
                (tau[1] - (jx - jz) * r * p) / jy,
                (tau[2] - (jy - jx) * p * q) / jz,
            ];
            let [a, b, c, d] = self.q;
            let qdot = [
                0.5 * (-b * p - c * q - d * r),
                0.5 * (a * p + c * r - d * q),
                0.5 * (a * q - b * r + d * p),
                0.5 * (a * r + b * q - c * p),
            ];
            for (w, d) in self.w.iter_mut().zip(wdot) {
                *w += d * dt;
            }
            for (q, d) in self.q.iter_mut().zip(qdot) {
                *q += d * dt;
            }
            let n = self.q.iter().map(|v| v * v).sum::<f64>().sqrt();
            self.q = self.q.map(|v| v / n);
        }
    }

    fn angle_rad(&self, axis: usize) -> f64 {
        2.0 * self.q[axis + 1].atan2(self.q[0])
    }
}

fn contract<L: TorqueLaw>(law: L) -> CtlContract<L> {
    CtlContract::new(&Tuning::DEFAULT, FS_HZ, weight_n(), law)
}

fn tell<C: Controller>(c: &mut C, quad: &mut Quad, how: Telemetry) {
    match how {
        Telemetry::Erpm => c.set_rotor_hz(quad.rotor_hz(), true),
        Telemetry::Stale => c.set_rotor_hz([None; 4], true),
        Telemetry::OneLine => {
            let mut f = quad.rotor_hz();
            f[2] = None;
            c.set_rotor_hz(f, true);
        }
        Telemetry::Absent => {}
    }
}

fn rotation(v: [f32; 3]) -> [f32; 4] {
    let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    let s = if n > 0.0 { (n / 2.0).sin() / n } else { 0.0 };
    [(n / 2.0).cos(), s * v[0], s * v[1], s * v[2]]
}

fn about(axis: usize, angle_rad: f32) -> [f32; 4] {
    let mut v = [0.0; 3];
    v[axis] = angle_rad;
    rotation(v)
}

fn attitude(q: [f32; 4]) -> Setpoint {
    Setpoint::Attitude {
        attitude_quat: q,
        heading_rate_rads: 0.0,
        thrust_n: weight_n(),
    }
}

fn level() -> Setpoint {
    attitude([1.0, 0.0, 0.0, 0.0])
}

const SEGMENT_S: f64 = 0.25;
const EXCITE_RAD: [f32; 3] = [0.15, 0.15, 0.2];

fn mix64(n: u64) -> u64 {
    let mut x = n.wrapping_add(1).wrapping_mul(0x9e37_79b9_7f4a_7c15);
    x ^= x >> 29;
    x = x.wrapping_mul(0xbf58_476d_1ce4_e5b9);
    x ^ (x >> 32)
}

fn excitation(k: u64) -> Setpoint {
    let h = mix64(k / (SEGMENT_S / H_S) as u64);
    let v = core::array::from_fn(|j| if (h >> j) & 1 == 1 { EXCITE_RAD[j] } else { -EXCITE_RAD[j] });
    attitude(rotation(v))
}

fn fly<L: TorqueLaw>(
    c: &mut CtlContract<L>,
    quad: &mut Quad,
    ks: core::ops::Range<u64>,
    sp: impl Fn(u64) -> Setpoint,
    how: impl Fn(u64) -> Telemetry,
    mut each: impl FnMut(u64, &CtlContract<L>, &Quad, [f32; 3]),
) {
    for k in ks {
        tell(c, quad, how(k));
        let nav = quad.nav(k);
        let d = c.update(&nav, &sp(k), &quad.limited).unwrap();
        quad.advance(d.torque_nm);
        each(k, c, quad, d.torque_nm);
    }
}

fn erpm(_: u64) -> Telemetry {
    Telemetry::Erpm
}

fn steps(s: f64) -> u64 {
    (s / H_S).round() as u64
}

const SCALES: [f64; 3] = [0.75, 1.0, 1.25];
const LAGS: [(f32, f32); 3] = [(LAG_UP_MARV_TOML_S, LAG_DOWN_MARV_TOML_S), (0.03, 0.03), (0.06, 0.06)];

const CONVERGE_TOL_FRAC: f32 = 0.05;
const CONVERGE_BY_S: f64 = 4.0;
const CONVERGE_RUN_S: f64 = 10.0;

#[test]
fn under_the_excitation_profile_with_card_noise_the_estimate_reaches_the_true_effectiveness_within_5_pct_by_4_s_and_stays() {
    let mut seen = vec![format!("envelope {TORQUE_ENVELOPE_NM:?} N m, excitation gate {EXCITE_NM:?} N m")];
    for (up, down) in LAGS {
        for scale in SCALES {
            let truth = (1.0 / scale) as f32;
            let mut c = contract(AdaptiveIndi::new());
            let mut quad = Quad::new(scale, f64::from(up), f64::from(down));
            quad.gyro_sigma_rads = CARD_GYRO_SIGMA_RADS;
            quad.erpm_jitter = true;
            let mut entered: Option<f64> = None;
            let mut worst_late = [0.0f32; 3];
            fly(&mut c, &mut quad, 0..steps(CONVERGE_RUN_S), excitation, erpm, |k, c, _, _| {
                let t_s = (k + 1) as f64 * H_S;
                let err = c.law().gain_ratio().map(|g| (g - truth).abs() / truth);
                let inside = err.iter().all(|e| *e <= CONVERGE_TOL_FRAC);
                match (inside, entered) {
                    (true, None) => entered = Some(t_s),
                    (false, Some(_)) => entered = None,
                    _ => {}
                }
                if t_s >= CONVERGE_BY_S {
                    for (w, e) in worst_late.iter_mut().zip(err) {
                        *w = w.max(e);
                    }
                }
            });
            let law = c.law();
            seen.push(format!(
                "lag {up}/{down} inertia x{scale}: true ratio {truth:.4}, estimate {:?} after {CONVERGE_RUN_S} s, inside {:.0} % from {:?} s, worst error after {CONVERGE_BY_S} s {:?} %, adapt steps {:?}, cov {:?}",
                law.gain_ratio(),
                100.0 * CONVERGE_TOL_FRAC,
                entered,
                worst_late.map(|w| 100.0 * w),
                law.adapt_steps(),
                law.estimate_cov()
            ));
            assert_eq!(c.fallbacks(), 0);
            assert!(entered.is_some_and(|t| t <= CONVERGE_BY_S), "{}", seen.join("\n"));
            assert!(worst_late.iter().all(|w| *w <= CONVERGE_TOL_FRAC), "{}", seen.join("\n"));
        }
    }
    println!("{}", seen.join("\n"));
}

const STEP_RAD: f32 = 0.2;
const ADAPT_S: f64 = 5.0;
const LEVEL_S: f64 = 1.5;
const STEP_S: f64 = 3.0;
const RISE_ROLL_PITCH_S: (f64, f64) = (0.15, 0.26);
const OVERSHOOT_ROLL_PITCH_FRAC: f64 = 0.06;
const SETTLE_ROLL_PITCH_S: f64 = 0.6;
const RISE_YAW_S: (f64, f64) = (0.40, 0.58);
const OVERSHOOT_YAW_FRAC: f64 = 0.03;
const SETTLE_YAW_S: f64 = 1.1;
const ADAPTED_SPREAD_MAX_FRAC: f64 = 0.05;
const ADAPTED_OF_PLAIN_SPREAD_RATIO: f64 = 0.4;

struct Response {
    rise_s: f64,
    overshoot_frac: f64,
    settle_s: f64,
}

fn adapted_step<L: TorqueLaw>(law: L, axis: usize, scale: f64, up: f64, down: f64) -> (Response, CtlContract<L>) {
    let mut c = contract(law);
    let mut quad = Quad::new(scale, up, down);
    let (a, l) = (steps(ADAPT_S), steps(ADAPT_S + LEVEL_S));
    let end = steps(ADAPT_S + LEVEL_S + STEP_S);
    let sp = move |k: u64| match k {
        k if k < a => excitation(k),
        k if k < l => level(),
        _ => attitude(about(axis, STEP_RAD)),
    };
    let mut y = Vec::new();
    let mut start = 0.0;
    fly(&mut c, &mut quad, 0..end, sp, erpm, |k, _, quad, _| {
        if k + 1 == l {
            start = quad.angle_rad(axis);
        }
        if k >= l {
            y.push(quad.angle_rad(axis) - start);
        }
    });
    assert_eq!(c.fallbacks(), 0);
    let target = f64::from(STEP_RAD) - start;
    let first = |frac: f64| y.iter().position(|v| *v >= frac * target).map(|i| (i + 1) as f64 * H_S);
    let peak = y.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let r = Response {
        rise_s: first(0.9).unwrap_or(f64::INFINITY) - first(0.1).unwrap_or(0.0),
        overshoot_frac: (peak - target) / target,
        settle_s: y.iter().rposition(|v| (v - target).abs() > 0.02 * target).map_or(0.0, |i| (i + 2) as f64 * H_S),
    };
    (r, c)
}

fn spread(v: &[f64]) -> f64 {
    let lo = v.iter().copied().fold(f64::INFINITY, f64::min);
    (v.iter().copied().fold(0.0, f64::max) - lo) / lo
}

#[test]
fn after_adaptation_the_0_2_rad_step_rise_spread_over_inertia_is_at_most_5_pct_and_0_4_of_the_plain_indi() {
    let mut seen = Vec::new();
    for axis in 0..3 {
        let (rise, over, settle) = if axis < 2 {
            (RISE_ROLL_PITCH_S, OVERSHOOT_ROLL_PITCH_FRAC, SETTLE_ROLL_PITCH_S)
        } else {
            (RISE_YAW_S, OVERSHOOT_YAW_FRAC, SETTLE_YAW_S)
        };
        for (up, down) in LAGS {
            let (up, down) = (f64::from(up), f64::from(down));
            let (mut adaptive, mut plain) = (Vec::new(), Vec::new());
            for scale in SCALES {
                let (r, c) = adapted_step(AdaptiveIndi::new(), axis, scale, up, down);
                let (p, _) = adapted_step(Indi::new(), axis, scale, up, down);
                seen.push(format!(
                    "axis {axis} lag {up}/{down} inertia x{scale}: adaptive rise {:.4} s overshoot {:.2} % settle {:.3} s estimate {:.3} (true {:.3}) | plain INDI rise {:.4} s overshoot {:.2} %",
                    r.rise_s,
                    100.0 * r.overshoot_frac,
                    r.settle_s,
                    c.law().gain_ratio()[axis],
                    1.0 / scale,
                    p.rise_s,
                    100.0 * p.overshoot_frac
                ));
                assert!(rise.0 <= r.rise_s && r.rise_s <= rise.1, "{}", seen.join("\n"));
                assert!(r.overshoot_frac <= over, "{}", seen.join("\n"));
                assert!(r.settle_s <= settle, "{}", seen.join("\n"));
                adaptive.push(r.rise_s);
                plain.push(p.rise_s);
            }
            let (sa, sp) = (spread(&adaptive), spread(&plain));
            seen.push(format!("axis {axis} lag {up}/{down}: rise spread over inertia adaptive {:.2} % plain INDI {:.2} %", 100.0 * sa, 100.0 * sp));
            assert!(sa <= ADAPTED_SPREAD_MAX_FRAC, "{}", seen.join("\n"));
            assert!(sa <= ADAPTED_OF_PLAIN_SPREAD_RATIO * sp, "{}", seen.join("\n"));
        }
    }
    println!("{}", seen.join("\n"));
}

const HOVER_S: f64 = 60.0;
const QUIET_S: f64 = 2.0;

#[test]
fn hovering_with_card_gyro_noise_and_erpm_jitter_for_60_s_the_estimate_does_not_move() {
    let mut seen = Vec::new();
    for scale in SCALES {
        for adapted_first in [false, true] {
            let mut c = contract(AdaptiveIndi::new());
            let mut quad = Quad::card(scale);
            quad.gyro_sigma_rads = CARD_GYRO_SIGMA_RADS;
            quad.erpm_jitter = true;
            let a = if adapted_first { steps(ADAPT_S) } else { 0 };
            let q = a + steps(QUIET_S);
            let end = q + steps(HOVER_S);
            let sp = move |k: u64| if k < a { excitation(k) } else { level() };
            let (mut before, mut steps_before) = ([0.0f32; 3], [0u32; 3]);
            let mut worst_rad: f64 = 0.0;
            fly(&mut c, &mut quad, 0..end, sp, erpm, |k, c, quad, _| {
                if k + 1 == q {
                    before = c.law().gain_ratio();
                    steps_before = c.law().adapt_steps();
                }
                if k >= q {
                    worst_rad = worst_rad.max((0..3).map(|j| quad.angle_rad(j).abs()).fold(0.0, f64::max));
                }
            });
            let law = c.law();
            let moved = law.gain_ratio().iter().zip(before).map(|(g, b)| (g - b).abs()).fold(0.0, f32::max);
            let updates: Vec<u32> = law.adapt_steps().iter().zip(steps_before).map(|(n, b)| n - b).collect();
            seen.push(format!(
                "inertia x{scale} adapted first {adapted_first}: estimate {:?} -> {:?}, largest move {moved:.2e}, updates in the 60 s {updates:?}, worst attitude {worst_rad:.2e} rad",
                before,
                law.gain_ratio()
            ));
            assert!(law.adapting(), "{}", seen.join("\n"));
            assert!(updates.iter().all(|n| *n == 0), "{}", seen.join("\n"));
            assert_eq!(law.gain_ratio().map(f32::to_bits), before.map(f32::to_bits), "{}", seen.join("\n"));
            if !adapted_first {
                assert_eq!(law.gain_ratio(), [GAIN_START_RATIO; 3], "{}", seen.join("\n"));
            }
        }
    }
    println!("{}", seen.join("\n"));
}

const BOUND_SCALES: [f64; 2] = [3.0, 0.4];

#[test]
fn an_effectiveness_outside_50_pct_of_nominal_pins_the_estimate_at_its_bound_and_never_past_it() {
    let mut seen = Vec::new();
    for scale in BOUND_SCALES {
        let mut c = contract(AdaptiveIndi::new());
        let mut quad = Quad::card(scale);
        let (mut lo, mut hi) = (f32::INFINITY, f32::NEG_INFINITY);
        fly(&mut c, &mut quad, 0..steps(CONVERGE_RUN_S), excitation, erpm, |_, c, _, _| {
            for g in c.law().gain_ratio() {
                lo = lo.min(g);
                hi = hi.max(g);
            }
        });
        let bound = if scale > 1.0 { GAIN_MIN_RATIO } else { GAIN_MAX_RATIO };
        let law = c.law();
        seen.push(format!("inertia x{scale}: true ratio {:.3}, estimate {:?}, range seen {lo}..{hi}, fallbacks {}", 1.0 / scale, law.gain_ratio(), c.fallbacks()));
        assert!(GAIN_MIN_RATIO <= lo && hi <= GAIN_MAX_RATIO, "{}", seen.join("\n"));
        assert!(law.gain_ratio()[..2].iter().all(|g| *g == bound), "{}", seen.join("\n"));
        assert!(law.adapt_steps().iter().all(|n| *n > 100), "{}", seen.join("\n"));
    }
    println!("{}", seen.join("\n"));
}

const DISTURBANCE_RESIDUAL_RAD: f64 = 1e-3;
const DISTURBANCE_PEAK_OF_LQR_OFFSET_FRAC: f64 = 0.8;
const DISTURBANCE_DRIFT_FRAC: f32 = 0.05;

#[test]
fn a_constant_disturbance_torque_is_rejected_and_moves_the_estimate_at_most_5_pct() {
    let mut seen = Vec::new();
    for how in [Telemetry::Erpm, Telemetry::Absent] {
        for scale in SCALES {
            for (axis, d_nm) in [(0usize, 0.05f64), (1, -0.05), (2, 0.01)] {
                let mut c = contract(AdaptiveIndi::new());
                let mut quad = Quad::card(scale);
                let a = steps(ADAPT_S);
                let on = a + steps(1.0);
                let off = on + steps(4.0);
                let end = off + steps(2.5);
                let lqr_offset = d_nm * (1.0 + f64::from(K_LAG_RATIO[axis])) / f64::from(K_ANGLE_NM_PER_RAD[axis]);
                let (mut peak, mut held): (f64, f64) = (0.0, 0.0);
                let mut before = [0.0f32; 3];
                let mut drift: f32 = 0.0;
                let sp = move |k: u64| if k < a { excitation(k) } else { level() };
                let tel = move |k: u64| if k < a { Telemetry::Erpm } else { how };
                for k in 0..end {
                    quad.disturbance_nm[axis] = if (on..off).contains(&k) { d_nm } else { 0.0 };
                    tell(&mut c, &mut quad, tel(k));
                    let nav = quad.nav(k);
                    let out = c.update(&nav, &sp(k), &quad.limited).unwrap();
                    quad.advance(out.torque_nm);
                    if k + 1 == on {
                        before = c.law().gain_ratio();
                    }
                    if k >= on {
                        let e = quad.angle_rad(axis);
                        peak = peak.max(e.abs());
                        if off - steps(0.1) <= k && k < off {
                            held = held.max(e.abs());
                        }
                        drift = drift.max(c.law().gain_ratio().iter().zip(before).map(|(g, b)| (g - b).abs() / b).fold(0.0, f32::max));
                    }
                }
                let last = quad.angle_rad(axis).abs();
                seen.push(format!(
                    "{how:?} inertia x{scale} axis {axis} d {d_nm} N m: residual {held:.2e} rad, peak {peak:.4} rad, after removal {last:.2e} rad, LQR offset {lqr_offset:.4} rad, estimate drift {:.3} %",
                    100.0 * drift
                ));
                assert!(held <= DISTURBANCE_RESIDUAL_RAD, "{}", seen.join("\n"));
                assert!(last <= DISTURBANCE_RESIDUAL_RAD, "{}", seen.join("\n"));
                assert!(peak <= DISTURBANCE_PEAK_OF_LQR_OFFSET_FRAC * lqr_offset.abs(), "{}", seen.join("\n"));
                assert!(drift <= DISTURBANCE_DRIFT_FRAC, "{}", seen.join("\n"));
                assert_eq!(c.fallbacks(), 0);
            }
        }
    }
    println!("{}", seen.join("\n"));
}

const FALLBACK_TRACK_RAD: f64 = 5e-3;
const SWITCH_JUMP_NM: f32 = 0.01;

struct Fallback {
    angles: Vec<[f64; 3]>,
    flags: Vec<bool>,
    ratios: Vec<[f32; 3]>,
    counts: Vec<[u32; 3]>,
    jump_nm: f32,
    c: CtlContract<AdaptiveIndi>,
}

fn fallback_run(window: core::ops::Range<u64>, how: Telemetry) -> Fallback {
    let mut c = contract(AdaptiveIndi::new());
    let mut quad = Quad::card(1.25);
    let (a, l) = (steps(ADAPT_S), steps(ADAPT_S + LEVEL_S));
    let back = l + steps(1.0);
    let (mut angles, mut flags, mut ratios, mut counts) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    let mut prev = [0.0f32; 3];
    let mut jump_nm: f32 = 0.0;
    let (ws, we) = (window.start, window.end);
    let sp = move |k: u64| match k {
        k if k < a => excitation(k),
        k if k < l || k >= back => level(),
        _ => attitude(about(0, STEP_RAD)),
    };
    let tel = move |k: u64| if (ws..we).contains(&k) { how } else { Telemetry::Erpm };
    fly(&mut c, &mut quad, 0..back + steps(1.0), sp, tel, |k, c, quad, torque_nm| {
        if k == ws || k == we {
            jump_nm = jump_nm.max(torque_nm.iter().zip(prev).map(|(x, y)| (x - y).abs()).fold(0.0, f32::max));
        }
        prev = torque_nm;
        angles.push([0, 1, 2].map(|j| quad.angle_rad(j)));
        flags.push(c.law().on_model());
        ratios.push(c.law().gain_ratio());
        counts.push(c.law().adapt_steps());
    });
    Fallback {
        angles,
        flags,
        ratios,
        counts,
        jump_nm,
        c,
    }
}

#[test]
fn stale_erpm_switches_to_the_lag_model_freezes_the_estimate_and_adaptation_resumes_after_the_settle_time() {
    let l = steps(ADAPT_S + LEVEL_S);
    let reference = fallback_run(0..0, Telemetry::Erpm);
    assert_eq!((reference.c.law().model_entries(), reference.c.law().model_steps()), (0, 0));
    assert!(reference.flags[1..].iter().all(|f| !f));
    let window = l + 80..l + 480;
    let settle = steps(f64::from(SETTLE_S));
    let ref_moves = reference.counts[window.end as usize][0] - reference.counts[window.start as usize - 1][0];
    println!("all-eRPM run: roll updates over the window {ref_moves}, estimate at its start {:?}", reference.ratios[window.start as usize]);
    assert!(ref_moves > 50, "the window must be one where the all-eRPM run adapts");
    for how in [Telemetry::Stale, Telemetry::OneLine, Telemetry::Absent] {
        let r = fallback_run(window.clone(), how);
        for (k, f) in r.flags.iter().enumerate().skip(1) {
            assert_eq!(*f, window.contains(&(k as u64)), "{how:?} step {k}");
        }
        let frozen = window.start as usize - 1..(window.end + settle) as usize;
        for k in frozen.clone() {
            assert_eq!(r.counts[k], r.counts[frozen.start], "{how:?} step {k}: adapted on the model or before the settle time");
            assert_eq!(r.ratios[k].map(f32::to_bits), r.ratios[frozen.start].map(f32::to_bits), "{how:?} step {k}");
        }
        let resumed = r.counts.last().unwrap()[0] - r.counts[frozen.end][0];
        assert_eq!(r.c.law().model_entries(), 1, "{how:?}");
        assert_eq!(r.c.law().model_steps(), (window.end - window.start) as u32, "{how:?}");
        assert_eq!(r.c.fallbacks(), 0);
        let worst = r.angles.iter().zip(&reference.angles).flat_map(|(x, y)| x.iter().zip(y).map(|(p, q)| (p - q).abs())).fold(0.0, f64::max);
        println!("{how:?}: worst attitude difference to the all-eRPM run {worst:.2e} rad, largest torque change at a switch {:.2e} N m, roll updates after the freeze {resumed}", r.jump_nm);
        assert!(worst <= FALLBACK_TRACK_RAD, "{how:?}: {worst}");
        assert!(r.jump_nm <= SWITCH_JUMP_NM, "{how:?}: {}", r.jump_nm);
        assert!(resumed > 50, "{how:?}: adaptation did not resume");
    }
}

const SAME_AS_INDI_NM: f32 = 1e-6;

#[test]
fn without_adaptation_the_law_is_the_plain_indi_to_rounding_on_both_paths() {
    for how in [Telemetry::Absent, Telemetry::Erpm] {
        let mut a = contract(AdaptiveIndi::new());
        let mut b = contract(Indi::new());
        let mut quad = Quad::card(1.0);
        let sp = attitude(about(1, STEP_RAD));
        let mut worst: f32 = 0.0;
        let mut compared = 0;
        for k in 0..steps(1.0) {
            let f = quad.rotor_hz();
            if how == Telemetry::Erpm {
                a.set_rotor_hz(f, true);
                b.set_rotor_hz(f, true);
            }
            let nav = quad.nav(k);
            let da = a.update(&nav, &sp, &quad.limited).unwrap();
            let db = b.update(&nav, &sp, &quad.limited).unwrap();
            quad.advance(db.torque_nm);
            if a.law().adapt_steps() != [0; 3] {
                break;
            }
            compared += 1;
            worst = worst.max(da.torque_nm.iter().zip(db.torque_nm).map(|(x, y)| (x - y).abs()).fold(0.0, f32::max));
            assert_eq!(a.law().on_model(), b.law().on_model());
            assert_eq!((a.law().model_entries(), a.law().model_steps()), (b.law().model_entries(), b.law().model_steps()));
        }
        println!("{how:?}: worst torque difference to the INDI over {compared} steps before the first update {worst:.2e} N m");
        assert!(compared >= 80, "{how:?}: {compared}");
        assert!(worst <= SAME_AS_INDI_NM, "{how:?}: {worst}");
    }
}

fn law_input<'a>(nav: &'a NavState, rates_rads: [f32; 3], limited: Saturation, below_ground: bool) -> LawInput<'a> {
    LawInput {
        target: Target::Rates {
            rates_rads: [4.0, -3.0, 1.0],
        },
        nav,
        rates_rads,
        dt_s: 1.25e-3,
        limited,
        below_ground,
        pid_torque_nm: [0.0; 3],
    }
}

#[test]
fn below_ground_thrust_or_on_a_limited_axis_the_estimate_is_frozen() {
    let mut seen = Vec::new();
    for (ground, limited) in [(true, NO_LIMIT), (false, Saturation { roll: true, pitch: true, yaw: true, ..NO_LIMIT })] {
        let mut c = contract(AdaptiveIndi::new());
        let mut quad = Quad::card(1.25);
        let ks = 0..steps(CONVERGE_RUN_S);
        for k in ks {
            tell(&mut c, &mut quad, Telemetry::Erpm);
            let nav = quad.nav(k);
            let sp = match excitation(k) {
                Setpoint::Attitude { attitude_quat, .. } if ground => Setpoint::Attitude {
                    attitude_quat,
                    heading_rate_rads: 0.0,
                    thrust_n: 0.5 * ground_n(),
                },
                s => s,
            };
            let out = c.update(&nav, &sp, &limited).unwrap();
            quad.advance(out.torque_nm);
        }
        let law = c.law();
        seen.push(format!("ground {ground} limited {limited:?}: estimate {:?} updates {:?}", law.gain_ratio(), law.adapt_steps()));
        assert_eq!(law.adapt_steps(), [0; 3], "{}", seen.join("\n"));
        assert_eq!(law.gain_ratio(), [GAIN_START_RATIO; 3], "{}", seen.join("\n"));
        assert!(!ground || !law.adapting(), "{}", seen.join("\n"));
    }
    let nav = Quad::card(1.0).nav(0);
    let mut law = AdaptiveIndi::new();
    for k in 0..300 {
        law.set_rotor_hz([Some(150.0), Some(140.0), Some(130.0), Some(160.0)], true);
        let out = law.torque_nm(&law_input(&nav, [0.0; 3], NO_LIMIT, true));
        assert_eq!((law.feedback_nm(), law.lag_state_nm()), ([0.0; 3], [0.0; 3]), "step {k}");
        assert!(out[0] > 0.0 && out[1] < 0.0 && out[2] > 0.0, "step {k}: {out:?}");
    }
    println!("{}", seen.join("\n"));
}

struct Rng(u32);

impl Rng {
    fn unit(&mut self) -> f32 {
        self.0 = self.0.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        (self.0 >> 8) as f32 / (1u32 << 24) as f32 * 2.0 - 1.0
    }

    fn bit(&mut self, one_in: u32) -> bool {
        self.0 = self.0.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        (self.0 >> 16).is_multiple_of(one_in)
    }

    fn quat(&mut self, tilt: f32) -> [f32; 4] {
        rotation([tilt * self.unit(), tilt * self.unit(), 3.0 * self.unit()])
    }
}

#[test]
fn the_estimate_and_its_covariance_stay_finite_and_inside_their_bounds_and_the_torque_in_the_envelope_for_any_input() {
    let mut law = AdaptiveIndi::new();
    let mut r = Rng(99);
    let flip = [0.0, 1.0, 0.0, 0.0];
    let mut nonfinite_in = 0;
    for k in 0..60_000u64 {
        let poison = k % 997 == 500;
        let mut nav = NavState {
            attitude_quat: if k % 3 == 0 { flip } else { r.quat(3.0) },
            ..Quad::card(1.0).nav(k)
        };
        if poison {
            nav.rates_rads[0] = f32::NAN;
        }
        let target = if k % 2 == 0 {
            Target::Attitude {
                attitude_quat: r.quat(3.0),
                rates_ff_rads: [r.unit() * 50.0, r.unit() * 50.0, r.unit() * 50.0],
            }
        } else {
            Target::Rates {
                rates_rads: [r.unit() * 1e3, r.unit() * 1e3, r.unit() * 1e3],
            }
        };
        if !(k % 3_000 >= 1_000 && k % 3_000 < 1_300 && r.bit(2)) {
            law.set_rotor_hz(core::array::from_fn(|_| Some(ROTOR_MAX_HZ * (0.5 + 0.5 * r.unit()))), true);
        }
        let mut rates_rads = [r.unit() * 1e3, r.unit() * 1e3, r.unit() * 1e3];
        if poison {
            rates_rads[1] = f32::INFINITY;
        }
        let input = LawInput {
            target,
            nav: &nav,
            rates_rads,
            dt_s: match k % 7 {
                0 => 0.0,
                1 => 5e-3,
                _ => 1.25e-3,
            },
            limited: Saturation {
                roll: r.bit(4),
                pitch: r.bit(4),
                yaw: r.bit(4),
                ..NO_LIMIT
            },
            below_ground: k % 4_000 < 200 && r.bit(2),
            pid_torque_nm: [0.0; 3],
        };
        let out = law.torque_nm(&input);
        if poison {
            nonfinite_in += 1;
            law.reset();
            continue;
        }
        assert!(admissible_torque(&out), "step {k}: {out:?}");
        for g in law.gain_ratio() {
            assert!((GAIN_MIN_RATIO..=GAIN_MAX_RATIO).contains(&g), "step {k}: {g}");
        }
        for p in law.estimate_cov() {
            assert!((0.0..=ESTIMATE_MAX_COV).contains(&p), "step {k}: {p}");
        }
        for v in [law.feedback_nm(), law.model_nm(), law.lag_state_nm(), law.filtered_torque_nm()] {
            assert!(v.iter().zip(TORQUE_ENVELOPE_NM).all(|(x, e)| x.abs() <= e), "step {k}: {v:?}");
        }
    }
    let n = law.adapt_steps();
    println!("updates {n:?}, estimate {:?}, cov {:?}, poisoned steps {nonfinite_in}", law.gain_ratio(), law.estimate_cov());
    assert!(n.iter().all(|c| *c > 1_000), "the fuzz must exercise the update: {n:?}");
}

#[test]
fn a_non_finite_rate_never_enters_the_estimate() {
    let nav = Quad::card(1.0).nav(0);
    let mut law = AdaptiveIndi::new();
    let mut r = Rng(7);
    let mut count = 0;
    for k in 0..4_000 {
        law.set_rotor_hz(core::array::from_fn(|_| Some(150.0 + 60.0 * r.unit())), true);
        let mut rates = [r.unit() * 5.0, r.unit() * 5.0, r.unit() * 5.0];
        if k % 200 == 199 {
            rates = [f32::NAN, f32::INFINITY, f32::NEG_INFINITY];
        }
        let before = (law.gain_ratio(), law.estimate_cov());
        law.torque_nm(&law_input(&nav, rates, NO_LIMIT, false));
        assert!(law.gain_ratio().iter().chain(&law.estimate_cov()).all(|v| v.is_finite()), "step {k}");
        if k % 200 == 199 {
            assert_eq!(before, (law.gain_ratio(), law.estimate_cov()), "step {k}");
            count += 1;
            law.reset();
        }
    }
    assert!(count >= 20 && law.adapt_steps().iter().all(|n| *n > 0), "{:?}", law.adapt_steps());
}

#[test]
fn the_design_constants_are_the_stated_ones() {
    assert_eq!((GAIN_MIN_RATIO, GAIN_START_RATIO, GAIN_MAX_RATIO), (0.5, 1.0, 1.5));
    const { assert!(0.99 < FORGET_FRAC && FORGET_FRAC < 1.0) };
    const { assert!(0.0 < ESTIMATE_START_COV && ESTIMATE_START_COV <= ESTIMATE_MAX_COV) };
    assert_eq!(EXCITE_NM, [2e-3, 2e-3, 1e-3]);
    let fresh = AdaptiveIndi::new();
    assert_eq!((fresh.gain_ratio(), fresh.estimate_cov(), fresh.adapt_steps()), ([1.0; 3], [ESTIMATE_START_COV; 3], [0; 3]));
    assert!(fresh.on_model() && !fresh.adapting());
}

#[derive(Clone, Copy, Debug)]
struct Step {
    nav: NavState,
    sp: Setpoint,
    limited: Saturation,
    rotor: Option<[Option<f32>; 4]>,
    gains: bool,
    thrust_ref: bool,
    reset: bool,
}

fn script() -> Vec<Step> {
    let mut r = Rng(0x2468_ace0);
    let mut t_us = 1_000_000u64;
    let mut out = Vec::new();
    for k in 0..4_000usize {
        t_us += match k % 397 {
            100 => 20_000,
            200 => 0,
            _ => PERIOD_US,
        };
        let nav = NavState {
            t_us,
            attitude_quat: r.quat(0.4),
            rates_rads: [r.unit() * 2.0, r.unit() * 2.0, r.unit()],
            velocity_mps: [r.unit(), r.unit(), r.unit() * 0.5],
            position_m: [r.unit() * 3.0, r.unit() * 3.0, -2.0 + r.unit()],
            valid: all_valid(),
            sigma: None,
        };
        let thrust_n = 7.0 + 7.0 * r.unit();
        let sp = match (k / 250) % 5 {
            0 => Setpoint::Rates {
                rates_rads: [r.unit() * 3.0, r.unit() * 3.0, r.unit()],
                thrust_n,
            },
            1 => Setpoint::Attitude {
                attitude_quat: r.quat(0.5),
                heading_rate_rads: r.unit(),
                thrust_n,
            },
            2 => Setpoint::Altitude {
                attitude_quat: r.quat(0.5),
                heading_rate_rads: r.unit(),
                down_m: -2.0 + r.unit() * 3.0,
                velocity_d_mps: r.unit(),
            },
            3 => Setpoint::Position {
                position_m: [r.unit() * 4.0, r.unit() * 4.0, -2.0 + r.unit()],
                velocity_mps: [r.unit(), r.unit(), r.unit() * 0.5],
                heading_rad: r.unit() * 3.0,
                heading_rate_rads: r.unit() * 0.5,
                accel_d_mps2: r.unit(),
                accel_ne_mps2: [r.unit(), r.unit()],
            },
            _ if r.bit(3) => Setpoint::Waypoint {
                position_m: [1.0, 2.0, -3.0],
                heading_rad: 0.5,
            },
            _ => Setpoint::Rates {
                rates_rads: [0.0; 3],
                thrust_n,
            },
        };
        let limited = Saturation {
            roll: r.bit(5),
            pitch: r.bit(5),
            yaw: r.bit(4),
            thrust_low: r.bit(7),
            thrust_high: r.bit(7),
        };
        let rotor = match (k / 300) % 3 {
            0 | 1 if !r.bit(10) => Some(core::array::from_fn(|_| Some(150.0 + 60.0 * r.unit()))),
            0 => Some([Some(140.0), None, Some(150.0), Some(160.0)]),
            _ => None,
        };
        out.push(Step {
            nav,
            sp,
            limited,
            rotor,
            gains: k == 600,
            thrust_ref: k == 1_100,
            reset: k == 1_400 || k == 3_000,
        });
    }
    out
}

fn act<C: Controller>(c: &mut C, s: &Step) {
    if s.gains {
        c.set_gains(&Gains::MIN);
    }
    if s.thrust_ref {
        c.set_thrust_ref(10.5, 2.2);
    }
    if s.reset {
        c.reset();
    }
    if let Some(f) = s.rotor {
        c.set_rotor_hz(f, true);
    }
}

fn thrust_bits(d: &Result<ThrustTorque, Refused>) -> Option<u32> {
    d.as_ref().ok().map(|t| t.thrust_n.to_bits())
}

fn bits3(v: [f32; 3]) -> [u32; 3] {
    v.map(f32::to_bits)
}

fn same_frame(a: &RateLog, b: &RateLog) -> bool {
    bits3(a.target_rads) == bits3(b.target_rads)
        && bits3(a.rate_rads) == bits3(b.rate_rads)
        && a.f1_hz.map(f32::to_bits) == b.f1_hz.map(f32::to_bits)
        && a.on == b.on
}

fn pid() -> CascadedPid {
    CascadedPid::new(&Tuning::DEFAULT, FS_HZ, weight_n())
}

#[test]
fn contract_thrust_and_refusals_are_the_pids_bit_for_bit_with_the_adaptive_indi_inside() {
    let mut bare = pid();
    let mut c = contract(AdaptiveIndi::new());
    let (mut refused, mut differ, mut ground, mut air, mut measured) = (0, 0, 0, 0, 0);
    let mut ground_thrust_n = ground_n();
    for (k, s) in script().iter().enumerate() {
        act(&mut bare, s);
        act(&mut c, s);
        if s.thrust_ref {
            ground_thrust_n = Tuning::DEFAULT.ground_thrust_g * (10.5 / GRAVITY_MPS2) * GRAVITY_MPS2;
        }
        let p = bare.update(&s.nav, &s.sp, &s.limited);
        let d = c.update(&s.nav, &s.sp, &s.limited);
        assert_eq!(d.is_err(), p.is_err(), "step {k}");
        assert_eq!(thrust_bits(&d), thrust_bits(&p), "step {k}");
        assert!(same_frame(&c.rate_log(), &bare.rate_log()), "step {k}");
        assert_eq!(c.attitude_setpoint_quat().map(f32::to_bits), bare.attitude_setpoint_quat().map(f32::to_bits), "step {k}");
        match (&d, &p) {
            (Ok(d), Ok(p)) => {
                assert!(admissible_torque(&d.torque_nm), "step {k}: {d:?}");
                assert_eq!(bits3(c.rate_log().p_nm), bits3(d.torque_nm), "step {k}");
                differ += usize::from(bits3(d.torque_nm) != bits3(p.torque_nm));
                measured += usize::from(!c.law().on_model());
                if p.thrust_n < ground_thrust_n {
                    ground += 1;
                } else {
                    air += 1;
                }
            }
            _ => refused += 1,
        }
        for g in c.law().gain_ratio() {
            assert!((GAIN_MIN_RATIO..=GAIN_MAX_RATIO).contains(&g), "step {k}: {g}");
        }
    }
    let law = c.law();
    assert_eq!(c.fallbacks(), 0);
    println!(
        "refused {refused} differ {differ} ground {ground} air {air} measured {measured} model steps {} entries {} updates {:?}",
        law.model_steps(),
        law.model_entries(),
        law.adapt_steps()
    );
    assert!(refused > 50 && differ > 3_000 && ground > 100 && air > 1_000, "refused {refused} differ {differ} ground {ground} air {air}");
    assert!(measured > 1_000 && law.model_steps() > 1_000 && law.model_entries() > 10);
}

#[test]
fn contract_a_non_finite_torque_gives_the_pid_torque_latched_until_reset_and_the_law_restarts_clean() {
    let mut bare = pid();
    let mut c = contract(AdaptiveIndi::new());
    let mut quad = Quad::card(1.25);
    let mut k = 0u64;
    let mut step = |c: &mut CtlContract<AdaptiveIndi>, bare: &mut CascadedPid, poison: bool, quad: &mut Quad| {
        k += 1;
        let mut nav = quad.nav(k);
        if poison {
            nav.rates_rads[1] = f32::NAN;
        }
        let f = quad.rotor_hz();
        c.set_rotor_hz(f, true);
        bare.set_rotor_hz(f, true);
        let sp = excitation(k);
        let d = c.update(&nav, &sp, &quad.limited);
        let p = bare.update(&nav, &sp, &quad.limited);
        let applied = d.map_or([0.0; 3], |d| d.torque_nm);
        quad.advance(if applied.iter().all(|t| t.is_finite()) { applied } else { [0.0; 3] });
        (d, p)
    };
    for _ in 0..steps(2.0) {
        let (d, _) = step(&mut c, &mut bare, false, &mut quad);
        assert!(d.is_ok());
    }
    assert!(!c.fallen_back());
    assert!(c.law().adapt_steps().iter().all(|n| *n > 0), "{:?}", c.law().adapt_steps());
    let (d, p) = step(&mut c, &mut bare, true, &mut quad);
    let (d, p) = (d.expect("the PID answered, so the contract answers"), p.unwrap());
    assert!(c.fallen_back());
    assert_eq!(c.fallbacks(), 1);
    assert_eq!(bits3(d.torque_nm), bits3(p.torque_nm));
    assert!(c.law().gain_ratio().iter().all(|g| g.is_finite()));
    let state = |l: &AdaptiveIndi| {
        format!(
            "{:?}",
            (
                l.accel_nm(),
                l.filtered_torque_nm(),
                l.feedback_nm(),
                l.lag_state_nm(),
                l.model_nm(),
                l.gain_ratio(),
                l.estimate_cov(),
                l.adapt_steps(),
                l.model_steps(),
                l.on_model(),
                l.adapting()
            )
        )
    };
    let frozen = state(c.law());
    for n in 0..100 {
        let (d, p) = step(&mut c, &mut bare, false, &mut quad);
        let (d, p) = (d.unwrap(), p.unwrap());
        assert_eq!(bits3(d.torque_nm), bits3(p.torque_nm), "latched step {n}: not the PID torque");
        assert_eq!(d.thrust_n.to_bits(), p.thrust_n.to_bits());
        assert!(c.fallen_back());
        assert_eq!(state(c.law()), frozen, "the law ran while latched");
    }
    c.reset();
    bare.reset();
    assert!(!c.fallen_back());
    assert_eq!(c.fallbacks(), 1);
    let mut fresh = contract(AdaptiveIndi::new());
    let mut qa = Quad::card(1.25);
    let mut qb = Quad::card(1.25);
    for n in 0..steps(2.0) {
        let (fa, fb) = (qa.rotor_hz(), qb.rotor_hz());
        c.set_rotor_hz(fa, true);
        fresh.set_rotor_hz(fb, true);
        let (na, nb) = (qa.nav(10_000 + n), qb.nav(10_000 + n));
        let a = c.update(&na, &excitation(n), &qa.limited).unwrap();
        let b = fresh.update(&nb, &excitation(n), &qb.limited).unwrap();
        assert_eq!(bits3(a.torque_nm), bits3(b.torque_nm), "step {n} after reset");
        assert!(admissible_torque(&a.torque_nm));
        qa.advance(a.torque_nm);
        qb.advance(b.torque_nm);
    }
    assert_eq!(bits3(c.law().gain_ratio()), bits3(fresh.law().gain_ratio()));
}

#[test]
fn reset_keeps_the_learned_estimate_bit_for_bit_and_restarts_the_filters_and_the_rest_as_fresh() {
    let run = |c: &mut CtlContract<AdaptiveIndi>, k0: u64, window: core::ops::Range<u64>| {
        let mut quad = Quad::card(0.75);
        let mut out = Vec::new();
        for k in 0..steps(3.0) {
            tell(c, &mut quad, if window.contains(&k) { Telemetry::Absent } else { Telemetry::Erpm });
            let nav = quad.nav(k0 + k);
            let d = c.update(&nav, &excitation(k), &quad.limited).unwrap();
            quad.advance(d.torque_nm);
            out.push(d.torque_nm.map(f32::to_bits));
        }
        out
    };
    let mut used = contract(AdaptiveIndi::new());
    let first = run(&mut used, 0, 200..300);
    assert_ne!(used.law().feedback_nm(), [0.0; 3]);
    assert_ne!(used.law().gain_ratio(), [GAIN_START_RATIO; 3]);
    let learned = (bits3(used.law().gain_ratio()), bits3(used.law().estimate_cov()));
    let counters = (used.law().model_entries(), used.law().model_steps(), used.law().adapt_steps());
    assert_eq!((counters.0, counters.1), (1, 100));
    used.reset();
    let law = used.law();
    let fresh_law = AdaptiveIndi::new();
    assert_eq!(
        [law.feedback_nm(), law.model_nm(), law.lag_state_nm(), law.accel_nm(), law.filtered_torque_nm()],
        [
            fresh_law.feedback_nm(),
            fresh_law.model_nm(),
            fresh_law.lag_state_nm(),
            fresh_law.accel_nm(),
            fresh_law.filtered_torque_nm()
        ]
    );
    assert_eq!((bits3(law.gain_ratio()), bits3(law.estimate_cov())), learned);
    assert!(law.on_model() && !law.adapting());
    assert_eq!((law.model_entries(), law.model_steps(), law.adapt_steps()), counters);
    let mut fresh = contract(AdaptiveIndi::new());
    assert_ne!(run(&mut used, 10_000, 100..150), run(&mut fresh, 10_000, 100..150));
    assert_eq!(first, run(&mut contract(AdaptiveIndi::new()), 0, 200..300));
    let mut unlearned = contract(AdaptiveIndi::new());
    run(&mut unlearned, 0, 0..steps(3.0));
    assert_eq!(unlearned.law().adapt_steps(), [0; 3]);
    assert_ne!(unlearned.law().feedback_nm(), [0.0; 3]);
    unlearned.reset();
    assert_eq!(run(&mut unlearned, 10_000, 100..150), run(&mut contract(AdaptiveIndi::new()), 10_000, 100..150));
}

#[test]
fn a_latched_fallback_returns_the_learned_estimate_to_nominal_at_the_reset_and_without_one_the_reset_keeps_it() {
    let mut seen = Vec::new();
    for poison in [false, true] {
        let mut c = contract(AdaptiveIndi::new());
        let mut quad = Quad::card(1.25);
        let a = steps(ADAPT_S);
        fly(&mut c, &mut quad, 0..a, excitation, erpm, |_, _, _, _| {});
        tell(&mut c, &mut quad, Telemetry::Erpm);
        let mut nav = quad.nav(a);
        if poison {
            nav.rates_rads[1] = f32::NAN;
        }
        c.update(&nav, &excitation(a), &quad.limited).unwrap();
        assert_eq!(c.fallen_back(), poison);
        let (learned, cov, counts) = (c.law().gain_ratio(), c.law().estimate_cov(), c.law().adapt_steps());
        assert!(learned.iter().all(|g| (g - 0.8).abs() <= 0.8 * CONVERGE_TOL_FRAC), "{learned:?}");
        c.reset();
        let law = c.law();
        seen.push(format!("poisoned {poison}: estimate {learned:?} cov {cov:?} -> after the reset {:?} cov {:?}", law.gain_ratio(), law.estimate_cov()));
        assert!(!c.fallen_back());
        assert_eq!(c.fallbacks(), u32::from(poison));
        assert_eq!(law.adapt_steps(), counts);
        if poison {
            assert_eq!((law.gain_ratio(), law.estimate_cov()), ([GAIN_START_RATIO; 3], [ESTIMATE_START_COV; 3]), "{}", seen.join("\n"));
        } else {
            assert_eq!((bits3(law.gain_ratio()), bits3(law.estimate_cov())), (bits3(learned), bits3(cov)), "{}", seen.join("\n"));
        }
        let once = bits3(law.gain_ratio());
        c.reset();
        assert_eq!(bits3(c.law().gain_ratio()), once);
    }
    println!("{}", seen.join("\n"));
}

const DISARM_S: f64 = 1.0;
const WARM_OF_COLD_DEVIATION_RATIO: f64 = 0.5;

fn second_flight<L: TorqueLaw>(c: &mut CtlContract<L>, scale: f64, axis: usize, k0: u64) -> Vec<f64> {
    let mut quad = Quad::card(scale);
    let l = k0 + steps(LEVEL_S);
    let sp = move |k: u64| if k < l { level() } else { attitude(about(axis, STEP_RAD)) };
    let mut y = Vec::new();
    fly(c, &mut quad, k0..l + steps(STEP_S), sp, erpm, |k, _, quad, _| {
        if k >= l {
            y.push(quad.angle_rad(axis));
        }
    });
    assert_eq!(c.fallbacks(), 0);
    y
}

fn deviation_rad(y: &[f64], design: &[f64]) -> f64 {
    (y.iter().zip(design).map(|(a, b)| (a - b) * (a - b)).sum::<f64>() / y.len() as f64).sqrt()
}

#[test]
fn the_estimate_learned_in_one_flight_survives_a_disarm_and_arm_and_brings_the_next_step_closer_to_the_design_than_a_cold_law() {
    let mut seen = Vec::new();
    for axis in 0..3 {
        let design = second_flight(&mut contract(AdaptiveIndi::new()), 1.0, axis, 0);
        for scale in [0.75, 1.25] {
            let truth = (1.0 / scale) as f32;
            let mut warm = contract(AdaptiveIndi::new());
            let mut quad = Quad::card(scale);
            let a = steps(ADAPT_S);
            fly(&mut warm, &mut quad, 0..a, excitation, erpm, |_, _, _, _| {});
            let learned = warm.law().gain_ratio();
            let d = a + steps(DISARM_S);
            let mut rest = Quad::card(scale);
            let ground = Setpoint::Attitude {
                attitude_quat: [1.0, 0.0, 0.0, 0.0],
                heading_rate_rads: 0.0,
                thrust_n: 0.0,
            };
            for k in a..d {
                warm.reset();
                warm.set_rotor_hz([None; 4], true);
                warm.update(&rest.nav(k), &ground, &NO_LIMIT).unwrap();
                assert_eq!(bits3(warm.law().gain_ratio()), bits3(learned), "disarmed step {k}");
            }
            warm.reset();
            let y_warm = second_flight(&mut warm, scale, axis, d);
            let y_cold = second_flight(&mut contract(AdaptiveIndi::new()), scale, axis, d);
            let (dw, dc) = (deviation_rad(&y_warm, &design), deviation_rad(&y_cold, &design));
            seen.push(format!(
                "axis {axis} inertia x{scale}: true ratio {truth:.3}, carried estimate {learned:?}, rms deviation from the nominal-inertia step warm {dw:.2e} rad cold {dc:.2e} rad"
            ));
            assert!((learned[axis] - truth).abs() <= truth * CONVERGE_TOL_FRAC, "{}", seen.join("\n"));
            assert!(dw <= WARM_OF_COLD_DEVIATION_RATIO * dc, "{}", seen.join("\n"));
        }
    }
    println!("{}", seen.join("\n"));
}
