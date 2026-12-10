#![cfg(feature = "lab")]

use fw_core::calib::GRAVITY_MPS2;
use fw_flight::gnc::{Controller, NavState, RateLog, Refused, Saturation, Setpoint, ThrustTorque, Valid};
use fw_flight::hover_ref::Settings;
use fw_flight::lab::ctl::{CtlContract, LawInput, TORQUE_ENVELOPE_NM, Target, TorqueLaw, admissible_torque};
use fw_flight::lab::indi::{FILTER_POLE_HZ, FILTER_TIME_S, Indi, ROTOR_ARM_M, ROTOR_MAX_HZ, rotor_torque_nm, usable_rotor_hz};
use fw_flight::lab::lqr::{INERTIA_MARV_TOML_CAD_NM_PER_RADS2, K_ANGLE_NM_PER_RAD, K_LAG_RATIO, LAG_DOWN_MARV_TOML_S, LAG_UP_MARV_TOML_S, Lqr};
use fw_flight::pid::CascadedPid;
use fw_flight::tuning::{Gains, Tuning};
use marv_card::{K_F, MAX_ROTOR_SPEED, MIX};

const H_S: f64 = 1.25e-3;
const SUB: usize = 5;
const POLES: f32 = 14.0;
const FS_HZ: f32 = 800.0;
const PERIOD_US: u64 = 1_250;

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
    clipped_steps: u32,
}

fn arm(j: usize, i: usize) -> f64 {
    f64::from(ROTOR_ARM_M[j][i])
}

impl Quad {
    fn new(scale: f64, lag_up_s: f64, lag_down_s: f64) -> Self {
        let rotor_rads = core::array::from_fn(|i| (f64::from(MIX[i][0]) * f64::from(weight_n()) / f64::from(K_F)).sqrt());
        Quad {
            inertia: INERTIA_MARV_TOML_CAD_NM_PER_RADS2.map(|j| f64::from(j) * scale),
            lag_up_s,
            lag_down_s,
            q: [1.0, 0.0, 0.0, 0.0],
            w: [0.0; 3],
            rotor_rads,
            queued: [0.0; 3],
            disturbance_nm: [0.0; 3],
            limited: NO_LIMIT,
            clipped_steps: 0,
        }
    }

    fn nav(&self, k: u64) -> NavState {
        NavState {
            t_us: 1_000_000 + k * PERIOD_US,
            attitude_quat: self.q.map(|v| v as f32),
            rates_rads: self.w.map(|v| v as f32),
            velocity_mps: [0.0; 3],
            position_m: [0.0; 3],
            valid: all_valid(),
            sigma: None,
        }
    }

    fn rotor_hz(&self) -> [Option<f32>; 4] {
        self.rotor_rads.map(|w| {
            let erpm = (w / (2.0 * core::f64::consts::PI) * f64::from(POLES) * 60.0 / 2.0).round() as u32;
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
        self.clipped_steps += u32::from(wanted != thrust);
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

fn tell<C: Controller>(c: &mut C, quad: &Quad, how: Telemetry) {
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

fn about(axis: usize, angle_rad: f32) -> [f32; 4] {
    let mut q = [(angle_rad / 2.0).cos(), 0.0, 0.0, 0.0];
    q[axis + 1] = (angle_rad / 2.0).sin();
    q
}

fn attitude(q: [f32; 4]) -> Setpoint {
    Setpoint::Attitude {
        attitude_quat: q,
        heading_rate_rads: 0.0,
        thrust_n: weight_n(),
    }
}

struct Response {
    rise_s: f64,
    overshoot_frac: f64,
    settle_s: f64,
    cross_rad: f64,
    y: Vec<f64>,
}

const STEP_RAD: f32 = 0.2;

fn step_response<L: TorqueLaw>(law: L, axis: usize, scale: f64, lag_up_s: f64, lag_down_s: f64, how: Telemetry) -> Response {
    let mut c = contract(law);
    let mut quad = Quad::new(scale, lag_up_s, lag_down_s);
    let sp = attitude(about(axis, STEP_RAD));
    let mut y = Vec::new();
    let mut cross: f64 = 0.0;
    for k in 0..(3.0 / H_S) as u64 {
        tell(&mut c, &quad, how);
        let d = c.update(&quad.nav(k), &sp, &quad.limited).unwrap();
        quad.advance(d.torque_nm);
        y.push(quad.angle_rad(axis));
        for other in (0..3).filter(|o| *o != axis) {
            cross = cross.max(quad.angle_rad(other).abs());
        }
    }
    assert_eq!(c.fallbacks(), 0);
    let target = f64::from(STEP_RAD);
    let first = |frac: f64| y.iter().position(|v| *v >= frac * target).map(|i| (i + 1) as f64 * H_S);
    let peak = y.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    Response {
        rise_s: first(0.9).unwrap_or(f64::INFINITY) - first(0.1).unwrap_or(0.0),
        overshoot_frac: (peak - target) / target,
        settle_s: y.iter().rposition(|v| (v - target).abs() > 0.02 * target).map_or(0.0, |i| (i + 2) as f64 * H_S),
        cross_rad: cross,
        y,
    }
}

const RISE_ROLL_PITCH_S: (f64, f64) = (0.15, 0.26);
const OVERSHOOT_ROLL_PITCH_FRAC: f64 = 0.06;
const SETTLE_ROLL_PITCH_S: f64 = 0.6;
const RISE_YAW_S: (f64, f64) = (0.40, 0.58);
const OVERSHOOT_YAW_FRAC: f64 = 0.03;
const SETTLE_YAW_S: f64 = 1.1;
const INDI_DEVIATION_FRAC: f64 = 0.06;
const SCALES: [f64; 3] = [0.75, 1.0, 1.25];
const LAGS: [(f32, f32); 3] = [(LAG_UP_MARV_TOML_S, LAG_DOWN_MARV_TOML_S), (0.03, 0.03), (0.06, 0.06)];

fn sweep(how: Telemetry) -> Vec<String> {
    let mut seen = Vec::new();
    for axis in 0..3 {
        let (rise, over, settle) = if axis < 2 {
            (RISE_ROLL_PITCH_S, OVERSHOOT_ROLL_PITCH_FRAC, SETTLE_ROLL_PITCH_S)
        } else {
            (RISE_YAW_S, OVERSHOOT_YAW_FRAC, SETTLE_YAW_S)
        };
        for (up, down) in LAGS {
            let (up, down) = (f64::from(up), f64::from(down));
            let mut rises = Vec::new();
            let mut lqr_rises = Vec::new();
            let mut trajs = Vec::new();
            for scale in SCALES {
                let r = step_response(Indi::new(), axis, scale, up, down, how);
                let l = step_response(Lqr::new(), axis, scale, up, down, how);
                let tag = format!("{how:?} axis {axis} inertia x{scale} lag {up}/{down}");
                seen.push(format!(
                    "{tag}: INDI rise {:.3} s overshoot {:.2} % settle {:.3} s cross {:.4} rad | LQR rise {:.3} s overshoot {:.2} %",
                    r.rise_s,
                    100.0 * r.overshoot_frac,
                    r.settle_s,
                    r.cross_rad,
                    l.rise_s,
                    100.0 * l.overshoot_frac
                ));
                assert!(rise.0 <= r.rise_s && r.rise_s <= rise.1, "{}", seen.join("\n"));
                assert!(r.overshoot_frac <= over, "{}", seen.join("\n"));
                assert!(r.settle_s <= settle, "{}", seen.join("\n"));
                assert!(r.cross_rad < 0.01, "{}", seen.join("\n"));
                rises.push(r.rise_s);
                lqr_rises.push(l.rise_s);
                trajs.push((r.y, l.y, l.settle_s));
            }
            let spread = |v: &[f64]| {
                let lo = v.iter().copied().fold(f64::INFINITY, f64::min);
                (v.iter().copied().fold(0.0, f64::max) - lo) / lo
            };
            let (s, ls) = (spread(&rises), spread(&lqr_rises));
            let dev = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(x, y)| (x - y).abs()).fold(0.0, f64::max) / f64::from(STEP_RAD);
            for (n, sc) in SCALES.iter().enumerate() {
                let (di, dl) = (dev(&trajs[n].0, &trajs[1].0), dev(&trajs[n].1, &trajs[1].1));
                seen.push(format!("   x{sc}: deviation from nominal INDI {:.2} % LQR {:.2} % LQR settle {:.3}", 100.0 * di, 100.0 * dl, trajs[n].2));
                assert!(di <= INDI_DEVIATION_FRAC, "{}", seen.join("\n"));
                assert!(n == 1 || di < dl, "{}", seen.join("\n"));
            }
            seen.push(format!("{how:?} axis {axis} lag {up}/{down}: rise spread over inertia INDI {:.2} % LQR {:.2} %", 100.0 * s, 100.0 * ls));
        }
    }
    seen
}

#[test]
fn erpm_path_a_0_2_rad_step_meets_the_design_bounds_and_moves_less_with_inertia_than_the_lqr() {
    println!("{}", sweep(Telemetry::Erpm).join("\n"));
}

#[test]
fn model_path_a_0_2_rad_step_meets_the_design_bounds_and_moves_less_with_inertia_than_the_lqr() {
    println!("{}", sweep(Telemetry::Absent).join("\n"));
}

const DISTURBANCE_RESIDUAL_RAD: f64 = 1e-3;
const DISTURBANCE_PEAK_OF_LQR_OFFSET_FRAC: f64 = 0.8;

#[test]
fn a_constant_disturbance_torque_is_rejected_without_an_integrator_on_both_paths() {
    let mut seen = Vec::new();
    for how in [Telemetry::Erpm, Telemetry::Absent] {
        for scale in SCALES {
            for (axis, d_nm) in [(0usize, 0.05f64), (1, -0.05), (2, 0.01)] {
                let mut c = contract(Indi::new());
                let mut quad = Quad::new(scale, f64::from(LAG_UP_MARV_TOML_S), f64::from(LAG_DOWN_MARV_TOML_S));
                let sp = attitude([1.0, 0.0, 0.0, 0.0]);
                let lqr_offset = d_nm * (1.0 + f64::from(K_LAG_RATIO[axis])) / f64::from(K_ANGLE_NM_PER_RAD[axis]);
                let (mut peak, mut held): (f64, f64) = (0.0, 0.0);
                for k in 0..(7.0 / H_S) as u64 {
                    let t_s = k as f64 * H_S;
                    quad.disturbance_nm[axis] = if (0.5..4.5).contains(&t_s) { d_nm } else { 0.0 };
                    tell(&mut c, &quad, how);
                    let out = c.update(&quad.nav(k), &sp, &quad.limited).unwrap();
                    quad.advance(out.torque_nm);
                    let e = quad.angle_rad(axis);
                    peak = peak.max(e.abs());
                    if (4.4..4.5).contains(&t_s) {
                        held = held.max(e.abs());
                    }
                }
                let last = quad.angle_rad(axis).abs();
                seen.push(format!(
                    "{how:?} inertia x{scale} axis {axis} d {d_nm} N m: residual {held:.2e} rad, peak {peak:.4} rad, after removal {last:.2e} rad, LQR offset {lqr_offset:.4} rad"
                ));
                assert!(held <= DISTURBANCE_RESIDUAL_RAD, "{}", seen.join("\n"));
                assert!(last <= DISTURBANCE_RESIDUAL_RAD, "{}", seen.join("\n"));
                assert!(peak <= DISTURBANCE_PEAK_OF_LQR_OFFSET_FRAC * lqr_offset.abs(), "{}", seen.join("\n"));
                assert_eq!(c.fallbacks(), 0);
            }
        }
    }
    println!("{}", seen.join("\n"));
}

const SYNC_RESIDUAL_OF_PEAK_FRAC: f32 = 0.05;

#[test]
fn the_filtered_actuator_torque_matches_the_filtered_angular_acceleration_through_a_step() {
    let mut seen = Vec::new();
    for (axis, envelope_nm) in TORQUE_ENVELOPE_NM.iter().enumerate() {
        let mut c = contract(Indi::new());
        let mut quad = Quad::new(1.0, f64::from(LAG_UP_MARV_TOML_S), f64::from(LAG_DOWN_MARV_TOML_S));
        let sp = attitude(about(axis, STEP_RAD));
        let (mut worst, mut peak) = (0.0f32, 0.0f32);
        for k in 0..(1.0 / H_S) as u64 {
            tell(&mut c, &quad, Telemetry::Erpm);
            let d = c.update(&quad.nav(k), &sp, &quad.limited).unwrap();
            quad.advance(d.torque_nm);
            let law = c.law();
            assert!(!law.on_model());
            let (tf, af) = (law.filtered_torque_nm()[axis], law.accel_nm()[axis]);
            worst = worst.max((tf - af).abs());
            peak = peak.max(tf.abs());
        }
        seen.push(format!("axis {axis}: worst |filtered torque - J * filtered accel| {worst:.3e} N m, peak filtered torque {peak:.3e} N m, {:.2} %", 100.0 * worst / peak));
        assert!(peak > 0.05 * envelope_nm.min(0.5), "{}", seen.join("\n"));
        assert!(worst <= SYNC_RESIDUAL_OF_PEAK_FRAC * peak, "{}", seen.join("\n"));
    }
    println!("{}", seen.join("\n"));
}

const NOISE_RATIO_RANGE: (f64, f64) = (0.7, 1.3);

#[test]
fn the_angular_acceleration_noise_from_the_card_gyro_noise_is_what_the_20_hz_filter_predicts() {
    let sigma_rads = [1.382e-3f64, 1.396e-3, 2.057e-3];
    let mut law = Indi::new();
    let nav = Quad::new(1.0, 0.045, 0.06).nav(0);
    let mut state = 0x9e37_79b9u64;
    let mut gauss = || {
        let mut u = || {
            state = state.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
            ((state >> 11) as f64 + 0.5) / (1u64 << 53) as f64
        };
        let (a, b) = (u(), u());
        (-2.0 * a.ln()).sqrt() * (2.0 * core::f64::consts::PI * b).cos()
    };
    let n = 200_000;
    let mut sum2 = [0.0f64; 3];
    for k in 0..n {
        let rates = core::array::from_fn(|j| (sigma_rads[j] * gauss()) as f32);
        let input = LawInput {
            target: Target::Rates { rates_rads: [0.0; 3] },
            nav: &nav,
            rates_rads: rates,
            dt_s: if k == 0 { 0.0 } else { 1.25e-3 },
            limited: NO_LIMIT,
            below_ground: false,
            pid_torque_nm: [0.0; 3],
        };
        law.torque_nm(&input);
        if k > 2_000 {
            for (s, a) in sum2.iter_mut().zip(law.accel_nm()) {
                *s += f64::from(a) * f64::from(a);
            }
        }
    }
    let wp = 2.0 * core::f64::consts::PI * f64::from(FILTER_POLE_HZ);
    assert!((f64::from(FILTER_TIME_S) * wp - 1.0).abs() < 1e-6);
    for j in 0..3 {
        let measured = (sum2[j] / f64::from(n - 2_001)).sqrt();
        let predicted = f64::from(INERTIA_MARV_TOML_CAD_NM_PER_RADS2[j]) * sigma_rads[j] * (wp.powi(3) / (4.0 * f64::from(FS_HZ))).sqrt();
        let ratio = measured / predicted;
        println!("axis {j}: J * filtered accel noise {measured:.3e} N m, predicted {predicted:.3e} N m, ratio {ratio:.3}, {:.2e} of the envelope", measured / f64::from(TORQUE_ENVELOPE_NM[j]));
        assert!(NOISE_RATIO_RANGE.0 <= ratio && ratio <= NOISE_RATIO_RANGE.1, "axis {j}: {ratio}");
        assert!(measured <= 1e-3 * f64::from(TORQUE_ENVELOPE_NM[j]), "axis {j}: {measured}");
    }
}

fn fallback_run(window: core::ops::Range<u64>, how: Telemetry) -> (Vec<[f64; 3]>, CtlContract<Indi>, Vec<bool>, f32) {
    let mut c = contract(Indi::new());
    let mut quad = Quad::new(1.0, f64::from(LAG_UP_MARV_TOML_S), f64::from(LAG_DOWN_MARV_TOML_S));
    let sp = attitude(about(0, STEP_RAD));
    let mut angles = Vec::new();
    let mut flags = Vec::new();
    let mut prev = [0.0f32; 3];
    let mut jump: f32 = 0.0;
    for k in 0..(2.0 / H_S) as u64 {
        tell(&mut c, &quad, if window.contains(&k) { how } else { Telemetry::Erpm });
        let d = c.update(&quad.nav(k), &sp, &quad.limited).unwrap();
        if k == window.start || k == window.end {
            jump = jump.max(d.torque_nm.iter().zip(prev).map(|(a, b)| (a - b).abs()).fold(0.0, f32::max));
        }
        prev = d.torque_nm;
        quad.advance(d.torque_nm);
        angles.push([0, 1, 2].map(|a| quad.angle_rad(a)));
        flags.push(c.law().on_model());
    }
    (angles, c, flags, jump)
}

const FALLBACK_TRACK_RAD: f64 = 5e-3;
const SWITCH_JUMP_NM: f32 = 0.01;

#[test]
fn stale_erpm_switches_to_the_lag_model_counted_and_flagged_and_back_when_erpm_returns() {
    let (reference, c0, flags0, _) = fallback_run(0..0, Telemetry::Erpm);
    assert_eq!((c0.law().model_entries(), c0.law().model_steps()), (0, 0));
    assert!(flags0.iter().all(|f| !f));
    let window = 80..480u64;
    for how in [Telemetry::Stale, Telemetry::OneLine, Telemetry::Absent] {
        let (angles, c, flags, jump) = fallback_run(window.clone(), how);
        for (k, f) in flags.iter().enumerate() {
            assert_eq!(*f, window.contains(&(k as u64)), "{how:?} step {k}");
        }
        assert_eq!(c.law().model_entries(), 1, "{how:?}");
        assert_eq!(c.law().model_steps(), (window.end - window.start) as u32, "{how:?}");
        assert_eq!(c.fallbacks(), 0);
        let worst = angles.iter().zip(&reference).flat_map(|(a, r)| a.iter().zip(r).map(|(x, y)| (x - y).abs())).fold(0.0, f64::max);
        println!("{how:?}: worst attitude difference to the all-eRPM run {worst:.2e} rad, largest torque change at a switch {jump:.2e} N m");
        assert!(worst <= FALLBACK_TRACK_RAD, "{how:?}: {worst}");
        assert!(jump <= SWITCH_JUMP_NM, "{how:?}: {jump}");
    }
}

#[test]
fn rotor_speeds_out_of_range_or_not_finite_are_not_used() {
    let ok = [Some(100.0), Some(0.0), Some(ROTOR_MAX_HZ), Some(120.0)];
    assert_eq!(usable_rotor_hz(ok), Some([100.0, 0.0, ROTOR_MAX_HZ, 120.0]));
    for bad in [f32::NAN, f32::INFINITY, -1.0, -0.000_1, f32::from_bits(ROTOR_MAX_HZ.to_bits() + 1)] {
        assert_eq!(usable_rotor_hz([Some(100.0), Some(bad), Some(100.0), Some(100.0)]), None, "{bad}");
    }
    assert_eq!(usable_rotor_hz([Some(100.0), Some(100.0), None, Some(100.0)]), None);
}

#[test]
fn the_rotor_arms_invert_the_card_mix_and_hover_speeds_make_no_torque() {
    for (j, row) in ROTOR_ARM_M.iter().enumerate() {
        for col in 0..4 {
            let got: f32 = row.iter().zip(&MIX).map(|(a, m)| a * m[col]).sum();
            let want = if col == j + 1 { 1.0 } else { 0.0 };
            assert!((got - want).abs() < 1e-3, "arm row {j} x mix column {col}: {got}");
        }
    }
    let quad = Quad::new(1.0, 0.045, 0.06);
    let hover = rotor_torque_nm(quad.rotor_hz().map(Option::unwrap));
    assert!(hover.iter().zip(TORQUE_ENVELOPE_NM).all(|(t, e)| t.abs() < 2e-3 * e), "{hover:?}");
    let mut f = quad.rotor_hz().map(Option::unwrap);
    f[0] *= 1.1;
    let more = rotor_torque_nm(f);
    let want = quad.rotor_torque_nm();
    assert!(more[0] < 0.0 && more[1] > 0.0 && more[2] > 0.0, "front right faster: roll left, pitch up, yaw right: {more:?} {want:?}");
}

const SAT_RATE_RADS: f32 = 10.0;
const SAT_SETTLE_S: f64 = 0.6;
const SAT_SETTLED_RADS: f64 = 0.05;

struct Saturated {
    low_rads: f64,
    late_rads: f64,
    clipped: u32,
    roll_limited: u32,
}

fn saturated<L: TorqueLaw>(law: L, how: Telemetry, inspect: fn(&L) -> Vec<[f32; 3]>) -> Saturated {
    let mut c = contract(law);
    let mut quad = Quad::new(1.0, f64::from(LAG_UP_MARV_TOML_S), f64::from(LAG_DOWN_MARV_TOML_S));
    let fast = Setpoint::Rates {
        rates_rads: [SAT_RATE_RADS, 0.0, 0.0],
        thrust_n: weight_n(),
    };
    let calm = Setpoint::Rates {
        rates_rads: [0.0; 3],
        thrust_n: weight_n(),
    };
    let (mut low, mut late): (f64, f64) = (0.0, 0.0);
    let mut roll_limited = 0;
    let back = (0.5 / H_S) as u64;
    for k in 0..(2.0 / H_S) as u64 {
        tell(&mut c, &quad, how);
        let sp = if k < back { fast } else { calm };
        let d = c.update(&quad.nav(k), &sp, &quad.limited).unwrap();
        assert!(admissible_torque(&d.torque_nm), "{how:?} step {k}: {d:?}");
        for v in inspect(c.law()) {
            assert!(v.iter().zip(TORQUE_ENVELOPE_NM).all(|(x, e)| x.abs() <= e), "{how:?} step {k}: {v:?}");
        }
        quad.advance(d.torque_nm);
        roll_limited += u32::from(quad.limited.roll);
        if k >= back {
            low = low.min(quad.w[0]);
            if (k - back) as f64 * H_S >= SAT_SETTLE_S {
                late = late.max(quad.w[0].abs());
            }
        }
    }
    assert_eq!(c.fallbacks(), 0);
    Saturated {
        low_rads: low,
        late_rads: late,
        clipped: quad.clipped_steps,
        roll_limited,
    }
}

#[test]
fn saturated_rotors_keep_the_torque_in_the_envelope_the_states_bounded_and_recovery_clean() {
    let lqr = saturated(Lqr::new(), Telemetry::Erpm, |l| vec![l.lag_state_nm()]);
    println!("LQR: rotor-clipped steps {}, roll limited steps {}, undershoot {:.3} rad/s, worst |p| after {SAT_SETTLE_S} s {:.2e} rad/s", lqr.clipped, lqr.roll_limited, lqr.low_rads, lqr.late_rads);
    for how in [Telemetry::Erpm, Telemetry::Absent] {
        let r = saturated(Indi::new(), how, |l| vec![l.feedback_nm(), l.model_nm(), l.lag_state_nm(), l.filtered_torque_nm()]);
        println!("{how:?}: rotor-clipped steps {}, roll limited steps {}, undershoot {:.3} rad/s, worst |p| after {SAT_SETTLE_S} s {:.2e} rad/s", r.clipped, r.roll_limited, r.low_rads, r.late_rads);
        assert!(r.roll_limited >= 50 && r.clipped >= 50, "{how:?}: the rotors never saturated");
        assert!(r.low_rads >= lqr.low_rads, "{how:?}: {} below the LQR's {}", r.low_rads, lqr.low_rads);
        assert!(r.late_rads <= SAT_SETTLED_RADS, "{how:?}: {}", r.late_rads);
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
fn a_limited_axis_holds_the_model_feedback_and_lag_in_the_growing_direction_only() {
    let nav = Quad::new(1.0, 0.045, 0.06).nav(0);
    let mut law = Indi::new();
    for _ in 0..5 {
        law.torque_nm(&law_input(&nav, [0.0; 3], NO_LIMIT, false));
    }
    let roll = Saturation { roll: true, ..NO_LIMIT };
    let states = |l: &Indi| [l.model_nm(), l.feedback_nm(), l.lag_state_nm()];
    let before = states(&law);
    for s in before {
        assert!(s[0] > 0.0 && s[1] < 0.0 && s[2] > 0.0, "{before:?}");
    }
    let mut prev = before;
    for k in 0..200 {
        let out = law.torque_nm(&law_input(&nav, [0.0; 3], roll, false));
        assert!(admissible_torque(&out));
        let now = states(&law);
        for (p, n) in prev.iter().zip(&now) {
            assert!(n[0].abs() <= p[0].abs(), "step {k}: a limited roll state grew: {prev:?} -> {now:?}");
            assert!(n[1].abs() >= p[1].abs() && n[2].abs() >= p[2].abs(), "step {k}: {prev:?} -> {now:?}");
        }
        prev = now;
    }
    for (p, b) in prev.iter().zip(&before) {
        assert_eq!(p[0].to_bits(), b[0].to_bits());
        assert!(p[1].abs() > 1.5 * b[1].abs() && p[2].abs() > 1.5 * b[2].abs(), "{before:?} -> {prev:?}");
    }
}

#[test]
fn below_ground_thrust_the_integrating_states_are_zero_and_the_torque_still_acts() {
    let nav = Quad::new(1.0, 0.045, 0.06).nav(0);
    for erpm in [false, true] {
        let mut law = Indi::new();
        for k in 0..300 {
            if erpm {
                law.set_rotor_hz([Some(150.0), Some(140.0), Some(130.0), Some(160.0)], true);
            }
            let out = law.torque_nm(&law_input(&nav, [0.0; 3], NO_LIMIT, true));
            assert_eq!((law.feedback_nm(), law.lag_state_nm()), ([0.0; 3], [0.0; 3]), "step {k}");
            if !erpm {
                assert_eq!(law.model_nm(), [0.0; 3], "step {k}");
            }
            assert!(out[0] > 0.0 && out[1] < 0.0 && out[2] > 0.0, "step {k}: {out:?}");
        }
        law.torque_nm(&law_input(&nav, [0.0; 3], NO_LIMIT, false));
        assert!(law.lag_state_nm()[0] > 0.0, "at ground thrust the state runs again");
    }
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
        let v = [tilt * self.unit(), tilt * self.unit(), 3.0 * self.unit()];
        let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        let half = n / 2.0;
        let s = if n > 0.0 { half.sin() / n } else { 0.0 };
        [half.cos(), s * v[0], s * v[1], s * v[2]]
    }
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
fn contract_thrust_and_refusals_are_the_pids_bit_for_bit_with_the_indi_inside_on_both_paths() {
    let mut bare = pid();
    let mut c = contract(Indi::new());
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
    }
    let law = c.law();
    assert_eq!(c.fallbacks(), 0, "the INDI never left the envelope here, so every Ok step was the INDI's torque");
    println!("refused {refused} differ {differ} ground {ground} air {air} measured {measured} model steps {} entries {}", law.model_steps(), law.model_entries());
    assert!(refused > 50 && differ > 3_000 && ground > 100 && air > 1_000, "refused {refused} differ {differ} ground {ground} air {air}");
    assert!(measured > 1_000 && law.model_steps() > 1_000 && law.model_entries() > 10);
}

#[test]
fn contract_a_non_finite_indi_torque_gives_the_pid_torque_latched_until_reset_and_the_law_restarts_clean() {
    let mut bare = pid();
    let mut c = contract(Indi::new());
    let mut quad = Quad::new(1.0, 0.045, 0.06);
    let sp = attitude(about(0, 0.1));
    let mut k = 0u64;
    let mut step = |c: &mut CtlContract<Indi>, bare: &mut CascadedPid, poison: bool, quad: &mut Quad| {
        k += 1;
        let mut nav = quad.nav(k);
        if poison {
            nav.rates_rads[1] = f32::NAN;
        }
        tell(c, quad, Telemetry::Erpm);
        tell(bare, quad, Telemetry::Erpm);
        let d = c.update(&nav, &sp, &quad.limited);
        let p = bare.update(&nav, &sp, &quad.limited);
        let applied = d.map_or([0.0; 3], |d| d.torque_nm);
        quad.advance(if applied.iter().all(|t| t.is_finite()) { applied } else { [0.0; 3] });
        (d, p)
    };
    for _ in 0..100 {
        let (d, _) = step(&mut c, &mut bare, false, &mut quad);
        assert!(d.is_ok());
    }
    assert!(!c.fallen_back());
    let (d, p) = step(&mut c, &mut bare, true, &mut quad);
    let (d, p) = (d.expect("the PID answered, so the contract answers"), p.unwrap());
    assert!(c.fallen_back());
    assert_eq!(c.fallbacks(), 1);
    assert_eq!(bits3(d.torque_nm), bits3(p.torque_nm));
    let state = |l: &Indi| format!("{:?}", (l.accel_nm(), l.filtered_torque_nm(), l.feedback_nm(), l.lag_state_nm(), l.model_nm(), l.model_steps(), l.on_model()));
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
    let mut fresh = contract(Indi::new());
    let mut qa = Quad::new(1.0, 0.045, 0.06);
    let mut qb = Quad::new(1.0, 0.045, 0.06);
    for n in 0..400u64 {
        tell(&mut c, &qa, Telemetry::Erpm);
        tell(&mut fresh, &qb, Telemetry::Erpm);
        let a = c.update(&qa.nav(10_000 + n), &sp, &qa.limited).unwrap();
        let b = fresh.update(&qb.nav(10_000 + n), &sp, &qb.limited).unwrap();
        assert_eq!(bits3(a.torque_nm), bits3(b.torque_nm), "step {n} after reset");
        assert!(admissible_torque(&a.torque_nm));
        qa.advance(a.torque_nm);
        qb.advance(b.torque_nm);
    }
}

#[test]
fn reset_returns_the_indi_to_a_fresh_start_bit_for_bit_keeping_only_its_counters() {
    let run = |c: &mut CtlContract<Indi>, k0: u64, window: core::ops::Range<u64>| {
        let mut quad = Quad::new(1.0, 0.045, 0.06);
        let sp = attitude(about(1, 0.3));
        let mut out = Vec::new();
        for k in 0..600 {
            tell(c, &quad, if window.contains(&k) { Telemetry::Absent } else { Telemetry::Erpm });
            let d = c.update(&quad.nav(k0 + k), &sp, &quad.limited).unwrap();
            quad.advance(d.torque_nm);
            out.push(d.torque_nm.map(f32::to_bits));
        }
        out
    };
    let mut used = contract(Indi::new());
    let first = run(&mut used, 0, 200..300);
    assert_ne!(used.law().feedback_nm(), [0.0; 3]);
    assert_eq!((used.law().model_entries(), used.law().model_steps()), (1, 100));
    used.reset();
    let law = used.law();
    let fresh_law = Indi::new();
    assert_eq!(
        [law.feedback_nm(), law.model_nm(), law.lag_state_nm(), law.accel_nm(), law.filtered_torque_nm()],
        [fresh_law.feedback_nm(), fresh_law.model_nm(), fresh_law.lag_state_nm(), fresh_law.accel_nm(), fresh_law.filtered_torque_nm()]
    );
    assert!(law.on_model());
    assert_eq!((law.model_entries(), law.model_steps()), (1, 100));
    let mut fresh = contract(Indi::new());
    assert_eq!(run(&mut used, 10_000, 100..150), run(&mut fresh, 10_000, 100..150));
    assert_eq!(first, run(&mut contract(Indi::new()), 0, 200..300));
}

#[test]
fn the_indi_torque_stays_finite_and_inside_the_envelope_for_any_sound_input() {
    let mut law = Indi::new();
    let mut r = Rng(99);
    let flip = [0.0, 1.0, 0.0, 0.0];
    for k in 0..40_000 {
        let nav = NavState {
            attitude_quat: if k % 3 == 0 { flip } else { r.quat(3.0) },
            ..Quad::new(1.0, 0.045, 0.06).nav(k)
        };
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
        if r.bit(2) {
            law.set_rotor_hz(core::array::from_fn(|_| Some(ROTOR_MAX_HZ * (0.5 + 0.5 * r.unit()))), true);
        }
        let input = LawInput {
            target,
            nav: &nav,
            rates_rads: [r.unit() * 1e3, r.unit() * 1e3, r.unit() * 1e3],
            dt_s: match k % 7 {
                0 => 0.0,
                1 => 5e-3,
                _ => 1.25e-3,
            },
            limited: Saturation {
                roll: r.bit(2),
                pitch: r.bit(2),
                yaw: r.bit(2),
                ..NO_LIMIT
            },
            below_ground: r.bit(9),
            pid_torque_nm: [0.0; 3],
        };
        let out = law.torque_nm(&input);
        assert!(admissible_torque(&out), "step {k}: {out:?}");
        for v in [law.feedback_nm(), law.model_nm(), law.lag_state_nm(), law.filtered_torque_nm()] {
            assert!(v.iter().zip(TORQUE_ENVELOPE_NM).all(|(x, e)| x.abs() <= e), "step {k}: {v:?}");
        }
        assert!(law.accel_nm().iter().all(|a| a.is_finite()), "step {k}");
    }
}
