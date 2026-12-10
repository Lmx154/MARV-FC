#![cfg(feature = "lab")]

use fw_core::calib::GRAVITY_MPS2;
use fw_flight::gnc::{Controller, NavState, Refused, Saturation, Setpoint, ThrustTorque, Valid};
use fw_flight::hover_ref::Settings;
use fw_flight::lab::ctl::{CtlContract, TORQUE_ENVELOPE_NM, admissible_torque};
use fw_flight::lab::ladrc::{
    BANDWIDTH_CTL_RADS, BANDWIDTH_ESO_RADS, ESO_PER_CTL_RATIO, KD_NM_PER_RADS, KP_NM_PER_RAD, K_TORQUE_RATIO,
    L_DIST_NM_PER_RAD, L_RATE_PER_S, L_TORQUE_NM_PER_RAD, Ladrc,
};
use fw_flight::lab::lqr::{
    DESIGN_PERIOD_S, INERTIA_MARV_TOML_CAD_NM_PER_RADS2, K_ANGLE_NM_PER_RAD, K_LAG_RATIO, K_RATE_NM_PER_RADS,
    LAG_DESIGN_S, LAG_DOWN_MARV_TOML_S, LAG_UP_MARV_TOML_S,
};
use fw_flight::pid::CascadedPid;
use fw_flight::tuning::{Gains, Tuning};

type Zoh3 = [[f64; 3]; 3];

fn f(v: f32) -> f64 {
    f64::from(v)
}

fn zoh(inertia: f64, lag_s: f64, h_s: f64) -> (Zoh3, [f64; 3]) {
    let (a, b) = (1.0 / lag_s, 1.0 / inertia);
    let e = (-a * h_s).exp();
    let g = 1.0 - e;
    (
        [[1.0, h_s, b * (h_s / a - g / (a * a))], [0.0, 1.0, b * g / a], [0.0, 0.0, e]],
        [b * (h_s * h_s / 2.0 - h_s / a + g / (a * a)), b * (h_s - g / a), g],
    )
}

fn design(axis: usize) -> [f64; 6] {
    let j = f(INERTIA_MARV_TOML_CAD_NM_PER_RADS2[axis]);
    let t = f(LAG_DESIGN_S);
    let wc = f(BANDWIDTH_CTL_RADS[axis]);
    let wo = f(ESO_PER_CTL_RATIO) * wc;
    let l1 = 3.0 * wo - 1.0 / t;
    [j * t * wc.powi(3), 3.0 * j * t * wc * wc, 1.0 - 3.0 * t * wc, l1, j * (3.0 * wo * wo - l1 / t), j * t * wo.powi(3)]
}

fn pinned(axis: usize) -> [f32; 6] {
    [
        KP_NM_PER_RAD[axis],
        KD_NM_PER_RADS[axis],
        K_TORQUE_RATIO[axis],
        L_RATE_PER_S[axis],
        L_TORQUE_NM_PER_RAD[axis],
        L_DIST_NM_PER_RAD[axis],
    ]
}

#[test]
fn the_gains_are_the_bandwidth_parameterisation_of_the_card_rigid_body_with_motor_lag() {
    assert_eq!(INERTIA_MARV_TOML_CAD_NM_PER_RADS2, [5.154_68e-3, 4.953_42e-3, 9.219_342e-3]);
    assert_eq!(LAG_DESIGN_S, 0.5 * (0.045 + 0.06));
    assert_eq!(BANDWIDTH_ESO_RADS, BANDWIDTH_CTL_RADS.map(|w| ESO_PER_CTL_RATIO * w));
    let got: Vec<[f64; 6]> = (0..3).map(design).collect();
    let as_f32: Vec<[f32; 6]> = got.iter().map(|k| k.map(|v| v as f32)).collect();
    let want: Vec<[f32; 6]> = (0..3).map(pinned).collect();
    assert_eq!(as_f32, want, "recomputed {got:?}");
    let t = f(LAG_DESIGN_S);
    let near = |a: f64, b: f64| (a - b).abs() <= 1e-5 * b.abs();
    for axis in 0..3 {
        let j = f(INERTIA_MARV_TOML_CAD_NM_PER_RADS2[axis]);
        let [kp, kd, kt, l1, lt, ld] = pinned(axis).map(f);
        let (wc, wo) = (f(BANDWIDTH_CTL_RADS[axis]), f(BANDWIDTH_ESO_RADS[axis]));
        let plant = [kp / (j * t), kd / (j * t), (1.0 - kt) / t];
        assert!(near(plant[0], wc.powi(3)) && near(plant[1], 3.0 * wc * wc) && near(plant[2], 3.0 * wc), "axis {axis}: controller {plant:?}");
        let eso = [l1 + 1.0 / t, l1 / t + lt / j, ld / (j * t)];
        assert!(near(eso[0], 3.0 * wo) && near(eso[1], 3.0 * wo * wo) && near(eso[2], wo.powi(3)), "axis {axis}: observer {eso:?}");
        assert!(l1 > 0.0 && lt > 0.0 && ld > 0.0, "axis {axis}");
        assert!(wo * 5e-3 < 1.0, "axis {axis}: the Euler observer poles 1 - h w_o must stay in (0, 1) up to the contract's 5 ms step");
    }
}

fn lqr_bandwidth_rads(axis: usize) -> f64 {
    type Cplx = (f64, f64);
    let mul = |a: Cplx, b: Cplx| (a.0 * b.0 - a.1 * b.1, a.0 * b.1 + a.1 * b.0);
    let sub = |a: Cplx, b: Cplx| (a.0 - b.0, a.1 - b.1);
    let det = |m: [[Cplx; 3]; 3]| {
        let d2 = |a: Cplx, b: Cplx, c: Cplx, d: Cplx| sub(mul(a, d), mul(b, c));
        let t0 = mul(m[0][0], d2(m[1][1], m[1][2], m[2][1], m[2][2]));
        let t1 = mul(m[0][1], d2(m[1][0], m[1][2], m[2][0], m[2][2]));
        let t2 = mul(m[0][2], d2(m[1][0], m[1][1], m[2][0], m[2][1]));
        let s = sub(t0, t1);
        (s.0 + t2.0, s.1 + t2.1)
    };
    let (ad, bd) = zoh(f(INERTIA_MARV_TOML_CAD_NM_PER_RADS2[axis]), f(LAG_DESIGN_S), f(DESIGN_PERIOD_S));
    let k = [f(K_ANGLE_NM_PER_RAD[axis]), f(K_RATE_NM_PER_RADS[axis]), f(K_LAG_RATIO[axis])];
    let h = f(DESIGN_PERIOD_S);
    let gain = |w: f64| {
        let z = ((w * h).cos(), (w * h).sin());
        let m: [[Cplx; 3]; 3] = core::array::from_fn(|i| {
            core::array::from_fn(|j| {
                let a = ad[i][j] - bd[i] * k[j];
                (if i == j { z.0 } else { 0.0 } - a, if i == j { z.1 } else { 0.0 })
            })
        });
        let mut m0 = m;
        for (i, row) in m0.iter_mut().enumerate() {
            row[0] = (bd[i] * k[0], 0.0);
        }
        let (n, d) = (det(m0), det(m));
        ((n.0 * n.0 + n.1 * n.1) / (d.0 * d.0 + d.1 * d.1)).sqrt()
    };
    assert!((gain(1e-6) - 1.0).abs() < 1e-6, "axis {axis}: LQR closed loop DC gain {}", gain(1e-6));
    let (mut lo, mut hi) = (1e-3, 200.0);
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        if gain(mid) > core::f64::consts::FRAC_1_SQRT_2 { lo = mid } else { hi = mid }
    }
    lo
}

#[test]
fn the_controller_bandwidth_matches_the_lqr_closed_loop_bandwidth() {
    for (axis, wc) in BANDWIDTH_CTL_RADS.into_iter().enumerate() {
        let lqr = lqr_bandwidth_rads(axis);
        let ladrc = f(wc) *(2f64.powf(1.0 / 3.0) - 1.0).sqrt();
        println!("axis {axis}: LQR -3 dB {lqr:.3} rad/s, LADRC (s + w_c)^3 -3 dB {ladrc:.3} rad/s");
        assert!((ladrc - lqr).abs() <= 0.01 * lqr, "axis {axis}: {ladrc} vs {lqr}");
    }
}

fn linear_closed_loop_decays(axis: usize, scale: f64, lag_s: f64) -> [f64; 3] {
    let (ad, bd) = zoh(f(INERTIA_MARV_TOML_CAD_NM_PER_RADS2[axis]) * scale, lag_s, 1.25e-3);
    let [kp, kd, kt, l1, lt, ld] = pinned(axis).map(f);
    let (b0, pole, h, env) = (1.0 / f(INERTIA_MARV_TOML_CAD_NM_PER_RADS2[axis]), 1.0 / f(LAG_DESIGN_S), 1.25e-3, f(TORQUE_ENVELOPE_NM[axis]));
    let mut x = [0.2, 0.0, 0.0];
    let (mut w_hat, mut tau_hat, mut d_hat, mut applied, mut queued) = (0.0, 0.0, 0.0, 0.0, 0.0);
    for _ in 0..8_000 {
        let e = x[1] - w_hat;
        let w_next = w_hat + h * (b0 * tau_hat + l1 * e);
        let tau_next = tau_hat + h * (pole * (applied + d_hat - tau_hat) + lt * e);
        d_hat += h * ld * e;
        (w_hat, tau_hat) = (w_next, tau_next);
        applied = (-kp * x[0] - kd * w_hat + kt * tau_hat - d_hat).clamp(-env, env);
        let u = queued;
        queued = applied;
        x = core::array::from_fn(|i| (0..3).map(|j| ad[i][j] * x[j]).sum::<f64>() + bd[i] * u);
    }
    x
}

#[test]
fn b0_mismatch_the_design_loop_is_stable_at_every_card_inertia_and_lag_with_the_transport_delay() {
    for axis in 0..3 {
        for scale in [0.75, 1.0, 1.25] {
            for lag_s in [0.03, 0.045, 0.0525, 0.06] {
                let x = linear_closed_loop_decays(axis, scale, lag_s);
                assert!(x.iter().all(|v| v.abs() < 1e-6), "axis {axis} inertia x{scale} lag {lag_s}: {x:?}");
            }
        }
    }
}

const H_S: f64 = 1.25e-3;
const SUB: usize = 5;

struct Body {
    inertia: [f64; 3],
    lag_up_s: f64,
    lag_down_s: f64,
    q: [f64; 4],
    w: [f64; 3],
    up: [f64; 3],
    down: [f64; 3],
    queued: [f32; 3],
    disturbance_nm: [f64; 3],
}

impl Body {
    fn new(scale: f64, lag_up_s: f64, lag_down_s: f64) -> Self {
        Body {
            inertia: INERTIA_MARV_TOML_CAD_NM_PER_RADS2.map(|j| f64::from(j) * scale),
            lag_up_s,
            lag_down_s,
            q: [1.0, 0.0, 0.0, 0.0],
            w: [0.0; 3],
            up: [0.0; 3],
            down: [0.0; 3],
            queued: [0.0; 3],
            disturbance_nm: [0.0; 3],
        }
    }

    fn nav(&self, k: u64) -> NavState {
        NavState {
            t_us: 1_000_000 + k * 1_250,
            attitude_quat: self.q.map(|v| v as f32),
            rates_rads: self.w.map(|v| v as f32),
            velocity_mps: [0.0; 3],
            position_m: [0.0; 3],
            valid: all_valid(),
            sigma: None,
        }
    }

    fn advance(&mut self, command_nm: [f32; 3]) {
        let applied = self.queued.map(f64::from);
        self.queued = command_nm;
        let dt = H_S / SUB as f64;
        let (gu, gd) = (1.0 - (-dt / self.lag_up_s).exp(), 1.0 - (-dt / self.lag_down_s).exp());
        for _ in 0..SUB {
            let mut tau = [0.0; 3];
            for i in 0..3 {
                self.up[i] += gu * (applied[i] - self.up[i]);
                self.down[i] += gd * (applied[i] - self.down[i]);
                tau[i] = 0.5 * (self.up[i] + self.down[i]) + self.disturbance_nm[i];
            }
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

const FS_HZ: f32 = 800.0;
const PERIOD_US: u64 = 1_250;

fn weight_n() -> f32 {
    Settings::DEFAULT.ref_n
}

fn ground_n() -> f32 {
    Tuning::DEFAULT.ground_thrust_g * (weight_n() / GRAVITY_MPS2) * GRAVITY_MPS2
}

fn pid() -> CascadedPid {
    CascadedPid::new(&Tuning::DEFAULT, FS_HZ, weight_n())
}

fn controller() -> CtlContract<Ladrc> {
    CtlContract::new(&Tuning::DEFAULT, FS_HZ, weight_n(), Ladrc::new())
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

fn rates_sp(rates_rads: [f32; 3], thrust_n: f32) -> Setpoint {
    Setpoint::Rates { rates_rads, thrust_n }
}

struct Response {
    rise_s: f64,
    overshoot_frac: f64,
    settle_s: f64,
    cross_rad: f64,
}

const STEP_RAD: f32 = 0.2;

fn step_response(axis: usize, scale: f64, lag_up_s: f64, lag_down_s: f64) -> Response {
    let mut c = controller();
    let mut body = Body::new(scale, lag_up_s, lag_down_s);
    let sp = attitude(about(axis, STEP_RAD));
    let mut y = Vec::new();
    let mut cross: f64 = 0.0;
    for k in 0..(3.0 / H_S) as u64 {
        let d = c.update(&body.nav(k), &sp, &NO_LIMIT).unwrap();
        body.advance(d.torque_nm);
        y.push(body.angle_rad(axis));
        for other in (0..3).filter(|o| *o != axis) {
            cross = cross.max(body.angle_rad(other).abs());
        }
    }
    let target = f64::from(STEP_RAD);
    let first = |frac: f64| y.iter().position(|v| *v >= frac * target).map(|i| (i + 1) as f64 * H_S);
    let rise_s = first(0.9).unwrap_or(f64::INFINITY) - first(0.1).unwrap_or(0.0);
    let peak = y.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let settle_s = y.iter().rposition(|v| (v - target).abs() > 0.02 * target).map_or(0.0, |i| (i + 2) as f64 * H_S);
    assert_eq!(c.fallbacks(), 0);
    Response {
        rise_s,
        overshoot_frac: (peak - target) / target,
        settle_s,
        cross_rad: cross,
    }
}

const RISE_ROLL_PITCH_S: (f64, f64) = (0.15, 0.21);
const RISE_YAW_S: (f64, f64) = (0.38, 0.56);
const OVERSHOOT_FRAC: f64 = 0.02;
const SETTLE_ROLL_PITCH_S: f64 = 0.45;
const SETTLE_YAW_S: f64 = 1.0;
const CROSS_RAD: f64 = 0.01;
const LAG_SWEEP_S: [(f32, f32); 3] = [(LAG_UP_MARV_TOML_S, LAG_DOWN_MARV_TOML_S), (0.03, 0.03), (0.06, 0.06)];

#[test]
fn a_0_2_rad_attitude_step_meets_the_bounds_set_from_the_design_at_every_card_inertia_and_lag() {
    let mut seen = Vec::new();
    for axis in 0..3 {
        let (rise, settle) = if axis < 2 { (RISE_ROLL_PITCH_S, SETTLE_ROLL_PITCH_S) } else { (RISE_YAW_S, SETTLE_YAW_S) };
        for scale in [0.75, 1.0, 1.25] {
            for (up, down) in LAG_SWEEP_S {
                let r = step_response(axis, scale, f64::from(up), f64::from(down));
                seen.push(format!(
                    "axis {axis} inertia x{scale} lag {up}/{down}: rise {:.3} s overshoot {:.2} % settle {:.3} s cross {:.5} rad",
                    r.rise_s,
                    100.0 * r.overshoot_frac,
                    r.settle_s,
                    r.cross_rad
                ));
                assert!(rise.0 <= r.rise_s && r.rise_s <= rise.1, "{}", seen.join("\n"));
                assert!(r.overshoot_frac <= OVERSHOOT_FRAC, "{}", seen.join("\n"));
                assert!(r.settle_s <= settle, "{}", seen.join("\n"));
                assert!(r.cross_rad < CROSS_RAD, "{}", seen.join("\n"));
            }
        }
    }
    println!("{}", seen.join("\n"));
}

const DISTURBANCES_NM: [(usize, f64); 3] = [(0, 0.05), (1, -0.05), (2, 0.01)];
const DIST_PEAK_RAD: [f64; 3] = [0.008, 0.008, 0.009];
const DIST_SETTLE_S: [f64; 3] = [0.4, 0.4, 1.3];
const DIST_STEADY_RAD: f64 = 1e-4;
const DIST_ESTIMATE_FRAC: f64 = 0.01;

#[test]
fn a_constant_disturbance_torque_leaves_no_steady_state_error_and_the_observer_finds_it() {
    let mut seen = Vec::new();
    for (axis, d_nm) in DISTURBANCES_NM {
        for scale in [0.75, 1.0, 1.25] {
            let mut c = controller();
            let mut body = Body::new(scale, f64::from(LAG_UP_MARV_TOML_S), f64::from(LAG_DOWN_MARV_TOML_S));
            let sp = attitude([1.0, 0.0, 0.0, 0.0]);
            let (mut peak, mut last_out_s, mut steady, mut estimate_err): (f64, f64, f64, f64) = (0.0, 0.0, 0.0, 0.0);
            let mut errors = Vec::new();
            for k in 0..(7.0 / H_S) as u64 {
                let t_s = k as f64 * H_S;
                body.disturbance_nm[axis] = if (0.5..4.5).contains(&t_s) { d_nm } else { 0.0 };
                let out = c.update(&body.nav(k), &sp, &NO_LIMIT).unwrap();
                body.advance(out.torque_nm);
                let e = body.angle_rad(axis);
                if (0.5..4.5).contains(&t_s) {
                    peak = peak.max(e.abs());
                    errors.push((t_s, e.abs()));
                }
                if (4.4..4.5).contains(&t_s) {
                    steady = steady.max(e.abs());
                    let d_hat = f64::from(c.law().disturbance_estimate_nm()[axis]);
                    estimate_err = estimate_err.max((d_hat - d_nm).abs() / d_nm.abs());
                }
            }
            for (t_s, e) in errors {
                if e > 0.02 * peak {
                    last_out_s = t_s - 0.5;
                }
            }
            let back = body.angle_rad(axis).abs();
            seen.push(format!(
                "axis {axis} inertia x{scale} {d_nm} N m: peak {peak:.5} rad settle {last_out_s:.3} s steady {steady:.2e} rad estimate error {:.3} % after removal {back:.2e} rad",
                100.0 * estimate_err
            ));
            let msg = seen.join("\n");
            assert!(peak <= DIST_PEAK_RAD[axis], "{msg}");
            assert!(last_out_s <= DIST_SETTLE_S[axis], "{msg}");
            assert!(steady <= DIST_STEADY_RAD, "{msg}");
            assert!(estimate_err <= DIST_ESTIMATE_FRAC, "{msg}");
            assert!(back <= DIST_STEADY_RAD, "{msg}");
            assert_eq!(c.fallbacks(), 0);
        }
    }
    println!("{}", seen.join("\n"));
}

const SINE_HZ: f64 = 0.2;
const SINE_NM: [(usize, f64); 2] = [(0, 0.05), (2, 0.01)];
const SINE_ANGLE_RAD: [f64; 3] = [1.3e-3, 1.3e-3, 4.5e-3];
const SINE_ESTIMATE_FRAC: [f64; 3] = [0.04, 0.04, 0.05];

#[test]
fn a_slowly_varying_disturbance_torque_is_tracked_by_the_observer_and_leaves_a_small_error() {
    let mut seen = Vec::new();
    for (axis, amp_nm) in SINE_NM {
        let mut c = controller();
        let mut body = Body::new(1.0, f64::from(LAG_UP_MARV_TOML_S), f64::from(LAG_DOWN_MARV_TOML_S));
        let sp = attitude([1.0, 0.0, 0.0, 0.0]);
        let (mut angle, mut estimate): (f64, f64) = (0.0, 0.0);
        for k in 0..(10.0 / H_S) as u64 {
            let t_s = k as f64 * H_S;
            let d = amp_nm * (2.0 * core::f64::consts::PI * SINE_HZ * t_s).sin();
            body.disturbance_nm[axis] = d;
            let out = c.update(&body.nav(k), &sp, &NO_LIMIT).unwrap();
            if t_s >= 5.0 {
                let d_hat = f64::from(c.law().disturbance_estimate_nm()[axis]);
                estimate = estimate.max((d_hat - d).abs() / amp_nm);
            }
            body.advance(out.torque_nm);
            if t_s >= 5.0 {
                angle = angle.max(body.angle_rad(axis).abs());
            }
        }
        seen.push(format!("axis {axis} {amp_nm} N m at {SINE_HZ} Hz: angle {angle:.2e} rad, estimate error {:.2} % of the amplitude", 100.0 * estimate));
        assert!(angle <= SINE_ANGLE_RAD[axis], "{}", seen.join("\n"));
        assert!(estimate <= SINE_ESTIMATE_FRAC[axis], "{}", seen.join("\n"));
    }
    println!("{}", seen.join("\n"));
}

#[test]
fn a_rates_setpoint_is_tracked_without_the_gyroscopic_offset() {
    let mut c = controller();
    let mut body = Body::new(1.0, f64::from(LAG_UP_MARV_TOML_S), f64::from(LAG_DOWN_MARV_TOML_S));
    let want = [1.0f64, -0.5, 0.3];
    let sp = rates_sp(want.map(|v| v as f32), weight_n());
    for k in 0..(1.5 / H_S) as u64 {
        let out = c.update(&body.nav(k), &sp, &NO_LIMIT).unwrap();
        body.advance(out.torque_nm);
    }
    let [jx, jy, jz] = body.inertia;
    let [p, q, r] = want;
    let gyro_nm = [(jz - jy) * q * r, (jx - jz) * r * p, (jy - jx) * p * q];
    for i in 0..3 {
        let lqr_offset = gyro_nm[i] * (1.0 + f64::from(K_LAG_RATIO[i])) / f64::from(K_RATE_NM_PER_RADS[i]);
        let err = (body.w[i] - want[i]).abs();
        println!("axis {i}: error {err:.2e} rad/s (LQR offset {lqr_offset:.2e})");
        assert!(err <= 1e-4, "axis {i}: {:?}", body.w);
        let d_hat = f64::from(c.law().disturbance_estimate_nm()[i]);
        assert!((d_hat + gyro_nm[i]).abs() <= 0.05 * gyro_nm[i].abs().max(1e-4), "axis {i}: {d_hat} vs {}", -gyro_nm[i]);
    }
}

const SAT_RATE_RADS: f32 = 20.0;
const SAT_DIST_FRAC: f32 = 0.05;
const SAT_OVERSHOOT_FRAC: f64 = 0.02;
const SAT_STEPS_MIN: usize = 50;

#[test]
fn a_saturated_output_feeds_the_observer_the_applied_torque_and_does_not_wind_up() {
    let mut c = controller();
    let mut body = Body::new(1.0, f64::from(LAG_UP_MARV_TOML_S), f64::from(LAG_DOWN_MARV_TOML_S));
    let sp = rates_sp([0.0, 0.0, SAT_RATE_RADS], weight_n());
    let env = TORQUE_ENVELOPE_NM[2];
    let (mut saturated, mut d_peak, mut w_peak): (usize, f32, f64) = (0, 0.0, 0.0);
    for k in 0..(2.0 / H_S) as u64 {
        let out = c.update(&body.nav(k), &sp, &NO_LIMIT).unwrap();
        saturated += usize::from(out.torque_nm[2].abs() == env);
        d_peak = d_peak.max(c.law().disturbance_estimate_nm()[2].abs());
        body.advance(out.torque_nm);
        w_peak = w_peak.max(body.w[2]);
    }
    let want = f64::from(SAT_RATE_RADS);
    let overshoot = (w_peak - want) / want;
    println!("saturated {saturated} steps, |d_hat| peak {d_peak:.4} N m ({:.2} % of the envelope), overshoot {:.3} %", 100.0 * d_peak / env, 100.0 * overshoot);
    assert!(saturated >= SAT_STEPS_MIN, "{saturated}");
    assert!(d_peak <= SAT_DIST_FRAC * env, "{d_peak}");
    assert!(overshoot <= SAT_OVERSHOOT_FRAC, "{overshoot}");
    assert!((body.w[2] - want).abs() <= 1e-3, "{:?}", body.w);
    assert_eq!(c.fallbacks(), 0);
}

fn hover_nav(t_us: u64) -> NavState {
    NavState {
        t_us,
        attitude_quat: [0.995_004_2, 0.099_833_42, 0.0, 0.0],
        rates_rads: [0.3, -0.2, 0.1],
        velocity_mps: [0.0; 3],
        position_m: [0.0; 3],
        valid: all_valid(),
        sigma: None,
    }
}

fn level_nav(t_us: u64) -> NavState {
    NavState {
        attitude_quat: [1.0, 0.0, 0.0, 0.0],
        rates_rads: [0.0; 3],
        ..hover_nav(t_us)
    }
}

#[test]
fn a_limited_axis_freezes_the_disturbance_estimate_in_the_growing_direction_only() {
    let mut c = controller();
    let sp = rates_sp([4.0, -3.0, 1.0], weight_n());
    let roll_limited = Saturation { roll: true, ..NO_LIMIT };
    let mut t = 1_000_000;
    for _ in 0..5 {
        t += PERIOD_US;
        c.update(&level_nav(t), &sp, &NO_LIMIT).unwrap();
    }
    let before = c.law().disturbance_estimate_nm();
    assert!(before[0] < 0.0 && before[1] > 0.0 && before[2] < 0.0, "{before:?}");
    let mut prev = before;
    for k in 0..200 {
        t += PERIOD_US;
        let d = c.update(&level_nav(t), &sp, &roll_limited).unwrap();
        let now = c.law().disturbance_estimate_nm();
        assert!(now[0].abs() <= prev[0].abs(), "step {k}: the limited roll estimate grew: {prev:?} -> {now:?}");
        assert!(now[1].abs() >= prev[1].abs() && now[2].abs() >= prev[2].abs(), "step {k}: {prev:?} -> {now:?}");
        assert!(admissible_torque(&d.torque_nm));
        prev = now;
    }
    assert_eq!(prev[0].to_bits(), before[0].to_bits());
    assert!(prev[1].abs() > 1.5 * before[1].abs() && prev[2].abs() > 1.5 * before[2].abs(), "{before:?} -> {prev:?}");
    let calm = rates_sp([0.0; 3], weight_n());
    let mut shrunk = c.law().disturbance_estimate_nm()[0].abs();
    let mut fell = false;
    for _ in 0..50 {
        t += PERIOD_US;
        c.update(&level_nav(t), &calm, &roll_limited).unwrap();
        let now = c.law().disturbance_estimate_nm()[0].abs();
        assert!(now <= shrunk);
        fell |= now < shrunk;
        shrunk = now;
    }
    assert!(fell, "a limited estimate must still shrink");
}

#[test]
fn below_ground_thrust_the_observer_restarts_every_step_and_the_torque_still_acts() {
    let mut c = controller();
    let below = ground_n() * 0.99;
    let mut t = 1_000_000;
    let sp = |thrust_n| rates_sp([2.0, -2.0, 1.0], thrust_n);
    for k in 0..300 {
        t += PERIOD_US;
        let wobble_rads = 0.05 * (k % 7) as f32;
        let nav = NavState {
            rates_rads: [0.3 + wobble_rads, -0.2 - wobble_rads, 0.1 + wobble_rads],
            ..hover_nav(t)
        };
        let d = c.update(&nav, &sp(below), &NO_LIMIT).unwrap();
        assert_eq!(c.law().disturbance_estimate_nm(), [0.0; 3], "step {k}");
        assert_eq!(c.law().torque_estimate_nm(), [0.0; 3], "step {k}");
        assert_eq!(c.law().rate_estimate_rads().map(f32::to_bits), nav.rates_rads.map(f32::to_bits), "step {k}");
        let want: [f32; 3] = core::array::from_fn(|i| KD_NM_PER_RADS[i] * ([2.0, -2.0, 1.0][i] - nav.rates_rads[i]));
        assert_eq!(d.torque_nm.map(f32::to_bits), want.map(f32::to_bits), "step {k}");
        assert!(d.torque_nm[0] > 0.0 && d.torque_nm[1] < 0.0 && d.torque_nm[2] > 0.0, "step {k}");
    }
    for _ in 0..3 {
        t += PERIOD_US;
        c.update(&hover_nav(t), &sp(ground_n()), &NO_LIMIT).unwrap();
    }
    let law = c.law();
    let running = law.torque_estimate_nm().iter().chain(&law.disturbance_estimate_nm()).all(|v| *v != 0.0);
    assert!(running, "at ground thrust the observer runs again: {law:?}");
}

#[test]
fn reset_returns_the_ladrc_and_the_contract_to_a_fresh_start_bit_for_bit() {
    let run = |c: &mut CtlContract<Ladrc>, k0: u64| {
        let mut body = Body::new(1.0, 0.045, 0.06);
        body.disturbance_nm = [0.02, -0.01, 0.005];
        let sp = attitude(about(0, 0.3));
        let mut out = Vec::new();
        for k in 0..400 {
            let d = c.update(&body.nav(k0 + k), &sp, &NO_LIMIT).unwrap();
            body.advance(d.torque_nm);
            out.push(d.torque_nm.map(f32::to_bits));
        }
        out
    };
    let mut fresh = controller();
    let mut used = controller();
    let first = run(&mut used, 0);
    assert!(used.law().disturbance_estimate_nm().iter().all(|d| *d != 0.0));
    used.reset();
    assert_eq!(*used.law(), Ladrc::new());
    assert_eq!(used.law().disturbance_estimate_nm(), [0.0; 3]);
    assert_eq!(used.rate_log().p_nm, [0.0; 3]);
    assert_eq!(run(&mut used, 10_000), run(&mut fresh, 10_000));
    assert_eq!(first, run(&mut controller(), 0));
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

fn script_setpoint(r: &mut Rng, k: usize) -> Setpoint {
    let thrust_n = 7.0 + 7.0 * r.unit();
    match (k / 250) % 5 {
        0 => rates_sp([r.unit() * 3.0, r.unit() * 3.0, r.unit()], thrust_n),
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
        _ => rates_sp([0.0; 3], thrust_n),
    }
}

fn act<C: Controller>(c: &mut C, k: usize) {
    match k {
        600 => c.set_gains(&Gains::MIN),
        1_100 => c.set_thrust_ref(10.5, 2.2),
        1_700 => c.set_speed_limit_xy(1.5),
        2_100 => c.set_rotor_hz([Some(180.0), Some(185.0), None, Some(190.0)], true),
        1_400 | 3_000 => c.reset(),
        _ => {}
    }
}

fn thrust_bits(d: &Result<ThrustTorque, Refused>) -> Option<u32> {
    d.as_ref().ok().map(|t| t.thrust_n.to_bits())
}

#[test]
fn contract_thrust_and_refusals_are_the_pids_bit_for_bit_with_the_ladrc_inside() {
    let mut bare = pid();
    let mut c = controller();
    let mut r = Rng(0x1234_5678);
    let mut t_us = 1_000_000u64;
    let (mut refused, mut differ, mut ground, mut air) = (0, 0, 0, 0);
    let mut ground_thrust_n = ground_n();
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
        let sp = script_setpoint(&mut r, k);
        let limited = Saturation {
            roll: r.bit(5),
            pitch: r.bit(5),
            yaw: r.bit(4),
            thrust_low: r.bit(7),
            thrust_high: r.bit(7),
        };
        act(&mut bare, k);
        act(&mut c, k);
        if k == 1_100 {
            ground_thrust_n = Tuning::DEFAULT.ground_thrust_g * (10.5 / GRAVITY_MPS2) * GRAVITY_MPS2;
        }
        let p = bare.update(&nav, &sp, &limited);
        let d = c.update(&nav, &sp, &limited);
        assert_eq!(d.is_err(), p.is_err(), "step {k}");
        assert_eq!(thrust_bits(&d), thrust_bits(&p), "step {k}");
        assert_eq!(c.attitude_setpoint_quat().map(f32::to_bits), bare.attitude_setpoint_quat().map(f32::to_bits), "step {k}");
        match (&d, &p) {
            (Ok(d), Ok(p)) => {
                assert!(admissible_torque(&d.torque_nm), "step {k}: {d:?}");
                assert_eq!(c.rate_log().p_nm.map(f32::to_bits), d.torque_nm.map(f32::to_bits), "step {k}");
                assert!(c.law().disturbance_estimate_nm().iter().zip(TORQUE_ENVELOPE_NM).all(|(v, e)| v.abs() <= e));
                differ += usize::from(d.torque_nm.map(f32::to_bits) != p.torque_nm.map(f32::to_bits));
                if p.thrust_n < ground_thrust_n {
                    ground += 1;
                } else {
                    air += 1;
                }
            }
            _ => refused += 1,
        }
    }
    assert_eq!(c.fallbacks(), 0, "the LADRC never left the envelope here, so every Ok step was the LADRC's torque");
    assert!(refused > 50 && differ > 3_000 && ground > 100 && air > 1_000, "refused {refused} differ {differ} ground {ground} air {air}");
}

#[test]
fn contract_a_nan_torque_from_the_ladrc_gives_the_pid_torque_latched_until_reset() {
    let mut bare = pid();
    let mut c = controller();
    let sp = attitude([1.0, 0.0, 0.0, 0.0]);
    let poisoned = attitude([f32::NAN, 0.0, 0.0, 0.0]);
    let mut t = 1_000_000;
    for round in 1..=2u32 {
        let mut frozen = None;
        for k in 1..=120usize {
            t += PERIOD_US;
            let nav = hover_nav(t);
            let s = if k == 40 { poisoned } else { sp };
            let (d, p) = (c.update(&nav, &s, &NO_LIMIT).unwrap(), bare.update(&nav, &s, &NO_LIMIT).unwrap());
            assert_eq!(d.thrust_n.to_bits(), p.thrust_n.to_bits(), "step {k}");
            if k < 40 {
                assert!(!c.fallen_back(), "step {k}");
                assert_ne!(d.torque_nm.map(f32::to_bits), p.torque_nm.map(f32::to_bits), "step {k}: the LADRC's torque is not the PID's");
                assert!(admissible_torque(&d.torque_nm), "step {k}");
            } else {
                assert!(c.fallen_back(), "step {k}");
                assert_eq!(c.fallbacks(), round, "step {k}");
                assert_eq!(d.torque_nm.map(f32::to_bits), p.torque_nm.map(f32::to_bits), "step {k}: not the PID torque");
                let law = c.law();
                let state = [law.rate_estimate_rads(), law.torque_estimate_nm(), law.disturbance_estimate_nm()].map(|v| v.map(f32::to_bits));
                assert_eq!(*frozen.get_or_insert(state), state, "step {k}: the LADRC ran while latched");
                if k > 40 {
                    assert!(p.torque_nm.iter().all(|v| v.is_finite()), "step {k}");
                }
            }
        }
        c.reset();
        bare.reset();
        assert!(!c.fallen_back());
        assert_eq!(*c.law(), Ladrc::new());
        assert_eq!(c.fallbacks(), round);
    }
}

#[test]
fn the_ladrc_torque_and_disturbance_estimate_stay_inside_the_envelope_for_any_sound_input() {
    let mut c = controller();
    let mut r = Rng(99);
    let mut t = 1_000_000;
    for k in 0..20_000 {
        t += PERIOD_US;
        let flip = [0.0, 1.0, 0.0, 0.0];
        let q = if k % 3 == 0 { flip } else { r.quat(3.0) };
        let nav = NavState {
            attitude_quat: q,
            rates_rads: [r.unit() * 1e3, r.unit() * 1e3, r.unit() * 1e3],
            ..level_nav(t)
        };
        let sp = if k % 2 == 0 {
            Setpoint::Attitude {
                attitude_quat: r.quat(3.0),
                heading_rate_rads: r.unit() * 50.0,
                thrust_n: 2.0 * weight_n(),
            }
        } else {
            rates_sp([r.unit() * 1e3, r.unit() * 1e3, r.unit() * 1e3], 2.0 * weight_n())
        };
        let lim = Saturation {
            roll: r.bit(2),
            pitch: r.bit(2),
            yaw: r.bit(2),
            ..NO_LIMIT
        };
        let d = c.update(&nav, &sp, &lim).unwrap();
        assert!(admissible_torque(&d.torque_nm), "step {k}: {d:?}");
        let law = c.law();
        assert!(law.disturbance_estimate_nm().iter().zip(TORQUE_ENVELOPE_NM).all(|(v, e)| v.abs() <= e), "step {k}");
        assert!(law.rate_estimate_rads().iter().chain(&law.torque_estimate_nm()).all(|v| v.is_finite()), "step {k}");
    }
    assert_eq!(c.fallbacks(), 0);
}
