#![cfg(feature = "lab")]

use fw_core::calib::GRAVITY_MPS2;
use fw_flight::gnc::{Controller, NavState, Saturation, Setpoint, Valid};
use fw_flight::hover_ref::Settings;
use fw_flight::lab::ctl::{CtlContract, LawInput, TORQUE_ENVELOPE_NM, TorqueLaw, admissible_torque};
use fw_flight::lab::lqi::{
    ANGLE_TO_RATE_PER_S, BRYSON_INTEGRAL_RAD, INTEGRAL_LIMIT_RAD, INTEGRAL_TORQUE_SHARE_FRAC, K_ANGLE_NM_PER_RAD,
    K_INTEGRAL_NM_PER_RAD, K_LAG_RATIO, K_RATE_NM_PER_RADS, Lqi,
};
use fw_flight::lab::lqr::{
    self, BRYSON_ANGLE_RAD, BRYSON_RATE_RADS, BRYSON_TORQUE_NM, DESIGN_PERIOD_S, INERTIA_MARV_TOML_CAD_NM_PER_RADS2,
    LAG_DESIGN_S, LAG_DOWN_MARV_TOML_S, LAG_UP_MARV_TOML_S,
};
use fw_flight::pid::CascadedPid;
use fw_flight::tuning::Tuning;

type M<const N: usize> = [[f64; N]; N];

fn mat_mul<const N: usize>(a: &M<N>, b: &M<N>) -> M<N> {
    core::array::from_fn(|i| core::array::from_fn(|j| (0..N).map(|k| a[i][k] * b[k][j]).sum()))
}

fn expm<const N: usize>(m: &M<N>) -> M<N> {
    let eye: M<N> = core::array::from_fn(|i| core::array::from_fn(|j| f64::from(u8::from(i == j))));
    let (mut e, mut term) = (eye, eye);
    for k in 1..40 {
        term = mat_mul(&term, m).map(|row| row.map(|v| v / f64::from(k)));
        for i in 0..N {
            for j in 0..N {
                e[i][j] += term[i][j];
            }
        }
    }
    e
}

fn augmented(inertia: f64, lag_s: f64, angle_to_rate_per_s: f64, h_s: f64) -> (M<4>, [f64; 4]) {
    let mut m = [[0.0; 5]; 5];
    m[0][1] = angle_to_rate_per_s * h_s;
    m[0][2] = h_s;
    m[1][2] = h_s;
    m[2][3] = h_s / inertia;
    m[3][3] = -h_s / lag_s;
    m[3][4] = h_s / lag_s;
    let e = expm(&m);
    (core::array::from_fn(|i| core::array::from_fn(|j| e[i][j])), core::array::from_fn(|i| e[i][4]))
}

fn rates_only(inertia: f64, lag_s: f64, h_s: f64) -> (M<3>, [f64; 3]) {
    let (ad, bd) = augmented(inertia, lag_s, 0.0, h_s);
    let keep = [0, 2, 3];
    (core::array::from_fn(|i| core::array::from_fn(|j| ad[keep[i]][keep[j]])), keep.map(|i| bd[i]))
}

fn dare_gain<const N: usize>(ad: &M<N>, bd: &[f64; N], q: [f64; N], r: f64) -> [f64; N] {
    let mut p: M<N> = core::array::from_fn(|i| core::array::from_fn(|j| if i == j { q[i] } else { 0.0 }));
    for _ in 0..1_000_000 {
        let pa = mat_mul(&p, ad);
        let pb: [f64; N] = core::array::from_fn(|i| (0..N).map(|k| p[i][k] * bd[k]).sum());
        let s = r + (0..N).map(|i| bd[i] * pb[i]).sum::<f64>();
        let bpa: [f64; N] = core::array::from_fn(|j| (0..N).map(|i| bd[i] * pa[i][j]).sum());
        let next: M<N> = core::array::from_fn(|i| {
            core::array::from_fn(|j| {
                let apa: f64 = (0..N).map(|k| ad[k][i] * pa[k][j]).sum();
                (if i == j { q[i] } else { 0.0 }) + apa - bpa[i] * bpa[j] / s
            })
        });
        let change = (0..N * N).map(|n| (next[n / N][n % N] - p[n / N][n % N]).abs()).fold(0.0, f64::max);
        let size = (0..N * N).map(|n| next[n / N][n % N].abs()).fold(0.0, f64::max);
        p = next;
        if change <= 1e-15 * size {
            return bpa.map(|v| v / s);
        }
    }
    panic!("the Riccati iteration did not converge");
}

fn design_gain(axis: usize) -> [f64; 4] {
    let f = |v: f32| f64::from(v);
    let (ad, bd) = augmented(
        f(INERTIA_MARV_TOML_CAD_NM_PER_RADS2[axis]),
        f(LAG_DESIGN_S),
        f(ANGLE_TO_RATE_PER_S[axis]),
        f(DESIGN_PERIOD_S),
    );
    let q = [
        1.0 / f(BRYSON_INTEGRAL_RAD[axis]).powi(2),
        1.0 / f(BRYSON_ANGLE_RAD[axis]).powi(2),
        1.0 / f(BRYSON_RATE_RADS[axis]).powi(2),
        0.0,
    ];
    dare_gain(&ad, &bd, q, 1.0 / f(BRYSON_TORQUE_NM[axis]).powi(2))
}

fn gains(axis: usize) -> [f64; 4] {
    [K_INTEGRAL_NM_PER_RAD[axis], K_ANGLE_NM_PER_RAD[axis], K_RATE_NM_PER_RADS[axis], K_LAG_RATIO[axis]].map(f64::from)
}

#[test]
fn the_gains_are_the_discrete_lqr_of_the_card_rigid_body_with_motor_lag_and_the_integral_state() {
    assert_eq!(INERTIA_MARV_TOML_CAD_NM_PER_RADS2, [5.154_68e-3, 4.953_42e-3, 9.219_342e-3]);
    assert_eq!((LAG_UP_MARV_TOML_S, LAG_DOWN_MARV_TOML_S, DESIGN_PERIOD_S), (0.045, 0.06, 1.25e-3));
    assert_eq!(LAG_DESIGN_S, 0.5 * (0.045 + 0.06));
    assert_eq!(BRYSON_INTEGRAL_RAD, BRYSON_ANGLE_RAD.map(|b| 0.5 * b));
    for ((c, k), r) in ANGLE_TO_RATE_PER_S.into_iter().zip(lqr::K_ANGLE_NM_PER_RAD).zip(lqr::K_RATE_NM_PER_RADS) {
        assert_eq!(c, k / r);
    }
    let got: Vec<[f64; 4]> = (0..3).map(design_gain).collect();
    let as_f32: Vec<[f32; 4]> = got.iter().map(|k| k.map(|v| v as f32)).collect();
    let want: Vec<[f32; 4]> = (0..3)
        .map(|i| [K_INTEGRAL_NM_PER_RAD[i], K_ANGLE_NM_PER_RAD[i], K_RATE_NM_PER_RADS[i], K_LAG_RATIO[i]])
        .collect();
    assert_eq!(as_f32, want, "recomputed {got:?}");
}

#[test]
fn the_integral_limit_holds_a_tenth_of_the_envelope_in_the_steady_state() {
    assert_eq!(INTEGRAL_TORQUE_SHARE_FRAC, 0.1);
    for axis in 0..3 {
        let held_nm = K_INTEGRAL_NM_PER_RAD[axis] * INTEGRAL_LIMIT_RAD[axis] / (1.0 + K_LAG_RATIO[axis]);
        let want_nm = INTEGRAL_TORQUE_SHARE_FRAC * TORQUE_ENVELOPE_NM[axis];
        assert!((held_nm - want_nm).abs() <= 1e-6 * want_nm, "axis {axis}: {held_nm} vs {want_nm}");
    }
}

#[test]
fn the_design_closed_loop_is_stable_at_every_card_inertia_and_lag_for_attitude_and_rates() {
    for axis in 0..3 {
        let k = gains(axis);
        let c = f64::from(ANGLE_TO_RATE_PER_S[axis]);
        for scale in [0.75, 1.0, 1.25] {
            for lag_s in [0.03, 0.045, 0.0525, 0.06] {
                let inertia = f64::from(INERTIA_MARV_TOML_CAD_NM_PER_RADS2[axis]) * scale;
                let (ad, bd) = augmented(inertia, lag_s, c, 1.25e-3);
                let mut x = [0.0, 0.2, 0.0, 0.0];
                for _ in 0..16_000 {
                    let u = -(0..4).map(|j| k[j] * x[j]).sum::<f64>();
                    x = core::array::from_fn(|i| (0..4).map(|j| ad[i][j] * x[j]).sum::<f64>() + bd[i] * u);
                }
                assert!(x.iter().all(|v| v.abs() < 1e-6), "attitude axis {axis} scale {scale} lag {lag_s}: {x:?}");
                let (ad, bd) = rates_only(inertia, lag_s, 1.25e-3);
                let kr = [k[0], k[2], k[3]];
                let mut x = [0.0, 1.0, 0.0];
                for _ in 0..16_000 {
                    let u = -(0..3).map(|j| kr[j] * x[j]).sum::<f64>();
                    x = core::array::from_fn(|i| (0..3).map(|j| ad[i][j] * x[j]).sum::<f64>() + bd[i] * u);
                }
                assert!(x.iter().all(|v| v.abs() < 1e-6), "rates axis {axis} scale {scale} lag {lag_s}: {x:?}");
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

fn contract<L: TorqueLaw>(law: L) -> CtlContract<L> {
    CtlContract::new(&Tuning::DEFAULT, FS_HZ, weight_n(), law)
}

fn controller() -> CtlContract<Lqi> {
    contract(Lqi::new())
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

const SWEEP_SCALE: [f64; 3] = [0.75, 1.0, 1.25];
const SWEEP_LAG_S: [(f32, f32); 3] = [(LAG_UP_MARV_TOML_S, LAG_DOWN_MARV_TOML_S), (0.03, 0.03), (0.06, 0.06)];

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
        assert!(admissible_torque(&d.torque_nm));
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

const RISE_ROLL_PITCH_S: (f64, f64) = (0.13, 0.28);
const OVERSHOOT_ROLL_PITCH_FRAC: f64 = 0.01;
const SETTLE_ROLL_PITCH_S: f64 = 0.65;
const RISE_YAW_S: (f64, f64) = (0.38, 0.62);
const OVERSHOOT_YAW_FRAC: f64 = 0.01;
const SETTLE_YAW_S: f64 = 1.35;

#[test]
fn a_0_2_rad_attitude_step_meets_the_bounds_set_from_the_design_at_every_card_inertia_and_lag() {
    let mut seen = Vec::new();
    for axis in 0..3 {
        let (rise, over, settle) = if axis < 2 {
            (RISE_ROLL_PITCH_S, OVERSHOOT_ROLL_PITCH_FRAC, SETTLE_ROLL_PITCH_S)
        } else {
            (RISE_YAW_S, OVERSHOOT_YAW_FRAC, SETTLE_YAW_S)
        };
        for scale in SWEEP_SCALE {
            for (up, down) in SWEEP_LAG_S {
                let r = step_response(axis, scale, f64::from(up), f64::from(down));
                let tag = format!("axis {axis} inertia x{scale} lag {up}/{down}");
                seen.push(format!(
                    "{tag}: rise {:.3} s overshoot {:.3} % settle {:.3} s cross {:.5} rad",
                    r.rise_s,
                    100.0 * r.overshoot_frac,
                    r.settle_s,
                    r.cross_rad
                ));
                assert!(rise.0 <= r.rise_s && r.rise_s <= rise.1, "{}", seen.join("\n"));
                assert!(r.overshoot_frac <= over, "{}", seen.join("\n"));
                assert!(r.settle_s <= settle, "{}", seen.join("\n"));
                assert!(r.cross_rad < 0.01, "{}", seen.join("\n"));
            }
        }
    }
    println!("{}", seen.join("\n"));
}

const DISTURBANCE_NM: [f64; 3] = [0.05, -0.05, 0.01];
const DISTURBANCE_ON_S: (f64, f64) = (0.5, 4.5);
const DISTURBANCE_PEAK_OF_LQR_OFFSET_FRAC: f64 = 0.5;
const DISTURBANCE_BAND_OF_LQR_OFFSET_FRAC: f64 = 0.02;
const DISTURBANCE_SETTLE_S: [f64; 3] = [0.75, 0.75, 1.5];
const DISTURBANCE_RESIDUAL_RAD: f64 = 1e-5;

fn lqr_offset_rad(axis: usize, d_nm: f64) -> f64 {
    d_nm * (1.0 + f64::from(lqr::K_LAG_RATIO[axis])) / f64::from(lqr::K_ANGLE_NM_PER_RAD[axis])
}

#[test]
fn a_constant_disturbance_torque_leaves_no_steady_error_and_settles_inside_the_bound_at_every_inertia_and_lag() {
    let mut seen = Vec::new();
    for (axis, d_nm) in DISTURBANCE_NM.into_iter().enumerate() {
        let lqr_off = lqr_offset_rad(axis, d_nm).abs();
        let band = DISTURBANCE_BAND_OF_LQR_OFFSET_FRAC * lqr_off;
        for scale in SWEEP_SCALE {
            for (up, down) in SWEEP_LAG_S {
                let mut c = controller();
                let mut body = Body::new(scale, f64::from(up), f64::from(down));
                let sp = attitude([1.0, 0.0, 0.0, 0.0]);
                let (mut peak, mut settle_on, mut settle_off, mut residual): (f64, f64, f64, f64) = (0.0, 0.0, 0.0, f64::NAN);
                let mut held_rad = f32::NAN;
                for k in 0..(7.0 / H_S) as u64 {
                    let t_s = k as f64 * H_S;
                    let on = (DISTURBANCE_ON_S.0..DISTURBANCE_ON_S.1).contains(&t_s);
                    body.disturbance_nm[axis] = if on { d_nm } else { 0.0 };
                    let out = c.update(&body.nav(k), &sp, &NO_LIMIT).unwrap();
                    body.advance(out.torque_nm);
                    let e = body.angle_rad(axis);
                    peak = peak.max(e.abs());
                    if e.abs() > band {
                        if on {
                            settle_on = t_s + H_S - DISTURBANCE_ON_S.0;
                        } else if t_s >= DISTURBANCE_ON_S.1 {
                            settle_off = t_s + H_S - DISTURBANCE_ON_S.1;
                        }
                    }
                    if (DISTURBANCE_ON_S.1 - 0.01..DISTURBANCE_ON_S.1).contains(&t_s) {
                        residual = e.abs();
                        held_rad = c.law().integral_state_rad()[axis];
                    }
                }
                let held_want_rad = -d_nm * (1.0 + f64::from(K_LAG_RATIO[axis])) / f64::from(K_INTEGRAL_NM_PER_RAD[axis]);
                seen.push(format!(
                    "axis {axis} inertia x{scale} lag {up}/{down}: lqr offset {lqr_off:.5} rad, peak {peak:.5} rad, settle on {settle_on:.3} s off {settle_off:.3} s, residual {residual:.2e} rad, integral {held_rad:.6} vs {held_want_rad:.6} rad, end {:.2e} rad",
                    body.angle_rad(axis).abs()
                ));
                let msg = seen.join("\n");
                assert!(peak <= DISTURBANCE_PEAK_OF_LQR_OFFSET_FRAC * lqr_off, "{msg}");
                assert!(settle_on <= DISTURBANCE_SETTLE_S[axis] && settle_off <= DISTURBANCE_SETTLE_S[axis], "{msg}");
                assert!(residual <= DISTURBANCE_RESIDUAL_RAD, "{msg}");
                assert!((f64::from(held_rad) - held_want_rad).abs() <= 0.01 * held_want_rad.abs(), "{msg}");
                assert!(body.angle_rad(axis).abs() <= band, "{msg}");
                assert_eq!(c.fallbacks(), 0);
            }
        }
    }
    println!("{}", seen.join("\n"));
}

#[test]
fn a_disturbance_beyond_the_integral_limit_pins_the_integral_and_leaves_the_offset_the_gains_predict() {
    for (axis, over) in [(0usize, 1.1f64), (2, 1.25)] {
        let hold_nm = f64::from(INTEGRAL_TORQUE_SHARE_FRAC * TORQUE_ENVELOPE_NM[axis]);
        let d_nm = over * hold_nm;
        let mut c = controller();
        let mut body = Body::new(1.0, f64::from(LAG_UP_MARV_TOML_S), f64::from(LAG_DOWN_MARV_TOML_S));
        body.disturbance_nm[axis] = d_nm;
        let sp = attitude([1.0, 0.0, 0.0, 0.0]);
        for k in 0..(6.0 / H_S) as u64 {
            let out = c.update(&body.nav(k), &sp, &NO_LIMIT).unwrap();
            body.advance(out.torque_nm);
            assert!(c.law().integral_state_rad()[axis].abs() <= INTEGRAL_LIMIT_RAD[axis]);
        }
        assert_eq!(c.law().integral_state_rad()[axis].to_bits(), (-INTEGRAL_LIMIT_RAD[axis]).to_bits());
        let want_error_rad = -(d_nm - hold_nm) * (1.0 + f64::from(K_LAG_RATIO[axis])) / f64::from(K_ANGLE_NM_PER_RAD[axis]);
        let error_rad = -2.0 * (body.angle_rad(axis) / 2.0).sin();
        assert!((error_rad - want_error_rad).abs() <= 0.01 * want_error_rad.abs(), "axis {axis}: {error_rad} vs {want_error_rad}");
    }
}

const RATES_WANT_RADS: [f64; 3] = [1.0, -0.5, 0.3];
const RATES_OVERSHOOT_FRAC: f64 = 0.4;
const RATES_SETTLE_S: [f64; 3] = [0.5, 0.5, 0.9];
const RATES_RESIDUAL_RADS: f64 = 1e-4;

#[test]
fn a_rates_setpoint_is_tracked_with_no_steady_error_against_the_gyroscopic_torque_at_every_inertia_and_lag() {
    let mut seen = Vec::new();
    for scale in SWEEP_SCALE {
        for (up, down) in SWEEP_LAG_S {
            let mut c = controller();
            let mut body = Body::new(scale, f64::from(up), f64::from(down));
            let sp = rates_sp(RATES_WANT_RADS.map(|v| v as f32), weight_n());
            let mut peak = [0.0f64; 3];
            let mut settle = [0.0f64; 3];
            for k in 0..(3.0 / H_S) as u64 {
                let out = c.update(&body.nav(k), &sp, &NO_LIMIT).unwrap();
                body.advance(out.torque_nm);
                for i in 0..3 {
                    let want = RATES_WANT_RADS[i];
                    peak[i] = peak[i].max(body.w[i] / want);
                    if (body.w[i] - want).abs() > 0.02 * want.abs() {
                        settle[i] = (k + 2) as f64 * H_S;
                    }
                }
            }
            let err: [f64; 3] = core::array::from_fn(|i| (body.w[i] - RATES_WANT_RADS[i]).abs());
            seen.push(format!("inertia x{scale} lag {up}/{down}: overshoot {:?} settle {settle:?} s residual {err:?} rad/s", peak.map(|p| p - 1.0)));
            let msg = seen.join("\n");
            for i in 0..3 {
                assert!(peak[i] - 1.0 <= RATES_OVERSHOOT_FRAC, "{msg}");
                assert!(settle[i] <= RATES_SETTLE_S[i], "{msg}");
                assert!(err[i] <= RATES_RESIDUAL_RADS, "{msg}");
            }
            assert_eq!(c.fallbacks(), 0);
        }
    }
    println!("{}", seen.join("\n"));
}

fn level_nav(t_us: u64) -> NavState {
    NavState {
        t_us,
        attitude_quat: [1.0, 0.0, 0.0, 0.0],
        rates_rads: [0.0; 3],
        velocity_mps: [0.0; 3],
        position_m: [0.0; 3],
        valid: all_valid(),
        sigma: None,
    }
}

#[test]
fn a_limited_axis_freezes_the_integral_in_the_growing_direction_only() {
    let mut c = controller();
    let sp = rates_sp([4.0, -3.0, 0.2], weight_n());
    let roll_limited = Saturation { roll: true, ..NO_LIMIT };
    let mut t = 1_000_000;
    for _ in 0..5 {
        t += PERIOD_US;
        c.update(&level_nav(t), &sp, &NO_LIMIT).unwrap();
    }
    let before = c.law().integral_state_rad();
    assert!(before[0] > 0.0 && before[1] < 0.0 && before[2] > 0.0, "{before:?}");
    let mut prev = before;
    for k in 0..200 {
        t += PERIOD_US;
        let d = c.update(&level_nav(t), &sp, &roll_limited).unwrap();
        let now = c.law().integral_state_rad();
        assert!(now[0].abs() <= prev[0].abs(), "step {k}: the limited roll integral grew: {prev:?} -> {now:?}");
        assert!(now[1].abs() >= prev[1].abs() && now[2].abs() >= prev[2].abs(), "step {k}: {prev:?} -> {now:?}");
        assert!(admissible_torque(&d.torque_nm));
        prev = now;
    }
    assert_eq!(prev[0].to_bits(), before[0].to_bits());
    assert!(prev[1].abs() > 1.5 * before[1].abs() && prev[2].abs() > 1.5 * before[2].abs(), "{before:?} -> {prev:?}");
    let back = rates_sp([-4.0, -3.0, 0.2], weight_n());
    t += PERIOD_US;
    c.update(&level_nav(t), &back, &roll_limited).unwrap();
    let shrunk = c.law().integral_state_rad();
    assert!(shrunk[0].abs() < prev[0].abs(), "a limited integral must still shrink: {prev:?} -> {shrunk:?}");
    t += PERIOD_US;
    c.update(&level_nav(t), &back, &roll_limited).unwrap();
    assert!(c.law().integral_state_rad()[0].abs() < shrunk[0].abs());
}

#[test]
fn below_ground_thrust_the_integral_is_zero_and_the_torque_still_acts() {
    let mut c = controller();
    let below = ground_n() * 0.99;
    let mut t = 1_000_000;
    t += PERIOD_US;
    c.update(&level_nav(t), &rates_sp([2.0, -2.0, 1.0], weight_n()), &NO_LIMIT).unwrap();
    t += PERIOD_US;
    c.update(&level_nav(t), &rates_sp([2.0, -2.0, 1.0], weight_n()), &NO_LIMIT).unwrap();
    assert!(c.law().integral_state_rad().iter().all(|v| *v != 0.0));
    for k in 0..300 {
        t += PERIOD_US;
        let d = c.update(&level_nav(t), &rates_sp([2.0, -2.0, 1.0], below), &NO_LIMIT).unwrap();
        assert_eq!(c.law().integral_state_rad(), [0.0; 3], "step {k}");
        assert_eq!(c.law().lag_state_nm(), [0.0; 3], "step {k}");
        assert!(d.torque_nm[0] > 0.0 && d.torque_nm[1] < 0.0 && d.torque_nm[2] > 0.0, "step {k}");
        assert!(d.thrust_n < ground_n());
    }
    t += PERIOD_US;
    c.update(&level_nav(t), &rates_sp([2.0, -2.0, 1.0], ground_n()), &NO_LIMIT).unwrap();
    let i = c.law().integral_state_rad();
    assert!(i[0] > 0.0 && i[1] < 0.0 && i[2] > 0.0, "at ground thrust the integral runs again: {i:?}");
}

#[test]
fn reset_returns_the_lqi_and_the_contract_to_a_fresh_start_bit_for_bit() {
    let run = |c: &mut CtlContract<Lqi>, k0: u64| {
        let mut body = Body::new(1.0, 0.045, 0.06);
        body.disturbance_nm = [0.03, -0.02, 0.005];
        let sp = attitude(about(0, 0.3));
        let mut out = Vec::new();
        for k in 0..800 {
            let d = c.update(&body.nav(k0 + k), &sp, &NO_LIMIT).unwrap();
            body.advance(d.torque_nm);
            out.push(d.torque_nm.map(f32::to_bits));
        }
        out
    };
    let mut fresh = controller();
    let mut used = controller();
    let first = run(&mut used, 0);
    assert!(used.law().integral_state_rad().iter().all(|v| *v != 0.0));
    assert_ne!(used.law().lag_state_nm(), [0.0; 3]);
    used.reset();
    assert_eq!(*used.law(), Lqi::new());
    assert_eq!(used.law().integral_state_rad(), [0.0; 3]);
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

#[test]
fn contract_thrust_and_refusals_are_the_pids_bit_for_bit_with_the_lqi_inside_and_its_torque_always_admissible() {
    let mut bare = CascadedPid::new(&Tuning::DEFAULT, FS_HZ, weight_n());
    let mut c = controller();
    let mut r = Rng(0x0bad_cafe);
    let mut t_us = 1_000_000u64;
    let (mut refused, mut differ, mut ground, mut air) = (0, 0, 0, 0);
    for k in 0..6_000usize {
        t_us += if k % 501 == 250 { 20_000 } else { PERIOD_US };
        if k % 1_700 == 1_000 {
            bare.reset();
            c.reset();
        }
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
        let sp = match (k / 300) % 4 {
            0 => rates_sp([r.unit() * 3.0, r.unit() * 3.0, r.unit()], thrust_n),
            1 => Setpoint::Attitude {
                attitude_quat: r.quat(0.5),
                heading_rate_rads: r.unit(),
                thrust_n,
            },
            2 => Setpoint::Position {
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
        };
        let limited = Saturation {
            roll: r.bit(5),
            pitch: r.bit(5),
            yaw: r.bit(4),
            thrust_low: r.bit(7),
            thrust_high: r.bit(7),
        };
        let p = bare.update(&nav, &sp, &limited);
        let d = c.update(&nav, &sp, &limited);
        assert_eq!(d.is_err(), p.is_err(), "step {k}");
        assert_eq!(d.as_ref().ok().map(|o| o.thrust_n.to_bits()), p.as_ref().ok().map(|o| o.thrust_n.to_bits()), "step {k}");
        assert!(c.law().integral_state_rad().iter().zip(INTEGRAL_LIMIT_RAD).all(|(z, l)| z.abs() <= l), "step {k}");
        match (d, p) {
            (Ok(d), Ok(p)) => {
                assert!(admissible_torque(&d.torque_nm), "step {k}: {d:?}");
                assert_eq!(c.rate_log().p_nm.map(f32::to_bits), d.torque_nm.map(f32::to_bits), "step {k}");
                differ += usize::from(d.torque_nm.map(f32::to_bits) != p.torque_nm.map(f32::to_bits));
                if p.thrust_n < ground_n() {
                    ground += 1;
                } else {
                    air += 1;
                }
            }
            _ => refused += 1,
        }
    }
    assert_eq!(c.fallbacks(), 0);
    assert!(refused > 50 && differ > 4_000 && ground > 100 && air > 1_000, "refused {refused} differ {differ} ground {ground} air {air}");
}

struct Spiked {
    lqi: Lqi,
    bad_at: usize,
    calls: usize,
}

impl TorqueLaw for Spiked {
    fn torque_nm(&mut self, input: &LawInput) -> [f32; 3] {
        self.calls += 1;
        let out = self.lqi.torque_nm(input);
        if self.calls == self.bad_at { [out[0], f32::NAN, out[2]] } else { out }
    }

    fn reset(&mut self) {
        self.lqi.reset();
    }
}

#[test]
fn contract_a_bad_lqi_torque_gives_the_pid_torque_latched_and_counted_and_reset_restarts_a_fresh_lqi() {
    let mut bare = CascadedPid::new(&Tuning::DEFAULT, FS_HZ, weight_n());
    let mut c = contract(Spiked {
        lqi: Lqi::new(),
        bad_at: 60,
        calls: 0,
    });
    let mut body = Body::new(1.0, 0.045, 0.06);
    body.disturbance_nm = [0.02, 0.0, 0.0];
    let sp = attitude(about(1, 0.1));
    for k in 1..=200u64 {
        let nav = body.nav(k);
        let d = c.update(&nav, &sp, &NO_LIMIT).unwrap();
        let p = bare.update(&nav, &sp, &NO_LIMIT).unwrap();
        assert_eq!(d.thrust_n.to_bits(), p.thrust_n.to_bits());
        if k < 60 {
            assert!(!c.fallen_back(), "step {k}");
            assert_ne!(d.torque_nm.map(f32::to_bits), p.torque_nm.map(f32::to_bits), "step {k}");
        } else {
            assert!(c.fallen_back(), "step {k}");
            assert_eq!(c.fallbacks(), 1, "step {k}");
            assert_eq!(d.torque_nm.map(f32::to_bits), p.torque_nm.map(f32::to_bits), "step {k}: not the PID torque");
            assert_eq!(c.law().calls, 60, "step {k}: the law ran while latched");
        }
        body.advance(d.torque_nm);
    }
    c.reset();
    assert!(!c.fallen_back());
    assert_eq!(c.fallbacks(), 1);
    assert_eq!(c.law().lqi, Lqi::new());
    let mut fresh = controller();
    let mut body = Body::new(1.0, 0.045, 0.06);
    for k in 0..400u64 {
        let nav = body.nav(10_000 + k);
        let d = c.update(&nav, &sp, &NO_LIMIT).unwrap();
        let f = fresh.update(&nav, &sp, &NO_LIMIT).unwrap();
        assert_eq!(d.torque_nm.map(f32::to_bits), f.torque_nm.map(f32::to_bits), "step {k} after reset");
        body.advance(d.torque_nm);
    }
    assert_eq!(c.law().lqi, *fresh.law());
    assert_eq!(c.fallbacks(), 1);
}

#[test]
fn the_lqi_torque_stays_finite_and_inside_the_envelope_and_its_integral_inside_the_limit_for_any_sound_input() {
    let mut c = controller();
    let mut r = Rng(99);
    let mut t = 1_000_000;
    for k in 0..20_000 {
        t += PERIOD_US;
        let q = if k % 3 == 0 { [0.0, 1.0, 0.0, 0.0] } else { r.quat(3.0) };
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
        assert!(c.law().integral_state_rad().iter().zip(INTEGRAL_LIMIT_RAD).all(|(z, l)| z.abs() <= l), "step {k}");
        assert!(c.law().lag_state_nm().iter().zip(TORQUE_ENVELOPE_NM).all(|(l, e)| l.abs() <= e), "step {k}");
    }
    assert_eq!(c.fallbacks(), 0);
}
