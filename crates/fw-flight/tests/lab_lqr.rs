#![cfg(feature = "lab")]

use fw_flight::gnc::{Controller, NavState, Saturation, Setpoint, Valid};
use fw_flight::hover_ref::Settings;
use fw_flight::lab::ctl::{CtlContract, TORQUE_ENVELOPE_NM};
use fw_flight::lab::lqr::{
    BRYSON_ANGLE_RAD, BRYSON_RATE_RADS, BRYSON_TORQUE_NM, DESIGN_PERIOD_S, INERTIA_MARV_TOML_CAD_NM_PER_RADS2,
    K_ANGLE_NM_PER_RAD, K_LAG_RATIO, K_RATE_NM_PER_RADS, LAG_DESIGN_S, LAG_DOWN_MARV_TOML_S, LAG_UP_MARV_TOML_S, Lqr,
    attitude_error_rad,
};
use fw_flight::tuning::Tuning;

type M3 = [[f64; 3]; 3];

fn zoh(inertia: f64, lag_s: f64, h_s: f64) -> (M3, [f64; 3]) {
    let (a, b) = (1.0 / lag_s, 1.0 / inertia);
    let e = (-a * h_s).exp();
    let g = 1.0 - e;
    (
        [[1.0, h_s, b * (h_s / a - g / (a * a))], [0.0, 1.0, b * g / a], [0.0, 0.0, e]],
        [b * (h_s * h_s / 2.0 - h_s / a + g / (a * a)), b * (h_s - g / a), g],
    )
}

fn dare_gain(ad: &M3, bd: &[f64; 3], q: [f64; 3], r: f64) -> [f64; 3] {
    let mut p: M3 = [[q[0], 0.0, 0.0], [0.0, q[1], 0.0], [0.0, 0.0, q[2]]];
    for _ in 0..1_000_000 {
        let mut pa = [[0.0; 3]; 3];
        let mut pb = [0.0; 3];
        for i in 0..3 {
            for j in 0..3 {
                pa[i][j] = (0..3).map(|k| p[i][k] * ad[k][j]).sum();
            }
            pb[i] = (0..3).map(|k| p[i][k] * bd[k]).sum();
        }
        let s = r + (0..3).map(|i| bd[i] * pb[i]).sum::<f64>();
        let bpa: [f64; 3] = core::array::from_fn(|j| (0..3).map(|i| bd[i] * pa[i][j]).sum());
        let mut next = [[0.0; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                let apa: f64 = (0..3).map(|k| ad[k][i] * pa[k][j]).sum();
                next[i][j] = q[i] * f64::from(u8::from(i == j)) + apa - bpa[i] * bpa[j] / s;
            }
        }
        let change = (0..9).map(|n| (next[n / 3][n % 3] - p[n / 3][n % 3]).abs()).fold(0.0, f64::max);
        let size = (0..9).map(|n| next[n / 3][n % 3].abs()).fold(0.0, f64::max);
        p = next;
        if change <= 1e-15 * size {
            return bpa.map(|v| v / s);
        }
    }
    panic!("the Riccati iteration did not converge");
}

fn design_gain(axis: usize) -> [f64; 3] {
    let f = |v: f32| f64::from(v);
    let (ad, bd) = zoh(f(INERTIA_MARV_TOML_CAD_NM_PER_RADS2[axis]), f(LAG_DESIGN_S), f(DESIGN_PERIOD_S));
    let q = [1.0 / f(BRYSON_ANGLE_RAD[axis]).powi(2), 1.0 / f(BRYSON_RATE_RADS[axis]).powi(2), 0.0];
    dare_gain(&ad, &bd, q, 1.0 / f(BRYSON_TORQUE_NM[axis]).powi(2))
}

#[test]
fn the_gains_are_the_discrete_lqr_of_the_card_rigid_body_with_motor_lag() {
    assert_eq!(INERTIA_MARV_TOML_CAD_NM_PER_RADS2, [5.154_68e-3, 4.953_42e-3, 9.219_342e-3]);
    assert_eq!((LAG_UP_MARV_TOML_S, LAG_DOWN_MARV_TOML_S), (0.045, 0.06));
    assert_eq!(LAG_DESIGN_S, 0.5 * (0.045 + 0.06));
    let got: Vec<[f64; 3]> = (0..3).map(design_gain).collect();
    let want: Vec<[f32; 3]> = (0..3).map(|i| [K_ANGLE_NM_PER_RAD[i], K_RATE_NM_PER_RADS[i], K_LAG_RATIO[i]]).collect();
    let as_f32: Vec<[f32; 3]> = got.iter().map(|k| k.map(|v| v as f32)).collect();
    assert_eq!(as_f32, want, "recomputed {got:?}");
}

#[test]
fn the_design_closed_loop_is_stable_at_every_card_inertia_and_lag() {
    for axis in 0..3 {
        let k = [K_ANGLE_NM_PER_RAD[axis], K_RATE_NM_PER_RADS[axis], K_LAG_RATIO[axis]].map(f64::from);
        for scale in [0.75, 1.0, 1.25] {
            for lag_s in [0.03, 0.045, 0.0525, 0.06] {
                let (ad, bd) = zoh(f64::from(INERTIA_MARV_TOML_CAD_NM_PER_RADS2[axis]) * scale, lag_s, 1.25e-3);
                let mut x = [0.2, 0.0, 0.0];
                for _ in 0..8_000 {
                    let u = -(k[0] * x[0] + k[1] * x[1] + k[2] * x[2]);
                    x = core::array::from_fn(|i| (0..3).map(|j| ad[i][j] * x[j]).sum::<f64>() + bd[i] * u);
                }
                assert!(x.iter().all(|v| v.abs() < 1e-6), "axis {axis} scale {scale} lag {lag_s}: {x:?}");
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
            valid: Valid {
                tilt: true,
                heading: true,
                rates: true,
                velocity_ne: true,
                velocity_d: true,
                position_ne: true,
                position_d: true,
            },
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

const NO_LIMIT: Saturation = Saturation {
    roll: false,
    pitch: false,
    yaw: false,
    thrust_low: false,
    thrust_high: false,
};

fn controller() -> CtlContract<Lqr> {
    CtlContract::new(&Tuning::DEFAULT, 800.0, Settings::DEFAULT.ref_n, Lqr::new())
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
        thrust_n: Settings::DEFAULT.ref_n,
    }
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
    let n = (3.0 / H_S) as u64;
    let mut y = Vec::new();
    let mut cross: f64 = 0.0;
    for k in 0..n {
        let d = c.update(&body.nav(k), &sp, &NO_LIMIT).unwrap();
        assert!(d.torque_nm.iter().zip(TORQUE_ENVELOPE_NM).all(|(t, e)| t.abs() <= e));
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
    assert!(c.fallbacks() == 0);
    Response {
        rise_s,
        overshoot_frac: (peak - target) / target,
        settle_s,
        cross_rad: cross,
    }
}

const RISE_ROLL_PITCH_S: (f64, f64) = (0.15, 0.26);
const OVERSHOOT_ROLL_PITCH_FRAC: f64 = 0.06;
const SETTLE_ROLL_PITCH_S: f64 = 0.6;
const RISE_YAW_S: (f64, f64) = (0.40, 0.58);
const OVERSHOOT_YAW_FRAC: f64 = 0.03;
const SETTLE_YAW_S: f64 = 1.1;

#[test]
fn a_0_2_rad_attitude_step_meets_the_bounds_set_from_the_design_at_every_card_inertia_and_lag() {
    let mut seen = Vec::new();
    for axis in 0..3 {
        let (rise, over, settle) = if axis < 2 {
            (RISE_ROLL_PITCH_S, OVERSHOOT_ROLL_PITCH_FRAC, SETTLE_ROLL_PITCH_S)
        } else {
            (RISE_YAW_S, OVERSHOOT_YAW_FRAC, SETTLE_YAW_S)
        };
        for scale in [0.75, 1.0, 1.25] {
            for (up, down) in [(LAG_UP_MARV_TOML_S, LAG_DOWN_MARV_TOML_S), (0.03, 0.03), (0.06, 0.06)] {
                let r = step_response(axis, scale, f64::from(up), f64::from(down));
                let tag = format!("axis {axis} inertia x{scale} lag {up}/{down}");
                seen.push(format!("{tag}: rise {:.3} s overshoot {:.2} % settle {:.3} s cross {:.4} rad", r.rise_s, 100.0 * r.overshoot_frac, r.settle_s, r.cross_rad));
                assert!(rise.0 <= r.rise_s && r.rise_s <= rise.1, "{}", seen.join("\n"));
                assert!(r.overshoot_frac <= over, "{}", seen.join("\n"));
                assert!(r.settle_s <= settle, "{}", seen.join("\n"));
                assert!(r.cross_rad < 0.01, "{}", seen.join("\n"));
            }
        }
    }
    println!("{}", seen.join("\n"));
}

#[test]
fn a_constant_disturbance_torque_leaves_the_offset_the_gains_predict_and_no_more() {
    for (axis, d_nm) in [(0usize, 0.05f64), (1, -0.05), (2, 0.01)] {
        let mut c = controller();
        let mut body = Body::new(1.0, f64::from(LAG_UP_MARV_TOML_S), f64::from(LAG_DOWN_MARV_TOML_S));
        let sp = attitude([1.0, 0.0, 0.0, 0.0]);
        let predicted = d_nm * (1.0 + f64::from(K_LAG_RATIO[axis])) / f64::from(K_ANGLE_NM_PER_RAD[axis]);
        let mut peak: f64 = 0.0;
        for k in 0..(7.0 / H_S) as u64 {
            let t_s = k as f64 * H_S;
            body.disturbance_nm[axis] = if (0.5..4.5).contains(&t_s) { d_nm } else { 0.0 };
            let out = c.update(&body.nav(k), &sp, &NO_LIMIT).unwrap();
            body.advance(out.torque_nm);
            let e = body.angle_rad(axis);
            peak = peak.max(e.abs());
            if (4.4..4.5).contains(&t_s) {
                assert!((e - predicted).abs() <= 0.02 * predicted.abs(), "axis {axis}: {e} vs {predicted}");
            }
        }
        assert!(peak <= 1.05 * predicted.abs(), "axis {axis}: peak {peak} vs {predicted}");
        assert!(body.angle_rad(axis).abs() <= 0.02 * predicted.abs(), "axis {axis}: {} after removal", body.angle_rad(axis));
        assert!(predicted.abs() < 0.08, "axis {axis}: {predicted} rad for {d_nm} N m");
    }
}

#[test]
fn a_rates_setpoint_is_tracked_with_the_offset_the_gyroscopic_torque_predicts() {
    let mut c = controller();
    let mut body = Body::new(1.0, f64::from(LAG_UP_MARV_TOML_S), f64::from(LAG_DOWN_MARV_TOML_S));
    let want = [1.0f64, -0.5, 0.3];
    let sp = Setpoint::Rates {
        rates_rads: want.map(|v| v as f32),
        thrust_n: Settings::DEFAULT.ref_n,
    };
    for k in 0..(1.0 / H_S) as u64 {
        let out = c.update(&body.nav(k), &sp, &NO_LIMIT).unwrap();
        body.advance(out.torque_nm);
    }
    let [jx, jy, jz] = body.inertia;
    let [p, q, r] = want;
    let gyro_nm = [(jz - jy) * q * r, (jx - jz) * r * p, (jy - jx) * p * q];
    for i in 0..3 {
        let offset = gyro_nm[i] * (1.0 + f64::from(K_LAG_RATIO[i])) / f64::from(K_RATE_NM_PER_RADS[i]);
        assert!((body.w[i] - (want[i] - offset)).abs() <= 2e-3, "axis {i}: {:?}, offset {offset}", body.w);
        assert!(offset.abs() <= 0.03 * want[i].abs(), "axis {i}: offset {offset}");
    }
}

#[test]
fn reset_returns_the_lqr_and_the_contract_to_a_fresh_start_bit_for_bit() {
    let run = |c: &mut CtlContract<Lqr>, k0: u64| {
        let mut body = Body::new(1.0, 0.045, 0.06);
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
    assert_ne!(used.law().lag_state_nm(), [0.0; 3]);
    used.reset();
    assert_eq!(used.law().lag_state_nm(), [0.0; 3]);
    assert_eq!(*used.law(), Lqr::new());
    assert_eq!(used.rate_log().p_nm, [0.0; 3]);
    assert_eq!(run(&mut used, 10_000), run(&mut fresh, 10_000));
    assert_eq!(first, run(&mut controller(), 0));
}

#[test]
fn the_attitude_error_takes_the_short_way_round() {
    let q = about(2, 3.0);
    let near = |a: [f32; 3], b: [f32; 3]| a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-5);
    let small = attitude_error_rad([1.0, 0.0, 0.0, 0.0], about(0, 0.2));
    assert!(near(small, [2.0 * 0.1f32.sin(), 0.0, 0.0]), "{small:?}");
    let e = attitude_error_rad(q, about(2, -3.0));
    assert!(e[2] > 0.0 && near(e, [0.0, 0.0, 2.0 * (core::f32::consts::PI - 3.0).sin()]), "{e:?}");
    let neg = attitude_error_rad(q.map(|v| -v), about(2, -3.0));
    assert!(near(neg, e), "{neg:?}");
}
