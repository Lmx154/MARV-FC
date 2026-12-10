#![cfg(feature = "lab")]

use fw_core::calib::GRAVITY_MPS2;
use fw_flight::gnc::{Controller, NavState, Refused, Saturation, Setpoint, ThrustTorque, Valid};
use fw_flight::hover_ref::Settings;
use fw_flight::lab::ctl::{CtlContract, LawInput, TORQUE_ENVELOPE_NM, Target, TorqueLaw, admissible_torque};
use fw_flight::lab::lqr::{INERTIA_MARV_TOML_CAD_NM_PER_RADS2, LAG_DESIGN_S, LAG_DOWN_MARV_TOML_S, LAG_UP_MARV_TOML_S, Lqr};
use fw_flight::lab::so3::{BANDWIDTH_RADS, ITAE_COEFF_RATIO, K_OMEGA_NM_PER_RADS, K_R_NM_PER_RAD, So3, attitude_error_norm};
use fw_flight::pid::CascadedPid;
use fw_flight::tuning::{Gains, Tuning};

#[test]
fn the_gains_are_the_itae_third_order_placement_of_the_card_rigid_body_with_motor_lag() {
    assert_eq!(INERTIA_MARV_TOML_CAD_NM_PER_RADS2, [5.154_68e-3, 4.953_42e-3, 9.219_342e-3]);
    assert_eq!(LAG_DESIGN_S, 0.5 * (0.045 + 0.06));
    assert_eq!(ITAE_COEFF_RATIO, [1.75, 2.15]);
    let lag = f64::from(LAG_DESIGN_S);
    let [a2, a1] = ITAE_COEFF_RATIO.map(f64::from);
    let w = 1.0 / (a2 * lag);
    let (c_r, c_w) = (lag * w.powi(3), a1 * lag * w * w);
    let j = INERTIA_MARV_TOML_CAD_NM_PER_RADS2.map(f64::from);
    assert_eq!(BANDWIDTH_RADS, w as f32, "recomputed {w}");
    assert_eq!(K_R_NM_PER_RAD, j.map(|j| (j * c_r) as f32), "recomputed {:?}", j.map(|j| j * c_r));
    assert_eq!(K_OMEGA_NM_PER_RADS, j.map(|j| (j * c_w) as f32), "recomputed {:?}", j.map(|j| j * c_w));
    for axis in 0..3 {
        let (kr, kw) = (f64::from(K_R_NM_PER_RAD[axis]), f64::from(K_OMEGA_NM_PER_RADS[axis]));
        let poly = [1.0 / lag, kw / (j[axis] * lag), kr / (j[axis] * lag)];
        let itae = [a2 * w, a1 * w * w, w.powi(3)];
        assert!(poly.iter().zip(itae).all(|(p, i)| (p - i).abs() <= 1e-6 * i), "axis {axis}: {poly:?} vs {itae:?}");
        for scale in [0.75, 1.0, 1.25] {
            for lag_s in [0.03, 0.045, 0.0525, 0.06] {
                let jl = j[axis] * scale * lag_s;
                let (b2, b1, b0) = (1.0 / lag_s, kw / jl, kr / jl);
                assert!(b2 * b1 > b0, "axis {axis} scale {scale} lag {lag_s}: not Hurwitz");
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

    fn card() -> Self {
        Body::new(1.0, f64::from(LAG_UP_MARV_TOML_S), f64::from(LAG_DOWN_MARV_TOML_S))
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

fn contract<L: TorqueLaw>(law: L) -> CtlContract<L> {
    CtlContract::new(&Tuning::DEFAULT, 800.0, Settings::DEFAULT.ref_n, law)
}

fn controller() -> CtlContract<So3> {
    contract(So3::new())
}

fn pid() -> CascadedPid {
    CascadedPid::new(&Tuning::DEFAULT, 800.0, Settings::DEFAULT.ref_n)
}

fn about(axis: usize, angle_rad: f32) -> [f32; 4] {
    let mut q = [(angle_rad / 2.0).cos(), 0.0, 0.0, 0.0];
    q[axis + 1] = (angle_rad / 2.0).sin();
    q
}

fn about_unit(axis: [f64; 3], angle_rad: f64) -> [f64; 4] {
    let n = axis.iter().map(|v| v * v).sum::<f64>().sqrt();
    let s = (angle_rad / 2.0).sin() / n;
    [(angle_rad / 2.0).cos(), s * axis[0], s * axis[1], s * axis[2]]
}

fn rotation_vector_rad(q: [f64; 4]) -> [f64; 3] {
    let q = if q[0] < 0.0 { q.map(|v| -v) } else { q };
    let n = (q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    if n == 0.0 {
        return [0.0; 3];
    }
    let k = 2.0 * n.atan2(q[0]) / n;
    [k * q[1], k * q[2], k * q[3]]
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

const RISE_S: (f64, f64) = (0.17, 0.33);
const OVERSHOOT_FRAC: f64 = 0.12;
const SETTLE_S: f64 = 1.0;

#[test]
fn a_0_2_rad_attitude_step_meets_the_bounds_set_from_the_design_at_every_card_inertia_and_lag() {
    let mut seen = Vec::new();
    for axis in 0..3 {
        for scale in [0.75, 1.0, 1.25] {
            for (up, down) in [(LAG_UP_MARV_TOML_S, LAG_DOWN_MARV_TOML_S), (0.03, 0.03), (0.06, 0.06)] {
                let r = step_response(axis, scale, f64::from(up), f64::from(down));
                let tag = format!("axis {axis} inertia x{scale} lag {up}/{down}");
                seen.push(format!("{tag}: rise {:.3} s overshoot {:.2} % settle {:.3} s cross {:.4} rad", r.rise_s, 100.0 * r.overshoot_frac, r.settle_s, r.cross_rad));
                assert!(RISE_S.0 <= r.rise_s && r.rise_s <= RISE_S.1, "{}", seen.join("\n"));
                assert!(r.overshoot_frac <= OVERSHOOT_FRAC, "{}", seen.join("\n"));
                assert!(r.settle_s <= SETTLE_S, "{}", seen.join("\n"));
                assert!(r.cross_rad < 0.01, "{}", seen.join("\n"));
            }
        }
    }
    println!("{}", seen.join("\n"));
}

struct Recovery {
    start_rad: f64,
    along_min_rad: f64,
    along_max_rad: f64,
    off_axis_rad: f64,
    rate_rads: f64,
    settled_s: f64,
}

fn recover(axis: [f64; 3], angle_rad: f64) -> Recovery {
    let mut c = controller();
    let mut body = Body::card();
    body.q = about_unit(axis, angle_rad);
    let n = axis.iter().map(|v| v * v).sum::<f64>().sqrt();
    let unit = axis.map(|v| v / n);
    let sp = attitude([1.0, 0.0, 0.0, 0.0]);
    let (mut lo, mut hi, mut off, mut rate, mut settled) = (f64::INFINITY, f64::NEG_INFINITY, 0.0f64, 0.0f64, 0.0);
    for k in 0..(3.0 / H_S) as u64 {
        let d = c.update(&body.nav(k), &sp, &NO_LIMIT).unwrap();
        body.advance(d.torque_nm);
        let phi = rotation_vector_rad(body.q);
        let along: f64 = (0..3).map(|i| phi[i] * unit[i]).sum();
        let perp = (0..3).map(|i| (phi[i] - along * unit[i]).powi(2)).sum::<f64>().sqrt();
        lo = lo.min(along);
        hi = hi.max(along);
        off = off.max(perp);
        rate = rate.max(body.w.iter().map(|v| v * v).sum::<f64>().sqrt());
        if (along * along + perp * perp).sqrt() >= 0.02 {
            settled = (k + 2) as f64 * H_S;
        }
    }
    assert_eq!(c.fallbacks(), 0, "the SO(3) torque left the envelope");
    Recovery {
        start_rad: angle_rad,
        along_min_rad: lo,
        along_max_rad: hi,
        off_axis_rad: off,
        rate_rads: rate,
        settled_s: settled,
    }
}

#[test]
fn a_large_tilt_on_a_combined_axis_is_recovered_the_short_way_bounded_and_convergent() {
    let cases = [
        ([1.0, -1.0, 1.0], 90f64, 1.0, 6.3),
        ([1.0, 1.0, 0.5], 170.0, 1.7, 6.1),
        ([1.0, 1.0, 0.5], -170.0, 1.7, 6.1),
    ];
    for (axis, deg, settle_s, rate_max_rads) in cases {
        let r = recover(axis, deg.to_radians());
        let tag = format!(
            "{deg} deg about {axis:?}: along {:.4}..{:.4} rad off-axis {:.4} rad peak rate {:.3} rad/s settled {:.3} s",
            r.along_min_rad, r.along_max_rad, r.off_axis_rad, r.rate_rads, r.settled_s
        );
        println!("{tag}");
        let (far, near) = if r.start_rad > 0.0 { (r.along_max_rad, -r.along_min_rad) } else { (-r.along_min_rad, r.along_max_rad) };
        assert!(far <= r.start_rad.abs() + 0.01, "{tag}: went the long way");
        assert!(near <= 0.03, "{tag}: overshot zero");
        assert!(r.off_axis_rad <= 0.05, "{tag}");
        assert!(r.rate_rads <= rate_max_rads, "{tag}");
        assert!(r.settled_s <= settle_s, "{tag}");
    }
}

fn hold_rates<L: TorqueLaw>(law: L, want: [f64; 3]) -> [f64; 3] {
    let mut c = contract(law);
    let mut body = Body::card();
    let sp = Setpoint::Rates {
        rates_rads: want.map(|v| v as f32),
        thrust_n: Settings::DEFAULT.ref_n,
    };
    for k in 0..(2.0 / H_S) as u64 {
        let out = c.update(&body.nav(k), &sp, &NO_LIMIT).unwrap();
        body.advance(out.torque_nm);
    }
    assert_eq!(c.fallbacks(), 0);
    core::array::from_fn(|i| body.w[i] - want[i])
}

#[test]
fn a_coupled_roll_and_yaw_rate_is_held_with_the_gyroscopic_torque_cancelled() {
    let want = [1.0, -0.5, 0.3];
    let lqr = hold_rates(Lqr::new(), want);
    let so3 = hold_rates(So3::new(), want);
    let lqr_worst = lqr.iter().fold(0.0f64, |m, v| m.max(v.abs()));
    let so3_worst = so3.iter().fold(0.0f64, |m, v| m.max(v.abs()));
    println!("residual rad/s: LQR {lqr:?} SO(3) {so3:?}");
    assert!((0.01..0.02).contains(&lqr_worst), "the LQR offset is not the gyroscopic one: {lqr:?}");
    assert!(so3_worst <= 1e-4, "{so3:?}");
    assert!(so3_worst * 100.0 <= lqr_worst, "{so3:?} vs {lqr:?}");
}

#[test]
fn a_tilted_target_turning_at_the_heading_rate_is_tracked_with_no_steady_error() {
    let mut c = controller();
    let mut body = Body::card();
    let (tilt_rad, heading_rate_rads) = (0.3f64, 1.0f64);
    let tilt = about_unit([1.0, 0.0, 0.0], tilt_rad);
    body.q = tilt;
    let mut worst: f64 = 0.0;
    for k in 0..(4.0 / H_S) as u64 {
        let yaw = about_unit([0.0, 0.0, 1.0], heading_rate_rads * k as f64 * H_S);
        let target = [
            yaw[0] * tilt[0] - yaw[3] * tilt[3],
            yaw[0] * tilt[1] - yaw[3] * tilt[2],
            yaw[0] * tilt[2] + yaw[3] * tilt[1],
            yaw[3] * tilt[0] + yaw[0] * tilt[3],
        ];
        let sp = Setpoint::Attitude {
            attitude_quat: target.map(|v| v as f32),
            heading_rate_rads: heading_rate_rads as f32,
            thrust_n: Settings::DEFAULT.ref_n,
        };
        if k as f64 * H_S >= 3.0 {
            let [w, x, y, z] = target;
            let [a, b, cc, d] = body.q;
            let err = [w * a + x * b + y * cc + z * d, w * b - x * a - y * d + z * cc, w * cc + x * d - y * a - z * b, w * d - x * cc + y * b - z * a];
            worst = worst.max(rotation_vector_rad(err).iter().map(|v| v * v).sum::<f64>().sqrt());
        }
        let out = c.update(&body.nav(k), &sp, &NO_LIMIT).unwrap();
        body.advance(out.torque_nm);
    }
    println!("worst attitude error over the last second: {worst:.2e} rad");
    assert!(worst <= 1e-3, "{worst}");
    assert_eq!(c.fallbacks(), 0);
}

#[test]
fn a_constant_disturbance_torque_leaves_the_offset_the_gains_predict_and_no_more() {
    for (axis, d_nm) in [(0usize, 0.05f64), (1, -0.05), (2, 0.01)] {
        let mut c = controller();
        let mut body = Body::card();
        let sp = attitude([1.0, 0.0, 0.0, 0.0]);
        let predicted = (d_nm / f64::from(K_R_NM_PER_RAD[axis])).asin();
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
        println!("axis {axis}: {d_nm} N m: predicted {predicted:.5} rad peak {peak:.5} rad");
        assert!(peak <= 1.08 * predicted.abs(), "axis {axis}: peak {peak} vs {predicted}");
        assert!(body.angle_rad(axis).abs() <= 0.02 * predicted.abs(), "axis {axis}: {} after removal", body.angle_rad(axis));
    }
}

#[test]
fn reset_returns_the_so3_law_and_the_contract_to_a_fresh_start_bit_for_bit() {
    let run = |c: &mut CtlContract<So3>, k0: u64| {
        let mut body = Body::card();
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
    assert_ne!(used.rate_log().p_nm, [0.0; 3]);
    used.reset();
    assert_eq!(*used.law(), So3::new());
    assert_eq!(used.rate_log().p_nm, [0.0; 3]);
    assert_eq!(run(&mut used, 10_000), run(&mut fresh, 10_000));
    assert_eq!(first, run(&mut controller(), 0));
}

fn level_nav() -> NavState {
    NavState {
        t_us: 1_000_000,
        attitude_quat: [1.0, 0.0, 0.0, 0.0],
        rates_rads: [0.0; 3],
        velocity_mps: [0.0; 3],
        position_m: [0.0; 3],
        valid: all_valid(),
        sigma: None,
    }
}

fn law_torque_nm(nav: &NavState, target: Target, rates_rads: [f32; 3]) -> [f32; 3] {
    So3::new().torque_nm(&LawInput {
        target,
        nav,
        rates_rads,
        dt_s: 1.25e-3,
        limited: NO_LIMIT,
        below_ground: false,
        pid_torque_nm: [0.0; 3],
    })
}

#[test]
fn the_attitude_error_is_sin_angle_on_the_short_axis_and_blind_to_the_quaternion_sign() {
    let near = |a: [f32; 3], b: [f32; 3]| a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-6);
    let level = [1.0, 0.0, 0.0, 0.0];
    for axis in 0..3 {
        for deg in [10.0f32, 90.0, 170.0, -170.0] {
            let a = deg.to_radians();
            let mut want = [0.0; 3];
            want[axis] = a.sin();
            let e = attitude_error_norm(about(axis, a), level);
            assert!(near(e, want), "axis {axis} {deg} deg: {e:?} vs {want:?}");
            assert!(near(attitude_error_norm(level, about(axis, a)), want.map(|v| -v)));
        }
        let e = attitude_error_norm(about(axis, 3.0), about(axis, -3.0));
        assert!(e[axis] < 0.0 && near(e, core::array::from_fn(|i| if i == axis { -(core::f32::consts::TAU - 6.0).sin() } else { 0.0 })), "{e:?}");
    }
    let q = [0.6f32, 0.48, -0.36, 0.52];
    let q_sp = [0.9f32, -0.1, 0.3, 0.3];
    let bits = |v: [f32; 3]| v.map(f32::to_bits);
    let e = attitude_error_norm(q, q_sp);
    assert_eq!(bits(attitude_error_norm(q.map(|v| -v), q_sp)), bits(e));
    assert_eq!(bits(attitude_error_norm(q, q_sp.map(|v| -v))), bits(e));
    let target = |sp: [f32; 4]| Target::Attitude {
        attitude_quat: sp,
        rates_ff_rads: [0.1, -0.2, 0.3],
    };
    let rates = [0.4, -0.3, 0.2];
    let nav = NavState { attitude_quat: q, ..level_nav() };
    let flipped = NavState { attitude_quat: q.map(|v| -v), ..level_nav() };
    let t = law_torque_nm(&nav, target(q_sp), rates);
    assert_eq!(bits(law_torque_nm(&flipped, target(q_sp.map(|v| -v)), rates)), bits(t));
    assert_ne!(t, [0.0; 3]);
}

#[test]
fn a_rates_target_has_no_attitude_term() {
    let rates = [0.7, -0.4, 0.25];
    let ref_rads = [1.0, 0.5, -0.5];
    let a = law_torque_nm(&level_nav(), Target::Rates { rates_rads: ref_rads }, rates);
    let tilted = NavState { attitude_quat: [0.8, 0.6, 0.0, 0.0], ..level_nav() };
    let b = law_torque_nm(&tilted, Target::Rates { rates_rads: ref_rads }, rates);
    assert_eq!(a.map(f32::to_bits), b.map(f32::to_bits));
    let j = INERTIA_MARV_TOML_CAD_NM_PER_RADS2;
    let jw = [j[0] * rates[0], j[1] * rates[1], j[2] * rates[2]];
    let gyro = [rates[1] * jw[2] - rates[2] * jw[1], rates[2] * jw[0] - rates[0] * jw[2], rates[0] * jw[1] - rates[1] * jw[0]];
    for i in 0..3 {
        let want = -K_OMEGA_NM_PER_RADS[i] * (rates[i] - ref_rads[i]) + gyro[i];
        assert!((a[i] - want).abs() <= 1e-7, "axis {i}: {a:?}");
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
        let s = if n > 0.0 { (n / 2.0).sin() / n } else { 0.0 };
        [(n / 2.0).cos(), s * v[0], s * v[1], s * v[2]]
    }
}

fn thrust_bits(d: &Result<ThrustTorque, Refused>) -> Option<u32> {
    d.as_ref().ok().map(|t| t.thrust_n.to_bits())
}

#[test]
fn the_contract_keeps_the_pids_thrust_and_refusals_bit_for_bit_with_so3_inside() {
    let mut bare = pid();
    let mut c = controller();
    let mut r = Rng(0x5eed_0003);
    let mut t_us = 1_000_000u64;
    let ground_n = Tuning::DEFAULT.ground_thrust_g * (Settings::DEFAULT.ref_n / GRAVITY_MPS2) * GRAVITY_MPS2;
    let (mut refused, mut differ, mut ground, mut big) = (0, 0, 0, 0);
    for k in 0..6_000usize {
        t_us += if k % 397 == 100 { 20_000 } else { 1_250 };
        let wild = k % 5 == 4;
        let scale = if wild { 1e3 } else { 2.0 };
        let nav = NavState {
            t_us,
            attitude_quat: if k % 7 == 3 { [0.0, 1.0, 0.0, 0.0] } else { r.quat(if wild { 3.0 } else { 0.4 }) },
            rates_rads: [r.unit() * scale, r.unit() * scale, r.unit() * scale],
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
        match k {
            900 => {
                bare.set_gains(&Gains::MIN);
                c.set_gains(&Gains::MIN);
            }
            2_000 | 4_500 => {
                bare.reset();
                c.reset();
            }
            _ => {}
        }
        let p = bare.update(&nav, &sp, &limited);
        let d = c.update(&nav, &sp, &limited);
        assert_eq!(d.is_err(), p.is_err(), "step {k}");
        assert_eq!(thrust_bits(&d), thrust_bits(&p), "step {k}");
        assert_eq!(c.rate_log().target_rads.map(f32::to_bits), bare.rate_log().target_rads.map(f32::to_bits), "step {k}");
        assert_eq!(c.attitude_setpoint_quat().map(f32::to_bits), bare.attitude_setpoint_quat().map(f32::to_bits), "step {k}");
        match (&d, &p) {
            (Ok(d), Ok(p)) => {
                assert!(admissible_torque(&d.torque_nm), "step {k}: {d:?}");
                assert_eq!(c.rate_log().p_nm.map(f32::to_bits), d.torque_nm.map(f32::to_bits), "step {k}");
                differ += usize::from(d.torque_nm.map(f32::to_bits) != p.torque_nm.map(f32::to_bits));
                ground += usize::from(p.thrust_n < ground_n);
                big += usize::from(d.torque_nm.iter().zip(TORQUE_ENVELOPE_NM).any(|(t, e)| t.abs() == e));
            }
            _ => refused += 1,
        }
    }
    assert_eq!(c.fallbacks(), 0, "the SO(3) torque never left the envelope here, so every Ok step was its own");
    assert!(refused > 50 && differ > 4_500 && ground > 100 && big > 100, "refused {refused} differ {differ} ground {ground} clamped {big}");
}

#[test]
fn an_overflowing_rate_gives_the_pid_torque_latched_until_reset_and_counted() {
    let mut bare = pid();
    let mut c = controller();
    let mut fresh = controller();
    let sp = Setpoint::Attitude {
        attitude_quat: about(0, 0.3),
        heading_rate_rads: 0.2,
        thrust_n: Settings::DEFAULT.ref_n,
    };
    let nav = |k: u64, rates_rads: [f32; 3]| NavState {
        t_us: 1_000_000 + k * 1_250,
        attitude_quat: [0.995_004_2, 0.099_833_42, 0.0, 0.0],
        rates_rads,
        ..level_nav()
    };
    let bits = |v: [f32; 3]| v.map(f32::to_bits);
    let poison = [1e21, 0.0, 1e21];
    let poisoned = law_torque_nm(&nav(0, [0.0; 3]), Target::Rates { rates_rads: [0.0; 3] }, poison);
    assert!(poisoned[1].is_nan() && !admissible_torque(&poisoned), "{poisoned:?}");
    for k in 1..=120u64 {
        let rates = if k == 40 { poison } else { [0.3, -0.2, 0.1] };
        let (n, p) = (nav(k, rates), bare.update(&nav(k, rates), &sp, &NO_LIMIT).unwrap());
        let d = c.update(&n, &sp, &NO_LIMIT).unwrap();
        assert_eq!(d.thrust_n.to_bits(), p.thrust_n.to_bits(), "step {k}");
        if k < 40 {
            assert!(!c.fallen_back() && c.fallbacks() == 0, "step {k}");
            assert_ne!(bits(d.torque_nm), bits(p.torque_nm), "step {k}: the law did not act");
        } else {
            assert!(c.fallen_back() && c.fallbacks() == 1, "step {k}");
            assert_eq!(bits(d.torque_nm), bits(p.torque_nm), "step {k}: not the PID torque");
            assert_eq!(bits(c.rate_log().p_nm), bits(bare.rate_log().p_nm), "step {k}");
        }
    }
    c.reset();
    bare.reset();
    assert!(!c.fallen_back() && c.fallbacks() == 1);
    for k in 200..260u64 {
        let n = nav(k, [0.3, -0.2, 0.1]);
        let p = bare.update(&n, &sp, &NO_LIMIT).unwrap();
        let d = c.update(&n, &sp, &NO_LIMIT).unwrap();
        let f = fresh.update(&n, &sp, &NO_LIMIT).unwrap();
        assert_eq!(bits(d.torque_nm), bits(f.torque_nm), "step {k}");
        assert_ne!(bits(d.torque_nm), bits(p.torque_nm), "step {k}");
    }
    assert!(!c.fallen_back() && c.fallbacks() == 1);
}
