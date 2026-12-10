#![cfg(feature = "lab")]

use fw_core::calib::GRAVITY_MPS2;
use fw_flight::gnc::{Controller, NavState, Refused, Saturation, Setpoint, ThrustTorque, Valid};
use fw_flight::hover_ref::Settings;
use fw_flight::lab::ctl::{CtlContract, LawInput, TORQUE_ENVELOPE_NM, Target, TorqueLaw, admissible_torque};
use fw_flight::lab::geo_l1::{FILTER_CUTOFF_RADS, GeoL1, PREDICTOR_POLE_PER_S};
use fw_flight::lab::lqr::{INERTIA_MARV_TOML_CAD_NM_PER_RADS2, LAG_DESIGN_S, LAG_DOWN_MARV_TOML_S, LAG_UP_MARV_TOML_S};
use fw_flight::lab::so3::{BANDWIDTH_RADS, K_OMEGA_NM_PER_RADS, K_R_NM_PER_RAD, So3};
use fw_flight::pid::CascadedPid;
use fw_flight::tuning::{Gains, Tuning};

const H_S: f64 = 1.25e-3;
const SUB: usize = 5;
const PERIOD_US: u64 = 1_250;

#[test]
fn the_predictor_pole_is_the_baseline_bandwidth_and_the_two_pole_filter_four_times_the_motor_pole() {
    assert_eq!(PREDICTOR_POLE_PER_S, BANDWIDTH_RADS);
    assert_eq!(FILTER_CUTOFF_RADS, 4.0 / LAG_DESIGN_S);
    let a = f64::from(PREDICTOR_POLE_PER_S);
    let w_c = f64::from(FILTER_CUTOFF_RADS);
    let lag_pole_rads = 1.0 / f64::from(LAG_DESIGN_S);
    let bias_frac = 1.0 - (-a * H_S).exp();
    let beta = 1.0 - (-w_c * H_S).exp();
    let nyquist_rads = core::f64::consts::PI / H_S;
    let filter_phase_deg = 2.0 * (a / w_c).atan().to_degrees();
    let lag_phase_deg = (a / lag_pole_rads).atan().to_degrees();
    println!(
        "steady share left to the baseline {:.4} %, filter step {beta:.5}, cutoff {w_c:.3} rad/s, Nyquist / cutoff {:.1}, phase at the baseline bandwidth: filter {filter_phase_deg:.1} deg, motor lag {lag_phase_deg:.1} deg",
        100.0 * bias_frac,
        nyquist_rads / w_c
    );
    assert!(bias_frac <= 0.014, "{bias_frac}");
    assert!(w_c * 30.0 <= nyquist_rads, "{w_c}");
    assert!(filter_phase_deg <= 0.6 * lag_phase_deg, "{filter_phase_deg} vs {lag_phase_deg}");
}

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
    gyro_noise_rads: [f32; 3],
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
            gyro_noise_rads: [0.0; 3],
        }
    }

    fn card() -> Self {
        Body::new(1.0, f64::from(LAG_UP_MARV_TOML_S), f64::from(LAG_DOWN_MARV_TOML_S))
    }

    fn nav(&self, k: u64) -> NavState {
        NavState {
            t_us: 1_000_000 + k * PERIOD_US,
            attitude_quat: self.q.map(|v| v as f32),
            rates_rads: core::array::from_fn(|i| self.w[i] as f32 + self.gyro_noise_rads[i]),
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

fn weight_n() -> f32 {
    Settings::DEFAULT.ref_n
}

fn ground_n() -> f32 {
    Tuning::DEFAULT.ground_thrust_g * (weight_n() / GRAVITY_MPS2) * GRAVITY_MPS2
}

fn contract<L: TorqueLaw>(law: L) -> CtlContract<L> {
    CtlContract::new(&Tuning::DEFAULT, 800.0, weight_n(), law)
}

fn controller() -> CtlContract<GeoL1> {
    contract(GeoL1::new())
}

fn pid() -> CascadedPid {
    CascadedPid::new(&Tuning::DEFAULT, 800.0, weight_n())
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
        thrust_n: weight_n(),
    }
}

fn level() -> Setpoint {
    attitude([1.0, 0.0, 0.0, 0.0])
}

const DISTURBANCES_NM: [(usize, f64); 3] = [(0, 0.05), (1, -0.05), (2, 0.01)];
const DIST_STEADY_OF_SO3_FRAC: f64 = 0.02;
const DIST_PEAK_OF_SO3_FRAC: f64 = 0.8;
const DIST_SETTLE_S: f64 = 1.0;
const DIST_SETTLE_BAND_OF_SO3_FRAC: f64 = 0.1;
const DIST_ESTIMATE_FRAC: f64 = 0.03;

struct Disturbed {
    peak_rad: f64,
    steady_rad: f64,
    settle_s: f64,
    back_rad: f64,
    estimate_frac: f64,
}

fn disturbed<L: TorqueLaw>(law: L, axis: usize, d_nm: f64, band_rad: f64, estimate: fn(&L) -> Option<[f32; 3]>) -> Disturbed {
    let mut c = contract(law);
    let mut body = Body::card();
    let (mut peak, mut steady, mut last_out_s, mut estimate_frac): (f64, f64, f64, f64) = (0.0, 0.0, 0.0, 0.0);
    for k in 0..(7.0 / H_S) as u64 {
        let t_s = k as f64 * H_S;
        body.disturbance_nm[axis] = if (0.5..4.5).contains(&t_s) { d_nm } else { 0.0 };
        let out = c.update(&body.nav(k), &level(), &NO_LIMIT).unwrap();
        body.advance(out.torque_nm);
        let e = body.angle_rad(axis).abs();
        peak = peak.max(e);
        if (0.5..4.5).contains(&t_s) && e > band_rad {
            last_out_s = t_s + H_S - 0.5;
        }
        if (4.4..4.5).contains(&t_s) {
            steady = steady.max(e);
            if let Some(d_hat) = estimate(c.law()).map(|v| f64::from(v[axis])) {
                estimate_frac = estimate_frac.max((d_hat - d_nm).abs() / d_nm.abs());
            }
        }
    }
    assert_eq!(c.fallbacks(), 0);
    Disturbed {
        peak_rad: peak,
        steady_rad: steady,
        settle_s: last_out_s,
        back_rad: body.angle_rad(axis).abs(),
        estimate_frac,
    }
}

#[test]
fn a_constant_disturbance_torque_leaves_no_steady_offset_where_so3_leaves_its_proportional_one() {
    let mut seen = Vec::new();
    for (axis, d_nm) in DISTURBANCES_NM {
        let predicted = (d_nm / f64::from(K_R_NM_PER_RAD[axis])).asin().abs();
        let band = DIST_SETTLE_BAND_OF_SO3_FRAC * predicted;
        let so3 = disturbed(So3::new(), axis, d_nm, band, |_| None);
        let l1 = disturbed(GeoL1::new(), axis, d_nm, band, |l| Some(l.disturbance_estimate_nm()));
        seen.push(format!(
            "axis {axis} {d_nm} N m: SO(3) steady {:.5} rad peak {:.5} rad | L1 steady {:.2e} rad ({:.2} % of SO(3)) peak {:.5} rad settle {:.3} s estimate error {:.2} % after removal {:.2e} rad",
            so3.steady_rad,
            so3.peak_rad,
            l1.steady_rad,
            100.0 * l1.steady_rad / predicted,
            l1.peak_rad,
            l1.settle_s,
            100.0 * l1.estimate_frac,
            l1.back_rad
        ));
        let msg = seen.join("\n");
        assert!((so3.steady_rad - predicted).abs() <= 0.02 * predicted, "{msg}");
        assert!(l1.steady_rad <= DIST_STEADY_OF_SO3_FRAC * predicted, "{msg}");
        assert!(l1.peak_rad <= DIST_PEAK_OF_SO3_FRAC * predicted, "{msg}");
        assert!(l1.settle_s <= DIST_SETTLE_S, "{msg}");
        assert!(l1.estimate_frac <= DIST_ESTIMATE_FRAC, "{msg}");
        assert!(l1.back_rad <= DIST_STEADY_OF_SO3_FRAC * predicted, "{msg}");
    }
    println!("{}", seen.join("\n"));
}

const SINE_HZ: f64 = 0.2;
const SINE_NM: [(usize, f64); 2] = [(0, 0.05), (2, 0.01)];
const SINE_ANGLE_OF_SO3_FRAC: f64 = 0.2;
const SINE_ESTIMATE_OF_AMPLITUDE_FRAC: f64 = 0.1;

fn sine_worst<L: TorqueLaw>(law: L, axis: usize, amp_nm: f64, estimate: fn(&L) -> Option<[f32; 3]>) -> (f64, f64) {
    let mut c = contract(law);
    let mut body = Body::card();
    let (mut angle, mut est): (f64, f64) = (0.0, 0.0);
    for k in 0..(10.0 / H_S) as u64 {
        let t_s = k as f64 * H_S;
        let d = amp_nm * (2.0 * core::f64::consts::PI * SINE_HZ * t_s).sin();
        body.disturbance_nm[axis] = d;
        let out = c.update(&body.nav(k), &level(), &NO_LIMIT).unwrap();
        if let (true, Some(d_hat)) = (t_s >= 5.0, estimate(c.law()).map(|v| f64::from(v[axis]))) {
            est = est.max((d_hat - d).abs() / amp_nm);
        }
        body.advance(out.torque_nm);
        if t_s >= 5.0 {
            angle = angle.max(body.angle_rad(axis).abs());
        }
    }
    assert_eq!(c.fallbacks(), 0);
    (angle, est)
}

#[test]
fn a_slowly_varying_disturbance_torque_is_tracked_by_the_estimate_and_leaves_a_fraction_of_the_so3_error() {
    let mut seen = Vec::new();
    for (axis, amp_nm) in SINE_NM {
        let (so3, _) = sine_worst(So3::new(), axis, amp_nm, |_| None);
        let (l1, est) = sine_worst(GeoL1::new(), axis, amp_nm, |l| Some(l.disturbance_estimate_nm()));
        seen.push(format!(
            "axis {axis} {amp_nm} N m at {SINE_HZ} Hz: SO(3) worst {so3:.5} rad, L1 worst {l1:.5} rad ({:.1} %), estimate error {:.2} % of the amplitude",
            100.0 * l1 / so3,
            100.0 * est
        ));
        let msg = seen.join("\n");
        assert!(l1 <= SINE_ANGLE_OF_SO3_FRAC * so3, "{msg}");
        assert!(est <= SINE_ESTIMATE_OF_AMPLITUDE_FRAC, "{msg}");
    }
    println!("{}", seen.join("\n"));
}

struct Response {
    rise_s: f64,
    overshoot_frac: f64,
    settle_s: f64,
    cross_rad: f64,
}

const STEP_RAD: f32 = 0.2;
const RISE_S: (f64, f64) = (0.17, 0.33);
const OVERSHOOT_FRAC: f64 = 0.12;
const SETTLE_S: f64 = 1.0;
const HEAVY_SETTLE_S: f64 = 1.1;
const CROSS_RAD: f64 = 0.01;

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

#[test]
fn a_0_2_rad_attitude_step_meets_the_so3_bounds_at_every_card_inertia_and_lag_with_a_longer_settle_when_heavier() {
    let mut seen = Vec::new();
    for axis in 0..3 {
        for scale in [0.75, 1.0, 1.25] {
            for (up, down) in [(LAG_UP_MARV_TOML_S, LAG_DOWN_MARV_TOML_S), (0.03, 0.03), (0.06, 0.06)] {
                let r = step_response(axis, scale, f64::from(up), f64::from(down));
                let tag = format!("axis {axis} inertia x{scale} lag {up}/{down}");
                seen.push(format!("{tag}: rise {:.3} s overshoot {:.2} % settle {:.3} s cross {:.4} rad", r.rise_s, 100.0 * r.overshoot_frac, r.settle_s, r.cross_rad));
                let msg = seen.join("\n");
                assert!(RISE_S.0 <= r.rise_s && r.rise_s <= RISE_S.1, "{msg}");
                assert!(r.overshoot_frac <= OVERSHOOT_FRAC, "{msg}");
                assert!(r.settle_s <= if scale > 1.0 { HEAVY_SETTLE_S } else { SETTLE_S }, "{msg}");
                assert!(r.cross_rad < CROSS_RAD, "{msg}");
            }
        }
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

    fn gauss(&mut self) -> f64 {
        let u1 = 0.5 * (f64::from(self.unit()) + 1.0) + 1e-9;
        let u2 = 0.5 * (f64::from(self.unit()) + 1.0);
        (-2.0 * u1.ln()).sqrt() * (2.0 * core::f64::consts::PI * u2).cos()
    }

    fn quat(&mut self, tilt: f32) -> [f32; 4] {
        let v = [tilt * self.unit(), tilt * self.unit(), 3.0 * self.unit()];
        let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        let s = if n > 0.0 { (n / 2.0).sin() / n } else { 0.0 };
        [(n / 2.0).cos(), s * v[0], s * v[1], s * v[2]]
    }
}

const GYRO_NOISE_RADS: f64 = 0.02;
const NOISE_ADAPTIVE_OF_RATE_TERM_RATIO: f64 = 2.0;
const NOISE_TORQUE_OF_SO3_RATIO: f64 = 3.0;
const NOISE_ATTITUDE_OF_SO3_RATIO: f64 = 2.5;
const NOISE_ATTITUDE_RAD: f64 = 2e-3;

struct Noisy {
    torque_sd_nm: [f64; 3],
    adaptive_sd_nm: [f64; 3],
    attitude_rms_rad: f64,
    roll_mean_rad: f64,
}

fn sd(v: &[f64]) -> f64 {
    let m = v.iter().sum::<f64>() / v.len() as f64;
    (v.iter().map(|x| (x - m) * (x - m)).sum::<f64>() / v.len() as f64).sqrt()
}

fn noisy<L: TorqueLaw>(law: L, adaptive: fn(&L) -> [f32; 3]) -> Noisy {
    let mut c = contract(law);
    let mut body = Body::card();
    let mut r = Rng(0x00c0_ffee);
    body.disturbance_nm[0] = 0.05;
    let mut torque: Vec<[f64; 3]> = Vec::new();
    let mut adapt: Vec<[f64; 3]> = Vec::new();
    let mut angle: Vec<[f64; 3]> = Vec::new();
    for k in 0..(5.0 / H_S) as u64 {
        body.gyro_noise_rads = core::array::from_fn(|_| (GYRO_NOISE_RADS * r.gauss()) as f32);
        let out = c.update(&body.nav(k), &level(), &NO_LIMIT).unwrap();
        body.advance(out.torque_nm);
        if k as f64 * H_S >= 2.0 {
            torque.push(out.torque_nm.map(f64::from));
            adapt.push(adaptive(c.law()).map(f64::from));
            angle.push(rotation_vector_rad(body.q));
        }
    }
    assert_eq!(c.fallbacks(), 0);
    let column = |v: &[[f64; 3]], i: usize| v.iter().map(|x| x[i]).collect::<Vec<_>>();
    let roll = column(&angle, 0);
    Noisy {
        torque_sd_nm: core::array::from_fn(|i| sd(&column(&torque, i))),
        adaptive_sd_nm: core::array::from_fn(|i| sd(&column(&adapt, i))),
        attitude_rms_rad: (0..3).map(|i| sd(&column(&angle, i)).powi(2)).sum::<f64>().sqrt(),
        roll_mean_rad: roll.iter().sum::<f64>() / roll.len() as f64,
    }
}

#[test]
fn gyro_noise_through_the_fast_adaptation_is_bounded_by_the_filter() {
    let so3 = noisy(So3::new(), |_| [0.0; 3]);
    let l1 = noisy(GeoL1::new(), GeoL1::adaptive_torque_nm);
    let predicted = (0.05 / f64::from(K_R_NM_PER_RAD[0])).asin();
    let rate_term: [f64; 3] = core::array::from_fn(|i| f64::from(K_OMEGA_NM_PER_RADS[i]) * GYRO_NOISE_RADS);
    let msg = format!(
        "noise {GYRO_NOISE_RADS} rad/s: K_Omega sigma {rate_term:.5?} N m | SO(3) torque sd {:.5?} N m attitude sd {:.3e} rad roll mean {:.5} rad | L1 torque sd {:.5?} N m adaptive sd {:.5?} N m attitude sd {:.3e} rad roll mean {:.2e} rad",
        so3.torque_sd_nm, so3.attitude_rms_rad, so3.roll_mean_rad, l1.torque_sd_nm, l1.adaptive_sd_nm, l1.attitude_rms_rad, l1.roll_mean_rad
    );
    println!("{msg}");
    for (i, term) in rate_term.iter().enumerate() {
        assert!(l1.adaptive_sd_nm[i] <= NOISE_ADAPTIVE_OF_RATE_TERM_RATIO * term, "{msg}");
        assert!(l1.torque_sd_nm[i] <= NOISE_TORQUE_OF_SO3_RATIO * so3.torque_sd_nm[i], "{msg}");
    }
    assert!(l1.attitude_rms_rad <= NOISE_ATTITUDE_OF_SO3_RATIO * so3.attitude_rms_rad, "{msg}");
    assert!(l1.attitude_rms_rad <= NOISE_ATTITUDE_RAD, "{msg}");
    assert!(l1.roll_mean_rad.abs() <= DIST_STEADY_OF_SO3_FRAC * predicted, "{msg}");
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
    let (mut lo, mut hi, mut off, mut rate, mut settled) = (f64::INFINITY, f64::NEG_INFINITY, 0.0f64, 0.0f64, 0.0);
    for k in 0..(3.0 / H_S) as u64 {
        let d = c.update(&body.nav(k), &level(), &NO_LIMIT).unwrap();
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
    assert_eq!(c.fallbacks(), 0, "the L1 torque left the envelope");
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
fn a_large_tilt_on_a_combined_axis_is_recovered_the_short_way_within_the_so3_bounds() {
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

fn input<'a>(nav: &'a NavState, target: Target, rates_rads: [f32; 3], dt_s: f32, limited: Saturation, below_ground: bool) -> LawInput<'a> {
    LawInput {
        target,
        nav,
        rates_rads,
        dt_s,
        limited,
        below_ground,
        pid_torque_nm: [0.0; 3],
    }
}

#[test]
fn a_limited_axis_freezes_the_adaptive_torque_in_the_growing_direction_only() {
    let mut c = controller();
    let mut body = Body::card();
    let roll_limited = Saturation { roll: true, ..NO_LIMIT };
    let mut k = 0u64;
    body.disturbance_nm = [0.03, -0.03, 0.0];
    while k < (1.5 / H_S) as u64 {
        let out = c.update(&body.nav(k), &level(), &NO_LIMIT).unwrap();
        body.advance(out.torque_nm);
        k += 1;
    }
    let before = c.law().adaptive_torque_nm();
    assert!(before[0] > 0.02 && before[1] < -0.02, "{before:?}");
    body.disturbance_nm = [0.06, -0.06, 0.0];
    let mut prev = before;
    for _ in 0..400 {
        let out = c.update(&body.nav(k), &level(), &roll_limited).unwrap();
        body.advance(out.torque_nm);
        k += 1;
        let now = c.law().adaptive_torque_nm();
        assert!(now[0].abs() <= prev[0].abs(), "step {k}: the limited roll adaptive torque grew: {prev:?} -> {now:?}");
        assert!(admissible_torque(&out.torque_nm));
        prev = now;
    }
    assert!(prev[1].abs() > 1.5 * before[1].abs(), "{before:?} -> {prev:?}");
    body.disturbance_nm = [0.0; 3];
    let start = c.law().adaptive_torque_nm()[0].abs();
    for _ in 0..400 {
        let out = c.update(&body.nav(k), &level(), &roll_limited).unwrap();
        body.advance(out.torque_nm);
        k += 1;
    }
    let end = c.law().adaptive_torque_nm()[0].abs();
    assert!(end <= 0.5 * start, "a limited adaptive torque must still shrink: {start} -> {end}");
}

#[test]
fn below_ground_thrust_the_adaptive_element_restarts_every_step_and_the_so3_torque_acts_alone() {
    let mut l1 = GeoL1::new();
    let mut so3 = So3::new();
    let target = Target::Attitude {
        attitude_quat: about(0, 0.3),
        rates_ff_rads: [0.0, 0.0, 0.1],
    };
    for k in 0..300u32 {
        let wobble_rads = 0.05 * (k % 7) as f32;
        let rates = [0.3 + wobble_rads, -0.2 - wobble_rads, 0.1 + wobble_rads];
        let nav = NavState {
            attitude_quat: [0.995_004_2, 0.099_833_42, 0.0, 0.0],
            ..level_nav(1_000_000)
        };
        let dt_s = if k == 0 { 0.0 } else { 1.25e-3 };
        let i = input(&nav, target, rates, dt_s, NO_LIMIT, true);
        let t = l1.torque_nm(&i);
        assert_eq!(t.map(f32::to_bits), so3.torque_nm(&i).map(f32::to_bits), "step {k}");
        assert_eq!(l1.disturbance_estimate_nm(), [0.0; 3], "step {k}");
        assert_eq!(l1.adaptive_torque_nm(), [0.0; 3], "step {k}");
        assert_eq!(l1.rate_estimate_rads().map(f32::to_bits), rates.map(f32::to_bits), "step {k}");
    }
    let mut c = controller();
    let mut body = Body::card();
    body.disturbance_nm = [0.03, 0.0, 0.0];
    let sp = |thrust_n: f32| Setpoint::Attitude {
        attitude_quat: [1.0, 0.0, 0.0, 0.0],
        heading_rate_rads: 0.0,
        thrust_n,
    };
    for k in 0..200u64 {
        let out = c.update(&body.nav(k), &sp(0.99 * ground_n()), &NO_LIMIT).unwrap();
        body.advance(out.torque_nm);
        assert_eq!(c.law().adaptive_torque_nm(), [0.0; 3], "step {k}");
    }
    for k in 200..203u64 {
        let out = c.update(&body.nav(k), &sp(weight_n()), &NO_LIMIT).unwrap();
        body.advance(out.torque_nm);
    }
    assert!(c.law().adaptive_torque_nm()[0] != 0.0, "at ground thrust the adaptation runs again: {:?}", c.law());
}

#[test]
fn the_disturbance_estimate_and_the_adaptive_torque_stay_inside_the_envelope_for_any_sound_input() {
    let mut l1 = GeoL1::new();
    let mut r = Rng(0x0001_a1a1);
    let (mut sigma_at_bound, mut moved) = (0usize, 0usize);
    for k in 0..20_000usize {
        let scale = if k % 9 == 4 { 200.0 } else { 3.0 };
        let nav = NavState {
            attitude_quat: r.quat(if k % 5 == 0 { 3.0 } else { 0.5 }),
            ..level_nav(1_000_000)
        };
        let target = if r.bit(3) {
            Target::Rates {
                rates_rads: [r.unit() * 5.0, r.unit() * 5.0, r.unit() * 2.0],
            }
        } else {
            Target::Attitude {
                attitude_quat: r.quat(1.0),
                rates_ff_rads: [r.unit(), r.unit(), r.unit()],
            }
        };
        let limited = Saturation {
            roll: r.bit(6),
            pitch: r.bit(6),
            yaw: r.bit(5),
            ..NO_LIMIT
        };
        let dt_s = if r.bit(50) { 0.0 } else { 1.25e-3 * (1.0 + 0.9 * r.unit()).max(0.0) + if r.bit(40) { 3.5e-3 } else { 0.0 } };
        let rates = [r.unit() * scale, r.unit() * scale, r.unit() * scale];
        let t = l1.torque_nm(&input(&nav, target, rates, dt_s, limited, r.bit(30)));
        let sigma = l1.disturbance_estimate_nm();
        let filtered = l1.adaptive_torque_nm();
        assert!(admissible_torque(&t), "step {k}: {t:?}");
        assert!(admissible_torque(&sigma), "step {k}: sigma {sigma:?}");
        assert!(admissible_torque(&filtered), "step {k}: filtered {filtered:?}");
        sigma_at_bound += usize::from(sigma.iter().zip(TORQUE_ENVELOPE_NM).any(|(s, e)| s.abs() == e));
        moved += usize::from(filtered.iter().any(|f| f.abs() > 1e-3));
    }
    assert!(sigma_at_bound > 1_000 && moved > 10_000, "at bound {sigma_at_bound} moved {moved}");
}

#[test]
fn reset_returns_the_l1_law_and_the_contract_to_a_fresh_start_bit_for_bit() {
    let run = |c: &mut CtlContract<GeoL1>, k0: u64| {
        let mut body = Body::card();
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
    assert_ne!(used.rate_log().p_nm, [0.0; 3]);
    assert_ne!(used.law().adaptive_torque_nm(), [0.0; 3]);
    assert_ne!(*used.law(), GeoL1::new());
    used.reset();
    assert_eq!(*used.law(), GeoL1::new());
    assert_eq!(used.rate_log().p_nm, [0.0; 3]);
    assert_eq!(run(&mut used, 10_000), run(&mut fresh, 10_000));
    assert_eq!(first, run(&mut controller(), 0));
    let mut law = GeoL1::new();
    let nav = level_nav(1_000_000);
    let target = Target::Rates { rates_rads: [0.5, 0.0, 0.0] };
    for k in 0..50 {
        law.torque_nm(&input(&nav, target, [0.1 * k as f32, 0.0, 0.0], 1.25e-3, NO_LIMIT, false));
    }
    assert_ne!(law, GeoL1::new());
    law.reset();
    assert_eq!(law, GeoL1::new());
}

fn thrust_bits(d: &Result<ThrustTorque, Refused>) -> Option<u32> {
    d.as_ref().ok().map(|t| t.thrust_n.to_bits())
}

#[test]
fn the_contract_keeps_the_pids_thrust_and_refusals_bit_for_bit_with_geo_l1_inside() {
    let mut bare = pid();
    let mut c = controller();
    let mut r = Rng(0x5eed_0004);
    let mut t_us = 1_000_000u64;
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
                ground += usize::from(p.thrust_n < ground_n());
                big += usize::from(d.torque_nm.iter().zip(TORQUE_ENVELOPE_NM).any(|(t, e)| t.abs() == e));
            }
            _ => refused += 1,
        }
    }
    assert_eq!(c.fallbacks(), 0, "the L1 torque never left the envelope here, so every Ok step was its own");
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
        thrust_n: weight_n(),
    };
    let nav = |k: u64, rates_rads: [f32; 3]| NavState {
        t_us: 1_000_000 + k * PERIOD_US,
        attitude_quat: [0.995_004_2, 0.099_833_42, 0.0, 0.0],
        rates_rads,
        ..level_nav(0)
    };
    let bits = |v: [f32; 3]| v.map(f32::to_bits);
    let poison = [1e21, 0.0, 1e21];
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
