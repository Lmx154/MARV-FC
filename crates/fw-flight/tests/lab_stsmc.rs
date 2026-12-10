#![cfg(feature = "lab")]

use fw_core::calib::GRAVITY_MPS2;
use fw_flight::gnc::{Controller, NavState, Saturation, Setpoint, Valid};
use fw_flight::hover_ref::Settings;
use fw_flight::lab::ctl::{CtlContract, LawInput, TORQUE_ENVELOPE_NM, Target, TorqueLaw, admissible_torque};
use fw_flight::lab::lqr::{
    INERTIA_MARV_TOML_CAD_NM_PER_RADS2, LAG_DESIGN_S, LAG_DOWN_MARV_TOML_S, LAG_UP_MARV_TOML_S, attitude_error_rad,
};
use fw_flight::lab::stsmc::{
    EDGE_NM, GAIN_LAG_RATIO, KP_PER_S, LAMBDA_PER_S, LAYER_ANGLE_RAD, LAYER_RADS, SURFACE_LAG_RATIO, Stsmc,
    TWIST_GAIN_RATIO, TWIST_LIMIT_NM, TWIST_RATE_PER_S, TWIST_TORQUE_SHARE_FRAC,
};
use fw_flight::pid::CascadedPid;
use fw_flight::tuning::Tuning;

fn f(v: f32) -> f64 {
    f64::from(v)
}

const H_S: f64 = 1.25e-3;
const SUB: usize = 5;
const DELAY_S: f64 = 1.5 * H_S;

fn lambda() -> f64 {
    f(LAMBDA_PER_S)
}

fn kp() -> f64 {
    f(KP_PER_S)
}

fn ki() -> f64 {
    f(KP_PER_S) * f(TWIST_RATE_PER_S)
}

fn layer() -> f64 {
    f(LAYER_RADS)
}

#[test]
fn the_gains_are_recomputed_from_the_card_inertia_and_the_motor_lag() {
    assert_eq!(INERTIA_MARV_TOML_CAD_NM_PER_RADS2, [5.154_68e-3, 4.953_42e-3, 9.219_342e-3]);
    assert_eq!(LAG_DESIGN_S, 0.5 * (0.045 + 0.06));
    assert_eq!((SURFACE_LAG_RATIO, GAIN_LAG_RATIO, TWIST_GAIN_RATIO, LAYER_ANGLE_RAD), (0.25, 0.75, 0.2, 0.1));
    let t = f(LAG_DESIGN_S);
    let lam = f(SURFACE_LAG_RATIO) / t;
    let gain = f(GAIN_LAG_RATIO) / t;
    let twist = f(TWIST_GAIN_RATIO) * gain;
    let width = lam * f(LAYER_ANGLE_RAD);
    let edge: [f64; 3] = core::array::from_fn(|i| f(INERTIA_MARV_TOML_CAD_NM_PER_RADS2[i]) * gain * width);
    let got = [lam, gain, twist, width, edge[0], edge[1], edge[2]];
    let want = [LAMBDA_PER_S, KP_PER_S, TWIST_RATE_PER_S, LAYER_RADS, EDGE_NM[0], EDGE_NM[1], EDGE_NM[2]];
    assert_eq!(got.map(|v| v as f32), want, "recomputed {got:?}");
    for axis in 0..3 {
        assert_eq!(TWIST_LIMIT_NM[axis], TWIST_TORQUE_SHARE_FRAC * TORQUE_ENVELOPE_NM[axis]);
    }
    let c = f(TWIST_GAIN_RATIO);
    let alpha = gain * width.sqrt();
    let beta = gain * twist * width;
    assert!((beta / (alpha * alpha) - c).abs() <= 1e-6 * c);
    let m = (1.0 + 4.0 * c + ((1.0 + 4.0 * c).powi(2) + 16.0 * c).sqrt()) / 2.0;
    let bound = beta / m;
    assert!((alpha * alpha - 4.0 * bound * (beta + bound) / (beta - bound)).abs() <= 1e-9 * alpha * alpha);
    println!(
        "lambda {lam:.4} /s, kp {gain:.4} /s, ki {:.4} /s2, layer {width:.4} rad/s, alpha {alpha:.4}, beta {beta:.4}, Levant bound C {bound:.4} rad/s3 (J*C {:?} Nm/s), margin beta/C {m:.4}",
        gain * twist,
        INERTIA_MARV_TOML_CAD_NM_PER_RADS2.map(|j| f(j) * bound)
    );
}

#[derive(Clone, Copy, Debug)]
struct Zc {
    re: f64,
    im: f64,
}

fn zc(re: f64, im: f64) -> Zc {
    Zc { re, im }
}

fn zadd(a: Zc, b: Zc) -> Zc {
    zc(a.re + b.re, a.im + b.im)
}

fn zsub(a: Zc, b: Zc) -> Zc {
    zc(a.re - b.re, a.im - b.im)
}

fn zmul(a: Zc, b: Zc) -> Zc {
    zc(a.re * b.re - a.im * b.im, a.re * b.im + a.im * b.re)
}

fn zdiv(a: Zc, b: Zc) -> Zc {
    let d = b.re * b.re + b.im * b.im;
    zc((a.re * b.re + a.im * b.im) / d, (a.im * b.re - a.re * b.im) / d)
}

fn zabs(a: Zc) -> f64 {
    a.re.hypot(a.im)
}

fn poly_mul(a: &[f64], b: &[f64]) -> Vec<f64> {
    let mut out = vec![0.0; a.len() + b.len() - 1];
    for (i, x) in a.iter().enumerate() {
        for (j, y) in b.iter().enumerate() {
            out[i + j] += x * y;
        }
    }
    out
}

fn poly_add(a: &[f64], b: &[f64]) -> Vec<f64> {
    let n = a.len().max(b.len());
    (0..n)
        .map(|k| {
            let at = |p: &[f64]| if k + p.len() >= n { p[k + p.len() - n] } else { 0.0 };
            at(a) + at(b)
        })
        .collect()
}

fn roots(p: &[f64]) -> Vec<Zc> {
    let n = p.len() - 1;
    let c: Vec<f64> = p.iter().map(|v| v / p[0]).collect();
    let radius = 1.0 + c[1..].iter().fold(0.0f64, |m, v| m.max(v.abs()));
    let eval = |z: Zc| c.iter().fold(zc(0.0, 0.0), |acc, v| zadd(zmul(acc, z), zc(*v, 0.0)));
    let mut z: Vec<Zc> = (0..n)
        .map(|k| {
            let a = 0.4 + 2.0 * core::f64::consts::PI * k as f64 / n as f64;
            zc(radius * a.cos(), radius * a.sin())
        })
        .collect();
    for _ in 0..20_000 {
        let mut moved: f64 = 0.0;
        for i in 0..n {
            let mut den = zc(1.0, 0.0);
            for j in 0..n {
                if i != j {
                    den = zmul(den, zsub(z[i], z[j]));
                }
            }
            let step = zdiv(eval(z[i]), den);
            z[i] = zsub(z[i], step);
            moved = moved.max(zabs(step) / zabs(z[i]).max(1e-12));
        }
        if moved < 1e-14 {
            break;
        }
    }
    for r in &z {
        let scale = c.iter().enumerate().map(|(k, v)| v.abs() * zabs(*r).powi((n - k) as i32)).sum::<f64>();
        assert!(zabs(eval(*r)) <= 1e-9 * scale, "root {r:?} of {p:?} did not converge");
    }
    z
}

fn characteristic(scale: f64, lag_s: f64, lam: f64, kp_e: f64, ki_e: f64) -> Vec<f64> {
    let a = DELAY_S / 2.0;
    let plant = poly_mul(&poly_mul(&[scale * lag_s, scale], &[a, 1.0]), &[1.0, 0.0, 0.0, 0.0]);
    let law = poly_mul(&[-a, 1.0], &[lam + kp_e, kp_e * lam + ki_e, ki_e * lam]);
    poly_add(&plant, &law)
}

fn rates_characteristic(scale: f64, lag_s: f64) -> Vec<f64> {
    let a = DELAY_S / 2.0;
    let plant = poly_mul(&poly_mul(&[scale * lag_s, scale], &[a, 1.0]), &[1.0, 0.0, 0.0]);
    let law = poly_mul(&[-a, 1.0], &[kp(), ki()]);
    poly_add(&plant, &law)
}

fn decay_and_damping(p: &[f64]) -> (f64, f64) {
    let r = roots(p);
    let decay = r.iter().map(|z| -z.re).fold(f64::INFINITY, f64::min);
    let damping = r.iter().map(|z| -z.re / zabs(*z)).fold(f64::INFINITY, f64::min);
    (decay, damping)
}

const SWEEP_SCALE: [f64; 3] = [0.75, 1.0, 1.25];
const LINEAR_LAG_S: [f64; 4] = [0.03, 0.045, 0.0525, 0.06];
const LAYER_DECAY_PER_S: f64 = 3.2;
const LAYER_DAMPING_ATTITUDE: f64 = 0.24;
const LAYER_DAMPING_RATES: f64 = 0.37;

#[test]
fn inside_the_layer_the_loop_decays_and_is_damped_at_every_card_inertia_and_lag_for_attitude_and_rates() {
    let mut seen = Vec::new();
    for scale in SWEEP_SCALE {
        for lag_s in LINEAR_LAG_S {
            let (att_decay, att_damping) = decay_and_damping(&characteristic(scale, lag_s, lambda(), kp(), ki()));
            let (rate_decay, rate_damping) = decay_and_damping(&rates_characteristic(scale, lag_s));
            seen.push(format!(
                "inertia x{scale} lag {lag_s}: attitude decay {att_decay:.3} /s damping {att_damping:.3}, rates decay {rate_decay:.3} /s damping {rate_damping:.3}"
            ));
            let msg = seen.join("\n");
            assert!(att_decay >= LAYER_DECAY_PER_S && att_damping >= LAYER_DAMPING_ATTITUDE, "{msg}");
            assert!(rate_decay >= LAYER_DECAY_PER_S && rate_damping >= LAYER_DAMPING_RATES, "{msg}");
        }
    }
    println!("{}", seen.join("\n"));
}

fn midpoint_fourier(a_norm: f64, shape: impl Fn(f64) -> f64) -> f64 {
    let n = 20_000;
    let sum: f64 = (0..n)
        .map(|k| {
            let psi = 2.0 * core::f64::consts::PI * (k as f64 + 0.5) / n as f64;
            shape(a_norm * psi.sin()) * psi.sin()
        })
        .sum();
    sum * 2.0 / (n as f64 * a_norm)
}

fn root_shape(x: f64) -> f64 {
    x / x.abs().max(1.0).sqrt()
}

fn sat_shape(x: f64) -> f64 {
    x / x.abs().max(1.0)
}

fn loop_w(w: f64, scale: f64, lag_s: f64) -> Zc {
    let p = zc(0.0, w);
    let delay = zc((-w * DELAY_S).cos(), (-w * DELAY_S).sin());
    let plant = zdiv(delay, zmul(zc(scale, 0.0), zmul(p, zadd(zmul(zc(lag_s, 0.0), p), zc(1.0, 0.0)))));
    let inner = zdiv(plant, zadd(zc(1.0, 0.0), zmul(zc(lambda(), 0.0), plant)));
    zmul(zadd(zc(1.0, 0.0), zdiv(zc(lambda(), 0.0), p)), inner)
}

fn pure_sign_cycle(scale: f64, lag_s: f64) -> Option<(f64, f64)> {
    let c1 = midpoint_fourier(1.0, |x| x.abs().sqrt() * x.signum());
    let alpha = kp() * layer().sqrt();
    let beta = ki() * layer();
    let mismatch = |w: f64| -> Option<(f64, f64)> {
        let lw = loop_w(w, scale, lag_s);
        let phase = (-core::f64::consts::PI - lw.im.atan2(lw.re)).rem_euclid(2.0 * core::f64::consts::PI) - 2.0 * core::f64::consts::PI;
        let phase = if phase < -core::f64::consts::PI { phase + 2.0 * core::f64::consts::PI } else { phase };
        if !(-core::f64::consts::FRAC_PI_2 < phase && phase < 0.0) {
            return None;
        }
        let root_a = 4.0 * beta / (core::f64::consts::PI * w * c1 * alpha * (-phase).tan());
        let a = root_a * root_a;
        let n = zc(c1 * alpha / root_a, -4.0 * beta / (core::f64::consts::PI * a * w));
        Some((zabs(zmul(lw, n)) - 1.0, a))
    };
    let grid: Vec<f64> = (0..4_000).map(|k| 10f64.powf(k as f64 * 3.0 / 4_000.0)).collect();
    for pair in grid.windows(2) {
        if let (Some((g0, _)), Some((g1, _))) = (mismatch(pair[0]), mismatch(pair[1]))
            && g0.signum() != g1.signum()
        {
            let (mut lo, mut hi) = (pair[0], pair[1]);
            for _ in 0..100 {
                let mid = 0.5 * (lo + hi);
                match mismatch(mid) {
                    Some((g, _)) if g.signum() == g0.signum() => lo = mid,
                    _ => hi = mid,
                }
            }
            return mismatch(lo).map(|(_, a)| (lo, a));
        }
    }
    None
}

#[derive(Clone, Copy, Debug, Default)]
struct PureSign {
    twist_nm: f32,
}

impl TorqueLaw for PureSign {
    fn torque_nm(&mut self, input: &LawInput) -> [f32; 3] {
        let Target::Attitude { attitude_quat, .. } = input.target else { panic!("attitude only") };
        let angle_rad = attitude_error_rad(input.nav.attitude_quat, attitude_quat)[0];
        let rate_error_rads = -input.rates_rads[0];
        let surface_rads = rate_error_rads + LAMBDA_PER_S * angle_rad;
        let root_sign_norm = libm::sqrtf(surface_rads.abs() / LAYER_RADS) * surface_rads.signum();
        self.twist_nm += input.dt_s * TWIST_RATE_PER_S * EDGE_NM[0] * surface_rads.signum();
        let model_nm = INERTIA_MARV_TOML_CAD_NM_PER_RADS2[0] * LAMBDA_PER_S * rate_error_rads;
        [model_nm + EDGE_NM[0] * root_sign_norm + self.twist_nm, 0.0, 0.0]
    }

    fn reset(&mut self) {
        self.twist_nm = 0.0;
    }
}

fn surface_rads(body: &Body, k: u64, sp: [f32; 4], axis: usize) -> f64 {
    let nav = body.nav(k);
    f(LAMBDA_PER_S * attitude_error_rad(nav.attitude_quat, sp)[axis]) - body.w[axis]
}

struct Swing {
    amplitude: f64,
    freq_rads: f64,
}

fn swing_of(s: &[f64]) -> Swing {
    let mean = s.iter().sum::<f64>() / s.len() as f64;
    let pp = s.iter().copied().fold(f64::NEG_INFINITY, f64::max) - s.iter().copied().fold(f64::INFINITY, f64::min);
    let crossings = s.windows(2).filter(|w| (w[0] - mean).signum() != (w[1] - mean).signum()).count();
    Swing {
        amplitude: pp / 2.0,
        freq_rads: core::f64::consts::PI * crossings as f64 / (s.len() as f64 * H_S),
    }
}

const DF_AMPLITUDE_TOL_FRAC: f64 = 0.25;
const DF_FREQ_TOL_FRAC: f64 = 0.15;
const LAYERED_SWING_RADS: f64 = 1e-6;

#[test]
fn describing_functions_predict_the_lag_limit_cycle_of_the_pure_sign_law_and_none_with_the_layer() {
    let (w_df, a_df) = pure_sign_cycle(1.0, f(LAG_DESIGN_S)).expect("the pure sign law with the lag has a harmonic balance");
    let sp = about(0, 0.05);
    let mut c = contract(PureSign::default());
    let mut body = Body::new(1.0, f(LAG_UP_MARV_TOML_S), f(LAG_DOWN_MARV_TOML_S));
    let mut s = Vec::new();
    for k in 0..(6.0 / H_S) as u64 {
        let d = c.update(&body.nav(k), &attitude(sp), &NO_LIMIT).unwrap();
        body.advance(d.torque_nm);
        if k as f64 * H_S >= 3.0 {
            s.push(surface_rads(&body, k + 1, sp, 0));
        }
    }
    let pure = swing_of(&s);
    let mut c = controller();
    let mut body = Body::new(1.0, f(LAG_UP_MARV_TOML_S), f(LAG_DOWN_MARV_TOML_S));
    let mut s = Vec::new();
    for k in 0..(6.0 / H_S) as u64 {
        let d = c.update(&body.nav(k), &attitude(sp), &NO_LIMIT).unwrap();
        body.advance(d.torque_nm);
        if k as f64 * H_S >= 3.0 {
            s.push(surface_rads(&body, k + 1, sp, 0));
        }
    }
    let layered = swing_of(&s);
    println!(
        "pure sign: DF {a_df:.4} rad/s at {w_df:.2} rad/s, simulated {:.4} rad/s at {:.2} rad/s; layered: simulated swing {:.2e} rad/s",
        pure.amplitude, pure.freq_rads, layered.amplitude
    );
    assert!((pure.amplitude - a_df).abs() <= DF_AMPLITUDE_TOL_FRAC * a_df, "{} vs {a_df}", pure.amplitude);
    assert!((pure.freq_rads - w_df).abs() <= DF_FREQ_TOL_FRAC * w_df, "{} vs {w_df}", pure.freq_rads);
    assert!(a_df < layer(), "the layer must hold the would-be cycle: {a_df} vs {}", layer());
    assert!(layered.amplitude <= LAYERED_SWING_RADS, "{}", layered.amplitude);
    let mut worst: f64 = f64::INFINITY;
    for k in 0..=50 {
        let a_norm = 10f64.powf(-2.0 + 5.0 * k as f64 / 50.0);
        let (n1, n2) = (midpoint_fourier(a_norm, root_shape), midpoint_fourier(a_norm, sat_shape));
        for scale in SWEEP_SCALE {
            for lag_s in LINEAR_LAG_S {
                let (decay, _) = decay_and_damping(&characteristic(scale, lag_s, lambda(), kp() * n1, ki() * n2));
                assert!(decay > 0.0, "amplitude {a_norm} layers, inertia x{scale}, lag {lag_s}: equivalent loop unstable");
                worst = worst.min(decay);
            }
        }
    }
    println!("layered: every equivalent loop from 0.01 to 1000 layers is stable, slowest decay {worst:.4} /s");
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
    gyro_noise: [f64; 3],
}

impl Body {
    fn new(scale: f64, lag_up_s: f64, lag_down_s: f64) -> Self {
        Body {
            inertia: INERTIA_MARV_TOML_CAD_NM_PER_RADS2.map(|j| f(j) * scale),
            lag_up_s,
            lag_down_s,
            q: [1.0, 0.0, 0.0, 0.0],
            w: [0.0; 3],
            up: [0.0; 3],
            down: [0.0; 3],
            queued: [0.0; 3],
            disturbance_nm: [0.0; 3],
            gyro_noise: [0.0; 3],
        }
    }

    fn nav(&self, k: u64) -> NavState {
        NavState {
            t_us: 1_000_000 + k * 1_250,
            attitude_quat: self.q.map(|v| v as f32),
            rates_rads: core::array::from_fn(|i| (self.w[i] + self.gyro_noise[i]) as f32),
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

fn controller() -> CtlContract<Stsmc> {
    contract(Stsmc::new())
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

const SWEEP_LAG_S: [(f32, f32); 3] = [(LAG_UP_MARV_TOML_S, LAG_DOWN_MARV_TOML_S), (0.03, 0.03), (0.06, 0.06)];

struct Response {
    rise_s: f64,
    overshoot_frac: f64,
    settle_s: f64,
    cross_rad: f64,
}

const STEP_RAD: f32 = 0.2;

fn step_response<L: TorqueLaw>(law: L, axis: usize, scale: f64, lag_up_s: f64, lag_down_s: f64) -> Response {
    let mut c = contract(law);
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
    let target = f(STEP_RAD);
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

fn rise_bounds_s() -> (f64, f64) {
    let surface = 9f64.ln() / lambda();
    (0.45 * surface, 1.1 * surface)
}

const OVERSHOOT_FRAC: f64 = 0.02;
const REACH_ALLOWANCE_S: f64 = 0.2;
const CROSS_RAD: f64 = 0.01;

fn settle_bound_s() -> f64 {
    50f64.ln() / lambda() + REACH_ALLOWANCE_S
}

fn meets_step_bounds(r: &Response) -> bool {
    let (lo, hi) = rise_bounds_s();
    lo <= r.rise_s && r.rise_s <= hi && r.overshoot_frac <= OVERSHOOT_FRAC && r.settle_s <= settle_bound_s() && r.cross_rad < CROSS_RAD
}

#[test]
fn a_0_2_rad_attitude_step_slides_on_the_surface_inside_the_bounds_at_every_card_inertia_and_lag() {
    let mut seen = Vec::new();
    for axis in 0..3 {
        for scale in SWEEP_SCALE {
            for (up, down) in SWEEP_LAG_S {
                let r = step_response(Stsmc::new(), axis, scale, f(up), f(down));
                seen.push(format!(
                    "axis {axis} inertia x{scale} lag {up}/{down}: rise {:.3} s overshoot {:.3} % settle {:.3} s cross {:.5} rad",
                    r.rise_s,
                    100.0 * r.overshoot_frac,
                    r.settle_s,
                    r.cross_rad
                ));
                assert!(meets_step_bounds(&r), "bounds rise {:?} s, settle {:.3} s\n{}", rise_bounds_s(), settle_bound_s(), seen.join("\n"));
            }
        }
    }
    println!("rise bounds {:?} s, settle bound {:.3} s\n{}", rise_bounds_s(), settle_bound_s(), seen.join("\n"));
}

struct Flipped(Stsmc);

impl TorqueLaw for Flipped {
    fn torque_nm(&mut self, input: &LawInput) -> [f32; 3] {
        self.0.torque_nm(input).map(|t| -t)
    }

    fn reset(&mut self) {
        self.0.reset();
    }
}

#[test]
fn negative_control_a_sign_flipped_law_fails_the_step_bounds() {
    let r = step_response(Flipped(Stsmc::new()), 0, 1.0, f(LAG_UP_MARV_TOML_S), f(LAG_DOWN_MARV_TOML_S));
    assert!(!meets_step_bounds(&r), "rise {} overshoot {} settle {}", r.rise_s, r.overshoot_frac, r.settle_s);
}

const DISTURBANCE_NM: [f64; 3] = [0.05, -0.05, 0.01];
const DISTURBANCE_ON_S: (f64, f64) = (0.5, 4.5);
const DISTURBANCE_BAND_FRAC: f64 = 0.02;
const DISTURBANCE_SETTLE_S: f64 = 6.0 / LAYER_DECAY_PER_S;
const DISTURBANCE_RESIDUAL_RAD: f64 = 1e-5;

fn proportional_offset_rad(axis: usize, d_nm: f64) -> f64 {
    d_nm / (f(INERTIA_MARV_TOML_CAD_NM_PER_RADS2[axis]) * kp() * lambda())
}

#[test]
fn a_constant_disturbance_torque_is_held_by_the_twist_state_with_no_steady_error_at_every_inertia_and_lag() {
    let mut seen = Vec::new();
    for (axis, d_nm) in DISTURBANCE_NM.into_iter().enumerate() {
        let offset = proportional_offset_rad(axis, d_nm).abs();
        let band = DISTURBANCE_BAND_FRAC * offset;
        for scale in SWEEP_SCALE {
            for (up, down) in SWEEP_LAG_S {
                let mut c = controller();
                let mut body = Body::new(scale, f(up), f(down));
                let sp = attitude([1.0, 0.0, 0.0, 0.0]);
                let (mut peak, mut settle_on, mut settle_off, mut residual): (f64, f64, f64, f64) = (0.0, 0.0, 0.0, f64::NAN);
                let mut held_nm = f32::NAN;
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
                        held_nm = c.law().twist_state_nm()[axis];
                    }
                }
                seen.push(format!(
                    "axis {axis} inertia x{scale} lag {up}/{down}: P offset {offset:.5} rad, peak {peak:.5} rad, settle on {settle_on:.3} s off {settle_off:.3} s, residual {residual:.2e} rad, twist {held_nm:.6} vs {:.6} Nm",
                    -d_nm
                ));
                let msg = seen.join("\n");
                assert!(peak <= offset, "{msg}");
                assert!(settle_on <= DISTURBANCE_SETTLE_S && settle_off <= DISTURBANCE_SETTLE_S, "{msg}");
                assert!(residual <= DISTURBANCE_RESIDUAL_RAD, "{msg}");
                assert!((f(held_nm) + d_nm).abs() <= 0.01 * d_nm.abs(), "{msg}");
                assert!(body.angle_rad(axis).abs() <= band, "{msg}");
                assert_eq!(c.fallbacks(), 0);
            }
        }
    }
    println!("{}", seen.join("\n"));
}

fn disturbance_to_angle(axis: usize, w: f64, scale: f64, lag_s: f64) -> f64 {
    let j = f(INERTIA_MARV_TOML_CAD_NM_PER_RADS2[axis]);
    let p = zc(0.0, w);
    let law = zadd(
        zadd(zmul(zc(lambda() + kp(), 0.0), p), zc(kp() * lambda() + ki(), 0.0)),
        zdiv(zc(ki() * lambda(), 0.0), p),
    );
    let delay = zc((-w * DELAY_S).cos(), (-w * DELAY_S).sin());
    let lagged = zdiv(zmul(delay, law), zadd(zmul(zc(lag_s, 0.0), p), zc(1.0, 0.0)));
    let den = zmul(zc(j, 0.0), zadd(zmul(zc(scale, 0.0), zmul(p, p)), lagged));
    1.0 / zabs(den)
}

fn levant_bound() -> f64 {
    let c = f(TWIST_GAIN_RATIO);
    ki() * layer() * 2.0 / (1.0 + 4.0 * c + ((1.0 + 4.0 * c).powi(2) + 16.0 * c).sqrt())
}

const SLOW_HZ: f64 = 0.25;
const SLOW_NM: [f64; 3] = [0.02, -0.02, 0.005];
const SLOW_START_RAD: f32 = 0.3;
const SLOW_RESIDUAL_TOL_FRAC: f64 = 0.2;

fn reach_bound_s() -> f64 {
    let alpha = kp() * layer().sqrt();
    let s0 = lambda() * f(SLOW_START_RAD);
    SWEEP_SCALE[2] * 2.0 * (s0.sqrt() - layer().sqrt()) / alpha + f(SWEEP_LAG_S[2].1)
}

#[test]
fn a_slowly_varying_disturbance_inside_the_levant_bound_is_reached_in_finite_time_and_leaves_the_linear_residual() {
    let c_bound = levant_bound();
    let w = 2.0 * core::f64::consts::PI * SLOW_HZ;
    let mut seen = Vec::new();
    for (axis, d_nm) in SLOW_NM.into_iter().enumerate() {
        assert!(d_nm.abs() * w < 0.75 * f(INERTIA_MARV_TOML_CAD_NM_PER_RADS2[axis]) * c_bound, "axis {axis}: the test disturbance must be inside the Levant bound");
        for scale in SWEEP_SCALE {
            for (up, down) in SWEEP_LAG_S {
                let mut c = controller();
                let mut body = Body::new(scale, f(up), f(down));
                let q0 = about(axis, -SLOW_START_RAD);
                body.q = q0.map(f64::from);
                let sp_q = [1.0, 0.0, 0.0, 0.0];
                let sp = attitude(sp_q);
                let mut reached: Option<f64> = None;
                let mut after_rads: f64 = 0.0;
                let mut tail = Vec::new();
                let end_s = 12.0;
                for k in 0..(end_s / H_S) as u64 {
                    let t_s = k as f64 * H_S;
                    body.disturbance_nm[axis] = d_nm * (w * t_s).sin();
                    let s = surface_rads(&body, k, sp_q, axis);
                    if s.abs() <= layer() {
                        reached.get_or_insert(t_s);
                    }
                    if reached.is_some() {
                        after_rads = after_rads.max(s.abs());
                    }
                    let out = c.update(&body.nav(k), &sp, &NO_LIMIT).unwrap();
                    body.advance(out.torque_nm);
                    if t_s >= end_s - 2.0 / SLOW_HZ {
                        tail.push(body.angle_rad(axis));
                    }
                }
                let residual = tail.iter().fold(0.0f64, |m, v| m.max(v.abs()));
                let predicted = d_nm.abs() * disturbance_to_angle(axis, w, scale, 0.5 * (f(up) + f(down)));
                let reach = reached.unwrap_or(f64::INFINITY);
                seen.push(format!(
                    "axis {axis} inertia x{scale} lag {up}/{down}: first entered the layer at {reach:.3} s (bound {:.3} s), then largest |s| {after_rads:.4} rad/s, residual {residual:.5} rad vs linear {predicted:.5} rad",
                    reach_bound_s()
                ));
                let msg = seen.join("\n");
                assert!(reach <= reach_bound_s(), "{msg}");
                assert!((residual - predicted).abs() <= SLOW_RESIDUAL_TOL_FRAC * predicted, "{msg}");
                assert_eq!(c.fallbacks(), 0);
            }
        }
    }
    println!("Levant bound C {c_bound:.4} rad/s3\n{}", seen.join("\n"));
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
        (0..12).map(|_| f64::from(self.unit()) * 0.5).sum::<f64>()
    }

    fn quat(&mut self, tilt: f32) -> [f32; 4] {
        let v = [tilt * self.unit(), tilt * self.unit(), 3.0 * self.unit()];
        let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        let half = n / 2.0;
        let s = if n > 0.0 { half.sin() / n } else { 0.0 };
        [half.cos(), s * v[0], s * v[1], s * v[2]]
    }
}

const NOISE_TORQUE_BAND_FRAC: (f64, f64) = (0.9, 1.15);
const NOISE_ATTITUDE_STD_RAD: f64 = 1e-3;

#[test]
fn gyro_noise_chatters_the_torque_by_the_layer_feedthrough_only_and_never_leaves_the_layer() {
    let sigma_rads = f(Tuning::DEFAULT.nav_arw_rad_per_sqrt_s) * f(FS_HZ).sqrt();
    let mut seen = Vec::new();
    for scale in SWEEP_SCALE {
        for (up, down) in SWEEP_LAG_S {
            let mut c = controller();
            let mut body = Body::new(scale, f(up), f(down));
            let mut r = Rng(0x5eed_0001);
            let sp_q = [1.0, 0.0, 0.0, 0.0];
            let sp = attitude(sp_q);
            let (mut sum, mut sum2, mut ang2, mut n) = ([0.0f64; 3], [0.0f64; 3], [0.0f64; 3], 0.0);
            let mut s_max: f64 = 0.0;
            for k in 0..(6.0 / H_S) as u64 {
                body.gyro_noise = core::array::from_fn(|_| sigma_rads * r.gauss());
                let nav = body.nav(k);
                let out = c.update(&nav, &sp, &NO_LIMIT).unwrap();
                if k as f64 * H_S >= 1.0 {
                    let e = attitude_error_rad(nav.attitude_quat, sp_q);
                    for i in 0..3 {
                        let t = f(out.torque_nm[i]);
                        sum[i] += t;
                        sum2[i] += t * t;
                        ang2[i] += body.angle_rad(i).powi(2);
                        s_max = s_max.max((f(LAMBDA_PER_S * e[i]) - f(nav.rates_rads[i])).abs());
                    }
                    n += 1.0;
                }
                body.advance(out.torque_nm);
            }
            let std: [f64; 3] = core::array::from_fn(|i| (sum2[i] / n - (sum[i] / n).powi(2)).sqrt());
            let feed: [f64; 3] = core::array::from_fn(|i| f(INERTIA_MARV_TOML_CAD_NM_PER_RADS2[i]) * (kp() + lambda()) * sigma_rads);
            let ratio: [f64; 3] = core::array::from_fn(|i| std[i] / feed[i]);
            let ang: [f64; 3] = core::array::from_fn(|i| (ang2[i] / n).sqrt());
            seen.push(format!(
                "inertia x{scale} lag {up}/{down}: torque std {std:.5?} Nm = {ratio:.3?} x feedthrough, attitude std {:?} rad, largest |s| {s_max:.4} rad/s (layer {:.4})",
                ang.map(|a| format!("{a:.2e}")),
                layer()
            ));
            let msg = seen.join("\n");
            assert!(ratio.iter().all(|q| NOISE_TORQUE_BAND_FRAC.0 <= *q && *q <= NOISE_TORQUE_BAND_FRAC.1), "{msg}");
            assert!(ang.iter().all(|a| *a <= NOISE_ATTITUDE_STD_RAD), "{msg}");
            assert!(s_max < layer(), "{msg}");
        }
    }
    println!("gyro noise {sigma_rads:.4} rad/s per sample\n{}", seen.join("\n"));
}

const RATES_WANT_RADS: [f64; 3] = [1.0, -0.5, 0.3];
const RATES_OVERSHOOT_FRAC: f64 = 0.45;
const RATES_SETTLE_S: f64 = 1.0;
const RATES_RESIDUAL_RADS: f64 = 1e-4;

#[test]
fn a_rates_setpoint_is_tracked_with_no_steady_error_against_the_gyroscopic_torque_at_every_inertia_and_lag() {
    let mut seen = Vec::new();
    for scale in SWEEP_SCALE {
        for (up, down) in SWEEP_LAG_S {
            let mut c = controller();
            let mut body = Body::new(scale, f(up), f(down));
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
            seen.push(format!("inertia x{scale} lag {up}/{down}: overshoot {:.3?} settle {settle:.3?} s residual {:?} rad/s", peak.map(|p| p - 1.0), err.map(|e| format!("{e:.2e}"))));
            let msg = seen.join("\n");
            for i in 0..3 {
                assert!(peak[i] - 1.0 <= RATES_OVERSHOOT_FRAC, "{msg}");
                assert!(settle[i] <= RATES_SETTLE_S, "{msg}");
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
fn a_limited_axis_freezes_the_twist_state_in_the_growing_direction_only() {
    let mut c = controller();
    let sp = rates_sp([4.0, -3.0, 0.2], weight_n());
    let roll_limited = Saturation { roll: true, ..NO_LIMIT };
    let mut t = 1_000_000;
    for _ in 0..5 {
        t += PERIOD_US;
        c.update(&level_nav(t), &sp, &NO_LIMIT).unwrap();
    }
    let before = c.law().twist_state_nm();
    assert!(before[0] > 0.0 && before[1] < 0.0 && before[2] > 0.0, "{before:?}");
    let mut prev = before;
    for k in 0..200 {
        t += PERIOD_US;
        let d = c.update(&level_nav(t), &sp, &roll_limited).unwrap();
        let now = c.law().twist_state_nm();
        assert!(now[0].abs() <= prev[0].abs(), "step {k}: the limited roll twist grew: {prev:?} -> {now:?}");
        assert!(now[1].abs() >= prev[1].abs() && now[2].abs() >= prev[2].abs(), "step {k}: {prev:?} -> {now:?}");
        assert!(admissible_torque(&d.torque_nm));
        prev = now;
    }
    assert_eq!(prev[0].to_bits(), before[0].to_bits());
    assert!(prev[1].abs() > 1.5 * before[1].abs() && prev[2].abs() > 1.5 * before[2].abs(), "{before:?} -> {prev:?}");
    let back = rates_sp([-4.0, -3.0, 0.2], weight_n());
    t += PERIOD_US;
    c.update(&level_nav(t), &back, &roll_limited).unwrap();
    let shrunk = c.law().twist_state_nm();
    assert!(shrunk[0].abs() < prev[0].abs(), "a limited twist must still shrink: {prev:?} -> {shrunk:?}");
}

#[test]
fn a_disturbance_ramped_inside_the_levant_bound_beyond_the_twist_limit_pins_the_twist_and_leaves_the_offset_the_edge_gain_predicts() {
    for (axis, over) in [(0usize, 1.1f64), (2, 1.25)] {
        let hold_nm = f(TWIST_LIMIT_NM[axis]);
        let d_nm = over * hold_nm;
        let ramp_s = d_nm / (0.5 * f(INERTIA_MARV_TOML_CAD_NM_PER_RADS2[axis]) * levant_bound());
        let mut c = controller();
        let mut body = Body::new(1.0, f(LAG_UP_MARV_TOML_S), f(LAG_DOWN_MARV_TOML_S));
        let sp = attitude([1.0, 0.0, 0.0, 0.0]);
        let mut worst_rad: f64 = 0.0;
        let mut error_rad = f64::NAN;
        for k in 0..((ramp_s + 6.0) / H_S) as u64 {
            body.disturbance_nm[axis] = d_nm * (k as f64 * H_S / ramp_s).min(1.0);
            let nav = body.nav(k);
            error_rad = f(attitude_error_rad(nav.attitude_quat, [1.0, 0.0, 0.0, 0.0])[axis]);
            worst_rad = worst_rad.max(error_rad.abs());
            let out = c.update(&nav, &sp, &NO_LIMIT).unwrap();
            body.advance(out.torque_nm);
            assert!(c.law().twist_state_nm()[axis].abs() <= TWIST_LIMIT_NM[axis]);
        }
        assert_eq!(c.law().twist_state_nm()[axis].to_bits(), (-TWIST_LIMIT_NM[axis]).to_bits());
        let r = (d_nm - hold_nm) / f(EDGE_NM[axis]);
        let sigma = if r <= 1.0 { r } else { r * r };
        let want_error_rad = -sigma * layer() / lambda();
        println!("axis {axis}: disturbance {d_nm:.4} Nm, twist pinned at {:.4} Nm, error {error_rad:.5} rad vs {want_error_rad:.5} rad, largest error {worst_rad:.4} rad, ramp {ramp_s:.1} s", -hold_nm);
        assert!((error_rad - want_error_rad).abs() <= 0.01 * want_error_rad.abs(), "axis {axis}: {error_rad} vs {want_error_rad}");
        assert!(worst_rad <= 1.1 * want_error_rad.abs(), "axis {axis}: {worst_rad} vs {want_error_rad}");
    }
}

#[test]
fn below_ground_thrust_the_twist_state_is_zero_and_the_torque_still_acts() {
    let mut c = controller();
    let below = ground_n() * 0.99;
    let mut t = 1_000_000;
    t += PERIOD_US;
    c.update(&level_nav(t), &rates_sp([2.0, -2.0, 1.0], weight_n()), &NO_LIMIT).unwrap();
    t += PERIOD_US;
    c.update(&level_nav(t), &rates_sp([2.0, -2.0, 1.0], weight_n()), &NO_LIMIT).unwrap();
    assert!(c.law().twist_state_nm().iter().all(|v| *v != 0.0));
    for k in 0..300 {
        t += PERIOD_US;
        let d = c.update(&level_nav(t), &rates_sp([2.0, -2.0, 1.0], below), &NO_LIMIT).unwrap();
        assert_eq!(c.law().twist_state_nm(), [0.0; 3], "step {k}");
        assert!(d.torque_nm[0] > 0.0 && d.torque_nm[1] < 0.0 && d.torque_nm[2] > 0.0, "step {k}");
        assert!(d.thrust_n < ground_n());
    }
    t += PERIOD_US;
    c.update(&level_nav(t), &rates_sp([2.0, -2.0, 1.0], ground_n()), &NO_LIMIT).unwrap();
    let v = c.law().twist_state_nm();
    assert!(v[0] > 0.0 && v[1] < 0.0 && v[2] > 0.0, "at ground thrust the twist runs again: {v:?}");
}

#[test]
fn reset_returns_the_stsmc_and_the_contract_to_a_fresh_start_bit_for_bit() {
    let run = |c: &mut CtlContract<Stsmc>, k0: u64| {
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
    assert!(used.law().twist_state_nm().iter().all(|v| *v != 0.0));
    used.reset();
    assert_eq!(*used.law(), Stsmc::new());
    assert_eq!(used.law().twist_state_nm(), [0.0; 3]);
    assert_eq!(used.rate_log().p_nm, [0.0; 3]);
    assert_eq!(run(&mut used, 10_000), run(&mut fresh, 10_000));
    assert_eq!(first, run(&mut controller(), 0));
}

#[test]
fn contract_thrust_and_refusals_are_the_pids_bit_for_bit_with_the_stsmc_inside_and_its_torque_always_admissible() {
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
        assert!(c.law().twist_state_nm().iter().zip(TWIST_LIMIT_NM).all(|(v, l)| v.abs() <= l), "step {k}");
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
    stsmc: Stsmc,
    bad_at: usize,
    calls: usize,
}

impl TorqueLaw for Spiked {
    fn torque_nm(&mut self, input: &LawInput) -> [f32; 3] {
        self.calls += 1;
        let out = self.stsmc.torque_nm(input);
        if self.calls == self.bad_at { [out[0], f32::NAN, out[2]] } else { out }
    }

    fn reset(&mut self) {
        self.stsmc.reset();
    }
}

#[test]
fn contract_a_bad_stsmc_torque_gives_the_pid_torque_latched_and_counted_and_reset_restarts_a_fresh_stsmc() {
    let mut bare = CascadedPid::new(&Tuning::DEFAULT, FS_HZ, weight_n());
    let mut c = contract(Spiked {
        stsmc: Stsmc::new(),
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
    assert_eq!(c.law().stsmc, Stsmc::new());
    let mut fresh = controller();
    let mut body = Body::new(1.0, 0.045, 0.06);
    for k in 0..400u64 {
        let nav = body.nav(10_000 + k);
        let d = c.update(&nav, &sp, &NO_LIMIT).unwrap();
        let f = fresh.update(&nav, &sp, &NO_LIMIT).unwrap();
        assert_eq!(d.torque_nm.map(f32::to_bits), f.torque_nm.map(f32::to_bits), "step {k} after reset");
        body.advance(d.torque_nm);
    }
    assert_eq!(c.law().stsmc, *fresh.law());
    assert_eq!(c.fallbacks(), 1);
}

#[test]
fn the_stsmc_torque_stays_finite_and_inside_the_envelope_and_its_twist_inside_the_limit_for_any_sound_input() {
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
        assert!(c.law().twist_state_nm().iter().zip(TWIST_LIMIT_NM).all(|(v, l)| v.abs() <= l), "step {k}");
    }
    assert_eq!(c.fallbacks(), 0);
}
