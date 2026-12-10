#![cfg(feature = "lab")]

use fw_core::calib::GRAVITY_MPS2;
use fw_core::sample::{BaroReading, BaroSample};
use fw_flight::eskf::{Aiding, Eskf};
use fw_flight::gnc::{Estimator, NavState, Sensors};
use fw_flight::imu::{ImuReading, ImuSample};
use fw_flight::lab::ekf2::{BAZ_MAX_MPS2, BG_MAX_RADS, D_VALID_SIGMA_M, VD_VALID_SIGMA_MPS};
use fw_flight::lab::{Contract, Ekf2};
use fw_flight::mahony_baro::{ISA_GAS_CONSTANT_J_PER_KG_K, ISA_LAPSE_K_M, ISA_P0_PA, ISA_T0_K};
use fw_flight::tuning::Tuning;

const DT_US: u64 = 1_250;
const DT_S: f32 = 1.25e-3;
const BARO_EVERY: u64 = 16;
const BIAS_RADS: [f32; 3] = [0.005, -0.004, 0.003];
const BAZ_TRUE_MPS2: f32 = 0.1;
const GYRO_NOISE_RADS: f32 = 1.4e-3;
const ACCEL_NOISE_MPS2: f32 = 0.016;
const BARO_NOISE_M: f32 = 0.2;
const LEVEL: [f32; 3] = [0.0, 0.0, 1.0];
const GROUND_S: f32 = 10.0;

struct Noise(u64);

impl Noise {
    fn gauss(&mut self) -> f32 {
        let mut s = 0.0;
        for _ in 0..12 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            s += (self.0 >> 40) as f32 / (1u64 << 24) as f32;
        }
        s - 6.0
    }

    fn add(&mut self, v: [f32; 3], sd: f32) -> [f32; 3] {
        v.map(|x| x + sd * self.gauss())
    }
}

fn pressure_at(height_m: f32) -> f32 {
    let e = f64::from(GRAVITY_MPS2) / (f64::from(ISA_LAPSE_K_M) * f64::from(ISA_GAS_CONSTANT_J_PER_KG_K));
    let t0 = f64::from(ISA_T0_K);
    let t = t0 - f64::from(ISA_LAPSE_K_M) * f64::from(height_m);
    (f64::from(ISA_P0_PA) * (t / t0).powf(e)) as f32
}

struct Bench<E: Estimator> {
    e: E,
    t_us: u64,
    k: u64,
    noise: Noise,
}

impl<E: Estimator> Bench<E> {
    fn new(e: E) -> Self {
        Bench { e, t_us: 1_000_000, k: 0, noise: Noise(0x9e37_79b9_7f4a_7c15) }
    }

    fn step(&mut self, gyro_rads: [f32; 3], accel_mps2: [f32; 3], baro_height_m: Option<f32>) -> NavState {
        self.t_us += DT_US;
        self.k += 1;
        let gyro_rads = self.noise.add(gyro_rads, GYRO_NOISE_RADS);
        let accel_mps2 = self.noise.add(accel_mps2, ACCEL_NOISE_MPS2);
        let baro = baro_height_m.filter(|_| self.k.is_multiple_of(BARO_EVERY)).map(|h| BaroSample {
            reading: BaroReading { pressure_pa: pressure_at(h + BARO_NOISE_M * self.noise.gauss()), temperature_c: 15.0 },
            t_us: self.t_us,
            seq: (self.k / BARO_EVERY) as u32,
        });
        self.e.update(&Sensors {
            imu1: ImuSample {
                reading: ImuReading { gyro_rads, accel_mps2, temperature_c: 25.0 },
                t_us: self.t_us,
                seq: self.k as u32,
            },
            imu2: None,
            baro,
            mag: None,
            gnss: None,
            external: None,
        })
    }

    fn rest(&mut self, baro_height_m: Option<f32>) -> NavState {
        self.step(BIAS_RADS, level_force(0.0), baro_height_m)
    }
}

fn steps(seconds: f32) -> usize {
    (seconds / DT_S) as usize
}

fn level_force(accel_d_mps2: f32) -> [f32; 3] {
    [0.0, 0.0, accel_d_mps2 - GRAVITY_MPS2 + BAZ_TRUE_MPS2]
}

fn specific_force(down: [f32; 3]) -> [f32; 3] {
    down.map(|v| -GRAVITY_MPS2 * v)
}

fn tilted(roll_deg: f32, pitch_deg: f32) -> [f32; 3] {
    let (r, p) = (roll_deg.to_radians(), pitch_deg.to_radians());
    [-p.sin(), r.sin() * p.cos(), r.cos() * p.cos()]
}

fn down_of(nav: &NavState) -> [f32; 3] {
    let [w, x, y, z] = nav.attitude_quat;
    [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), w * w - x * x - y * y + z * z]
}

fn tilt_err_deg(nav: &NavState, down: [f32; 3]) -> f32 {
    let c: f32 = down_of(nav).iter().zip(down).map(|(a, b)| a * b).sum();
    c.clamp(-1.0, 1.0).acos().to_degrees()
}

fn bias_err_perp_rads(est: [f32; 3], down: [f32; 3]) -> f32 {
    let e = [0, 1, 2].map(|i| est[i] - BIAS_RADS[i]);
    let along: f32 = e.iter().zip(down).map(|(a, b)| a * b).sum();
    e.iter().zip(down).map(|(a, d)| (a - along * d).powi(2)).sum::<f32>().sqrt()
}

fn check_nav(nav: &NavState) {
    let n: f32 = nav.attitude_quat.iter().map(|v| v * v).sum::<f32>().sqrt();
    assert!((n - 1.0).abs() < 1e-5, "|q| = {n}");
    assert!(nav.attitude_quat[0] >= 0.0);
    assert!(nav.rates_rads.iter().chain(&nav.velocity_mps).chain(&nav.position_m).all(|v| v.is_finite()));
    let v = nav.valid;
    assert!(v.tilt && v.rates, "{v:?}");
    assert!(!v.heading && !v.velocity_ne && !v.position_ne, "EKF2 never claims heading or NE: {v:?}");
    assert_eq!(v.position_d, v.velocity_d);
    assert_eq!(nav.velocity_mps[..2], [0.0; 2]);
    assert_eq!(nav.position_m[..2], [0.0; 2]);
    let s = nav.sigma.expect("EKF2 reports its sigmas");
    assert!(s.tilt_rad.is_finite() && s.tilt_rad >= 0.0);
    assert!(s.heading_rad.is_infinite() && s.velocity_ne_mps.is_infinite() && s.position_ne_m.is_infinite());
    if v.position_d {
        assert!(s.position_d_m <= D_VALID_SIGMA_M && s.velocity_d_mps <= VD_VALID_SIGMA_MPS, "{s:?}");
    }
}

fn learn_on_the_ground<E: Estimator>(b: &mut Bench<E>) {
    for _ in 0..steps(GROUND_S) {
        b.rest(Some(0.0));
    }
    b.e.set_armed(true);
}

#[test]
fn ekf2_disarmed_holds_tilt_and_learns_the_static_gyro_bias_perpendicular_to_gravity() {
    for down in [LEVEL, tilted(20.0, -10.0), tilted(-35.0, 25.0)] {
        let mut b = Bench::new(Ekf2::new(&Tuning::DEFAULT));
        let (mut worst_deg, mut bias_5_s, mut bias_20_s, mut d_2_s) = (0.0f32, 0.0f32, 0.0f32, 0.0f32);
        for k in 0..steps(30.0) {
            let nav = b.step(BIAS_RADS, specific_force(down), Some(0.0));
            check_nav(&nav);
            worst_deg = worst_deg.max(tilt_err_deg(&nav, down));
            let e = bias_err_perp_rads(b.e.gyro_bias_rads(), down);
            if k >= steps(2.0) {
                assert!(nav.valid.position_d, "step {k}: D not valid on the ground");
                d_2_s = d_2_s.max(nav.position_m[2].abs()).max(nav.velocity_mps[2].abs());
            }
            if k >= steps(5.0) {
                bias_5_s = bias_5_s.max(e);
            }
            if k >= steps(20.0) {
                bias_20_s = bias_20_s.max(e);
            }
        }
        println!("down {down:?}: tilt error at most {worst_deg:.3} deg; gyro bias error perpendicular to gravity at most {bias_5_s:.6} rad/s after 5 s, {bias_20_s:.6} after 20 s; |D|, |vD| at most {d_2_s:.4} after 2 s");
        assert!(worst_deg < 0.5, "{down:?}: tilt error {worst_deg} deg");
        assert!(bias_5_s < 2e-4 && bias_20_s < 1e-4, "{down:?}: bias error {bias_5_s} {bias_20_s} rad/s");
        assert!(d_2_s < 0.05, "{down:?}: resting D or vD {d_2_s}");
        assert!(b.e.gyro_bias_rads().iter().all(|v| v.abs() <= BG_MAX_RADS));
    }
}

#[test]
fn ekf2_converges_from_a_30_degree_initial_tilt_error() {
    for (armed, bias) in [(false, BIAS_RADS), (true, [0.0; 3])] {
        for wrong in [tilted(30.0, 0.0), tilted(0.0, -30.0), tilted(-21.47, 21.47)] {
            let mut b = Bench::new(Ekf2::new(&Tuning::DEFAULT));
            b.e.set_armed(armed);
            let first = b.step(bias, specific_force(wrong), Some(0.0));
            assert!((tilt_err_deg(&first, LEVEL) - 30.0).abs() < 0.5, "aligned on the wrong force: {first:?}");
            let (mut last_over_1deg_s, mut err_30_s, mut bias_10_s, mut bias_30_s) = (0.0f32, 0.0f32, 0.0f32, 0.0f32);
            for k in 1..steps(30.0) {
                let nav = b.step(bias, specific_force(LEVEL), Some(0.0));
                check_nav(&nav);
                let e = tilt_err_deg(&nav, LEVEL);
                if e > 1.0 {
                    last_over_1deg_s = k as f32 * DT_S;
                }
                let be = bias_err_perp_rads(b.e.gyro_bias_rads(), LEVEL) * f32::from(u8::from(!armed));
                if k >= steps(10.0) {
                    bias_10_s = bias_10_s.max(be);
                }
                if k >= steps(25.0) {
                    err_30_s = err_30_s.max(e);
                    bias_30_s = bias_30_s.max(be);
                }
            }
            println!("armed {armed} wrong {wrong:?}: tilt error above 1 deg until {last_over_1deg_s:.3} s, at most {err_30_s:.3} deg over 25..30 s; bias error at most {bias_10_s:.6} rad/s after 10 s, {bias_30_s:.6} after 25 s");
            assert!(last_over_1deg_s < if armed { 3.0 } else { 0.5 }, "armed {armed} {wrong:?}");
            assert!(err_30_s < 0.25, "armed {armed} {wrong:?}");
            assert!(bias_10_s < 1e-3 && bias_30_s < 3e-4, "armed {armed} {wrong:?}");
            if armed {
                assert_eq!(b.e.gyro_bias_rads(), [0.0; 3], "armed from the start: no gyro bias learned in flight");
            }
        }
    }
}

#[test]
fn ekf2_static_baro_converges_on_the_ground_and_holds_d_and_vd_armed() {
    let mut b = Bench::new(Contract::new(Ekf2::new(&Tuning::DEFAULT)));
    let mut ground = 0.0f32;
    for k in 0..steps(GROUND_S) {
        let nav = b.rest(Some(0.0));
        check_nav(&nav);
        if k >= steps(2.0) {
            assert!(nav.valid.position_d && nav.valid.velocity_d, "step {k}");
            ground = ground.max(nav.position_m[2].abs()).max(nav.velocity_mps[2].abs());
        }
    }
    let baz = b.e.inner().accel_z_bias_mps2();
    let bb = b.e.inner().baro_bias_m();
    b.e.set_armed(true);
    let (mut d, mut vd, mut sd) = (0.0f32, 0.0f32, 0.0f32);
    for k in 0..steps(60.0) {
        let nav = b.rest(Some(0.0));
        check_nav(&nav);
        assert!(nav.valid.position_d, "armed step {k}: D dropped on a static baro");
        d = d.max(nav.position_m[2].abs());
        vd = vd.max(nav.velocity_mps[2].abs());
        sd = sd.max(nav.sigma.map_or(f32::INFINITY, |s| s.position_d_m));
        assert_eq!(b.e.inner().baro_bias_m().to_bits(), bb.to_bits(), "armed step {k}: the baro bias moved");
    }
    let st = *b.e.inner().stats();
    println!("ground: |D|, |vD| at most {ground:.4} after 2 s, accel-z bias {baz:.4} m/s2 (true {BAZ_TRUE_MPS2}), baro bias {bb:.4} m; armed 60 s: |D| at most {d:.3} m, |vD| {vd:.3} m/s, sigma D at most {sd:.3} m; {st:?}");
    assert!(ground < 0.05);
    assert!((baz - BAZ_TRUE_MPS2).abs() < 0.03, "accel-z bias {baz}");
    assert!(d < 0.5 && vd < 0.2, "armed static: D {d} vD {vd}");
    assert!(b.e.inner().accel_z_bias_mps2().abs() <= BAZ_MAX_MPS2);
    assert_eq!((st.baro_gated, st.height_resets, st.recovered, b.e.refused()), (0, 0, 0, 0));
}

const ACCEL_PROFILE_MPS2: f32 = 1.5;
const PROFILE: [(f32, f32); 9] = [
    (1.0, -ACCEL_PROFILE_MPS2),
    (4.0, 0.0),
    (1.0, ACCEL_PROFILE_MPS2),
    (5.0, 0.0),
    (1.0, ACCEL_PROFILE_MPS2),
    (4.0, 0.0),
    (1.0, -ACCEL_PROFILE_MPS2),
    (5.0, 0.0),
    (2.0, 0.0),
];

fn truth_at(t_s: f32) -> (f32, f32, f32) {
    let (mut p, mut v, mut start) = (0.0f32, 0.0f32, 0.0f32);
    for (dur, a) in PROFILE {
        if t_s <= start {
            return (p, v, 0.0);
        }
        let dt = (t_s - start).min(dur);
        p += v * dt + 0.5 * a * dt * dt;
        v += a * dt;
        if t_s < start + dur {
            return (p, v, a);
        }
        start += dur;
    }
    (p, v, 0.0)
}

fn profile_s() -> f32 {
    PROFILE.iter().map(|(d, _)| d).sum()
}

struct Track {
    max_d: f32,
    max_vd: f32,
    rms_d: f32,
    rms_vd: f32,
    invalid: usize,
    top_d: f32,
}

fn climb<E: Estimator>(e: E) -> Track {
    let delay_s = Tuning::DEFAULT.nav_baro_delay_us as f32 * 1e-6;
    let mut b = Bench::new(e);
    learn_on_the_ground(&mut b);
    let mut t = Track { max_d: 0.0, max_vd: 0.0, rms_d: 0.0, rms_vd: 0.0, invalid: 0, top_d: 0.0 };
    let n = steps(profile_s());
    for k in 0..n {
        let s = (k + 1) as f32 * DT_S;
        let (_, _, a) = truth_at(s);
        let (pb, _, _) = truth_at(s - delay_s);
        let nav = b.step(BIAS_RADS, level_force(a), Some(-pb));
        let (p, v, _) = truth_at(s);
        let (ed, ev) = (nav.position_m[2] - p, nav.velocity_mps[2] - v);
        t.max_d = t.max_d.max(ed.abs());
        t.max_vd = t.max_vd.max(ev.abs());
        t.rms_d += ed * ed;
        t.rms_vd += ev * ev;
        t.invalid += usize::from(!(nav.valid.position_d && nav.valid.velocity_d));
        t.top_d = t.top_d.min(p);
    }
    t.rms_d = (t.rms_d / n as f32).sqrt();
    t.rms_vd = (t.rms_vd / n as f32).sqrt();
    t
}

#[test]
fn ekf2_tracks_a_climb_and_descent_within_bounds_and_within_twice_eskf2() {
    let ekf = climb(Contract::new(Ekf2::new(&Tuning::DEFAULT)));
    let mut eskf = Box::new(Eskf::with_aiding(&Tuning::DEFAULT, Aiding::ImuBaro).expect("ESKF2 takes the default tuning"));
    let esk = climb(&mut *eskf);
    println!(
        "7.5 m climb and descent at 1.5 m/s, baro noise {BARO_NOISE_M} m, accel-z bias {BAZ_TRUE_MPS2} m/s2 (top D {:.2} m): \
         EKF2 D error max {:.3} rms {:.3} m, vD error max {:.3} rms {:.3} m/s, {} steps invalid; \
         ESKF2 D error max {:.3} rms {:.3} m, vD error max {:.3} rms {:.3} m/s, {} steps invalid",
        ekf.top_d, ekf.max_d, ekf.rms_d, ekf.max_vd, ekf.rms_vd, ekf.invalid, esk.max_d, esk.rms_d, esk.max_vd, esk.rms_vd, esk.invalid
    );
    assert!(ekf.top_d < -7.4, "the profile climbs 7.5 m");
    assert_eq!(ekf.invalid, 0);
    assert!(ekf.max_d < 0.6 && ekf.max_vd < 0.4, "EKF2 worst D {} vD {}", ekf.max_d, ekf.max_vd);
    assert!(ekf.rms_d < 0.3 && ekf.rms_vd < 0.2, "EKF2 rms D {} vD {}", ekf.rms_d, ekf.rms_vd);
    assert!(ekf.rms_d <= 2.0 * esk.rms_d && ekf.rms_vd <= 2.0 * esk.rms_vd, "EKF2 outside twice ESKF2");
}

#[test]
fn ekf2_learns_baro_drift_and_steps_on_the_ground_and_holds_the_baro_bias_armed() {
    let mut b = Bench::new(Contract::new(Ekf2::new(&Tuning::DEFAULT)));
    for _ in 0..steps(GROUND_S) {
        b.rest(Some(0.0));
    }
    let drift_mps = 0.02;
    let mut ground = 0.0f32;
    for k in 0..steps(60.0) {
        let nav = b.rest(Some(drift_mps * k as f32 * DT_S));
        check_nav(&nav);
        assert!(nav.valid.position_d, "drift step {k}");
        ground = ground.max(nav.position_m[2].abs()).max(nav.velocity_mps[2].abs());
    }
    let drifted_m = drift_mps * 60.0;
    let bb_drift = b.e.inner().baro_bias_m();
    for k in 0..steps(20.0) {
        let nav = b.rest(Some(drifted_m + 3.0));
        check_nav(&nav);
        assert!(nav.valid.position_d, "step-change step {k}");
        ground = ground.max(nav.position_m[2].abs()).max(nav.velocity_mps[2].abs());
    }
    let bb_step = b.e.inner().baro_bias_m();
    println!("ground: baro bias {bb_drift:.3} m after a {drifted_m} m drift in 60 s, {bb_step:.3} m 20 s after a further 3 m step; |D|, |vD| at most {ground:.4}");
    assert!((bb_drift - drifted_m).abs() < 0.3, "baro bias {bb_drift} after the drift");
    assert!((bb_step - drifted_m - 3.0).abs() < 0.3, "baro bias {bb_step} after the step");
    assert!(ground < 0.1, "resting D or vD {ground}");

    b.e.set_armed(true);
    let base = drifted_m + 3.0;
    let (mut vd, mut d_end) = (0.0f32, 0.0f32);
    for k in 0..steps(30.0) {
        let s = k as f32 * DT_S;
        let nav = b.rest(Some(base + if s >= 5.0 { 1.0 } else { 0.0 }));
        check_nav(&nav);
        assert!(nav.valid.position_d, "armed step {k}");
        assert_eq!(b.e.inner().baro_bias_m().to_bits(), bb_step.to_bits(), "armed step {k}: the baro bias moved");
        vd = vd.max(nav.velocity_mps[2].abs());
        if s >= 15.0 {
            d_end = d_end.max((nav.position_m[2] + 1.0).abs());
        }
    }
    println!("armed: a 1 m baro step goes to D (|D + 1| at most {d_end:.3} m from 10 s after it), |vD| at most {vd:.3} m/s, baro bias held at {bb_step:.3} m");
    assert!(d_end < 0.3 && vd < 0.5, "armed step: D error {d_end} vD {vd}");
}

#[test]
fn ekf2_baro_outage_drops_vertical_validity_at_the_aid_timeout_and_recovers() {
    let timeout_s = Tuning::DEFAULT.nav_aid_timeout_us as f32 * 1e-6;
    let mut b = Bench::new(Contract::new(Ekf2::new(&Tuning::DEFAULT)));
    learn_on_the_ground(&mut b);
    for _ in 0..steps(10.0) {
        assert!(b.rest(Some(0.0)).valid.position_d);
    }
    let sigma_d = |nav: &NavState| nav.sigma.map_or(f32::INFINITY, |s| s.position_d_m);
    let start = b.rest(None);
    let (mut dropped_s, mut worst_d, mut sigma_end) = (None, 0.0f32, 0.0f32);
    for k in 1..steps(8.0) {
        let nav = b.rest(None);
        check_nav(&nav);
        let s = k as f32 * DT_S;
        if !nav.valid.position_d && dropped_s.is_none() {
            dropped_s = Some(s);
        }
        assert!(nav.valid.position_d == dropped_s.is_none(), "validity came back without a baro at {s} s");
        assert!(!nav.valid.velocity_d || nav.valid.position_d);
        worst_d = worst_d.max(nav.position_m[2].abs());
        sigma_end = sigma_d(&nav);
    }
    let mut back_s = None;
    for k in 0..steps(3.0) {
        let nav = b.rest(Some(0.0));
        if nav.valid.position_d && back_s.is_none() {
            back_s = Some(k as f32 * DT_S);
        }
    }
    let dropped = dropped_s.unwrap_or(f32::INFINITY);
    let back = back_s.unwrap_or(f32::INFINITY);
    println!("baro outage: D valid until {dropped:.4} s (timeout {timeout_s} s), |D| at most {worst_d:.3} m, sigma D {:.3} -> {sigma_end:.3} m; valid again {back:.4} s after the baro returned", sigma_d(&start));
    assert!(dropped >= timeout_s - 0.1 && dropped <= timeout_s + 0.0025, "dropped at {dropped} s");
    assert!(worst_d < 1.0);
    assert!(sigma_end > sigma_d(&start));
    assert!(back < 0.1, "valid again at {back} s");
}
