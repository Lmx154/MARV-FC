#![cfg(feature = "lab")]

use fw_core::calib::GRAVITY_MPS2;
use fw_core::sample::{BaroReading, BaroSample};
use fw_flight::eskf::{Aiding, Eskf};
use fw_flight::gnc::{Estimator, NavState, Sensors};
use fw_flight::imu::{ImuReading, ImuSample};
use fw_flight::lab::ekf2::{BAZ_MAX_MPS2, BG_MAX_RADS, D_VALID_SIGMA_M, VD_VALID_SIGMA_MPS};
use fw_flight::lab::ukf2::{SLICE_UPDATE_GAIN, SLICES};
use fw_flight::lab::{Contract, Ekf2, Ukf2, Ukf2Work, admissible};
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
    assert!(!v.heading && !v.velocity_ne && !v.position_ne, "never claims heading or NE: {v:?}");
    assert_eq!(v.position_d, v.velocity_d);
    assert_eq!(nav.velocity_mps[..2], [0.0; 2]);
    assert_eq!(nav.position_m[..2], [0.0; 2]);
    let s = nav.sigma.expect("reports its sigmas");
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
fn ukf2_disarmed_holds_tilt_and_learns_the_static_gyro_bias_perpendicular_to_gravity() {
    for down in [LEVEL, tilted(20.0, -10.0), tilted(-35.0, 25.0)] {
        let mut b = Bench::new(Ukf2::new(&Tuning::DEFAULT));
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
fn ukf2_converges_from_a_30_degree_initial_tilt_error() {
    for (armed, bias) in [(false, BIAS_RADS), (true, [0.0; 3])] {
        for wrong in [tilted(30.0, 0.0), tilted(0.0, -30.0), tilted(-21.47, 21.47)] {
            let mut b = Bench::new(Ukf2::new(&Tuning::DEFAULT));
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
fn ukf2_static_baro_converges_on_the_ground_and_holds_d_and_vd_armed() {
    let mut b = Bench::new(Contract::new(Ukf2::new(&Tuning::DEFAULT)));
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
    assert_eq!((st.baro_gated, st.height_resets, st.recovered, st.factorisation_failures, b.e.refused()), (0, 0, 0, 0, 0));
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
fn ukf2_tracks_a_climb_and_descent_within_bounds_and_within_twice_eskf2() {
    let ukf = climb(Contract::new(Ukf2::new(&Tuning::DEFAULT)));
    let mut eskf = Box::new(Eskf::with_aiding(&Tuning::DEFAULT, Aiding::ImuBaro).expect("ESKF2 takes the default tuning"));
    let esk = climb(&mut *eskf);
    println!(
        "7.5 m climb and descent at 1.5 m/s, baro noise {BARO_NOISE_M} m, accel-z bias {BAZ_TRUE_MPS2} m/s2 (top D {:.2} m): \
         UKF2 D error max {:.3} rms {:.3} m, vD error max {:.3} rms {:.3} m/s, {} steps invalid; \
         ESKF2 D error max {:.3} rms {:.3} m, vD error max {:.3} rms {:.3} m/s, {} steps invalid",
        ukf.top_d, ukf.max_d, ukf.rms_d, ukf.max_vd, ukf.rms_vd, ukf.invalid, esk.max_d, esk.rms_d, esk.max_vd, esk.rms_vd, esk.invalid
    );
    assert!(ukf.top_d < -7.4, "the profile climbs 7.5 m");
    assert_eq!(ukf.invalid, 0);
    assert!(ukf.max_d < 0.6 && ukf.max_vd < 0.4, "UKF2 worst D {} vD {}", ukf.max_d, ukf.max_vd);
    assert!(ukf.rms_d < 0.3 && ukf.rms_vd < 0.2, "UKF2 rms D {} vD {}", ukf.rms_d, ukf.rms_vd);
    assert!(ukf.rms_d <= 2.0 * esk.rms_d && ukf.rms_vd <= 2.0 * esk.rms_vd, "UKF2 outside twice ESKF2");
}

#[test]
fn ukf2_learns_baro_drift_and_steps_on_the_ground_and_holds_the_baro_bias_armed() {
    let mut b = Bench::new(Contract::new(Ukf2::new(&Tuning::DEFAULT)));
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
fn ukf2_baro_outage_drops_vertical_validity_at_the_aid_timeout_and_recovers() {
    let timeout_s = Tuning::DEFAULT.nav_aid_timeout_us as f32 * 1e-6;
    let mut b = Bench::new(Contract::new(Ukf2::new(&Tuning::DEFAULT)));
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

#[test]
fn ukf2_tracks_the_climb_and_descent_no_worse_than_ekf2() {
    let ukf = climb(Contract::new(Ukf2::new(&Tuning::DEFAULT)));
    let ekf = climb(Contract::new(Ekf2::new(&Tuning::DEFAULT)));
    println!(
        "climb and descent: UKF2 D error max {:.3} rms {:.3} m, vD error max {:.3} rms {:.3} m/s, {} steps invalid; \
         EKF2 D error max {:.3} rms {:.3} m, vD error max {:.3} rms {:.3} m/s, {} steps invalid",
        ukf.max_d, ukf.rms_d, ukf.max_vd, ukf.rms_vd, ukf.invalid, ekf.max_d, ekf.rms_d, ekf.max_vd, ekf.rms_vd, ekf.invalid
    );
    assert_eq!((ukf.invalid, ekf.invalid), (0, 0));
    assert!(ukf.rms_d <= 1.25 * ekf.rms_d + 0.01, "UKF2 rms D {} against EKF2 {}", ukf.rms_d, ekf.rms_d);
    assert!(ukf.rms_vd <= 1.25 * ekf.rms_vd + 0.01, "UKF2 rms vD {} against EKF2 {}", ukf.rms_vd, ekf.rms_vd);
}

fn until_gain_slice(b: &mut Bench<Ukf2>) {
    for _ in 0..SLICES {
        b.rest(Some(0.0));
        if b.e.work().slice == Some(SLICE_UPDATE_GAIN) {
            return;
        }
    }
    panic!("no gain slice in {SLICES} steps");
}

#[test]
fn ukf2_factorisation_failure_realigns_counts_and_never_outputs_unsound() {
    for armed in [false, true] {
        let mut b = Bench::new(Ukf2::new(&Tuning::DEFAULT));
        learn_on_the_ground(&mut b);
        b.e.set_armed(armed);
        until_gain_slice(&mut b);
        assert_eq!(b.e.stats().factorisation_failures, 0);
        b.e.force_indefinite_covariance();
        let failed = b.rest(Some(0.0));
        assert_eq!(b.e.work().slice, Some(0), "the next step factorises the forced covariance");
        assert_eq!(b.e.stats().factorisation_failures, 1);
        assert!(admissible(&failed), "{failed:?}");
        assert!(!failed.valid.tilt && !failed.valid.position_d && !failed.valid.velocity_d, "{:?}", failed.valid);
        assert!(!b.e.tilt_aligned());
        let (mut realigned, mut vertical_s, mut sigma_d) = (None, None, f32::INFINITY);
        for k in 1..steps(5.0) {
            let nav = b.rest(Some(0.0));
            assert!(admissible(&nav), "armed {armed} step {k}: {nav:?}");
            if nav.valid.tilt {
                realigned.get_or_insert(k);
                check_nav(&nav);
            }
            if nav.valid.position_d {
                vertical_s.get_or_insert(k as f32 * DT_S);
            }
            sigma_d = nav.sigma.map_or(f32::INFINITY, |s| s.position_d_m);
        }
        let st = *b.e.stats();
        println!("armed {armed}: factorisation failure, realigned {realigned:?} steps later, vertical valid again after {vertical_s:?} s, sigma D {sigma_d:.3} m at 5 s; {st:?}");
        assert_eq!(realigned, Some(1), "armed {armed}: realigned on the next step");
        assert!(b.e.vertical_initialised(), "armed {armed}: the vertical channel re-initialised from the baro");
        if armed {
            assert!(vertical_s.is_none() && sigma_d > D_VALID_SIGMA_M, "armed: the baro bias is not learned in flight, so D stays invalid");
        } else {
            assert!(vertical_s.is_some_and(|s| s < 1.0), "disarmed: vertical valid again at {vertical_s:?} s");
        }
        assert_eq!((st.factorisation_failures, st.recovered), (1, 0), "armed {armed}");
    }
}

const CYCLES_PER_FLOP: u32 = 3;
const CYCLES_PER_ROOT: u32 = 14;
const CYCLES_PER_CALL: u32 = 150;
const STEP_BUDGET_CYCLES: u32 = 22_000;
const STEP_TARGET_CYCLES: u32 = 10_600;

fn cycles(w: &Ukf2Work) -> u32 {
    CYCLES_PER_FLOP * w.flops + CYCLES_PER_ROOT * w.roots + CYCLES_PER_CALL * w.calls
}

fn spread_ok(worst_step: u32, whole_cycle: u32) -> bool {
    worst_step <= STEP_TARGET_CYCLES && 2 * worst_step * SLICES as u32 <= 3 * whole_cycle
}

#[test]
fn ukf2_no_step_does_more_than_one_slice_of_the_unscented_cycle() {
    let delay_s = Tuning::DEFAULT.nav_baro_delay_us as f32 * 1e-6;
    let mut b = Bench::new(Ukf2::new(&Tuning::DEFAULT));
    let mut log = vec![];
    for _ in 0..steps(GROUND_S) {
        b.rest(Some(0.0));
        log.push(b.e.work());
    }
    b.e.set_armed(true);
    for k in 0..steps(profile_s()) {
        let s = (k + 1) as f32 * DT_S;
        let (_, _, a) = truth_at(s);
        let (pb, _, _) = truth_at(s - delay_s);
        b.step(BIAS_RADS, level_force(a), Some(-pb));
        log.push(b.e.work());
    }
    assert!(log[..=SLICES].iter().all(|w| w.slice.is_none()), "no slice before the first window closes");
    let mut per_slice = [Ukf2Work::default(); SLICES];
    let mut nominal = Ukf2Work::default();
    let (mut worst_step, mut worst_cycle, mut cycle) = (0u32, 0u32, 0u32);
    for (k, w) in log.iter().enumerate().skip(SLICES + 1) {
        let expected = (k - SLICES - 1) % SLICES;
        assert_eq!(w.slice, Some(expected), "step {k}: one slice per step, in order");
        let c = cycles(w);
        worst_step = worst_step.max(c);
        let ps = &mut per_slice[expected];
        if c > cycles(ps) {
            *ps = *w;
        }
        cycle = if expected == 0 { c } else { cycle + c };
        if expected == SLICES - 1 {
            worst_cycle = worst_cycle.max(cycle);
        }
    }
    for w in &log[1..=SLICES] {
        if cycles(w) > cycles(&nominal) {
            nominal = *w;
        }
    }
    for (i, w) in per_slice.iter().enumerate() {
        println!("slice {i}: worst {} flops, {} roots, {} calls: {} cycles", w.flops, w.roots, w.calls, cycles(w));
    }
    println!(
        "a step with no slice: {} flops, {} roots, {} calls: {} cycles; worst step {worst_step} cycles ({:.1} us at 150 MHz), budget {STEP_BUDGET_CYCLES}; whole cycle {worst_cycle} cycles, even share {}",
        nominal.flops,
        nominal.roots,
        nominal.calls,
        cycles(&nominal),
        worst_step as f32 / 150.0,
        worst_cycle / SLICES as u32
    );
    assert!(worst_step <= STEP_BUDGET_CYCLES, "worst step {worst_step} cycles");
    assert!(worst_step <= 2 * worst_cycle / SLICES as u32, "a slice above twice the even share: {worst_step} of {worst_cycle}");
    assert!(worst_cycle > STEP_BUDGET_CYCLES, "the whole cycle fits one step: the decimation buys nothing");
    assert!(spread_ok(worst_step, worst_cycle), "worst step {worst_step} cycles above {STEP_TARGET_CYCLES} or above 1.5 times the even share of {worst_cycle}");
    let c: Vec<u32> = per_slice.iter().map(cycles).collect();
    let heaviest = (0..SLICES).max_by_key(|&i| c[i]).unwrap_or(0);
    let (a, b) = if heaviest + 1 < SLICES { (heaviest, heaviest + 1) } else { (heaviest - 1, heaviest) };
    let burst = c[a] + c[b] - cycles(&nominal);
    println!("burst variant: slices {a} and {b} in one step, {burst} cycles against target {STEP_TARGET_CYCLES} and 1.5 times the even share {}", 3 * worst_cycle / (2 * SLICES as u32));
    assert!(!spread_ok(burst, worst_cycle), "the spread check passes a burst of {burst} cycles: it proves nothing");
}
