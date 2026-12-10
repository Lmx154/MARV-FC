#![cfg(feature = "lab")]

use fw_core::calib::GRAVITY_MPS2;
use fw_flight::gnc::{Estimator, NavState, Sensors, Valid};
use fw_flight::imu::{ImuReading, ImuSample};
use fw_flight::lab::ekf1::BG_MAX_RADS;
use fw_flight::lab::{Contract, Ekf1};
use fw_flight::mahony::Mahony;
use fw_flight::tuning::Tuning;

const DT_US: u64 = 1_250;
const DT_S: f32 = 1.25e-3;
const BIAS_RADS: [f32; 3] = [0.005, -0.004, 0.003];
const GYRO_NOISE_RADS: f32 = 1.4e-3;
const ACCEL_NOISE_MPS2: f32 = 0.016;
const LEVEL: [f32; 3] = [0.0, 0.0, 1.0];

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

struct Bench<E: Estimator> {
    e: E,
    t_us: u64,
    noise: Noise,
}

impl<E: Estimator> Bench<E> {
    fn new(e: E) -> Self {
        Bench { e, t_us: 1_000_000, noise: Noise(0x9e37_79b9_7f4a_7c15) }
    }

    fn step(&mut self, gyro_rads: [f32; 3], accel_mps2: [f32; 3]) -> NavState {
        self.t_us += DT_US;
        let gyro_rads = self.noise.add(gyro_rads, GYRO_NOISE_RADS);
        let accel_mps2 = self.noise.add(accel_mps2, ACCEL_NOISE_MPS2);
        self.e.update(&Sensors {
            imu1: ImuSample {
                reading: ImuReading { gyro_rads, accel_mps2, temperature_c: 25.0 },
                t_us: self.t_us,
                seq: (self.t_us / DT_US) as u32,
            },
            imu2: None,
            baro: None,
            mag: None,
            gnss: None,
            external: None,
        })
    }
}

fn steps(seconds: f32) -> usize {
    (seconds / DT_S) as usize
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
    assert!(nav.rates_rads.iter().all(|v| v.is_finite()));
    assert_eq!(
        nav.valid,
        Valid { tilt: true, rates: true, ..Valid::NONE },
        "EKF1 claims tilt and rates only"
    );
    let s = nav.sigma.expect("EKF1 reports its tilt sigma");
    assert!(s.tilt_rad.is_finite() && s.tilt_rad >= 0.0);
    assert!(s.heading_rad.is_infinite() && s.position_d_m.is_infinite());
}

fn learn_on_the_ground<E: Estimator>(b: &mut Bench<E>, seconds: f32) {
    for _ in 0..steps(seconds) {
        b.step(BIAS_RADS, specific_force(LEVEL));
    }
    b.e.set_armed(true);
}

#[test]
fn ekf1_disarmed_holds_tilt_and_learns_the_static_gyro_bias_perpendicular_to_gravity() {
    for down in [LEVEL, tilted(20.0, -10.0), tilted(-35.0, 25.0)] {
        let mut b = Bench::new(Ekf1::new(&Tuning::DEFAULT));
        let (mut worst_deg, mut bias_5_s, mut bias_20_s) = (0.0f32, 0.0f32, 0.0f32);
        for k in 0..steps(30.0) {
            let nav = b.step(BIAS_RADS, specific_force(down));
            check_nav(&nav);
            worst_deg = worst_deg.max(tilt_err_deg(&nav, down));
            let e = bias_err_perp_rads(b.e.gyro_bias_rads(), down);
            if k >= steps(5.0) {
                bias_5_s = bias_5_s.max(e);
            }
            if k >= steps(20.0) {
                bias_20_s = bias_20_s.max(e);
            }
        }
        println!("down {down:?}: tilt error at most {worst_deg:.3} deg; gyro bias error perpendicular to gravity at most {bias_5_s:.6} rad/s after 5 s, {bias_20_s:.6} after 20 s");
        assert!(worst_deg < 0.5, "{down:?}: tilt error {worst_deg} deg");
        assert!(bias_5_s < 2e-4 && bias_20_s < 1e-4, "{down:?}: bias error {bias_5_s} {bias_20_s} rad/s");
        assert!(b.e.gyro_bias_rads().iter().all(|v| v.abs() <= BG_MAX_RADS));
    }
}

#[test]
fn ekf1_holds_the_gyro_bias_learned_on_the_ground_while_armed() {
    let mut b = Bench::new(Ekf1::new(&Tuning::DEFAULT));
    learn_on_the_ground(&mut b, 10.0);
    let learned = b.e.gyro_bias_rads();
    assert!(bias_err_perp_rads(learned, LEVEL) < 2e-4, "{learned:?}");
    let mut worst = 0.0f32;
    for k in 0..steps(30.0) {
        let nav = b.step(BIAS_RADS, specific_force(LEVEL));
        check_nav(&nav);
        worst = worst.max(tilt_err_deg(&nav, LEVEL));
        assert_eq!(b.e.gyro_bias_rads().map(f32::to_bits), learned.map(f32::to_bits), "step {k}: the bias moved while armed");
        let r = nav.rates_rads;
        assert!((0..3).all(|i| (r[i] - (BIAS_RADS[i] - learned[i])).abs() < 6e-3), "rates {r:?}");
    }
    println!("armed 30 s on the ground bias {learned:?}: tilt error at most {worst:.3} deg");
    assert!(worst < 0.5);
    b.e.set_armed(false);
    for _ in 0..steps(2.0) {
        b.step([0.0; 3], specific_force(LEVEL));
    }
    assert!(b.e.gyro_bias_rads().iter().zip(learned).any(|(a, l)| a.to_bits() != l.to_bits()), "disarmed again, the bias learns again");
}

#[test]
fn ekf1_converges_from_a_30_degree_initial_tilt_error() {
    for (armed, bias) in [(false, BIAS_RADS), (true, [0.0; 3])] {
        for wrong in [tilted(30.0, 0.0), tilted(0.0, -30.0), tilted(-21.47, 21.47)] {
            let mut b = Bench::new(Ekf1::new(&Tuning::DEFAULT));
            b.e.set_armed(armed);
            let first = b.step(bias, specific_force(wrong));
            assert!((tilt_err_deg(&first, LEVEL) - 30.0).abs() < 0.5, "aligned on the wrong force: {first:?}");
            let (mut last_over_1deg_s, mut err_30_s, mut bias_10_s, mut bias_30_s) = (0.0f32, 0.0f32, 0.0f32, 0.0f32);
            for k in 1..steps(30.0) {
                let nav = b.step(bias, specific_force(LEVEL));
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
                assert_eq!(b.e.gyro_bias_rads(), [0.0; 3], "armed from the start: no bias learned in flight");
            }
        }
    }
}

#[test]
fn ekf1_gate_holds_through_linear_acceleration_outside_one_g() {
    let mut b = Bench::new(Ekf1::new(&Tuning::DEFAULT));
    learn_on_the_ground(&mut b, 20.0);
    for (name, accel, tol_deg) in [
        ("0.5 g sideways", [0.5 * GRAVITY_MPS2, 0.0, -GRAVITY_MPS2], 0.5),
        ("0.5 g forward and 0.3 g up", [0.0, -0.5 * GRAVITY_MPS2, -1.3 * GRAVITY_MPS2], 0.5),
        ("2 g up", [0.0, 0.0, -2.0 * GRAVITY_MPS2], 0.1),
        ("free fall", [0.0; 3], 0.1),
    ] {
        let gated0 = b.e.stats().gated;
        let mut worst = 0.0f32;
        for _ in 0..steps(3.0) {
            let nav = b.step(BIAS_RADS, accel);
            check_nav(&nav);
            worst = worst.max(tilt_err_deg(&nav, LEVEL));
        }
        let gated = b.e.stats().gated - gated0;
        for _ in 0..steps(10.0) {
            let nav = b.step(BIAS_RADS, specific_force(LEVEL));
            worst = worst.max(tilt_err_deg(&nav, LEVEL));
        }
        let end = tilt_err_deg(&b.step(BIAS_RADS, specific_force(LEVEL)), LEVEL);
        println!("{name}: {gated} of {} steps gated, tilt error at most {worst:.3} deg, {end:.3} deg 10 s after", steps(3.0));
        assert!(gated as usize >= steps(3.0) - steps(0.1), "{name}: the gate let {gated} steps through");
        assert!(worst < tol_deg, "{name}: tilt error {worst} deg");
        assert!(end < 0.1, "{name}");
    }
}

#[test]
fn ekf1_rides_a_coordinated_turn_like_mahony_and_keeps_the_bias_learned_on_the_ground() {
    fn fly<E: Estimator>(e: E) -> (f32, f32) {
        let mut b = Bench::new(e);
        learn_on_the_ground(&mut b, 20.0);
        let rate = 20f32.to_radians() / 0.5;
        let (mut phi, mut worst, mut tail) = (0.0f32, 0.0f32, 0.0f32);
        for k in 0..steps(24.0) {
            let s = k as f32 * DT_S;
            let w = if s < 0.5 { rate } else if (3.5..4.0).contains(&s) { -rate } else { 0.0 };
            phi = if s >= 4.0 { 0.0 } else { phi + w * DT_S };
            let f = if s < 4.0 { [0.0, 0.0, -GRAVITY_MPS2 / phi.cos()] } else { specific_force(LEVEL) };
            let nav = b.step([BIAS_RADS[0] + w, BIAS_RADS[1], BIAS_RADS[2]], f);
            let e = tilt_err_deg(&nav, [0.0, phi.sin(), phi.cos()]);
            worst = worst.max(e);
            if s >= 22.0 {
                tail = tail.max(e);
            }
        }
        (worst, tail)
    }
    let (ekf_worst, ekf_tail) = fly(Contract::new(Ekf1::new(&Tuning::DEFAULT)));
    let (mahony_worst, mahony_tail) = fly(Mahony::new(&Tuning::DEFAULT));
    println!("20 deg coordinated turn for 3 s: worst tilt error EKF1 {ekf_worst:.2} deg, Mahony {mahony_worst:.2}; 18..20 s after it EKF1 {ekf_tail:.3}, Mahony {mahony_tail:.3}");
    assert!(ekf_worst < mahony_worst + 1.0);
    assert!(ekf_tail < 0.5 && ekf_tail < mahony_tail);
}
