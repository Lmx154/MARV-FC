#![cfg(feature = "lab")]

use fw_core::calib::GRAVITY_MPS2;
use fw_core::sample::{BaroReading, BaroSample};
use fw_flight::eskf::{Aiding, Eskf};
use fw_flight::gnc::{Estimator, NavSigma, NavState, Sensors, Valid};
use fw_flight::imu::{ImuReading, ImuSample};
use fw_flight::lab::{Contract, Ekf1, Ekf2, QUAT_NORM_TOL_FRAC, admissible};
use fw_flight::mahony::Mahony;
use fw_flight::tuning::Tuning;

const DT_US: u64 = 1_250;
const BARO_EVERY: u64 = 20;
const LEVEL_MPS2: [f32; 3] = [0.0, 0.0, -GRAVITY_MPS2];
const PA_SEA: f32 = 101_325.0;
const ACCEL_FULL_SCALE_MPS2: f32 = 32.0 * GRAVITY_MPS2;

#[derive(Clone, Copy)]
struct Input {
    t_us: u64,
    seq: u32,
    gyro_rads: [f32; 3],
    accel_mps2: [f32; 3],
    baro_pa: Option<f32>,
}

fn sensors(i: &Input) -> Sensors {
    Sensors {
        imu1: ImuSample {
            reading: ImuReading {
                gyro_rads: i.gyro_rads,
                accel_mps2: i.accel_mps2,
                temperature_c: 25.0,
            },
            t_us: i.t_us,
            seq: i.seq,
        },
        imu2: None,
        baro: i.baro_pa.map(|pressure_pa| BaroSample {
            reading: BaroReading {
                pressure_pa,
                temperature_c: 25.0,
            },
            t_us: i.t_us,
            seq: i.seq / BARO_EVERY as u32,
        }),
        mag: None,
        gnss: None,
        external: None,
    }
}

struct Feed {
    t_us: u64,
    seq: u32,
}

impl Feed {
    fn new() -> Self {
        Feed { t_us: 1_000_000, seq: 0 }
    }

    fn next(&mut self, gyro_rads: [f32; 3], accel_mps2: [f32; 3], baro_pa: f32) -> Input {
        self.t_us += DT_US;
        self.seq = self.seq.wrapping_add(1);
        Input {
            t_us: self.t_us,
            seq: self.seq,
            gyro_rads,
            accel_mps2,
            baro_pa: u64::from(self.seq).is_multiple_of(BARO_EVERY).then_some(baro_pa),
        }
    }

    fn clean(&mut self, n: usize) -> Vec<Input> {
        (0..n).map(|_| self.next([0.01, -0.02, 0.005], LEVEL_MPS2, PA_SEA)).collect()
    }
}

fn steps(seconds: f32) -> usize {
    (seconds * 1e6 / DT_US as f32) as usize
}

fn scenario(name: &str) -> Vec<Input> {
    let mut f = Feed::new();
    let mut v = f.clean(steps(2.0));
    let n = steps(0.5);
    match name {
        "nan baro" => v.extend((0..n).map(|_| f.next([0.0; 3], LEVEL_MPS2, f32::NAN))),
        "inf baro" => v.extend((0..n).map(|_| f.next([0.0; 3], LEVEL_MPS2, f32::INFINITY))),
        "saturated accel" => {
            let s = ACCEL_FULL_SCALE_MPS2;
            v.extend((0..n).map(|k| f.next([0.0; 3], if k % 2 == 0 { [s, s, -s] } else { [-s, -s, s] }, PA_SEA)));
        }
        "infinite accel" => v.extend((0..n).map(|_| f.next([0.0; 3], [f32::INFINITY, 0.0, f32::NEG_INFINITY], PA_SEA))),
        "nan accel" => v.extend((0..n).map(|_| f.next([0.0; 3], [f32::NAN; 3], PA_SEA))),
        "nan gyro" => v.extend((0..n).map(|_| f.next([f32::NAN, 0.0, 0.0], LEVEL_MPS2, PA_SEA))),
        "saturated gyro" => v.extend((0..n).map(|_| f.next([f32::MAX, -f32::MAX, f32::MAX], LEVEL_MPS2, PA_SEA))),
        "time jump forward" => {
            f.t_us += 10_000_000;
            v.extend(f.clean(n));
        }
        "time jump backward" => {
            f.t_us -= 1_500_000;
            v.extend(f.clean(n));
        }
        "imu dropout" => {
            f.t_us += 500_000;
            f.seq = f.seq.wrapping_add(400);
            v.extend(f.clean(n));
        }
        "imu stuck" => {
            let last = v[v.len() - 1];
            v.extend((0..n).map(|_| last));
        }
        "imu reads zero" => v.extend((0..n).map(|_| f.next([0.0; 3], [0.0; 3], PA_SEA))),
        other => panic!("no scenario {other}"),
    }
    v.extend(f.clean(steps(2.0)));
    v
}

const SCENARIOS: [&str; 12] = [
    "nan baro",
    "inf baro",
    "saturated accel",
    "infinite accel",
    "nan accel",
    "nan gyro",
    "saturated gyro",
    "time jump forward",
    "time jump backward",
    "imu dropout",
    "imu stuck",
    "imu reads zero",
];

fn any_valid(v: &Valid) -> bool {
    *v != Valid::NONE
}

fn norm_quat(q: &[f32; 4]) -> f32 {
    q.iter().map(|x| x * x).sum::<f32>().sqrt()
}

fn sound(nav: &NavState) -> bool {
    nav.attitude_quat
        .iter()
        .chain(&nav.rates_rads)
        .chain(&nav.velocity_mps)
        .chain(&nav.position_m)
        .all(|x| x.is_finite())
        && (norm_quat(&nav.attitude_quat) - 1.0).abs() <= QUAT_NORM_TOL_FRAC
}

fn bits(nav: &NavState) -> (u64, Vec<u32>, Valid, Option<Vec<u32>>) {
    let floats = nav
        .attitude_quat
        .iter()
        .chain(&nav.rates_rads)
        .chain(&nav.velocity_mps)
        .chain(&nav.position_m)
        .map(|x| x.to_bits())
        .collect();
    let sigma = nav.sigma.map(|s| {
        [s.tilt_rad, s.heading_rad, s.velocity_ne_mps, s.velocity_d_mps, s.position_ne_m, s.position_d_m]
            .iter()
            .map(|x| x.to_bits())
            .collect()
    });
    (nav.t_us, floats, nav.valid, sigma)
}

struct Outcome {
    raw_unsound_valid: usize,
    refused: u32,
    valid_steps: usize,
}

fn run<E: Estimator>(name: &str, raw: &mut E, wrapped: &mut Contract<E>) -> Outcome {
    let mut out = Outcome {
        raw_unsound_valid: 0,
        refused: 0,
        valid_steps: 0,
    };
    for (k, input) in scenario(name).iter().enumerate() {
        let s = sensors(input);
        let r = raw.update(&s);
        let w = wrapped.update(&s);
        if any_valid(&r.valid) && !sound(&r) {
            out.raw_unsound_valid += 1;
        }
        if any_valid(&w.valid) {
            out.valid_steps += 1;
            assert!(sound(&w), "{name}: step {k}: the contract passed an unsound NavState as valid: {w:?}");
        }
        if sound(&r) {
            assert_eq!(bits(&w), bits(&r), "{name}: step {k}: the contract altered a sound NavState");
        } else {
            assert_eq!(w.valid, Valid::NONE, "{name}: step {k}: {w:?}");
            assert_eq!(w.t_us, r.t_us);
        }
    }
    out.refused = wrapped.refused();
    out
}

fn eskf(aiding: Aiding) -> Eskf {
    match Eskf::with_aiding(&Tuning::DEFAULT, aiding) {
        Ok(e) => e,
        Err(e) => panic!("Eskf::with_aiding refused the default tuning: {e:?}"),
    }
}

#[test]
fn contract_never_passes_an_unsound_mahony_output_as_valid() {
    let mut refused = 0;
    for name in SCENARIOS {
        let mut raw = Mahony::new(&Tuning::DEFAULT);
        let mut wrapped = Contract::new(Mahony::new(&Tuning::DEFAULT));
        let o = run(name, &mut raw, &mut wrapped);
        refused += o.refused;
        assert!(o.refused as usize >= o.raw_unsound_valid, "{name}");
        assert!(o.valid_steps > 0, "{name}: Mahony never valid, the scenario tests nothing");
    }
    assert!(refused > 0, "no scenario made Mahony unsound: the poison test exercised no refusal");
}

#[test]
fn contract_never_passes_an_unsound_eskf_output_as_valid() {
    for aiding in [Aiding::Imu, Aiding::ImuBaro] {
        for name in SCENARIOS {
            let mut raw = Box::new(eskf(aiding));
            let mut inner = Box::new(eskf(aiding));
            let mut wrapped = Contract::new(&mut *inner);
            let o = run(name, &mut &mut *raw, &mut wrapped);
            assert!(o.refused as usize >= o.raw_unsound_valid, "{name} {aiding:?}");
            assert!(o.valid_steps > 0, "{name} {aiding:?}: ESKF never valid, the scenario tests nothing");
        }
    }
}

#[test]
fn contract_never_passes_an_unsound_ekf1_output_as_valid() {
    for name in SCENARIOS {
        let mut raw = Ekf1::new(&Tuning::DEFAULT);
        let mut wrapped = Contract::new(Ekf1::new(&Tuning::DEFAULT));
        let o = run(name, &mut raw, &mut wrapped);
        assert_eq!(o.raw_unsound_valid, 0, "{name}: EKF1 gave an unsound NavState as valid");
        assert!(o.refused as usize >= o.raw_unsound_valid, "{name}");
        assert!(o.valid_steps > 0, "{name}: EKF1 never valid, the scenario tests nothing");
        assert!(raw.tilt_aligned(), "{name}: EKF1 lost its tilt and did not realign on the clean tail");
    }
}

#[test]
fn contract_never_passes_an_unsound_ekf2_output_as_valid() {
    for name in SCENARIOS {
        let mut raw = Ekf2::new(&Tuning::DEFAULT);
        let mut wrapped = Contract::new(Ekf2::new(&Tuning::DEFAULT));
        let o = run(name, &mut raw, &mut wrapped);
        assert_eq!(o.raw_unsound_valid, 0, "{name}: EKF2 gave an unsound NavState as valid");
        assert!(o.refused as usize >= o.raw_unsound_valid, "{name}");
        assert!(o.valid_steps > 0, "{name}: EKF2 never valid, the scenario tests nothing");
        assert!(raw.tilt_aligned() && raw.vertical_initialised(), "{name}: EKF2 did not realign on the clean tail");
        let mut replay = Ekf2::new(&Tuning::DEFAULT);
        let last = scenario(name).iter().map(|i| replay.update(&sensors(i))).last();
        assert!(last.is_some_and(|n| n.valid.position_d && n.valid.velocity_d), "{name}: EKF2 vertical not valid after the clean tail: {last:?}");
    }
}

#[test]
fn contract_is_transparent_on_clean_input() {
    let input = Feed::new().clean(steps(5.0));
    let mut raw = Mahony::new(&Tuning::DEFAULT);
    let mut wrapped = Contract::new(Mahony::new(&Tuning::DEFAULT));
    let mut e_raw = Box::new(eskf(Aiding::ImuBaro));
    let mut e_inner = Box::new(eskf(Aiding::ImuBaro));
    let mut e_wrapped = Contract::new(&mut *e_inner);
    let (mut mahony_tilt, mut eskf_d) = (false, false);
    for i in &input {
        let s = sensors(i);
        let (r, w) = (raw.update(&s), wrapped.update(&s));
        assert_eq!(bits(&w), bits(&r));
        mahony_tilt |= w.valid.tilt;
        let (r, w) = (e_raw.update(&s), e_wrapped.update(&s));
        assert_eq!(bits(&w), bits(&r));
        eskf_d |= w.valid.position_d;
    }
    assert_eq!(wrapped.refused(), 0);
    assert_eq!(e_wrapped.refused(), 0);
    assert!(mahony_tilt && eskf_d, "clean input never made the estimators valid: tilt {mahony_tilt}, D {eskf_d}");
}

struct Scripted(NavState);

impl Estimator for Scripted {
    fn update(&mut self, _sensors: &Sensors) -> NavState {
        self.0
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

fn good() -> NavState {
    let h = core::f32::consts::FRAC_1_SQRT_2;
    NavState {
        t_us: 7,
        attitude_quat: [h, 0.0, 0.0, h],
        rates_rads: [0.1, -0.2, 0.3],
        velocity_mps: [1.0, 2.0, -0.5],
        position_m: [3.0, -4.0, -5.0],
        valid: all_valid(),
        sigma: Some(NavSigma {
            tilt_rad: 0.01,
            heading_rad: f32::INFINITY,
            velocity_ne_mps: 0.1,
            velocity_d_mps: 0.1,
            position_ne_m: 1.0,
            position_d_m: 0.5,
        }),
    }
}

fn through(nav: NavState) -> (NavState, u32) {
    let mut c = Contract::new(Scripted(nav));
    let out = c.update(&sensors(&Feed::new().next([0.0; 3], LEVEL_MPS2, PA_SEA)));
    (out, c.refused())
}

#[test]
fn contract_refuses_each_unsound_field_and_passes_the_rest() {
    let (out, refused) = through(good());
    assert!(admissible(&good()));
    assert_eq!(bits(&out), bits(&good()));
    assert_eq!(refused, 0);
    let tol = QUAT_NORM_TOL_FRAC;
    let mut cases: Vec<(&str, NavState)> = vec![];
    let mut push = |what, f: &dyn Fn(&mut NavState)| {
        let mut n = good();
        f(&mut n);
        cases.push((what, n));
    };
    push("quaternion norm 1 + 2 tol", &|n| n.attitude_quat = [1.0 + 2.0 * tol, 0.0, 0.0, 0.0]);
    push("quaternion norm 1 - 2 tol", &|n| n.attitude_quat = [1.0 - 2.0 * tol, 0.0, 0.0, 0.0]);
    push("quaternion zero", &|n| n.attitude_quat = [0.0; 4]);
    push("quaternion huge", &|n| n.attitude_quat = [f32::MAX, 0.0, 0.0, 0.0]);
    push("quaternion nan", &|n| n.attitude_quat[2] = f32::NAN);
    push("rate inf", &|n| n.rates_rads[1] = f32::INFINITY);
    push("velocity nan", &|n| n.velocity_mps[0] = f32::NAN);
    push("position -inf", &|n| n.position_m[2] = f32::NEG_INFINITY);
    push("sigma nan", &|n| n.sigma = n.sigma.map(|s| NavSigma { position_d_m: f32::NAN, ..s }));
    push("sigma negative", &|n| n.sigma = n.sigma.map(|s| NavSigma { tilt_rad: -0.1, ..s }));
    for (what, nav) in cases {
        assert!(!admissible(&nav), "{what}");
        let (out, refused) = through(nav);
        assert_eq!(out.valid, Valid::NONE, "{what}");
        assert_eq!(refused, 1, "{what}");
    }
    for (what, nav) in [
        ("quaternion norm 1 + tol/2", NavState { attitude_quat: [1.0 + tol / 2.0, 0.0, 0.0, 0.0], ..good() }),
        ("no sigma", NavState { sigma: None, ..good() }),
        ("nothing valid, all finite", NavState { valid: Valid::NONE, ..good() }),
    ] {
        let (out, refused) = through(nav);
        assert_eq!(bits(&out), bits(&nav), "{what}");
        assert_eq!(refused, 0, "{what}");
    }
}

#[test]
fn contract_never_passes_an_unsound_ukf2_output_as_valid() {
    use fw_flight::lab::Ukf2;
    for name in SCENARIOS {
        let mut raw = Ukf2::new(&Tuning::DEFAULT);
        let mut wrapped = Contract::new(Ukf2::new(&Tuning::DEFAULT));
        let o = run(name, &mut raw, &mut wrapped);
        assert_eq!(o.raw_unsound_valid, 0, "{name}: UKF2 gave an unsound NavState as valid");
        assert!(o.refused as usize >= o.raw_unsound_valid, "{name}");
        assert!(o.valid_steps > 0, "{name}: UKF2 never valid, the scenario tests nothing");
        assert!(raw.tilt_aligned() && raw.vertical_initialised(), "{name}: UKF2 did not realign on the clean tail");
        let mut replay = Ukf2::new(&Tuning::DEFAULT);
        let last = scenario(name).iter().map(|i| replay.update(&sensors(i))).last();
        assert!(last.is_some_and(|n| n.valid.position_d && n.valid.velocity_d), "{name}: UKF2 vertical not valid after the clean tail: {last:?}");
        println!("{name}: {} valid steps, {} refused, {:?}", o.valid_steps, o.refused, raw.stats());
    }
}
