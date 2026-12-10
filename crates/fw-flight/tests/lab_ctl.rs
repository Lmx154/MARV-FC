#![cfg(feature = "lab")]

use fw_core::calib::GRAVITY_MPS2;
use fw_flight::gnc::{Controller, NavState, RateLog, Refused, Saturation, Setpoint, ThrustTorque, Valid};
use fw_flight::hover_ref::Settings;
use fw_flight::lab::ctl::{
    CtlContract, LawInput, ROTOR_THRUST_MAX_N, TORQUE_ENVELOPE_NM, Target, TorqueLaw, admissible_torque, wind_any,
};
use fw_flight::lab::lqr::Lqr;
use fw_flight::pid::CascadedPid;
use fw_flight::tuning::{Gains, Tuning};
use marv_card::{K_M, MIX, ROTORS};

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

fn contract<L: TorqueLaw>(law: L) -> CtlContract<L> {
    CtlContract::new(&Tuning::DEFAULT, FS_HZ, weight_n(), law)
}

const NO_LIMIT: Saturation = Saturation {
    roll: false,
    pitch: false,
    yaw: false,
    thrust_low: false,
    thrust_high: false,
};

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

#[derive(Clone, Copy, Debug)]
enum Action {
    None,
    Gains,
    ThrustRef,
    SpeedLimit,
    RotorHz,
    Reset,
}

#[derive(Clone, Copy, Debug)]
struct Step {
    nav: NavState,
    sp: Setpoint,
    limited: Saturation,
    action: Action,
}

fn script() -> Vec<Step> {
    let mut r = Rng(0x1234_5678);
    let mut t_us = 1_000_000u64;
    let mut out = Vec::new();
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
        let action = match k {
            600 => Action::Gains,
            1_100 => Action::ThrustRef,
            1_700 => Action::SpeedLimit,
            2_100 => Action::RotorHz,
            1_400 | 3_000 => Action::Reset,
            _ => Action::None,
        };
        out.push(Step {
            nav,
            sp,
            limited,
            action,
        });
    }
    out
}

fn act<C: Controller>(c: &mut C, a: Action) {
    match a {
        Action::None => {}
        Action::Gains => c.set_gains(&Gains::MIN),
        Action::ThrustRef => c.set_thrust_ref(10.5, 2.2),
        Action::SpeedLimit => c.set_speed_limit_xy(1.5),
        Action::RotorHz => c.set_rotor_hz([Some(180.0), Some(185.0), None, Some(190.0)], true),
        Action::Reset => c.reset(),
    }
}

fn thrust_bits(d: &Result<ThrustTorque, Refused>) -> Option<u32> {
    d.as_ref().ok().map(|t| t.thrust_n.to_bits())
}

fn demand_bits(d: &Result<ThrustTorque, Refused>) -> Option<[u32; 4]> {
    d.as_ref().ok().map(|t| {
        let [x, y, z] = t.torque_nm;
        [t.thrust_n.to_bits(), x.to_bits(), y.to_bits(), z.to_bits()]
    })
}

fn bits3(v: [f32; 3]) -> [u32; 3] {
    v.map(f32::to_bits)
}

fn same_frame(a: &RateLog, b: &RateLog) -> bool {
    bits3(a.target_rads) == bits3(b.target_rads)
        && bits3(a.rate_rads) == bits3(b.rate_rads)
        && a.f1_hz.map(f32::to_bits) == b.f1_hz.map(f32::to_bits)
        && a.on == b.on
}

struct Identity;

impl TorqueLaw for Identity {
    fn torque_nm(&mut self, input: &LawInput) -> [f32; 3] {
        input.pid_torque_nm
    }

    fn reset(&mut self) {}
}

#[test]
fn ic1_thrust_and_refusals_are_the_pids_bit_for_bit_with_the_lqr_inside() {
    let mut bare = pid();
    let mut c = contract(Lqr::new());
    let (mut refused, mut differ, mut ground, mut air) = (0, 0, 0, 0);
    let mut ground_thrust_n = ground_n();
    for (k, s) in script().iter().enumerate() {
        act(&mut bare, s.action);
        act(&mut c, s.action);
        if let Action::ThrustRef = s.action {
            ground_thrust_n = Tuning::DEFAULT.ground_thrust_g * (10.5 / GRAVITY_MPS2) * GRAVITY_MPS2;
        }
        let p = bare.update(&s.nav, &s.sp, &s.limited);
        let d = c.update(&s.nav, &s.sp, &s.limited);
        assert_eq!(d.is_err(), p.is_err(), "step {k}");
        assert_eq!(thrust_bits(&d), thrust_bits(&p), "step {k}");
        assert!(same_frame(&c.rate_log(), &bare.rate_log()), "step {k}");
        assert_eq!(c.attitude_setpoint_quat().map(f32::to_bits), bare.attitude_setpoint_quat().map(f32::to_bits), "step {k}");
        match (&d, &p) {
            (Ok(d), Ok(p)) => {
                assert!(admissible_torque(&d.torque_nm), "step {k}: {d:?}");
                assert_eq!(bits3(c.rate_log().p_nm), bits3(d.torque_nm), "step {k}");
                assert_eq!(c.rate_log().i_nm, [0.0; 3]);
                assert_eq!(c.rate_log().d_nm, [0.0; 3]);
                differ += usize::from(bits3(d.torque_nm) != bits3(p.torque_nm));
                if p.thrust_n < ground_thrust_n {
                    ground += 1;
                } else {
                    air += 1;
                }
            }
            _ => refused += 1,
        }
    }
    assert_eq!(c.fallbacks(), 0, "the LQR never left the envelope here, so every Ok step was the LQR's torque");
    assert!(refused > 50 && differ > 3_000 && ground > 100 && air > 1_000, "refused {refused} differ {differ} ground {ground} air {air}");
}

#[test]
fn ic1_an_identity_law_reproduces_every_step_output_of_the_pid_bit_for_bit() {
    let mut bare = pid();
    let mut c = contract(Identity);
    let mut ok = 0;
    for (k, s) in script().iter().enumerate() {
        act(&mut bare, s.action);
        act(&mut c, s.action);
        let p = bare.update(&s.nav, &s.sp, &s.limited);
        let d = c.update(&s.nav, &s.sp, &s.limited);
        assert_eq!(demand_bits(&d), demand_bits(&p), "step {k}");
        assert_eq!(d.is_err(), p.is_err(), "step {k}");
        assert_eq!(c.attitude_setpoint_quat().map(f32::to_bits), bare.attitude_setpoint_quat().map(f32::to_bits), "step {k}");
        let (cl, pl) = (c.rate_log(), bare.rate_log());
        assert!(same_frame(&cl, &pl), "step {k}");
        if let Ok(p) = p {
            ok += 1;
            assert_eq!(bits3(cl.p_nm), bits3(p.torque_nm), "step {k}");
            assert_eq!((cl.i_nm, cl.d_nm), ([0.0; 3], [0.0; 3]), "step {k}");
        }
    }
    assert_eq!(c.fallbacks(), 0);
    assert!(ok > 3_000, "{ok}");
}

#[derive(Default)]
struct Recorder {
    inputs: Vec<(Target, [u32; 3], u32, bool, Saturation)>,
    resets: u32,
    speeds: Vec<f32>,
    gains: Vec<Gains>,
    refs: Vec<(f32, f32)>,
    rotors: Vec<([Option<f32>; 4], bool)>,
}

impl TorqueLaw for Recorder {
    fn torque_nm(&mut self, input: &LawInput) -> [f32; 3] {
        self.inputs.push((
            input.target,
            bits3(input.rates_rads),
            input.dt_s.to_bits(),
            input.below_ground,
            input.limited,
        ));
        [0.0; 3]
    }

    fn reset(&mut self) {
        self.resets += 1;
    }

    fn set_speed_limit_xy(&mut self, speed_mps: f32) {
        self.speeds.push(speed_mps);
    }

    fn set_gains(&mut self, gains: &Gains) {
        self.gains.push(*gains);
    }

    fn set_thrust_ref(&mut self, weight_ref_n: f32, pilot_thrust_max_g: f32) {
        self.refs.push((weight_ref_n, pilot_thrust_max_g));
    }

    fn set_rotor_hz(&mut self, f1_hz: [Option<f32>; 4], on: bool) {
        self.rotors.push((f1_hz, on));
    }
}

#[test]
fn the_law_gets_the_target_of_each_setpoint_the_pids_rates_dt_ground_and_every_setter() {
    let mut bare = pid();
    let mut c = contract(Recorder::default());
    let mut want = Vec::new();
    let mut t_prev: Option<u64> = None;
    let mut ground = ground_n();
    for s in script() {
        act(&mut bare, s.action);
        act(&mut c, s.action);
        if let Action::Reset = s.action {
            t_prev = None;
        }
        if let Action::ThrustRef = s.action {
            ground = Tuning::DEFAULT.ground_thrust_g * (10.5 / GRAVITY_MPS2) * GRAVITY_MPS2;
        }
        let Ok(p) = bare.update(&s.nav, &s.sp, &s.limited) else {
            assert!(c.update(&s.nav, &s.sp, &s.limited).is_err());
            continue;
        };
        c.update(&s.nav, &s.sp, &s.limited).ok();
        let dt_s = t_prev.map_or(0.0, |prev| s.nav.t_us.saturating_sub(prev).min(5_000) as f32 * 1e-6);
        t_prev = Some(s.nav.t_us);
        let [w, x, y, z] = s.nav.attitude_quat;
        let down = [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), w * w - x * x - y * y + z * z];
        let target = match s.sp {
            Setpoint::Rates { .. } => Target::Rates {
                rates_rads: bare.rate_log().target_rads,
            },
            Setpoint::Attitude {
                attitude_quat,
                heading_rate_rads,
                ..
            }
            | Setpoint::Altitude {
                attitude_quat,
                heading_rate_rads,
                ..
            } => Target::Attitude {
                attitude_quat,
                rates_ff_rads: down.map(|d| heading_rate_rads * d),
            },
            Setpoint::Position {
                heading_rate_rads, ..
            } => Target::Attitude {
                attitude_quat: bare.attitude_setpoint_quat(),
                rates_ff_rads: down.map(|d| heading_rate_rads * d),
            },
            Setpoint::Waypoint { .. } => unreachable!("the PID refuses a waypoint"),
        };
        want.push((target, bits3(bare.rate_log().rate_rads), dt_s.to_bits(), p.thrust_n < ground, s.limited));
    }
    let law = c.law();
    assert_eq!(law.inputs.len(), want.len());
    for (k, (got, w)) in law.inputs.iter().zip(&want).enumerate() {
        assert_eq!(got, w, "call {k}");
    }
    assert!(want.iter().any(|w| matches!(w.0, Target::Rates { .. })));
    assert!(want.iter().filter(|w| w.3).count() > 100 && want.iter().filter(|w| !w.3).count() > 1_000);
    assert_eq!(law.resets, 2);
    assert_eq!(law.speeds, vec![1.5]);
    assert_eq!(law.gains, vec![Gains::MIN]);
    assert_eq!(law.refs, vec![(10.5, 2.2)]);
    assert_eq!(law.rotors, vec![([Some(180.0), Some(185.0), None, Some(190.0)], true)]);
}

struct Poison {
    good_nm: [f32; 3],
    bad_nm: [f32; 3],
    bad_at: Option<usize>,
    calls: usize,
}

impl TorqueLaw for Poison {
    fn torque_nm(&mut self, _input: &LawInput) -> [f32; 3] {
        self.calls += 1;
        if Some(self.calls) == self.bad_at { self.bad_nm } else { self.good_nm }
    }

    fn reset(&mut self) {
        self.calls = 0;
    }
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

fn hover_sp() -> Setpoint {
    Setpoint::Attitude {
        attitude_quat: [1.0, 0.0, 0.0, 0.0],
        heading_rate_rads: 0.2,
        thrust_n: weight_n(),
    }
}

fn above(v: f32) -> f32 {
    f32::from_bits(v.to_bits() + 1)
}

#[test]
fn ic2_a_poisoned_torque_gives_the_pid_torque_never_err_latched_until_reset_and_counted() {
    let [ex, ey, ez] = TORQUE_ENVELOPE_NM;
    let good = [0.01, -0.02, 0.003];
    let cases: [(&str, [f32; 3]); 9] = [
        ("nan roll", [f32::NAN, 0.0, 0.0]),
        ("+inf pitch", [0.0, f32::INFINITY, 0.0]),
        ("-inf yaw", [0.0, 0.0, f32::NEG_INFINITY]),
        ("roll one ulp above the envelope", [above(ex), 0.0, 0.0]),
        ("pitch one ulp below minus the envelope", [0.0, -above(ey), 0.0]),
        ("yaw one ulp above the envelope", [0.0, 0.0, above(ez)]),
        ("huge", [1e30, 0.0, 0.0]),
        ("max", [0.0, f32::MAX, 0.0]),
        ("negative nan", [0.0, 0.0, -f32::NAN]),
    ];
    for (what, bad) in cases {
        let mut bare = pid();
        let mut c = contract(Poison {
            good_nm: good,
            bad_nm: bad,
            bad_at: Some(40),
            calls: 0,
        });
        let mut t = 1_000_000;
        let mut step = |c: &mut CtlContract<Poison>, bare: &mut CascadedPid| {
            t += PERIOD_US;
            let (nav, sp) = (hover_nav(t), hover_sp());
            (c.update(&nav, &sp, &NO_LIMIT), bare.update(&nav, &sp, &NO_LIMIT))
        };
        for round in 1..=2u32 {
            for k in 1..=120usize {
                let (d, p) = step(&mut c, &mut bare);
                let (d, p) = (d.unwrap_or_else(|_| panic!("{what}: step {k}: Err")), p.unwrap());
                assert_eq!(d.thrust_n.to_bits(), p.thrust_n.to_bits());
                if k < 40 {
                    assert_eq!(bits3(d.torque_nm), bits3(good), "{what}: step {k}");
                    assert!(!c.fallen_back());
                    assert_eq!(c.fallbacks(), round - 1);
                } else {
                    assert_eq!(bits3(d.torque_nm), bits3(p.torque_nm), "{what}: step {k}: not the PID torque");
                    assert!(c.fallen_back(), "{what}: step {k}");
                    assert_eq!(c.fallbacks(), round, "{what}: step {k}");
                    assert_eq!(c.law().calls, 40, "{what}: step {k}: the law ran while latched");
                    let (cl, pl) = (c.rate_log(), bare.rate_log());
                    assert_eq!((bits3(cl.p_nm), bits3(cl.i_nm), bits3(cl.d_nm)), (bits3(pl.p_nm), bits3(pl.i_nm), bits3(pl.d_nm)));
                }
            }
            c.reset();
            bare.reset();
            assert!(!c.fallen_back());
            assert_eq!(c.fallbacks(), round);
        }
    }
}

#[test]
fn ic2_the_envelope_itself_is_admitted() {
    let [ex, ey, ez] = TORQUE_ENVELOPE_NM;
    for edge in [[ex, -ey, ez], [-ex, ey, -ez], [0.0, 0.0, 0.0], [-0.0, 0.0, -0.0]] {
        assert!(admissible_torque(&edge));
        let mut c = contract(Poison {
            good_nm: edge,
            bad_nm: edge,
            bad_at: None,
            calls: 0,
        });
        for k in 0..10u64 {
            let d = c.update(&hover_nav(1_000_000 + k * PERIOD_US), &hover_sp(), &NO_LIMIT).unwrap();
            assert_eq!(bits3(d.torque_nm), bits3(edge));
        }
        assert_eq!(c.fallbacks(), 0);
    }
}

#[test]
fn the_envelope_is_the_largest_single_axis_torque_the_card_rotors_can_make() {
    let t_max = ROTOR_THRUST_MAX_N;
    assert!((t_max - 4.04e-6 * 2506.4 * 2506.4).abs() < 1e-3 * t_max);
    for (j, env) in TORQUE_ENVELOPE_NM.iter().enumerate() {
        let mut demand = [2.0 * t_max, 0.0, 0.0, 0.0];
        demand[j + 1] = *env;
        let rotor: Vec<f32> = MIX.iter().map(|row| row.iter().zip(demand).map(|(m, d)| m * d).sum()).collect();
        let tol = 1e-4 * t_max;
        assert!(rotor.iter().all(|t| -tol <= *t && *t <= t_max + tol), "axis {j}: {rotor:?}");
        let tight = rotor.iter().any(|t| t.abs() <= tol || (t - t_max).abs() <= tol);
        assert!(tight, "axis {j}: no rotor at a bound, the envelope is not the largest: {rotor:?}");
        demand[j + 1] = env * 1.001;
        let rotor: Vec<f32> = MIX.iter().map(|row| row.iter().zip(demand).map(|(m, d)| m * d).sum()).collect();
        assert!(rotor.iter().any(|t| *t < 0.0 || *t > t_max), "axis {j}: 0.1 % more still fits: {rotor:?}");
    }
    let mean = |f: fn(&[f32; 3]) -> f32| ROTORS.iter().map(|r| f(&r.position_m).abs()).sum::<f32>() / 4.0;
    let [ex, ey, ez] = TORQUE_ENVELOPE_NM;
    let near = |a: f32, b: f32| (a - b).abs() <= 0.01 * b;
    assert!(near(ex, 2.0 * t_max * mean(|p| p[1])), "{ex}");
    assert!(near(ey, 2.0 * t_max * mean(|p| p[0])), "{ey}");
    assert!(near(ez, 2.0 * K_M * t_max), "{ez}");
}

#[test]
fn wind_holds_on_a_limited_axis_only_when_it_grows_and_is_zero_below_ground() {
    assert_eq!(wind_any(0.5, 0.6, false, false), 0.6);
    assert_eq!(wind_any(0.5, 0.6, true, false), 0.5);
    assert_eq!(wind_any(-0.5, -0.6, true, false), -0.5);
    assert_eq!(wind_any(0.5, 0.4, true, false), 0.4);
    assert_eq!(wind_any(-0.5, -0.4, true, false), -0.4);
    assert_eq!(wind_any(0.5, -0.6, true, false), 0.5);
    assert_eq!(wind_any(0.5, 0.6, false, true), 0.0);
    assert_eq!(wind_any(0.5, 0.4, true, true), 0.0);
}

fn rates_sp(rates_rads: [f32; 3], thrust_n: f32) -> Setpoint {
    Setpoint::Rates { rates_rads, thrust_n }
}

fn level_nav(t_us: u64) -> NavState {
    NavState {
        attitude_quat: [1.0, 0.0, 0.0, 0.0],
        rates_rads: [0.0; 3],
        ..hover_nav(t_us)
    }
}

#[test]
fn ic3_a_limited_axis_freezes_the_lqr_lag_state_in_the_growing_direction_only() {
    let mut c = contract(Lqr::new());
    let sp = rates_sp([4.0, -3.0, 1.0], weight_n());
    let roll_limited = Saturation { roll: true, ..NO_LIMIT };
    let mut t = 1_000_000;
    for _ in 0..5 {
        t += PERIOD_US;
        c.update(&level_nav(t), &sp, &NO_LIMIT).unwrap();
    }
    let before = c.law().lag_state_nm();
    assert!(before[0] > 0.0 && before[1] < 0.0 && before[2] > 0.0, "{before:?}");
    let mut prev = before;
    for k in 0..200 {
        t += PERIOD_US;
        let d = c.update(&level_nav(t), &sp, &roll_limited).unwrap();
        let now = c.law().lag_state_nm();
        assert!(now[0].abs() <= prev[0].abs(), "step {k}: the limited roll state grew: {prev:?} -> {now:?}");
        assert!(now[1].abs() >= prev[1].abs() && now[2].abs() >= prev[2].abs(), "step {k}: {prev:?} -> {now:?}");
        assert!(admissible_torque(&d.torque_nm));
        prev = now;
    }
    assert_eq!(prev[0].to_bits(), before[0].to_bits());
    assert!(prev[1].abs() > 1.5 * before[1].abs() && prev[2].abs() > 1.5 * before[2].abs(), "{before:?} -> {prev:?}");
    let calm = rates_sp([0.0; 3], weight_n());
    t += PERIOD_US;
    c.update(&level_nav(t), &calm, &roll_limited).unwrap();
    let shrunk = c.law().lag_state_nm();
    t += PERIOD_US;
    c.update(&level_nav(t), &calm, &roll_limited).unwrap();
    assert!(c.law().lag_state_nm()[0].abs() < shrunk[0].abs(), "a limited state must still shrink");
}

#[test]
fn ic3_below_ground_thrust_the_lqr_state_is_zero_and_its_torque_still_acts() {
    let mut c = contract(Lqr::new());
    let below = ground_n() * 0.99;
    let mut t = 1_000_000;
    for k in 0..300 {
        t += PERIOD_US;
        let d = c.update(&level_nav(t), &rates_sp([2.0, -2.0, 1.0], below), &NO_LIMIT).unwrap();
        assert_eq!(c.law().lag_state_nm(), [0.0; 3], "step {k}");
        assert!(d.torque_nm[0] > 0.0 && d.torque_nm[1] < 0.0 && d.torque_nm[2] > 0.0, "step {k}");
        assert!(d.thrust_n < ground_n());
    }
    t += PERIOD_US;
    c.update(&level_nav(t), &rates_sp([2.0, -2.0, 1.0], ground_n()), &NO_LIMIT).unwrap();
    t += PERIOD_US;
    c.update(&level_nav(t), &rates_sp([2.0, -2.0, 1.0], ground_n()), &NO_LIMIT).unwrap();
    assert!(c.law().lag_state_nm()[0] > 0.0, "at ground thrust the state runs again");
}

#[test]
fn ic3_the_lqr_torque_stays_finite_and_inside_the_envelope_for_any_sound_input() {
    let mut c = contract(Lqr::new());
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
        assert!(c.law().lag_state_nm().iter().zip(TORQUE_ENVELOPE_NM).all(|(l, e)| l.abs() <= e));
    }
    assert_eq!(c.fallbacks(), 0);
}
