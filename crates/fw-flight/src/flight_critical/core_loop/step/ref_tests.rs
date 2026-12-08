extern crate std;

use super::althold_tests::{ALTITUDE, DT_US, Fake, TestFlight, flight, input, nav_at, report};
use super::*;
use crate::gnc::MotorLevels;
use crate::hover_ref::{MAX_HI_N, MIN_LO_N, Settings, Source};
use crate::pid::CascadedPid;
use crate::tuning::Tuning;
use core::cell::Cell;
use std::string::String;
use std::vec::Vec;

fn leak<T>(v: T) -> &'static T {
    std::boxed::Box::leak(std::boxed::Box::new(v))
}

fn handshake() -> &'static Handshake {
    let h = leak(Handshake::new());
    h.set_permit(true);
    h
}

fn n(pct: f32) -> f32 {
    Settings::DEFAULT.ref_n * pct / 100.0
}

fn learning(pct: f32) -> Settings {
    Settings { ref_n: n(pct), source: Source::Seed, learn: true, min_n: MIN_LO_N, max_n: MAX_HI_N, ..Settings::DEFAULT }
}

const PHASES: [(u32, bool, f32, Switch3); 6] = [
    (3, false, 0.0, Switch3::Low),
    (2, true, 0.0, Switch3::Low),
    (2400, true, 0.6, Switch3::Low),
    (1600, true, 0.6, Switch3::Middle),
    (1600, true, 0.6, Switch3::High),
    (400, false, 0.0, Switch3::Low),
];

fn wavy(t: u64) -> NavState {
    let s = t as f32 * 1e-6;
    let mut nav = nav_at(-1.0 + 0.2 * libm::sinf(0.7 * s), ALTITUDE);
    nav.velocity_mps[2] = 0.14 * libm::cosf(0.7 * s);
    nav.rates_rads = [0.02 * libm::sinf(1.3 * s), 0.015 * libm::cosf(1.1 * s), 0.01 * libm::sinf(0.9 * s)];
    nav
}

fn trace(mut before: impl FnMut(&mut TestFlight<'static>, usize)) -> Vec<(String, Vec<u8>, String)> {
    let cell: &'static Cell<NavState> = leak(Cell::new(nav_at(0.0, ALTITUDE)));
    let mut f = flight(cell, handshake(), &Tuning::DEFAULT);
    let mut t = 1_000_000;
    let mut out = Vec::new();
    for (n, arm, thr, sw) in PHASES {
        for _ in 0..n {
            before(&mut f, out.len());
            t += DT_US;
            cell.set(wavy(t));
            let i = input(t, Some(report(t, arm, thr, sw)));
            let o = f.step(&i);
            let mut records = [0u8; 256];
            let len = encode_step(&o, &mut records);
            let extra = std::format!(
                "{:?} {:?} {:?} {} {}",
                f.hands_off_state(),
                f.batt_descent(),
                f.crash_would_fire(),
                f.hover_n.to_bits(),
                f.blind_trim_n.map_or(0, f32::to_bits)
            );
            out.push((std::format!("{o:?}"), records[..len].to_vec(), extra));
        }
    }
    out
}

#[test]
fn i3_the_card_reference_gives_the_old_step_bit_for_bit() {
    let plain = trace(|_, _| {});
    assert!(plain.iter().any(|(o, _, _)| o.contains("armed: true")));
    assert!(plain.last().is_some_and(|(o, _, _)| o.contains("armed: false")));
    let unset = trace(|f, n| {
        if n == 0 {
            assert!(f.set_hover_settings(Settings { ref_n: Settings::DEFAULT.ref_n, source: Source::Seed, ..Settings::DEFAULT }));
        }
    });
    assert_eq!(plain.len(), unset.len());
    for n in 0..plain.len() {
        assert_eq!(plain[n], unset[n], "step {n}: HOV_REF_PCT 0 changed the step");
    }
    let round_trip = trace(|f, n| match n {
        0 => assert!(f.set_hover_settings(learning(200.0))),
        1 => {
            assert_eq!(f.weight_ref_n(), Settings::DEFAULT.ref_n * 2.0);
            assert!(f.set_hover_settings(Settings { learn: false, ..Settings::DEFAULT }));
        }
        2 => assert_eq!(f.weight_ref_n().to_bits(), Settings::DEFAULT.ref_n.to_bits()),
        _ => {}
    });
    for n in 2..plain.len() {
        assert_eq!(plain[n], round_trip[n], "step {n}: 200 % then back to the card changed the step");
    }
}

#[test]
fn i3_card_seed_learning_flight_matches_until_the_first_adoption() {
    let plain = trace(|f, n| {
        if n == 0 {
            assert!(f.set_hover_settings(Settings { learn: false, ..Settings::DEFAULT }));
        }
    });
    let learn = trace(|f, n| {
        if n == 0 {
            assert!(f.set_hover_settings(Settings { learn: true, ..Settings::DEFAULT }));
        }
    });
    for n in 0..plain.len() {
        assert_eq!(plain[n], learn[n], "step {n}: learning changed the flight it learns from");
    }
}

struct Free;

impl Allocator for Free {
    fn allocate(&mut self, _demand: &ThrustTorque) -> Allocation {
        Allocation {
            levels: MotorLevels { level: [1200; LINES] },
            saturation: Saturation { roll: false, pitch: false, yaw: false, thrust_low: false, thrust_high: false },
        }
    }
}

const FULL: Valid = Valid { heading: true, velocity_ne: true, position_ne: true, ..ALTITUDE };

fn homogeneous_run(ref_pct: f32) -> Vec<StepOut> {
    let cell: &'static Cell<NavState> = leak(Cell::new(nav_at(0.0, FULL)));
    let tuning = Tuning::DEFAULT;
    let mut f = Flight::new(Fake(cell), CascadedPid::new(&tuning, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n), Free, &tuning, handshake(), crate::hover_ref::Settings::DEFAULT.ref_n);
    assert!(f.set_hover_settings(Settings { ref_n: n(ref_pct), learn: false, min_n: MIN_LO_N, max_n: MAX_HI_N, ..Settings::DEFAULT }));
    let mut t = 1_000_000;
    let mut outs = Vec::new();
    let phases: [(u32, bool, f32, Switch3); 5] = [
        (3, false, 0.0, Switch3::Low),
        (2, true, 0.0, Switch3::Low),
        (1600, true, 0.45, Switch3::Low),
        (1600, true, 0.5, Switch3::Middle),
        (1600, true, 0.5, Switch3::High),
    ];
    for (n, arm, thr, sw) in phases {
        for _ in 0..n {
            t += DT_US;
            cell.set(NavState { valid: FULL, ..wavy(t) });
            outs.push(f.step(&input(t, Some(report(t, arm, thr, sw)))));
        }
    }
    assert_eq!(f.weight_ref_n(), n(ref_pct));
    outs
}

#[test]
fn i4_reference_times_k_gives_thrust_times_k_and_the_same_torque() {
    let base = homogeneous_run(100.0);
    let armed = base.iter().filter(|o| o.armed && o.demand.is_ok()).count();
    assert!(armed > 4000, "{armed}");
    assert!(base.iter().any(|o| o.mode == Mode::Altitude) && base.iter().any(|o| o.mode == Mode::Position));
    for (k, pct) in [(0.5_f32, 50.0), (2.0, 200.0)] {
        let run = homogeneous_run(pct);
        for (n, (a, b)) in base.iter().zip(&run).enumerate() {
            assert_eq!((a.armed, a.mode, a.motors), (b.armed, b.mode, b.motors), "k {k} step {n}");
            match (a.demand, b.demand) {
                (Ok(x), Ok(y)) => {
                    assert_eq!(y.thrust_n.to_bits(), (k * x.thrust_n).to_bits(), "k {k} step {n}: thrust");
                    assert_eq!(y.torque_nm.map(f32::to_bits), x.torque_nm.map(f32::to_bits), "k {k} step {n}: torque");
                }
                (x, y) => assert_eq!(x.is_ok(), y.is_ok(), "k {k} step {n}"),
            }
            if let (Setpoint::Attitude { thrust_n: x, .. }, Setpoint::Attitude { thrust_n: y, .. }) = (a.setpoint, b.setpoint) {
                assert_eq!(y.to_bits(), (k * x).to_bits(), "k {k} step {n}: stick thrust");
            }
        }
    }
}

fn ground_or_air(climb_m: f32, seconds: f32, throttle: f32, settings: Settings) -> (TestFlight<'static>, u64, u64) {
    let cell: &'static Cell<NavState> = leak(Cell::new(nav_at(0.0, ALTITUDE)));
    let mut f = flight(cell, handshake(), &Tuning::DEFAULT);
    assert!(f.set_hover_settings(settings));
    let mut t = 1_000_000;
    let mut step = |f: &mut TestFlight<'static>, arm: bool, thr: f32, down_m: f32| {
        t += DT_US;
        cell.set(nav_at(down_m, ALTITUDE));
        let i = input(t, Some(report(t, arm, thr, Switch3::Low)));
        let o = f.step(&i);
        let gate = f.hover_gate;
        (o, gate)
    };
    for _ in 0..3 {
        step(&mut f, false, 0.0, 0.0);
    }
    for _ in 0..2 {
        step(&mut f, true, 0.0, 0.0);
    }
    let (mut gated, mut armed) = (0u64, 0u64);
    let n = (seconds * 1e6 / DT_US as f32) as u64;
    for _ in 0..n {
        let (o, gate) = step(&mut f, true, throttle, -climb_m);
        armed += u64::from(o.armed);
        gated += u64::from(gate);
        assert_eq!(f.weight_ref_n().to_bits(), settings.weight_ref_n().to_bits(), "I1: armed, the reference holds");
    }
    for _ in 0..3 {
        step(&mut f, false, 0.0, 0.0);
    }
    (f, gated, armed)
}

#[test]
fn i6_thirty_seconds_at_60_pct_on_the_ground_leave_the_reference() {
    let (mut f, gated, armed) = ground_or_air(0.0, 30.0, 0.6, learning(100.0));
    assert!(armed > 23_000, "{armed}");
    assert!(gated > 23_000, "the locked hover gate alone passes on the ground at 1.2 g: {gated} of {armed}");
    assert_eq!(f.take_hover_adoption(), None);
    assert_eq!(f.weight_ref_n().to_bits(), Settings::DEFAULT.ref_n.to_bits());
    assert_eq!(f.hover_settings(), learning(100.0));
}

#[test]
fn i6_adoption_needs_hov_lrn_s_of_gated_samples_hov_lrn_alt_m_above_arming() {
    let (mut f, _, _) = ground_or_air(1.9, 30.0, 0.6, learning(100.0));
    assert_eq!(f.take_hover_adoption(), None, "1.9 m is below HOV_LRN_ALT_M 2");
    let (mut f, _, _) = ground_or_air(3.0, 9.9, 0.6, learning(100.0));
    assert_eq!(f.take_hover_adoption(), None, "9.9 s is under HOV_LRN_S 10");
    let (mut f, _, _) = ground_or_air(3.0, 12.0, 0.6, Settings { learn: false, ..learning(100.0) });
    assert_eq!(f.take_hover_adoption(), None, "HOV_LEARN 0");
    let (mut f, gated, _) = ground_or_air(3.0, 12.0, 0.6, learning(100.0));
    assert!(gated > 9_000, "{gated}");
    let a = f.take_hover_adoption().expect("adopted");
    assert!((a.new_n / Settings::DEFAULT.ref_n - 1.2).abs() < 0.005, "Angle at 0.6 is 1.2 g of the reference: {a:?}");
    assert!((a.mean_height_m - 3.0).abs() < 1e-3 && a.accumulated_s >= 10.0, "{a:?}");
    let t = 9_000_000_000;
    f.step(&input(t, Some(report(t, false, 0.0, Switch3::Low))));
    assert_eq!(f.weight_ref_n().to_bits(), a.new_n.to_bits());
    assert_eq!((f.hover_settings().source, f.hover_settings().ref_n), (Source::Learned, a.new_n));
    assert_eq!(f.hover_n.to_bits(), a.new_n.to_bits(), "hover_n resets to the reference");
}

#[test]
fn i1_the_reference_in_force_never_changes_while_armed() {
    let cell: &'static Cell<NavState> = leak(Cell::new(nav_at(0.0, ALTITUDE)));
    let mut f = flight(cell, handshake(), &Tuning::DEFAULT);
    assert!(f.set_hover_settings(learning(120.0)));
    let mut t = 1_000_000;
    let mut step = |f: &mut TestFlight<'static>, arm: bool| {
        t += DT_US;
        let thr = if arm && f.gate.armed() { 0.5 } else { 0.0 };
        f.step(&input(t, Some(report(t, arm, thr, Switch3::Low))))
    };
    step(&mut f, false);
    let seed = n(120.0);
    assert_eq!(f.weight_ref_n(), seed);
    for _ in 0..3 {
        step(&mut f, true);
    }
    for (k, pct) in [150.0_f32, 60.0, 280.0, 120.0, 100.0].into_iter().enumerate() {
        assert!(f.set_hover_settings(Settings { pilot_thrust_max_g: 3.0, ..learning(pct) }));
        for _ in 0..200 {
            let o = step(&mut f, true);
            assert!(o.armed);
            assert_eq!(f.weight_ref_n(), seed, "request {k}");
            assert_eq!(f.shaper.weight_ref_n, seed, "request {k}");
            assert_eq!(f.shaper.pilot_thrust_max_g, Tuning::DEFAULT.pilot_thrust_max_g, "request {k}");
        }
    }
    let o = step(&mut f, false);
    assert!(!o.armed);
    assert_eq!(f.weight_ref_n(), seed, "the disarming step itself still runs on the old reference");
    step(&mut f, false);
    assert_eq!(f.weight_ref_n().to_bits(), Settings::DEFAULT.ref_n.to_bits(), "the last request, the card weight, applies disarmed");
    assert_eq!(f.shaper.pilot_thrust_max_g, 3.0);
}

#[test]
fn i2_bad_requests_are_refused_the_old_reference_kept_and_it_stays_in_bounds() {
    let cell: &'static Cell<NavState> = leak(Cell::new(nav_at(0.0, ALTITUDE)));
    let mut f = flight(cell, handshake(), &Tuning::DEFAULT);
    let good = Settings { min_n: n(60.0), max_n: n(200.0), ..learning(140.0) };
    assert!(f.set_hover_settings(good));
    let mut t = 1_000_000;
    t += DT_US;
    f.step(&input(t, Some(report(t, false, 0.0, Switch3::Low))));
    let bad = [
        Settings { ref_n: f32::NAN, ..good },
        Settings { ref_n: n(59.0), ..good },
        Settings { ref_n: n(201.0), ..good },
        Settings { min_n: n(101.0), ..good },
        Settings { max_n: n(99.0), ..good },
        Settings { min_n: n(150.0), max_n: n(120.0), ..good },
        Settings { pilot_thrust_max_g: f32::INFINITY, ..good },
        Settings { pilot_thrust_max_g: 1.0, ..good },
        Settings { learn_s: 1.0, ..good },
    ];
    for s in bad {
        assert!(!f.set_hover_settings(s), "{s:?}");
        t += DT_US;
        f.step(&input(t, Some(report(t, false, 0.0, Switch3::Low))));
        assert_eq!(f.weight_ref_n(), n(140.0), "{s:?}");
        assert_eq!(f.hover_settings(), good);
    }
    for pct in [60.0_f32, 200.0, 100.0, 61.5] {
        let s = Settings { ref_n: n(pct), ..good };
        assert!(f.set_hover_settings(s));
        t += DT_US;
        f.step(&input(t, Some(report(t, false, 0.0, Switch3::Low))));
        let w = f.weight_ref_n();
        assert!(w.is_finite() && w >= 0.6 * Settings::DEFAULT.ref_n * 0.999_999 && w <= 2.0 * Settings::DEFAULT.ref_n * 1.000_001, "{pct}: {w}");
    }
}

#[test]
fn the_step_band_of_the_adoption_is_the_tested_gain_band() {
    assert_eq!(hover_ref::STEP_MIN_RATIO, HOVER_MIN_G);
    assert_eq!(hover_ref::STEP_MAX_RATIO, HOVER_MAX_G);
}

#[test]
fn the_default_reference_is_the_old_card_weight_bit_for_bit() {
    assert_eq!(Settings::DEFAULT.ref_n.to_bits(), (crate::RIG_MASS_KG * GRAVITY_MPS2).to_bits());
    assert_eq!(Settings::DEFAULT.ref_n / GRAVITY_MPS2, crate::RIG_MASS_KG);
}
