extern crate std;

use super::althold_tests::{ALTITUDE, ANGLE, DT_US, TestFlight, flight, input, nav_at};
use super::*;
use crate::pid::CascadedPid;
use crate::tuning::{ATC_GAIN_COUNT, GAIN_COUNT, GAIN_NAMES, Gains, Tuning};
use core::cell::Cell;
use fw_core::rc::{RcSample, Sticks};
use std::string::String;
use std::vec::Vec;

const STEPS: usize = 1_450;
const DISARM_AT: usize = 700;
const REARM_AT: usize = 720;

fn arm_switch(k: usize) -> bool {
    (3..DISARM_AT).contains(&k) || (REARM_AT..1_400).contains(&k)
}

type Record = (String, Vec<u8>, Gains);

const POSITION: Valid = Valid { heading: true, velocity_ne: true, position_ne: true, ..ALTITUDE };

fn script(hook: impl FnMut(usize, &mut TestFlight)) -> Vec<Record> {
    script_in(Switch3::Low, ANGLE, hook)
}

fn script_in(switch6: Switch3, valid: Valid, mut hook: impl FnMut(usize, &mut TestFlight)) -> Vec<Record> {
    let moving = valid.velocity_d;
    let holding = valid.position_ne;
    let h: &'static Handshake = std::boxed::Box::leak(std::boxed::Box::new(Handshake::new()));
    h.set_permit(true);
    let tuning = Tuning::DEFAULT;
    let cell = Cell::new(nav_at(0.0, valid));
    let mut f = flight(&cell, h, &tuning);
    f.airborne_forced = moving;
    let mut t = 1_000_000;
    let mut seed = 5u32;
    let mut out = Vec::new();
    for k in 0..STEPS {
        hook(k, &mut f);
        t += DT_US;
        let mut noise = || {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (seed >> 8) as f32 / (1u32 << 24) as f32 - 0.5
        };
        let x = k as f32 * 0.02;
        let mut n = nav_at(0.0, valid);
        if moving {
            n.position_m = [2.0 * libm::sinf(x), 1.5 * libm::cosf(1.3 * x), -2.0 + 0.3 * libm::sinf(0.7 * x)];
            n.velocity_mps = [1.0 * libm::cosf(x), 1.0 * libm::sinf(1.3 * x), 0.8 + 0.2 * libm::cosf(0.7 * x)];
        }
        n.rates_rads = [
            0.5 * libm::sinf(2.0 * x) + 0.1 * noise(),
            0.3 * libm::cosf(3.0 * x) + 0.1 * noise(),
            0.2 * libm::sinf(x) + 0.05 * noise(),
        ];
        cell.set(n);
        let rc = RcSample {
            sticks: Sticks {
                roll_norm: if holding { 0.0 } else { 0.4 * libm::sinf(x) },
                pitch_norm: if holding { 0.0 } else { 0.1 },
                throttle_norm: if f.gate.armed() { 0.5 } else { 0.0 },
                yaw_norm: 0.2 * libm::cosf(0.7 * x),
            },
            arm: arm_switch(k),
            switch6,
            source: fw_core::rc::RcSource::Crsf,
            mission: false,
            excite: false,
            t_us: t,
        };
        let o = f.step(&input(t, Some(rc)));
        let mut records = [0u8; 256];
        let len = encode_step(&o, &mut records);
        out.push((std::format!("{o:?}"), records[..len].to_vec(), f.gains_in_force()));
    }
    out
}

fn same_outputs(a: &[Record], b: &[Record], range: core::ops::Range<usize>) -> bool {
    range.into_iter().all(|k| a[k].0 == b[k].0 && a[k].1 == b[k].1)
}

fn defaults() -> Gains {
    Gains::of(&Tuning::DEFAULT)
}

fn rll_p(factor: f32) -> Gains {
    let mut g = defaults();
    g.values_any[2] *= factor;
    g
}

fn check_script_is_not_vacuous(base: &[Record]) {
    let armed = |range: core::ops::Range<usize>| range.filter(|&k| base[k].0.contains("armed: true")).count();
    assert!(armed(100..DISARM_AT) > 500, "{}", armed(100..DISARM_AT));
    assert!(armed(REARM_AT + 100..1_400) > 500, "{}", armed(REARM_AT + 100..1_400));
    assert!(armed(DISARM_AT + 5..REARM_AT) == 0, "disarmed between the spans");
    assert!(base[300].0.contains("torque_nm"), "a demand is made");
}

#[test]
fn set_gains_of_the_defaults_on_every_step_changes_no_output_and_no_record_byte() {
    let base = script(|_, _| {});
    check_script_is_not_vacuous(&base);
    let same = script(|_, f| assert!(f.set_gains(defaults())));
    assert!(same_outputs(&base, &same, 0..STEPS));
    assert!(same.iter().all(|r| r.2 == defaults()));
    assert!(base.iter().all(|r| r.2 == defaults()));
}

#[test]
fn a_set_while_disarmed_applies_from_the_next_arming() {
    let base = script(|_, _| {});
    let tuned = rll_p(1.5);
    let run = script(|k, f| {
        if k == 1 {
            assert!(f.set_gains(tuned));
        }
    });
    assert_eq!(run[0].2, defaults());
    assert_eq!(run[1].2, tuned);
    let armed_diff = (0..STEPS).find(|&k| base[k].0.contains("armed: true") && base[k].0 != run[k].0);
    assert!(armed_diff.is_some_and(|k| k >= 3), "{armed_diff:?}");
    assert!(run[3..DISARM_AT].iter().all(|r| r.2 == tuned));
}

#[test]
fn a_set_while_armed_has_no_effect_until_after_a_disarm_and_then_applies_from_the_next_arming() {
    let base = script(|_, _| {});
    let tuned = rll_p(1.5);
    let run = script(|k, f| {
        if k == 300 {
            assert!(f.set_gains(tuned));
        }
    });
    assert!(same_outputs(&base, &run, 0..DISARM_AT + 1));
    assert!(run[..DISARM_AT + 1].iter().all(|r| r.2 == defaults()));
    assert!(!run[DISARM_AT].0.contains("armed: true"));
    assert_eq!(run[DISARM_AT + 1].2, tuned);
    let armed_diff = (REARM_AT..STEPS).find(|&k| base[k].0.contains("armed: true") && base[k].0 != run[k].0);
    assert!(armed_diff.is_some(), "outputs differ after the next arming");
    assert!(run[REARM_AT..1_400].iter().all(|r| r.2 == tuned));
}

#[test]
fn a_refused_set_returns_false_keeps_the_previous_set_and_changes_nothing() {
    let base = script(|_, _| {});
    let mut bad = std::vec![
        ("NaN", {
            let mut g = defaults();
            g.values_any[2] = f32::NAN;
            g
        }),
        ("negative", rll_p(-1.0)),
        ("x3.01", rll_p(3.01)),
        ("infinite", {
            let mut g = defaults();
            g.values_any[13] = f32::INFINITY;
            g
        }),
        ("zero", rll_p(0.0)),
    ];
    for i in 0..GAIN_COUNT {
        let mut lo = defaults();
        lo.values_any[i] = f32::from_bits(Gains::MIN.values_any[i].to_bits() - 1);
        let mut hi = defaults();
        hi.values_any[i] = f32::from_bits(Gains::MAX.values_any[i].to_bits() + 1);
        bad.push((GAIN_NAMES[i], lo));
        bad.push((GAIN_NAMES[i], hi));
    }
    for (what, g) in bad {
        let run = script(|_, f| assert!(!f.set_gains(g), "{what}"));
        assert!(same_outputs(&base, &run, 0..STEPS), "{what}");
        assert!(run.iter().all(|r| r.2 == defaults()), "{what}");
    }
    let tuned = rll_p(1.5);
    let run = script(|k, f| {
        if k == 1 {
            assert!(f.set_gains(tuned));
        }
        if k == 2 {
            assert!(!f.set_gains(rll_p(3.01)));
        }
    });
    assert_eq!(run[2].2, tuned);
    assert_eq!(run[STEPS - 1].2, tuned);
}

#[test]
fn the_ends_of_every_range_are_accepted() {
    let cell = Cell::new(nav_at(0.0, ANGLE));
    static H: Handshake = Handshake::new();
    let mut f = flight(&cell, &H, &Tuning::DEFAULT);
    assert!(f.set_gains(Gains::MIN) && f.set_gains(Gains::MAX));
    assert_eq!(f.gains_in_force(), defaults(), "nothing is latched before a step");
    f.step(&input(DT_US, None));
    assert_eq!(f.gains_in_force(), Gains::MAX);
}

fn drive(pid: &mut CascadedPid, steps: usize, mut hook: impl FnMut(usize, &mut CascadedPid)) -> Vec<String> {
    let sat = Saturation { roll: false, pitch: false, yaw: false, thrust_low: false, thrust_high: false };
    let mut seed = 9u32;
    (0..steps)
        .map(|k| {
            hook(k, pid);
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let noise = (seed >> 8) as f32 / (1u32 << 24) as f32 - 0.5;
            let x = k as f32 * 0.02;
            let mut nav = nav_at(0.0, ANGLE);
            nav.t_us = 1_000_000 + k as u64 * DT_US;
            nav.rates_rads = [3.0 * libm::sinf(x) + noise, 2.0 * libm::cosf(1.3 * x), 1.5 * libm::sinf(0.5 * x) + noise];
            let sp = if k % 400 < 200 {
                Setpoint::Attitude {
                    attitude_quat: [0.9, 0.3, 0.1, 0.2].map(|v| v / libm::sqrtf(0.9 * 0.9 + 0.3 * 0.3 + 0.1 * 0.1 + 0.2 * 0.2)),
                    heading_rate_rads: 1.0 * libm::sinf(x),
                    thrust_n: crate::RIG_MASS_KG * GRAVITY_MPS2,
                }
            } else {
                Setpoint::Rates { rates_rads: [4.0, -4.0, 40.0], thrust_n: crate::RIG_MASS_KG * GRAVITY_MPS2 }
            };
            let d = pid.update(&nav, &sp, &sat);
            std::format!("{d:?} {:?}", pid.rate_log())
        })
        .collect()
}

fn tuned_set(i: Option<usize>) -> Gains {
    let mut g = defaults();
    for (j, v) in g.values_any.iter_mut().enumerate().take(ATC_GAIN_COUNT) {
        if i.is_none_or(|i| i == j) {
            *v *= 1.4;
        }
    }
    assert!(g.in_range());
    g
}

#[test]
fn new_of_the_tuned_tuning_equals_new_of_the_defaults_then_set_gains() {
    let cases = (0..ATC_GAIN_COUNT).map(Some).chain([None]).chain([Some(99)]);
    let plain = drive(&mut CascadedPid::new(&Tuning::DEFAULT, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n), 1_000, |_, _| {});
    for case in cases {
        let g = match case {
            Some(99) => Gains::MAX,
            c => tuned_set(c),
        };
        let name = case.and_then(|i| GAIN_NAMES.get(i)).copied().unwrap_or("all or MAX");
        let built = drive(&mut CascadedPid::new(&Tuning::DEFAULT.with_gains(g), 800.0, crate::hover_ref::Settings::DEFAULT.ref_n), 1_000, |_, _| {});
        let set = drive(&mut CascadedPid::new(&Tuning::DEFAULT, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n), 1_000, |k, p| {
            if k == 0 {
                p.set_gains(&g);
            }
        });
        assert_eq!(built, set, "{name}");
        assert_ne!(built, plain, "{name}: the run is sensitive to this gain");
    }
}

#[test]
fn set_gains_leaves_the_integrators_and_the_filter_memories_alone() {
    let base = drive(&mut CascadedPid::new(&Tuning::DEFAULT, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n), 1_000, |_, _| {});
    let every = drive(&mut CascadedPid::new(&Tuning::DEFAULT, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n), 1_000, |_, p| p.set_gains(&defaults()));
    assert_eq!(base, every);
}

fn drive_outer(pid: &mut CascadedPid, xy: bool, (steps, vz_mps): (usize, f32), mut hook: impl FnMut(usize, &mut CascadedPid)) -> Vec<String> {
    let sat = Saturation { roll: false, pitch: false, yaw: false, thrust_low: false, thrust_high: false };
    (0..steps)
        .map(|k| {
            hook(k, pid);
            let x = k as f32 * 0.02;
            let mut nav = nav_at(0.0, if xy { POSITION } else { ALTITUDE });
            nav.t_us = 1_000_000 + k as u64 * DT_US;
            nav.position_m = [2.0 * libm::sinf(x), 1.5 * libm::cosf(1.3 * x), -2.0 + 0.3 * libm::sinf(0.7 * x)];
            nav.velocity_mps = [1.0 * libm::cosf(x), 1.0 * libm::sinf(1.3 * x), vz_mps + 0.2 * libm::cosf(0.7 * x)];
            let sp = if xy {
                Setpoint::Position {
                    position_m: [1.0, -1.0, -2.5],
                    velocity_mps: [0.3, 0.2, -0.1],
                    heading_rad: 0.2,
                    heading_rate_rads: 0.0,
                    accel_d_mps2: 0.1,
                    accel_ne_mps2: [0.2, -0.1],
                }
            } else {
                Setpoint::Altitude { attitude_quat: [1.0, 0.0, 0.0, 0.0], heading_rate_rads: 0.0, down_m: -2.5, velocity_d_mps: -0.1 }
            };
            let d = pid.update(&nav, &sp, &sat);
            std::format!("{d:?} {:?}", pid.rate_log())
        })
        .collect()
}

const SHORT: (usize, f32) = (1_000, 0.8);

fn outer_pid() -> CascadedPid {
    CascadedPid::new(&Tuning::DEFAULT, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n)
}

#[test]
fn new_equals_new_then_set_gains_of_the_defaults_for_the_outer_loops_and_the_tuned_set_builds_the_same() {
    for xy in [false, true] {
        let plain = drive_outer(&mut outer_pid(), xy, SHORT, |_, _| {});
        assert_eq!(plain, drive_outer(&mut outer_pid(), xy, SHORT, |_, p| p.set_gains(&defaults())), "xy {xy}");
        for i in ATC_GAIN_COUNT..GAIN_COUNT {
            let g = outer_set(i);
            let built = drive_outer(&mut CascadedPid::new(&Tuning::DEFAULT.with_gains(g), 800.0, crate::hover_ref::Settings::DEFAULT.ref_n), xy, SHORT, |_, _| {});
            let set = drive_outer(&mut outer_pid(), xy, SHORT, |k, p| {
                if k == 0 {
                    p.set_gains(&g);
                }
            });
            assert_eq!(built, set, "{} xy {xy}", GAIN_NAMES[i]);
        }
    }
}

fn outer_set(i: usize) -> Gains {
    let mut g = defaults();
    g.values_any[i] = match i {
        17 => Gains::MIN.values_any[i],
        15 | 19 => g.values_any[i] * 1.4,
        _ => g.values_any[i] * 0.7,
    };
    assert!(g.in_range() && g.ratios_ok(), "{}", GAIN_NAMES[i]);
    g
}

#[test]
fn set_gains_of_the_defaults_changes_no_output_and_no_record_byte_in_altitude_and_position_flights() {
    for (switch6, valid, word) in [(Switch3::Middle, ALTITUDE, "Altitude {"), (Switch3::High, POSITION, "Position {")] {
        let base = script_in(switch6, valid, |_, _| {});
        let armed = base[100..DISARM_AT].iter().filter(|r| r.0.contains("armed: true") && r.0.contains(word)).count();
        assert!(armed > 500, "{word}: {armed}");
        let same = script_in(switch6, valid, |_, f| assert!(f.set_gains(defaults())));
        assert!(same_outputs(&base, &same, 0..STEPS), "{word}");
    }
}

#[test]
fn each_outer_gain_changed_alone_changes_the_modes_that_use_it_and_no_other() {
    let modes = [(Switch3::Low, ANGLE), (Switch3::Middle, ALTITUDE), (Switch3::High, POSITION)];
    let base = modes.map(|(s, v)| script_in(s, v, |_, _| {}));
    for i in ATC_GAIN_COUNT..GAIN_COUNT {
        let vertical = matches!(GAIN_NAMES[i], "PSC_POSZ_P" | "PSC_VELZ_P" | "PSC_VELZ_I" | "PSC_VELZ_IMAX");
        let uses = [false, vertical, true];
        let g = outer_set(i);
        for (m, (s, v)) in modes.into_iter().enumerate() {
            let run = script_in(s, v, |k, f| {
                if k == 1 {
                    assert!(f.set_gains(g));
                }
            });
            assert_eq!(run[STEPS - 1].2, g);
            if GAIN_NAMES[i] == "PSC_VELZ_IMAX" && uses[m] {
                continue;
            }
            assert_eq!(!same_outputs(&base[m], &run, 0..STEPS), uses[m], "{} in mode {m}", GAIN_NAMES[i]);
        }
    }
}

const LONG_CLIMB: (usize, f32) = (8_000, 0.0);

#[test]
fn the_vertical_integrator_limit_changes_the_altitude_and_position_outputs_once_it_is_reached() {
    let g = outer_set(17);
    for xy in [false, true] {
        let base = drive_outer(&mut outer_pid(), xy, LONG_CLIMB, |_, _| {});
        let run = drive_outer(&mut outer_pid(), xy, LONG_CLIMB, |k, p| {
            if k == 0 {
                p.set_gains(&g);
            }
        });
        let first = (0..base.len()).find(|&k| base[k] != run[k]);
        assert!(first.is_some_and(|k| k > 1_000), "xy {xy}: {first:?}");
    }
}

const SCRIPT_GOLDEN: u64 = 0xbf7c_d9ed_8ba9_c9be;

#[test]
fn the_script_digest_is_the_golden() {
    let mut h = 0xcbf2_9ce4_8422_2325u64;
    for (text, bytes, _) in script(|_, _| {}) {
        for &b in text.as_bytes().iter().chain(bytes.iter()) {
            h ^= u64::from(b);
            h = h.wrapping_mul(0x0100_0000_01b3);
        }
    }
    std::println!("script digest {h:#018x}");
    assert_eq!(h, SCRIPT_GOLDEN);
}

#[test]
fn a_set_breaking_the_ratio_rule_is_accepted_never_latched_and_latches_once_a_later_write_mends_it() {
    let h: &'static Handshake = std::boxed::Box::leak(std::boxed::Box::new(Handshake::new()));
    h.set_permit(true);
    let cell = Cell::new(nav_at(0.0, ANGLE));
    let bits = |g: Gains| g.values_any.map(f32::to_bits);
    let with = |pairs: &[(usize, f32)]| {
        let mut g = defaults();
        for &(i, v) in pairs {
            g.values_any[i] = v;
        }
        g
    };
    let (posxy, velxy) = ((18, 1.5), (19, 3.0));
    let bad = with(&[posxy]);
    let target = with(&[posxy, velxy]);
    assert!(bad.in_range() && !bad.ratios_ok() && target.ratios_ok());
    let mut t = 1_000_000;
    let mut step = |f: &mut TestFlight, arm: bool| {
        t += DT_US;
        f.step(&input(t, Some(super::althold_tests::report(t, arm, 0.0, Switch3::Low))))
    };
    let mut f = flight(&cell, h, &Tuning::DEFAULT);
    step(&mut f, false);
    assert!(!f.gains_refused());
    assert!(f.set_gains(bad), "accepted by set_gains");
    for arm in [false, false, true, true, false, false] {
        let out = step(&mut f, arm);
        assert_eq!(bits(f.gains_in_force()), bits(defaults()), "armed {}", out.armed);
        assert!(f.gains_refused());
    }
    assert!(f.set_gains(target));
    step(&mut f, false);
    assert_eq!(bits(f.gains_in_force()), bits(target), "latched once the whole set is valid");
    assert!(!f.gains_refused());
    for (first, second) in [(posxy, velxy), (velxy, posxy)] {
        let mut f = flight(&cell, h, &Tuning::DEFAULT);
        step(&mut f, false);
        assert!(f.set_gains(with(&[first])));
        step(&mut f, false);
        let one = with(&[first]);
        let want = if one.ratios_ok() { one } else { defaults() };
        assert_eq!(bits(f.gains_in_force()), bits(want), "after {first:?}");
        assert_eq!(f.gains_refused(), !one.ratios_ok());
        assert!(f.set_gains(with(&[first, second])));
        step(&mut f, false);
        assert_eq!(bits(f.gains_in_force()), bits(target), "after {first:?} then {second:?}");
        assert!(!f.gains_refused());
    }
}
