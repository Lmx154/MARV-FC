//! Host tests of the shadow motor learner in the step (M3): nothing it computes reaches the step's outputs, the pack
//! voltage's age and range pause it, and the Position refusal and its text.

extern crate std;

use super::althold_tests::{ALTITUDE, ANGLE, DT_US, TestFlight, flight, input, nav_at, report};
use super::*;
use crate::tuning::Tuning;
use core::cell::Cell;
use std::string::String;
use std::vec::Vec;

/// eRPM of `omega` rad/s with 14 poles.
fn erpm_of(omega: f32) -> u32 {
    (omega * 60.0 / core::f32::consts::TAU * 7.0) as u32
}

/// What the learner gets besides the flight's own inputs.
#[derive(Clone, Copy)]
enum Variant {
    /// A fresh, valid pack voltage.
    Volts,
    /// No pack voltage: the learner's own input blanked.
    Blank,
    /// The learner not run at all.
    Off,
    /// A pack voltage `age` us old.
    Aged(u64),
    /// A pack voltage of this many volts, fresh.
    At(f32),
    /// A fresh, valid pack voltage, the learner started from a saved map (M5).
    Saved,
}

/// Everything one step put out that leaves the step, as text and bytes: the StepOut, its flight records, the hands-off
/// state and reason, the low-battery descent, the command answer and the would-fire of K.
type Trace = Vec<(String, Vec<u8>, String)>;

/// Arms, flies Angle at throttle 0.6, then Altitude, then Position on an estimate without heading, then disarms; each
/// line's eRPM is 1.05 x the card prior's speed at the previous step's command at 15 V, 0.5 ms old.
fn fly(variant: Variant) -> (Trace, TestFlight<'static>) {
    let h: &'static Handshake = std::boxed::Box::leak(std::boxed::Box::new(Handshake::new()));
    h.set_permit(true);
    let tuning = Tuning::DEFAULT;
    let cell: &'static Cell<NavState> = std::boxed::Box::leak(std::boxed::Box::new(Cell::new(nav_at(0.0, ALTITUDE))));
    let mut f = flight(cell, h, &tuning);
    if !matches!(variant, Variant::Off) {
        let l = std::boxed::Box::leak(std::boxed::Box::new(TestFlight::card_learner()));
        if matches!(variant, Variant::Saved) {
            assert!(matches!(crate::learn_store::start(l, &saved_map()), crate::learn_store::Start::Saved(n) if n > 8));
        }
        f.set_learner(l);
    }
    let prior = motor_learn::Learner::new(motor_learn::Prior::card(), 1.0, 1.0);
    let mut t = 1_000_000;
    let mut cmd = [0u16; LINES];
    let mut trace = Vec::new();
    let phases: [(u32, bool, f32, Switch3); 6] = [
        (3, false, 0.0, Switch3::Low),
        (2, true, 0.0, Switch3::Low),
        (2400, true, 0.6, Switch3::Low),
        (1600, true, 0.6, Switch3::Middle),
        (1600, true, 0.6, Switch3::High),
        (400, false, 0.0, Switch3::Low),
    ];
    for (n, arm, thr, sw) in phases {
        for _ in 0..n {
            t += DT_US;
            // Slow motion of the estimate so the controllers' integrators and the vertical loop are live.
            let s = t as f32 * 1e-6;
            let mut nav = nav_at(-1.0 + 0.2 * libm::sinf(0.7 * s), ALTITUDE);
            nav.velocity_ms[2] = 0.14 * libm::cosf(0.7 * s);
            nav.rates_rads = [0.02 * libm::sinf(1.3 * s), 0.015 * libm::cosf(1.1 * s), 0.01 * libm::sinf(0.9 * s)];
            cell.set(nav);
            let mut i = input(t, Some(report(t, arm, thr, sw)));
            i.erpm = core::array::from_fn(|m| {
                let c = cmd[m];
                (c > 0).then(|| (erpm_of(1.05 * prior.predict(m, c, 15.0)), t - 500))
            });
            i.pack_v = match variant {
                Variant::Volts | Variant::Off | Variant::Saved => Some((15.0, t - 50_000)),
                Variant::Blank => None,
                Variant::Aged(age) => Some((15.0, t.saturating_sub(age))),
                Variant::At(v) => Some((v, t - 50_000)),
            };
            let out = f.step(&i);
            f.learn(&i, &out);
            cmd = out.motors.throttles().map_or([0; LINES], |th| th.map(|x| x.level()));
            let mut records = [0u8; 256];
            let len = encode_step(&out, &mut records);
            let extra = std::format!(
                "{:?} {:?} {:?} {:?} {:?} {}",
                f.hands_off_state(),
                f.hands_off_reason(),
                f.batt_descent(),
                f.take_command_result(),
                f.card_check_pct(),
                f.crash_would_fire()
            );
            trace.push((std::format!("{out:?}"), records[..len].to_vec(), extra));
        }
    }
    (trace, f)
}

/// A saved map with covered knots at 1.08 x the prior around the hover levels, as a save after a flight writes it.
fn saved_map() -> crate::learn_store::Saved {
    use crate::learn_store::{Saved, VERSION, card_hash, half};
    let prior = motor_learn::Prior::card();
    let mut s = Saved { version: VERSION, card: card_hash(), kf: 0.0, ..Saved::NONE };
    for m in 0..4 {
        for k in 2..9 {
            s.set_knot(m, k, half(1.08 * prior.0[k], 4000.0, prior.0[k]));
        }
    }
    s
}

#[test]
fn the_learner_never_changes_the_step() {
    let (learning, fl) = fly(Variant::Volts);
    let (blank, fb) = fly(Variant::Blank);
    let (off, fo) = fly(Variant::Off);
    let (saved, fs) = fly(Variant::Saved);
    assert!(fs.learner().unwrap().learned.iter().all(|&n| n > 1000));
    assert_ne!(fs.learner().unwrap().live_map(), fl.learner().unwrap().live_map(), "it did start elsewhere");
    // The learner did learn in the first run, and not in the others.
    let l = fl.learner().unwrap();
    assert!(l.learned.iter().all(|&n| n > 1000), "{:?}", l.learned);
    assert!((0..4).all(|m| l.highest_covered_level(m).is_some()));
    assert_eq!(fb.learner().unwrap().learned, [0; 4]);
    assert!(fo.learner().is_none());
    // The flight was armed, flew and disarmed.
    assert!(learning.iter().any(|(o, _, _)| o.contains("armed: true")));
    assert!(learning.last().is_some_and(|(o, _, _)| o.contains("armed: false")));
    for n in 0..learning.len() {
        assert_eq!(learning[n], blank[n], "step {n}: the learner changed the step (blank)");
        assert_eq!(learning[n], off[n], "step {n}: the learner changed the step (off)");
        assert_eq!(saved[n], off[n], "step {n}: the saved map changed the step");
    }
}

#[test]
fn stale_or_invalid_pack_voltage_pauses_the_learner() {
    let learned = |v| fly(v).1.learner().unwrap().learned;
    assert!(learned(Variant::Aged(PACK_V_MAX_AGE_US)).iter().all(|&n| n > 1000), "at the limit: learns");
    assert_eq!(learned(Variant::Aged(PACK_V_MAX_AGE_US + 1)), [0; 4], "stale");
    assert_eq!(learned(Variant::At(9.9)), [0; 4], "below range");
    assert_eq!(learned(Variant::At(17.6)), [0; 4], "above range");
    assert_eq!(learned(Variant::At(f32::NAN)), [0; 4], "not a number");
    assert_eq!(learned(Variant::Blank), [0; 4], "none");
    assert!(learned(Variant::At(15.0)).iter().all(|&n| n > 1000), "control");
    let (_, f) = fly(Variant::Aged(PACK_V_MAX_AGE_US + 1));
    assert_eq!(f.learn_volts(), None);
    let (_, f) = fly(Variant::At(15.0));
    assert_eq!(f.learn_volts(), Some(15.0));
}

#[test]
fn the_learner_uses_the_gate_command_and_counts_samples_only_on_new_erpm() {
    // The same flight with every eRPM stamp frozen at the first: no new sample, nothing learned.
    let h: &'static Handshake = std::boxed::Box::leak(std::boxed::Box::new(Handshake::new()));
    h.set_permit(true);
    let tuning = Tuning::DEFAULT;
    let cell = Cell::new(nav_at(0.0, ANGLE));
    let mut f = flight(&cell, h, &tuning);
    f.set_learner(std::boxed::Box::leak(std::boxed::Box::new(TestFlight::card_learner())));
    let mut t = 1_000_000;
    for (n, arm, thr) in [(3u32, false, 0.0), (2, true, 0.0), (800, true, 0.6)] {
        for _ in 0..n {
            t += DT_US;
            let mut i = input(t, Some(report(t, arm, thr, Switch3::Low)));
            i.erpm = [Some((40_000, 1_000_000)); LINES];
            i.pack_v = Some((15.0, t));
            let out = f.step(&i);
            f.learn(&i, &out);
        }
    }
    assert_eq!(f.learner().unwrap().learned, [0; 4]);
}

/// One armed, lifted step in Position (switch High) with the estimate covering `valid`; returns the POS refusal.
fn pos_refusal_with(valid: Valid, airborne: bool) -> Option<hands_off::Refusal> {
    let h: &'static Handshake = std::boxed::Box::leak(std::boxed::Box::new(Handshake::new()));
    h.set_permit(true);
    let tuning = Tuning::DEFAULT;
    let cell = Cell::new(nav_at(0.0, valid));
    let mut f = flight(&cell, h, &tuning);
    f.timer_off = true;
    let mut t = 1_000_000;
    for (n, arm, thr, sw) in [(3u32, false, 0.0, Switch3::Low), (2, true, 0.0, Switch3::Low), (400, true, 0.6, Switch3::Low)] {
        for _ in 0..n {
            t += DT_US;
            f.step(&input(t, Some(report(t, arm, thr, sw))));
        }
    }
    assert!(f.lifted);
    assert_eq!(f.refusals().0, None, "Angle selected: nothing refused");
    f.airborne_forced = airborne;
    if !airborne {
        f.airborne = false;
    }
    t += DT_US;
    let out = f.step(&input(t, Some(report(t, true, 0.6, Switch3::High))));
    assert_eq!(out.selected, Mode::Position);
    f.refusals().0
}

#[test]
fn pos_refused_names_what_the_estimate_lacks() {
    use hands_off::Refusal;
    let full = Valid { heading: true, velocity_ne: true, position_ne: true, ..ALTITUDE };
    assert_eq!(pos_refusal_with(ANGLE, true), Some(Refusal::NoHeight));
    assert_eq!(pos_refusal_with(ALTITUDE, true), Some(Refusal::NoHeading));
    assert_eq!(pos_refusal_with(Valid { heading: true, ..ALTITUDE }, true), Some(Refusal::NoPosition));
    assert_eq!(pos_refusal_with(Valid { position_ne: false, ..full }, true), Some(Refusal::NoPosition));
    assert_eq!(pos_refusal_with(full, false), Some(Refusal::NotAirborne));
    assert_eq!(pos_refusal_with(full, true), None, "control: Position flown");
}

#[test]
fn refusal_texts_are_edge_triggered_and_rate_limited() {
    use hands_off::Refusal;
    let text = |m: [u8; 32]| String::from_utf8(m.iter().copied().take_while(|&c| c != 0).collect()).unwrap();
    assert_eq!(text(refusal_msg(false, Refusal::NoHeading)), "POS refused: no heading");
    assert_eq!(text(refusal_msg(false, Refusal::NoPosition)), "POS refused: no position");
    assert_eq!(text(refusal_msg(true, Refusal::NotAirborne)), "HOLD refused: not airborne");
    assert_eq!(text(refusal_msg(true, Refusal::BattCrit)), "HOLD refused: batt-crit");
    let mut g = RefusalText::new();
    assert!(!g.due(None, 0));
    assert!(g.due(Some(Refusal::NoHeading), 1_000), "first");
    assert!(!g.due(Some(Refusal::NoHeading), 2_000), "held: once");
    assert!(!g.due(None, 3_000));
    assert!(!g.due(Some(Refusal::NoHeading), 4_000), "again within the gap: not yet");
    assert!(g.due(Some(Refusal::NoHeading), 1_000 + REFUSAL_TEXT_GAP_US), "still refused after the gap");
    assert!(!g.due(Some(Refusal::NoPosition), 1_500 + REFUSAL_TEXT_GAP_US), "a new reason within the gap: not yet");
    assert!(g.due(Some(Refusal::NoPosition), 1_000 + 2 * REFUSAL_TEXT_GAP_US), "the new reason after the gap");
    // A refusal flapping every step gives at most one text per gap.
    let mut g = RefusalText::new();
    let n = (0..8000u64)
        .filter(|k| g.due(if k % 2 == 0 { Some(Refusal::NoHeading) } else { None }, k * DT_US))
        .count();
    assert_eq!(n as u64, 8000 * DT_US / REFUSAL_TEXT_GAP_US);
}

#[test]
fn learn_msg_is_the_disarm_summary() {
    let text = |m: [u8; 48]| String::from_utf8(m.iter().copied().take_while(|&c| c != 0).collect()).unwrap();
    assert_eq!(
        text(learn_msg([Some(750), Some(750), Some(625), Some(750)], 0, 3.9e-6)),
        "LRN top 750/750/625/750 plat 0 KF 3.9e-6"
    );
    assert_eq!(text(learn_msg([None, Some(0), Some(2000), None], 12, 4.04e-6)), "LRN top -/0/2000/- plat 12 KF 4.0e-6");
    assert_eq!(text(learn_msg([None; 4], 0, 9.96e-6)), "LRN top -/-/-/- plat 0 KF 1.0e-5");
}

/// The low mark and the sure-lifted mark over log 358's arm transient: armed with the collective at 3.51 N, decaying
/// linearly to 0.82 N in 1.07 s (the DMD rows 113.43-114.5), then idle for 3 s. Returns (low mark, sure-lifted mark) at
/// the end.
fn marks_over(collective: impl Fn(f32) -> f32, seconds: f32) -> (bool, bool) {
    let mut s = SureLifted::new();
    let mut lifted = false;
    let threshold = EVER_AIRBORNE_G * MASS * GRAVITY_MSS;
    let steps = (seconds * 1e6 / DT_US as f32) as u32;
    for k in 0..steps {
        let c = collective(k as f32 * DT_US as f32 * 1e-6);
        lifted = lifted || c >= threshold;
        s.step(true, lifted, c >= threshold, DT_US);
    }
    (lifted, s.get())
}

#[test]
fn the_arm_transient_of_log_358_is_not_sure_lifted() {
    let transient = |t: f32| if t < 1.07 { 3.51 - (3.51 - 0.82) * t / 1.07 } else { 0.82 };
    let (lifted, sure) = marks_over(transient, 4.0);
    assert!(lifted, "the shared low mark latches on the transient (unchanged)");
    assert!(!sure, "the sure-lifted mark does not");
    // A take-off: the collective from idle to hover (8.97 N) in 0.5 s and held: sure-lifted 0.5 s after 3.07 N.
    let takeoff = |t: f32| (0.82 + (8.97 - 0.82) * t / 0.5).min(8.97);
    assert_eq!(marks_over(takeoff, 0.6), (true, false), "not yet");
    assert_eq!(marks_over(takeoff, 1.0), (true, true));
    // A break below the threshold restarts the count; a disarmed step clears the mark.
    let mut s = SureLifted::new();
    for k in 0..800u64 {
        s.step(true, true, k % 300 != 299, DT_US);
    }
    assert!(!s.get(), "never 0.5 s without a break");
    for _ in 0..400 {
        s.step(true, true, true, DT_US);
    }
    assert!(s.get());
    s.step(true, true, false, DT_US);
    assert!(s.get(), "latched while armed");
    s.step(false, false, true, DT_US);
    assert!(!s.get(), "cleared at a disarmed step");
}

/// Arms at stick 0 in Position with a full estimate, the low mark forced (as log 358's arm transient set it), the
/// learner attached and eRPM at the prior, for 3 s; returns the POS refusals seen, the samples learned and the flight.
fn ground_after_arm(throttle: f32) -> (usize, [u32; 4]) {
    let h: &'static Handshake = std::boxed::Box::leak(std::boxed::Box::new(Handshake::new()));
    h.set_permit(true);
    let tuning = Tuning::DEFAULT;
    let cell: &'static Cell<NavState> = std::boxed::Box::leak(std::boxed::Box::new(Cell::new(nav_at(0.0, ALTITUDE))));
    let mut f = flight(cell, h, &tuning);
    f.timer_off = true;
    f.set_learner(std::boxed::Box::leak(std::boxed::Box::new(TestFlight::card_learner())));
    let prior = motor_learn::Learner::new(motor_learn::Prior::card(), 1.0, 1.0);
    let mut t = 1_000_000;
    let mut cmd = [0u16; LINES];
    let mut refused = 0;
    for (n, arm, thr) in [(3u32, false, 0.0), (2, true, 0.0), (2400, true, throttle)] {
        for _ in 0..n {
            t += DT_US;
            let mut i = input(t, Some(report(t, arm, thr, Switch3::High)));
            i.erpm = core::array::from_fn(|m| (cmd[m] > 0).then(|| (erpm_of(prior.predict(m, cmd[m], 15.0)), t - 500)));
            i.pack_v = Some((15.0, t - 50_000));
            if f.gate.armed() {
                f.lifted = true;
            }
            let out = f.step(&i);
            f.learn(&i, &out);
            cmd = out.motors.throttles().map_or([0; LINES], |th| th.map(|x| x.level()));
            refused += usize::from(f.refusals().0.is_some());
        }
    }
    assert!(f.lifted);
    (refused, f.learner().unwrap().learned)
}

#[test]
fn a_low_mark_set_on_the_ground_raises_no_pos_text_and_teaches_nothing() {
    let (refused, learned) = ground_after_arm(0.0);
    assert_eq!(refused, 0, "no POS refusal on the ground");
    assert_eq!(learned, [0; 4], "nothing learned on the ground");
    // The control: the collective held up (throttle 0.6) makes the vehicle sure-lifted: refusals (no position in
    // Altitude) and learning resume.
    let (refused, learned) = ground_after_arm(0.6);
    assert!(refused > 0);
    assert!(learned.iter().all(|&n| n > 100), "{learned:?}");
}
