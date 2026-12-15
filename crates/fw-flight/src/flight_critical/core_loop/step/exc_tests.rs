extern crate std;

use super::althold_tests::{ALTITUDE, ANGLE, DT_US, TestFlight, flight, input, nav_at};
use super::*;
use crate::excite::*;
use core::cell::Cell;
use fw_core::rc::{RcSample, RcSource, Sticks};
use std::vec::Vec;

const CENTRE: Sticks = Sticks { roll_norm: 0.0, pitch_norm: 0.0, throttle_norm: 0.5, yaw_norm: 0.0 };
const DELAY_STEPS: usize = (SURE_LIFTED_US / DT_US) as usize;

fn sample(t_us: u64, arm: bool, excite: bool, sticks: Sticks) -> RcSample {
    RcSample { sticks, arm, switch6: Switch3::Low, source: RcSource::Crsf, mission: false, excite, t_us }
}

fn facts(rc: Option<&RcSample>) -> Facts<'_> {
    Facts {
        armed: true,
        dt_us: DT_US,
        rc,
        sticks: CENTRE,
        airborne: true,
        angle: true,
        pilot: true,
        level: true,
        attitude_quat: [1.0, 0.0, 0.0, 0.0],
        nav_ok: true,
        saturated: false,
        battery_known: true,
        battery_low: false,
        demand_ok: true,
    }
}

fn on(axis: u8, wave: u8, scale_frac: f32) -> Excite {
    let mut e = Excite::new();
    e.latch(Settings { axis, wave, scale_frac });
    e
}

fn sw(excite: bool) -> RcSample {
    sample(0, true, excite, CENTRE)
}

fn flick(e: &mut Excite, f: Facts<'_>) -> Option<ExcLog> {
    let (lo, hi) = (sw(false), sw(true));
    e.step(&Facts { rc: Some(&lo), ..f });
    assert_eq!(e.log(), None);
    e.step(&Facts { rc: Some(&hi), ..f });
    e.log()
}

fn started(e: &mut Excite) -> ExcLog {
    assert_eq!(flick(e, facts(None)), None, "accepted into the delay");
    for k in 0..DELAY_STEPS - 1 {
        e.step(&facts(None));
        assert_eq!(e.log(), None, "nothing during the delay, step {k}");
    }
    e.step(&facts(None));
    let l = e.log().expect("the run starts after 0.5 s");
    assert_eq!(l.st, ST_RUNNING);
    l
}

fn injected(e: &Excite) -> ThrustTorque {
    e.apply(ThrustTorque { thrust_n: 0.0, torque_nm: [0.0; 3] })
}

fn run_to_end(e: &mut Excite, f: Facts<'_>) -> (Vec<f32>, ExcLog) {
    let mut v = Vec::new();
    for _ in 0..10_000 {
        e.step(&f);
        let l = e.log().expect("a record every step of a run");
        if l.st != ST_RUNNING {
            assert_eq!(injected(e), ThrustTorque { thrust_n: 0.0, torque_nm: [0.0; 3] });
            return (v, l);
        }
        v.push(l.val_any);
    }
    panic!("the run never ended");
}

#[test]
fn one_flick_gives_exactly_one_run_then_nothing() {
    let mut e = on(AXIS_ROLL, WAVE_DOUBLET, 1.0);
    let first = started(&mut e);
    assert_eq!((first.ax, first.val_any), (AXIS_ROLL, 0.16));
    let (_, end) = run_to_end(&mut e, facts(None));
    assert_eq!((end.ax, end.st), (AXIS_ROLL, ST_COMPLETED));
    let high = sw(true);
    for _ in 0..48_000 {
        e.step(&facts(Some(&high)));
        assert_eq!(e.log(), None, "the switch held high starts nothing more");
        assert_eq!(injected(&e).torque_nm, [0.0; 3]);
    }
    assert_eq!(started(&mut e).ax, AXIS_ROLL, "a second flick starts a second run");
}

#[test]
fn a_switch_high_at_boot_or_arming_needs_low_then_high() {
    let mut e = on(AXIS_PITCH, WAVE_DOUBLET, 1.0);
    let high = sw(true);
    e.step(&Facts { armed: false, ..facts(Some(&high)) });
    for _ in 0..1_000 {
        e.step(&facts(Some(&high)));
        assert_eq!(e.log(), None);
    }
    let low = sw(false);
    e.step(&Facts { armed: false, ..facts(Some(&low)) });
    e.step(&facts(Some(&high)));
    assert_eq!(e.log(), None, "a low seen while disarmed does not count");
    assert_eq!(started(&mut e).ax, AXIS_PITCH);
}

#[test]
fn stale_samples_never_trigger() {
    let mut e = on(AXIS_ROLL, WAVE_DOUBLET, 1.0);
    let low = sw(false);
    e.step(&facts(Some(&low)));
    for _ in 0..48_000 {
        e.step(&facts(None));
        assert_eq!(e.log(), None);
    }
}

#[test]
fn each_refusal_at_the_edge_and_in_the_delay_with_its_code_and_no_injection() {
    let tilt = |deg: f32| {
        let h = deg.to_radians() / 2.0;
        [libm::cosf(h), libm::sinf(h), 0.0, 0.0]
    };
    let sticks = |r: f32, p: f32| Sticks { roll_norm: r, pitch_norm: p, ..CENTRE };
    let base = facts(None);
    let cases: [(u8, Facts<'_>, Facts<'_>); 9] = [
        (ST_REFUSED_AIRBORNE, Facts { airborne: false, ..base }, base),
        (ST_REFUSED_MODE, Facts { angle: false, ..base }, base),
        (ST_REFUSED_HANDS_OFF, Facts { pilot: false, ..base }, base),
        (ST_REFUSED_STICKS, Facts { sticks: sticks(0.1001, 0.0), ..base }, Facts { sticks: sticks(0.0999, -0.0999), ..base }),
        (ST_REFUSED_LEVEL, Facts { level: false, ..base }, Facts { attitude_quat: tilt(9.9), ..base }),
        (ST_REFUSED_NAV, Facts { nav_ok: false, ..base }, base),
        (ST_REFUSED_SATURATED, Facts { saturated: true, ..base }, base),
        (ST_REFUSED_BATTERY, Facts { battery_low: true, ..base }, base),
        (ST_REFUSED_BATTERY, Facts { battery_known: false, ..base }, base),
    ];
    for (st, bad, good) in cases {
        let mut e = on(AXIS_ROLL, WAVE_DOUBLET, 1.0);
        let l = flick(&mut e, bad).expect("refused at the edge");
        assert_eq!((l.ax, l.st, l.val_any), (AXIS_ROLL, st, 0.0));
        assert_eq!(injected(&e).torque_nm, [0.0; 3]);
        e.step(&bad);
        assert_eq!(e.log(), None, "one record per refusal, nothing waits");
        assert_eq!(flick(&mut e, good), None, "just inside: accepted, st {st}");
        for _ in 0..DELAY_STEPS / 2 {
            e.step(&good);
        }
        e.step(&bad);
        assert_eq!(e.log().map(|l| l.st), Some(st), "refused in the delay");
        assert_eq!(injected(&e).torque_nm, [0.0; 3]);
        for _ in 0..DELAY_STEPS * 2 {
            e.step(&good);
            assert_eq!(e.log(), None, "a refusal in the delay starts nothing later");
        }
    }
    let mut e = on(AXIS_OFF, WAVE_DOUBLET, 1.0);
    assert_eq!(flick(&mut e, base).map(|l| (l.ax, l.st)), Some((AXIS_OFF, ST_REFUSED_OFF)));
    let mut e = on(AXIS_ROLL, WAVE_DOUBLET, 1.0);
    assert_eq!(flick(&mut e, base), None);
    let low = sw(false);
    e.step(&facts(Some(&low)));
    assert_eq!(e.log().map(|l| l.st), Some(ST_SWITCH), "switch low in the delay ends it");
}

#[test]
fn each_abort_just_inside_and_outside_its_threshold() {
    let tilt = |deg: f32| {
        let h = deg.to_radians() / 2.0;
        [libm::cosf(h), 0.0, libm::sinf(h), 0.0]
    };
    let moved = |k: usize, d: f32| {
        let mut s = CENTRE;
        match k {
            0 => s.roll_norm += d,
            1 => s.pitch_norm -= d,
            2 => s.yaw_norm += d,
            _ => s.throttle_norm -= d,
        }
        s
    };
    let base = facts(None);
    let low = sw(false);
    let mut cases: Vec<(u8, Facts<'_>, Facts<'_>)> = std::vec![
        (ST_TILT, Facts { attitude_quat: tilt(10.1), ..base }, Facts { attitude_quat: tilt(9.9), ..base }),
        (ST_SATURATED, Facts { saturated: true, ..base }, base),
        (ST_MODE, Facts { angle: false, ..base }, base),
        (ST_HANDS_OFF, Facts { pilot: false, ..base }, base),
        (ST_BATTERY, Facts { battery_low: true, ..base }, base),
        (ST_NAV, Facts { nav_ok: false, ..base }, base),
        (ST_DEMAND, Facts { demand_ok: false, ..base }, base),
        (ST_SWITCH, Facts { rc: Some(&low), ..base }, base),
        (ST_LANDED, Facts { airborne: false, ..base }, base),
        (ST_TILT, Facts { attitude_quat: [f32::NAN, 0.0, 0.0, 0.0], ..base }, Facts { level: false, ..base }),
    ];
    for k in 0..4 {
        cases.push((ST_STICK, Facts { sticks: moved(k, 0.1001), ..base }, Facts { sticks: moved(k, 0.0999), ..base }));
    }
    for (st, bad, inside) in cases {
        for axis in [AXIS_ROLL, AXIS_PITCH, AXIS_YAW, AXIS_THRUST] {
            let mut e = on(axis, WAVE_CHIRP, 1.0);
            started(&mut e);
            for _ in 0..200 {
                e.step(&inside);
                assert_eq!(e.log().map(|l| l.st), Some(ST_RUNNING), "just inside st {st}");
            }
            e.step(&bad);
            assert_eq!(e.log(), Some(ExcLog { ax: axis, st, val_any: 0.0 }));
            assert_eq!(injected(&e), ThrustTorque { thrust_n: 0.0, torque_nm: [0.0; 3] }, "0 in the same step");
            e.step(&base);
            assert_eq!(e.log(), None, "exactly one end record");
            let again = flick(&mut e, base);
            if matches!(st, ST_STICK | ST_MODE | ST_SWITCH) {
                assert_eq!(again, None, "st {st} ends only that run");
            } else {
                assert_eq!(again.map(|l| (l.ax, l.st)), Some((axis, ST_REFUSED_LATCHED)), "st {st} latches");
                e.step(&Facts { armed: false, ..base });
                assert_eq!(started(&mut e).ax, axis, "the next arming starts again");
            }
        }
    }
}

#[test]
fn disarm_in_a_run_ends_it_with_one_record() {
    let mut e = on(AXIS_YAW, WAVE_DOUBLET, 1.0);
    started(&mut e);
    e.step(&Facts { armed: false, ..facts(None) });
    assert_eq!(e.log(), Some(ExcLog { ax: AXIS_YAW, st: ST_HANDS_OFF, val_any: 0.0 }));
    assert_eq!(injected(&e).torque_nm, [0.0; 3]);
    e.step(&Facts { armed: false, ..facts(None) });
    assert_eq!(e.log(), None);
}

#[test]
fn each_axis_in_order_advances_only_after_completion_wraps_and_resets_at_arming() {
    let mut e = on(AXIS_NEXT, WAVE_DOUBLET, 1.0);
    let mut seen = Vec::new();
    for k in 0..6 {
        let ax = started(&mut e).ax;
        seen.push(ax);
        if k == 1 {
            let moved = Sticks { roll_norm: 0.2, ..CENTRE };
            e.step(&Facts { sticks: moved, ..facts(None) });
            assert_eq!(e.log().map(|l| l.st), Some(ST_STICK));
        } else {
            assert_eq!(run_to_end(&mut e, facts(None)).1.st, ST_COMPLETED);
        }
    }
    assert_eq!(seen, [1, 2, 2, 3, 4, 1]);
    e.step(&Facts { armed: false, ..facts(None) });
    assert_eq!(started(&mut e).ax, AXIS_ROLL);
}

#[test]
fn amplitude_bounds_doublet_sums_to_zero_and_chirp_starts_and_ends_at_zero() {
    let table = [(AXIS_ROLL, 0.16, 0.19), (AXIS_PITCH, 0.14, 0.17), (AXIS_YAW, 0.031, 0.031), (AXIS_THRUST, 0.56, 0.56)];
    for (axis, doublet, chirp) in table {
        assert_eq!((amplitude_any(axis, WAVE_DOUBLET), amplitude_any(axis, WAVE_CHIRP)), (doublet, chirp));
        for scale in [SCALE_MIN_FRAC, 0.5, SCALE_MAX_FRAC] {
            for (wave, a) in [(WAVE_DOUBLET, doublet), (WAVE_CHIRP, chirp)] {
                let mut e = on(axis, wave, scale);
                let first = started(&mut e);
                let (mut v, end) = run_to_end(&mut e, facts(None));
                v.insert(0, first.val_any);
                assert_eq!((end.ax, end.st), (axis, ST_COMPLETED));
                let bound = a * scale;
                assert!(v.iter().all(|x| x.abs() <= bound), "axis {axis} wave {wave} scale {scale}");
                assert!(v.iter().any(|x| x.abs() >= 0.95 * bound), "the amplitude is reached");
                if wave == WAVE_DOUBLET {
                    let plus = v.iter().filter(|&&x| x == bound).count();
                    let minus = v.iter().filter(|&&x| x == -bound).count();
                    assert_eq!(plus, minus, "the doublet sums to zero");
                    let half = if axis == AXIS_THRUST { DOUBLET_THRUST_HALF_US } else { DOUBLET_TORQUE_HALF_US };
                    assert_eq!(plus, half.div_ceil(DT_US) as usize);
                    let tail = if axis == AXIS_THRUST { 0 } else { DOUBLET_TORQUE_TAIL_US / DT_US };
                    assert_eq!(v.len(), 2 * plus + tail as usize);
                } else {
                    assert_eq!(v.len(), (CHIRP_US / DT_US) as usize);
                    assert_eq!(v[0], 0.0, "the chirp starts at zero");
                    let edge = bound * DT_US as f32 * 1e-6 / CHIRP_TAPER_S;
                    assert!(v.last().unwrap().abs() <= edge, "the chirp ends at zero");
                }
            }
        }
    }
    let mut e = on(AXIS_ROLL, WAVE_DOUBLET, 1.0);
    let f = Facts { dt_us: 1_245, ..facts(None) };
    assert_eq!(flick(&mut e, f), None);
    let mut v = Vec::new();
    loop {
        e.step(&f);
        match e.log() {
            Some(l) if l.st == ST_RUNNING => v.push(l.val_any),
            Some(_) => break,
            None => {}
        }
    }
    let plus = v.iter().filter(|&&x| x > 0.0).count();
    assert_eq!(plus, v.iter().filter(|&&x| x < 0.0).count(), "803.5 Hz: as many steps down as up");
}

#[test]
fn settings_are_range_checked_and_texts_fit_a_statustext() {
    assert!(Settings::OFF.in_range());
    for (s, ok) in [
        (Settings { axis: 5, wave: 1, scale_frac: 0.25 }, true),
        (Settings { axis: 6, wave: 0, scale_frac: 1.0 }, false),
        (Settings { axis: 1, wave: 2, scale_frac: 1.0 }, false),
        (Settings { axis: 1, wave: 0, scale_frac: 0.249 }, false),
        (Settings { axis: 1, wave: 0, scale_frac: 1.001 }, false),
        (Settings { axis: 1, wave: 0, scale_frac: f32::NAN }, false),
    ] {
        assert_eq!(s.in_range(), ok, "{s:?}");
    }
    let len = |t: [u8; TEXT_LEN]| t.iter().position(|&c| c == 0).expect("ends in a 0 byte");
    for ax in 0..=5 {
        for st in (1..=13).chain(20..=29) {
            let t = text(ax, st);
            assert!(len(t) < 50 && !std::str::from_utf8(&t[..len(t)]).unwrap().contains('?'), "{ax} {st}");
        }
    }
    let on = arming_text(Settings { axis: 5, wave: 1, scale_frac: 0.25 });
    assert_eq!(&on[..len(on)], b"EXC on: each axis chirp 25%, CH7 starts");
    let on = arming_text(Settings { axis: 1, wave: 0, scale_frac: 1.0 });
    assert_eq!(&on[..len(on)], b"EXC on: roll doublet 100%, CH7 starts");
    assert_eq!(&text(1, ST_TILT)[..len(text(1, ST_TILT))], b"EXC roll aborted: tilt over 10 deg, locked");
}

struct Rig<'a> {
    f: TestFlight<'a>,
    t: u64,
}

impl Rig<'_> {
    fn step(&mut self, arm: bool, excite: bool, sticks: Sticks) -> StepOut {
        self.t += DT_US;
        self.f.step(&input(self.t, Some(sample(self.t, arm, excite, sticks))))
    }

    fn take_off(&mut self, excite: bool) {
        for _ in 0..3 {
            self.step(false, excite, Sticks { throttle_norm: 0.0, ..CENTRE });
        }
        self.step(true, excite, Sticks { throttle_norm: 0.0, ..CENTRE });
        for _ in 0..1_200 {
            self.step(true, excite, CENTRE);
        }
        assert!(self.f.airborne && self.f.sure_lifted.get(), "airborne and sure lifted");
    }
}

fn rig(cell: &Cell<NavState>) -> Rig<'_> {
    let h: &'static Handshake = std::boxed::Box::leak(std::boxed::Box::new(Handshake::new()));
    h.set_permit(true);
    let mut f = flight(cell, h, &Tuning::DEFAULT);
    f.set_battery_cell(fw_core::battery::CELL_KNOWN_OK);
    Rig { f, t: 1_000_000 }
}

fn block(out: &StepOut) -> Vec<u8> {
    let mut b = [0u8; 400];
    let n = encode_step(out, &mut b);
    b[..n].to_vec()
}

#[test]
fn with_no_flick_every_setting_gives_the_same_steps_and_records_as_no_generator_setting() {
    let cell = Cell::new(nav_at(0.0, ANGLE));
    let run = |setting: Option<Settings>, excite: bool| {
        let mut r = rig(&cell);
        if let Some(s) = setting {
            assert!(r.f.set_excitation(s));
        }
        let mut outs = Vec::new();
        r.take_off(excite);
        for k in 0..48_000 {
            let o = r.step(true, excite, CENTRE);
            assert_eq!(r.f.excitation_log(), None, "no record at step {k}");
            if k % 7 == 0 {
                outs.push((o, block(&o)));
            }
        }
        outs
    };
    let none = run(None, false);
    for axis in 0..=5 {
        for excite in [false, true] {
            assert!(run(Some(Settings { axis, wave: 1, scale_frac: 1.0 }), excite) == none, "axis {axis} switch {excite}");
        }
    }
}

#[test]
fn the_injection_reaches_only_the_allocator_and_the_detectors_see_the_uninjected_demand() {
    for axis in [AXIS_ROLL, AXIS_PITCH, AXIS_YAW, AXIS_THRUST] {
        let cell = Cell::new(nav_at(0.0, ANGLE));
        let (mut a, mut b) = (rig(&cell), rig(&cell));
        assert!(b.f.set_excitation(Settings { axis, wave: WAVE_CHIRP, scale_frac: 1.0 }));
        a.take_off(false);
        b.take_off(false);
        let mut alloc = CardAllocator::new();
        let (mut running, mut moved) = (0, 0);
        for k in 0..4_000 {
            let sw = k >= 10;
            let (oa, ob) = (a.step(true, sw, CENTRE), b.step(true, sw, CENTRE));
            assert_eq!(oa.demand, ob.demand, "the demand is uninjected");
            assert_eq!((oa.setpoint, oa.rate, oa.mode), (ob.setpoint, ob.rate, ob.mode));
            assert_eq!((a.f.airborne, a.f.lifted, a.f.hover_n.to_bits(), a.f.hover_us), (b.f.airborne, b.f.lifted, b.f.hover_n.to_bits(), b.f.hover_us));
            assert_eq!((a.f.crash, a.f.still_us, a.f.low_us), (b.f.crash, b.f.still_us, b.f.low_us));
            let d = ob.demand.unwrap();
            match b.f.excitation_log() {
                Some(l) if l.st == ST_RUNNING => {
                    running += 1;
                    let mut e = d;
                    match axis {
                        AXIS_THRUST => e.thrust_n += l.val_any,
                        _ => e.torque_nm[usize::from(axis - 1)] += l.val_any,
                    }
                    assert_eq!(ob.allocation, Some(alloc.allocate(&e)));
                    moved += usize::from(ob.allocation != oa.allocation);
                }
                l => {
                    assert!(l.is_none_or(|l| l.st == ST_COMPLETED), "{l:?}");
                    assert_eq!(ob.allocation, oa.allocation);
                }
            }
        }
        assert_eq!(running, (CHIRP_US / DT_US) as usize, "one whole run, axis {axis}");
        assert!(moved > running / 2, "the motors see it, axis {axis}: {moved} of {running}");
    }
}

#[test]
fn a_setting_changed_while_armed_applies_at_the_next_arming() {
    let cell = Cell::new(nav_at(0.0, ANGLE));
    let mut r = rig(&cell);
    assert!(r.f.set_excitation(Settings { axis: AXIS_ROLL, wave: WAVE_DOUBLET, scale_frac: 1.0 }));
    assert!(!r.f.set_excitation(Settings { axis: 7, wave: 0, scale_frac: 1.0 }));
    r.take_off(false);
    assert!(r.f.set_excitation(Settings { axis: AXIS_YAW, wave: WAVE_CHIRP, scale_frac: 0.5 }));
    assert_eq!(r.f.excitation_in_force().axis, AXIS_ROLL);
    r.step(true, true, CENTRE);
    let mut first = None;
    for _ in 0..DELAY_STEPS + 2 {
        r.step(true, true, CENTRE);
        first = first.or(r.f.excitation_log());
    }
    assert_eq!(first, Some(ExcLog { ax: AXIS_ROLL, st: ST_RUNNING, val_any: 0.16 }));
    for _ in 0..20 {
        r.step(false, false, Sticks { throttle_norm: 0.0, ..CENTRE });
    }
    assert_eq!(r.f.excitation_in_force(), Settings { axis: AXIS_YAW, wave: WAVE_CHIRP, scale_frac: 0.5 });
}

#[test]
fn a_sample_the_gate_refuses_never_triggers() {
    let cell = Cell::new(nav_at(0.0, ANGLE));
    let mut r = rig(&cell);
    assert!(r.f.set_excitation(Settings { axis: AXIS_ROLL, wave: WAVE_DOUBLET, scale_frac: 1.0 }));
    r.take_off(false);
    for k in 0..2_000 {
        r.t += DT_US;
        let mut s = sample(r.t, true, k % 400 > 200, CENTRE);
        s.source = RcSource::Receiver;
        if k % 2 == 0 {
            r.f.step(&input(r.t, Some(s)));
        } else {
            r.f.step(&input(r.t, None));
        }
        assert_eq!(r.f.excitation_log(), None);
    }
}

#[test]
fn level_permission_follows_the_hover_gate() {
    for (deg, st) in [(4.9f32, None), (5.1, Some(ST_REFUSED_LEVEL))] {
        let cell = Cell::new(nav_at(0.0, ANGLE));
        let mut r = rig(&cell);
        assert!(r.f.set_excitation(Settings { axis: AXIS_ROLL, wave: WAVE_DOUBLET, scale_frac: 1.0 }));
        r.take_off(false);
        let h = deg.to_radians() / 2.0;
        cell.set(NavState { attitude_quat: [libm::cosf(h), libm::sinf(h), 0.0, 0.0], ..nav_at(0.0, ANGLE) });
        r.step(true, true, CENTRE);
        assert_eq!(r.f.excitation_log().map(|l| l.st), st, "{deg} deg");
    }
}

#[test]
fn battery_low_critical_or_unknown_refuses_at_the_edge_and_in_the_delay_and_low_or_critical_latch_in_the_run() {
    use fw_core::battery::{CELL_KNOWN_OK, Level};
    let low = Level::Low as u8 | CELL_KNOWN_OK;
    let critical = Level::Critical as u8;
    for bad in [low, critical, 0u8] {
        for at in [0usize, DELAY_STEPS / 2, DELAY_STEPS + 100] {
            let cell = Cell::new(nav_at(0.0, ANGLE));
            let mut r = rig(&cell);
            assert!(r.f.set_excitation(Settings { axis: AXIS_ROLL, wave: WAVE_CHIRP, scale_frac: 1.0 }));
            r.take_off(false);
            let mut logs = Vec::new();
            for k in 0..=at {
                if k == at {
                    r.f.set_battery_cell(bad);
                }
                r.step(true, true, CENTRE);
                logs.extend(r.f.excitation_log());
            }
            let last = *logs.last().expect("a record");
            let want = match (at > DELAY_STEPS, bad) {
                (true, 0) => ST_RUNNING,
                (true, _) => ST_BATTERY,
                (false, _) => ST_REFUSED_BATTERY,
            };
            assert_eq!((last.ax, last.st), (AXIS_ROLL, want), "cell {bad} at step {at}");
            if want != ST_RUNNING {
                assert_eq!(last.val_any, 0.0);
                assert_eq!(logs.iter().filter(|l| l.st != ST_RUNNING).count(), 1, "one record");
            }
            r.f.set_battery_cell(CELL_KNOWN_OK);
            r.step(true, false, CENTRE);
            let ended = r.f.excitation_log().map(|l| l.st);
            r.step(true, true, CENTRE);
            let again = r.f.excitation_log().map(|l| l.st);
            match want {
                ST_BATTERY => assert_eq!((ended, again), (None, Some(ST_REFUSED_LATCHED)), "low and critical latch"),
                ST_RUNNING => assert_eq!((ended, again), (Some(ST_SWITCH), None), "unknown in a run does not abort"),
                _ => assert_eq!((ended, again), (None, None), "a refusal latches nothing"),
            }
        }
    }
}

#[test]
fn a_non_finite_or_zero_attitude_counts_as_tilted_whatever_nav_ok_says() {
    let bad = [[0.0; 4], [f32::NAN, 0.0, 0.0, 0.0], [f32::INFINITY, 0.0, 0.0, 0.0], [1.0, f32::INFINITY, 0.0, 0.0]];
    for q in bad {
        assert!(tilted(q), "{q:?}");
        for nav_ok in [true, false] {
            let mut e = on(AXIS_ROLL, WAVE_DOUBLET, 1.0);
            started(&mut e);
            e.step(&Facts { attitude_quat: q, nav_ok, ..facts(None) });
            assert_eq!(e.log().map(|l| l.st), Some(ST_TILT), "{q:?} nav_ok {nav_ok}");
            assert_eq!(injected(&e).torque_nm, [0.0; 3]);
        }
        let mut e = on(AXIS_ROLL, WAVE_DOUBLET, 1.0);
        assert_eq!(flick(&mut e, Facts { attitude_quat: q, ..facts(None) }).map(|l| l.st), Some(ST_REFUSED_LEVEL));
    }
    assert!(!tilted([2.0, 0.0, 0.0, 0.0]), "an unnormalised level quaternion is level");
}

#[test]
fn a_zero_step_time_cannot_hold_a_delay_or_a_run_open() {
    let stuck = Facts { dt_us: 0, ..facts(None) };
    let mut e = on(AXIS_ROLL, WAVE_DOUBLET, 1.0);
    assert_eq!(flick(&mut e, stuck), None);
    for _ in 0..DELAY_STEPS_MAX {
        e.step(&stuck);
        assert_eq!(e.log(), None);
    }
    e.step(&stuck);
    assert_eq!(e.log().map(|l| l.st), Some(ST_STALLED));
    let mut e = on(AXIS_ROLL, WAVE_DOUBLET, 1.0);
    started(&mut e);
    for _ in 1..RUN_STEPS_MAX {
        e.step(&stuck);
        assert_eq!(e.log().map(|l| l.st), Some(ST_RUNNING));
    }
    e.step(&stuck);
    assert_eq!(e.log(), Some(ExcLog { ax: AXIS_ROLL, st: ST_STALLED, val_any: 0.0 }));
    assert_eq!(injected(&e).torque_nm, [0.0; 3]);
    assert_eq!(flick(&mut e, facts(None)).map(|l| l.st), Some(ST_REFUSED_LATCHED));
    assert!(RUN_STEPS_MAX as u64 * 250 > CHIRP_US && DELAY_STEPS_MAX as u64 * 125 >= SURE_LIFTED_US, "4 kHz runs and 8 kHz delays still finish");
}

fn twins(cell: &Cell<NavState>, s: Settings) -> (Rig<'_>, Rig<'_>) {
    let (mut a, mut b) = (rig(cell), rig(cell));
    assert!(b.f.set_excitation(s));
    a.take_off(false);
    b.take_off(false);
    (a, b)
}

fn same_detectors(a: &Rig<'_>, b: &Rig<'_>, k: usize) {
    assert_eq!(
        (a.f.airborne, a.f.lifted, a.f.sure_lifted.get(), a.f.hover_n.to_bits(), a.f.hover_us, a.f.crash),
        (b.f.airborne, b.f.lifted, b.f.sure_lifted.get(), b.f.hover_n.to_bits(), b.f.hover_us, b.f.crash),
        "step {k}"
    );
}

#[test]
fn a_thrust_run_crossing_the_detector_thresholds_leaves_every_detector_as_its_twin() {
    let doublet = Settings { axis: AXIS_THRUST, wave: WAVE_DOUBLET, scale_frac: 1.0 };
    let amp = amplitude_any(AXIS_THRUST, WAVE_DOUBLET);
    for pick in 0..4 {
        let cell = Cell::new(nav_at(0.0, ALTITUDE));
        let (mut a, mut b) = twins(&cell, doublet);
        let ever = EVER_AIRBORNE_G * a.f.mass_ref() * GRAVITY_MPS2;
        let ground = a.f.ground_thrust_n;
        let thrust = [ever - amp / 2.0, ever + amp / 2.0, ground - amp / 2.0, ground + amp / 2.0][pick];
        let sticks = Sticks { throttle_norm: a.f.shaper.throttle_for(thrust), ..CENTRE };
        let (mut running, mut crossed, hover_us) = (0, 0, a.f.hover_us);
        for k in 0..2_400 {
            let sw = k >= 400;
            let (oa, ob) = (a.step(true, sw, sticks), b.step(true, sw, sticks));
            assert_eq!(oa.demand, ob.demand);
            assert_eq!((a.f.low_us, a.f.still_us), (b.f.low_us, b.f.still_us), "step {k}");
            same_detectors(&a, &b, k);
            if let Some(l) = b.f.excitation_log().filter(|l| l.st == ST_RUNNING) {
                running += 1;
                let d = ob.demand.unwrap().thrust_n;
                crossed += [ever, ground].iter().filter(|&&x| (d < x) != (d + l.val_any < x)).count();
            }
        }
        assert_eq!(running, (2 * DOUBLET_THRUST_HALF_US / DT_US) as usize, "pick {pick}: one whole run");
        assert!(crossed > 0, "pick {pick}: the injected thrust crosses a threshold the demand does not");
        assert!(a.f.hover_us > hover_us, "pick {pick}: hover learning ran during the run");
    }
}

#[test]
fn excitation_alone_at_the_floor_shows_the_detectors_at_most_one_step_and_a_real_landing_is_seen_as_without_it() {
    let doublet = Settings { axis: AXIS_THRUST, wave: WAVE_DOUBLET, scale_frac: 1.0 };
    let amp = amplitude_any(AXIS_THRUST, WAVE_DOUBLET);
    let cell = Cell::new(nav_at(0.0, ANGLE));
    let (mut a, mut b) = twins(&cell, doublet);
    let sticks = Sticks { throttle_norm: a.f.shaper.throttle_for(a.f.floor_n + amp / 2.0), ..CENTRE };
    let mut ends = Vec::new();
    for k in 0..3_000 {
        let sw = k >= 400;
        let oa = a.step(true, sw, sticks);
        b.step(true, sw, sticks);
        assert!(!oa.allocation.unwrap().saturation.thrust_low, "the controller alone stays above the floor");
        assert!(b.f.low_us <= a.f.low_us + DT_US && b.f.still_us <= a.f.still_us + DT_US, "step {k}");
        assert!(b.f.airborne, "step {k}");
        ends.extend(b.f.excitation_log().filter(|l| l.st != ST_RUNNING).map(|l| l.st));
    }
    assert_eq!(ends, [ST_SATURATED], "the excitation alone reached the floor and the run ended latched");
    let (mut a, mut b) = twins(&cell, doublet);
    let (mut fell, mut ends) = ([None, None], Vec::new());
    for k in 0..3_000 {
        let sticks = if k >= 600 { Sticks { throttle_norm: 0.0, ..CENTRE } } else { CENTRE };
        let sw = k >= 100;
        a.step(true, sw, sticks);
        b.step(true, sw, sticks);
        for (i, r) in [&a, &b].iter().enumerate() {
            if !r.f.airborne && fell[i].is_none() {
                fell[i] = Some(k);
            }
        }
        ends.extend(b.f.excitation_log().filter(|l| l.st != ST_RUNNING).map(|l| l.st));
    }
    assert_eq!(ends, [ST_STICK], "the run was active when the throttle was cut");
    assert!(fell[0].is_some() && fell[0] == fell[1], "landing seen at the same step: {fell:?}");
}
