extern crate std;

use super::althold_tests::{ALTITUDE, ANGLE, DT_US, TestFlight, flight, input, nav_at};
use super::*;
use crate::gate::{ArmNote, FALL_SETTLE_US, FallNote, FallOff, RESTART_WINDOW_US, Refusal};
use crate::hands_off::Reason;
use core::cell::Cell;
use fw_core::rc::RcSource;
use std::vec::Vec;

const REST: [f32; 3] = [0.0, 0.0, -GRAVITY_MPS2];

const NE_ALTITUDE: Valid = Valid { position_ne: true, ..ALTITUDE };

const STOP_D: f32 = -7.3;

fn handshake() -> &'static Handshake {
    let h: &'static Handshake = std::boxed::Box::leak(std::boxed::Box::new(Handshake::new()));
    h.set_permit(true);
    h
}

fn band(k: u64) -> [f32; 3] {
    let frac = (k as f32 * 0.618_034) % 1.0;
    [0.05, 0.0, -(0.3 + 1.3 * frac)]
}

fn g_frac(x: f32) -> [f32; 3] {
    [0.0, 0.0, -x * GRAVITY_MPS2]
}

struct Rig {
    f: TestFlight<'static>,
    cell: &'static Cell<NavState>,
    t: u64,
    source: RcSource,
    mission: bool,
    switch6: Switch3,
    valid: Valid,
}

impl Rig {
    fn new(source: RcSource, switch6: Switch3, valid: Valid) -> Rig {
        let cell: &'static Cell<NavState> = std::boxed::Box::leak(std::boxed::Box::new(Cell::new(nav_at(0.0, valid))));
        let f = flight(cell, handshake(), &Tuning::DEFAULT);
        Rig { f, cell, t: 1_000_000, source, mission: false, switch6, valid }
    }

    fn nav(&self, down_m: f32, v_d: f32) {
        let mut n = nav_at(down_m, self.valid);
        n.velocity_mps[2] = v_d;
        self.cell.set(n);
    }

    fn step_at(&mut self, t: u64, arm: Option<bool>, throttle: f32, f_ms2: [f32; 3]) -> StepOut {
        self.t = t;
        let rc = arm.map(|arm| RcSample {
            sticks: Sticks { roll_norm: 0.0, pitch_norm: 0.0, throttle_norm: throttle, yaw_norm: 0.0 },
            arm,
            switch6: self.switch6,
            source: self.source,
            mission: self.mission,
            excite: false,
            t_us: t,
        });
        let mut i = input(t, rc);
        i.sensors.imu1.reading.accel_mps2 = f_ms2;
        self.f.step(&i)
    }

    fn step(&mut self, arm: Option<bool>, throttle: f32, f_ms2: [f32; 3]) -> StepOut {
        self.step_at(self.t + DT_US, arm, throttle, f_ms2)
    }

    fn hover(&mut self) {
        self.nav(STOP_D, 0.0);
        self.step(Some(false), 0.0, REST);
        self.step(Some(true), 0.0, REST);
        assert!(self.f.gate.armed(), "armed");
        self.f.airborne_forced = true;
        for k in 0..1_600 {
            assert!(self.step((k % 8 == 0).then_some(true), 0.6, REST).armed);
        }
        self.f.airborne_forced = false;
        assert!(self.f.airborne && self.f.hands_off.ever_airborne());
        assert_eq!(self.f.hands_off_state(), State::Pilot);
    }

    fn stop(&mut self) -> u64 {
        let o = self.step(Some(false), 0.6, REST);
        assert!(!o.armed && o.motors.throttles().is_none(), "the STOP stops the motors");
        assert_eq!(self.f.hands_off_state(), State::Stop);
        self.t
    }

    fn fall(&mut self, stop: u64, n: u64, throttle: f32, f: impl Fn(u64) -> [f32; 3]) -> Vec<(u64, FallNote)> {
        let mut notes = Vec::new();
        for _ in 0..n {
            let k = (self.t + DT_US - stop) / DT_US;
            self.fall_nav(stop, self.t + DT_US);
            let o = self.step((k % 8 == 0).then_some(false), throttle, f(k));
            assert!(!o.armed && o.motors.throttles().is_none());
            assert_eq!(self.f.arm_note(), None);
            if let Some(note) = self.f.fall_note() {
                notes.push((k, note));
            }
        }
        notes
    }

    fn fall_nav(&self, stop: u64, t: u64) {
        let s = (t - stop) as f32 * 1e-6;
        self.nav(STOP_D + 0.5 * GRAVITY_MPS2 * s * s, GRAVITY_MPS2 * s);
    }

    fn on_at(&mut self, stop: u64, t: u64, throttle: f32, f_ms2: [f32; 3]) -> StepOut {
        self.fall_nav(stop, t);
        self.step_at(t, Some(true), throttle, f_ms2)
    }
}

fn after(stop: u64, ms: u64) -> u64 {
    stop + ms * 1_000
}

const SETTLED: u64 = FALL_SETTLE_US / DT_US + 1;

fn steps_to(ms: u64) -> u64 {
    ms * 1_000 / DT_US - 1
}

#[test]
fn log_346_trace_restarts_at_0_63_s_into_altitude_with_no_home() {
    for switch6 in [Switch3::Low, Switch3::High] {
        let mut r = Rig::new(RcSource::Receiver, switch6, NE_ALTITUDE);
        r.hover();
        let home_before = r.f.hands_off.home();
        assert!(home_before.is_some(), "the flight's own home");
        let stop = r.stop();
        assert_eq!(r.f.hands_off_reason(), Some(Reason::ArmMsOff));
        let notes = r.fall(stop, steps_to(630), 0.74, band);
        assert_eq!(notes, [(SETTLED, FallNote::On)], "{switch6:?}");
        let edge = after(stop, 630);
        let o = r.on_at(stop, edge, 0.74, band(504));
        assert!(o.armed && o.motors.throttles().is_some(), "{switch6:?}: the edge restarts");
        let [x, _, z] = band(504);
        let f_x100 = (libm::sqrtf(x * x + z * z) * 100.0 + 0.5) as u32;
        assert_eq!(r.f.arm_note(), Some(ArmNote::Restart { t_ms: 630, f_x100, thr_x100: 74 }));
        let mg = crate::RIG_MASS_KG * GRAVITY_MPS2;
        for k in 1..=80u64 {
            r.fall_nav(stop, r.t + DT_US);
            let o = r.step((k % 8 == 0).then_some(true), 0.74, band(504 + k));
            assert!(o.armed && o.motors.throttles().is_some(), "{switch6:?} step {k}");
            assert_eq!(o.mode, Mode::Altitude, "{switch6:?} step {k}");
            assert!(o.demand.is_ok_and(|d| d.thrust_n > mg), "{switch6:?} step {k}: {:?}", o.demand);
            assert_eq!(r.f.hands_off_state(), State::Pilot);
            assert_eq!(r.f.hands_off.home(), None, "{switch6:?} step {k}: no home on a restart arming");
        }
        assert_eq!(r.f.hands_off_reason(), Some(Reason::Armed));
    }
}

#[test]
fn the_restart_altitude_needs_coverage_and_a_mode_switch_change_cancels_it() {
    let mut r = Rig::new(RcSource::Crsf, Switch3::Low, ANGLE);
    r.hover();
    let stop = r.stop();
    r.fall(stop, steps_to(400), 0.74, band);
    assert!(r.on_at(stop, after(stop, 400), 0.74, band(320)).armed);
    for _ in 0..20 {
        assert_eq!(r.step(Some(true), 0.74, band(0)).mode, Mode::Angle);
    }
    let mut r = Rig::new(RcSource::Crsf, Switch3::Low, ALTITUDE);
    r.hover();
    let stop = r.stop();
    assert_eq!(r.f.hands_off_reason(), Some(Reason::ArmOff));
    r.fall(stop, steps_to(400), 0.74, band);
    assert!(r.on_at(stop, after(stop, 400), 0.74, band(320)).armed);
    for _ in 0..20 {
        let o = r.step(Some(true), 0.74, band(0));
        assert_eq!((o.selected, o.mode), (Mode::Angle, Mode::Altitude));
    }
    r.switch6 = Switch3::Middle;
    assert_eq!(r.step(Some(true), 0.74, band(0)).mode, Mode::Altitude);
    r.switch6 = Switch3::Low;
    for _ in 0..20 {
        let o = r.step(Some(true), 0.74, band(0));
        assert!(o.armed);
        assert_eq!((o.selected, o.mode), (Mode::Angle, Mode::Angle), "cancelled");
    }
}

#[cfg(not(feature = "restart-bench"))]
#[test]
fn a_ground_stop_then_free_fall_is_refused() {
    let mut r = Rig::new(RcSource::Crsf, Switch3::Low, ALTITUDE);
    r.step(Some(false), 0.0, REST);
    r.step(Some(true), 0.0, REST);
    for k in 0..400 {
        r.step((k % 8 == 0).then_some(true), 0.8, REST);
    }
    assert!(r.f.airborne && r.f.hands_off.ever_airborne(), "lifted");
    for k in 0..2_400 {
        r.step((k % 8 == 0).then_some(true), 0.0, REST);
    }
    assert!(!r.f.airborne && r.f.hands_off.ever_airborne() && r.f.still_us >= Tuning::DEFAULT.land_detect_us, "landed");
    let o = r.step(Some(false), 0.0, REST);
    assert!(!o.armed);
    assert_eq!(r.f.hands_off_reason(), Some(Reason::ArmOff));
    assert_eq!(r.f.fall_note(), Some(FallNote::Off(FallOff::Ground)));
    let stop = r.t;
    let notes = r.fall(stop, steps_to(630), 0.74, |_| g_frac(0.05));
    assert!(notes.is_empty(), "{notes:?}");
    let o = r.on_at(stop, after(stop, 630), 0.74, g_frac(0.05));
    assert!(!o.armed && o.motors.throttles().is_none(), "ground STOP: no restart");
    assert_eq!(r.f.arm_note(), Some(ArmNote::Refused(Refusal::Thr)));
}

#[cfg(not(feature = "restart-bench"))]
#[test]
fn one_sample_at_or_above_0_25_g_after_the_latch_clears_it_for_good() {
    for (at, bump, restarts) in [(200u64, 0.26f32, false), (200, 0.24, true), (SETTLED - 1, 0.26, true)] {
        let mut r = Rig::new(RcSource::Crsf, Switch3::Low, ALTITUDE);
        r.hover();
        let stop = r.stop();
        let notes = r.fall(stop, steps_to(630), 0.74, |k| if k == at { g_frac(bump) } else { g_frac(0.05) });
        let o = r.on_at(stop, after(stop, 630), 0.74, g_frac(0.05));
        assert_eq!(o.armed, restarts, "bump {bump} at step {at}");
        if restarts {
            assert_eq!(notes, [(SETTLED, FallNote::On)]);
            assert!(matches!(r.f.arm_note(), Some(ArmNote::Restart { .. })));
        } else {
            assert_eq!(notes, [(SETTLED, FallNote::On), (at, FallNote::Off(FallOff::Impact))]);
            assert_eq!(r.f.arm_note(), Some(ArmNote::Refused(Refusal::Thr)));
        }
    }
}

#[test]
fn the_restart_window_ends_5_s_after_the_stop() {
    assert_eq!(RESTART_WINDOW_US, 5_000_000);
    for (edge_us, restarts) in [(5_000_000u64, true), (5_001_000, false)] {
        let mut r = Rig::new(RcSource::Crsf, Switch3::Low, ALTITUDE);
        r.hover();
        let stop = r.stop();
        let notes = r.fall(stop, steps_to(5_000), 0.74, |_| g_frac(0.05));
        assert_eq!(notes, [(SETTLED, FallNote::On)]);
        if !restarts {
            r.fall_nav(stop, stop + 5_000_500);
            r.step_at(stop + 5_000_500, None, 0.74, g_frac(0.05));
            assert_eq!(r.f.fall_note(), Some(FallNote::Off(FallOff::Late)));
        }
        let o = r.on_at(stop, stop + edge_us, 0.74, g_frac(0.05));
        assert_eq!(o.armed, restarts, "edge at {edge_us} us");
        if !restarts {
            assert_eq!(r.f.arm_note(), Some(ArmNote::Refused(Refusal::Thr)));
        }
    }
}

#[cfg(not(feature = "restart-bench"))]
#[test]
fn a_non_finite_sample_clears_the_latch_for_good() {
    let mut r = Rig::new(RcSource::Crsf, Switch3::Low, ALTITUDE);
    r.hover();
    let stop = r.stop();
    let notes = r.fall(stop, steps_to(630), 0.74, |k| if k == 160 { [0.0, 0.0, f32::NAN] } else { g_frac(0.05) });
    assert_eq!(notes, [(SETTLED, FallNote::On), (160, FallNote::Off(FallOff::NotFinite))]);
    let o = r.on_at(stop, after(stop, 630), 0.74, g_frac(0.05));
    assert!(!o.armed);
    assert_eq!(r.f.arm_note(), Some(ArmNote::Refused(Refusal::Thr)));
}

#[test]
fn no_tilt_on_the_edge_is_refused_and_a_new_cycle_restarts() {
    let mut r = Rig::new(RcSource::Crsf, Switch3::Low, ALTITUDE);
    r.hover();
    let stop = r.stop();
    r.fall(stop, steps_to(630), 0.74, |_| g_frac(0.05));
    r.valid = Valid { tilt: false, ..ALTITUDE };
    let o = r.on_at(stop, after(stop, 630), 0.74, g_frac(0.05));
    assert!(!o.armed);
    assert_eq!(r.f.arm_note(), Some(ArmNote::Refused(Refusal::Tilt)));
    r.valid = ALTITUDE;
    let o = r.on_at(stop, after(stop, 640), 0.74, g_frac(0.05));
    assert!(!o.armed, "switch still on: no cycle");
    assert_eq!(r.f.arm_note(), None);
    r.fall_nav(stop, after(stop, 650));
    r.step_at(after(stop, 650), Some(false), 0.74, g_frac(0.05));
    let o = r.on_at(stop, after(stop, 660), 0.74, g_frac(0.05));
    assert!(o.armed);
    assert!(matches!(r.f.arm_note(), Some(ArmNote::Restart { t_ms: 660, .. })));
}

#[test]
fn a_receiver_report_with_the_mission_switch_on_is_refused() {
    let mut r = Rig::new(RcSource::Receiver, Switch3::High, ALTITUDE);
    r.hover();
    let stop = r.stop();
    assert_eq!(r.f.hands_off_reason(), Some(Reason::ArmMsOff));
    r.fall(stop, steps_to(630), 0.74, band);
    r.mission = true;
    let o = r.on_at(stop, after(stop, 630), 0.74, band(504));
    assert!(!o.armed);
    assert_eq!(r.f.arm_note(), Some(ArmNote::Refused(Refusal::Ms)));
}

#[cfg(not(feature = "restart-bench"))]
fn raw_346(switch6: Switch3, settle_off: bool) -> (StepOut, Vec<(u64, FallNote)>, Rig, u64) {
    const STOP_T: u64 = 621_167_991;
    const EDGE_T: u64 = 621_797_555;
    let rows: Vec<(u64, [f32; 3])> = include_str!("../../../../testdata/log346_imu1.csv")
        .lines()
        .filter(|l| !l.starts_with('#'))
        .map(|l| {
            let v: Vec<&str> = l.split(',').collect();
            (v[0].parse().unwrap(), [v[1].parse().unwrap(), v[2].parse().unwrap(), v[3].parse().unwrap()])
        })
        .collect();
    let mut r = Rig::new(RcSource::Receiver, switch6, NE_ALTITUDE);
    r.f.gate.settle_off = settle_off;
    r.hover();
    let off = rows[0].0 - (r.t + DT_US);
    let stop = STOP_T - off;
    let (mut edge, mut notes) = (None, Vec::new());
    for &(ts, f_ms2) in rows.iter().filter(|(ts, _)| *ts <= EDGE_T) {
        let t = ts - off;
        let rc = (ts == STOP_T || ts == EDGE_T || (ts / 1_000) % 10 == 0).then_some(ts < STOP_T || ts >= EDGE_T);
        if ts > STOP_T {
            r.fall_nav(stop, t);
        }
        let o = r.step_at(t, rc, if ts >= EDGE_T { 0.741 } else { 0.6 }, f_ms2);
        if ts == STOP_T {
            assert!(!o.armed);
            assert_eq!(r.f.hands_off_reason(), Some(Reason::ArmMsOff));
        }
        if let Some(n) = r.f.fall_note() {
            notes.push((ts, n));
        }
        if ts == EDGE_T {
            edge = Some(o);
        }
    }
    (edge.expect("the edge step"), notes, r, stop)
}

#[cfg(not(feature = "restart-bench"))]
#[test]
fn raw_log_346_replay_restarts() {
    for switch6 in [Switch3::Low, Switch3::High] {
        let (o, notes, mut r, stop) = raw_346(switch6, false);
        assert_eq!(notes, [(621_318_540, FallNote::On)], "{switch6:?}");
        assert!(o.armed && o.motors.throttles().is_some(), "{switch6:?}: restart");
        assert!(matches!(r.f.arm_note(), Some(ArmNote::Restart { t_ms: 629, thr_x100: 74, .. })), "{:?}", r.f.arm_note());
        let mg = crate::RIG_MASS_KG * GRAVITY_MPS2;
        for k in 1..=80u64 {
            r.fall_nav(stop, r.t + DT_US);
            let o = r.step((k % 8 == 0).then_some(true), 0.741, band(k));
            assert!(o.armed && o.motors.throttles().is_some(), "{switch6:?} step {k}");
            assert_eq!(o.mode, Mode::Altitude, "{switch6:?} step {k}");
            assert!(o.demand.is_ok_and(|d| d.thrust_n > mg), "{switch6:?} step {k}: {:?}", o.demand);
            assert_eq!(r.f.hands_off.home(), None, "{switch6:?} step {k}");
        }
        assert_eq!(r.f.hands_off_state(), State::Pilot);
    }
    let (o, notes, r, _) = raw_346(Switch3::High, true);
    assert_eq!(notes, [(621_194_127, FallNote::On), (621_195_364, FallNote::Off(FallOff::Impact))]);
    assert!(!o.armed && o.motors.throttles().is_none(), "control: settle 0 is refused");
    assert_eq!(r.f.arm_note(), Some(ArmNote::Refused(Refusal::Thr)));
}

#[test]
fn a_low_throttle_rearm_while_falling_is_a_restart_arming() {
    let mut r = Rig::new(RcSource::Crsf, Switch3::Low, NE_ALTITUDE);
    r.hover();
    let stop = r.stop();
    r.fall(stop, steps_to(630), 0.05, band);
    let o = r.on_at(stop, after(stop, 630), 0.05, band(504));
    assert!(o.armed);
    assert!(matches!(r.f.arm_note(), Some(ArmNote::Restart { t_ms: 630, thr_x100: 5, .. })));
    for k in 1..=40u64 {
        r.fall_nav(stop, r.t + DT_US);
        let o = r.step((k % 8 == 0).then_some(true), 0.05, band(k));
        assert_eq!((o.selected, o.mode), (Mode::Angle, Mode::Altitude), "step {k}");
        assert_eq!(r.f.hands_off.home(), None, "step {k}");
    }
}

#[test]
fn throttle_high_without_an_in_air_stop_is_refused() {
    let mut r = Rig::new(RcSource::Crsf, Switch3::Low, ALTITUDE);
    for k in 0..800 {
        r.step((k % 8 == 0).then_some(false), 0.74, g_frac(0.05));
    }
    let o = r.step(Some(true), 0.74, g_frac(0.05));
    assert!(!o.armed && o.motors.throttles().is_none());
    assert_eq!(r.f.arm_note(), Some(ArmNote::Refused(Refusal::Thr)));
    assert_eq!(r.f.fall_note(), None);
}

#[test]
fn restart_msg_texts() {
    let text = |m: &[u8]| std::string::String::from_utf8(m.iter().copied().take_while(|&b| b != 0).collect()).unwrap();
    assert_eq!(text(&arm_msg(ArmNote::Refused(Refusal::Thr))), "ARM no thr");
    assert_eq!(text(&arm_msg(ArmNote::Refused(Refusal::Busy))), "ARM no busy");
    assert_eq!(text(&arm_msg(ArmNote::Restart { t_ms: 630, f_x100: 95, thr_x100: 74 })), "ARM fall t=630 f=95 thr=74");
    let max = arm_msg(ArmNote::Restart { t_ms: u32::MAX, f_x100: u32::MAX, thr_x100: u32::MAX });
    assert_eq!(text(&max), "ARM fall t=4294967295 f=4294967295 thr=4294967295");
    assert_eq!(text(&fall_msg(FallNote::On)), "FALL on");
    let offs = [(FallOff::Ground, "ground"), (FallOff::Late, "late"), (FallOff::Impact, "impact"), (FallOff::NotFinite, "f")];
    for (why, token) in offs {
        assert_eq!(text(&fall_msg(FallNote::Off(why))), std::format!("FALL off {token}"));
    }
}

#[cfg(feature = "restart-bench")]
fn ground_stop() -> (Rig, u64) {
    let mut r = Rig::new(RcSource::Crsf, Switch3::Low, ALTITUDE);
    r.step(Some(false), 0.0, REST);
    r.step(Some(true), 0.0, REST);
    for k in 0..400 {
        r.step((k % 8 == 0).then_some(true), 0.8, REST);
    }
    for k in 0..2_400 {
        r.step((k % 8 == 0).then_some(true), 0.0, REST);
    }
    assert!(!r.f.airborne && r.f.hands_off.ever_airborne() && r.f.still_us >= Tuning::DEFAULT.land_detect_us, "landed");
    let o = r.step(Some(false), 0.0, REST);
    assert!(!o.armed);
    let t = r.t;
    (r, t)
}

#[cfg(feature = "restart-bench")]
#[test]
fn a_bench_ground_stop_opens_the_restart_window() {
    let (mut r, stop) = ground_stop();
    assert_eq!(r.f.fall_note(), None);
    let notes = r.fall(stop, steps_to(630), 0.74, |_| g_frac(0.05));
    assert_eq!(notes, [(SETTLED, FallNote::On)]);
}

#[cfg(feature = "restart-bench")]
#[test]
fn a_bench_arm_on_within_the_window_restarts_the_motors_without_free_fall() {
    let (mut r, stop) = ground_stop();
    r.fall(stop, steps_to(630), 0.74, |_| REST);
    let o = r.on_at(stop, after(stop, 630), 0.74, REST);
    assert!(o.armed && o.motors.throttles().is_some(), "bench restart");
    assert!(matches!(r.f.arm_note(), Some(ArmNote::Restart { .. })), "{:?}", r.f.arm_note());
}

#[cfg(feature = "restart-bench")]
#[test]
fn a_bench_arm_on_after_the_window_does_not_restart() {
    let (mut r, stop) = ground_stop();
    let late = RESTART_WINDOW_US / 1_000 + 200;
    r.fall(stop, steps_to(late), 0.74, |_| REST);
    let o = r.on_at(stop, after(stop, late), 0.74, REST);
    assert!(!o.armed && o.motors.throttles().is_none(), "late arm ON");
    assert_eq!(r.f.arm_note(), Some(ArmNote::Refused(Refusal::Thr)));
}
