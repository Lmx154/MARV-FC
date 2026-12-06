use core::fmt;

use crate::scratch::{Reason, Record};

pub const PERIOD_MS: u32 = 1600;
pub const CHECK_MS: u32 = 100;
pub const STALL_MS: u32 = 200;
pub const TEXT_MS: u32 = 500;
pub const REBOOT_AFTER_ACK_MS: u32 = 100;
pub const REBOOT_NO_ACK_MS: u32 = 1000;

const _: () = assert!(STALL_MS < TEXT_MS && TEXT_MS < PERIOD_MS);

pub mod task {
    pub const NONE: u8 = 0;
    pub const MAIN: u8 = 1;
    pub const USB: u8 = 2;
    pub const LINK: u8 = 3;
    pub const SUPERVISOR: u8 = 4;
    pub const BEAT: u8 = 5;
    pub const ACTION: u8 = 6;
    pub const BARO: u8 = 8;
    pub const MAG: u8 = 10;
    pub const BATT: u8 = 11;
    pub const GNSS: u8 = 12;
    pub const RC: u8 = 13;
    pub const SD: u8 = 14;
    pub const LOG: u8 = 15;
    pub const TEST: u8 = 9;
    pub const FBEAT: u8 = 16;
    pub const IMU1: u8 = 17;
    pub const IMU2: u8 = 18;
    pub const LED: u8 = 19;
}

pub const fn task_name(id: u8) -> &'static str {
    match id {
        task::NONE => "NONE",
        task::MAIN => "MAIN",
        task::USB => "USB",
        task::LINK => "LINK",
        task::SUPERVISOR => "SUPERVISOR",
        task::BEAT => "BEAT",
        task::ACTION => "ACTION",
        task::BARO => "BARO",
        task::MAG => "MAG",
        task::BATT => "BATT",
        task::GNSS => "GNSS",
        task::RC => "RC",
        task::SD => "SD",
        task::LOG => "LOG",
        task::TEST => "TEST",
        task::FBEAT => "FBEAT",
        task::IMU1 => "IMU1",
        task::IMU2 => "IMU2",
        task::LED => "LED",
        _ => "?",
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Core {
    Core0,
    Flight,
}

impl Core {
    pub const fn reason(self) -> Reason {
        match self {
            Self::Core0 => Reason::StallCore0,
            Self::Flight => Reason::StallFlight,
        }
    }

    const fn label(self) -> &'static str {
        match self {
            Self::Core0 => "core 0",
            Self::Flight => "flight core",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Inputs {
    pub now_ms: u32,
    pub beat0: u32,
    pub pong: u32,
    pub save_epoch: u32,
    pub reboot_at_ms: Option<u32>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ended {
    pub core: Core,
    pub age_ms: u32,
    pub text: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct Step {
    pub feed: bool,
    pub began: Option<(Core, u32)>,
    pub record: bool,
    pub clear: bool,
    pub ended: Option<Ended>,
    pub reset: bool,
    pub save_check: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Stall {
    core: Core,
    age_ms: u32,
    recorded: bool,
    flagged: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Monitor {
    beat0: u32,
    beat0_at: u32,
    pong: u32,
    pong_at: u32,
    epoch: u32,
    stall: Option<Stall>,
}

const fn since(now: u32, then: u32) -> u32 {
    now.wrapping_sub(then)
}

impl Monitor {
    pub const fn new(i: Inputs) -> Self {
        Self {
            beat0: i.beat0,
            beat0_at: i.now_ms,
            pong: i.pong,
            pong_at: i.now_ms,
            epoch: i.save_epoch,
            stall: None,
        }
    }

    pub fn step(&mut self, i: Inputs) -> Step {
        if i.beat0 != self.beat0 {
            self.beat0 = i.beat0;
            self.beat0_at = i.now_ms;
        }
        if i.pong != self.pong {
            self.pong = i.pong;
            self.pong_at = i.now_ms;
        }
        let age0 = since(i.now_ms, self.beat0_at);
        let age1 = since(i.now_ms, self.pong_at);
        let skip = i.save_epoch != self.epoch;
        self.epoch = i.save_epoch;
        let mut step = Step {
            save_check: skip,
            reset: i
                .reboot_at_ms
                .is_some_and(|at| since(i.now_ms, at) as i32 >= 0),
            ..Step::default()
        };
        let stalled = if age0 >= STALL_MS {
            Some((Core::Core0, age0))
        } else if age1 >= STALL_MS {
            Some((Core::Flight, age1))
        } else {
            None
        };
        match (stalled, &mut self.stall) {
            (None, _) => {
                step.feed = true;
                if let Some(s) = self.stall.take() {
                    step.clear = s.recorded && i.reboot_at_ms.is_none();
                    step.ended = Some(Ended {
                        core: s.core,
                        age_ms: s.age_ms,
                        text: s.flagged,
                    });
                }
            }
            (Some(_), Some(s)) => {
                let age = match s.core {
                    Core::Core0 => age0,
                    Core::Flight => age1,
                };
                s.age_ms = s.age_ms.max(age);
                s.flagged |= s.age_ms >= TEXT_MS;
            }
            (Some(_), None) if skip => {}
            (Some((core, age)), None) => {
                let recorded = i.reboot_at_ms.is_none();
                self.stall = Some(Stall {
                    core,
                    age_ms: age,
                    recorded,
                    flagged: age >= TEXT_MS,
                });
                step.began = Some((core, age));
                step.record = recorded;
            }
        }
        step
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ResetKind {
    TimedOut,
    Forced,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Severity {
    Critical,
    Warning,
    Info,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Report {
    Stall {
        core: Core,
        task_id: u8,
    },
    NoRecord,
    Requested,
    ForcedNoRecord,
}

impl Report {
    pub const fn severity(self) -> Severity {
        match self {
            Self::Stall { .. } | Self::NoRecord => Severity::Critical,
            Self::Requested => Severity::Info,
            Self::ForcedNoRecord => Severity::Warning,
        }
    }
}

impl fmt::Display for Report {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Stall { core, task_id } => write!(
                f,
                "WDG reset: {} stalled ({})",
                task_name(*task_id),
                core.label()
            ),
            Self::NoRecord => f.write_str("WDG reset: no record"),
            Self::Requested => f.write_str("reboot: requested"),
            Self::ForcedNoRecord => f.write_str("reset: forced, no record"),
        }
    }
}

pub const fn boot_report(reset: Option<ResetKind>, record: Option<Record>) -> Option<Report> {
    let reason = match record {
        Some(r) => Some((r.reason, r.task_id)),
        None => None,
    };
    match (reset, reason) {
        (None, _) => None,
        (Some(ResetKind::TimedOut), Some((Reason::StallCore0, task_id))) => Some(Report::Stall {
            core: Core::Core0,
            task_id,
        }),
        (Some(ResetKind::TimedOut), Some((Reason::StallFlight, task_id))) => Some(Report::Stall {
            core: Core::Flight,
            task_id,
        }),
        (Some(ResetKind::TimedOut), _) => Some(Report::NoRecord),
        (Some(ResetKind::Forced), Some((Reason::Requested, _))) => Some(Report::Requested),
        (Some(ResetKind::Forced), _) => Some(Report::ForcedNoRecord),
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct StallText {
    pub ended: Ended,
    pub task_id: u8,
}

impl fmt::Display for StallText {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let ms = self.ended.age_ms;
        write!(
            f,
            "{} stalled {}.{} s ({})",
            self.ended.core.label(),
            ms / 1000,
            ms % 1000 / 100,
            task_name(self.task_id)
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scratch::{decode, encode};
    use std::string::ToString;
    use std::vec::Vec;

    struct Sim {
        m: Monitor,
        now: u32,
        beat0: u32,
        pong: u32,
        epoch: u32,
        reboot_at: Option<u32>,
    }

    impl Sim {
        fn new(now: u32) -> Self {
            let i = Inputs {
                now_ms: now,
                beat0: 0,
                pong: 0,
                save_epoch: 0,
                reboot_at_ms: None,
            };
            Self {
                m: Monitor::new(i),
                now,
                beat0: 0,
                pong: 0,
                epoch: 0,
                reboot_at: None,
            }
        }

        fn advance(&mut self, ms: u32, beat0_moves: bool, pong_moves: bool) -> Step {
            self.now = self.now.wrapping_add(ms);
            if beat0_moves {
                self.beat0 += 2;
            }
            if pong_moves {
                self.pong += 1;
            }
            self.m.step(Inputs {
                now_ms: self.now,
                beat0: self.beat0,
                pong: self.pong,
                save_epoch: self.epoch,
                reboot_at_ms: self.reboot_at,
            })
        }

        fn check(&mut self, core0_runs: bool, flight_runs: bool) -> Step {
            self.now = self.now.wrapping_add(CHECK_MS);
            if core0_runs {
                self.beat0 += 2;
                if flight_runs {
                    self.pong += 1;
                }
            }
            self.m.step(Inputs {
                now_ms: self.now,
                beat0: self.beat0,
                pong: self.pong,
                save_epoch: self.epoch,
                reboot_at_ms: self.reboot_at,
            })
        }
    }

    #[test]
    fn healthy_feeds_every_check_and_never_records() {
        for start in [0, u32::MAX - 5_000] {
            let mut s = Sim::new(start);
            for _ in 0..10_000 {
                let st = s.check(true, true);
                assert_eq!(
                    st,
                    Step {
                        feed: true,
                        ..Step::default()
                    }
                );
            }
        }
    }

    #[test]
    fn core0_stall_records_once_at_200_ms_and_stops_feeding() {
        let mut s = Sim::new(1_000);
        s.check(true, true);
        assert!(s.check(false, true).feed, "100 ms: still fed");
        let st = s.check(false, true);
        assert!(!st.feed);
        assert_eq!(st.began, Some((Core::Core0, 200)));
        assert!(st.record);
        for _ in 0..30 {
            let st = s.check(false, true);
            assert!(!st.feed && st.began.is_none() && !st.record && st.ended.is_none());
        }
    }

    #[test]
    fn flight_stall_names_the_flight_core() {
        let mut s = Sim::new(0);
        s.check(true, true);
        s.check(true, false);
        let st = s.check(true, false);
        assert_eq!(st.began, Some((Core::Flight, 200)));
        assert!(st.record && !st.feed);
    }

    #[test]
    fn last_feed_comes_100_ms_before_the_record() {
        let mut s = Sim::new(0);
        let mut last_feed = 0;
        let mut last_beat = 0;
        for k in 0..40 {
            let runs = k < 10;
            let st = s.check(runs, true);
            if runs {
                last_beat = s.now;
            }
            if st.feed {
                last_feed = s.now;
            }
        }
        assert_eq!(last_feed + PERIOD_MS - last_beat, 1_700);
    }

    #[test]
    fn short_stall_clears_the_record_and_sends_no_text() {
        let mut s = Sim::new(0);
        s.check(true, true);
        s.check(false, true);
        assert!(s.check(false, true).record);
        let st = s.check(false, true);
        assert!(!st.feed);
        let st = s.check(true, true);
        assert!(st.feed && st.clear);
        assert_eq!(
            st.ended,
            Some(Ended {
                core: Core::Core0,
                age_ms: 300,
                text: false
            })
        );
    }

    #[test]
    fn stall_of_one_second_ends_with_one_text_and_no_reset() {
        let mut s = Sim::new(0);
        s.check(true, true);
        let mut steps = Vec::new();
        for _ in 0..10 {
            steps.push(s.check(false, true));
        }
        steps.push(s.check(true, false));
        steps.push(s.check(true, true));
        steps.push(s.check(true, true));
        let records = steps.iter().filter(|st| st.record).count();
        let ended: Vec<_> = steps.iter().filter_map(|st| st.ended).collect();
        assert_eq!(records, 1);
        assert_eq!(
            ended,
            [Ended {
                core: Core::Core0,
                age_ms: 1_000,
                text: true
            }]
        );
        assert!(steps.iter().all(|st| !st.reset));
        let mut gap = 0;
        let mut worst = 0;
        for st in &steps {
            gap = if st.feed { 0 } else { gap + CHECK_MS };
            worst = worst.max(gap);
        }
        assert!(worst + CHECK_MS < PERIOD_MS, "{worst}");
    }

    #[test]
    fn text_flag_at_500_ms() {
        for (checks, text) in [(3, false), (4, false), (5, true), (6, true)] {
            let mut s = Sim::new(0);
            s.check(true, true);
            for _ in 0..checks {
                s.check(false, true);
            }
            let st = s.check(true, true);
            assert_eq!(st.ended.map(|e| e.text), Some(text), "{checks}");
        }
    }

    #[test]
    fn check_after_a_save_never_starts_a_stall() {
        let mut s = Sim::new(0);
        s.check(true, true);
        s.check(false, true);
        s.epoch += 1;
        let st = s.check(false, true);
        assert!(!st.feed && st.began.is_none() && !st.record && st.save_check);
        let st = s.check(false, true);
        assert_eq!(st.began, Some((Core::Core0, 300)));
        assert!(!st.save_check);
        let mut s = Sim::new(0);
        s.epoch += 1;
        let st = s.check(true, true);
        assert!(st.feed && st.save_check && st.began.is_none());
    }

    #[test]
    fn requested_reset_is_due_at_its_time_and_blocks_a_stall_record() {
        let mut s = Sim::new(u32::MAX - 150);
        s.reboot_at = Some(s.now.wrapping_add(250));
        assert!(!s.check(true, true).reset);
        assert!(!s.check(true, true).reset);
        assert!(s.check(true, true).reset);
        let mut s = Sim::new(0);
        s.reboot_at = Some(10_000);
        s.check(false, true);
        let st = s.check(false, true);
        assert_eq!(st.began, Some((Core::Core0, 200)));
        assert!(!st.record && !st.reset);
        let st = s.check(true, true);
        assert!(st.feed && !st.clear && st.ended.is_some());
    }

    fn one_heartbeat_stops(stopped: Core) {
        let (task_id, want_reason, want_text) = match stopped {
            Core::Core0 => (
                task::BARO,
                Reason::StallCore0,
                "WDG reset: BARO stalled (core 0)",
            ),
            Core::Flight => (
                task::IMU1,
                Reason::StallFlight,
                "WDG reset: IMU1 stalled (flight core)",
            ),
        };
        let (beat0_moves, pong_moves) = (stopped != Core::Core0, stopped != Core::Flight);
        let mut s = Sim::new(5_000);
        assert!(s.advance(CHECK_MS, true, true).feed);
        let st = s.advance(CHECK_MS, beat0_moves, pong_moves);
        assert_eq!(
            st,
            Step {
                feed: true,
                ..Step::default()
            },
            "age 100 ms"
        );
        let st = s.advance(CHECK_MS, beat0_moves, pong_moves);
        assert!(!st.feed && st.record && st.ended.is_none());
        assert_eq!(st.began, Some((stopped, 200)));
        let at = s.now;
        assert_eq!(stopped.reason(), want_reason);
        let record = decode(encode(stopped.reason(), task_id, 200, at)).unwrap();
        assert_eq!(record.reason, want_reason);
        assert_eq!(record.task_id, task_id);
        let report = boot_report(Some(ResetKind::TimedOut), Some(record)).unwrap();
        assert_eq!(report.to_string(), want_text);
        for _ in 0..30 {
            let st = s.advance(CHECK_MS, beat0_moves, pong_moves);
            assert_eq!(st, Step::default(), "no feed, no second record");
        }
    }

    #[test]
    fn beat0_stops_while_pong_keeps_changing() {
        one_heartbeat_stops(Core::Core0);
    }

    #[test]
    fn pong_stops_while_beat0_keeps_changing() {
        one_heartbeat_stops(Core::Flight);
    }

    #[test]
    fn both_heartbeats_stop_at_once_records_core0() {
        let mut s = Sim::new(0);
        s.advance(CHECK_MS, true, true);
        assert!(s.advance(CHECK_MS, false, false).feed);
        let st = s.advance(CHECK_MS, false, false);
        assert!(!st.feed && st.record);
        assert_eq!(st.began, Some((Core::Core0, 200)));
        for _ in 0..30 {
            assert_eq!(s.advance(CHECK_MS, false, false), Step::default());
        }
    }

    #[test]
    fn one_heartbeat_stale_150_ms_then_fresh_is_fed_throughout() {
        for (stale_beat0, stale_pong) in [(true, false), (false, true)] {
            let mut s = Sim::new(u32::MAX - 100);
            s.advance(50, true, true);
            for _ in 0..3 {
                let st = s.advance(50, !stale_beat0, !stale_pong);
                assert_eq!(
                    st,
                    Step {
                        feed: true,
                        ..Step::default()
                    }
                );
            }
            for _ in 0..40 {
                let st = s.advance(50, true, true);
                assert_eq!(
                    st,
                    Step {
                        feed: true,
                        ..Step::default()
                    }
                );
            }
        }
    }

    #[test]
    fn a_stall_ending_while_a_reboot_is_pending_keeps_the_requested_record() {
        let mut s = Sim::new(0);
        s.check(true, true);
        s.check(true, false);
        let st = s.check(true, false);
        assert_eq!(st.began, Some((Core::Flight, 200)));
        assert!(st.record);
        s.reboot_at = Some(s.now + 500);
        let st = s.check(true, false);
        assert!(!st.feed && !st.clear && !st.reset);
        let st = s.check(true, true);
        assert!(st.feed && !st.clear && !st.reset);
        assert_eq!(st.ended.map(|e| e.core), Some(Core::Flight));
        assert!(!s.check(true, true).clear);
        assert!(!s.check(true, true).reset);
        let st = s.check(true, true);
        assert!(st.reset && !st.clear);
        let mut s = Sim::new(0);
        s.check(true, true);
        s.check(true, false);
        assert!(s.check(true, false).record);
        assert!(s.check(true, true).clear);
    }

    #[test]
    fn boot_report_table() {
        let stall0 = decode(encode(Reason::StallCore0, task::BARO, 200, 21_000));
        let stall1 = decode(encode(Reason::StallFlight, task::IMU1, 200, 21_000));
        let req = decode(encode(Reason::Requested, 0, 0, 30_000));
        let t = Some(ResetKind::TimedOut);
        let f = Some(ResetKind::Forced);
        let cases = [
            (
                t,
                stall0,
                Some((Severity::Critical, "WDG reset: BARO stalled (core 0)")),
            ),
            (
                t,
                stall1,
                Some((Severity::Critical, "WDG reset: IMU1 stalled (flight core)")),
            ),
            (t, None, Some((Severity::Critical, "WDG reset: no record"))),
            (t, req, Some((Severity::Critical, "WDG reset: no record"))),
            (f, req, Some((Severity::Info, "reboot: requested"))),
            (
                f,
                None,
                Some((Severity::Warning, "reset: forced, no record")),
            ),
            (
                f,
                stall0,
                Some((Severity::Warning, "reset: forced, no record")),
            ),
            (None, None, None),
            (None, stall0, None),
            (None, req, None),
        ];
        for (reset, record, want) in cases {
            let got = boot_report(reset, record).map(|r| (r.severity(), r.to_string()));
            assert_eq!(
                got.as_ref().map(|(s, t)| (*s, t.as_str())),
                want,
                "{reset:?} {record:?}"
            );
            if let Some((_, text)) = got {
                assert!(text.len() <= 50);
            }
        }
    }

    #[test]
    fn stall_text_and_task_names() {
        let t = StallText {
            ended: Ended {
                core: Core::Core0,
                age_ms: 1_000,
                text: true,
            },
            task_id: task::BARO,
        };
        assert_eq!(t.to_string(), "core 0 stalled 1.0 s (BARO)");
        let t = StallText {
            ended: Ended {
                core: Core::Flight,
                age_ms: 650,
                text: true,
            },
            task_id: task::IMU1,
        };
        assert_eq!(t.to_string(), "flight core stalled 0.6 s (IMU1)");
        let mut names = Vec::new();
        for id in 0..=u8::MAX {
            let n = task_name(id);
            if n != "?" {
                assert!(!names.contains(&n), "{n}");
                assert!(n.len() <= 10);
                names.push(n);
            }
        }
        assert_eq!(names.len(), 19);
        assert_eq!(
            (task_name(task::MAG), task_name(task::BATT)),
            ("MAG", "BATT")
        );
        assert_eq!(task_name(task::GNSS), "GNSS");
        assert_eq!(task_name(task::RC), "RC");
        assert_eq!(task_name(task::SD), "SD");
        assert_eq!(task_name(task::LOG), "LOG");
        assert_eq!(
            (task_name(task::IMU1), task_name(task::IMU2)),
            ("IMU1", "IMU2")
        );
        assert_eq!(task_name(task::LED), "LED");
    }
}
