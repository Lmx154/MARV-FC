pub const STALE_MS: u64 = 5_000;

pub const CELL_FULL_V: f32 = 4.2;

pub const PLAUSIBLE_MARGIN_RATIO: f32 = 1.05;

pub const CELL_DESCEND: u8 = 4;

pub const CELL_KNOWN_OK: u8 = 8;

const _: () = assert!(
    Level::Critical as u8 <= 3
        && CELL_DESCEND.count_ones() == 1
        && CELL_KNOWN_OK.count_ones() == 1
        && (CELL_DESCEND | CELL_KNOWN_OK) & 3 == 0
        && CELL_DESCEND != CELL_KNOWN_OK
);

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub enum Level {
    #[default]
    None = 0,
    Low = 1,
    Critical = 2,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Config {
    pub cells: i32,
    pub low_cell_v: f32,
    pub crt_cell_v: f32,
    pub timer_s: i32,
    pub act: i32,
}

impl Config {
    pub const DEFAULT: Config = Config {
        cells: 4,
        low_cell_v: 3.6,
        crt_cell_v: 3.5,
        timer_s: 10,
        act: 0,
    };

    pub fn setup(&self) -> Setup {
        if self.cells <= 0 || self.timer_s <= 0 {
            Setup::Off
        } else if !(self.low_cell_v.is_finite() && self.crt_cell_v.is_finite())
            || self.crt_cell_v >= self.low_cell_v
        {
            Setup::Inverted
        } else {
            Setup::On
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Setup {
    Off,
    Inverted,
    On,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    pub pack_v: f32,
    pub t_ms: u64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Notices(u8);

impl Notices {
    pub const NO_DATA: Notices = Notices(1);
    pub const IMPLAUSIBLE: Notices = Notices(1 << 1);
    pub const INVERTED: Notices = Notices(1 << 2);

    pub const fn contains(self, other: Notices) -> bool {
        self.0 & other.0 == other.0
    }

    pub const fn is_empty(self) -> bool {
        self.0 == 0
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Update {
    pub level: Level,
    pub rose: Option<Level>,
    pub pack_v: f32,
    pub notices: Notices,
    pub cell: u8,
}

pub const fn cell_descends(cell: u8) -> bool {
    cell & CELL_DESCEND != 0
}

pub const fn cell_critical(cell: u8) -> bool {
    cell & 3 == Level::Critical as u8
}

pub const fn cell_low(cell: u8) -> bool {
    cell & 3 >= Level::Low as u8
}

pub const fn cell_known_ok(cell: u8) -> bool {
    cell & CELL_KNOWN_OK != 0
}

#[derive(Clone, Copy, Debug)]
pub struct Monitor {
    level: Level,
    low_since_ms: Option<u64>,
    crt_since_ms: Option<u64>,
    last_t_ms: Option<u64>,
    fresh: bool,
    volts: f32,
    setup: Setup,
    no_data_shown: bool,
    implausible_shown: bool,
    inverted_shown: bool,
}

impl Default for Monitor {
    fn default() -> Self {
        Self::new()
    }
}

impl Monitor {
    pub const fn new() -> Self {
        Self {
            level: Level::None,
            low_since_ms: None,
            crt_since_ms: None,
            last_t_ms: None,
            fresh: false,
            volts: 0.0,
            setup: Setup::Off,
            no_data_shown: false,
            implausible_shown: false,
            inverted_shown: false,
        }
    }

    pub fn step(&mut self, cfg: &Config, now_ms: u64, armed: bool, sample: Option<Sample>) -> Update {
        let mut notices = 0u8;
        let setup = cfg.setup();
        self.setup = setup;
        let inverted = setup == Setup::Inverted;
        if inverted && !self.inverted_shown {
            notices |= Notices::INVERTED.0;
        }
        self.inverted_shown = inverted;

        let usable = sample.filter(|s| s.pack_v.is_finite() && s.pack_v > 0.0 && now_ms.saturating_sub(s.t_ms) <= STALE_MS);
        self.fresh = usable.is_some();
        if let Some(s) = usable {
            self.volts = s.pack_v;
        } else {
            self.volts = 0.0;
        }

        let implausible = usable.is_some_and(|s| cfg.cells > 0 && s.pack_v > cfg.cells as f32 * CELL_FULL_V * PLAUSIBLE_MARGIN_RATIO);
        if implausible && !self.implausible_shown {
            notices |= Notices::IMPLAUSIBLE.0;
        }
        self.implausible_shown = implausible;

        let mut rose = None;
        if !armed {
            self.level = Level::None;
            self.low_since_ms = None;
            self.crt_since_ms = None;
            self.last_t_ms = None;
            self.no_data_shown = false;
        } else if let Some(s) = usable {
            self.no_data_shown = false;
            if setup == Setup::On && self.last_t_ms != Some(s.t_ms) {
                self.last_t_ms = Some(s.t_ms);
                let cells = cfg.cells as f32;
                let window_ms = u64::from(cfg.timer_s.unsigned_abs()) * 1000;
                let crt = Self::timer(&mut self.crt_since_ms, s, cells * cfg.crt_cell_v, window_ms);
                let low = Self::timer(&mut self.low_since_ms, s, cells * cfg.low_cell_v, window_ms);
                let reached = if crt {
                    Level::Critical
                } else if low {
                    Level::Low
                } else {
                    Level::None
                };
                if reached > self.level {
                    self.level = reached;
                    rose = Some(reached);
                }
            }
        } else {
            self.low_since_ms = None;
            self.crt_since_ms = None;
            self.last_t_ms = None;
            if !self.no_data_shown {
                self.no_data_shown = true;
                notices |= Notices::NO_DATA.0;
            }
        }
        let descend = self.level == Level::Critical && cfg.act == 1;
        Update {
            level: self.level,
            rose,
            pack_v: self.volts,
            notices: Notices(notices),
            cell: self.level as u8 | if descend { CELL_DESCEND } else { 0 },
        }
    }

    fn timer(since: &mut Option<u64>, s: Sample, threshold_v: f32, window_ms: u64) -> bool {
        if s.pack_v < threshold_v {
            let start = *since.get_or_insert(s.t_ms);
            s.t_ms.saturating_sub(start) > window_ms
        } else {
            *since = None;
            false
        }
    }

    pub fn level(&self) -> Level {
        self.level
    }

    pub fn warning_reached(&self) -> bool {
        self.level >= Level::Low
    }

    pub fn critical_reached(&self) -> bool {
        self.level == Level::Critical
    }

    pub fn voltage_valid(&self) -> bool {
        self.fresh
    }

    pub fn known_not_critical(&self) -> bool {
        self.setup == Setup::On && self.fresh && self.level != Level::Critical
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DEFAULT: Config = Config::DEFAULT;

    fn run(m: &mut Monitor, cfg: &Config, t0: u64, secs: u64, volts: f32, armed: bool) -> (u64, Option<(Level, u64)>) {
        let mut first = None;
        let mut t = t0;
        while t < t0 + secs * 1000 {
            let u = m.step(cfg, t, armed, Some(Sample { pack_v: volts, t_ms: t }));
            if first.is_none() {
                first = u.rose.map(|l| (l, t));
            }
            t += 100;
        }
        (t, first)
    }

    #[test]
    fn thresholds_are_per_cell_times_the_cell_count() {
        let mut m = Monitor::new();
        let (_, first) = run(&mut m, &DEFAULT, 0, 20, 14.39, true);
        assert_eq!(first.map(|f| f.0), Some(Level::Low));
        assert_eq!(m.level(), Level::Low);
        let mut m = Monitor::new();
        let (_, first) = run(&mut m, &DEFAULT, 0, 20, 14.41, true);
        assert_eq!(first, None);
        let mut m = Monitor::new();
        let (_, first) = run(&mut m, &DEFAULT, 0, 20, 13.99, true);
        assert_eq!(first.map(|f| f.0), Some(Level::Critical));
        let mut m = Monitor::new();
        run(&mut m, &DEFAULT, 0, 20, 14.01, true);
        assert_eq!(m.level(), Level::Low);
        let three = Config { cells: 3, ..DEFAULT };
        let mut m = Monitor::new();
        let (_, first) = run(&mut m, &three, 0, 30, 13.0, true);
        assert_eq!(first, None);
    }

    #[test]
    fn three_cells_critical_is_10_5_v() {
        let three = Config { cells: 3, ..DEFAULT };
        let mut m = Monitor::new();
        run(&mut m, &three, 0, 20, 10.6, true);
        assert_eq!(m.level(), Level::Low);
        run(&mut m, &three, 20_000, 20, 10.49, true);
        assert_eq!(m.level(), Level::Critical);
    }

    #[test]
    fn the_timer_fires_after_it_and_not_before_and_any_sample_at_or_above_restarts_it() {
        let mut m = Monitor::new();
        let (_, first) = run(&mut m, &DEFAULT, 0, 30, 14.3, true);
        assert_eq!(first, Some((Level::Low, 10_100)));
        let mut m = Monitor::new();
        let mut t = 0;
        for _ in 0..2 {
            let (t1, first) = run(&mut m, &DEFAULT, t, 9, 14.3, true);
            assert_eq!(first, None);
            t = t1;
            let u = m.step(&DEFAULT, t, true, Some(Sample { pack_v: 14.4, t_ms: t }));
            assert_eq!(u.level, Level::None);
            t += 100;
        }
        let (_, first) = run(&mut m, &DEFAULT, t, 11, 14.3, true);
        assert_eq!(first.map(|f| f.0), Some(Level::Low));
        assert_eq!(first.map(|f| f.1 - t), Some(10_100));
    }

    #[test]
    fn a_dip_shorter_than_the_timer_never_fires_the_negative_control_of_zero_timer_off() {
        let mut m = Monitor::new();
        let (t, _) = run(&mut m, &DEFAULT, 0, 10, 13.0, true);
        assert_eq!(m.level(), Level::None);
        let (_, first) = run(&mut m, &DEFAULT, t, 5, 15.0, true);
        assert_eq!(first, None);
        assert_eq!(m.level(), Level::None);
    }

    #[test]
    fn the_levels_only_rise_and_stay_after_the_voltage_recovers_and_clear_at_disarm() {
        let mut m = Monitor::new();
        let (t, _) = run(&mut m, &DEFAULT, 0, 20, 13.5, true);
        assert_eq!(m.level(), Level::Critical);
        let (t, first) = run(&mut m, &DEFAULT, t, 20, 16.0, true);
        assert_eq!(first, None);
        assert_eq!(m.level(), Level::Critical);
        assert!(m.critical_reached() && m.warning_reached() && !m.known_not_critical());
        let u = m.step(&DEFAULT, t, false, Some(Sample { pack_v: 16.0, t_ms: t }));
        assert_eq!(u.level, Level::None);
        assert_eq!(u.cell, 0);
        assert!(!m.warning_reached() && m.known_not_critical());
        let (_, first) = run(&mut m, &DEFAULT, t + 100, 30, 12.0, false);
        assert_eq!(first, None);
        assert_eq!(m.level(), Level::None);
    }

    #[test]
    fn a_rise_is_reported_once_per_level() {
        let mut m = Monitor::new();
        let mut rises = std::vec::Vec::new();
        for i in 0..400u64 {
            let t = i * 100;
            let u = m.step(&DEFAULT, t, true, Some(Sample { pack_v: 13.0, t_ms: t }));
            if let Some(l) = u.rose {
                rises.push(l);
            }
        }
        assert_eq!(rises, [Level::Critical]);
        let mut m = Monitor::new();
        let mut rises = std::vec::Vec::new();
        for i in 0..1000u64 {
            let t = i * 100;
            let v = if t < 20_000 { 14.3 } else { 13.5 };
            let u = m.step(&DEFAULT, t, true, Some(Sample { pack_v: v, t_ms: t }));
            if let Some(l) = u.rose {
                rises.push(l);
            }
        }
        assert_eq!(rises, [Level::Low, Level::Critical]);
    }

    #[test]
    fn the_cell_count_rule_zero_cells_and_zero_timer_are_off() {
        for cfg in [Config { cells: 0, ..DEFAULT }, Config { timer_s: 0, ..DEFAULT }] {
            assert_eq!(cfg.setup(), Setup::Off);
            let mut m = Monitor::new();
            let (_, first) = run(&mut m, &cfg, 0, 60, 5.0, true);
            assert_eq!(first, None);
            assert!(!m.known_not_critical());
        }
    }

    #[test]
    fn a_critical_threshold_at_or_above_the_low_one_turns_the_monitor_off_with_one_notice() {
        for cfg in [
            Config { crt_cell_v: 3.6, ..DEFAULT },
            Config { crt_cell_v: 3.9, ..DEFAULT },
            Config { low_cell_v: f32::NAN, ..DEFAULT },
        ] {
            assert_eq!(cfg.setup(), Setup::Inverted);
            let mut m = Monitor::new();
            let u = m.step(&cfg, 0, true, Some(Sample { pack_v: 14.0, t_ms: 0 }));
            assert!(u.notices.contains(Notices::INVERTED));
            let mut n = 0;
            let mut t = 100;
            while t < 40_000 {
                let u = m.step(&cfg, t, true, Some(Sample { pack_v: 10.0, t_ms: t }));
                n += u32::from(u.notices.contains(Notices::INVERTED));
                assert_eq!(u.level, Level::None);
                t += 100;
            }
            assert_eq!(n, 0);
        }
    }

    #[test]
    fn stale_or_invalid_data_is_one_notice_restarts_the_timers_and_keeps_the_level() {
        let mut m = Monitor::new();
        let (t, _) = run(&mut m, &DEFAULT, 0, 9, 14.3, true);
        let last = t - 100;
        let mut notices = 0;
        let mut u = m.step(&DEFAULT, t, true, Some(Sample { pack_v: 14.3, t_ms: last }));
        assert!(u.notices.is_empty() && m.voltage_valid());
        let mut now = t;
        while now < t + 10_000 {
            now += 100;
            u = m.step(&DEFAULT, now, true, Some(Sample { pack_v: 14.3, t_ms: last }));
            notices += u32::from(u.notices.contains(Notices::NO_DATA));
        }
        assert_eq!(notices, 1);
        assert!(!m.voltage_valid() && !m.known_not_critical());
        assert_eq!(m.level(), Level::None);
        let (_, first) = run(&mut m, &DEFAULT, now + 100, 12, 14.3, true);
        assert_eq!(first.map(|f| f.1 - (now + 100)), Some(10_100));
        for s in [None, Some(Sample { pack_v: 0.0, t_ms: now }), Some(Sample { pack_v: f32::NAN, t_ms: now })] {
            let mut m = Monitor::new();
            let u = m.step(&DEFAULT, 1_000, true, s);
            assert!(!m.voltage_valid());
            assert_eq!(u.pack_v, 0.0);
        }
        let mut m = Monitor::new();
        run(&mut m, &DEFAULT, 0, 20, 13.0, true);
        m.step(&DEFAULT, 40_000, true, None);
        assert_eq!(m.level(), Level::Critical);
    }

    #[test]
    fn the_stale_notice_is_for_armed_only() {
        let mut m = Monitor::new();
        let u = m.step(&DEFAULT, 10_000, false, None);
        assert!(u.notices.is_empty());
    }

    #[test]
    fn the_plausibility_notice_is_raised_once_per_rise_and_changes_no_level() {
        let mut m = Monitor::new();
        let mut n = 0;
        for i in 0..50u64 {
            let t = i * 100;
            let u = m.step(&DEFAULT, t, false, Some(Sample { pack_v: 17.7, t_ms: t }));
            n += u32::from(u.notices.contains(Notices::IMPLAUSIBLE));
            assert_eq!(u.level, Level::None);
        }
        assert_eq!(n, 1);
        for v in [16.8, 17.63] {
            let mut m = Monitor::new();
            let u = m.step(&DEFAULT, 0, true, Some(Sample { pack_v: v, t_ms: 0 }));
            assert!(!u.notices.contains(Notices::IMPLAUSIBLE), "{v}");
        }
        let off = Config { cells: 0, ..DEFAULT };
        let mut m = Monitor::new();
        let u = m.step(&off, 0, true, Some(Sample { pack_v: 40.0, t_ms: 0 }));
        assert!(!u.notices.contains(Notices::IMPLAUSIBLE));
    }

    #[test]
    fn the_cell_byte_carries_the_level_and_the_descent_only_with_action_1() {
        let warn = DEFAULT;
        let descend = Config { act: 1, ..DEFAULT };
        for (cfg, cell) in [(warn, 2u8), (descend, 2 | CELL_DESCEND)] {
            let mut m = Monitor::new();
            let (t, _) = run(&mut m, &cfg, 0, 20, 13.0, true);
            let u = m.step(&cfg, t, true, Some(Sample { pack_v: 13.0, t_ms: t }));
            assert_eq!(u.cell, cell);
            assert_eq!(cell_descends(u.cell), cfg.act == 1);
        }
        let mut m = Monitor::new();
        run(&mut m, &descend, 0, 20, 14.3, true);
        let u = m.step(&descend, 20_000, true, Some(Sample { pack_v: 14.3, t_ms: 20_000 }));
        assert_eq!((u.level, u.cell), (Level::Low, 1));
        assert!(!cell_descends(u.cell));
        assert!(!cell_descends(0));
        assert!(cell_low(1) && cell_low(2 | CELL_DESCEND) && cell_low(1 | CELL_KNOWN_OK));
        assert!(!cell_low(0) && !cell_low(CELL_KNOWN_OK) && !cell_critical(1));
    }

    #[test]
    fn a_sample_is_stale_only_after_the_stale_age_and_a_non_positive_or_infinite_voltage_is_no_data() {
        let mut m = Monitor::new();
        let sample = Some(Sample { pack_v: 14.0, t_ms: 1_000 });
        m.step(&DEFAULT, 1_000 + STALE_MS, false, sample);
        assert!(m.voltage_valid());
        let u = m.step(&DEFAULT, 1_000 + STALE_MS + 1, false, sample);
        assert!(!m.voltage_valid() && u.pack_v == 0.0);
        for volts in [-1.0, 0.0, f32::INFINITY, f32::NEG_INFINITY, f32::NAN] {
            m.step(&DEFAULT, 1_000, false, Some(Sample { pack_v: volts, t_ms: 1_000 }));
            assert!(!m.voltage_valid(), "{volts}");
        }
    }

    #[test]
    fn known_not_critical_needs_the_monitor_on() {
        for cfg in [
            Config { cells: 0, ..DEFAULT },
            Config { timer_s: 0, ..DEFAULT },
            Config { crt_cell_v: DEFAULT.low_cell_v, ..DEFAULT },
        ] {
            let mut m = Monitor::new();
            m.step(&cfg, 0, true, Some(Sample { pack_v: 16.0, t_ms: 0 }));
            assert!(m.voltage_valid() && !m.known_not_critical());
        }
        let mut m = Monitor::new();
        m.step(&DEFAULT, 0, true, Some(Sample { pack_v: 16.0, t_ms: 0 }));
        assert!(m.known_not_critical());
    }

    #[test]
    fn the_cell_byte_flags_do_not_disturb_the_level_bits() {
        for level in [0u8, 1, 2] {
            for descend in [0, CELL_DESCEND] {
                for known_ok in [0, CELL_KNOWN_OK] {
                    let cell = level | descend | known_ok;
                    assert_eq!(cell_critical(cell), level == 2, "{cell}");
                    assert_eq!(cell_low(cell), level >= 1, "{cell}");
                    assert_eq!(cell_descends(cell), descend != 0, "{cell}");
                    assert_eq!(cell_known_ok(cell), known_ok != 0, "{cell}");
                }
            }
        }
    }

    #[test]
    fn the_facts_for_other_code() {
        let mut m = Monitor::new();
        assert!(!m.voltage_valid() && !m.known_not_critical() && !m.warning_reached() && !m.critical_reached());
        m.step(&DEFAULT, 0, false, Some(Sample { pack_v: 16.0, t_ms: 0 }));
        assert!(m.voltage_valid() && m.known_not_critical());
        run(&mut m, &DEFAULT, 100, 20, 14.3, true);
        assert!(m.warning_reached() && !m.critical_reached() && m.known_not_critical());
        run(&mut m, &DEFAULT, 20_100, 20, 13.0, true);
        assert!(m.warning_reached() && m.critical_reached() && !m.known_not_critical());
        assert!(m.voltage_valid());
    }

    #[test]
    fn the_source_reaches_no_gate_disarm_or_throttle() {
        let source = include_str!("battery.rs");
        let code = source.split("#[cfg(test)]").next().unwrap();
        let code: std::string::String = code
            .lines()
            .filter(|l| !l.trim_start().starts_with("//"))
            .collect::<std::vec::Vec<_>>()
            .join("\n");
        for word in ["gate", "Gate", "disarm", "throttle", "Throttle", "motor", "Motor"] {
            assert!(!code.contains(word), "{word}");
        }
    }

    #[test]
    fn log_286_replay_fires_where_the_pre_study_did() {
        let csv = include_str!("battery_log286_bat.csv");
        let mut wins: [std::vec::Vec<(u64, f32)>; 2] = [std::vec::Vec::new(), std::vec::Vec::new()];
        for line in csv.lines().skip(1) {
            let mut f = line.split(',');
            let w: usize = f.next().unwrap().parse().unwrap();
            let t: u64 = f.next().unwrap().parse().unwrap();
            let v: f32 = f.next().unwrap().parse().unwrap();
            wins[w - 2].push((t, v));
        }
        assert_eq!((wins[0].len(), wins[1].len()), (606, 1176));
        let fire = |win: usize, level_v: f32, timer_s: i32| -> Option<u64> {
            let cfg = Config { cells: 4, low_cell_v: level_v / 4.0, crt_cell_v: 1.0, timer_s, act: 0 };
            let mut m = Monitor::new();
            let t0 = wins[win][0].0;
            for &(t, volts) in &wins[win] {
                if m.step(&cfg, t, true, Some(Sample { pack_v: volts, t_ms: t })).rose.is_some() {
                    return Some(t - t0);
                }
            }
            None
        };
        let near = |got: Option<u64>, want: Option<f32>| match (got, want) {
            (None, None) => true,
            (Some(g), Some(w)) => (g as f32 - w * 1000.0).abs() <= 100.0,
            _ => false,
        };
        let w3 = [
            (14.4, 3, 50.2, 53.5),
            (14.4, 10, 57.3, 60.5),
            (14.0, 3, 88.5, 88.5),
            (14.0, 10, 95.6, 95.6),
            (13.2, 3, 102.1, 102.2),
            (13.2, 10, 109.0, 109.2),
        ];
        for (level, timer, pb0, rust) in w3 {
            let got = fire(1, level, timer);
            assert!(near(got, Some(rust)), "{level} V / {timer} s: {got:?} want {rust}");
            if level == 14.0 || timer == 3 && level == 13.2 {
                assert!(near(got, Some(pb0)), "{level} V / {timer} s: {got:?} PB0 {pb0}");
            }
        }
        for level in [14.4, 14.0, 13.2] {
            for timer in [0, 3, 10] {
                assert_eq!(fire(0, level, timer), None, "w2 {level} V / {timer} s");
            }
        }
        for level in [14.4, 14.0, 13.2] {
            assert_eq!(fire(1, level, 0), None, "w3 {level} V / 0 s");
        }
        let mut m = Monitor::new();
        let t0 = wins[1][0].0;
        let mut rises = std::vec::Vec::new();
        for &(t, volts) in &wins[1] {
            if let Some(l) = m.step(&DEFAULT, t, true, Some(Sample { pack_v: volts, t_ms: t })).rose {
                rises.push((l, t - t0));
            }
        }
        assert_eq!(rises.len(), 2, "{rises:?}");
        assert_eq!(rises[0].0, Level::Low);
        assert_eq!(rises[1].0, Level::Critical);
        assert!(near(Some(rises[0].1), Some(60.5)) && near(Some(rises[1].1), Some(95.6)), "{rises:?}");
    }
}
