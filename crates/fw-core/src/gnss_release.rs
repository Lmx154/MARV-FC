use crate::gps_clock::GpsClock;
use crate::sample::GnssSample;

pub const ARRIVAL_BIN_US: u64 = 10_000;
pub const ARRIVAL_BINS: usize = 26;
pub const LATE_BIN_US: u64 = 5_000;
pub const LATE_BINS: usize = 12;

#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Timed {
    pub sample: GnssSample,
    pub hold: bool,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Histogram<const N: usize> {
    pub bin_us: u64,
    pub bins: [u32; N],
    pub count: u32,
    pub min_us: u64,
    pub max_us: u64,
}

impl<const N: usize> Histogram<N> {
    pub const fn new(bin_us: u64) -> Self {
        Self { bin_us, bins: [0; N], count: 0, min_us: 0, max_us: 0 }
    }

    pub fn add(&mut self, us: u64) {
        let us32 = u32::try_from(us).unwrap_or(u32::MAX);
        let bin32_us = u32::try_from(self.bin_us).unwrap_or(u32::MAX).max(1);
        let i = usize::try_from(us32 / bin32_us).unwrap_or(usize::MAX).min(N.saturating_sub(1));
        if let Some(bin) = self.bins.get_mut(i) {
            *bin = bin.saturating_add(1);
        }
        self.min_us = if self.count == 0 { us } else { self.min_us.min(us) };
        self.max_us = self.max_us.max(us);
        self.count = self.count.saturating_add(1);
    }

    pub fn median_upper_us(&self) -> Option<u64> {
        let mut below = 0u64;
        for (i, &n) in self.bins.iter().enumerate() {
            below += u64::from(n);
            if 2 * below >= u64::from(self.count) && self.count > 0 {
                let edge_us = u64::try_from(i + 1).unwrap_or(u64::MAX).saturating_mul(self.bin_us);
                return Some(edge_us.min(self.max_us));
            }
        }
        None
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct StampStats {
    pub epoch: u32,
    pub fallback: u32,
    pub arrival: Histogram<ARRIVAL_BINS>,
}

pub struct Stamper {
    delay_us: u64,
    stats: StampStats,
}

impl Stamper {
    pub const fn new(delay_us: u64) -> Self {
        Self { delay_us, stats: StampStats { epoch: 0, fallback: 0, arrival: Histogram::new(ARRIVAL_BIN_US) } }
    }

    pub fn stamp(&mut self, clock: &GpsClock, itow_ms: u32, nano_ns: i32, arrival_us: u64) -> Option<u64> {
        let Some(epoch_us) = clock.fix_board_us(itow_ms, nano_ns, arrival_us) else {
            self.stats.fallback = self.stats.fallback.saturating_add(1);
            return None;
        };
        self.stats.epoch = self.stats.epoch.saturating_add(1);
        self.stats.arrival.add(arrival_us.saturating_sub(epoch_us));
        Some(epoch_us.saturating_add(self.delay_us))
    }

    pub fn stats(&self) -> StampStats {
        self.stats
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct ReleaseStats {
    pub on_time: u32,
    pub late: u32,
    pub at_arrival: u32,
    pub displaced: u32,
    pub lateness: Histogram<LATE_BINS>,
}

impl ReleaseStats {
    pub const ZERO: Self = Self { on_time: 0, late: 0, at_arrival: 0, displaced: 0, lateness: Histogram::new(LATE_BIN_US) };
}

#[derive(Clone, Copy)]
struct Pending {
    timed: Timed,
    waited: bool,
}

pub struct Release {
    pending: Option<Pending>,
    stats: ReleaseStats,
}

impl Default for Release {
    fn default() -> Self {
        Self::new()
    }
}

impl Release {
    pub const fn new() -> Self {
        Self { pending: None, stats: ReleaseStats::ZERO }
    }

    pub fn step(&mut self, fresh: Option<Timed>, imu_t_us: u64) -> Option<GnssSample> {
        if let Some(timed) = fresh
            && let Some(old) = self.pending.replace(Pending { timed, waited: false })
        {
            self.stats.displaced = self.stats.displaced.saturating_add(1);
            return Some(old.timed.sample);
        }
        let p = self.pending.as_mut()?;
        if p.timed.hold && imu_t_us < p.timed.sample.t_us {
            p.waited = true;
            return None;
        }
        let p = self.pending.take()?;
        let s = &mut self.stats;
        match (p.timed.hold, p.waited) {
            (false, _) => s.at_arrival = s.at_arrival.saturating_add(1),
            (true, true) => s.on_time = s.on_time.saturating_add(1),
            (true, false) => {
                s.late = s.late.saturating_add(1);
                s.lateness.add(imu_t_us.saturating_sub(p.timed.sample.t_us));
            }
        }
        Some(p.timed.sample)
    }

    pub fn stats(&self) -> ReleaseStats {
        self.stats
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gps_clock::{ClockState, Pvt};
    use crate::sample::GnssReading;
    use std::vec::Vec;

    const DELAY_US: u64 = 70_000;
    const IMU_PERIOD_US: u64 = 1_000;

    fn sample(t_us: u64, seq: u32) -> GnssSample {
        GnssReading {
            fix_type: 3,
            lat_e7: Some(254_000_001),
            lon_e7: Some(-801_000_002),
            alt_mm: Some(12_345),
            speed_mm_s: None,
            course_cdeg: None,
            sats_used: Some(12),
            hdop_x100: None,
            vdop_x100: None,
            time: None,
            date: None,
            lat_std_mm: Some(900),
            lon_std_mm: Some(900),
            alt_std_mm: Some(1500),
            vel_ned_mm_s: None,
        }
        .sample(t_us, seq)
    }

    fn timed(t_us: u64, seq: u32, hold: bool) -> Timed {
        Timed { sample: sample(t_us, seq), hold }
    }

    fn run(release: &mut Release, arrivals: &[(u64, Timed)], from_us: u64, to_us: u64) -> Vec<(u64, u32)> {
        let mut out = Vec::new();
        let mut t_us = from_us;
        while t_us < to_us {
            let fresh = arrivals.iter().find(|(at_us, _)| *at_us > t_us.saturating_sub(IMU_PERIOD_US) && *at_us <= t_us).map(|&(_, t)| t);
            if let Some(g) = release.step(fresh, t_us) {
                out.push((t_us, g.seq));
            }
            t_us += IMU_PERIOD_US;
        }
        out
    }

    #[test]
    fn a_held_fix_is_released_at_the_first_step_whose_imu_time_reaches_its_t_us_and_not_before() {
        let mut r = Release::new();
        let out = run(&mut r, &[(1_063_000, timed(1_070_000, 1, true))], 1_000_000, 1_200_000);
        assert_eq!(out, [(1_070_000, 1)]);
        let mut r = Release::new();
        let out = run(&mut r, &[(1_063_500, timed(1_069_500, 2, true))], 1_000_000, 1_200_000);
        assert_eq!(out, [(1_070_000, 2)]);
        assert_eq!(r.stats(), ReleaseStats { on_time: 1, ..ReleaseStats::ZERO });
    }

    #[test]
    fn a_fix_arriving_after_its_t_us_is_released_at_once_counted_late_with_its_lateness() {
        let mut r = Release::new();
        let arrivals = [(1_095_000, timed(1_070_000, 1, true)), (1_271_000, timed(1_270_000, 2, true)), (1_412_000, timed(1_470_000, 3, true))];
        let out = run(&mut r, &arrivals, 1_000_000, 1_600_000);
        assert_eq!(out, [(1_095_000, 1), (1_271_000, 2), (1_470_000, 3)]);
        let s = r.stats();
        assert_eq!((s.on_time, s.late, s.at_arrival, s.displaced), (1, 2, 0, 0));
        assert_eq!((s.lateness.count, s.lateness.min_us, s.lateness.max_us), (2, 1_000, 25_000));
        assert_eq!(s.lateness.bins[0], 1);
        assert_eq!(s.lateness.bins[5], 1);
        assert_eq!(s.lateness.median_upper_us(), Some(5_000));
    }

    #[test]
    fn a_fallback_fix_is_released_on_the_step_that_sees_it_whatever_its_t_us_as_today() {
        let mut r = Release::new();
        let arrivals = [(1_063_000, timed(1_063_000, 1, false)), (1_263_000, timed(1_990_000, 2, false))];
        let out = run(&mut r, &arrivals, 1_000_000, 1_400_000);
        assert_eq!(out, [(1_063_000, 1), (1_263_000, 2)]);
        assert_eq!(r.stats(), ReleaseStats { at_arrival: 2, ..ReleaseStats::ZERO });
        for (t_us, fresh) in [(5u64, None), (6, Some(timed(9, 3, false))), (7, None), (8, Some(timed(2, 4, false)))] {
            let today = fresh.map(|t| t.sample);
            assert_eq!(r.step(fresh, t_us), today);
        }
    }

    #[test]
    fn a_newer_fix_arriving_while_one_is_held_releases_the_held_one_at_once_and_drops_none() {
        let mut r = Release::new();
        let arrivals = [(1_010_000, timed(1_110_000, 1, true)), (1_090_000, timed(1_190_000, 2, true))];
        let out = run(&mut r, &arrivals, 1_000_000, 1_300_000);
        assert_eq!(out, [(1_090_000, 1), (1_190_000, 2)]);
        let s = r.stats();
        assert_eq!((s.on_time, s.late, s.displaced), (1, 0, 1));
    }

    #[test]
    fn negative_control_releasing_on_arrival_would_put_the_fix_63_ms_before_its_t_us() {
        let mut r = Release::new();
        let out = run(&mut r, &[(1_063_000, timed(1_070_000, 1, false))], 1_000_000, 1_200_000);
        assert_ne!(out, [(1_070_000, 1)]);
        let mut r = Release::new();
        let out = run(&mut r, &[(1_063_000, timed(1_070_000, 1, true))], 1_000_000, 1_200_000);
        assert_eq!(out, [(1_070_000, 1)]);
    }

    #[test]
    fn the_histogram_median_is_the_upper_edge_of_the_middle_bin_capped_by_the_max_and_the_last_bin_holds_the_overflow() {
        let mut h = Histogram::<4>::new(10);
        assert_eq!(h.median_upper_us(), None);
        for us in [3, 12, 14, 15, 39, 1_000] {
            h.add(us);
        }
        assert_eq!(h.bins, [1, 3, 0, 2]);
        assert_eq!((h.count, h.min_us, h.max_us), (6, 3, 1_000));
        assert_eq!(h.median_upper_us(), Some(20));
        let mut h = Histogram::<4>::new(10);
        h.add(7);
        assert_eq!(h.median_upper_us(), Some(7));
    }

    struct Board {
        clock: GpsClock,
        t0_us: u64,
        tow0_s: u32,
    }

    impl Board {
        fn new() -> Self {
            Board { clock: GpsClock::new(), t0_us: 5_000_000, tow0_s: 300_000 }
        }

        fn truth_us(&self, s: u32, j: u32) -> u64 {
            self.t0_us + u64::from(s) * 1_000_000 + u64::from(j) * 200_000
        }

        fn itow_ms(&self, s: u32, j: u32) -> u32 {
            (self.tow0_s + s) * 1000 + 200 * j
        }

        fn second(&mut self, s: u32, stamper: &mut Stamper, latency_us: u64) -> Vec<(u64, Option<u64>)> {
            self.clock.on_edge(self.truth_us(s, 0));
            let mut out = Vec::new();
            for j in 0..5 {
                let itow_ms = self.itow_ms(s, j);
                let nano_ns = ((itow_ms % 1000) * 1_000_000) as i32;
                let arrival_us = self.truth_us(s, j) + latency_us;
                self.clock.on_pvt(Pvt { itow_ms, nano_ns, t_acc_ns: 30, valid_time: true, arrival_us });
                out.push((self.truth_us(s, j), stamper.stamp(&self.clock, itow_ms, nano_ns, arrival_us)));
            }
            out
        }
    }

    #[test]
    fn the_producer_stamps_epoch_plus_delay_once_the_clock_locks_and_falls_back_before_and_on_a_refused_epoch() {
        let mut board = Board::new();
        let mut acquiring = Stamper::new(DELAY_US);
        let mut s = 0;
        while board.clock.state() != ClockState::Locked {
            board.second(s, &mut acquiring, 63_000);
            s += 1;
            assert!(s < 30);
        }
        assert!(acquiring.stats().fallback >= 50, "{:?}", acquiring.stats());
        let mut locked = Stamper::new(DELAY_US);
        for k in 0..20 {
            for (truth_us, t) in board.second(s + k, &mut locked, 37_000 + u64::from(k) * 3_000) {
                assert_eq!(t, Some(truth_us + DELAY_US));
            }
        }
        let st = locked.stats();
        assert_eq!((st.epoch, st.fallback), (100, 0));
        assert_eq!((st.arrival.min_us, st.arrival.max_us, st.arrival.count), (37_000, 94_000, 100));
        assert_eq!(st.arrival.median_upper_us(), Some(70_000));
        let late_s = s + 20;
        let top_us = board.truth_us(late_s, 0);
        board.clock.on_edge(top_us);
        let itow_ms = board.itow_ms(late_s, 0);
        assert_eq!(locked.stamp(&board.clock, itow_ms, 0, top_us + 251_000), None);
        assert_eq!(locked.stamp(&board.clock, itow_ms, 0, top_us - 1_000), None);
        assert_eq!(locked.stamp(&board.clock, itow_ms, 0, top_us + 250_000), Some(top_us + DELAY_US));
        assert_eq!((locked.stats().epoch, locked.stats().fallback), (101, 2));
    }

    #[test]
    fn negative_control_an_unlocked_clock_never_stamps_an_epoch() {
        let mut board = Board::new();
        let mut stamper = Stamper::new(DELAY_US);
        for s in 0..5 {
            for (_, t) in board.second(s, &mut stamper, 63_000) {
                assert_eq!(t, None);
            }
        }
        assert_eq!(stamper.stats().epoch, 0);
        assert_eq!(stamper.stats().fallback, 25);
    }

    #[test]
    fn a_locked_stamp_released_by_the_stepper_puts_the_fusion_horizon_on_the_true_epoch() {
        let mut board = Board::new();
        let mut stamper = Stamper::new(DELAY_US);
        let mut s = 0;
        while board.clock.state() != ClockState::Locked {
            board.second(s, &mut stamper, 63_000);
            s += 1;
        }
        let mut release = Release::new();
        for (truth_us, t) in board.second(s, &mut stamper, 63_000) {
            let t_us = t.unwrap();
            let arrival_us = truth_us + 63_000;
            let mut imu_us = arrival_us;
            let mut out = release.step(Some(timed(t_us, 0, true)), imu_us);
            while out.is_none() {
                imu_us += IMU_PERIOD_US;
                out = release.step(None, imu_us);
            }
            assert_eq!(imu_us - DELAY_US, truth_us);
        }
    }
}
