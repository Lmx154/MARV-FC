pub const WEEK_MS: u32 = 604_800_000;
pub const HOLDOVER_GROWTH_NS_PER_S: i64 = 500;
pub const HOLDOVER_LIMIT_NS: i64 = 500_000;
pub const T_ACC_LIMIT_NS: u32 = 1_000;
pub const LATENCY_MAX_US: u64 = 250_000;

const WEEK_S: i128 = 604_800;
const NS_PER_S: i128 = 1_000_000_000;
const PS_PER_S: i128 = 1_000_000_000_000;
const NS_PER_MS: i128 = 1_000_000;
const ACQUIRE_WINDOW_NS: i128 = 1_000_000;
const LOCKED_WINDOW_NS: i128 = 20_000;
const LOCK_RESIDUAL_NS: i128 = 10_000;
const LOCK_COUNT: u32 = 10;
const RATE_LIMIT_PPT: i128 = 100_000_000;
const NANO_LIMIT_NS: i128 = 500_000;
const LATENCY_MAX_NS: i128 = 250_000_000;
const PVT_MAX_AGE_NS: i128 = 2_000_000_000;
const HOLDOVER_AFTER_NS: i128 = 1_500_000_000;
const ACQUIRE_TIMEOUT_NS: i128 = 5_000_000_000;
const FILTER_DEPTH: u32 = 32;
const REACQUIRE_DEPTH: u32 = 8;
const ACQUIRE_REJECTS: u32 = 3;
const LOCKED_REJECTS: u32 = 5;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ClockState {
    Unlocked,
    Acquiring,
    Locked,
    Holdover,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Pvt {
    pub itow_ms: u32,
    pub nano_ns: i32,
    pub t_acc_ns: u32,
    pub valid_time: bool,
    pub arrival_us: u64,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct ClockStatus {
    pub state: ClockState,
    pub rate_ppb: i32,
    pub residual_ns: i32,
    pub accepted: u32,
    pub rejected_window: u32,
    pub rejected_label: u32,
    pub rejected_tacc: u32,
    pub rejected_time: u32,
    pub lock_losses: u32,
    pub holdover_entries: u32,
    pub top_board_us: u64,
    pub top_tow_s: u32,
    pub top_board_ns: i64,
    pub rate_ppt: i64,
}

#[derive(Clone, Copy)]
struct Fix {
    gps_ns: i64,
    arrival_ns: i64,
    usable: bool,
    t_acc_ok: bool,
}

#[derive(Clone)]
pub struct GpsClock {
    state: ClockState,
    top_board_ns: i64,
    top_tow_s: u32,
    rate_ppt: i64,
    depth: u32,
    good_run: u32,
    reject_run: u32,
    residual_ns: i64,
    fix: Option<Fix>,
    accepted: u32,
    rejected_window: u32,
    rejected_label: u32,
    rejected_tacc: u32,
    rejected_time: u32,
    lock_losses: u32,
    holdover_entries: u32,
}

impl Default for GpsClock {
    fn default() -> Self {
        Self::new()
    }
}

fn div_round(a: i128, b: i128) -> i128 {
    (a + b / 2).div_euclid(b)
}

fn wrap_week_ns(dt_ns: i128) -> i128 {
    let week_ns = WEEK_S * NS_PER_S;
    (dt_ns + week_ns / 2).rem_euclid(week_ns) - week_ns / 2
}

fn epoch_gps_ns(itow_ms: u32, nano_ns: i32) -> Option<i64> {
    if itow_ms >= WEEK_MS {
        return None;
    }
    let grid_ns = i128::from(itow_ms % 1000) * NS_PER_MS;
    let frac_ns = i128::from(nano_ns).rem_euclid(NS_PER_S);
    let offset_ns = (frac_ns - grid_ns + NS_PER_S / 2).rem_euclid(NS_PER_S) - NS_PER_S / 2;
    let d_ns = if offset_ns.abs() <= NANO_LIMIT_NS { offset_ns } else { 0 };
    i64::try_from(i128::from(itow_ms) * NS_PER_MS + d_ns).ok()
}

fn board_ns(us: u64) -> Option<i64> {
    i64::try_from(i128::from(us) * 1000).ok()
}

fn clamp_i32(v: i128) -> i32 {
    i32::try_from(v.clamp(i128::from(i32::MIN), i128::from(i32::MAX))).unwrap_or(0)
}

impl GpsClock {
    pub const fn new() -> Self {
        Self {
            state: ClockState::Unlocked,
            top_board_ns: 0,
            top_tow_s: 0,
            rate_ppt: 0,
            depth: 0,
            good_run: 0,
            reject_run: 0,
            residual_ns: 0,
            fix: None,
            accepted: 0,
            rejected_window: 0,
            rejected_label: 0,
            rejected_tacc: 0,
            rejected_time: 0,
            lock_losses: 0,
            holdover_entries: 0,
        }
    }

    pub fn state(&self) -> ClockState {
        self.state
    }

    pub fn on_pvt(&mut self, pvt: Pvt) {
        let Some(arrival_ns) = board_ns(pvt.arrival_us) else {
            self.fix = None;
            return;
        };
        self.tick_ns(arrival_ns);
        self.fix = Some(match epoch_gps_ns(pvt.itow_ms, pvt.nano_ns) {
            Some(gps_ns) => Fix { gps_ns, arrival_ns, usable: pvt.valid_time, t_acc_ok: pvt.t_acc_ns <= T_ACC_LIMIT_NS },
            None => Fix { gps_ns: 0, arrival_ns, usable: false, t_acc_ok: false },
        });
    }

    pub fn tick(&mut self, now_us: u64) {
        if let Some(now_ns) = board_ns(now_us) {
            self.tick_ns(now_ns);
        }
    }

    fn sigma_ns(&self, now_ns: i64) -> i128 {
        (i128::from(now_ns) - i128::from(self.top_board_ns)).max(0) * i128::from(HOLDOVER_GROWTH_NS_PER_S) / NS_PER_S
    }

    fn unlock(&mut self, lost: bool) {
        if lost {
            self.lock_losses = self.lock_losses.saturating_add(1);
        }
        self.state = ClockState::Unlocked;
        self.good_run = 0;
        self.reject_run = 0;
    }

    fn tick_ns(&mut self, now_ns: i64) {
        let age_ns = i128::from(now_ns) - i128::from(self.top_board_ns);
        if self.state == ClockState::Acquiring && age_ns > ACQUIRE_TIMEOUT_NS {
            self.unlock(false);
        }
        if self.state == ClockState::Locked && age_ns > HOLDOVER_AFTER_NS {
            self.state = ClockState::Holdover;
            self.holdover_entries = self.holdover_entries.saturating_add(1);
        }
        if self.state == ClockState::Holdover && self.sigma_ns(now_ns) > i128::from(HOLDOVER_LIMIT_NS) {
            self.unlock(true);
        }
    }

    fn reject(&mut self) {
        self.good_run = 0;
        self.reject_run = self.reject_run.saturating_add(1);
        match self.state {
            ClockState::Acquiring if self.reject_run >= ACQUIRE_REJECTS => self.unlock(false),
            ClockState::Locked | ClockState::Holdover if self.reject_run >= LOCKED_REJECTS => self.unlock(true),
            _ => {}
        }
    }

    fn reject_window(&mut self) {
        self.rejected_window = self.rejected_window.saturating_add(1);
        self.reject();
    }

    fn anchor(&mut self, edge_ns: i64, tow_s: i128, depth: u32, residual_ns: i64) {
        self.state = ClockState::Acquiring;
        self.top_board_ns = edge_ns;
        self.top_tow_s = u32::try_from(tow_s.rem_euclid(WEEK_S)).unwrap_or(0);
        self.depth = depth;
        self.good_run = 0;
        self.reject_run = 0;
        self.residual_ns = residual_ns;
        self.accepted = self.accepted.saturating_add(1);
    }

    pub fn on_edge(&mut self, edge_us: u64) {
        let Some(edge_ns) = board_ns(edge_us) else {
            self.reject_window();
            return;
        };
        self.tick_ns(edge_ns);
        let fresh = |f: &Fix| f.usable && (i128::from(edge_ns) - i128::from(f.arrival_ns)).abs() <= PVT_MAX_AGE_NS;
        let Some(fix) = self.fix.filter(fresh) else {
            self.rejected_time = self.rejected_time.saturating_add(1);
            return;
        };
        if !fix.t_acc_ok {
            self.rejected_tacc = self.rejected_tacc.saturating_add(1);
            return;
        }
        let edge = i128::from(edge_ns);
        let top = i128::from(self.top_board_ns);
        let gps_at_edge_ns = i128::from(fix.gps_ns) + edge - i128::from(fix.arrival_ns);
        if self.state == ClockState::Unlocked {
            let tow_s = (gps_at_edge_ns + NS_PER_S - 1).div_euclid(NS_PER_S);
            if tow_s * NS_PER_S - gps_at_edge_ns > LATENCY_MAX_NS {
                self.rejected_label = self.rejected_label.saturating_add(1);
                return;
            }
            self.anchor(edge_ns, tow_s, 1, 0);
            return;
        }
        let rate_ppt = i128::from(self.rate_ppt);
        let period_ps = PS_PER_S + rate_ppt;
        let n = div_round((edge - top) * 1000, period_ps);
        if n < 1 {
            self.reject_window();
            return;
        }
        let predicted_ns = top + div_round(n * period_ps, 1000);
        let residual = edge - predicted_ns;
        let Ok(residual_ns) = i64::try_from(residual) else {
            self.reject_window();
            return;
        };
        self.residual_ns = residual_ns;
        let tow_s = (i128::from(self.top_tow_s) + n).rem_euclid(WEEK_S);
        let latency_ns = wrap_week_ns(tow_s * NS_PER_S - gps_at_edge_ns);
        if !(0..=LATENCY_MAX_NS).contains(&latency_ns) {
            self.rejected_label = self.rejected_label.saturating_add(1);
            self.reject();
            return;
        }
        let window_ns = match self.state {
            ClockState::Acquiring => ACQUIRE_WINDOW_NS,
            ClockState::Holdover => (LOCKED_WINDOW_NS + self.sigma_ns(edge_ns)).min(ACQUIRE_WINDOW_NS),
            _ => LOCKED_WINDOW_NS,
        };
        if residual.abs() > window_ns {
            self.reject_window();
            return;
        }
        if self.state == ClockState::Holdover {
            if residual.abs() > LOCKED_WINDOW_NS {
                self.anchor(edge_ns, tow_s, REACQUIRE_DEPTH, residual_ns);
                return;
            }
            self.state = ClockState::Locked;
        }
        let k = self.depth.saturating_add(1).min(FILTER_DEPTH);
        let kk = i128::from(k);
        let span = kk * (kk + 1);
        let Ok(new_top_ns) = i64::try_from(predicted_ns + div_round(residual * 2 * (2 * kk - 1), span)) else {
            self.reject_window();
            return;
        };
        let step_ppt = div_round(residual * 6 * 1000, span * n);
        self.accepted = self.accepted.saturating_add(1);
        self.reject_run = 0;
        self.depth = k;
        self.top_board_ns = new_top_ns;
        self.top_tow_s = u32::try_from(tow_s).unwrap_or(0);
        self.rate_ppt = i64::try_from((rate_ppt + step_ppt).clamp(-RATE_LIMIT_PPT, RATE_LIMIT_PPT)).unwrap_or(0);
        if self.state == ClockState::Acquiring {
            if residual.abs() < LOCK_RESIDUAL_NS {
                self.good_run = self.good_run.saturating_add(1);
            } else {
                self.good_run = 0;
            }
            if self.good_run >= LOCK_COUNT {
                self.state = ClockState::Locked;
            }
        }
    }

    pub fn epoch_board_us(&self, itow_ms: u32, nano_ns: i32) -> Option<u64> {
        if !matches!(self.state, ClockState::Locked | ClockState::Holdover) {
            return None;
        }
        let gps_ns = i128::from(epoch_gps_ns(itow_ms, nano_ns)?);
        let dt_ns = wrap_week_ns(gps_ns - i128::from(self.top_tow_s) * NS_PER_S);
        let elapsed_ns = dt_ns + div_round(dt_ns * i128::from(self.rate_ppt), PS_PER_S);
        if elapsed_ns.abs() * i128::from(HOLDOVER_GROWTH_NS_PER_S) > i128::from(HOLDOVER_LIMIT_NS) * NS_PER_S {
            return None;
        }
        u64::try_from(div_round(i128::from(self.top_board_ns) + elapsed_ns, 1000)).ok()
    }

    pub fn fix_board_us(&self, itow_ms: u32, nano_ns: i32, arrival_us: u64) -> Option<u64> {
        let epoch_us = self.epoch_board_us(itow_ms, nano_ns)?;
        let latency_us = arrival_us.checked_sub(epoch_us)?;
        (latency_us <= LATENCY_MAX_US).then_some(epoch_us)
    }

    pub fn status(&self) -> ClockStatus {
        let top_board_us = match self.state {
            ClockState::Unlocked => 0,
            _ => u64::try_from(div_round(i128::from(self.top_board_ns), 1000)).unwrap_or(0),
        };
        ClockStatus {
            state: self.state,
            rate_ppb: clamp_i32(div_round(i128::from(self.rate_ppt), 1000)),
            residual_ns: clamp_i32(i128::from(self.residual_ns)),
            accepted: self.accepted,
            rejected_window: self.rejected_window,
            rejected_label: self.rejected_label,
            rejected_tacc: self.rejected_tacc,
            rejected_time: self.rejected_time,
            lock_losses: self.lock_losses,
            holdover_entries: self.holdover_entries,
            top_board_us,
            top_tow_s: self.top_tow_s,
            top_board_ns: match self.state {
                ClockState::Unlocked => 0,
                _ => self.top_board_ns,
            },
            rate_ppt: self.rate_ppt,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ring_contract::Rng;
    use std::vec::Vec;

    const T_ACC_GOOD_NS: u32 = 30;

    fn grid_nano(itow_ms: u32) -> i32 {
        ((itow_ms % 1000) * 1_000_000) as i32
    }

    fn good_pvt(itow_ms: u32, arrival_us: u64) -> Pvt {
        Pvt { itow_ms, nano_ns: grid_nano(itow_ms), t_acc_ns: T_ACC_GOOD_NS, valid_time: true, arrival_us }
    }

    struct Check {
        itow_ms: u32,
        nano_ns: i32,
        arrival_us: u64,
        truth_us: u64,
        epoch_us: Option<u64>,
        fix_us: Option<u64>,
        state: ClockState,
    }

    struct Sim {
        clock: GpsClock,
        rng: Rng,
        t0_ns: i128,
        board_ppb: i128,
        tow0_s: i128,
        noise_ns: i128,
        t_acc_ns: u32,
        valid_time: bool,
    }

    impl Sim {
        fn new(board_ppb: i128, tow0_s: i128) -> Self {
            Sim {
                clock: GpsClock::new(),
                rng: Rng(0x9E37_79B9_7F4A_7C15),
                t0_ns: 12_345_678_901,
                board_ppb,
                tow0_s,
                noise_ns: 1000,
                t_acc_ns: T_ACC_GOOD_NS,
                valid_time: true,
            }
        }

        fn board_at_ns(&self, gps_ns: i128) -> i128 {
            self.t0_ns + gps_ns + gps_ns * self.board_ppb / 1_000_000_000
        }

        fn us(ns: i128) -> u64 {
            div_round(ns, 1000) as u64
        }

        fn gauss_ns(&mut self) -> i128 {
            let mut sum = 0i128;
            for _ in 0..12 {
                sum += (self.rng.next() >> 11) as i128 % 1_000_000;
            }
            (sum - 6_000_000) * self.noise_ns / 1_000_000
        }

        fn second(&mut self, s: i128, edge: bool, extra_edges_ns: &[i128]) -> Vec<Check> {
            enum Ev {
                Edge(u64),
                Fix(u32, i32, u64, u64),
            }
            let mut evs: Vec<(u64, Ev)> = Vec::new();
            let top_ns = s * 1_000_000_000;
            if edge {
                let jitter = self.gauss_ns();
                let e = Self::us(self.board_at_ns(top_ns) + jitter);
                evs.push((e, Ev::Edge(e)));
            }
            for &off in extra_edges_ns {
                let e = Self::us(self.board_at_ns(top_ns + off));
                evs.push((e, Ev::Edge(e)));
            }
            let tow_ms = ((self.tow0_s + s).rem_euclid(WEEK_S) * 1000) as u32;
            for j in 0..5u32 {
                let itow_ms = (tow_ms + 200 * j) % WEEK_MS;
                let epoch_ns = top_ns + i128::from(200 * j) * 1_000_000;
                let truth_us = Self::us(self.board_at_ns(epoch_ns));
                let latency_us = 37_000 + (self.rng.next() >> 11) % 58_000;
                let arrival_us = truth_us + latency_us;
                evs.push((arrival_us, Ev::Fix(itow_ms, grid_nano(itow_ms), arrival_us, truth_us)));
            }
            evs.sort_by_key(|e| e.0);
            let mut out = Vec::new();
            for (_, ev) in evs {
                match ev {
                    Ev::Edge(e) => self.clock.on_edge(e),
                    Ev::Fix(itow_ms, nano_ns, arrival_us, truth_us) => {
                        self.clock.on_pvt(Pvt {
                            itow_ms,
                            nano_ns,
                            t_acc_ns: self.t_acc_ns,
                            valid_time: self.valid_time,
                            arrival_us,
                        });
                        out.push(Check {
                            itow_ms,
                            nano_ns,
                            arrival_us,
                            truth_us,
                            epoch_us: self.clock.epoch_board_us(itow_ms, nano_ns),
                            fix_us: self.clock.fix_board_us(itow_ms, nano_ns, arrival_us),
                            state: self.clock.state(),
                        });
                    }
                }
            }
            out
        }

        fn run_to_lock(&mut self, seconds: i128) -> i128 {
            for s in 0..seconds {
                self.second(s, true, &[]);
                if self.clock.state() == ClockState::Locked {
                    return s;
                }
            }
            panic!("no lock in {seconds} s: {:?}", self.clock.status());
        }
    }

    fn err_us(c: &Check) -> u64 {
        c.epoch_us.unwrap().abs_diff(c.truth_us)
    }

    #[test]
    fn perfect_pps_on_a_3_ppm_board_clock_locks_and_times_every_fix_within_2_us() {
        let mut sim = Sim::new(3_000, 400_000);
        let lock_s = sim.run_to_lock(30);
        assert!((10..=15).contains(&lock_s), "{lock_s}");
        let mut worst_us = 0;
        let mut worst_rate_ppb = 0;
        for s in lock_s + 1..lock_s + 300 {
            for c in sim.second(s, true, &[]) {
                assert_eq!(c.state, ClockState::Locked);
                assert_eq!(c.fix_us, c.epoch_us);
                worst_us = worst_us.max(err_us(&c));
            }
            worst_rate_ppb = worst_rate_ppb.max((sim.clock.status().rate_ppb - 3_000).abs());
        }
        let st = sim.clock.status();
        std::println!("lock at {lock_s} s, worst epoch error {worst_us} us, worst rate error {worst_rate_ppb} ppb, {st:?}");
        assert!(worst_us <= 2, "{worst_us}");
        assert!(worst_rate_ppb <= 100, "{worst_rate_ppb}");
        assert_eq!((st.rejected_window, st.rejected_label, st.lock_losses, st.holdover_entries), (0, 0, 0, 0));
        assert_eq!(i64::from(st.rate_ppb), (st.rate_ppt + 500).div_euclid(1000));
        assert_eq!(st.top_board_us, u64::try_from((st.top_board_ns + 500).div_euclid(1000)).unwrap());
        assert_eq!((GpsClock::new().status().top_board_ns, GpsClock::new().status().rate_ppt), (0, 0));
    }

    #[test]
    fn glitch_edges_are_rejected_and_do_not_disturb_the_lock() {
        let mut sim = Sim::new(-7_000, 300_000);
        let lock_s = sim.run_to_lock(30);
        for s in lock_s + 1..lock_s + 30 {
            sim.second(s, true, &[]);
        }
        let before = sim.clock.status();
        let glitches: [&[i128]; 4] = [&[500_000_000], &[40_000], &[-30_000], &[250_000_000, 750_000_000]];
        let mut count = 0;
        let mut worst_us = 0;
        for (i, s) in (lock_s + 30..lock_s + 70).enumerate() {
            let extra = glitches[i % glitches.len()];
            count += extra.len() as u32;
            for c in sim.second(s, true, extra) {
                assert_eq!(c.state, ClockState::Locked);
                worst_us = worst_us.max(err_us(&c));
            }
        }
        let after = sim.clock.status();
        let rejected = |st: &ClockStatus| st.rejected_window + st.rejected_label;
        std::println!("{count} glitches, worst epoch error {worst_us} us, {after:?}");
        assert_eq!(rejected(&after) - rejected(&before), count);
        assert_eq!(after.lock_losses, 0);
        assert!(worst_us <= 2, "{worst_us}");
    }

    #[test]
    fn mid_second_edge_while_unlocked_is_not_taken_as_the_top_of_a_second() {
        let mut sim = Sim::new(0, 300_000);
        sim.second(0, false, &[]);
        sim.second(1, false, &[600_000_000]);
        assert_eq!(sim.clock.state(), ClockState::Unlocked);
        assert_eq!(sim.clock.status().rejected_label, 1);
    }

    #[test]
    fn missing_pulses_bridge_through_holdover_and_return_to_lock() {
        let mut sim = Sim::new(3_000, 200_000);
        let lock_s = sim.run_to_lock(30);
        for s in lock_s + 1..lock_s + 40 {
            sim.second(s, true, &[]);
        }
        let start = lock_s + 40;
        let mut worst_us = 0;
        for s in start..start + 40 {
            let missing = s == start + 5 || (start + 15..start + 18).contains(&s);
            for c in sim.second(s, !missing, &[]) {
                assert!(matches!(c.state, ClockState::Locked | ClockState::Holdover), "{:?}", c.state);
                assert_eq!(c.fix_us, c.epoch_us);
                worst_us = worst_us.max(err_us(&c));
            }
        }
        let st = sim.clock.status();
        std::println!("worst epoch error across gaps {worst_us} us, {st:?}");
        assert_eq!(st.state, ClockState::Locked);
        assert_eq!((st.holdover_entries, st.lock_losses), (2, 0));
        assert!(worst_us <= 2, "{worst_us}");
    }

    #[test]
    fn pps_loss_holds_over_then_unlocks_at_the_bound_and_reacquires() {
        let mut sim = Sim::new(3_000, 100_000);
        let lock_s = sim.run_to_lock(30);
        for s in lock_s + 1..lock_s + 120 {
            sim.second(s, true, &[]);
        }
        let last_edge_s = lock_s + 119;
        let mut entered = None;
        let mut unlocked = None;
        let mut worst_excess_us = i128::MIN;
        for s in last_edge_s + 1..last_edge_s + 1100 {
            for c in sim.second(s, false, &[]) {
                if c.state == ClockState::Holdover && entered.is_none() {
                    entered = Some(s);
                }
                if c.state == ClockState::Unlocked && unlocked.is_none() {
                    unlocked = Some(s);
                }
                match c.epoch_us {
                    Some(e) => {
                        let since_s = s - last_edge_s;
                        let bound_us = i128::from(HOLDOVER_GROWTH_NS_PER_S) * since_s / 1000 + 2;
                        worst_excess_us = worst_excess_us.max(i128::from(e.abs_diff(c.truth_us)) - bound_us);
                    }
                    None => assert_eq!(c.state, ClockState::Unlocked),
                }
            }
        }
        let st = sim.clock.status();
        std::println!(
            "holdover at +{:?} s, unlocked at +{:?} s, worst error minus bound {worst_excess_us} us, {st:?}",
            entered.map(|s| s - last_edge_s),
            unlocked.map(|s| s - last_edge_s)
        );
        assert_eq!(entered, Some(last_edge_s + 1));
        assert_eq!(unlocked, Some(last_edge_s + 1000));
        assert!(worst_excess_us <= 0, "{worst_excess_us}");
        assert_eq!((st.state, st.holdover_entries, st.lock_losses), (ClockState::Unlocked, 1, 1));
        let restart = last_edge_s + 1100;
        let mut relock = None;
        for s in restart..restart + 30 {
            for c in sim.second(s, true, &[]) {
                if c.state == ClockState::Locked {
                    relock.get_or_insert(s);
                    assert!(err_us(&c) <= 2);
                }
            }
        }
        std::println!("relocked {:?} s after the pulses returned", relock.map(|s| s - restart));
        assert!(relock.is_some_and(|s| s - restart <= 15));
        assert_eq!(sim.clock.state(), ClockState::Locked);
    }

    #[test]
    fn a_fix_labelled_one_second_off_or_outside_the_latency_window_is_refused() {
        let mut sim = Sim::new(3_000, 300_000);
        let lock_s = sim.run_to_lock(30);
        let checks = sim.second(lock_s + 1, true, &[]);
        let clock = &sim.clock;
        for c in &checks {
            let epoch_us = c.epoch_us.unwrap();
            assert_eq!(clock.fix_board_us(c.itow_ms, c.nano_ns, c.arrival_us), Some(epoch_us));
            let earlier = c.itow_ms - 1000;
            let later = c.itow_ms + 1000;
            assert!(clock.epoch_board_us(earlier, grid_nano(earlier)).is_some());
            assert_eq!(clock.fix_board_us(earlier, grid_nano(earlier), c.arrival_us), None);
            assert_eq!(clock.fix_board_us(later, grid_nano(later), c.arrival_us), None);
            assert_eq!(clock.fix_board_us(c.itow_ms, c.nano_ns, epoch_us + LATENCY_MAX_US), Some(epoch_us));
            assert_eq!(clock.fix_board_us(c.itow_ms, c.nano_ns, epoch_us + LATENCY_MAX_US + 1), None);
            assert_eq!(clock.fix_board_us(c.itow_ms, c.nano_ns, epoch_us - 1), None);
        }
    }

    #[test]
    fn epochs_stay_exact_across_the_gps_week_rollover() {
        let mut sim = Sim::new(3_000, WEEK_S - 40);
        let lock_s = sim.run_to_lock(30);
        let mut wrapped = 0;
        for s in lock_s + 1..lock_s + 80 {
            for c in sim.second(s, true, &[]) {
                assert_eq!(c.state, ClockState::Locked);
                assert_eq!(c.fix_us, c.epoch_us);
                assert!(err_us(&c) <= 2, "{} {}", c.itow_ms, err_us(&c));
                if c.itow_ms < 60_000 {
                    wrapped += 1;
                }
            }
        }
        assert!(wrapped > 100);
        assert!(sim.clock.status().top_tow_s < 60);
        assert_eq!(sim.clock.epoch_board_us(WEEK_MS, 0), None);
        let before_wrap = sim.clock.epoch_board_us(WEEK_MS - 200, grid_nano(WEEK_MS - 200)).unwrap();
        let after_wrap = sim.clock.epoch_board_us(0, 0).unwrap();
        assert!(after_wrap.abs_diff(before_wrap + 200_000) <= 1);
    }

    #[test]
    fn nano_corrects_within_half_a_millisecond_and_is_ignored_beyond() {
        let mut sim = Sim::new(3_000, 300_000);
        let lock_s = sim.run_to_lock(30);
        sim.second(lock_s + 1, true, &[]);
        let clock = &sim.clock;
        let itow_ms = ((300_000 + lock_s as u32 + 1) * 1000) + 400;
        let grid = grid_nano(itow_ms);
        let e = clock.epoch_board_us(itow_ms, grid).unwrap() as i64;
        let at = |nano_ns: i32| clock.epoch_board_us(itow_ms, nano_ns).unwrap() as i64 - e;
        assert!((at(grid + 300_000) - 300).abs() <= 1);
        assert!((at(grid - 499_000) + 499).abs() <= 1);
        assert!((at(grid + 500_000) - 500).abs() <= 1);
        assert_eq!(at(grid + 500_001), 0);
        assert_eq!(at(grid + 700_000), 0);
        assert_eq!(at(grid - 600_000), 0);
        assert!((at(grid - 1_000_000_000 + 200_000) - 200).abs() <= 1);
        let top_ms = itow_ms - 400;
        let top = clock.epoch_board_us(top_ms, 0).unwrap() as i64;
        let at_top = |nano_ns: i32| clock.epoch_board_us(top_ms, nano_ns).unwrap() as i64 - top;
        assert!((at_top(-200_000) + 200).abs() <= 1);
        assert!((at_top(999_800_000) + 200).abs() <= 1);
        assert!((at_top(-999_800_000) - 200).abs() <= 1);
    }

    #[test]
    fn edges_are_refused_unless_the_latest_fix_has_valid_time_and_t_acc_within_1_us() {
        let mut sim = Sim::new(3_000, 300_000);
        sim.t_acc_ns = 1_001;
        for s in 0..40 {
            sim.second(s, true, &[]);
        }
        let st = sim.clock.status();
        assert_eq!((st.state, st.accepted, st.rejected_tacc), (ClockState::Unlocked, 0, 39));
        sim.t_acc_ns = T_ACC_GOOD_NS;
        sim.valid_time = false;
        for s in 40..80 {
            sim.second(s, true, &[]);
        }
        let st = sim.clock.status();
        assert_eq!((st.state, st.accepted, st.rejected_tacc, st.rejected_time), (ClockState::Unlocked, 0, 40, 40));
        sim.valid_time = true;
        sim.t_acc_ns = 1_000;
        for s in 80..100 {
            sim.second(s, true, &[]);
        }
        assert_eq!(sim.clock.state(), ClockState::Locked);
        sim.t_acc_ns = 1_001;
        let mut states = Vec::new();
        for s in 100..103 {
            states.extend(sim.second(s, true, &[]).iter().map(|c| c.state));
        }
        assert!(states.contains(&ClockState::Holdover), "{states:?}");
    }

    #[test]
    fn rate_is_clamped_at_100_ppm_and_a_clock_beyond_it_never_locks() {
        let mut sim = Sim::new(150_000, 300_000);
        for s in 0..120 {
            sim.second(s, true, &[]);
            assert_ne!(sim.clock.state(), ClockState::Locked);
        }
        assert_eq!(sim.clock.status().rate_ppb, 100_000);
    }

    struct LogEvent {
        edge: bool,
        stamp_us: u64,
        itow_ms: u32,
        valid: bool,
    }

    fn log197() -> Vec<LogEvent> {
        include_str!("gps_clock_log197.csv")
            .lines()
            .skip(1)
            .map(|line| {
                let f: Vec<&str> = line.split(',').collect();
                LogEvent { edge: f[0] == "e", stamp_us: f[1].parse().unwrap(), itow_ms: f[2].parse().unwrap(), valid: f[3] == "1" }
            })
            .collect()
    }

    #[test]
    fn replay_of_flight_197_with_core_0_wake_stamps_never_locks_and_never_labels_a_fix() {
        let events = log197();
        assert_eq!((events.iter().filter(|e| e.edge).count(), events.len()), (591, 3867));
        let mut clock = GpsClock::new();
        let mut seen = [0u32; 4];
        for ev in &events {
            if ev.edge {
                clock.on_edge(ev.stamp_us);
            } else {
                let pvt = Pvt { valid_time: ev.valid, ..good_pvt(ev.itow_ms, ev.stamp_us) };
                clock.on_pvt(pvt);
                assert_eq!(clock.epoch_board_us(ev.itow_ms, pvt.nano_ns), None);
                assert_eq!(clock.fix_board_us(ev.itow_ms, pvt.nano_ns, ev.stamp_us), None);
            }
            let st = clock.state();
            seen[st as usize] += 1;
            assert!(matches!(st, ClockState::Unlocked | ClockState::Acquiring), "{:?}", clock.status());
        }
        std::println!("log 197 replay: events per state [U, A, L, H] {seen:?}, {:?}", clock.status());
    }

    #[test]
    fn replay_of_flight_197_without_capture_jitter_locks_with_the_logged_fix_latency() {
        let events = log197();
        let edges: Vec<u64> = events.iter().filter(|e| e.edge).map(|e| e.stamp_us).collect();
        let nominal_us: i64 = 1_000_003;
        let pulse = |e: u64| div_round(i128::from(e) - i128::from(edges[0]), 1_000_000) as i64;
        let base = |e: u64| e as i64 - pulse(e) * nominal_us;
        let low = |set: &[u64]| set.iter().copied().min_by_key(|&e| base(e)).unwrap();
        let (first, last) = (low(&edges[..30]), low(&edges[edges.len() - 30..]));
        let (k1, b1, k2, b2) = (pulse(first), base(first), pulse(last), base(last));
        let clean = |k: i64| (k * nominal_us + b1 + (b2 - b1) * (k - k1) / (k2 - k1)) as u64;
        let mut merged: Vec<LogEvent> = events.into_iter().filter(|e| !e.edge).collect();
        let mut synthetic_and_logged = Vec::new();
        for &e in &edges {
            let synthetic = clean(pulse(e));
            merged.push(LogEvent { edge: true, stamp_us: synthetic, itow_ms: 0, valid: false });
            synthetic_and_logged.push((synthetic, e));
        }
        merged.sort_by_key(|e| (e.stamp_us, !e.edge));
        let mut clock = GpsClock::new();
        let mut locked_at = None;
        let mut labelled = 0;
        let mut after_lock = 0;
        let mut pairs = Vec::new();
        for ev in &merged {
            if ev.edge {
                clock.on_edge(ev.stamp_us);
                continue;
            }
            let pvt = Pvt { valid_time: ev.valid, ..good_pvt(ev.itow_ms, ev.stamp_us) };
            clock.on_pvt(pvt);
            if !matches!(clock.state(), ClockState::Locked | ClockState::Holdover) {
                assert!(locked_at.is_none(), "lost lock: {:?}", clock.status());
                continue;
            }
            locked_at.get_or_insert(ev.stamp_us);
            after_lock += 1;
            let Some(epoch_us) = clock.fix_board_us(ev.itow_ms, pvt.nano_ns, ev.stamp_us) else { continue };
            labelled += 1;
            if ev.itow_ms % 1000 == 0 {
                let Some(edge) = synthetic_and_logged.iter().find(|p| p.0.abs_diff(epoch_us) < 100_000) else { continue };
                assert!(epoch_us.abs_diff(edge.0) <= 2, "{epoch_us} {}", edge.0);
                pairs.push(((ev.stamp_us - epoch_us) as i64, (ev.stamp_us - edge.1) as i64));
            }
        }
        let latency: Vec<i64> = pairs.iter().map(|p| p.0).collect();
        let logged: Vec<i64> = pairs.iter().map(|p| p.1).collect();
        let mut gap: Vec<i64> = pairs.iter().map(|p| p.0 - p.1).collect();
        gap.sort();
        let span = |v: &[i64]| (*v.iter().min().unwrap(), *v.iter().max().unwrap());
        std::println!(
            "synthetic 197: locked at {locked_at:?} us, labelled {labelled}/{after_lock} fixes, {} top-of-second latencies {:?} us, logged Dly {:?} us, latency - Dly min {} p5 {} median {} p95 {} max {} us, {:?}",
            pairs.len(),
            span(&latency),
            span(&logged),
            gap[0],
            gap[gap.len() / 20],
            gap[gap.len() / 2],
            gap[gap.len() * 19 / 20],
            gap[gap.len() - 1],
            clock.status()
        );
        assert!(locked_at.is_some_and(|t| t < 90_000_000));
        let st = clock.status();
        assert_eq!((st.state, st.holdover_entries, st.lock_losses, st.rejected_window, st.rejected_label), (ClockState::Locked, 1, 0, 0, 0));
        assert_eq!(labelled, after_lock);
        assert!(pairs.len() > 500);
        let ((lo, hi), (logged_lo, logged_hi)) = (span(&latency), span(&logged));
        assert!((37_000..=95_000).contains(&logged_lo) && (37_000..=95_000).contains(&logged_hi));
        assert!(lo >= logged_lo - 50 && hi <= logged_hi + 1_000, "{lo} {hi}");
        assert!(gap[0] >= -50, "{}", gap[0]);
        assert!(gap[gap.len() / 2].abs() <= 50, "{}", gap[gap.len() / 2]);
    }

    #[test]
    fn arbitrary_input_sequences_never_panic() {
        let mut rng = Rng(0xD1B5_4A32_D192_ED03);
        let picks: [u64; 6] = [0, 1, u64::MAX, u64::MAX / 1000, i64::MAX as u64 / 1000, i64::MAX as u64 / 1000 + 1];
        for round in 0..400u64 {
            let mut clock = GpsClock::new();
            let mut now_us: u64 = rng.next() % 1_000_000_000;
            let mut tow_ms: u32 = (rng.next() % u64::from(WEEK_MS)) as u32;
            for _ in 0..600 {
                let r = rng.next();
                now_us = now_us.wrapping_add(match r % 7 {
                    0 => rng.next() % 10,
                    1 => 200_000,
                    2 => 1_000_000 + rng.next() % 40,
                    3 => rng.next() % 3_000_000,
                    _ => rng.next() % 300_000,
                });
                let stamp_us = if r.is_multiple_of(97) { picks[rng.below(picks.len())] } else { now_us };
                match (r >> 8) % 6 {
                    0 | 1 => clock.on_edge(stamp_us),
                    2 | 3 => {
                        tow_ms = if r.is_multiple_of(89) { rng.next() as u32 } else { tow_ms.wrapping_add(200) % WEEK_MS };
                        let nano_ns = if r.is_multiple_of(5) { rng.next() as i32 } else { grid_nano(tow_ms) };
                        let t_acc_ns = if r.is_multiple_of(11) { rng.next() as u32 } else { 20 };
                        clock.on_pvt(Pvt { itow_ms: tow_ms, nano_ns, t_acc_ns, valid_time: !r.is_multiple_of(13), arrival_us: stamp_us });
                    }
                    4 => clock.tick(stamp_us),
                    _ => {
                        let itow_ms = if r.is_multiple_of(3) { rng.next() as u32 } else { tow_ms };
                        let nano_ns = rng.next() as i32;
                        let epoch = clock.epoch_board_us(itow_ms, nano_ns);
                        let fix = clock.fix_board_us(itow_ms, nano_ns, stamp_us);
                        if epoch.is_some() || fix.is_some() {
                            assert!(matches!(clock.state(), ClockState::Locked | ClockState::Holdover));
                        }
                    }
                }
                let st = clock.status();
                assert!(st.rate_ppb.abs() <= 100_000, "{round} {st:?}");
                assert!(st.top_tow_s < WEEK_S as u32);
            }
        }
        let mut sim = Sim::new(-40_000, 1_000);
        for s in 0..2_000 {
            let r = sim.rng.next();
            sim.noise_ns = [1_000, 5_000, 30_000][(r % 3) as usize];
            sim.t_acc_ns = if r.is_multiple_of(17) { 5_000 } else { 20 };
            let extra: &[i128] = if r.is_multiple_of(7) { &[333_000_000] } else { &[] };
            for c in sim.second(s, !r.is_multiple_of(9), extra) {
                if c.epoch_us.is_some() {
                    assert!(matches!(c.state, ClockState::Locked | ClockState::Holdover));
                }
            }
        }
    }
}
