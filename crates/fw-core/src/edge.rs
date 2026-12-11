use core::future::{Future, poll_fn};
use core::sync::atomic::{AtomicBool, AtomicU16, AtomicU32, Ordering, fence};
use core::task::Poll;

use atomic_waker::AtomicWaker;

const READ_ATTEMPTS: u32 = 4;

pub const STORM_EDGES: u32 = 4;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Edge {
    pub t_us: u64,
    pub seq: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mark {
    Level,
    Edge { t_us: u64 },
    Blackout { t_us: u64 },
}

pub struct EdgeSlot {
    seq: AtomicU32,
    lo: AtomicU32,
    hi: AtomicU32,
    consumed: AtomicU32,
    storms: AtomicU32,
    armed: AtomicBool,
    waker: AtomicWaker,
}

impl EdgeSlot {
    pub const fn new() -> Self {
        Self {
            seq: AtomicU32::new(0),
            lo: AtomicU32::new(0),
            hi: AtomicU32::new(0),
            consumed: AtomicU32::new(0),
            storms: AtomicU32::new(0),
            armed: AtomicBool::new(false),
            waker: AtomicWaker::new(),
        }
    }

    pub fn armed(&self) -> bool {
        self.armed.load(Ordering::Acquire)
    }

    pub fn storms(&self) -> u32 {
        self.storms.load(Ordering::Relaxed)
    }

    pub fn stamp(&self, t_us: u64, guarded: bool) -> bool {
        let seq = self.seq.load(Ordering::Relaxed);
        self.seq.store(seq.wrapping_add(1), Ordering::Relaxed);
        fence(Ordering::Release);
        self.lo.store(t_us as u32, Ordering::Relaxed);
        self.hi.store((t_us >> 32) as u32, Ordering::Relaxed);
        let seq = seq.wrapping_add(2);
        self.seq.store(seq, Ordering::Release);
        let unconsumed = seq.wrapping_sub(self.consumed.load(Ordering::Relaxed)) / 2;
        let keep = !guarded || unconsumed <= STORM_EDGES;
        if !keep {
            self.armed.store(false, Ordering::Release);
            self.storms.store(self.storms().wrapping_add(1), Ordering::Relaxed);
        }
        self.waker.wake();
        keep
    }

    pub fn read(&self) -> Option<Edge> {
        for _ in 0..READ_ATTEMPTS {
            let before = self.seq.load(Ordering::Acquire);
            if before & 1 != 0 {
                continue;
            }
            let lo = self.lo.load(Ordering::Relaxed);
            let hi = self.hi.load(Ordering::Relaxed);
            fence(Ordering::Acquire);
            if self.seq.load(Ordering::Relaxed) == before {
                return Some(Edge {
                    t_us: u64::from(hi) << 32 | u64::from(lo),
                    seq: before,
                });
            }
        }
        None
    }

    fn arm(&self) {
        self.consumed.store(self.seq.load(Ordering::Acquire) & !1, Ordering::Relaxed);
        self.armed.store(true, Ordering::Release);
    }

    fn consume(&self, seq: u32) {
        self.consumed.store(seq, Ordering::Relaxed);
    }

    fn consumed(&self) -> u32 {
        self.consumed.load(Ordering::Relaxed)
    }
}

impl Default for EdgeSlot {
    fn default() -> Self {
        Self::new()
    }
}

pub struct Blackout {
    seq: AtomicU32,
}

impl Blackout {
    pub const fn new() -> Self {
        Self {
            seq: AtomicU32::new(0),
        }
    }

    pub fn begin(&self) {
        self.seq.fetch_add(1, Ordering::SeqCst);
    }

    pub fn end(&self) {
        self.seq.fetch_add(1, Ordering::SeqCst);
    }

    pub fn read(&self) -> u32 {
        self.seq.load(Ordering::Acquire)
    }
}

impl Default for Blackout {
    fn default() -> Self {
        Self::new()
    }
}

pub trait Pad {
    fn is_high(&self) -> bool;
    fn arm(&self);
}

pub struct Stamped<'a, P> {
    pad: P,
    slot: &'a EdgeSlot,
    blackout: &'a Blackout,
    seen: u32,
}

impl<'a, P: Pad> Stamped<'a, P> {
    pub fn new(pad: P, slot: &'a EdgeSlot, blackout: &'a Blackout) -> Self {
        Self {
            pad,
            slot,
            blackout,
            seen: blackout.read(),
        }
    }

    pub fn is_high(&self) -> bool {
        self.pad.is_high()
    }

    pub fn wait(&mut self) -> impl Future<Output = Mark> + '_ {
        if !self.slot.armed() {
            self.slot.arm();
            self.pad.arm();
        }
        if !self.pad.is_high()
            && let Some(edge) = self.slot.read()
        {
            self.slot.consume(edge.seq);
        }
        poll_fn(|cx| {
            self.slot.waker.register(cx.waker());
            if let Some(edge) = self.fresh() {
                let t_us = self.slot.armed().then_some(edge.t_us);
                return Poll::Ready(self.finish(t_us));
            }
            if self.pad.is_high() {
                return Poll::Ready(self.finish(None));
            }
            Poll::Pending
        })
    }

    fn fresh(&self) -> Option<Edge> {
        let edge = self.slot.read()?;
        if edge.seq == self.slot.consumed() {
            return None;
        }
        self.slot.consume(edge.seq);
        Some(edge)
    }

    fn finish(&mut self, t_us: Option<u64>) -> Mark {
        let now = self.blackout.read();
        let clear = now == self.seen && now & 1 == 0;
        self.seen = now;
        match t_us {
            None => Mark::Level,
            Some(t_us) if clear => Mark::Edge { t_us },
            Some(t_us) => Mark::Blackout { t_us },
        }
    }
}

pub struct Observer<'a> {
    slot: &'a EdgeSlot,
    blackout: &'a Blackout,
    seen: u32,
}

impl<'a> Observer<'a> {
    pub fn new(slot: &'a EdgeSlot, blackout: &'a Blackout) -> Self {
        Self {
            slot,
            blackout,
            seen: blackout.read(),
        }
    }

    pub fn begin(&mut self) {
        if self.slot.armed() {
            if let Some(edge) = self.slot.read() {
                self.slot.consume(edge.seq);
            }
        } else {
            self.slot.arm();
        }
        self.seen = self.blackout.read();
    }

    pub fn take(&mut self) -> Mark {
        let edge = self
            .slot
            .read()
            .filter(|edge| self.slot.armed() && edge.seq != self.slot.consumed());
        let now = self.blackout.read();
        let clear = now == self.seen && now & 1 == 0;
        match edge {
            None => Mark::Level,
            Some(edge) => {
                self.slot.consume(edge.seq);
                if clear {
                    Mark::Edge { t_us: edge.t_us }
                } else {
                    Mark::Blackout { t_us: edge.t_us }
                }
            }
        }
    }
}

pub fn paired_us(edge_us: Option<u64>, wake_us: u64, read_us: u64, period_us: u32) -> Option<u64> {
    let edge_us = edge_us?;
    let window_us = u64::from(period_us - period_us / 4);
    (edge_us <= wake_us && wake_us <= read_us && read_us - edge_us < window_us).then_some(edge_us)
}

pub const LAG_BIN_US: u32 = 16;

pub const LAG_BINS: usize = 64;

pub struct Lags {
    bins: [AtomicU16; LAG_BINS],
    max_us: AtomicU32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LagSummary {
    pub count: u32,
    pub median_from_us: u32,
    pub median_to_us: u32,
    pub max_us: u32,
}

impl Lags {
    pub const fn new() -> Self {
        Self {
            bins: [const { AtomicU16::new(0) }; LAG_BINS],
            max_us: AtomicU32::new(0),
        }
    }

    pub fn add(&self, lag_us: u64) {
        let lag_us = u32::try_from(lag_us).unwrap_or(u32::MAX);
        let at = usize::try_from(lag_us / LAG_BIN_US).unwrap_or(LAG_BINS).min(LAG_BINS - 1);
        if let Some(bin) = self.bins.get(at) {
            let n = bin.load(Ordering::Relaxed);
            bin.store(n.saturating_add(1), Ordering::Relaxed);
        }
        self.max_us.fetch_max(lag_us, Ordering::Relaxed);
    }

    pub fn drain(&self) -> LagSummary {
        let mut counts = [0u16; LAG_BINS];
        for (count, bin) in counts.iter_mut().zip(&self.bins) {
            *count = bin.swap(0, Ordering::Relaxed);
        }
        let max_us = self.max_us.swap(0, Ordering::Relaxed);
        let count = counts.iter().map(|&n| u32::from(n)).sum::<u32>();
        let mut below = 0u32;
        let at = counts
            .iter()
            .position(|&n| {
                below += u32::from(n);
                2 * below >= count && count > 0
            })
            .unwrap_or(0);
        let from_us = at as u32 * LAG_BIN_US;
        let to_us = if at == LAG_BINS - 1 { max_us } else { from_us + LAG_BIN_US };
        LagSummary {
            count,
            median_from_us: if count == 0 { 0 } else { from_us },
            median_to_us: if count == 0 { 0 } else { to_us.max(from_us) },
            max_us,
        }
    }
}

impl Default for Lags {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::pin::pin;
    use core::task::{Context, Waker};
    use std::boxed::Box;
    use std::cell::Cell;
    use std::rc::Rc;
    use std::sync::Arc;
    use std::sync::atomic::AtomicUsize;
    use std::task::Wake;

    #[derive(Clone)]
    struct FakePad {
        level: Rc<Cell<bool>>,
        arms: Rc<Cell<u32>>,
    }

    impl Pad for FakePad {
        fn is_high(&self) -> bool {
            self.level.get()
        }

        fn arm(&self) {
            self.arms.set(self.arms.get() + 1);
        }
    }

    struct Count(AtomicUsize);

    impl Wake for Count {
        fn wake(self: Arc<Self>) {
            self.0.fetch_add(1, Ordering::Relaxed);
        }
    }

    struct Rig {
        slot: &'static EdgeSlot,
        blackout: &'static Blackout,
        level: Rc<Cell<bool>>,
        arms: Rc<Cell<u32>>,
        stamped: Stamped<'static, FakePad>,
    }

    fn rig() -> Rig {
        let slot: &'static EdgeSlot = Box::leak(Box::new(EdgeSlot::new()));
        let blackout: &'static Blackout = Box::leak(Box::new(Blackout::new()));
        let pad = FakePad {
            level: Rc::new(Cell::new(false)),
            arms: Rc::new(Cell::new(0)),
        };
        let (level, arms) = (pad.level.clone(), pad.arms.clone());
        let mut stamped = Stamped::new(pad, slot, blackout);
        assert_eq!(poll_once(&mut stamped), Poll::Pending);
        Rig {
            slot,
            blackout,
            level,
            arms,
            stamped,
        }
    }

    fn poll_once(stamped: &mut Stamped<'static, FakePad>) -> Poll<Mark> {
        let mut fut = pin!(stamped.wait());
        fut.as_mut().poll(&mut Context::from_waker(Waker::noop()))
    }

    #[test]
    fn a_stamp_round_trips_through_the_slot_with_64_bits_and_counts_edges_in_steps_of_2() {
        let slot = EdgeSlot::new();
        assert_eq!(slot.read(), Some(Edge { t_us: 0, seq: 0 }));
        assert!(slot.stamp(0x1_2345_6789, false));
        assert_eq!(slot.read(), Some(Edge { t_us: 0x1_2345_6789, seq: 2 }));
        assert!(slot.stamp(u64::MAX, false));
        assert_eq!(slot.read(), Some(Edge { t_us: u64::MAX, seq: 4 }));
    }

    #[test]
    fn a_read_during_a_write_gives_no_stamp() {
        let slot = EdgeSlot::new();
        slot.stamp(10, false);
        slot.seq.fetch_add(1, Ordering::Relaxed);
        assert_eq!(slot.read(), None);
        slot.seq.fetch_add(1, Ordering::Relaxed);
        assert_eq!(slot.read().map(|e| e.seq), Some(4));
    }

    #[test]
    fn the_first_wait_arms_the_slot_and_the_pad_and_takes_the_stamps_before_it_as_consumed() {
        let slot: &'static EdgeSlot = Box::leak(Box::new(EdgeSlot::new()));
        let blackout: &'static Blackout = Box::leak(Box::new(Blackout::new()));
        slot.stamp(5, true);
        let pad = FakePad {
            level: Rc::new(Cell::new(true)),
            arms: Rc::new(Cell::new(0)),
        };
        let arms = pad.arms.clone();
        let mut stamped = Stamped::new(pad, slot, blackout);
        assert!(!slot.armed());
        assert_eq!(arms.get(), 0);
        assert_eq!(poll_once(&mut stamped), Poll::Ready(Mark::Level));
        assert!(slot.armed());
        assert_eq!(arms.get(), 1);
        assert_eq!(poll_once(&mut stamped), Poll::Ready(Mark::Level));
        assert_eq!(arms.get(), 1);
    }

    #[test]
    fn an_edge_while_waiting_wakes_the_waiter_and_delivers_its_stamp_once() {
        let mut r = rig();
        let count = Arc::new(Count(AtomicUsize::new(0)));
        let waker = Waker::from(count.clone());
        let mut cx = Context::from_waker(&waker);
        {
            let mut fut = pin!(r.stamped.wait());
            assert_eq!(fut.as_mut().poll(&mut cx), Poll::Pending);
            r.level.set(true);
            assert!(r.slot.stamp(1_000, true));
            assert_eq!(count.0.load(Ordering::Relaxed), 1);
            assert_eq!(fut.as_mut().poll(&mut cx), Poll::Ready(Mark::Edge { t_us: 1_000 }));
        }
        assert_eq!(poll_once(&mut r.stamped), Poll::Ready(Mark::Level));
        r.level.set(false);
        assert_eq!(poll_once(&mut r.stamped), Poll::Pending);
    }

    #[test]
    fn a_stamp_taken_before_the_wait_with_the_line_still_high_is_delivered_at_once() {
        let mut r = rig();
        r.level.set(true);
        r.slot.stamp(2_000, true);
        assert_eq!(poll_once(&mut r.stamped), Poll::Ready(Mark::Edge { t_us: 2_000 }));
    }

    #[test]
    fn a_line_high_with_no_stamp_completes_without_one_so_a_lost_edge_never_stalls() {
        let mut r = rig();
        r.level.set(true);
        assert_eq!(poll_once(&mut r.stamped), Poll::Ready(Mark::Level));
        assert_eq!(poll_once(&mut r.stamped), Poll::Ready(Mark::Level));
    }

    #[test]
    fn a_stamp_whose_line_is_already_low_at_the_wait_is_stale_and_does_not_complete_it() {
        let mut r = rig();
        r.slot.stamp(3_000, true);
        assert_eq!(poll_once(&mut r.stamped), Poll::Pending);
        r.level.set(true);
        assert_eq!(poll_once(&mut r.stamped), Poll::Ready(Mark::Level));
    }

    #[test]
    fn an_edge_after_a_pending_poll_with_the_line_low_again_still_completes_the_wait() {
        let mut r = rig();
        let mut fut = pin!(r.stamped.wait());
        let mut cx = Context::from_waker(Waker::noop());
        assert_eq!(fut.as_mut().poll(&mut cx), Poll::Pending);
        r.slot.stamp(4_000, true);
        r.level.set(false);
        assert_eq!(fut.as_mut().poll(&mut cx), Poll::Ready(Mark::Edge { t_us: 4_000 }));
    }

    #[test]
    fn two_edges_before_one_wait_deliver_the_later_stamp() {
        let mut r = rig();
        r.level.set(true);
        r.slot.stamp(5_000, true);
        r.slot.stamp(6_250, true);
        assert_eq!(poll_once(&mut r.stamped), Poll::Ready(Mark::Edge { t_us: 6_250 }));
    }

    #[test]
    fn a_guarded_line_disarms_on_the_fifth_unconsumed_edge_counts_it_and_rearms_at_the_next_wait() {
        let mut r = rig();
        r.level.set(true);
        assert_eq!(poll_once(&mut r.stamped), Poll::Ready(Mark::Level));
        for i in 1..=STORM_EDGES {
            assert!(r.slot.stamp(u64::from(i), true));
        }
        assert!(r.slot.armed());
        assert!(!r.slot.stamp(5, true));
        assert!(!r.slot.armed());
        assert_eq!(r.slot.storms(), 1);
        assert_eq!(r.arms.get(), 1);
        assert_eq!(poll_once(&mut r.stamped), Poll::Ready(Mark::Level));
        assert!(r.slot.armed());
        assert_eq!(r.arms.get(), 2);
        r.slot.stamp(7_000, true);
        assert_eq!(poll_once(&mut r.stamped), Poll::Ready(Mark::Edge { t_us: 7_000 }));
        assert_eq!(r.slot.storms(), 1);
    }

    #[test]
    fn a_disarm_while_waiting_completes_the_wait_without_a_stamp() {
        let mut r = rig();
        let mut fut = pin!(r.stamped.wait());
        let mut cx = Context::from_waker(Waker::noop());
        assert_eq!(fut.as_mut().poll(&mut cx), Poll::Pending);
        for i in 0..=STORM_EDGES {
            r.slot.stamp(u64::from(i), true);
        }
        assert!(!r.slot.armed());
        assert_eq!(fut.as_mut().poll(&mut cx), Poll::Ready(Mark::Level));
        assert_eq!(r.slot.storms(), 1);
    }

    #[test]
    fn consumed_edges_keep_a_guarded_line_armed_and_an_unguarded_line_never_disarms() {
        let mut r = rig();
        r.level.set(true);
        for i in 0..100u64 {
            r.slot.stamp(i + 1, true);
            assert_eq!(poll_once(&mut r.stamped), Poll::Ready(Mark::Edge { t_us: i + 1 }));
        }
        assert_eq!(r.slot.storms(), 0);
        let slot = EdgeSlot::new();
        for i in 0..100u64 {
            assert!(slot.stamp(i, false));
        }
        assert_eq!(slot.storms(), 0);
    }

    #[test]
    fn the_storm_guard_counts_unconsumed_edges_across_the_sequence_wrap() {
        let slot = EdgeSlot::new();
        slot.seq.store(u32::MAX - 3, Ordering::Relaxed);
        slot.arm();
        for _ in 0..STORM_EDGES {
            assert!(slot.stamp(1, true));
        }
        assert!(!slot.stamp(1, true));
    }

    #[test]
    fn a_stamp_taken_across_a_flash_blackout_is_marked_and_the_next_one_is_clear() {
        let mut r = rig();
        r.level.set(true);
        r.slot.stamp(1_000, true);
        r.blackout.begin();
        r.blackout.end();
        assert_eq!(poll_once(&mut r.stamped), Poll::Ready(Mark::Blackout { t_us: 1_000 }));
        r.slot.stamp(2_000, true);
        assert_eq!(poll_once(&mut r.stamped), Poll::Ready(Mark::Edge { t_us: 2_000 }));
    }

    #[test]
    fn a_stamp_taken_or_consumed_inside_a_blackout_is_marked_until_one_whole_wait_follows_its_end() {
        let mut r = rig();
        r.level.set(true);
        r.blackout.begin();
        r.slot.stamp(1_000, true);
        assert_eq!(poll_once(&mut r.stamped), Poll::Ready(Mark::Blackout { t_us: 1_000 }));
        r.slot.stamp(2_000, true);
        assert_eq!(poll_once(&mut r.stamped), Poll::Ready(Mark::Blackout { t_us: 2_000 }));
        r.blackout.end();
        r.slot.stamp(3_000, true);
        assert_eq!(poll_once(&mut r.stamped), Poll::Ready(Mark::Blackout { t_us: 3_000 }));
        r.slot.stamp(4_000, true);
        assert_eq!(poll_once(&mut r.stamped), Poll::Ready(Mark::Edge { t_us: 4_000 }));
    }

    fn observer() -> (&'static EdgeSlot, &'static Blackout, Observer<'static>) {
        let slot: &'static EdgeSlot = Box::leak(Box::new(EdgeSlot::new()));
        let blackout: &'static Blackout = Box::leak(Box::new(Blackout::new()));
        (slot, blackout, Observer::new(slot, blackout))
    }

    #[test]
    fn an_observer_arms_at_its_first_wait_and_takes_the_stamp_of_the_edge_that_ended_it_once() {
        let (slot, _, mut obs) = observer();
        assert!(!slot.armed());
        obs.begin();
        assert!(slot.armed());
        assert!(slot.stamp(1_000, true));
        assert_eq!(obs.take(), Mark::Edge { t_us: 1_000 });
        assert_eq!(obs.take(), Mark::Level);
    }

    #[test]
    fn an_observer_wait_with_no_edge_takes_no_stamp_and_a_stamp_before_the_wait_is_stale() {
        let (slot, _, mut obs) = observer();
        obs.begin();
        assert_eq!(obs.take(), Mark::Level);
        slot.stamp(2_000, true);
        obs.begin();
        assert_eq!(obs.take(), Mark::Level);
        slot.stamp(3_000, true);
        assert_eq!(obs.take(), Mark::Edge { t_us: 3_000 });
    }

    #[test]
    fn an_observer_marks_a_stamp_when_a_flash_blackout_began_or_was_open_during_its_wait() {
        let (slot, blackout, mut obs) = observer();
        obs.begin();
        blackout.begin();
        blackout.end();
        slot.stamp(1_000, true);
        assert_eq!(obs.take(), Mark::Blackout { t_us: 1_000 });
        blackout.begin();
        obs.begin();
        slot.stamp(2_000, true);
        assert_eq!(obs.take(), Mark::Blackout { t_us: 2_000 });
        blackout.end();
        obs.begin();
        slot.stamp(3_000, true);
        assert_eq!(obs.take(), Mark::Edge { t_us: 3_000 });
    }

    #[test]
    fn an_observed_line_disarms_on_the_fifth_unconsumed_edge_takes_no_stamp_then_and_rearms_at_the_next_wait() {
        let (slot, _, mut obs) = observer();
        obs.begin();
        for i in 1..=STORM_EDGES {
            assert!(slot.stamp(u64::from(i), true));
        }
        assert!(!slot.stamp(5, true));
        assert_eq!(slot.storms(), 1);
        assert_eq!(obs.take(), Mark::Level);
        obs.begin();
        assert!(slot.armed());
        assert!(slot.stamp(9_000, true));
        assert_eq!(obs.take(), Mark::Edge { t_us: 9_000 });
        assert_eq!(slot.storms(), 1);
    }

    #[test]
    fn a_blackout_between_two_level_wakes_marks_nothing() {
        let mut r = rig();
        r.level.set(true);
        assert_eq!(poll_once(&mut r.stamped), Poll::Ready(Mark::Level));
        r.blackout.begin();
        r.blackout.end();
        assert_eq!(poll_once(&mut r.stamped), Poll::Ready(Mark::Level));
        r.slot.stamp(5_000, true);
        assert_eq!(poll_once(&mut r.stamped), Poll::Ready(Mark::Edge { t_us: 5_000 }));
    }

    #[test]
    fn a_clean_edge_before_the_wake_times_the_sample_when_the_read_ends_within_three_quarters_of_a_period() {
        assert_eq!(paired_us(Some(1_000), 1_150, 1_600, 20_000), Some(1_000));
        assert_eq!(paired_us(Some(1_000), 1_000, 15_999, 20_000), Some(1_000));
        assert_eq!(paired_us(Some(1_000), 1_150, 16_000, 20_000), None);
        assert_eq!(paired_us(Some(1_000), 1_150, 30_000, 20_000), None);
    }

    #[test]
    fn no_stamp_a_stamp_after_the_wake_or_a_read_before_the_wake_falls_back_to_the_wake() {
        assert_eq!(paired_us(None, 1_150, 1_600, 20_000), None);
        assert_eq!(paired_us(Some(1_151), 1_150, 1_600, 20_000), None);
        assert_eq!(paired_us(Some(1_000), 1_150, 1_149, 20_000), None);
        assert_eq!(paired_us(Some(1_000), 1_150, 1_600, 0), None);
    }

    #[test]
    fn the_read_window_follows_the_period_of_the_configured_rate() {
        assert_eq!(paired_us(Some(0), 100, 1_874, 2_500), Some(0));
        assert_eq!(paired_us(Some(0), 100, 1_875, 2_500), None);
        assert_eq!(paired_us(Some(0), 100, 7_499, 10_000), Some(0));
        assert_eq!(paired_us(Some(0), 100, 7_500, 10_000), None);
    }

    #[test]
    fn the_observer_stamp_of_the_wait_is_paired_once_and_a_stale_one_never() {
        let (slot, _, mut obs) = observer();
        obs.begin();
        slot.stamp(5_000, true);
        let edge_us = match obs.take() {
            Mark::Edge { t_us } => Some(t_us),
            _ => None,
        };
        assert_eq!(paired_us(edge_us, 5_120, 5_700, 10_000), Some(5_000));
        obs.begin();
        let again = match obs.take() {
            Mark::Edge { t_us } => Some(t_us),
            _ => None,
        };
        assert_eq!(paired_us(again, 15_120, 15_700, 10_000), None);
    }

    #[test]
    fn the_lag_median_is_the_bin_of_the_middle_sample_and_the_max_is_exact_and_drain_clears_both() {
        let lags = Lags::new();
        assert_eq!(lags.drain(), LagSummary { count: 0, median_from_us: 0, median_to_us: 0, max_us: 0 });
        for lag_us in [3, 40, 41, 47, 900] {
            lags.add(lag_us);
        }
        assert_eq!(lags.drain(), LagSummary { count: 5, median_from_us: 32, median_to_us: 48, max_us: 900 });
        assert_eq!(lags.drain().count, 0);
        for lag_us in [10, 20] {
            lags.add(lag_us);
        }
        assert_eq!(lags.drain(), LagSummary { count: 2, median_from_us: 0, median_to_us: 16, max_us: 20 });
    }

    #[test]
    fn lags_past_the_last_bin_count_there_with_the_max_as_its_top() {
        let lags = Lags::new();
        for lag_us in [5_000, 7_000, u64::MAX] {
            lags.add(lag_us);
        }
        let top_us = (LAG_BINS as u32 - 1) * LAG_BIN_US;
        assert_eq!(lags.drain(), LagSummary { count: 3, median_from_us: top_us, median_to_us: u32::MAX, max_us: u32::MAX });
    }
}
