use core::future::poll_fn;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering, fence};
use core::task::{Poll, Waker};

use atomic_waker::AtomicWaker;

const READ_ATTEMPTS: u32 = 4;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Edge {
    pub t_us: u64,
    pub count: u32,
}

pub struct EdgeSlot {
    armed: AtomicBool,
    seq: AtomicU32,
    lo: AtomicU32,
    hi: AtomicU32,
    waker: AtomicWaker,
}

impl EdgeSlot {
    pub const fn new() -> Self {
        Self {
            armed: AtomicBool::new(false),
            seq: AtomicU32::new(0),
            lo: AtomicU32::new(0),
            hi: AtomicU32::new(0),
            waker: AtomicWaker::new(),
        }
    }

    pub fn arm(&self) {
        self.armed.store(true, Ordering::Release);
    }

    pub fn armed(&self) -> bool {
        self.armed.load(Ordering::Acquire)
    }

    pub fn stamp(&self, t_us: u64) {
        let seq = self.seq.load(Ordering::Relaxed);
        self.seq.store(seq.wrapping_add(1), Ordering::Relaxed);
        fence(Ordering::Release);
        self.lo.store(t_us as u32, Ordering::Relaxed);
        self.hi.store((t_us >> 32) as u32, Ordering::Relaxed);
        self.seq.store(seq.wrapping_add(2), Ordering::Release);
        self.waker.wake();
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
                    count: before / 2,
                });
            }
        }
        None
    }

    fn register(&self, waker: &Waker) {
        self.waker.register(waker);
    }
}

impl Default for EdgeSlot {
    fn default() -> Self {
        Self::new()
    }
}

pub trait Level {
    fn is_high(&self) -> bool;
}

pub struct Stamped<'a, L> {
    line: L,
    slot: &'a EdgeSlot,
    consumed: u32,
}

impl<'a, L: Level> Stamped<'a, L> {
    pub fn new(line: L, slot: &'a EdgeSlot) -> Self {
        slot.arm();
        let consumed = slot.read().map_or(0, |e| e.count);
        Self {
            line,
            slot,
            consumed,
        }
    }

    pub fn is_high(&self) -> bool {
        self.line.is_high()
    }

    pub async fn wait(&mut self) -> Option<u64> {
        let seen = self.slot.read().map(|e| e.count);
        if !self.line.is_high()
            && let Some(count) = seen
        {
            self.consumed = count;
        }
        poll_fn(|cx| {
            self.slot.register(cx.waker());
            if let Some(t_us) = self.fresh() {
                return Poll::Ready(Some(t_us));
            }
            if self.line.is_high() {
                return Poll::Ready(self.fresh());
            }
            Poll::Pending
        })
        .await
    }

    fn fresh(&mut self) -> Option<u64> {
        let edge = self.slot.read()?;
        if edge.count == self.consumed {
            return None;
        }
        self.consumed = edge.count;
        Some(edge.t_us)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::future::Future;
    use core::pin::pin;
    use core::task::Context;
    use std::boxed::Box;
    use std::cell::Cell;
    use std::rc::Rc;
    use std::sync::Arc;
    use std::sync::atomic::AtomicUsize;
    use std::task::Wake;

    #[derive(Clone)]
    struct FakeLine(Rc<Cell<bool>>);

    impl Level for FakeLine {
        fn is_high(&self) -> bool {
            self.0.get()
        }
    }

    struct Count(AtomicUsize);

    impl Wake for Count {
        fn wake(self: Arc<Self>) {
            self.0.fetch_add(1, Ordering::Relaxed);
        }
    }

    fn setup() -> (&'static EdgeSlot, Rc<Cell<bool>>, Stamped<'static, FakeLine>) {
        let slot: &'static EdgeSlot = Box::leak(Box::new(EdgeSlot::new()));
        let level = Rc::new(Cell::new(false));
        let stamped = Stamped::new(FakeLine(level.clone()), slot);
        (slot, level, stamped)
    }

    fn poll_once(stamped: &mut Stamped<'static, FakeLine>) -> Poll<Option<u64>> {
        let mut fut = pin!(stamped.wait());
        fut.as_mut().poll(&mut Context::from_waker(Waker::noop()))
    }

    #[test]
    fn a_stamp_round_trips_through_the_slot_with_64_bits_and_counts_edges() {
        let slot = EdgeSlot::new();
        assert_eq!(slot.read(), Some(Edge { t_us: 0, count: 0 }));
        slot.stamp(0x1_2345_6789);
        assert_eq!(slot.read(), Some(Edge { t_us: 0x1_2345_6789, count: 1 }));
        slot.stamp(u64::MAX);
        assert_eq!(slot.read(), Some(Edge { t_us: u64::MAX, count: 2 }));
    }

    #[test]
    fn a_read_during_a_write_gives_no_stamp() {
        let slot = EdgeSlot::new();
        slot.stamp(10);
        slot.seq.fetch_add(1, Ordering::Relaxed);
        assert_eq!(slot.read(), None);
        slot.seq.fetch_add(1, Ordering::Relaxed);
        assert_eq!(slot.read().map(|e| e.count), Some(2));
    }

    #[test]
    fn new_arms_the_slot_and_takes_the_stamps_before_it_as_consumed() {
        let slot: &'static EdgeSlot = Box::leak(Box::new(EdgeSlot::new()));
        slot.stamp(5);
        assert!(!slot.armed());
        let level = Rc::new(Cell::new(false));
        let mut stamped = Stamped::new(FakeLine(level), slot);
        assert!(slot.armed());
        assert_eq!(poll_once(&mut stamped), Poll::Pending);
    }

    #[test]
    fn an_edge_while_waiting_wakes_the_waiter_and_delivers_its_stamp_once() {
        let (slot, level, mut stamped) = setup();
        let count = Arc::new(Count(AtomicUsize::new(0)));
        let waker = Waker::from(count.clone());
        let mut cx = Context::from_waker(&waker);
        {
            let mut fut = pin!(stamped.wait());
            assert_eq!(fut.as_mut().poll(&mut cx), Poll::Pending);
            level.set(true);
            slot.stamp(1_000);
            assert_eq!(count.0.load(Ordering::Relaxed), 1);
            assert_eq!(fut.as_mut().poll(&mut cx), Poll::Ready(Some(1_000)));
        }
        assert_eq!(poll_once(&mut stamped), Poll::Ready(None));
        level.set(false);
        assert_eq!(poll_once(&mut stamped), Poll::Pending);
    }

    #[test]
    fn a_stamp_taken_before_the_wait_with_the_line_still_high_is_delivered_at_once() {
        let (slot, level, mut stamped) = setup();
        level.set(true);
        slot.stamp(2_000);
        assert_eq!(poll_once(&mut stamped), Poll::Ready(Some(2_000)));
    }

    #[test]
    fn a_line_high_with_no_stamp_completes_without_one_so_a_lost_edge_never_stalls() {
        let (_slot, level, mut stamped) = setup();
        level.set(true);
        assert_eq!(poll_once(&mut stamped), Poll::Ready(None));
        assert_eq!(poll_once(&mut stamped), Poll::Ready(None));
    }

    #[test]
    fn a_stamp_whose_line_is_already_low_at_the_wait_is_stale_and_does_not_complete_it() {
        let (slot, level, mut stamped) = setup();
        slot.stamp(3_000);
        assert_eq!(poll_once(&mut stamped), Poll::Pending);
        level.set(true);
        assert_eq!(poll_once(&mut stamped), Poll::Ready(None));
    }

    #[test]
    fn an_edge_after_a_pending_poll_with_the_line_low_again_still_completes_the_wait() {
        let (slot, level, mut stamped) = setup();
        let mut fut = pin!(stamped.wait());
        let mut cx = Context::from_waker(Waker::noop());
        assert_eq!(fut.as_mut().poll(&mut cx), Poll::Pending);
        slot.stamp(4_000);
        level.set(false);
        assert_eq!(fut.as_mut().poll(&mut cx), Poll::Ready(Some(4_000)));
    }

    #[test]
    fn two_edges_before_one_wait_deliver_the_later_stamp() {
        let (slot, level, mut stamped) = setup();
        level.set(true);
        slot.stamp(5_000);
        slot.stamp(6_250);
        assert_eq!(poll_once(&mut stamped), Poll::Ready(Some(6_250)));
    }
}
