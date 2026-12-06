use core::marker::PhantomData;
use core::sync::atomic::{AtomicU32, Ordering};

const CLOSED: u32 = 1 << 31;

pub struct LeaseGate {
    state: AtomicU32,
}

const _: () = assert!(core::mem::size_of::<LeaseGate>() == core::mem::size_of::<u32>());

pub struct Lease<'a> {
    gate: &'a LeaseGate,
    _not_send: PhantomData<*const ()>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Drain {
    Drained,
    Wait,
    Busy,
}

impl LeaseGate {
    pub const fn new() -> Self {
        Self {
            state: AtomicU32::new(0),
        }
    }

    pub fn try_lease(&self) -> Option<Lease<'_>> {
        self.state
            .try_update(Ordering::Acquire, Ordering::Relaxed, |s| {
                if s & CLOSED != 0 || s & !CLOSED == !CLOSED {
                    None
                } else {
                    Some(s + 1)
                }
            })
            .ok()
            .map(|_| Lease {
                gate: self,
                _not_send: PhantomData,
            })
    }

    pub fn close(&self) {
        self.state.fetch_or(CLOSED, Ordering::AcqRel);
    }

    pub fn reopen(&self) {
        self.state.fetch_and(!CLOSED, Ordering::AcqRel);
    }

    pub fn is_closed(&self) -> bool {
        self.state.load(Ordering::Acquire) & CLOSED != 0
    }

    pub fn active(&self) -> u32 {
        self.state.load(Ordering::Acquire) & !CLOSED
    }

    pub fn quiesced(&self) -> bool {
        self.state.load(Ordering::Acquire) == CLOSED
    }

    pub fn drain_step(&self, waited_ms: u32, limit_ms: u32) -> Drain {
        if self.quiesced() {
            Drain::Drained
        } else if waited_ms >= limit_ms {
            Drain::Busy
        } else {
            Drain::Wait
        }
    }
}

impl Default for LeaseGate {
    fn default() -> Self {
        Self::new()
    }
}

impl Drop for Lease<'_> {
    fn drop(&mut self) {
        self.gate.state.fetch_sub(1, Ordering::Release);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    trait AmbiguousIfSend<A> {
        fn some_item() {}
    }
    impl<T: ?Sized> AmbiguousIfSend<()> for T {}
    impl<T: ?Sized + Send> AmbiguousIfSend<u8> for T {}

    const _: () = {
        let _ = <Lease<'static> as AmbiguousIfSend<_>>::some_item;
    };

    #[test]
    fn leases_count_and_drop() {
        let g = LeaseGate::new();
        let a = g.try_lease();
        let b = g.try_lease();
        assert!(a.is_some() && b.is_some());
        assert_eq!(g.active(), 2);
        drop(a);
        assert_eq!(g.active(), 1);
        drop(b);
        assert_eq!(g.active(), 0);
        assert!(!g.quiesced(), "an open gate is never quiesced");
    }

    #[test]
    fn drain_after_the_holder_drops() {
        let g = LeaseGate::new();
        let held = g.try_lease();
        g.close();
        assert_eq!(g.drain_step(0, 200), Drain::Wait);
        assert_eq!(g.drain_step(199, 200), Drain::Wait);
        assert!(!g.quiesced());
        drop(held);
        assert_eq!(g.drain_step(5, 200), Drain::Drained);
        assert!(g.quiesced());
    }

    #[test]
    fn drained_at_once_without_a_holder() {
        let g = LeaseGate::new();
        g.close();
        assert_eq!(g.drain_step(0, 200), Drain::Drained);
    }

    #[test]
    fn timeout_is_busy_and_never_quiesced() {
        let g = LeaseGate::new();
        let _held = g.try_lease();
        g.close();
        assert_eq!(g.drain_step(200, 200), Drain::Busy);
        assert_eq!(g.drain_step(1000, 200), Drain::Busy);
        assert!(!g.quiesced());
    }

    #[test]
    fn no_lease_while_closed() {
        let g = LeaseGate::new();
        g.close();
        assert!(g.try_lease().is_none());
        assert_eq!(g.active(), 0);
        assert!(g.quiesced(), "a refused lease leaves no count behind");
    }

    #[test]
    fn reopen_admits_again() {
        let g = LeaseGate::new();
        g.close();
        assert!(g.try_lease().is_none());
        g.reopen();
        assert!(!g.is_closed());
        let l = g.try_lease();
        assert!(l.is_some());
        assert_eq!(g.active(), 1);
        g.close();
        assert_eq!(g.drain_step(0, 200), Drain::Wait);
        drop(l);
        assert_eq!(g.drain_step(0, 200), Drain::Drained);
    }

    #[test]
    fn stays_closed_without_reopen() {
        let g = LeaseGate::new();
        g.close();
        for _ in 0..3 {
            assert!(g.try_lease().is_none());
        }
        assert!(g.is_closed());
    }
}
