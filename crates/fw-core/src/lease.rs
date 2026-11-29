//! `LeaseGate`: the leases on an external memory region (the PSRAM) that a flash operation can unmap.
//!
//! A task that holds a slice of the region across an `.await` takes a [`Lease`] first and drops it after the
//! last use of the slice; a flash saver [`close`](LeaseGate::close)s the gate (no new lease), waits for the
//! active leases to drain ([`drain_step`](LeaseGate::drain_step), bounded), runs the flash operation only when
//! [`quiesced`](LeaseGate::quiesced), and [`reopen`](LeaseGate::reopen)s the gate after it (not after a failed
//! remap: the region then stays closed). The state is one word in SRAM; a lease is `!Send`, so it stays on the
//! thread that took it.

use core::marker::PhantomData;
use core::sync::atomic::{AtomicU32, Ordering};

/// Set while the gate is closed; the low bits count the active leases.
const CLOSED: u32 = 1 << 31;

/// The admission state of one region: open or closed, and the leases held.
pub struct LeaseGate {
    state: AtomicU32,
}

/// One holder's right to use the region; dropping it ends the use.
pub struct Lease<'a> {
    gate: &'a LeaseGate,
    _not_send: PhantomData<*const ()>,
}

/// One step of the saver's wait for the leases to drain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Drain {
    /// No lease is held: the flash operation may run.
    Drained,
    /// Leases are held and the limit has not passed: wait and ask again.
    Wait,
    /// Leases are still held at the limit: the flash operation must not run ("storage busy").
    Busy,
}

impl LeaseGate {
    /// An open gate with no lease.
    pub const fn new() -> Self {
        Self {
            state: AtomicU32::new(0),
        }
    }

    /// A lease, or `None` while the gate is closed.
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

    /// No new lease from now on; the ones held stay valid until dropped.
    pub fn close(&self) {
        self.state.fetch_or(CLOSED, Ordering::AcqRel);
    }

    /// Leases may be taken again.
    pub fn reopen(&self) {
        self.state.fetch_and(!CLOSED, Ordering::AcqRel);
    }

    /// True while the gate is closed.
    pub fn is_closed(&self) -> bool {
        self.state.load(Ordering::Acquire) & CLOSED != 0
    }

    /// The leases held now.
    pub fn active(&self) -> u32 {
        self.state.load(Ordering::Acquire) & !CLOSED
    }

    /// Closed with no lease held: the region may be unmapped.
    pub fn quiesced(&self) -> bool {
        self.state.load(Ordering::Acquire) == CLOSED
    }

    /// The saver's wait on a closed gate, after `waited_ms` of `limit_ms`.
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
        // A holder from before a close keeps its lease; the next close waits for it again.
        g.close();
        assert_eq!(g.drain_step(0, 200), Drain::Wait);
        drop(l);
        assert_eq!(g.drain_step(0, 200), Drain::Drained);
    }

    #[test]
    fn stays_closed_without_reopen() {
        // After a failed remap the saver does not reopen: every later attempt is refused.
        let g = LeaseGate::new();
        g.close();
        for _ in 0..3 {
            assert!(g.try_lease().is_none());
        }
        assert!(g.is_closed());
    }
}
