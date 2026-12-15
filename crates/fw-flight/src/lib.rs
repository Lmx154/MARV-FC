#![no_std]
#![forbid(unsafe_code)]
#![cfg_attr(
    not(test),
    deny(
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::panic,
        clippy::unreachable,
        clippy::todo,
        clippy::unimplemented,
        clippy::indexing_slicing,
        clippy::undocumented_unsafe_blocks
    )
)]

use core::future::{Future, poll_fn};
use core::pin::pin;
use core::sync::atomic::{AtomicU8, AtomicU32, Ordering};
use fw_core::xcore::Kick;

#[path = "flight_critical/control/alloc.rs"]
pub mod alloc;
pub mod esc;
#[path = "flight_critical/core_loop/excite.rs"]
pub mod excite;
#[path = "flight_critical/modes/gate.rs"]
pub mod gate;
#[path = "flight_critical/control/gnc.rs"]
pub mod gnc;
pub mod imu;
#[cfg(feature = "lab")]
pub mod lab;
#[path = "flight_critical/estimation/mahony.rs"]
pub mod mahony;
#[path = "flight_critical/control/pid.rs"]
pub mod pid;
#[path = "flight_critical/estimation/quat.rs"]
mod quat;
#[path = "flight_critical/core_loop/step.rs"]
pub mod step;
#[path = "flight_critical/control/tuning.rs"]
pub mod tuning;

pub async fn liveness(kick: &Kick, ping: &AtomicU32, pong: &AtomicU32) -> ! {
    loop {
        kick.wait().await;
        pong.store(ping.load(Ordering::Acquire), Ordering::Release);
    }
}

pub async fn tagged<F: Future>(running: &AtomicU8, id: u8, fut: F) -> F::Output {
    let mut fut = pin!(fut);
    poll_fn(|cx| {
        running.store(id, Ordering::Relaxed);
        fut.as_mut().poll(cx)
    })
    .await
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::task::{Context, Poll, Waker};

    #[test]
    fn tagged_stores_the_id_at_every_poll() {
        let running = AtomicU8::new(0);
        let mut polls = 0;
        let inner = poll_fn(|_| {
            polls += 1;
            if polls < 3 {
                Poll::Pending
            } else {
                Poll::Ready(polls)
            }
        });
        let mut fut = pin!(tagged(&running, 17, inner));
        let mut cx = Context::from_waker(Waker::noop());
        for _ in 0..2 {
            running.store(16, Ordering::Relaxed);
            assert_eq!(fut.as_mut().poll(&mut cx), Poll::Pending);
            assert_eq!(running.load(Ordering::Relaxed), 17);
        }
        running.store(16, Ordering::Relaxed);
        assert_eq!(fut.as_mut().poll(&mut cx), Poll::Ready(3));
        assert_eq!(running.load(Ordering::Relaxed), 17);
    }

    #[test]
    fn liveness_copies_ping_into_pong_after_each_kick_and_not_before() {
        let (kick, ping, pong) = (Kick::new(), AtomicU32::new(0), AtomicU32::new(0));
        let mut fut = pin!(liveness(&kick, &ping, &pong));
        let mut cx = Context::from_waker(Waker::noop());
        ping.store(5, Ordering::Release);
        assert_eq!(fut.as_mut().poll(&mut cx), Poll::Pending);
        assert_eq!(pong.load(Ordering::Acquire), 0);
        kick.kick(1);
        assert_eq!(fut.as_mut().poll(&mut cx), Poll::Pending);
        assert_eq!(pong.load(Ordering::Acquire), 5);
        ping.store(6, Ordering::Release);
        assert_eq!(pong.load(Ordering::Acquire), 5);
        kick.kick(1);
        assert_eq!(fut.as_mut().poll(&mut cx), Poll::Pending);
        assert_eq!(pong.load(Ordering::Acquire), 6);
    }
}

#[path = "flight_critical/estimation/eskf_n0.rs"]
pub mod eskf_n0;
#[path = "flight_critical/estimation/mahony_baro.rs"]
pub mod mahony_baro;
#[path = "flight_critical/estimation/eskf.rs"]
pub mod eskf;
#[path = "flight_critical/estimation/eskf_out.rs"]
pub mod eskf_out;
#[path = "flight_critical/control/notch.rs"]
pub mod notch;
#[path = "flight_critical/modes/guidance.rs"]
pub mod guidance;
#[path = "flight_critical/modes/hands_off.rs"]
pub mod hands_off;
pub mod station;
pub mod hover_ref;

#[cfg(test)]
pub(crate) const RIG_MASS_KG: f32 = 0.914;

#[cfg(all(any(feature = "sim", feature = "sim-fault"), target_os = "none"))]
compile_error!("sim hooks must not be built into the board image");
