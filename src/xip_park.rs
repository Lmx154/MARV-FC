use core::arch::asm;
use core::sync::atomic::Ordering;

use embassy_rp::pac::{TIMER0, XIP_CTRL};
use embassy_time::{Duration, Timer};
use fw_core::watchdog::task;

use crate::{imu1, imu2, watchdog};

const START: Duration = Duration::from_secs(30);
const PARK_US: u32 = 1_000_000;
const MIN_SAMPLES: u32 = 790;
const UNPARKED_MIN: u32 = 100_000;

#[inline(never)]
#[unsafe(link_section = ".data.xip_park")]
fn park_core0() -> (u32, u32, u32) {
    // SAFETY: MARV-S-010
    unsafe { asm!("cpsid i", options(nomem, nostack, preserves_flags)) };
    XIP_CTRL.ctr_hit().write_value(0);
    XIP_CTRL.ctr_acc().write_value(0);
    let begun = TIMER0.timerawl().read();
    let mut now = begun;
    while now.wrapping_sub(begun) < PARK_US {
        now = TIMER0.timerawl().read();
    }
    let acc = XIP_CTRL.ctr_acc().read();
    let hit = XIP_CTRL.ctr_hit().read();
    // SAFETY: MARV-S-011
    unsafe { asm!("cpsie i", options(nomem, nostack, preserves_flags)) };
    (acc, hit, now.wrapping_sub(begun))
}

#[embassy_executor::task]
pub async fn task() {
    watchdog::RUNNING0.store(task::TEST, Ordering::Relaxed);
    Timer::after(START).await;
    watchdog::RUNNING0.store(task::TEST, Ordering::Relaxed);
    if !watchdog::HANG_ARMED.swap(false, Ordering::Relaxed) {
        return;
    }
    XIP_CTRL.ctr_hit().write_value(0);
    XIP_CTRL.ctr_acc().write_value(0);
    Timer::after(Duration::from_secs(1)).await;
    let acc = XIP_CTRL.ctr_acc().read();
    if acc > UNPARKED_MIN {
        defmt::info!(
            "[PASS] xip-park: unparked 1 s window, both cores running: CTR_ACC {=u32} (over 100 000: the counter runs)",
            acc
        );
    } else {
        defmt::error!(
            "[FAIL] xip-park: unparked 1 s window, both cores running: CTR_ACC {=u32} (over 100 000: the counter runs)",
            acc
        );
    }

    let cells = [&imu1::CELLS, &imu2::CELLS];
    let before = cells.map(|c| c.read().map_or((0, 0), |s| (s.samples, s.health.errors)));
    let (acc, hit, us) = park_core0();
    let after = cells.map(|c| c.read().map_or((0, 0), |s| (s.samples, s.health.errors)));
    let [(s1, e1), (s2, e2)] = [0, 1].map(|i| {
        (
            after[i].0.wrapping_sub(before[i].0),
            after[i].1.wrapping_sub(before[i].1),
        )
    });
    let imus_ok = s1 >= MIN_SAMPLES && s2 >= MIN_SAMPLES && e1 == 0 && e2 == 0;
    let (pass, wanted) = if cfg!(feature = "ram-negative") {
        (
            acc >= 1000,
            "NEGATIVE CONTROL, now_us in flash: CTR_ACC at least 1000",
        )
    } else {
        (
            acc == 0 && imus_ok,
            "CTR_ACC exactly 0, each IMU at least +790 samples and +0 errors",
        )
    };
    if pass {
        defmt::info!(
            "[PASS] xip-park: parked 1 s window ({=u32} us, core 0 in SRAM, interrupts off): CTR_ACC {=u32} (HIT {=u32}), IMU1 +{=u32} samples +{=u32} errors, IMU2 +{=u32} samples +{=u32} errors; {=str}",
            us,
            acc,
            hit,
            s1,
            e1,
            s2,
            e2,
            wanted
        );
    } else {
        defmt::error!(
            "[FAIL] xip-park: parked 1 s window ({=u32} us, core 0 in SRAM, interrupts off): CTR_ACC {=u32} (HIT {=u32}), IMU1 +{=u32} samples +{=u32} errors, IMU2 +{=u32} samples +{=u32} errors; {=str}",
            us,
            acc,
            hit,
            s1,
            e1,
            s2,
            e2,
            wanted
        );
    }
}
