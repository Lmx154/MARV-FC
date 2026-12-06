use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, Ordering};

use embassy_executor::InterruptExecutor;
use embassy_rp::interrupt::{self, InterruptExt, Priority};
use embassy_rp::watchdog::{ResetReason, Watchdog};
use embassy_time::{Duration, Instant, Ticker};
use fw_core::scratch::{self, Reason};
use fw_core::watchdog::{
    self as wdg, CHECK_MS, Core, Ended, Inputs, Monitor, PERIOD_MS, ResetKind, Severity, StallText,
    task,
};
use mavlink_device::dialect::MavSeverity;

use crate::device::TextLine;

pub static RUNNING0: AtomicU8 = AtomicU8::new(task::NONE);
pub static RUNNING1: AtomicU8 = AtomicU8::new(task::NONE);
static REBOOT_REQ: AtomicBool = AtomicBool::new(false);
static REBOOT_AT_MS: AtomicU32 = AtomicU32::new(0);
pub static FEEDS: AtomicU32 = AtomicU32::new(0);
pub static HANG_ARMED: AtomicBool = AtomicBool::new(false);
static BEGUN: AtomicU32 = AtomicU32::new(0);
static BEGUN_INFO: AtomicU32 = AtomicU32::new(0);
static ENDED: AtomicU32 = AtomicU32::new(0);
static ENDED_INFO: AtomicU32 = AtomicU32::new(0);
static SAVE_CHECKS: AtomicU32 = AtomicU32::new(0);

static EXECUTOR_WDG: InterruptExecutor = InterruptExecutor::new();

#[cortex_m_rt::interrupt]
unsafe fn SWI_IRQ_1() {
    // SAFETY: MARV-S-001
    unsafe { EXECUTOR_WDG.on_interrupt() }
}

fn now_ms() -> u32 {
    Instant::now().as_millis() as u32
}

fn pack(core: Core, task: u8, flag: bool, age_ms: u32) -> u32 {
    u32::from(core == Core::Flight)
        | u32::from(task) << 8
        | u32::from(flag) << 16
        | (age_ms / 10).min(255) << 24
}

fn unpack(info: u32) -> (Core, u8, bool, u32) {
    let core = if info & 1 != 0 {
        Core::Flight
    } else {
        Core::Core0
    };
    (
        core,
        (info >> 8) as u8,
        info >> 16 & 1 != 0,
        (info >> 24) * 10,
    )
}

fn write_record(words: [u32; 4]) {
    let w = embassy_rp::pac::WATCHDOG;
    w.scratch0().write(|r| *r = words[0]);
    w.scratch1().write(|r| *r = words[1]);
    w.scratch2().write(|r| *r = words[2]);
    w.scratch3().write(|r| *r = words[3]);
}

pub fn read_scratch(wd: &mut Watchdog) -> [u32; 4] {
    [0, 1, 2, 3].map(|i| wd.get_scratch(i))
}

pub fn reason_name(reason: Option<ResetReason>) -> &'static str {
    match reason {
        Some(ResetReason::TimedOut) => "TimedOut",
        Some(ResetReason::Forced) => "Forced",
        None => "none",
    }
}

fn severity(s: Severity) -> MavSeverity {
    match s {
        Severity::Critical => MavSeverity::MAV_SEVERITY_CRITICAL,
        Severity::Warning => MavSeverity::MAV_SEVERITY_WARNING,
        Severity::Info => MavSeverity::MAV_SEVERITY_INFO,
    }
}

static CAUSE: AtomicU8 = AtomicU8::new(0);

pub fn cause() -> &'static str {
    match CAUSE.load(Ordering::Relaxed) {
        1 => "timeout",
        2 => "forced",
        _ => "power-on",
    }
}

pub fn boot(wd: &mut Watchdog) {
    let reason = wd.reset_reason();
    let words = read_scratch(wd);
    let record = scratch::decode(words);
    wd.set_scratch(0, 0);
    HANG_ARMED.store(reason.is_none(), Ordering::Relaxed);
    let kind = reason.map(|r| match r {
        ResetReason::TimedOut => ResetKind::TimedOut,
        ResetReason::Forced => ResetKind::Forced,
    });
    CAUSE.store(
        match kind {
            Some(ResetKind::TimedOut) => 1,
            Some(ResetKind::Forced) => 2,
            None => 0,
        },
        Ordering::Relaxed,
    );
    #[cfg(feature = "panic-flight")]
    panic_flight_checks(reason, record);
    let report = wdg::boot_report(kind, record);
    let line = report.map_or(TextLine::new(format_args!("nothing")), |r| {
        TextLine::new(format_args!("{}", r))
    });
    let (code, task_id, age_ms, uptime_ms) = record.map_or((0, 0, 0, 0), |r| {
        (r.reason as u8 + 1, r.task_id, r.age_ms(), r.uptime_ms)
    });
    defmt::info!(
        "[INFO] boot report: reset reason {=str}, record {=bool} (reason {=u8}, task {=str}, age {=u32} ms, uptime {=u32} ms): {=str}",
        reason_name(reason),
        record.is_some(),
        code,
        wdg::task_name(task_id),
        age_ms,
        uptime_ms,
        line.as_str()
    );
    if let Some(r) = report {
        crate::text_sticky(severity(r.severity()), line.as_str());
    }
}

fn inputs() -> Inputs {
    Inputs {
        now_ms: now_ms(),
        beat0: crate::BEAT0.load(Ordering::Relaxed),
        pong: crate::PONG.load(Ordering::Relaxed),
        save_epoch: crate::settings::SAVE_EPOCH.load(Ordering::Relaxed),
        reboot_at_ms: REBOOT_REQ
            .load(Ordering::Acquire)
            .then(|| REBOOT_AT_MS.load(Ordering::Relaxed)),
    }
}

#[embassy_executor::task]
async fn monitor(mut wd: Watchdog) -> ! {
    let mut m = Monitor::new(inputs());
    let mut ticker = Ticker::every(Duration::from_millis(u64::from(CHECK_MS)));
    let mut stall_task = task::NONE;
    loop {
        ticker.next().await;
        let i = inputs();
        let step = m.step(i);
        if step.save_check {
            SAVE_CHECKS.fetch_add(1, Ordering::Relaxed);
        }
        if step.reset {
            wd.trigger_reset();
        }
        if let Some((core, age_ms)) = step.began {
            stall_task = match core {
                Core::Core0 => RUNNING0.load(Ordering::Relaxed),
                Core::Flight => RUNNING1.load(Ordering::Relaxed),
            };
            if step.record {
                write_record(scratch::encode(core.reason(), stall_task, age_ms, i.now_ms));
            }
            BEGUN_INFO.store(
                pack(core, stall_task, step.record, age_ms),
                Ordering::Relaxed,
            );
            BEGUN.fetch_add(1, Ordering::Release);
        }
        if step.clear {
            wd.set_scratch(0, 0);
        }
        if let Some(e) = step.ended {
            ENDED_INFO.store(
                pack(e.core, stall_task, e.text, e.age_ms),
                Ordering::Relaxed,
            );
            ENDED.fetch_add(1, Ordering::Release);
        }
        if step.feed {
            wd.feed(Duration::from_millis(u64::from(PERIOD_MS)));
            FEEDS.fetch_add(1, Ordering::Relaxed);
        }
    }
}

pub fn start_monitor(wd: Watchdog) {
    interrupt::SWI_IRQ_1.set_priority(Priority::P1);
    let spawner = EXECUTOR_WDG.start(interrupt::SWI_IRQ_1);
    spawner.spawn(defmt::unwrap!(monitor(wd)));
}

pub fn report(begun_seen: &mut u32, ended_seen: &mut u32) {
    #[cfg(feature = "panic-flight")]
    panic_flight_poll();
    let begun = BEGUN.load(Ordering::Acquire);
    if begun != *begun_seen {
        *begun_seen = begun;
        let (core, task_id, recorded, age_ms) = unpack(BEGUN_INFO.load(Ordering::Relaxed));
        defmt::warn!(
            "[INFO] watchdog: {=str} stall noticed at {=u32} ms of age ({=str} ran last), record {=bool}, feeding stopped",
            if core == Core::Core0 {
                "core 0"
            } else {
                "flight core"
            },
            age_ms,
            wdg::task_name(task_id),
            recorded
        );
    }
    let ended = ENDED.load(Ordering::Acquire);
    if ended != *ended_seen {
        *ended_seen = ended;
        let (core, task_id, text, age_ms) = unpack(ENDED_INFO.load(Ordering::Relaxed));
        let t = StallText {
            ended: Ended { core, age_ms, text },
            task_id,
        };
        let line = TextLine::new(format_args!("{}", t));
        defmt::warn!(
            "[INFO] watchdog: stall over, no reset: {=str} (at least {=u32} ms), record cleared, feeding again",
            line.as_str(),
            age_ms
        );
        if text {
            crate::text(MavSeverity::MAV_SEVERITY_WARNING, line.as_str());
        }
    }
}

pub fn stat() {
    if cfg!(feature = "quiet-stat") {
        return;
    }
    if !CORE0_REPAINTED.swap(true, Ordering::Relaxed) {
        CORE0_BOOT_USED.store(stack_use(core0_stack()).0, Ordering::Relaxed);
        repaint_core0();
    }
    let boot0 = CORE0_BOOT_USED.load(Ordering::Relaxed);
    let (used0, free0) = stack_use(core0_stack());
    let (used1, free1) = stack_use((
        CORE1_STACK_LO.load(Ordering::Relaxed),
        CORE1_STACK_HI.load(Ordering::Relaxed),
    ));
    defmt::info!(
        "[STAT] watchdog: feeds {=u32}, stalls begun {=u32}, ended {=u32}, checks after a save {=u32}; stack high-water: core 0 boot peak {=u32} B, since start-up used {=u32} B free {=u32} B, core 1 used {=u32} B free {=u32} B",
        FEEDS.load(Ordering::Relaxed),
        BEGUN.load(Ordering::Relaxed),
        ENDED.load(Ordering::Relaxed),
        SAVE_CHECKS.load(Ordering::Relaxed),
        boot0,
        used0,
        free0,
        used1,
        free1
    );
}

const STACK_PAINT: u32 = 0x5354_4B21;
static CORE1_STACK_LO: AtomicU32 = AtomicU32::new(0);
static CORE1_STACK_HI: AtomicU32 = AtomicU32::new(0);

fn core0_stack() -> (u32, u32) {
    unsafe extern "C" {
        static _stack_end: u32;
        static _stack_start: u32;
    }
    (
        core::ptr::addr_of!(_stack_end) as u32,
        core::ptr::addr_of!(_stack_start) as u32,
    )
}

#[inline(never)]
pub fn paint_core0() {
    let (lo, _) = core0_stack();
    let hi = cortex_m::register::msp::read().saturating_sub(256) & !3;
    let mut p = lo;
    while p < hi {
        // SAFETY: MARV-S-019
        unsafe { (p as *mut u32).write_volatile(STACK_PAINT) };
        p += 4;
    }
}

static CORE0_BOOT_USED: AtomicU32 = AtomicU32::new(0);
static CORE0_REPAINTED: AtomicBool = AtomicBool::new(false);

#[inline(never)]
fn repaint_core0() {
    let (lo, _) = core0_stack();
    let hi = cortex_m::register::msp::read().saturating_sub(256) & !3;
    let mut p = lo;
    while p < hi {
        // SAFETY: MARV-S-020
        unsafe { (p as *mut u32).write_volatile(STACK_PAINT) };
        p += 4;
    }
}

pub fn paint_core1(mem: &mut [u8]) {
    for word in mem.as_chunks_mut::<4>().0 {
        word.copy_from_slice(&STACK_PAINT.to_ne_bytes());
    }
    let lo = mem.as_ptr() as u32;
    CORE1_STACK_LO.store(lo, Ordering::Relaxed);
    CORE1_STACK_HI.store(lo + (mem.len() as u32 & !3), Ordering::Relaxed);
}

fn stack_use((lo, hi): (u32, u32)) -> (u32, u32) {
    let mut p = lo;
    // SAFETY: MARV-S-021
    while p < hi && unsafe { (p as *const u32).read_volatile() } == STACK_PAINT {
        p += 4;
    }
    (hi - p, p - lo)
}

pub fn request_reboot(now_ms: u32) {
    REBOOT_AT_MS.store(
        now_ms.wrapping_add(wdg::REBOOT_NO_ACK_MS),
        Ordering::Relaxed,
    );
    REBOOT_REQ.store(true, Ordering::Release);
    write_record(scratch::encode(Reason::Requested, task::ACTION, 0, now_ms));
}

pub fn reboot_ack_handed(now_ms: u32) {
    if REBOOT_REQ.load(Ordering::Acquire) {
        REBOOT_AT_MS.store(
            now_ms.wrapping_add(wdg::REBOOT_AFTER_ACK_MS),
            Ordering::Relaxed,
        );
        defmt::info!(
            "[INFO] reboot: final ACK handed to the link at {=u32} ms, reset due at {=u32} ms",
            now_ms,
            now_ms.wrapping_add(wdg::REBOOT_AFTER_ACK_MS)
        );
    }
}

#[cfg(any(feature = "hang-core0", feature = "spin-1s", feature = "hang-irqoff"))]
pub fn hang_point_core0() {
    if Instant::now() < Instant::from_secs(20) || !HANG_ARMED.swap(false, Ordering::Relaxed) {
        return;
    }
    let begun = Instant::now();
    #[cfg(feature = "hang-core0")]
    {
        defmt::info!(
            "[INFO] hang-core0: BARO spins forever from {=u64} ms",
            begun.as_millis()
        );
        loop {
            core::hint::spin_loop();
        }
    }
    #[cfg(feature = "hang-irqoff")]
    {
        defmt::info!(
            "[INFO] hang-irqoff: interrupts off, spinning forever from {=u64} ms",
            begun.as_millis()
        );
        cortex_m::interrupt::disable();
        loop {
            core::hint::spin_loop();
        }
    }
    #[cfg(feature = "spin-1s")]
    {
        defmt::info!(
            "[INFO] spin-1s: BARO spins 1.0 s from {=u64} ms",
            begun.as_millis()
        );
        while begun.elapsed() < Duration::from_millis(1000) {
            core::hint::spin_loop();
        }
        defmt::info!(
            "[INFO] spin-1s: spun from {=u64} to {=u64} ms",
            begun.as_millis(),
            Instant::now().as_millis()
        );
    }
}

#[cfg(feature = "hang-flight")]
static HANG_FLIGHT_GO: AtomicBool = AtomicBool::new(false);

#[cfg(feature = "hang-flight")]
pub fn hang_point_flight() {
    if HANG_FLIGHT_GO.load(Ordering::Relaxed) {
        loop {
            core::hint::spin_loop();
        }
    }
}

#[cfg(feature = "hang-flight")]
#[embassy_executor::task]
pub async fn hang_flight_arm() {
    fw_flight::tagged(&RUNNING0, task::TEST, async {
        embassy_time::Timer::at(Instant::from_secs(20)).await;
        if HANG_ARMED.swap(false, Ordering::Relaxed) {
            defmt::info!(
                "[INFO] hang-flight: IMU1 spins forever from about {=u64} ms",
                Instant::now().as_millis()
            );
            HANG_FLIGHT_GO.store(true, Ordering::Relaxed);
        }
    })
    .await
}

#[cfg(feature = "panic-flight")]
pub static PANIC_FLIGHT_GO: AtomicBool = AtomicBool::new(false);

#[cfg(feature = "panic-flight")]
const PANIC_AFTER_SPIN_US: u64 = 1_000_000;

#[cfg(feature = "panic-flight")]
const NOTICE_MAX_MS: u32 = wdg::STALL_MS + CHECK_MS;

#[cfg(feature = "panic-flight")]
static PANIC_FLIGHT_ANNOUNCED: AtomicBool = AtomicBool::new(false);

#[cfg(feature = "panic-flight")]
fn panic_flight_poll() {
    if !HANG_ARMED.load(Ordering::Relaxed) {
        return;
    }
    if !PANIC_FLIGHT_ANNOUNCED.swap(true, Ordering::Relaxed) {
        defmt::info!(
            "[INFO] panic-flight: armed; start a motor test (props off) that spins longer than {=u64} ms: the flight core panics once the spin has run that long, once per power cycle",
            PANIC_AFTER_SPIN_US / 1000
        );
    }
    let Some(first_us) = crate::esc::test_spin_first_us() else {
        return;
    };
    let spun_us = crate::now_us().saturating_sub(first_us);
    if spun_us < PANIC_AFTER_SPIN_US || !HANG_ARMED.swap(false, Ordering::Relaxed) {
        return;
    }
    defmt::info!(
        "[INFO] panic-flight: the flight core panics now, at {=u64} ms of uptime, {=u64} ms into the motor test spin",
        Instant::now().as_millis(),
        spun_us / 1000
    );
    defmt::info!(
        "[INFO] panic-flight: WATCH THE MOTOR and time how long it keeps turning after this line; its frames stop with the panic, the monitor notices after {=u32} to {=u32} ms and stops feeding, the board resets {=u32} ms after the last feed; the firmware cannot see the motor",
        wdg::STALL_MS,
        NOTICE_MAX_MS,
        PERIOD_MS
    );
    PANIC_FLIGHT_GO.store(true, Ordering::Relaxed);
}

#[cfg(feature = "panic-flight")]
fn panic_flight_check(pass: bool, what: &str, value: u32) {
    if pass {
        defmt::info!("[PASS] panic-flight: {=str} ({=u32})", what, value);
    } else {
        defmt::error!("[FAIL] panic-flight: {=str} ({=u32})", what, value);
    }
}

#[cfg(feature = "panic-flight")]
fn panic_flight_checks(reason: Option<ResetReason>, record: Option<scratch::Record>) {
    let Some(reason) = reason else {
        return;
    };
    panic_flight_check(
        matches!(reason, ResetReason::TimedOut),
        "the reset was the watchdog's (reset reason: 1 TimedOut, 2 Forced)",
        match reason {
            ResetReason::TimedOut => 1,
            ResetReason::Forced => 2,
        },
    );
    panic_flight_check(
        record.is_some_and(|r| r.reason == Reason::StallFlight),
        "the record names the flight core (record: 0 none, 1 core 0 stall, 2 flight core stall, 3 requested)",
        record.map_or(0, |r| r.reason as u32 + 1),
    );
    let age_ms = record.map_or(0, |r| r.age_ms());
    panic_flight_check(
        record.is_some() && (wdg::STALL_MS..=NOTICE_MAX_MS).contains(&age_ms),
        "the recorded stall age is from STALL_MS to STALL_MS + CHECK_MS, in ms",
        age_ms,
    );
    let task_id = record.map_or(task::NONE, |r| r.task_id);
    panic_flight_check(
        matches!(task_id, task::FBEAT | task::IMU1 | task::IMU2),
        "the recorded task is one the flight core tags (16 FBEAT, 17 IMU1, 18 IMU2)",
        u32::from(task_id),
    );
}
