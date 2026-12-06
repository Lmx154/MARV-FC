use core::cell::Cell;
use core::sync::atomic::{AtomicU8, AtomicU32, Ordering};

use cortex_m::peripheral::SCB;
use cortex_m::peripheral::scb::VectActive;
use embassy_rp::Peri;
use embassy_rp::pac::Interrupt;
use embassy_rp::peripherals::{PIN_0, QMI_CS1};
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_time::{Delay, Instant, Timer};
use fw_core::extring::{PsramBuf, PsramReady};
use fw_core::lease::{Drain, Lease, LeaseGate};
use qmi_psram::Psram;
use qmi_psram::rp2350::{Cs1Pin, Rp2350Qmi};

const CANARY_LEN: usize = 64;
const CANARY_WORDS: usize = CANARY_LEN / 4;

const OFF: u8 = 0;
const READY: u8 = 1;
const FAULT: u8 = 2;

const R_NONE: u8 = 0;
const R_INIT: u8 = 1;
const R_CANARY: u8 = 2;
const R_REMAP: u8 = 3;
const R_AFTER_FLASH: u8 = 4;
const R_BIND: u8 = 5;

static STATE: AtomicU8 = AtomicU8::new(OFF);
static REASON: AtomicU8 = AtomicU8::new(R_NONE);
static CHECKS: AtomicU32 = AtomicU32::new(0);
static CHECK_FAILS: AtomicU32 = AtomicU32::new(0);
static REMAPS: AtomicU32 = AtomicU32::new(0);
static VIOLATIONS: AtomicU32 = AtomicU32::new(0);

static GATE: LeaseGate = LeaseGate::new();
const DRAIN_LIMIT_MS: u32 = 200;

static DRIVER: Mutex<CriticalSectionRawMutex, Cell<Option<Psram<Rp2350Qmi>>>> =
    Mutex::new(Cell::new(None));

macro_rules! psram_static {
    ($name:ident, $n:expr) => {
        #[unsafe(link_section = ".psram")]
        static mut $name: PsramBuf<{ $n }> = PsramBuf::new();
    };
}

psram_static!(CANARY, CANARY_LEN);
psram_static!(LOG_BUF, crate::logger::RING_BYTES);
psram_static!(HANDOVER_BUF, crate::logdl::HANDOVER_BYTES);

fn canary_base() -> *mut u8 {
    (&raw mut CANARY).cast()
}

fn pattern(k: usize) -> u32 {
    let mut x: u32 = 0xC0DE_5A5A;
    for _ in 0..=k {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
    }
    x
}

fn canary_write() {
    let base = canary_base().cast::<u32>();
    for k in 0..CANARY_WORDS {
        // SAFETY: MARV-S-002
        unsafe { base.add(k).write_volatile(pattern(k)) };
    }
}

fn canary_mismatches() -> u32 {
    let base = canary_base().cast::<u32>();
    let mut bad = 0;
    for k in 0..CANARY_WORDS {
        // SAFETY: MARV-S-002
        if unsafe { base.add(k).read_volatile() } != pattern(k) {
            bad += 1;
        }
    }
    bad
}

fn context_ok(allow_swi: bool) -> bool {
    let core0 = embassy_rp::pac::SIO.cpuid().read() == 0;
    let context = match SCB::vect_active() {
        VectActive::ThreadMode => true,
        VectActive::Interrupt { irqn } => {
            allow_swi && u16::from(irqn) == Interrupt::SWI_IRQ_0 as u16
        }
        _ => false,
    };
    let ok = core0 && context;
    if !ok {
        VIOLATIONS.fetch_add(1, Ordering::Relaxed);
    }
    debug_assert!(
        ok,
        "psram: entry point called outside core 0 / its allowed context"
    );
    ok
}

fn fault(reason: u8) {
    REASON.store(reason, Ordering::Relaxed);
    STATE.store(FAULT, Ordering::Release);
}

pub fn ready() -> bool {
    STATE.load(Ordering::Acquire) == READY
}

pub fn status_text() -> &'static str {
    match (
        STATE.load(Ordering::Relaxed),
        REASON.load(Ordering::Relaxed),
    ) {
        (READY, _) => "ok",
        (FAULT, R_INIT) => "FAULT init",
        (FAULT, R_CANARY) => "FAULT canary",
        (FAULT, R_REMAP) => "FAULT remap",
        (FAULT, R_AFTER_FLASH) => "FAULT canary after flash op",
        (FAULT, R_BIND) => "FAULT bind",
        (FAULT, _) => "FAULT",
        _ => "off",
    }
}

pub fn checks() -> u32 {
    CHECKS.load(Ordering::Relaxed)
}

pub fn check_fails() -> u32 {
    CHECK_FAILS.load(Ordering::Relaxed)
}

pub fn remaps() -> u32 {
    REMAPS.load(Ordering::Relaxed)
}

pub fn violations() -> u32 {
    VIOLATIONS.load(Ordering::Relaxed)
}

pub fn init(qmi_cs1: Peri<'static, QMI_CS1>, pin0: Peri<'static, PIN_0>) {
    let _ = (qmi_cs1, pin0);
    context_ok(false);
    let started = Instant::now();
    if cfg!(feature = "psram-absent") {
        fault(R_INIT);
        defmt::error!(
            "[FAIL] psram: init treated as failed (feature psram-absent): the chip is not touched, the board goes on without it"
        );
        return;
    }
    // SAFETY: MARV-S-003
    let qmi = unsafe { Rp2350Qmi::new(Cs1Pin::Gpio0) };
    let mut psram = Psram::new(qmi);
    let clk_sys_hz = embassy_rp::clocks::clk_sys_freq();
    let info = match psram.init(&mut Delay, clk_sys_hz) {
        Ok(info) => info,
        Err(e) => {
            fault(R_INIT);
            defmt::error!(
                "[FAIL] psram: init failed ({}): no PSRAM, the board goes on without it, logging to it is off",
                e
            );
            return;
        }
    };
    let init_us = started.elapsed().as_micros() as u32;
    let canary_started = Instant::now();
    canary_write();
    let bad = canary_mismatches();
    CHECKS.fetch_add(1, Ordering::Relaxed);
    let canary_us = canary_started.elapsed().as_micros() as u32;
    if bad != 0 {
        CHECK_FAILS.fetch_add(1, Ordering::Relaxed);
        fault(R_CANARY);
        defmt::error!(
            "[FAIL] psram: ID {=u8:#04x} {=u8:#04x} {=u8:#04x}, {=u32} KiB, but the {=usize}-byte canary read back wrong in {=u32} of {=usize} words: not used",
            info.id.manufacturer,
            info.id.kgd,
            info.id.eid_high,
            (info.size / 1024) as u32,
            CANARY_LEN,
            bad,
            CANARY_WORDS
        );
        return;
    }
    let (clkdiv, rx_delay) = psram.timing().map_or((0, 0), |t| (t.clkdiv, t.rx_delay));
    DRIVER.lock(|c| c.set(Some(psram)));
    let bind_started = Instant::now();
    if !bind_rings() {
        fault(R_BIND);
        defmt::error!(
            "[FAIL] psram: a log ring was bound twice: the PSRAM is not used, logging to it is off"
        );
        return;
    }
    let bind_us = bind_started.elapsed().as_micros() as u32;
    REASON.store(R_NONE, Ordering::Relaxed);
    STATE.store(READY, Ordering::Release);
    defmt::info!(
        "[PASS] psram: ID {=u8:#04x} {=u8:#04x} {=u8:#04x}, {=u32} KiB at 0x15000000 (uncached), clk_sys {=u32} Hz, SCK divisor {=u16}, RXDELAY {=u8}, init {=u32} us, canary {=usize} B written and verified in {=u32} us, log rings bound and zeroed in {=u32} us",
        info.id.manufacturer,
        info.id.kgd,
        info.id.eid_high,
        (info.size / 1024) as u32,
        clk_sys_hz,
        clkdiv,
        rx_delay,
        init_us,
        CANARY_LEN,
        canary_us,
        bind_us
    );
}

fn bind_rings() -> bool {
    // SAFETY: MARV-S-004
    let ready = unsafe { PsramReady::new() };
    // SAFETY: MARV-S-005
    #[expect(clippy::deref_addrof, reason = "`&mut *(&raw mut STATIC)` is the one way to make the `&'static mut` of a static mut")]
    let log = crate::logger::RING.bind(unsafe { &mut *(&raw mut LOG_BUF) }, &ready);
    // SAFETY: MARV-S-005
    #[expect(clippy::deref_addrof, reason = "`&mut *(&raw mut STATIC)` is the one way to make the `&'static mut` of a static mut")]
    let handover = crate::logdl::HANDOVER.bind(unsafe { &mut *(&raw mut HANDOVER_BUF) }, &ready);
    log.is_ok() && handover.is_ok()
}

fn check(reason: u8) {
    if STATE.load(Ordering::Acquire) != READY {
        return;
    }
    CHECKS.fetch_add(1, Ordering::Relaxed);
    let bad = canary_mismatches();
    if bad != 0 {
        CHECK_FAILS.fetch_add(1, Ordering::Relaxed);
        if STATE.swap(FAULT, Ordering::AcqRel) == READY {
            REASON.store(reason, Ordering::Relaxed);
            defmt::error!(
                "[FAIL] psram: canary read back wrong in {=u32} of {=usize} words ({=str}): the PSRAM is not used from now on",
                bad,
                CANARY_WORDS,
                if reason == R_AFTER_FLASH {
                    "after a flash operation"
                } else {
                    "periodic check"
                }
            );
        }
    }
}

pub fn periodic() {
    context_ok(false);
    check(R_CANARY);
}

pub fn after_flash_op() {
    if STATE.load(Ordering::Acquire) != READY {
        return;
    }
    context_ok(false);
    if !cfg!(feature = "psram-skip-remap") {
        let remapped = match DRIVER.lock(Cell::take) {
            Some(mut psram) => {
                let r = psram.remap();
                DRIVER.lock(|c| c.set(Some(psram)));
                r.map_err(|e| {
                    defmt::error!("[FAIL] psram: remap after a flash operation failed ({})", e)
                })
                .is_ok()
            }
            None => false,
        };
        REMAPS.fetch_add(1, Ordering::Relaxed);
        if !remapped {
            fault(R_REMAP);
            return;
        }
    }
    check(R_AFTER_FLASH);
}

pub async fn lease() -> Option<Lease<'static>> {
    loop {
        if !ready() {
            return None;
        }
        if let Some(lease) = GATE.try_lease() {
            return Some(lease);
        }
        Timer::after_millis(1).await;
    }
}

pub struct FlashWindow(());

pub async fn flash_window() -> FlashWindow {
    context_ok(false);
    if !ready() {
        return FlashWindow(());
    }
    GATE.close();
    let held = GATE.active();
    let started = Instant::now();
    loop {
        let waited_ms = u32::try_from(started.elapsed().as_millis()).unwrap_or(u32::MAX);
        match GATE.drain_step(waited_ms, DRAIN_LIMIT_MS) {
            Drain::Drained => {
                if held > 0 {
                    defmt::info!(
                        "[INFO] psram: flash window: {=u32} lease(s) drained in {=u64} us",
                        held,
                        started.elapsed().as_micros()
                    );
                }
                break;
            }
            Drain::Busy => {
                defmt::warn!(
                    "[INFO] psram: flash window: {=u32} lease(s) still held after {=u32} ms: no flash operation (storage busy)",
                    GATE.active(),
                    waited_ms
                );
                break;
            }
            Drain::Wait => Timer::after_millis(1).await,
        }
    }
    FlashWindow(())
}

impl Drop for FlashWindow {
    fn drop(&mut self) {
        if ready() {
            GATE.reopen();
        }
    }
}

pub fn quiesced() -> bool {
    !ready() || GATE.quiesced()
}

#[cfg(feature = "psram-negative")]
#[inline(never)]
pub fn negative_touch() -> u8 {
    // SAFETY: MARV-S-006
    unsafe { canary_base().read_volatile() }
}
