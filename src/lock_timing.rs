//! Feature `lock-timing`: placement I5 (R3'-b), whether `fw_settings`' constants can lie in flash. Core 0 times every
//! `store::with` closure (it runs inside the critical section, spinlock 31 with interrupts masked) on its DWT cycle
//! counter, after evicting `fw_settings::TABLE` and its names from the XIP cache (invalidate by address: flash lines
//! are never dirty), so every lookup starts cold. Core 1 times one empty critical section per poll of each IMU task
//! (`flight_latency::measured`): what its own acquisitions of the same spinlock wait. Both are printed in `[STAT] lock:`.
//! The probe is `inline(always)`: it adds no function to core 1's closure.

use core::sync::atomic::{AtomicU32, Ordering};

const DEMCR: *mut u32 = 0xE000_EDFC as *mut u32;
const DWT_CTRL: *mut u32 = 0xE000_1000 as *mut u32;
const DWT_CYCCNT: *const u32 = 0xE000_1004 as *const u32;
const XIP_BASE: usize = 0x1000_0000;
const XIP_END: usize = 0x1200_0000;
/// The XIP maintenance window; address bits [2:0] = 2: invalidate the line holding that flash address.
const XIP_MAINTENANCE: usize = 0x1800_0000;
const INVALIDATE_BY_ADDRESS: usize = 2;
const LINE: usize = 8;

pub static HOLD_MAX: AtomicU32 = AtomicU32::new(0);
/// The maxima since the last `[STAT] lock` line (10 s windows).
pub static HOLD_WIN: AtomicU32 = AtomicU32::new(0);
pub static WAIT_WIN: AtomicU32 = AtomicU32::new(0);
pub static HOLDS: AtomicU32 = AtomicU32::new(0);
pub static WAIT_MAX: AtomicU32 = AtomicU32::new(0);
pub static PROBES: AtomicU32 = AtomicU32::new(0);
/// Core 1 probes that waited 1 us (150 cycles) or more.
pub static CONTENDED: AtomicU32 = AtomicU32::new(0);

/// This core's cycle counter, started on first use (each core has its own DWT).
#[inline(always)]
pub fn cycles() -> u32 {
    // SAFETY: the executing core's own DEMCR, DWT_CTRL and CYCCNT; setting TRCENA and CYCCNTENA only starts the counter.
    unsafe {
        if DWT_CTRL.read_volatile() & 1 == 0 {
            DEMCR.write_volatile(DEMCR.read_volatile() | (1 << 24));
            DWT_CTRL.write_volatile(DWT_CTRL.read_volatile() | 1);
        }
        DWT_CYCCNT.read_volatile()
    }
}

fn evict(start: usize, len: usize) {
    if !(XIP_BASE..XIP_END).contains(&start) {
        return;
    }
    let mut a = start & !(LINE - 1);
    while a < start + len {
        // SAFETY: a byte write to the XIP maintenance window: it invalidates one clean flash line, no data changes.
        unsafe { ((XIP_MAINTENANCE + (a - XIP_BASE)) as *mut u8).add(INVALIDATE_BY_ADDRESS).write_volatile(0) };
        a += LINE;
    }
}

/// Evicts `fw_settings::TABLE` and every name it points to from the XIP cache (nothing when they lie in SRAM).
pub fn cold() {
    for d in fw_settings::TABLE.iter() {
        evict(d.name.as_ptr() as usize, d.name.len());
    }
    evict(fw_settings::TABLE.as_ptr() as usize, core::mem::size_of_val(&fw_settings::TABLE));
    cortex_m::asm::dsb();
}

pub fn note_hold(took: u32) {
    HOLD_MAX.fetch_max(took, Ordering::Relaxed);
    HOLD_WIN.fetch_max(took, Ordering::Relaxed);
    HOLDS.fetch_add(1, Ordering::Relaxed);
}

/// Core 1: one empty critical section, its acquire wait timed.
#[inline(always)]
pub fn probe() {
    let begun = cycles();
    critical_section::with(|_| {
        let took = cycles().wrapping_sub(begun);
        WAIT_MAX.fetch_max(took, Ordering::Relaxed);
        WAIT_WIN.fetch_max(took, Ordering::Relaxed);
        if took >= 150 {
            CONTENDED.fetch_add(1, Ordering::Relaxed);
        }
    });
    PROBES.fetch_add(1, Ordering::Relaxed);
}

/// At boot: one full name scan of the table cold and one warm, in cycles (the eviction works when cold exceeds warm in flash).
pub fn boot_check() {
    let scan = || {
        let begun = cycles();
        let found = fw_settings::TABLE
            .iter()
            .position(|d| d.name.as_bytes() == core::hint::black_box(b"NO_SUCH_PARAM_X".as_slice()));
        core::hint::black_box(found);
        cycles().wrapping_sub(begun)
    };
    cold();
    let c = scan();
    let w = scan();
    defmt::info!(
        "[INFO] lock-timing: TABLE at {=usize:#x} ({=usize} B), a full name scan cold {=u32} cycles, warm {=u32} cycles",
        fw_settings::TABLE.as_ptr() as usize,
        core::mem::size_of_val(&fw_settings::TABLE),
        c,
        w
    );
}

pub fn stat() {
    let hz = embassy_rp::clocks::clk_sys_freq();
    let us = |c: u32| (u64::from(c) * 1_000_000 / u64::from(hz.max(1))) as u32;
    let (hold, wait) = (HOLD_MAX.load(Ordering::Relaxed), WAIT_MAX.load(Ordering::Relaxed));
    let (hold_win, wait_win) = (HOLD_WIN.swap(0, Ordering::Relaxed), WAIT_WIN.swap(0, Ordering::Relaxed));
    defmt::info!(
        "[STAT] lock: core 0 store::with holds {=u32} (cold TABLE), max {=u32} cycles ({=u32} us), last 10 s {=u32} us; core 1 probes {=u32}, contended {=u32}, wait max {=u32} cycles ({=u32} us), last 10 s {=u32} us; clk_sys {=u32} Hz",
        HOLDS.load(Ordering::Relaxed),
        hold,
        us(hold),
        us(hold_win),
        PROBES.load(Ordering::Relaxed),
        CONTENDED.load(Ordering::Relaxed),
        wait,
        us(wait),
        us(wait_win),
        hz
    );
}
