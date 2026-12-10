use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use cortex_m::peripheral::scb::VectActive;
use cortex_m::peripheral::{DWT, SCB};
use embassy_futures::yield_now;
use embassy_rp::pac;
use embassy_time::{Duration, Ticker};
use fw_core::watchdog::task;
use fw_core::xcore::{Seqlock, TripleBuffer};
use fw_flight::lab::link::{LabState, LinkStats, PLAN_AGE_MAX_US, SLICE_CAP_US, SOLVE_PERIOD_US};
#[cfg(feature = "ctl-plantest")]
use fw_flight::lab::link::{Core1Link, Plan, SyntheticLoad};
#[cfg(feature = "ctl-ltvmpc")]
use fw_flight::lab::ltv::{Condenser, LtvPlan, UNITS};
#[cfg(feature = "ctl-ltvmpc")]
use fw_flight::lab::ltvmpc::LtvLink;
#[cfg(feature = "ctl-ltvmpc")]
use static_cell::ConstStaticCell;
use fw_flight::tagged;

#[cfg(feature = "ctl-plantest")]
pub const LOAD_US: u32 = 5_000;
#[cfg(feature = "ctl-plantest")]
pub const SLICE_US: u32 = 160;
#[cfg(feature = "ctl-ltvmpc")]
pub const SLICE_US: u32 = 150;
const READ_ATTEMPTS: u32 = 8;
#[cfg(feature = "lab-core0-stall")]
const STALL_ARMED_US: u64 = 10_000_000;
#[cfg(feature = "lab-core0-stall")]
const STALL_US: u64 = 100_000;

#[cfg(feature = "ctl-plantest")]
type Payload = Plan;
#[cfg(feature = "ctl-ltvmpc")]
type Payload = LtvPlan;

static STATE: Seqlock<LabState> = Seqlock::new(LabState::NONE);
static PLAN: TripleBuffer<Payload> = TripleBuffer::new(Payload::NONE);
static PLAN_SEQ: AtomicU32 = AtomicU32::new(0);
static STATS: LinkStats = LinkStats::new();
static SOLVES: AtomicU32 = AtomicU32::new(0);
static IDLE: AtomicU32 = AtomicU32::new(0);
static SLICE_MAX_US: AtomicU32 = AtomicU32::new(0);
static OVER_CAP: AtomicU32 = AtomicU32::new(0);
static WALL_LAST_US: AtomicU32 = AtomicU32::new(0);
static WALL_MAX_US: AtomicU32 = AtomicU32::new(0);
static OVERRUNS: AtomicU32 = AtomicU32::new(0);
#[cfg(feature = "ctl-ltvmpc")]
static LOAD_LAST_US: AtomicU32 = AtomicU32::new(0);
#[cfg(feature = "ctl-ltvmpc")]
static LOAD_MAX_US: AtomicU32 = AtomicU32::new(0);
#[cfg(feature = "ctl-ltvmpc")]
static SLICES_LAST: AtomicU32 = AtomicU32::new(0);
#[cfg(feature = "ctl-ltvmpc")]
static UNIT_MAX_US: AtomicU32 = AtomicU32::new(0);
#[cfg(feature = "ctl-ltvmpc")]
static INVALID: AtomicU32 = AtomicU32::new(0);
#[cfg(feature = "ctl-ltvmpc")]
static RATES_LIN: [AtomicU32; 3] = [AtomicU32::new(0), AtomicU32::new(0), AtomicU32::new(0)];
static COUNTING: AtomicBool = AtomicBool::new(false);
static POLL_BEGAN: [AtomicU32; 3] = [const { AtomicU32::new(0) }; 3];
static POLLS: [AtomicU32; 3] = [const { AtomicU32::new(0) }; 3];
static BUSY: [AtomicU32; 3] = [const { AtomicU32::new(0) }; 3];
static LONGEST_WINDOW: [AtomicU32; 3] = [const { AtomicU32::new(0) }; 3];
static LONGEST: [AtomicU32; 3] = [const { AtomicU32::new(0) }; 3];
static ISR_AT_POLL: AtomicU32 = AtomicU32::new(0);
static ISR_AT_IDLE: AtomicU32 = AtomicU32::new(0);
static IDLE_BEGAN: AtomicU32 = AtomicU32::new(0);
static BETWEEN: AtomicU32 = AtomicU32::new(0);
static LAST: [AtomicU32; 9] = [const { AtomicU32::new(0) }; 9];

const THREAD: usize = 0;
const SWI_IRQ_0: u8 = 47;
const SWI_IRQ_1: u8 = 48;

fn slot() -> Option<usize> {
    if pac::SIO.cpuid().read() != 0 {
        return None;
    }
    match SCB::vect_active() {
        VectActive::ThreadMode => Some(THREAD),
        VectActive::Interrupt { irqn: SWI_IRQ_0 } => Some(1),
        VectActive::Interrupt { irqn: SWI_IRQ_1 } => Some(2),
        _ => None,
    }
}

fn isr_busy() -> u32 {
    BUSY[1].load(Ordering::Relaxed).wrapping_add(BUSY[2].load(Ordering::Relaxed))
}

fn add(counter: &AtomicU32, cycles: u32) {
    counter.store(counter.load(Ordering::Relaxed).wrapping_add(cycles), Ordering::Relaxed);
}

#[unsafe(no_mangle)]
fn _embassy_trace_poll_start(_executor_id: u32) {
    let Some(i) = slot() else {
        return;
    };
    let now = DWT::cycle_count();
    if i == THREAD {
        let isr = isr_busy();
        let between = now.wrapping_sub(IDLE_BEGAN.load(Ordering::Relaxed));
        add(&BETWEEN, between.wrapping_sub(isr.wrapping_sub(ISR_AT_IDLE.load(Ordering::Relaxed))));
        ISR_AT_POLL.store(isr, Ordering::Relaxed);
    }
    if let Some(began) = POLL_BEGAN.get(i) {
        began.store(now, Ordering::Relaxed);
    }
}

#[unsafe(no_mangle)]
fn _embassy_trace_executor_idle(_executor_id: u32) {
    let Some(i) = slot() else {
        return;
    };
    let now = DWT::cycle_count();
    let (Some(began), Some(polls), Some(busy), Some(window), Some(longest)) =
        (POLL_BEGAN.get(i), POLLS.get(i), BUSY.get(i), LONGEST_WINDOW.get(i), LONGEST.get(i))
    else {
        return;
    };
    let mut spent = now.wrapping_sub(began.load(Ordering::Relaxed));
    if i == THREAD {
        let isr = isr_busy();
        spent = spent.wrapping_sub(isr.wrapping_sub(ISR_AT_POLL.load(Ordering::Relaxed)));
        ISR_AT_IDLE.store(isr, Ordering::Relaxed);
        IDLE_BEGAN.store(now, Ordering::Relaxed);
    }
    bump(polls);
    add(busy, spent);
    raise(window, spent);
    raise(longest, spent);
}

#[unsafe(no_mangle)]
fn _embassy_trace_task_new(_executor_id: u32, _task_id: u32) {}

#[unsafe(no_mangle)]
fn _embassy_trace_task_end(_executor_id: u32, _task_id: u32) {}

#[unsafe(no_mangle)]
fn _embassy_trace_task_exec_begin(_executor_id: u32, _task_id: u32) {}

#[unsafe(no_mangle)]
fn _embassy_trace_task_exec_end(_executor_id: u32, _task_id: u32) {}

#[unsafe(no_mangle)]
fn _embassy_trace_task_ready_begin(_executor_id: u32, _task_id: u32) {}

fn start_counting() {
    // SAFETY: MARV-S-044
    let mut p = unsafe { cortex_m::Peripherals::steal() };
    p.DCB.enable_trace();
    p.DWT.enable_cycle_counter();
    COUNTING.store(DWT::has_cycle_counter() && DWT::cycle_counter_enabled(), Ordering::Relaxed);
}

#[cfg(feature = "ctl-plantest")]
pub fn core1() -> Option<Core1Link<'static>> {
    Some(Core1Link::new(STATE.take_writer()?, PLAN.take_reader()?, &PLAN_SEQ, &STATS))
}

#[cfg(feature = "ctl-ltvmpc")]
static LAW_PLAN: ConstStaticCell<LtvPlan> = ConstStaticCell::new(LtvPlan::NONE);

#[cfg(feature = "ctl-ltvmpc")]
pub fn law_plan() -> Option<&'static mut LtvPlan> {
    LAW_PLAN.try_take()
}

#[cfg(feature = "ctl-ltvmpc")]
pub fn core1() -> Option<LtvLink<'static>> {
    Some(LtvLink::new(STATE.take_writer()?, PLAN.take_reader()?, &PLAN_SEQ, &STATS))
}

fn bump(counter: &AtomicU32) {
    counter.store(counter.load(Ordering::Relaxed).wrapping_add(1), Ordering::Relaxed);
}

fn raise(max: &AtomicU32, value: u32) {
    if value > max.load(Ordering::Relaxed) {
        max.store(value, Ordering::Relaxed);
    }
}

#[cfg(feature = "lab-core0-stall")]
fn stall_once(armed_at_us: &mut Option<u64>, stalled: &mut bool) {
    let now_us = crate::now_us();
    if !crate::settings::HANDSHAKE.armed() {
        *armed_at_us = None;
        return;
    }
    let since_us = *armed_at_us.get_or_insert(now_us);
    if *stalled || now_us.saturating_sub(since_us) < STALL_ARMED_US {
        return;
    }
    *stalled = true;
    while crate::now_us().saturating_sub(now_us) < STALL_US {}
    defmt::info!(
        "[INFO] lab-core0-stall: core 0's executor held {=u64} us without a yield, from {=u64} ms",
        crate::now_us().saturating_sub(now_us),
        now_us / 1000
    );
}

#[embassy_executor::task]
pub async fn solver() -> ! {
    tagged(&crate::watchdog::RUNNING0, task::TEST, run()).await
}

async fn run() -> ! {
    start_counting();
    let Some(mut writer) = PLAN.take_writer() else {
        defmt::warn!("[WARN] LAB0: the plan buffer's writer was taken already: no plans");
        loop {
            core::future::pending::<()>().await;
        }
    };
    let mut ticker = Ticker::every(Duration::from_micros(u64::from(SOLVE_PERIOD_US)));
    let mut seq: u32 = 0;
    let mut solved: u32 = 0;
    #[cfg(feature = "ctl-ltvmpc")]
    let mut condenser = Condenser::<f32>::new();
    #[cfg(feature = "lab-core0-stall")]
    let (mut armed_at_us, mut stalled) = (None, false);
    loop {
        ticker.next().await;
        #[cfg(feature = "lab-core0-stall")]
        stall_once(&mut armed_at_us, &mut stalled);
        let Some(state) = STATE.try_read(READ_ATTEMPTS).filter(|s| s.seq != 0 && s.seq != solved) else {
            bump(&IDLE);
            continue;
        };
        solved = state.seq;
        let began_us = crate::now_us();
        #[cfg(feature = "ctl-plantest")]
        {
            let mut load = SyntheticLoad::new(LOAD_US, SLICE_US);
            while !load.done() {
                let spent_us = load.slice(crate::now_us);
                raise(&SLICE_MAX_US, spent_us);
                if spent_us > SLICE_CAP_US {
                    bump(&OVER_CAP);
                }
                yield_now().await;
            }
            seq = seq.wrapping_add(1);
            writer.write(Plan {
                seq,
                state_seq: state.seq,
                t_src_us: state.t_us,
                torque_nm: [0.0; 3],
            });
        }
        #[cfg(feature = "ctl-ltvmpc")]
        {
            condenser.start_at(state.rates_rads);
            let (mut busy_us, mut slices) = (0u32, 0u32);
            while !condenser.idle() {
                let spent_us = condenser.slice(SLICE_US, crate::now_us);
                busy_us = busy_us.saturating_add(spent_us);
                slices = slices.wrapping_add(1);
                raise(&SLICE_MAX_US, spent_us);
                if spent_us > SLICE_CAP_US {
                    bump(&OVER_CAP);
                }
                yield_now().await;
            }
            if !condenser.valid() {
                bump(&INVALID);
            }
            LOAD_LAST_US.store(busy_us, Ordering::Relaxed);
            raise(&LOAD_MAX_US, busy_us);
            SLICES_LAST.store(slices, Ordering::Relaxed);
            UNIT_MAX_US.store(condenser.unit_max_us(), Ordering::Relaxed);
            for (slot, w) in RATES_LIN.iter().zip(state.rates_rads) {
                slot.store(w.to_bits(), Ordering::Relaxed);
            }
            seq = seq.wrapping_add(1);
            writer.write(condenser.plan(seq, state.seq, state.t_us));
        }
        PLAN_SEQ.store(seq, Ordering::Release);
        let wall_us = u32::try_from(crate::now_us().saturating_sub(began_us)).unwrap_or(u32::MAX);
        WALL_LAST_US.store(wall_us, Ordering::Relaxed);
        raise(&WALL_MAX_US, wall_us);
        if wall_us > SOLVE_PERIOD_US {
            bump(&OVERRUNS);
        }
        bump(&SOLVES);
    }
}

pub fn stat() {
    #[cfg(feature = "ctl-plantest")]
    let load_us = LOAD_US;
    #[cfg(feature = "ctl-ltvmpc")]
    let load_us = LOAD_LAST_US.load(Ordering::Relaxed);
    defmt::info!(
        "[STAT] LAB0: solves {=u32}, ticks without a new state {=u32}; load {=u32} us in slices of {=u32} us: longest slice {=u32} us (cap {=u32} us), slices over the cap {=u32}; solve wall time last {=u32} us, max {=u32} us, overruns of the {=u32} us period {=u32}; plan age seen by core 1 p99 {=u32} us, max {=u32} us (limit {=u32} us), samples {=u64}; plans fresh {=u32}, refused {=u32}, fallbacks {=u32}",
        SOLVES.load(Ordering::Relaxed),
        IDLE.load(Ordering::Relaxed),
        load_us,
        SLICE_US,
        SLICE_MAX_US.load(Ordering::Relaxed),
        SLICE_CAP_US,
        OVER_CAP.load(Ordering::Relaxed),
        WALL_LAST_US.load(Ordering::Relaxed),
        WALL_MAX_US.load(Ordering::Relaxed),
        SOLVE_PERIOD_US,
        OVERRUNS.load(Ordering::Relaxed),
        STATS.age_p99_us().unwrap_or(0),
        STATS.age_max_us(),
        PLAN_AGE_MAX_US,
        STATS.age_samples(),
        STATS.fresh(),
        STATS.refused(),
        STATS.fallbacks()
    );
    #[cfg(feature = "ctl-ltvmpc")]
    defmt::info!(
        "[STAT] LTV0: condensing load max {=u32} us, last {=u32} slices of {=usize} units, longest unit {=u32} us; plans with an invalid QP {=u32}; last linearised at (x, y, z) {=f32}, {=f32}, {=f32} rad/s; plan {=usize} B",
        LOAD_MAX_US.load(Ordering::Relaxed),
        SLICES_LAST.load(Ordering::Relaxed),
        UNITS,
        UNIT_MAX_US.load(Ordering::Relaxed),
        INVALID.load(Ordering::Relaxed),
        f32::from_bits(RATES_LIN[0].load(Ordering::Relaxed)),
        f32::from_bits(RATES_LIN[1].load(Ordering::Relaxed)),
        f32::from_bits(RATES_LIN[2].load(Ordering::Relaxed)),
        core::mem::size_of::<LtvPlan>()
    );
    cpu_stat();
}

fn delta(i: usize, now: u32) -> u32 {
    let Some(last) = LAST.get(i) else {
        return 0;
    };
    now.wrapping_sub(last.swap(now, Ordering::Relaxed))
}

fn cpu_stat() {
    let mhz = (embassy_rp::clocks::clk_sys_freq() / 1_000_000).max(1);
    let window = delta(0, DWT::cycle_count()).max(1);
    let idle = delta(1, BETWEEN.load(Ordering::Relaxed));
    let busy = [0, 1, 2].map(|i| delta(2 + i, BUSY.get(i).map_or(0, |b| b.load(Ordering::Relaxed))));
    let polls = [0, 1, 2].map(|i| delta(5 + i, POLLS.get(i).map_or(0, |p| p.load(Ordering::Relaxed))));
    let longest = [0, 1, 2].map(|i| {
        (
            LONGEST_WINDOW.get(i).map_or(0, |l| l.swap(0, Ordering::Relaxed)),
            LONGEST.get(i).map_or(0, |l| l.load(Ordering::Relaxed)),
        )
    });
    let permille = |part: u32| u32::try_from(u64::from(part) * 1000 / u64::from(window)).unwrap_or(u32::MAX);
    let [thread, rc, wdg] = busy;
    let [thread_n, rc_n, wdg_n] = polls;
    let [(thread_w, thread_l), (rc_w, rc_l), (wdg_w, wdg_l)] = longest;
    defmt::info!(
        "[STAT] LAB0 CPU: cycle counter {=bool}, clk_sys {=u32} MHz, window {=u32} us; core 0 thread-mode executor busy {=u32} us ({=u32} permille) in {=u32} polls, longest poll {=u32} cycles this window, {=u32} since boot; idle between polls {=u32} us ({=u32} permille); SWI_IRQ_0 executor busy {=u32} us ({=u32} permille) in {=u32} polls, longest {=u32} cycles this window, {=u32} since boot; SWI_IRQ_1 executor busy {=u32} us ({=u32} permille) in {=u32} polls, longest {=u32} cycles this window, {=u32} since boot",
        COUNTING.load(Ordering::Relaxed),
        mhz,
        window / mhz,
        thread / mhz,
        permille(thread),
        thread_n,
        thread_w,
        thread_l,
        idle / mhz,
        permille(idle),
        rc / mhz,
        permille(rc),
        rc_n,
        rc_w,
        rc_l,
        wdg / mhz,
        permille(wdg),
        wdg_n,
        wdg_w,
        wdg_l
    );
}
