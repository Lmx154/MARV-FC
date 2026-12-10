use core::sync::atomic::{AtomicU32, Ordering};

use embassy_futures::yield_now;
use embassy_time::{Duration, Ticker};
use fw_core::watchdog::task;
use fw_core::xcore::{Seqlock, TripleBuffer};
use fw_flight::lab::link::{
    Core1Link, LabState, LinkStats, PLAN_AGE_MAX_US, Plan, SLICE_CAP_US, SOLVE_PERIOD_US, SyntheticLoad,
};
use fw_flight::tagged;

pub const LOAD_US: u32 = 5_000;
pub const SLICE_US: u32 = 160;
const READ_ATTEMPTS: u32 = 8;
#[cfg(feature = "lab-core0-stall")]
const STALL_ARMED_US: u64 = 10_000_000;
#[cfg(feature = "lab-core0-stall")]
const STALL_US: u64 = 100_000;

static STATE: Seqlock<LabState> = Seqlock::new(LabState::NONE);
static PLAN: TripleBuffer<Plan> = TripleBuffer::new(Plan::NONE);
static PLAN_SEQ: AtomicU32 = AtomicU32::new(0);
static STATS: LinkStats = LinkStats::new();
static SOLVES: AtomicU32 = AtomicU32::new(0);
static IDLE: AtomicU32 = AtomicU32::new(0);
static SLICE_MAX_US: AtomicU32 = AtomicU32::new(0);
static OVER_CAP: AtomicU32 = AtomicU32::new(0);
static WALL_LAST_US: AtomicU32 = AtomicU32::new(0);
static WALL_MAX_US: AtomicU32 = AtomicU32::new(0);
static OVERRUNS: AtomicU32 = AtomicU32::new(0);

pub fn core1() -> Option<Core1Link<'static>> {
    Some(Core1Link::new(STATE.take_writer()?, PLAN.take_reader()?, &PLAN_SEQ, &STATS))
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
    let Some(mut writer) = PLAN.take_writer() else {
        defmt::warn!("[WARN] LAB0: the plan buffer's writer was taken already: no plans");
        loop {
            core::future::pending::<()>().await;
        }
    };
    let mut ticker = Ticker::every(Duration::from_micros(u64::from(SOLVE_PERIOD_US)));
    let mut seq: u32 = 0;
    let mut solved: u32 = 0;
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
    defmt::info!(
        "[STAT] LAB0: solves {=u32}, ticks without a new state {=u32}; load {=u32} us in slices of {=u32} us: longest slice {=u32} us (cap {=u32} us), slices over the cap {=u32}; solve wall time last {=u32} us, max {=u32} us, overruns of the {=u32} us period {=u32}; plan age seen by core 1 p99 {=u32} us, max {=u32} us (limit {=u32} us), samples {=u64}; plans fresh {=u32}, refused {=u32}, fallbacks {=u32}",
        SOLVES.load(Ordering::Relaxed),
        IDLE.load(Ordering::Relaxed),
        LOAD_US,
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
}
