use core::future::{Future, poll_fn};
use core::pin::pin;
use core::sync::atomic::{AtomicU32, Ordering};
use core::task::Poll;

use embedded_hal_async::delay::DelayNs;
use fw_core::edge::Mark;
use fw_core::health::{Action, Counters, ErrorKind, Event, Health, Limits, Report, State};
use fw_core::selftest::{Outcome as SelfTestOutcome, Verdict};
use fw_core::xcore::{Kick, Seqlock, SeqlockWriter};

pub const REQ_CHECK: u8 = 1;
pub const REQ_RESTART: u8 = 2;
pub const REQ_APPLY: u8 = 4;
pub const REQ_SELF_TEST: u8 = 8;
pub const TRANSITIONS: usize = 4;

const _: () = {
    assert!(REQ_CHECK.count_ones() == 1);
    assert!(REQ_RESTART.count_ones() == 1);
    assert!(REQ_APPLY.count_ones() == 1);
    assert!(REQ_SELF_TEST.count_ones() == 1);
    assert!((REQ_CHECK | REQ_RESTART | REQ_APPLY | REQ_SELF_TEST).count_ones() == 4);
};

const DEADLINE_FLOOR_US: u64 = 10_000;
const SLICE_MS: u64 = 100;
const READ_ATTEMPTS: u32 = 64;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ImuReading {
    pub gyro_rads: [f32; 3],
    pub accel_mps2: [f32; 3],
    pub temperature_c: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImuSample {
    pub reading: ImuReading,
    pub t_us: u64,
    pub seq: u32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum StampSource {
    #[default]
    Wake,
    Edge,
    Rejected,
    Blackout,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Stamp {
    pub source: StampSource,
    pub edge_minus_wake_us: i32,
}

pub fn stamp_time(mark: Mark, wake_us: u64, last_us: Option<u64>, period_us: u64) -> (u64, Stamp) {
    let (edge_us, clear) = match mark {
        Mark::Level => return (wake_us, Stamp::default()),
        Mark::Edge { t_us } => (t_us, true),
        Mark::Blackout { t_us } => (t_us, false),
    };
    let edge_minus_wake_us = if edge_us <= wake_us {
        i32::try_from(wake_us - edge_us).map_or(i32::MIN, |d| -d)
    } else {
        i32::try_from(edge_us - wake_us).unwrap_or(i32::MAX)
    };
    let valid = edge_us <= wake_us && wake_us - edge_us <= period_us && last_us.is_none_or(|last| edge_us > last);
    match (clear, valid) {
        (true, true) => (edge_us, Stamp { source: StampSource::Edge, edge_minus_wake_us }),
        (true, false) => (wake_us, Stamp { source: StampSource::Rejected, edge_minus_wake_us }),
        (false, _) => (wake_us, Stamp { source: StampSource::Blackout, edge_minus_wake_us }),
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pending {
    Data,
    Nothing,
    PowerOnReset,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct StartFailure {
    pub identified: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VerifyStep {
    More,
    PassComplete,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Latency {
    pub max_us: u32,
    pub window_us: u32,
    pub polls: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VerifyError {
    Mismatch,
    Failed(ErrorKind),
}

#[allow(async_fn_in_trait, reason = "the adapter is implemented and awaited on one core; no `Send` bound is wanted")]
pub trait ImuAdapter {
    async fn data_ready(&mut self) -> Mark;
    async fn start<D: DelayNs>(&mut self, delay: &mut D) -> Result<(), StartFailure>;
    async fn acquire(&mut self) -> Result<ImuReading, ErrorKind>;
    async fn status(&mut self) -> Result<Pending, ErrorKind>;
    async fn verify_step(&mut self) -> Result<VerifyStep, VerifyError>;
    fn verify_every(&self) -> u32;
    fn data_waiting(&mut self) -> bool;
    async fn apply<D: DelayNs>(&mut self, delay: &mut D) -> Result<(), ErrorKind>;
    async fn recover<D: DelayNs>(&mut self, delay: &mut D) -> Result<(), ErrorKind>;
    async fn restart<D: DelayNs>(&mut self, delay: &mut D) -> Result<(), ErrorKind>;
    async fn self_test<D: DelayNs>(&mut self, delay: &mut D) -> Verdict;
    fn calls(&self) -> u32;
    fn latency(&self) -> Latency {
        Latency::default()
    }
}

pub const LOG_YIELDS: u32 = 2;

pub trait SampleSink {
    type Stepped;
    fn sample(&mut self, sample: &ImuSample, stamp: Stamp) -> Self::Stepped;
    fn yields_before_log(&self) -> bool {
        false
    }
    fn log(&mut self, _: &ImuSample, _: Stamp, _: Self::Stepped) {}
}

impl SampleSink for () {
    type Stepped = ();
    fn sample(&mut self, _: &ImuSample, _: Stamp) {}
}

pub struct CountingDelay<D> {
    inner: D,
    count: u32,
}

impl<D> CountingDelay<D> {
    pub const fn new(inner: D) -> Self {
        Self { inner, count: 0 }
    }

    pub fn count(&self) -> u32 {
        self.count
    }
}

impl<D: DelayNs> DelayNs for CountingDelay<D> {
    async fn delay_ns(&mut self, ns: u32) {
        self.count = self.count.wrapping_add(1);
        self.inner.delay_ns(ns).await;
    }

    async fn delay_us(&mut self, us: u32) {
        self.count = self.count.wrapping_add(1);
        self.inner.delay_us(us).await;
    }

    async fn delay_ms(&mut self, ms: u32) {
        self.count = self.count.wrapping_add(1);
        self.inner.delay_ms(ms).await;
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Transition {
    pub before: State,
    pub after: State,
    pub at_ms: u64,
    pub error: ErrorKind,
    pub report: Option<Report>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImuStatus {
    pub state: State,
    pub health: Counters,
    pub calls: u32,
    pub progress: u32,
    pub latest: Option<ImuSample>,
    pub samples: u32,
    pub last_sample_us: Option<u64>,
    pub max_gap_us: u64,
    pub missed_edges: u32,
    pub checks: u32,
    pub missed_at_us: u64,
    pub missed_late_us: u64,
    pub delays: u32,
    pub delays_after_start: u32,
    pub restart_outcome: u32,
    pub self_test: Option<SelfTestOutcome>,
    pub restart_taken: u32,
    pub restart_taken_ms: u64,
    pub attempt_ms: u64,
    pub failure_ms: u64,
    pub attempt_failed_ms: u64,
    pub transitions: u32,
    pub ring: [Option<Transition>; TRANSITIONS],
    pub verifies: u32,
    pub verify_passes: u32,
    pub verify_last_us: u32,
    pub verify_min_us: u32,
    pub verify_max_us: u32,
    pub verify_pending: u32,
    pub long_gaps: u32,
    pub long_gaps_after_verify: u32,
    pub latency: Latency,
    pub stamp: Stamp,
    pub stamp_edges: u32,
    pub stamp_fallbacks: u32,
    pub stamp_rejects: u32,
    pub stamp_blackouts: u32,
}

impl ImuStatus {
    pub const INITIAL: Self = Self {
        state: State::Starting,
        health: Counters {
            errors: 0,
            timeouts: 0,
            recoveries: 0,
            attempts: 0,
            config_restored: 0,
            overflows: 0,
            last_error: ErrorKind::None,
            present: false,
        },
        calls: 0,
        progress: 0,
        latest: None,
        samples: 0,
        last_sample_us: None,
        max_gap_us: 0,
        missed_edges: 0,
        checks: 0,
        missed_at_us: 0,
        missed_late_us: 0,
        delays: 0,
        delays_after_start: 0,
        restart_outcome: 0,
        self_test: None,
        restart_taken: 0,
        restart_taken_ms: 0,
        attempt_ms: 0,
        failure_ms: 0,
        attempt_failed_ms: 0,
        transitions: 0,
        ring: [None; TRANSITIONS],
        verifies: 0,
        verify_passes: 0,
        verify_last_us: 0,
        verify_min_us: 0,
        verify_max_us: 0,
        verify_pending: 0,
        long_gaps: 0,
        long_gaps_after_verify: 0,
        latency: Latency {
            max_us: 0,
            window_us: 0,
            polls: 0,
        },
        stamp: Stamp {
            source: StampSource::Wake,
            edge_minus_wake_us: 0,
        },
        stamp_edges: 0,
        stamp_fallbacks: 0,
        stamp_rejects: 0,
        stamp_blackouts: 0,
    };
}

pub struct ImuCells {
    kick: Kick,
    restart_number: AtomicU32,
    self_test_number: AtomicU32,
    status: Seqlock<ImuStatus>,
}

impl ImuCells {
    pub const fn new() -> Self {
        Self {
            kick: Kick::new(),
            restart_number: AtomicU32::new(0),
            self_test_number: AtomicU32::new(0),
            status: Seqlock::new(ImuStatus::INITIAL),
        }
    }

    pub fn request_self_test(&self, number: u32) {
        self.self_test_number.store(number, Ordering::Release);
        self.kick.kick(REQ_SELF_TEST);
    }

    pub fn self_test_number(&self) -> u32 {
        self.self_test_number.load(Ordering::Acquire)
    }

    pub fn request_check(&self) {
        self.kick.kick(REQ_CHECK);
    }

    pub fn request_restart(&self, number: u32) {
        self.restart_number.store(number, Ordering::Release);
        self.kick.kick(REQ_RESTART);
    }

    pub fn restart_number(&self) -> u32 {
        self.restart_number.load(Ordering::Acquire)
    }

    pub fn read(&self) -> Option<ImuStatus> {
        self.status.try_read(READ_ATTEMPTS)
    }
}

impl Default for ImuCells {
    fn default() -> Self {
        Self::new()
    }
}

enum Woken {
    Edge(Mark),
    Kick(u8),
}

async fn edge_or_kick<F: Future<Output = Mark>>(edge: F, kick: &Kick) -> Woken {
    let mut edge = pin!(edge);
    let mut bits = pin!(kick.wait());
    poll_fn(|cx| {
        if let Poll::Ready(mark) = edge.as_mut().poll(cx) {
            return Poll::Ready(Woken::Edge(mark));
        }
        match bits.as_mut().poll(cx) {
            Poll::Ready(b) => Poll::Ready(Woken::Kick(b)),
            Poll::Pending => Poll::Pending,
        }
    })
    .await
}

pub struct ImuTask<'a, A, D, S> {
    cells: &'a ImuCells,
    writer: SeqlockWriter<'a, ImuStatus>,
    adapter: A,
    delay: CountingDelay<D>,
    now_us: fn() -> u64,
    period_us: u64,
    deadline_us: u64,
    long_gap_us: u64,
    verified: bool,
    health: Health,
    action: Action,
    status: ImuStatus,
    seq: u32,
    pending: u8,
    since_step: u32,
    last_status_us: u64,
    restart_run: Option<u32>,
    strong_first: bool,
    delays_at_start: Option<u32>,
    sink: S,
}

impl<'a, A: ImuAdapter, D: DelayNs, S: SampleSink> ImuTask<'a, A, D, S> {
    pub fn new(
        cells: &'a ImuCells,
        adapter: A,
        delay: D,
        now_us: fn() -> u64,
        period_us: u32,
        limits: Limits,
        sink: S,
    ) -> Option<Self> {
        let writer = cells.status.take_writer()?;
        let mut health = Health::new(limits);
        let now = now_us();
        let action = health.step(Event::Tick, now / 1000).action;
        Some(Self {
            cells,
            writer,
            adapter,
            delay: CountingDelay::new(delay),
            now_us,
            period_us: u64::from(period_us),
            deadline_us: (3 * u64::from(period_us)).max(DEADLINE_FLOOR_US),
            long_gap_us: 3 * u64::from(period_us) / 2,
            verified: false,
            health,
            action,
            status: ImuStatus::INITIAL,
            seq: 0,
            pending: 0,
            since_step: 0,
            last_status_us: 0,
            restart_run: None,
            strong_first: false,
            delays_at_start: None,
            sink,
        })
    }

    pub async fn run(mut self) -> ! {
        loop {
            self.once().await;
        }
    }

    pub async fn once(&mut self) {
        let seq = self.seq;
        self.pending |= self.cells.kick.take();
        let mut restart = None;
        if self.take(REQ_SELF_TEST) {
            let number = self.cells.self_test_number();
            self.self_test(number).await;
            restart = Some(number);
        }
        if self.take(REQ_RESTART) {
            restart = Some(self.cells.restart_number());
        }
        if let Some(number) = restart {
            self.restart_run = Some(number);
            self.strong_first = true;
            let (before, now) = (self.health.state(), self.now_ms());
            self.action = self.health.step(Event::Restart, now).action;
            self.status.restart_taken = number;
            self.status.restart_taken_ms = now;
            self.record(before, None, now);
            self.publish();
        }
        if matches!(self.action, Action::Start | Action::Restart) {
            self.take(REQ_APPLY);
        }
        let event = match self.action {
            Action::Start if core::mem::take(&mut self.strong_first) => {
                match self.adapter.restart(&mut self.delay).await {
                    Ok(()) if self.fresh_sample().await => Event::StartOk,
                    Ok(()) => Event::StartFailed { identified: true },
                    Err(_) => Event::StartFailed { identified: false },
                }
            }
            Action::Start => match self.adapter.start(&mut self.delay).await {
                Ok(()) if self.fresh_sample().await => Event::StartOk,
                Ok(()) => Event::StartFailed { identified: true },
                Err(f) => Event::StartFailed {
                    identified: f.identified,
                },
            },
            Action::Reconfigure => Event::ReconfigureDone {
                ok: self.adapter.apply(&mut self.delay).await.is_ok(),
            },
            Action::Recover => {
                self.status.attempt_ms = self.now_ms();
                self.publish();
                let ok = self.adapter.recover(&mut self.delay).await.is_ok()
                    && self.fresh_sample().await;
                Event::RecoverDone { ok }
            }
            Action::Restart => {
                let ok = self.adapter.restart(&mut self.delay).await.is_ok()
                    && self.fresh_sample().await;
                Event::RestartDone { ok }
            }
            Action::WaitUntil(until) => {
                self.wait_until(until).await;
                Event::Tick
            }
            Action::None if matches!(self.health.state(), State::Ok | State::Degraded) => {
                let now = (self.now_us)();
                if self.take(REQ_APPLY) {
                    Event::Tick
                } else if self.since_step >= self.adapter.verify_every()
                    && !self.adapter.data_waiting()
                {
                    self.since_step = 0;
                    let result = self.adapter.verify_step().await;
                    self.bump();
                    self.note_verify(now);
                    if self.adapter.data_waiting() {
                        self.status.verify_pending = self.status.verify_pending.wrapping_add(1);
                    }
                    match result {
                        Ok(VerifyStep::More) => Event::Tick,
                        Ok(VerifyStep::PassComplete) => {
                            self.status.verify_passes = self.status.verify_passes.wrapping_add(1);
                            Event::Tick
                        }
                        Err(VerifyError::Mismatch) => Event::VerifyMismatch,
                        Err(VerifyError::Failed(kind)) => Event::Error(kind),
                    }
                } else {
                    self.sample().await
                }
            }
            Action::Park | Action::None => {
                if !self.take(REQ_CHECK) {
                    self.pending |= self.cells.kick.wait().await & !REQ_CHECK;
                }
                Event::Tick
            }
        };
        self.bump();

        let (before, now) = (self.health.state(), self.now_ms());
        let step = self.health.step(event, now);
        self.action = step.action;
        if step.report == Some(Report::EnteredRecovering) {
            self.status.failure_ms = now;
        }
        if event == (Event::RestartDone { ok: false }) {
            self.status.failure_ms = now;
            self.status.attempt_failed_ms = now;
        }
        self.record(before, step.report, now);
        let after = self.health.state();
        if self.delays_at_start.is_none() && after == State::Ok {
            self.delays_at_start = Some(self.delay.count());
        }
        self.pending |= self.cells.kick.take();
        if let Some(number) = self.restart_run
            && self.pending & REQ_RESTART == 0
        {
            let ok = match after {
                State::Ok => Some(1),
                State::Failed | State::Absent => Some(0),
                _ => None,
            };
            if let Some(ok) = ok {
                self.status.restart_outcome = number << 1 | ok;
                self.restart_run = None;
            }
        }
        self.publish();
        if self.seq != seq
            && let Some(sample) = self.status.latest
        {
            let stamp = self.status.stamp;
            let stepped = self.sink.sample(&sample, stamp);
            if self.sink.yields_before_log() {
                for _ in 0..LOG_YIELDS {
                    let mut yielded = false;
                    poll_fn(|cx| {
                        if core::mem::replace(&mut yielded, true) {
                            Poll::Ready(())
                        } else {
                            cx.waker().wake_by_ref();
                            Poll::Pending
                        }
                    })
                    .await;
                }
            }
            self.sink.log(&sample, stamp, stepped);
        }
    }

    fn now_ms(&self) -> u64 {
        (self.now_us)() / 1000
    }

    fn bump(&mut self) {
        self.status.progress = self.status.progress.wrapping_add(1);
    }

    fn take(&mut self, bit: u8) -> bool {
        let taken = self.pending & bit != 0;
        self.pending &= !bit;
        taken
    }

    fn record(&mut self, before: State, report: Option<Report>, now_ms: u64) {
        let after = self.health.state();
        if after == before && report.is_none() {
            return;
        }
        let index = self.status.transitions as usize % TRANSITIONS;
        if let Some(slot) = self.status.ring.get_mut(index) {
            *slot = Some(Transition {
                before,
                after,
                at_ms: now_ms,
                error: self.health.counters().last_error,
                report,
            });
        }
        self.status.transitions = self.status.transitions.wrapping_add(1);
    }

    fn publish(&mut self) {
        self.status.state = self.health.state();
        self.status.health = *self.health.counters();
        self.status.calls = self.adapter.calls();
        let count = self.delay.count();
        self.status.delays = count;
        self.status.delays_after_start =
            self.delays_at_start.map_or(0, |at| count.wrapping_sub(at));
        self.status.latency = self.adapter.latency();
        self.writer.write(self.status);
    }

    async fn sample(&mut self) -> Event {
        if self.take(REQ_CHECK) {
            return self.check().await;
        }
        match edge_or_kick(self.adapter.data_ready(), &self.cells.kick).await {
            Woken::Edge(mark) => {
                self.bump();
                self.read(mark).await
            }
            Woken::Kick(bits) => {
                self.pending |= bits;
                if self.take(REQ_CHECK) {
                    self.check().await
                } else {
                    Event::Tick
                }
            }
        }
    }

    async fn check(&mut self) -> Event {
        self.status.checks = self.status.checks.wrapping_add(1);
        let now = (self.now_us)();
        let last = self.status.last_sample_us.unwrap_or(0);
        if now.saturating_sub(last.max(self.last_status_us)) <= self.deadline_us {
            return Event::Tick;
        }
        self.last_status_us = now;
        let pending = self.adapter.status().await;
        self.bump();
        match pending {
            Ok(Pending::Data) => {
                self.status.missed_edges = self.status.missed_edges.wrapping_add(1);
                self.status.missed_at_us = now;
                self.status.missed_late_us = now.saturating_sub(last);
                self.read(Mark::Level).await
            }
            Ok(Pending::Nothing) => Event::Error(ErrorKind::Timeout),
            Ok(Pending::PowerOnReset) => Event::PowerOnReset,
            Err(kind) => Event::Error(kind),
        }
    }

    async fn fresh_sample(&mut self) -> bool {
        let begun = (self.now_us)();
        loop {
            match edge_or_kick(self.adapter.data_ready(), &self.cells.kick).await {
                Woken::Edge(mark) => {
                    self.bump();
                    return matches!(self.read(mark).await, Event::Good);
                }
                Woken::Kick(bits) => {
                    self.bump();
                    self.pending |= bits & !REQ_CHECK;
                    if (self.now_us)().saturating_sub(begun) > self.deadline_us {
                        return false;
                    }
                }
            }
        }
    }

    async fn self_test(&mut self, number: u32) {
        let begun = (self.now_us)();
        let verdict = self.adapter.self_test(&mut self.delay).await;
        self.bump();
        let took_us = u32::try_from((self.now_us)().saturating_sub(begun)).unwrap_or(u32::MAX);
        self.status.self_test = Some(SelfTestOutcome {
            number,
            verdict,
            took_us,
        });
        self.publish();
    }

    fn note_verify(&mut self, begun: u64) {
        let took = u32::try_from((self.now_us)().saturating_sub(begun)).unwrap_or(u32::MAX);
        let s = &mut self.status;
        s.verify_min_us = if s.verifies == 0 {
            took
        } else {
            s.verify_min_us.min(took)
        };
        s.verify_max_us = s.verify_max_us.max(took);
        s.verify_last_us = took;
        s.verifies = s.verifies.wrapping_add(1);
        self.verified = true;
    }

    async fn read(&mut self, mark: Mark) -> Event {
        let wake_us = (self.now_us)();
        let (t_us, stamp) = stamp_time(mark, wake_us, self.status.last_sample_us, self.period_us);
        match self.adapter.acquire().await {
            Ok(reading) => {
                match stamp.source {
                    StampSource::Edge => self.status.stamp_edges = self.status.stamp_edges.wrapping_add(1),
                    StampSource::Wake => self.status.stamp_fallbacks = self.status.stamp_fallbacks.wrapping_add(1),
                    StampSource::Rejected => {
                        self.status.stamp_fallbacks = self.status.stamp_fallbacks.wrapping_add(1);
                        self.status.stamp_rejects = self.status.stamp_rejects.wrapping_add(1);
                    }
                    StampSource::Blackout => {
                        self.status.stamp_fallbacks = self.status.stamp_fallbacks.wrapping_add(1);
                        self.status.stamp_blackouts = self.status.stamp_blackouts.wrapping_add(1);
                    }
                }
                self.status.stamp = stamp;
                if let Some(last) = self.status.last_sample_us {
                    let gap = t_us.saturating_sub(last);
                    self.status.max_gap_us = self.status.max_gap_us.max(gap);
                    if gap > self.long_gap_us
                        && matches!(self.health.state(), State::Ok | State::Degraded)
                    {
                        self.status.long_gaps = self.status.long_gaps.wrapping_add(1);
                        if self.verified {
                            self.status.long_gaps_after_verify =
                                self.status.long_gaps_after_verify.wrapping_add(1);
                        }
                    }
                }
                self.verified = false;
                self.status.last_sample_us = Some(t_us);
                self.status.latest = Some(ImuSample {
                    reading,
                    t_us,
                    seq: self.seq,
                });
                self.seq = self.seq.wrapping_add(1);
                self.status.samples = self.status.samples.wrapping_add(1);
                self.since_step = self.since_step.saturating_add(1);
                Event::Good
            }
            Err(ErrorKind::Por) => Event::PowerOnReset,
            Err(kind) => Event::Error(kind),
        }
    }

    async fn wait_until(&mut self, until_ms: u64) {
        loop {
            let now = self.now_ms();
            if now >= until_ms {
                return;
            }
            let slice = (until_ms - now).min(SLICE_MS) as u32;
            self.delay.delay_ms(slice).await;
            self.bump();
            self.pending |= self.cells.kick.take();
            if self.pending & (REQ_RESTART | REQ_SELF_TEST) != 0 {
                return;
            }
            self.publish();
        }
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use std::boxed::Box;
    use std::cell::{Cell, RefCell};
    use std::rc::Rc;
    use std::task::{Context, Waker};
    use std::vec::Vec;

    const P_US: u64 = 1000;

    std::thread_local! {
        static NOW: Cell<u64> = const { Cell::new(0) };
    }

    fn now() -> u64 {
        NOW.with(Cell::get)
    }

    fn advance(us: u64) {
        NOW.with(|n| n.set(n.get() + us));
    }

    struct Fake {
        producing: bool,
        pending: Pending,
        acquire_fails: bool,
        recover_ok: bool,
        restart_ok: bool,
        steps_n: u32,
        every: u32,
        step_index: u32,
        steps: u32,
        mismatch_at: Option<u32>,
        bus_error_at: Option<u32>,
        applies: u32,
        waiting: bool,
        toggle_waiting: bool,
        steps_while_waiting: u32,
        slow_step: bool,
        calls: u32,
        starts: u32,
        restarts: u32,
        self_test_verdict: Verdict,
        self_test_us: u64,
        self_tests: u32,
        stopped: bool,
        check_during_test: Option<&'static ImuCells>,
        status_calls: u32,
        edge_lead_us: Option<u64>,
        edge_lost: bool,
        edge_blackout: bool,
    }

    struct FakeAdapter(Rc<RefCell<Fake>>);

    impl FakeAdapter {
        fn call(&self) {
            self.0.borrow_mut().calls += 1;
        }
    }

    impl ImuAdapter for FakeAdapter {
        async fn data_ready(&mut self) -> Mark {
            poll_fn(|_| {
                let edge = |fake: &mut Fake| {
                    let Some(lead) = fake.edge_lead_us.filter(|_| !core::mem::take(&mut fake.edge_lost)) else {
                        return Mark::Level;
                    };
                    let t_us = now() - lead;
                    if core::mem::take(&mut fake.edge_blackout) {
                        Mark::Blackout { t_us }
                    } else {
                        Mark::Edge { t_us }
                    }
                };
                if self.0.borrow().stopped {
                    Poll::Pending
                } else if self.0.borrow().waiting {
                    Poll::Ready(edge(&mut self.0.borrow_mut()))
                } else if self.0.borrow().producing {
                    advance(P_US);
                    Poll::Ready(edge(&mut self.0.borrow_mut()))
                } else {
                    Poll::Pending
                }
            })
            .await
        }

        async fn start<D: DelayNs>(&mut self, delay: &mut D) -> Result<(), StartFailure> {
            self.call();
            self.0.borrow_mut().starts += 1;
            self.0.borrow_mut().stopped = false;
            delay.delay_ms(2).await;
            Ok(())
        }

        async fn acquire(&mut self) -> Result<ImuReading, ErrorKind> {
            self.call();
            let mut fake = self.0.borrow_mut();
            if fake.acquire_fails {
                Err(ErrorKind::Bus)
            } else {
                fake.waiting = fake.toggle_waiting && !fake.waiting;
                Ok(ImuReading {
                    accel_mps2: [0.0, 0.0, 9.81],
                    ..ImuReading::default()
                })
            }
        }

        async fn status(&mut self) -> Result<Pending, ErrorKind> {
            self.call();
            self.0.borrow_mut().status_calls += 1;
            Ok(self.0.borrow().pending)
        }

        async fn verify_step(&mut self) -> Result<VerifyStep, VerifyError> {
            self.call();
            let mut fake = self.0.borrow_mut();
            fake.steps += 1;
            if fake.waiting {
                fake.steps_while_waiting += 1;
            }
            if fake.slow_step {
                advance(P_US * 8 / 5);
                fake.waiting = true;
            }
            let index = fake.step_index;
            fake.step_index = (index + 1) % fake.steps_n;
            if fake.mismatch_at == Some(index) {
                fake.mismatch_at = None;
                return Err(VerifyError::Mismatch);
            }
            if fake.bus_error_at == Some(index) {
                fake.bus_error_at = None;
                return Err(VerifyError::Failed(ErrorKind::Bus));
            }
            Ok(if fake.step_index == 0 {
                VerifyStep::PassComplete
            } else {
                VerifyStep::More
            })
        }

        fn verify_every(&self) -> u32 {
            self.0.borrow().every
        }

        fn data_waiting(&mut self) -> bool {
            self.0.borrow().waiting
        }

        async fn apply<D: DelayNs>(&mut self, _delay: &mut D) -> Result<(), ErrorKind> {
            self.call();
            let mut fake = self.0.borrow_mut();
            fake.applies += 1;
            fake.step_index = 0;
            Ok(())
        }

        async fn recover<D: DelayNs>(&mut self, _delay: &mut D) -> Result<(), ErrorKind> {
            self.call();
            if self.0.borrow().recover_ok {
                Ok(())
            } else {
                Err(ErrorKind::Bus)
            }
        }

        async fn restart<D: DelayNs>(&mut self, _delay: &mut D) -> Result<(), ErrorKind> {
            self.call();
            self.0.borrow_mut().restarts += 1;
            if self.0.borrow().restart_ok {
                self.0.borrow_mut().stopped = false;
                Ok(())
            } else {
                Err(ErrorKind::Bus)
            }
        }

        async fn self_test<D: DelayNs>(&mut self, delay: &mut D) -> Verdict {
            self.call();
            let (us, cells) = {
                let mut fake = self.0.borrow_mut();
                fake.self_tests += 1;
                fake.stopped = true;
                (fake.self_test_us, fake.check_during_test)
            };
            delay.delay_us(us as u32).await;
            if let Some(cells) = cells {
                cells.request_check();
            }
            self.0.borrow().self_test_verdict
        }

        fn calls(&self) -> u32 {
            self.0.borrow().calls
        }
    }

    struct FakeDelay;

    std::thread_local! {
        static SLICES: Cell<(u32, u32)> = const { Cell::new((0, 0)) };
        static RESTART_AFTER_SLICE: Cell<Option<&'static ImuCells>> = const { Cell::new(None) };
    }

    impl DelayNs for FakeDelay {
        async fn delay_ns(&mut self, ns: u32) {
            advance(u64::from(ns) / 1000);
        }

        async fn delay_ms(&mut self, ms: u32) {
            SLICES.with(|s| {
                let (count, longest) = s.get();
                s.set((count + 1, longest.max(ms)));
            });
            advance(u64::from(ms) * 1000);
            if let Some(cells) = RESTART_AFTER_SLICE.take() {
                cells.request_restart(9);
            }
        }
    }

    type Task = ImuTask<'static, FakeAdapter, FakeDelay, ()>;

    fn setup() -> (&'static ImuCells, Task, Rc<RefCell<Fake>>) {
        setup_with(P_US as u32, FakeDelay, |_| ())
    }

    fn setup_with<D: DelayNs, S: SampleSink>(
        period_us: u32,
        delay: D,
        sink: impl FnOnce(&'static ImuCells) -> S,
    ) -> (
        &'static ImuCells,
        ImuTask<'static, FakeAdapter, D, S>,
        Rc<RefCell<Fake>>,
    ) {
        NOW.with(|n| n.set(1_000_000));
        let cells: &'static ImuCells = Box::leak(Box::new(ImuCells::new()));
        let fake = Rc::new(RefCell::new(Fake {
            producing: true,
            pending: Pending::Nothing,
            acquire_fails: false,
            recover_ok: true,
            restart_ok: true,
            steps_n: 5,
            every: 4,
            step_index: 0,
            steps: 0,
            mismatch_at: None,
            bus_error_at: None,
            applies: 0,
            waiting: false,
            toggle_waiting: false,
            steps_while_waiting: 0,
            slow_step: false,
            calls: 0,
            starts: 0,
            restarts: 0,
            self_test_verdict: Verdict::Pass,
            self_test_us: 800_000,
            self_tests: 0,
            stopped: false,
            check_during_test: None,
            status_calls: 0,
            edge_lead_us: None,
            edge_lost: false,
            edge_blackout: false,
        }));
        let task = ImuTask::new(
            cells,
            FakeAdapter(fake.clone()),
            delay,
            now,
            period_us,
            Limits::DESIGN,
            sink(cells),
        )
        .expect("first writer");
        (cells, task, fake)
    }

    fn step<D: DelayNs, S: SampleSink>(task: &mut ImuTask<'static, FakeAdapter, D, S>) -> bool {
        let mut fut = pin!(task.once());
        let mut cx = Context::from_waker(Waker::noop());
        fut.as_mut().poll(&mut cx).is_ready()
    }

    fn status(cells: &ImuCells) -> ImuStatus {
        cells.read().expect("no writer in flight")
    }

    fn started() -> (&'static ImuCells, Task, Rc<RefCell<Fake>>) {
        let (cells, mut task, fake) = setup();
        assert!(step(&mut task));
        assert_eq!(status(cells).state, State::Ok);
        for _ in 0..5 {
            assert!(step(&mut task));
        }
        (cells, task, fake)
    }

    fn late_check(cells: &ImuCells, task: &mut Task, fake: &Rc<RefCell<Fake>>, late_us: u64) {
        fake.borrow_mut().producing = false;
        advance(late_us);
        cells.request_check();
        assert!(step(task));
    }

    fn missed_three(cells: &ImuCells, task: &mut Task, fake: &Rc<RefCell<Fake>>) {
        fake.borrow_mut().pending = Pending::Nothing;
        for _ in 0..3 {
            late_check(cells, task, fake, 11_000);
        }
        assert_eq!(status(cells).state, State::Recovering);
    }

    #[test]
    fn clean_stream_keeps_ok_seq_continuous_and_no_delay_after_start() {
        let (cells, mut task, _fake) = setup();
        let mut last_seq: Option<u32> = None;
        for _ in 0..3000 {
            assert!(step(&mut task));
            let s = status(cells);
            assert_eq!(s.state, State::Ok);
            if let Some(sample) = s.latest {
                if let Some(prev) = last_seq {
                    assert!(sample.seq == prev || sample.seq == prev + 1);
                }
                last_seq = Some(sample.seq);
            }
        }
        let s = status(cells);
        assert_eq!(s.latest.map(|l| l.seq + 1), Some(s.samples));
        assert!(s.samples + s.verifies >= 2999);
        assert!(s.verifies > 500);
        assert_eq!(s.health.errors, 0);
        assert_eq!(s.missed_edges, 0);
        assert_eq!(s.max_gap_us, P_US);
        assert!(s.delays > 0, "the start waits through the delay");
        assert_eq!(s.delays_after_start, 0);
    }

    #[test]
    fn a_sample_waiting_after_a_long_step_is_read_at_once() {
        let (cells, mut task, fake) = started();
        fake.borrow_mut().slow_step = true;
        let mut last = status(cells);
        let before = last.verifies;
        for _ in 0..2500 {
            assert!(
                step(&mut task),
                "the loop waited for a data-ready signal with a sample waiting"
            );
            let s = status(cells);
            if let (Some(a), Some(b)) = (last.latest, s.latest) {
                assert!(b.seq == a.seq || b.seq == a.seq + 1);
            }
            last = s;
        }
        let s = status(cells);
        assert!(s.verifies >= before + 2);
        assert_eq!(s.verify_pending, s.verifies - before);
        assert_eq!(s.verify_last_us, 1600);
        assert_eq!(s.latest.map(|l| l.seq + 1), Some(s.samples));
        assert_eq!(s.missed_edges, 0);
        assert_eq!(s.health.errors, 0);
        assert_eq!(s.state, State::Ok);
        assert!(s.max_gap_us < 2 * P_US);
    }

    #[test]
    fn a_full_verify_pass_takes_n_steps_over_n_times_k_samples_with_no_gap() {
        let (cells, mut task, fake) = setup();
        let (n, k) = (fake.borrow().steps_n, fake.borrow().every);
        let mut last: Option<u32> = None;
        for _ in 0..1000 {
            assert!(step(&mut task));
            let s = status(cells);
            if let (Some(a), Some(b)) = (last, s.latest.map(|l| l.seq)) {
                assert!(b == a || b == a + 1);
            }
            last = s.latest.map(|l| l.seq);
            if s.verify_passes == 1 {
                break;
            }
        }
        let s = status(cells);
        assert_eq!(s.verify_passes, 1);
        assert_eq!(s.verifies, n);
        assert_eq!(s.samples, n * k);
        assert_eq!(fake.borrow().steps, n);
        assert_eq!(s.max_gap_us, P_US);
        assert_eq!(s.long_gaps, 0);
        assert_eq!(s.state, State::Ok);
        assert_eq!(s.health.errors, 0);
    }

    #[test]
    fn a_mismatch_at_step_j_is_the_mismatch_event_and_reconfigures() {
        let (cells, mut task, fake) = started();
        fake.borrow_mut().mismatch_at = Some(3);
        let mut seen = false;
        for _ in 0..200 {
            assert!(step(&mut task));
            let s = status(cells);
            seen |= (0..TRANSITIONS)
                .any(|i| s.ring[i].is_some_and(|t| t.error == ErrorKind::ConfigMismatch));
            if s.health.config_restored == 1 {
                break;
            }
        }
        let s = status(cells);
        assert_eq!(s.health.config_restored, 1);
        assert_eq!(fake.borrow().applies, 1);
        assert!(seen || s.health.last_error == ErrorKind::ConfigMismatch);
        for _ in 0..50 {
            assert!(step(&mut task));
        }
        let s = status(cells);
        assert!(matches!(s.state, State::Ok | State::Degraded));
        assert_eq!(s.health.config_restored, 1);
    }

    #[test]
    fn a_bus_error_at_a_step_is_an_error_event() {
        let (cells, mut task, fake) = started();
        fake.borrow_mut().bus_error_at = Some(2);
        for _ in 0..100 {
            assert!(step(&mut task));
            if status(cells).health.errors == 1 {
                break;
            }
        }
        let s = status(cells);
        assert_eq!(s.health.errors, 1);
        assert_eq!(s.health.last_error, ErrorKind::Bus);
        assert_eq!(s.state, State::Degraded);
        assert_eq!(fake.borrow().applies, 0);
    }

    #[test]
    fn a_step_is_never_taken_while_a_sample_is_waiting() {
        let (cells, mut task, fake) = started();
        fake.borrow_mut().toggle_waiting = true;
        let mut last = status(cells);
        for _ in 0..3000 {
            assert!(step(&mut task));
            let s = status(cells);
            if let (Some(a), Some(b)) = (last.latest, s.latest) {
                assert!(b.seq == a.seq || b.seq == a.seq + 1);
            }
            last = s;
        }
        let s = status(cells);
        assert!(fake.borrow().steps > 10);
        assert_eq!(fake.borrow().steps_while_waiting, 0);
        assert_eq!(s.health.errors, 0);
        assert_eq!(s.state, State::Ok);
    }

    #[test]
    fn check_when_not_late_reads_nothing() {
        let (cells, mut task, fake) = started();
        let calls = status(cells).calls;
        late_check(cells, &mut task, &fake, 5_000);
        let s = status(cells);
        assert_eq!(s.calls, calls);
        assert_eq!(s.checks, 1);
        assert_eq!(s.health.errors, 0);
    }

    #[test]
    fn late_check_with_data_is_a_missed_edge_and_no_health_event() {
        let (cells, mut task, fake) = started();
        let before = status(cells);
        fake.borrow_mut().pending = Pending::Data;
        late_check(cells, &mut task, &fake, 15_000);
        let s = status(cells);
        assert_eq!(s.missed_edges, 1);
        assert_eq!(s.samples, before.samples + 1);
        assert_eq!(s.health.errors, 0);
        assert_eq!(s.state, State::Ok);
        assert_eq!(s.missed_late_us, 15_000);
    }

    #[test]
    fn late_check_with_nothing_is_a_deadline_miss() {
        let (cells, mut task, fake) = started();
        late_check(cells, &mut task, &fake, 15_000);
        let s = status(cells);
        assert_eq!(s.health.timeouts, 1);
        assert_eq!(s.health.errors, 1);
        assert_eq!(s.health.last_error, ErrorKind::Timeout);
        assert_eq!(s.state, State::Degraded);
    }

    #[test]
    fn three_deadline_misses_reach_recovering() {
        let (cells, mut task, fake) = started();
        missed_three(cells, &mut task, &fake);
        let s = status(cells);
        assert_eq!(s.health.timeouts, 3);
        let last = (s.transitions as usize - 1) % TRANSITIONS;
        assert_eq!(
            s.ring[last].and_then(|t| t.report),
            Some(Report::EnteredRecovering)
        );
    }

    #[test]
    fn recovery_succeeds_only_after_a_fresh_sample() {
        let (cells, mut task, fake) = started();
        missed_three(cells, &mut task, &fake);
        fake.borrow_mut().producing = true;
        fake.borrow_mut().acquire_fails = true;
        for _ in 0..4 {
            assert!(step(&mut task));
        }
        let s = status(cells);
        assert_eq!(s.state, State::Recovering);
        assert_eq!(s.health.recoveries, 0);
        fake.borrow_mut().acquire_fails = false;
        let samples = s.samples;
        for _ in 0..8 {
            assert!(step(&mut task));
            if status(cells).state == State::Ok {
                break;
            }
        }
        let s = status(cells);
        assert_eq!(s.state, State::Ok);
        assert_eq!(s.health.recoveries, 1);
        assert_eq!(s.samples, samples + 1);
    }

    fn failed_after_four(cells: &ImuCells, task: &mut Task, fake: &Rc<RefCell<Fake>>) {
        missed_three(cells, task, fake);
        fake.borrow_mut().producing = true;
        fake.borrow_mut().acquire_fails = true;
        let mut gaps = Vec::new();
        let mut seen = status(cells);
        for _ in 0..200 {
            assert!(step(task));
            let s = status(cells);
            if s.attempt_ms != seen.attempt_ms {
                gaps.push(s.attempt_ms - seen.failure_ms);
            }
            seen = s;
            if s.state == State::Failed {
                break;
            }
        }
        assert_eq!(seen.state, State::Failed);
        assert_eq!(seen.health.attempts, 4);
        assert_eq!(gaps, [100, 300, 1000, 3000]);
    }

    #[test]
    fn exactly_four_failed_attempts_end_failed() {
        let (cells, mut task, fake) = started();
        failed_after_four(cells, &mut task, &fake);
        let calls = status(cells).calls;
        cells.request_check();
        assert!(step(&mut task));
        let s = status(cells);
        assert_eq!(s.state, State::Failed);
        assert_eq!(s.calls, calls);
    }

    #[test]
    fn restart_from_failed_returns_to_ok_and_publishes_its_number() {
        let (cells, mut task, fake) = started();
        failed_after_four(cells, &mut task, &fake);
        fake.borrow_mut().acquire_fails = false;
        cells.request_restart(7);
        for _ in 0..8 {
            assert!(step(&mut task));
            if status(cells).state == State::Ok {
                break;
            }
        }
        let s = status(cells);
        assert_eq!(s.state, State::Ok);
        assert_eq!(s.restart_taken, 7);
        assert_eq!(s.restart_outcome, 7 << 1 | 1);
    }

    #[test]
    fn a_boot_calls_start_and_an_operator_restart_calls_restart_for_its_first_attempt() {
        let (cells, mut task, fake) = setup();
        assert!(step(&mut task));
        assert_eq!(status(cells).state, State::Ok);
        assert_eq!((fake.borrow().starts, fake.borrow().restarts), (1, 0));
        failed_after_four(cells, &mut task, &fake);
        fake.borrow_mut().acquire_fails = false;
        let (starts, restarts) = (fake.borrow().starts, fake.borrow().restarts);
        cells.request_restart(1);
        for _ in 0..8 {
            assert!(step(&mut task));
            if status(cells).state == State::Ok {
                break;
            }
        }
        assert_eq!(status(cells).state, State::Ok);
        assert_eq!(fake.borrow().restarts, restarts + 1);
        assert_eq!(fake.borrow().starts, starts);
    }

    #[test]
    fn a_failed_operator_restart_goes_on_to_the_start_retries() {
        let (cells, mut task, fake) = started();
        failed_after_four(cells, &mut task, &fake);
        fake.borrow_mut().acquire_fails = false;
        fake.borrow_mut().restart_ok = false;
        let (starts, restarts) = (fake.borrow().starts, fake.borrow().restarts);
        cells.request_restart(1);
        for _ in 0..40 {
            assert!(step(&mut task));
            if status(cells).state == State::Ok {
                break;
            }
        }
        assert_eq!(status(cells).state, State::Ok);
        assert_eq!(fake.borrow().restarts, restarts + 1);
        assert_eq!(fake.borrow().starts, starts + 1);
    }

    use fw_core::selftest::axes;

    fn ends_failed_with_the_device_ok(done: &ImuStatus, number: u32) {
        let outcome = done.self_test.expect("the test's outcome");
        assert_eq!(
            done.restart_outcome,
            number << 1 | 1,
            "the device came back Ok"
        );
        let pass = SelfTestOutcome {
            verdict: Verdict::Pass,
            ..outcome
        };
        assert_eq!(outcome.result(true), pass.result(false));
        assert_ne!(outcome.result(true), pass.result(true));
    }

    fn self_test_run(
        cells: &ImuCells,
        task: &mut Task,
        fake: &Rc<RefCell<Fake>>,
        number: u32,
    ) -> (ImuStatus, ImuStatus) {
        let before = status(cells);
        let restarts = fake.borrow().restarts;
        cells.request_self_test(number);
        let mut done = None;
        for _ in 0..10 {
            assert!(step(task));
            let s = status(cells);
            if s.restart_outcome >> 1 == number {
                done = Some(s);
                break;
            }
        }
        let done = done.expect("the restart after the test published its outcome");
        assert_eq!(fake.borrow().self_tests, 1);
        assert_eq!(
            fake.borrow().restarts,
            restarts + 1,
            "the strong restart path"
        );
        assert_eq!(done.restart_taken, number);
        assert_eq!(done.state, State::Ok);
        assert_eq!(done.self_test.map(|o| o.number), Some(number));
        for _ in 0..20 {
            assert!(step(task));
        }
        let end = status(cells);
        assert_eq!(end.state, State::Ok);
        assert!(end.samples > done.samples, "samples flow again");
        assert_eq!(end.health.errors, before.health.errors);
        assert_eq!(end.health.timeouts, before.health.timeouts);
        (done, end)
    }

    #[test]
    fn a_passing_self_test_restarts_the_device_and_is_accepted() {
        let (cells, mut task, fake) = started();
        let (done, _) = self_test_run(cells, &mut task, &fake, 5);
        let outcome = done.self_test.expect("the test's outcome");
        assert_eq!(outcome.verdict, Verdict::Pass);
        assert_eq!(outcome.took_us, 800_000);
        assert_eq!(done.restart_outcome, 5 << 1 | 1);
        assert_ne!(outcome.result(true), outcome.result(false), "ACCEPTED");
    }

    #[test]
    fn a_failed_self_test_still_restarts_the_device_and_ends_failed_with_its_axes() {
        let (cells, mut task, fake) = started();
        let mask = axes(0, true, false, false) | axes(1, false, true, true);
        fake.borrow_mut().self_test_verdict = Verdict::Fail(mask);
        let (done, _) = self_test_run(cells, &mut task, &fake, 2);
        assert_eq!(done.self_test.map(|o| o.verdict), Some(Verdict::Fail(mask)));
        ends_failed_with_the_device_ok(&done, 2);
    }

    #[test]
    fn a_self_test_error_still_restarts_the_device_and_ends_failed() {
        let (cells, mut task, fake) = started();
        fake.borrow_mut().self_test_verdict = Verdict::Error(ErrorKind::Bus);
        let (done, _) = self_test_run(cells, &mut task, &fake, 9);
        assert_eq!(
            done.self_test.map(|o| o.verdict),
            Some(Verdict::Error(ErrorKind::Bus))
        );
        ends_failed_with_the_device_ok(&done, 9);
    }

    #[test]
    fn a_check_kicked_during_the_self_test_does_not_score() {
        let (cells, mut task, fake) = started();
        fake.borrow_mut().check_during_test = Some(cells);
        cells.request_check();
        let (done, end) = self_test_run(cells, &mut task, &fake, 4);
        assert_eq!(done.self_test.map(|o| o.verdict), Some(Verdict::Pass));
        assert_eq!(end.health.timeouts, 0);
        assert_eq!(end.health.errors, 0);
        assert_eq!(
            fake.borrow().status_calls,
            0,
            "no status read: nothing was late"
        );
        assert!(
            end.checks >= 1,
            "the stale CHECK was taken after the restart"
        );
    }

    #[test]
    fn a_check_reads_the_status_only_when_the_last_sample_and_the_last_read_are_older_than_t() {
        let late = |period_us: u32, steps: &[(u64, bool)]| {
            let (cells, mut task, fake) = setup_with(period_us, FakeDelay, |_| ());
            assert!(step(&mut task));
            for _ in 0..5 {
                assert!(step(&mut task));
            }
            for &(late_us, reads) in steps {
                let before = fake.borrow().status_calls;
                late_check(cells, &mut task, &fake, late_us);
                assert_eq!(
                    fake.borrow().status_calls,
                    before + u32::from(reads),
                    "period {period_us} us, {late_us} us more"
                );
            }
        };
        late(1_000, &[(10_000, false), (1, true), (9_999, false), (2, true)]);
        late(5_000, &[(11_000, false), (4_000, false), (1, true)]);
    }

    #[test]
    fn a_gap_over_one_and_a_half_periods_is_a_long_gap_and_counts_after_verify_only_with_a_verify_step_in_it() {
        let (cells, mut task, fake) = started();
        while status(cells).verifies == 0 {
            assert!(step(&mut task));
        }
        let s = status(cells);
        assert_eq!((s.long_gaps, s.long_gaps_after_verify), (0, 0));
        assert_eq!((s.verify_min_us, s.verify_max_us), (0, 0));
        fake.borrow_mut().slow_step = true;
        for _ in 0..40 {
            assert!(step(&mut task));
        }
        let slow = status(cells);
        let verifies = slow.verifies - s.verifies;
        assert!(verifies >= 3, "{verifies}");
        assert_eq!(slow.long_gaps, verifies);
        assert_eq!(slow.long_gaps_after_verify, verifies);
        assert_eq!((slow.verify_min_us, slow.verify_max_us), (0, 1600));
        fake.borrow_mut().slow_step = false;
        fake.borrow_mut().pending = Pending::Data;
        late_check(cells, &mut task, &fake, 15_000);
        let missed = status(cells);
        assert_eq!(missed.missed_edges, 1);
        assert_eq!(missed.long_gaps, slow.long_gaps + 1);
        assert_eq!(missed.long_gaps_after_verify, slow.long_gaps_after_verify);
    }

    #[test]
    fn a_power_on_reset_reported_by_the_status_read_enters_recovering() {
        let (cells, mut task, fake) = started();
        fake.borrow_mut().pending = Pending::PowerOnReset;
        late_check(cells, &mut task, &fake, 15_000);
        let s = status(cells);
        assert_eq!(s.state, State::Recovering);
        assert_eq!(s.health.last_error, ErrorKind::Por);
        assert_eq!(s.health.errors, 0);
    }

    #[test]
    fn a_restart_that_ends_failed_publishes_its_number_with_bit_zero_clear() {
        let (cells, mut task, fake) = started();
        failed_after_four(cells, &mut task, &fake);
        assert_eq!(status(cells).restart_outcome, 0);
        cells.request_restart(3);
        let mut done = None;
        for _ in 0..400 {
            assert!(step(&mut task));
            let s = status(cells);
            if s.restart_outcome >> 1 == 3 {
                done = Some(s);
                break;
            }
        }
        let done = done.expect("the restart published its outcome");
        assert_eq!(done.restart_outcome, 3 << 1);
        assert!(matches!(done.state, State::Failed | State::Absent), "{:?}", done.state);
    }

    #[test]
    fn a_second_task_on_the_same_cells_is_refused_and_the_sink_gets_each_good_sample_once_after_it_is_published() {
        struct Tap {
            cells: &'static ImuCells,
            seen: Rc<RefCell<Vec<u32>>>,
        }
        impl SampleSink for Tap {
            type Stepped = ();
            fn sample(&mut self, sample: &ImuSample, _: Stamp) {
                let published = self.cells.read().and_then(|s| s.latest);
                assert_eq!(published, Some(*sample));
                self.seen.borrow_mut().push(sample.seq);
            }
        }
        let seen = Rc::new(RefCell::new(Vec::new()));
        let (cells, mut task, fake) = setup_with(P_US as u32, FakeDelay, |cells| Tap {
            cells,
            seen: seen.clone(),
        });
        for _ in 0..300 {
            assert!(step(&mut task));
        }
        let samples = status(cells).samples;
        assert!(samples > 100);
        assert_eq!(*seen.borrow(), (0..samples).collect::<Vec<u32>>());
        let second = ImuTask::new(
            cells,
            FakeAdapter(fake.clone()),
            FakeDelay,
            now,
            P_US as u32,
            Limits::DESIGN,
            (),
        );
        assert!(second.is_none());
    }

    #[test]
    fn the_edge_is_taken_first_and_leaves_the_kick_bits_for_the_next_wait() {
        let kick = Kick::new();
        let mut cx = Context::from_waker(Waker::noop());
        kick.kick(REQ_CHECK | REQ_RESTART);
        let mut both = pin!(edge_or_kick(core::future::ready(Mark::Edge { t_us: 7 }), &kick));
        assert!(matches!(both.as_mut().poll(&mut cx), Poll::Ready(Woken::Edge(Mark::Edge { t_us: 7 }))));
        assert_eq!(kick.take(), REQ_CHECK | REQ_RESTART);
        kick.kick(REQ_RESTART);
        let mut only_kick = pin!(edge_or_kick(core::future::pending::<Mark>(), &kick));
        match only_kick.as_mut().poll(&mut cx) {
            Poll::Ready(Woken::Kick(bits)) => assert_eq!(bits, REQ_RESTART),
            _ => panic!("the kick did not wake"),
        }
    }

    #[test]
    fn a_back_off_is_waited_in_slices_of_at_most_slice_ms_and_progress_moves_with_each() {
        let (cells, mut task, fake) = started();
        missed_three(cells, &mut task, &fake);
        fake.borrow_mut().producing = true;
        fake.borrow_mut().acquire_fails = true;
        SLICES.with(|s| s.set((0, 0)));
        let mut waited = 0;
        while status(cells).state != State::Failed {
            let (slices, progress) = (SLICES.with(Cell::get).0, status(cells).progress);
            assert!(step(&mut task));
            let moved = status(cells).progress - progress;
            let slices = SLICES.with(Cell::get).0 - slices;
            assert!(moved >= slices, "{moved} progress for {slices} slices");
            waited += slices;
        }
        assert_eq!(u64::from(SLICES.with(Cell::get).1), SLICE_MS);
        assert!(waited > 4, "{waited}");
    }

    #[test]
    fn a_restart_request_ends_a_back_off_wait_after_the_slice_it_arrived_in() {
        let (cells, mut task, fake) = started();
        missed_three(cells, &mut task, &fake);
        fake.borrow_mut().producing = true;
        fake.borrow_mut().acquire_fails = true;
        let first = status(cells).attempt_ms;
        while status(cells).attempt_ms == first {
            assert!(step(&mut task));
        }
        assert!(step(&mut task));
        SLICES.with(|s| s.set((0, 0)));
        RESTART_AFTER_SLICE.set(Some(cells));
        assert!(step(&mut task));
        assert_eq!(SLICES.with(Cell::get).0, 1);
        assert_eq!(status(cells).restart_taken, 0);
        assert!(step(&mut task));
        assert_eq!(status(cells).restart_taken, 9);
    }

    #[test]
    fn stamp_time_takes_an_edge_at_most_one_period_old_after_the_last_sample_and_else_the_wake_time() {
        let edge = |d: i32| Stamp { source: StampSource::Edge, edge_minus_wake_us: d };
        let rejected = |d: i32| Stamp { source: StampSource::Rejected, edge_minus_wake_us: d };
        let at = |t_us: u64| Mark::Edge { t_us };
        assert_eq!(stamp_time(Mark::Level, 5_000, Some(3_000), 1_250), (5_000, Stamp::default()));
        assert_eq!(stamp_time(at(4_990), 5_000, Some(3_750), 1_250), (4_990, edge(-10)));
        assert_eq!(stamp_time(at(5_000), 5_000, None, 1_250), (5_000, edge(0)));
        assert_eq!(stamp_time(at(3_750), 5_000, None, 1_250), (3_750, edge(-1_250)));
        assert_eq!(stamp_time(at(3_749), 5_000, None, 1_250), (5_000, rejected(-1_251)));
        assert_eq!(stamp_time(at(5_001), 5_000, None, 1_250), (5_000, rejected(1)));
        assert_eq!(stamp_time(at(4_000), 5_000, Some(4_000), 1_250), (5_000, rejected(-1_000)));
        assert_eq!(stamp_time(at(0), u64::MAX, None, u64::MAX), (0, edge(i32::MIN)));
        assert_eq!(stamp_time(at(u64::MAX), 0, None, 1_250), (0, rejected(i32::MAX)));
    }

    #[test]
    fn stamp_time_never_takes_a_stamp_marked_across_a_flash_blackout_even_a_valid_one() {
        let blackout = |d: i32| Stamp { source: StampSource::Blackout, edge_minus_wake_us: d };
        let across = |t_us: u64| Mark::Blackout { t_us };
        assert_eq!(stamp_time(across(4_990), 5_000, Some(3_750), 1_250), (5_000, blackout(-10)));
        assert_eq!(stamp_time(across(3_000), 5_000, None, 1_250), (5_000, blackout(-2_000)));
        assert_eq!(stamp_time(across(5_001), 5_000, None, 1_250), (5_000, blackout(1)));
    }

    struct Stamps(Rc<RefCell<Vec<(u64, Stamp)>>>);

    impl SampleSink for Stamps {
        type Stepped = ();
        fn sample(&mut self, sample: &ImuSample, stamp: Stamp) {
            self.0.borrow_mut().push((sample.t_us, stamp));
        }
    }

    #[test]
    fn edge_stamps_time_the_samples_and_a_lost_edge_falls_back_to_the_wake_time_without_a_gap_or_a_stall() {
        let seen = Rc::new(RefCell::new(Vec::new()));
        let (cells, mut task, fake) = setup_with(P_US as u32, FakeDelay, |_| Stamps(seen.clone()));
        fake.borrow_mut().edge_lead_us = Some(15);
        for _ in 0..40 {
            assert!(step(&mut task));
        }
        let s = status(cells);
        assert_eq!(s.state, State::Ok);
        assert!(s.samples >= 20);
        assert_eq!((s.stamp_edges, s.stamp_fallbacks, s.stamp_rejects), (s.samples, 0, 0));
        assert_eq!(s.stamp, Stamp { source: StampSource::Edge, edge_minus_wake_us: -15 });
        let edges = seen.borrow().len();
        assert!(seen.borrow().iter().all(|(_, st)| st.source == StampSource::Edge && st.edge_minus_wake_us == -15));
        fake.borrow_mut().edge_lost = true;
        let before = status(cells).samples;
        while status(cells).samples == before {
            assert!(step(&mut task));
        }
        let s = status(cells);
        assert_eq!((s.stamp_fallbacks, s.stamp_rejects, s.long_gaps), (1, 0, 0));
        assert_eq!(s.stamp, Stamp::default());
        let (t_wake, st) = seen.borrow()[edges];
        assert_eq!(st, Stamp::default());
        let (t_before, _) = seen.borrow()[edges - 1];
        assert_eq!(t_wake - t_before, P_US + 15);
        for _ in 0..20 {
            assert!(step(&mut task));
        }
        let s = status(cells);
        assert_eq!((s.stamp_fallbacks, s.long_gaps), (1, 0));
        assert_eq!(s.stamp.source, StampSource::Edge);
        assert!(seen.borrow().windows(2).all(|w| w[1].0 > w[0].0));
    }

    #[test]
    fn a_late_read_rejects_a_stamp_older_than_one_period_and_counts_it_as_a_fallback() {
        let (cells, mut task, fake) = started();
        fake.borrow_mut().edge_lead_us = Some(P_US + 1);
        let before = status(cells);
        while status(cells).samples == before.samples {
            assert!(step(&mut task));
        }
        let s = status(cells);
        assert_eq!(s.stamp_fallbacks - before.stamp_fallbacks, 1);
        assert_eq!(s.stamp_rejects, 1);
        assert_eq!(s.stamp, Stamp { source: StampSource::Rejected, edge_minus_wake_us: -(P_US as i32) - 1 });
        assert_eq!(s.last_sample_us, Some(now()));
    }

    #[test]
    fn a_stamp_marked_across_a_flash_blackout_falls_back_to_the_wake_time_and_is_counted() {
        let seen = Rc::new(RefCell::new(Vec::new()));
        let (cells, mut task, fake) = setup_with(P_US as u32, FakeDelay, |_| Stamps(seen.clone()));
        fake.borrow_mut().edge_lead_us = Some(20);
        for _ in 0..30 {
            assert!(step(&mut task));
        }
        let before = status(cells);
        assert_eq!((before.stamp_fallbacks, before.stamp_blackouts), (0, 0));
        let edges = seen.borrow().len();
        fake.borrow_mut().edge_blackout = true;
        while status(cells).samples == before.samples {
            assert!(step(&mut task));
        }
        let s = status(cells);
        assert_eq!((s.stamp_fallbacks, s.stamp_rejects, s.stamp_blackouts, s.long_gaps), (1, 0, 1, 0));
        assert_eq!(s.stamp, Stamp { source: StampSource::Blackout, edge_minus_wake_us: -20 });
        let (t_wake, st) = seen.borrow()[edges];
        assert_eq!(st.source, StampSource::Blackout);
        assert_eq!(s.last_sample_us, Some(t_wake));
        assert_eq!(t_wake - seen.borrow()[edges - 1].0, P_US + 20);
        for _ in 0..10 {
            assert!(step(&mut task));
        }
        let s = status(cells);
        assert_eq!((s.stamp_fallbacks, s.stamp_blackouts), (1, 1));
        assert_eq!(s.stamp.source, StampSource::Edge);
    }

    struct Phases {
        yields: Rc<Cell<bool>>,
        published: Rc<Cell<bool>>,
        events: Rc<RefCell<Vec<&'static str>>>,
    }

    impl SampleSink for Phases {
        type Stepped = u32;
        fn sample(&mut self, sample: &ImuSample, _: Stamp) -> u32 {
            self.published.set(true);
            self.events.borrow_mut().push("step");
            sample.seq
        }
        fn yields_before_log(&self) -> bool {
            self.yields.get()
        }
        fn log(&mut self, sample: &ImuSample, _: Stamp, stepped: u32) {
            assert_eq!(stepped, sample.seq);
            self.events.borrow_mut().push("log");
        }
    }

    struct Queued {
        queue: std::sync::Arc<std::sync::Mutex<Vec<usize>>>,
        id: usize,
    }

    impl std::task::Wake for Queued {
        fn wake(self: std::sync::Arc<Self>) {
            let mut queue = self.queue.lock().unwrap();
            if !queue.contains(&self.id) {
                queue.push(self.id);
            }
        }
    }

    fn one_sample_on_a_model_executor(yields: bool, esc_polled_first: bool, lifo: bool) -> (Vec<&'static str>, u32) {
        let flags = (Rc::new(Cell::new(false)), Rc::new(Cell::new(false)), Rc::new(RefCell::new(Vec::new())));
        let (yields_flag, published, events) = flags.clone();
        let (cells, mut task, fake) = setup_with(P_US as u32, FakeDelay, |_| Phases {
            yields: flags.0,
            published: flags.1,
            events: flags.2,
        });
        fake.borrow_mut().every = u32::MAX;
        for _ in 0..6 {
            assert!(step(&mut task));
        }
        assert_eq!(status(cells).state, State::Ok);
        events.borrow_mut().clear();
        published.set(false);
        yields_flag.set(yields);
        let queue = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
        let wakers = [0, 1].map(|id| Waker::from(std::sync::Arc::new(Queued { queue: queue.clone(), id })));
        let mut imu = pin!(task.once());
        let esc_events = events.clone();
        let mut esc = pin!(poll_fn(move |cx| {
            if published.get() {
                esc_events.borrow_mut().push("exchange");
                Poll::Ready(())
            } else {
                cx.waker().wake_by_ref();
                Poll::Pending
            }
        }));
        let first_pass = if esc_polled_first { [1, 0] } else { [0, 1] };
        *queue.lock().unwrap() = if lifo { first_pass.into_iter().rev().collect() } else { first_pass.to_vec() };
        let (mut done, mut imu_polls) = ([false; 2], 0);
        for _ in 0..8 {
            let taken = core::mem::take(&mut *queue.lock().unwrap());
            let order: Vec<usize> = if lifo { taken.into_iter().rev().collect() } else { taken };
            for id in order {
                let mut cx = Context::from_waker(&wakers[id]);
                done[id] |= if id == 0 {
                    imu_polls += 1;
                    imu.as_mut().poll(&mut cx).is_ready()
                } else {
                    esc.as_mut().poll(&mut cx).is_ready()
                };
            }
        }
        assert_eq!(done, [true; 2]);
        let events = events.borrow().clone();
        (events, imu_polls)
    }

    #[test]
    fn with_the_yields_a_task_waiting_for_the_publish_runs_between_step_and_log_whatever_the_run_queue_order() {
        for (esc_polled_first, lifo) in [(false, false), (false, true), (true, false), (true, true)] {
            let (events, imu_polls) = one_sample_on_a_model_executor(true, esc_polled_first, lifo);
            assert_eq!(events, ["step", "exchange", "log"], "esc first {esc_polled_first}, lifo {lifo}");
            assert_eq!(imu_polls, LOG_YIELDS + 1);
        }
        assert_eq!(LOG_YIELDS, 2);
    }

    #[test]
    fn without_the_yields_the_log_runs_in_the_poll_of_the_step_before_any_other_task() {
        for (esc_polled_first, lifo) in [(false, false), (false, true), (true, false), (true, true)] {
            let (events, imu_polls) = one_sample_on_a_model_executor(false, esc_polled_first, lifo);
            assert_eq!(events, ["step", "log", "exchange"], "esc first {esc_polled_first}, lifo {lifo}");
            assert_eq!(imu_polls, 1);
        }
    }
}
