use core::future::poll_fn;
use core::sync::atomic::{AtomicU32, Ordering};
use core::task::Poll;
use embassy_rp::peripherals::{DMA_CH5, PIN_36, PIN_37, PIN_38, PIN_39, PIO2};
#[cfg(any(not(feature = "hil"), feature = "hil-motor-negative"))]
use embassy_rp::pio::{self, Pio};
use embassy_rp::Peri;
#[cfg(any(not(feature = "hil"), feature = "hil-motor-negative"))]
use embassy_rp::{bind_interrupts, dma};
use embassy_time::Instant;
use embedded_hal_async::delay::DelayNs;
use fw_core::health::ErrorKind;
use fw_core::sys_status::DeviceRow;
use fw_core::xcore::{Seqlock, TripleBuffer, TripleReader};
use fw_flight::esc::{
    Esc, EscStatus, SyncWake, TestCause, TestCmd, next_deadline, stale_spin, sync_deadline, sync_note,
    sync_wake, sync_window,
};
use mavlink_device::ParamValue;
use mavlink_device::dialect::{ESC_INFO_DATA, ESC_STATUS_DATA, MavSeverity};
use mavlink_device::marv::{MARV_DEVICE_STATUS_DATA, MarvDevice};

use crate::imu1::SpinDelay;

#[cfg(any(not(feature = "hil"), feature = "hil-motor-negative"))]
bind_interrupts!(pub struct Irqs {
    PIO2_IRQ_0 => pio::InterruptHandler<PIO2>;
});

pub static ESC: Seqlock<EscStatus> = Seqlock::new(EscStatus::INITIAL);

static SPACING_WINDOW_US: AtomicU32 = AtomicU32::new(0);

static SYNC_WINDOW: AtomicU32 = AtomicU32::new(0);

static TEST: TripleBuffer<TestCmd> = TripleBuffer::new(TestCmd::INITIAL);

pub fn test_reader() -> TripleReader<'static, TestCmd> {
    match TEST.take_reader() {
        Some(reader) => reader,
        None => defmt::panic!("[FAIL] motor-test reader taken twice"),
    }
}

pub fn test_writer() -> fw_core::xcore::TripleWriter<'static, TestCmd> {
    match TEST.take_writer() {
        Some(writer) => writer,
        None => defmt::panic!("[FAIL] motor-test writer taken twice"),
    }
}

const READ_ATTEMPTS: u32 = 64;

const DEFAULT_POLES: i32 = fw_flight::step::NOTCH_POLES_DEFAULT;

const _: () = assert!(
    fw_core::admission::LEVELS_COUNT_PER_PCT * 100.0 == dshot::Throttle::MAX_LEVEL as f32
        && fw_core::esc::TEST_CAP >= dshot::Throttle::MIN_LEVEL
        && fw_core::esc::TEST_CAP <= dshot::Throttle::MAX_LEVEL
);

#[cfg_attr(
    all(feature = "hil", not(feature = "hil-motor-negative")),
    expect(dead_code, reason = "in HIL the Wire owns the ESC parts so that nothing else can drive the motor lines, and never touches them")
)]
pub struct Parts {
    pub pio: Peri<'static, PIO2>,
    pub pin36: Peri<'static, PIN_36>,
    pub pin37: Peri<'static, PIN_37>,
    pub pin38: Peri<'static, PIN_38>,
    pub pin39: Peri<'static, PIN_39>,
    pub dma: Peri<'static, DMA_CH5>,
    pub clk_sys_hz: u32,
    pub sync: bool,
}

#[cfg(any(not(feature = "hil"), feature = "hil-motor-negative"))]
pub type Driver = dshot::PioDshot<'static, PIO2>;
#[cfg(all(feature = "hil", not(feature = "hil-motor-negative")))]
pub type Driver = crate::hil::Wire;

#[cfg(any(not(feature = "hil"), feature = "hil-motor-negative"))]
pub fn driver(p: Parts) -> Option<Driver> {
    let Pio {
        mut common, sm0, ..
    } = Pio::new(p.pio, Irqs);
    let pins = [
        common.make_pio_pin(p.pin36),
        common.make_pio_pin(p.pin37),
        common.make_pio_pin(p.pin38),
        common.make_pio_pin(p.pin39),
    ];
    let dma = dma::Channel::new(p.dma, crate::DmaIrqs);
    let parts = dshot::Parts {
        common,
        sm0,
        pins,
        dma,
    };
    dshot::PioDshot::new(parts, dshot::Rate::Dshot300, p.clk_sys_hz).ok()
}

#[embassy_executor::task]
pub async fn task(mut drv: Driver, mut test: TripleReader<'static, TestCmd>, sync: bool) -> ! {
    let Some(mut cell) = ESC.take_writer() else {
        match core::future::pending::<core::convert::Infallible>().await {}
    };
    let mut esc = Esc::new();
    esc.start_begin();
    cell.write(*esc.status());
    drv.start(&mut SpinDelay).await;
    esc.start_end(crate::now_us());
    cell.write(*esc.status());
    let mut deadline = crate::now_us();
    let mut seen = crate::flight::OUT.try_read(1).map_or(0, |o| o.published_us);
    let mut wake = SyncWake::Fallback;
    loop {
        let t0 = crate::now_us();
        if sync {
            let delay_us = (wake == SyncWake::Step).then(|| (t0 as u32).wrapping_sub(seen));
            SYNC_WINDOW.update(Ordering::Relaxed, Ordering::Relaxed, |w| sync_note(w, delay_us));
        }
        #[cfg(feature = "panic-flight")]
        if crate::watchdog::PANIC_FLIGHT_GO.load(Ordering::Relaxed) {
            defmt::panic!("panic-flight: the ESC task on the flight core panics on purpose");
        }
        let (cmd, _) = test.read();
        let flight = match crate::flight::OUT.try_read(1) {
            Some(o) => (o.t_us, o.motors, o.edge),
            None => {
                esc.flight_read_failed();
                (0, fw_flight::gate::MotorCommand::STOP, false)
            }
        };
        if stale_spin(flight.0, flight.1, t0) {
            crate::settings::HANDSHAKE.disarm();
        }
        let frames = esc.frames(t0, cmd, (flight.0, flight.1));
        esc.carry(t0, flight.0, flight.2);
        let x = drv.exchange(frames).await;
        let t1 = crate::now_us();
        if esc.status().exchanges > 0 {
            let spacing_us =
                u32::try_from(t0.saturating_sub(esc.status().last_exchange_us)).unwrap_or(u32::MAX);
            if spacing_us > SPACING_WINDOW_US.load(Ordering::Relaxed) {
                SPACING_WINDOW_US.store(spacing_us, Ordering::Relaxed);
            }
        }
        esc.record(
            t0,
            u32::try_from(t1.saturating_sub(t0)).unwrap_or(u32::MAX),
            &x.captures,
        );
        cell.write(*esc.status());
        if sync {
            deadline = sync_deadline(deadline, wake, t0, t1);
            (wake, seen) = poll_fn(|cx| {
                let published = crate::flight::OUT.try_read(1).map_or(seen, |o| o.published_us);
                match sync_wake(seen, published, deadline, crate::now_us()) {
                    Some(w) => Poll::Ready((w, published)),
                    None => {
                        cx.waker().wake_by_ref();
                        Poll::Pending
                    }
                }
            })
            .await;
            continue;
        }
        deadline = next_deadline(deadline, t1);
        let wait = deadline.saturating_sub(crate::now_us());
        SpinDelay
            .delay_us(u32::try_from(wait).unwrap_or(u32::MAX))
            .await;
    }
}

static ENDED_SEQ: AtomicU32 = AtomicU32::new(0);

#[inline(never)]
fn snapshot() -> EscStatus {
    ESC.try_read(READ_ATTEMPTS).unwrap_or(EscStatus::INITIAL)
}

#[cfg(feature = "panic-flight")]
pub fn test_spin_first_us() -> Option<u64> {
    snapshot().test_spin.map(|s| s.first_us)
}

pub fn flight_spin() -> bool {
    snapshot().flight_spin
}

pub fn led_inputs() -> (fw_core::health::State, bool) {
    let s = snapshot();
    (
        fw_core::esc::verdict(&s, crate::now_us()).state,
        s.flight_spin,
    )
}

pub fn report() {
    let Some(e) = snapshot().test_ended else {
        return;
    };
    if ENDED_SEQ.swap(e.seq, Ordering::Relaxed) == e.seq {
        return;
    }
    let motor = fw_core::esc::line_of_element(usize::from(e.line)).map_or(0, |m| m as u8 + 1);
    let cause = match e.cause {
        TestCause::Expiry => "expiry",
        TestCause::Limit => "3 s limit",
        TestCause::Stop => "stop",
        TestCause::Replaced => "replaced",
        TestCause::Cap => "cap",
    };
    match e.first_us {
        Some(first) => defmt::info!(
            "[INFO] motor test M{=u8}: level {=u16}, ended by {=str} after {=u64} ms",
            motor,
            e.level,
            cause,
            e.at_us.saturating_sub(first) / 1000
        ),
        None => defmt::info!(
            "[INFO] motor test M{=u8}: level {=u16}, ended by {=str}, never started",
            motor,
            e.level,
            cause
        ),
    }
    if e.cause == TestCause::Cap {
        crate::text(
            MavSeverity::MAV_SEVERITY_WARNING,
            "motor test: ended by the cap guard",
        );
    }
}

fn poles() -> i32 {
    crate::store::with(|p| match p.get_named(fw_settings::esc::POLES) {
        Some(ParamValue::I32(v)) => Some(v),
        _ => None,
    })
    .flatten()
    .unwrap_or(DEFAULT_POLES)
}

pub fn esc_status(now_us: u64) -> Option<ESC_STATUS_DATA> {
    fw_core::esc::esc_status(&snapshot(), now_us, poles())
}

pub fn esc_info(now_us: u64) -> Option<ESC_INFO_DATA> {
    fw_core::esc::esc_info(&snapshot(), now_us)
}

pub fn row() -> DeviceRow {
    let now_us = crate::now_us();
    let s = snapshot();
    let v = fw_core::esc::verdict(&s, now_us);
    DeviceRow {
        device: MarvDevice::MARV_DEVICE_ESC,
        present: s.lines.iter().any(|l| l.last_good_us.is_some()),
        state: v.state,
        stuck: v.last_error == ErrorKind::Stuck,
        locked: false,
    }
}

#[inline(never)]
pub fn message(now_us: u64) -> MARV_DEVICE_STATUS_DATA {
    fw_core::esc::device_status(&snapshot(), now_us)
}

pub fn stat(now: Instant) {
    let now_us = now.as_micros();
    let s = snapshot();
    let spacing_window_us = SPACING_WINDOW_US.swap(0, Ordering::Relaxed);
    let (sync_window_us, sync_fallbacks) = sync_window(SYNC_WINDOW.swap(0, Ordering::Relaxed));
    let v = fw_core::esc::verdict(&s, now_us);
    let m = |e: usize| {
        let l = fw_core::esc::line_of_element(e)
            .and_then(|i| s.lines.get(i))
            .copied()
            .unwrap_or(fw_core::esc::EscLine::INITIAL);
        let raw = |x: Option<(u32, u64)>| x.map_or(-1, |(v, _)| i64::from(v));
        (
            l.good,
            l.non_replies,
            l.dropouts,
            l.edt_bursts,
            raw(l.voltage_mv),
            raw(l.temperature_c.map(|(c, t)| (u32::from(c), t))),
            raw(l.current_ma),
        )
    };
    let (m1, m2, m3, m4) = (m(0), m(1), m(2), m(3));
    defmt::info!(
        "[STAT] ESC: state {=str} error {=str}, {=u32} exchanges, {=u32} starts, longest spacing {=u32} us (last 10 s window {=u32} us), longest exchange {=u32} us, shortest exchange {=u32} us; good/bad/dropouts/EDT bursts, V mV, T degC, I mA: M1 {=u32}/{=u32}/{=u32}/{=u32}, {=i64}, {=i64}, {=i64}; M2 {=u32}/{=u32}/{=u32}/{=u32}, {=i64}, {=i64}, {=i64}; M3 {=u32}/{=u32}/{=u32}/{=u32}, {=i64}, {=i64}, {=i64}; M4 {=u32}/{=u32}/{=u32}/{=u32}, {=i64}, {=i64}, {=i64}; throttle frames {=u32}; step to exchange longest {=u32} us, {=u32} fallback exchanges (last 10 s window)",
        crate::device::state_name(v.state),
        crate::device::error_name(v.last_error),
        s.exchanges,
        s.starts,
        s.max_spacing_us,
        spacing_window_us,
        s.max_exchange_us,
        if s.min_exchange_us == u32::MAX {
            0
        } else {
            s.min_exchange_us
        },
        m1.0,
        m1.1,
        m1.2,
        m1.3,
        m1.4,
        m1.5,
        m1.6,
        m2.0,
        m2.1,
        m2.2,
        m2.3,
        m2.4,
        m2.5,
        m2.6,
        m3.0,
        m3.1,
        m3.2,
        m3.3,
        m3.4,
        m3.5,
        m3.6,
        m4.0,
        m4.1,
        m4.2,
        m4.3,
        m4.4,
        m4.5,
        m4.6,
        s.throttle_frames,
        sync_window_us,
        sync_fallbacks
    );
}
