use core::cell::{Cell, RefCell};
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use embassy_futures::yield_now;
use embassy_rp::Peri;
use embassy_rp::gpio::{Input, Pull};
use embassy_rp::bind_interrupts;
use embassy_rp::peripherals::{PIN_5, PIN_24, PIN_25, UART1};
use embassy_rp::uart::{self, BufferedInterruptHandler, BufferedUart};
use embassy_sync::blocking_mutex::raw::ThreadModeRawMutex;
use embassy_sync::blocking_mutex::{CriticalSectionMutex, Mutex};
use embassy_time::{Delay, Duration, Instant, Timer};
use embedded_io_async::{ErrorType, Read, Write};
use fw_core::dflog::Clk;
use fw_core::gnss_release::{ReleaseStats, Stamper, Timed};
use fw_core::gps_clock::{ClockState, GpsClock, Pvt as ClockPvt};
use fw_core::health::{ErrorKind, Limits};
use fw_core::sample::{GnssReading, horizontal_std_mm};
use fw_core::ubx_tap::{Event, Tap, TimTp};
use fw_core::xcore::TripleWriter;
use fw_flight::tuning::Tuning;
use fw_settings::gnss::{CONFIGURE_RETRY_MS, Pps, PpsPair, Retry, RetryReport};
use mavlink_device::dialect::{GPS_RAW_INT_DATA, GpsFixType, MavSeverity};
use sam_m10q::ubx::CFG_VALSET;
use sam_m10q::{Pvt, Receiver, SetBaud};
use static_cell::StaticCell;

use crate::device::{
    AdapterCounters, DeviceAdapter, GNSS, Pending, Reading, Sample, StartFailure, VerifyError,
    run_device,
};

bind_interrupts!(struct Irqs {
    UART1_IRQ => BufferedInterruptHandler<UART1>;
});

pub const PERIOD_US: u32 = 1_000_000;
pub const DEADLINE_US: u32 = 2_500_000;
const RX_BUFFER: usize = 4096;
const TX_BUFFER: usize = 64;
const RETRY_POLL: Duration = Duration::from_millis(100);
const BUSY_POLL: Duration = Duration::from_micros(200);

static OVERRUN: AtomicU32 = AtomicU32::new(0);
static FRAMING: AtomicU32 = AtomicU32::new(0);
static BREAK: AtomicU32 = AtomicU32::new(0);
static PARITY: AtomicU32 = AtomicU32::new(0);

fn count(counter: &AtomicU32) {
    let _ = counter.update(Ordering::Relaxed, Ordering::Relaxed, |n| n.saturating_add(1));
}

struct GnssUart(BufferedUart, Option<Tap>);

impl GnssUart {
    async fn send_timing(&mut self) -> Result<(), uart::Error> {
        let now_us = Instant::now().as_micros();
        TIMING.lock(|cell| {
            let mut t = cell.get();
            t.due = false;
            t.sent_us = Some(now_us);
            t.sends = t.sends.wrapping_add(1);
            cell.set(t);
        });
        self.0.write_all(&fw_settings::gnss::TIMING_FRAME).await?;
        Write::flush(self).await
    }

    fn tap(&mut self, bytes: &[u8]) {
        let Some(tap) = &mut self.1 else {
            return;
        };
        for &byte in bytes {
            if let Some(event) = tap.push(byte) {
                on_event(event);
            }
        }
        let bad = tap.bad_checksum();
        TIMING.lock(|cell| {
            let mut t = cell.get();
            t.bad_checksum = bad;
            cell.set(t);
        });
    }
}

impl ErrorType for GnssUart {
    type Error = uart::Error;
}

impl Read for GnssUart {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, Self::Error> {
        if self.1.is_some() && TIMING.lock(|cell| cell.get().due) {
            self.send_timing().await?;
        }
        loop {
            match self.0.read(buf).await {
                Ok(n) => {
                    self.tap(buf.get(..n).unwrap_or_default());
                    return Ok(n);
                }
                Err(uart::Error::Overrun) => count(&OVERRUN),
                Err(uart::Error::Framing) => count(&FRAMING),
                Err(uart::Error::Break) => count(&BREAK),
                Err(uart::Error::Parity) => count(&PARITY),
                Err(_) => {}
            }
            yield_now().await;
        }
    }
}

impl Write for GnssUart {
    async fn write(&mut self, buf: &[u8]) -> Result<usize, Self::Error> {
        self.0.write(buf).await
    }

    async fn flush(&mut self) -> Result<(), Self::Error> {
        self.0.flush().await?;
        while self.0.busy() {
            Timer::after(BUSY_POLL).await;
        }
        Ok(())
    }
}

impl SetBaud for GnssUart {
    fn set_baud(&mut self, baud: u32) {
        self.0.set_baudrate(baud);
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum ConfigureError {
    Stored,
    Invalid,
    NoReceiver,
    BaudSwitch,
    NoAck,
    Rejected,
    Uart,
    Closed,
}

impl ConfigureError {
    fn reason(self) -> &'static str {
        match self {
            Self::Stored => "stored value refused",
            Self::Invalid => "configuration invalid",
            Self::NoReceiver => "no receiver answered",
            Self::BaudSwitch => "baud switch failed",
            Self::NoAck => "no acknowledgement",
            Self::Rejected => "refused (NAK)",
            Self::Uart => "UART error",
            Self::Closed => "line closed",
        }
    }

    fn identified(self) -> bool {
        matches!(self, Self::BaudSwitch | Self::NoAck | Self::Rejected)
    }
}

impl From<sam_m10q::Error<uart::Error>> for ConfigureError {
    fn from(error: sam_m10q::Error<uart::Error>) -> Self {
        match error {
            sam_m10q::Error::Uart(_) => Self::Uart,
            sam_m10q::Error::Eof => Self::Closed,
            sam_m10q::Error::NoReceiver => Self::NoReceiver,
            sam_m10q::Error::BaudSwitchFailed => Self::BaudSwitch,
            sam_m10q::Error::NoAck => Self::NoAck,
            sam_m10q::Error::Rejected => Self::Rejected,
            sam_m10q::Error::NotConfigured | sam_m10q::Error::InvalidConfig => Self::Invalid,
        }
    }
}

#[derive(Clone, Copy)]
pub struct Totals {
    pub frames: u32,
    pub checksum_errors: u32,
    pub oversize: u32,
    pub ignored: u32,
    pub pvt: u32,
    pub configures: u32,
    pub configure_failures: u32,
    pub naks: u32,
    pub last_error: &'static str,
    pub overrun: u32,
    pub framing: u32,
    pub brk: u32,
    pub parity: u32,
    pub last_pvt_us: Option<u64>,
}

impl Totals {
    const ZERO: Self = Self {
        frames: 0,
        checksum_errors: 0,
        oversize: 0,
        ignored: 0,
        pvt: 0,
        configures: 0,
        configure_failures: 0,
        naks: 0,
        last_error: "",
        overrun: 0,
        framing: 0,
        brk: 0,
        parity: 0,
        last_pvt_us: None,
    };
}

static TOTALS: CriticalSectionMutex<Cell<Totals>> = CriticalSectionMutex::new(Cell::new(Totals::ZERO));
static PVT_AT_STAT: CriticalSectionMutex<Cell<u32>> = CriticalSectionMutex::new(Cell::new(0));

pub fn totals() -> Totals {
    TOTALS.lock(Cell::get)
}

#[derive(Clone, Copy)]
struct PvtTow {
    vel_ned_mm_s: Option<[i32; 3]>,
    tow_ms: u32,
}

static PVT_TOW: CriticalSectionMutex<Cell<Option<PvtTow>>> = CriticalSectionMutex::new(Cell::new(None));

pub fn pvt_tow_ms(vel_ned_mm_s: [i32; 3]) -> Option<u32> {
    PVT_TOW
        .lock(Cell::get)
        .filter(|p| p.vel_ned_mm_s == Some(vel_ned_mm_s))
        .map(|p| p.tow_ms)
}

static PPS: CriticalSectionMutex<Cell<Pps>> = CriticalSectionMutex::new(Cell::new(Pps::ZERO));
static PPS_PAIR: CriticalSectionMutex<Cell<Option<(u32, PpsPair)>>> = CriticalSectionMutex::new(Cell::new(None));

pub fn pps_pair(seq: u32) -> Option<PpsPair> {
    PPS_PAIR
        .lock(Cell::get)
        .filter(|&(s, _)| s == seq)
        .map(|(_, pair)| pair)
}

const TIMING_ANSWER_US: u64 = 2_000_000;
const TIMING_TRIES: u32 = 3;

#[derive(Clone, Copy)]
struct Timing {
    due: bool,
    tries: u32,
    sent_us: Option<u64>,
    sends: u32,
    acks: u32,
    naks: u32,
    unanswered: u32,
    tim_tp: u32,
    bad_checksum: u32,
    latest: Option<TimTp>,
}

impl Timing {
    const ZERO: Self = Self {
        due: false,
        tries: 0,
        sent_us: None,
        sends: 0,
        acks: 0,
        naks: 0,
        unanswered: 0,
        tim_tp: 0,
        bad_checksum: 0,
        latest: None,
    };
}

static TIMING: Mutex<ThreadModeRawMutex, Cell<Timing>> = Mutex::new(Cell::new(Timing::ZERO));
static CLOCK: Mutex<ThreadModeRawMutex, RefCell<GpsClock>> = Mutex::new(RefCell::new(GpsClock::new()));
static STAMPER: Mutex<ThreadModeRawMutex, RefCell<Stamper>> =
    Mutex::new(RefCell::new(Stamper::new(Tuning::DEFAULT.nav_gps_delay_us)));

pub static EPOCH_ON: AtomicBool = AtomicBool::new(false);

fn on_event(event: Event) {
    let answer = TIMING.lock(|cell| {
        let mut t = cell.get();
        let answer = match event {
            Event::TimTp(tp) => {
                t.tim_tp = t.tim_tp.wrapping_add(1);
                t.latest = Some(tp);
                None
            }
            Event::Ack { class, id } if (class, id) == CFG_VALSET && t.sent_us.is_some() => {
                t.acks = t.acks.wrapping_add(1);
                Some(true)
            }
            Event::Nak { class, id } if (class, id) == CFG_VALSET && t.sent_us.is_some() => {
                t.naks = t.naks.wrapping_add(1);
                Some(false)
            }
            _ => None,
        };
        if answer.is_some() {
            t.sent_us = None;
        }
        cell.set(t);
        answer
    });
    match answer {
        Some(true) => defmt::info!(
            "[INFO] GNSS: timepulse configuration acknowledged (RAM layer: 1 s pulse rising at the top of the GPS second only when locked, 100 ms long; measurements on GPS time; UBX-TIM-TP every epoch)"
        ),
        Some(false) => defmt::warn!("[INFO] GNSS: timepulse configuration refused (NAK)"),
        None => {}
    }
}

fn timing_restart(due: bool) {
    TIMING.lock(|cell| {
        let mut t = cell.get();
        t.due = due;
        t.tries = u32::from(due);
        t.sent_us = None;
        cell.set(t);
    });
}

fn timing_watch(now_us: u64) {
    TIMING.lock(|cell| {
        let mut t = cell.get();
        if let Some(sent_us) = t.sent_us
            && now_us.saturating_sub(sent_us) > TIMING_ANSWER_US
        {
            t.sent_us = None;
            t.unanswered = t.unanswered.wrapping_add(1);
            if t.tries < TIMING_TRIES {
                t.tries += 1;
                t.due = true;
            }
        }
        cell.set(t);
    });
}

static T_ACC_NS: AtomicU32 = AtomicU32::new(u32::MAX);

fn clock_pvt(pvt: &Pvt, arrival_us: u64) {
    T_ACC_NS.store(pvt.t_acc, Ordering::Relaxed);
    let resolved = Pvt::VALID_TIME | Pvt::FULLY_RESOLVED;
    CLOCK.lock(|clock| {
        clock.borrow_mut().on_pvt(ClockPvt {
            itow_ms: pvt.itow,
            nano_ns: pvt.nano,
            t_acc_ns: pvt.t_acc,
            valid_time: pvt.valid & resolved == resolved,
            arrival_us,
        })
    });
}

fn state_code(state: ClockState) -> u8 {
    match state {
        ClockState::Unlocked => 0,
        ClockState::Acquiring => 1,
        ClockState::Locked => 2,
        ClockState::Holdover => 3,
    }
}

pub fn clock_record(now_us: u64) -> Option<Clk> {
    if !crate::edge::CORE0_STAMP.load(Ordering::Relaxed) {
        return None;
    }
    timing_watch(now_us);
    let st = CLOCK.lock(|clock| {
        let mut clock = clock.borrow_mut();
        clock.tick(now_us);
        clock.status()
    });
    let tp = TIMING.lock(Cell::get).latest;
    Some(Clk {
        state: state_code(st.state),
        top_board_ns: u64::try_from(st.top_board_ns).unwrap_or(0),
        rate_ppt: i32::try_from(st.rate_ppt).unwrap_or(0),
        residual_ns: st.residual_ns,
        top_tow_s: st.top_tow_s,
        accepted: st.accepted,
        rejected_window: st.rejected_window,
        rejected_label: st.rejected_label,
        rejected_tacc: st.rejected_tacc,
        rejected_time: st.rejected_time,
        tp_tow_ms: tp.map_or(0, |tp| tp.tow_ms),
        q_err_ps: tp.map_or(0, |tp| tp.q_err_ps),
        tp_flags: tp.map_or(0, |tp| tp.flags),
        t_acc_ns: T_ACC_NS.load(Ordering::Relaxed),
    })
}

pub fn clock_stat() {
    if cfg!(feature = "quiet-stat") || !crate::edge::CORE0_STAMP.load(Ordering::Relaxed) {
        return;
    }
    let st = CLOCK.lock(|clock| clock.borrow().status());
    let t = TIMING.lock(Cell::get);
    defmt::info!(
        "[STAT] GNSS clock: state {=u8} (0 unlocked, 1 acquiring, 2 locked, 3 holdover), rate {=i32} ppb, last residual {=i32} ns, PPS edges accepted {=u32}, rejected window {=u32} label {=u32} tAcc {=u32} no fix {=u32}, lock losses {=u32}, holdover entries {=u32}; timepulse configuration sent {=u32} acknowledged {=u32} refused {=u32} unanswered {=u32}; UBX-TIM-TP {=u32}, last qErr {=i32} ps (valid {=bool}), tap checksum errors {=u32}",
        state_code(st.state),
        st.rate_ppb,
        st.residual_ns,
        st.accepted,
        st.rejected_window,
        st.rejected_label,
        st.rejected_tacc,
        st.rejected_time,
        st.lock_losses,
        st.holdover_entries,
        t.sends,
        t.acks,
        t.naks,
        t.unanswered,
        t.tim_tp,
        t.latest.map_or(0, |tp| tp.q_err_ps),
        t.latest.is_some_and(|tp| tp.q_err_valid()),
        t.bad_checksum
    );
}

fn epoch_t_us(pvt: &Pvt, arrival_us: u64) -> Option<u64> {
    STAMPER.lock(|stamper| {
        CLOCK.lock(|clock| stamper.borrow_mut().stamp(&clock.borrow(), pvt.itow, pvt.nano, arrival_us))
    })
}

pub fn epoch_stat() {
    if cfg!(feature = "quiet-stat") || !EPOCH_ON.load(Ordering::Relaxed) {
        return;
    }
    let s = STAMPER.lock(|stamper| stamper.borrow().stats());
    let r = crate::flight::GNSS_RELEASE.try_read(4).unwrap_or(ReleaseStats::ZERO);
    defmt::info!(
        "[STAT] GNSS epoch: fixes stamped at epoch + {=u64} us {=u32}, at arrival (clock not locked or epoch refused) {=u32}; arrival after epoch min {=u64} median <= {=u64} max {=u64} us over {=u32}; core 1 released held to t_us {=u32}, late {=u32} (lateness median <= {=u64} max {=u64} us, {=u64} us bins {=[?]}), at arrival {=u32}, displaced by a newer fix {=u32}",
        Tuning::DEFAULT.nav_gps_delay_us,
        s.epoch,
        s.fallback,
        s.arrival.min_us,
        s.arrival.median_upper_us().unwrap_or(0),
        s.arrival.max_us,
        s.arrival.count,
        r.on_time,
        r.late,
        r.lateness.median_upper_us().unwrap_or(0),
        r.lateness.max_us,
        r.lateness.bin_us,
        r.lateness.bins.as_slice(),
        r.at_arrival,
        r.displaced
    );
}

#[embassy_executor::task]
pub async fn pps_task(pin: Peri<'static, PIN_5>) -> ! {
    let mut pps = Input::new(pin, Pull::Down);
    let mut edge = crate::edge::Watch::pps();
    loop {
        if let Some(edge) = &mut edge {
            edge.begin();
        }
        pps.wait_for_rising_edge().await;
        let wake_us = Instant::now().as_micros();
        let stamp_us = edge.as_mut().and_then(|edge| edge.take(wake_us));
        if let Some(edge_us) = stamp_us {
            CLOCK.lock(|clock| clock.borrow_mut().on_edge(edge_us));
        }
        let t_us = stamp_us.unwrap_or(wake_us);
        PPS.lock(|cell| {
            let mut p = cell.get();
            p.edge(t_us);
            cell.set(p);
        });
    }
}

pub struct GnssAdapter {
    rx: Receiver<GnssUart>,
    totals: Totals,
    ready: Option<Pvt>,
    failed: Option<ErrorKind>,
    calls: u32,
    flight: Option<TripleWriter<'static, Timed>>,
    epoch_t_us: Option<u64>,
    retry: Retry,
    retry_raised: bool,
    start_failed: bool,
}

impl GnssAdapter {
    pub fn new(
        uart1: Peri<'static, UART1>,
        tx: Peri<'static, PIN_24>,
        rx: Peri<'static, PIN_25>,
    ) -> Self {
        static RX_BUF: StaticCell<[u8; RX_BUFFER]> = StaticCell::new();
        static TX_BUF: StaticCell<[u8; TX_BUFFER]> = StaticCell::new();
        let uart = BufferedUart::new(
            uart1,
            tx,
            rx,
            Irqs,
            TX_BUF.init_with(|| [0; TX_BUFFER]),
            RX_BUF.init_with(|| [0; RX_BUFFER]),
            uart::Config::default(),
        );
        defmt::info!(
            "[INFO] GNSS: SAM-M10Q on UART1, TX GPIO24 RX GPIO25, 115200 8N1 after the configure (baud scan 115200, 9600, 38400), UBX only, configured at every start (never saved), RX buffer {=usize} B, nominal period {=u32} us, deadline {=u32} us, PPS edge timed on GPIO5 (measure only)",
            RX_BUFFER,
            PERIOD_US,
            DEADLINE_US
        );
        Self {
            rx: Receiver::new(GnssUart(
                uart,
                crate::edge::CORE0_STAMP.load(Ordering::Relaxed).then(Tap::new),
            )),
            totals: Totals::ZERO,
            ready: None,
            failed: None,
            calls: 0,
            flight: crate::flight::FLIGHT_GNSS.take_writer(),
            epoch_t_us: None,
            retry: Retry::default(),
            retry_raised: false,
            start_failed: false,
        }
    }

    fn publish(&mut self) {
        let s = self.rx.stats();
        let mut t = self.totals;
        t.frames = s.frames;
        t.checksum_errors = s.bad_checksum;
        t.oversize = s.oversize;
        t.ignored = s.ignored;
        t.overrun = OVERRUN.load(Ordering::Relaxed);
        t.framing = FRAMING.load(Ordering::Relaxed);
        t.brk = BREAK.load(Ordering::Relaxed);
        t.parity = PARITY.load(Ordering::Relaxed);
        self.totals = t;
        TOTALS.lock(|cell| cell.set(t));
    }

    async fn configure(&mut self, retry: bool) -> Result<(), ConfigureError> {
        self.calls = self.calls.wrapping_add(1);
        self.retry_raised = false;
        let tries = self.retry.begin(retry);
        let begun = Instant::now();
        let stamping = crate::edge::CORE0_STAMP.load(Ordering::Relaxed);
        if stamping {
            timing_restart(false);
        }
        let result = self.run_configure().await;
        if stamping {
            timing_restart(result.is_ok());
        }
        self.ready = None;
        self.failed = None;
        match result {
            Ok(()) => self.totals.configures = self.totals.configures.saturating_add(1),
            Err(error) => {
                let t = &mut self.totals;
                t.configure_failures = t.configure_failures.saturating_add(1);
                if error == ConfigureError::Rejected {
                    t.naks = t.naks.saturating_add(1);
                }
                t.last_error = error.reason();
            }
        }
        self.publish();
        let report = self.retry.end(result.is_ok(), Instant::now().as_millis());
        if let Err(error) = result {
            defmt::warn!(
                "[INFO] GNSS: configure failed ({=str}) after {=u64} ms, try {=u32}, the next in {=u64} ms",
                error.reason(),
                begun.elapsed().as_millis(),
                tries,
                CONFIGURE_RETRY_MS
            );
        }
        match (report, result) {
            (RetryReport::Warn, Err(error)) => crate::text_fmt(
                MavSeverity::MAV_SEVERITY_WARNING,
                format_args!("GNSS: configure failed ({})", error.reason()),
            ),
            (RetryReport::Applied { tries }, _) => crate::text_fmt(
                MavSeverity::MAV_SEVERITY_INFO,
                format_args!("GNSS: configured on try {}", tries),
            ),
            _ => {}
        }
        result
    }

    async fn run_configure(&mut self) -> Result<(), ConfigureError> {
        let begun = Instant::now();
        let (ms, set) = crate::store::gnss_rate_and_set().map_err(|reason| {
            defmt::warn!("[INFO] GNSS: stored GPS_RATE_MS/GPS_GNSS refused: {=str}", reason);
            ConfigureError::Stored
        })?;
        let config = fw_settings::gnss::config(ms, set);
        let version = self.rx.configure(&config, &mut Delay).await?;
        defmt::info!(
            "[INFO] GNSS: configured: {=u16} ms, UBX only, NAV-PVT every epoch, volatile (not saved), software {=str}, hardware {=str}, {=u64} ms",
            ms,
            version.sw_str(),
            version.hw_str(),
            begun.elapsed().as_millis()
        );
        crate::text_fmt(
            MavSeverity::MAV_SEVERITY_INFO,
            format_args!("GNSS sw {} hw {}", version.sw_str(), version.hw_str()),
        );
        Ok(())
    }

    async fn next_pvt(&mut self) {
        match self.rx.read_pvt().await {
            Ok(pvt) => {
                let t = &mut self.totals;
                t.pvt = t.pvt.saturating_add(1);
                let arrival_us = Instant::now().as_micros();
                t.last_pvt_us = Some(arrival_us);
                if crate::edge::CORE0_STAMP.load(Ordering::Relaxed) {
                    clock_pvt(&pvt, arrival_us);
                }
                if EPOCH_ON.load(Ordering::Relaxed) {
                    self.epoch_t_us = epoch_t_us(&pvt, arrival_us);
                }
                self.ready = Some(pvt);
            }
            Err(_) => self.failed = Some(ErrorKind::Bus),
        }
        self.publish();
    }
}

pub fn raw_int(reading: &Reading, t_us: u64) -> Option<GPS_RAW_INT_DATA> {
    let Reading::Gnss(GnssReading {
        fix_type,
        lat_e7,
        lon_e7,
        alt_mm,
        speed_mm_s,
        course_cdeg,
        sats_used,
        hdop_x100,
        vdop_x100,
        lat_std_mm,
        lon_std_mm,
        alt_std_mm,
        ..
    }) = *reading
    else {
        return None;
    };
    Some(GPS_RAW_INT_DATA {
        time_usec: t_us,
        lat: lat_e7.unwrap_or(0),
        lon: lon_e7.unwrap_or(0),
        alt: alt_mm.unwrap_or(0),
        eph: hdop_x100.unwrap_or(u16::MAX),
        epv: vdop_x100.unwrap_or(u16::MAX),
        vel: speed_mm_s.map_or(u16::MAX, |v| u16::try_from(v / 10).unwrap_or(u16::MAX)),
        cog: course_cdeg.unwrap_or(u16::MAX),
        fix_type: match fix_type {
            2 => GpsFixType::GPS_FIX_TYPE_2D_FIX,
            3 => GpsFixType::GPS_FIX_TYPE_3D_FIX,
            4 => GpsFixType::GPS_FIX_TYPE_DGPS,
            _ => GpsFixType::GPS_FIX_TYPE_NO_FIX,
        },
        satellites_visible: sats_used.unwrap_or(u8::MAX),
        h_acc: horizontal_std_mm(lat_std_mm, lon_std_mm).unwrap_or(0),
        v_acc: alt_std_mm.unwrap_or(0),
        ..GPS_RAW_INT_DATA::DEFAULT
    })
}

pub fn stat(now: Instant, window_us: u64, latest: Option<crate::device::Sample>) {
    let t = totals();
    let previous = PVT_AT_STAT.lock(|cell| cell.replace(t.pvt));
    let rate = t.pvt.wrapping_sub(previous) as f32 * 1e6 / window_us as f32;
    let age_ms = t
        .last_pvt_us
        .map_or(u64::MAX, |us| now.as_micros().saturating_sub(us) / 1000);
    let (fix_type, sats, h_acc, utc) = match latest.map(|s| s.reading) {
        Some(Reading::Gnss(GnssReading {
            fix_type,
            sats_used,
            lat_std_mm,
            time,
            ..
        })) => (fix_type, sats_used, lat_std_mm, time),
        _ => (0, None, None, None),
    };
    let pps = PPS.lock(Cell::get);
    defmt::info!(
        "[STAT] GNSS: frames ok {=u32}, NAV-PVT {=u32} ({=f32}/s over the last 10 s), checksum errors {=u32}, oversize {=u32}, ignored {=u32}, UART errors overrun {=u32} framing {=u32} break {=u32} parity {=u32}, configures done {=u32}, configure failures {=u32} (NAK {=u32}), last configure error \"{=str}\", fix type {=u8}, satellites {}, hAcc {} mm, UTC {}, PPS pulses {=u32} paired {=u32} unpaired {=u32} latency last {=i32} min {=i32} max {=i32} us, last PVT {=u64} ms ago",
        t.frames,
        t.pvt,
        rate,
        t.checksum_errors,
        t.oversize,
        t.ignored,
        t.overrun,
        t.framing,
        t.brk,
        t.parity,
        t.configures,
        t.configure_failures,
        t.naks,
        t.last_error,
        fix_type,
        sats,
        h_acc,
        crate::device::Utc(utc),
        pps.pulses,
        pps.paired,
        pps.unpaired,
        pps.last_us,
        pps.min_us,
        pps.max_us,
        age_ms
    );
}

impl DeviceAdapter for GnssAdapter {
    async fn data_ready(&mut self) {
        loop {
            if !self.retry_raised && self.retry.due(Instant::now().as_millis()) {
                self.retry_raised = true;
                defmt::info!("[INFO] GNSS: configuration retry due: APPLY raised");
                GNSS.request_apply();
            }
            if self.rx.is_configured() {
                self.next_pvt().await;
                return;
            }
            Timer::after(RETRY_POLL).await;
        }
    }

    async fn start(&mut self) -> Result<(), StartFailure> {
        let result = self.configure(self.start_failed).await;
        self.start_failed = result.is_err();
        result.map_err(|error| StartFailure {
            identified: error.identified(),
        })
    }

    async fn acquire(&mut self) -> Result<Reading, ErrorKind> {
        self.calls = self.calls.wrapping_add(1);
        if let Some(kind) = self.failed.take() {
            return Err(kind);
        }
        let pvt = self.ready.take().ok_or(ErrorKind::Bus)?;
        let reading = fw_settings::gnss::reading(&pvt);
        PVT_TOW.lock(|cell| {
            cell.set(Some(PvtTow {
                vel_ned_mm_s: reading.vel_ned_mm_s,
                tow_ms: pvt.itow,
            }))
        });
        Ok(Reading::Gnss(reading))
    }

    async fn status(&mut self) -> Result<Pending, ErrorKind> {
        Ok(Pending::Nothing)
    }

    async fn verify(&mut self) -> Result<(), VerifyError> {
        Ok(())
    }

    async fn apply(&mut self) -> Result<(), ErrorKind> {
        let retry = core::mem::take(&mut self.retry_raised);
        let result = self.configure(retry).await;
        if retry {
            return Ok(());
        }
        result.map_err(|_| ErrorKind::Bus)
    }

    async fn recover(&mut self) -> Result<(), ErrorKind> {
        self.configure(false).await.map_err(|_| ErrorKind::Bus)
    }

    async fn restart(&mut self) -> Result<(), ErrorKind> {
        let result = self.configure(false).await;
        self.start_failed = result.is_err();
        result.map_err(|_| ErrorKind::Bus)
    }

    fn counters(&self) -> AdapterCounters {
        AdapterCounters { calls: self.calls }
    }

    fn to_flight(&mut self, sample: &Sample) {
        if let (Reading::Gnss(r), Some(w)) = (sample.reading, &mut self.flight) {
            let epoch_t_us = self.epoch_t_us.take();
            w.write(Timed {
                sample: r.sample(epoch_t_us.unwrap_or(sample.t_us), sample.seq),
                hold: epoch_t_us.is_some(),
            });
        }
        if let (Reading::Gnss(_), Some(PvtTow { tow_ms, .. })) = (sample.reading, PVT_TOW.lock(Cell::get)) {
            let pair = PPS.lock(|cell| {
                let mut p = cell.get();
                let pair = p.fix(tow_ms, sample.t_us);
                cell.set(p);
                pair
            });
            if let Some(pair) = pair {
                PPS_PAIR.lock(|cell| cell.set(Some((sample.seq, pair))));
            }
        }
    }
}

pub fn adapter(
    uart1: Peri<'static, UART1>,
    tx: Peri<'static, PIN_24>,
    rx: Peri<'static, PIN_25>,
) -> GnssAdapter {
    GnssAdapter::new(uart1, tx, rx)
}

#[embassy_executor::task]
pub async fn task(mut adapter: GnssAdapter) -> ! {
    fw_flight::tagged(
        &crate::watchdog::RUNNING0,
        fw_core::watchdog::task::GNSS,
        run_device(
            &GNSS,
            &mut adapter,
            Limits {
                start_forever_ms: Some(CONFIGURE_RETRY_MS as u32),
                ..Limits::DESIGN
            },
        ),
    )
    .await
}
