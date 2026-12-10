#[cfg(any(feature = "restart-bench", feature = "panic-flight", feature = "fake-armed"))]
compile_error!("the hil feature cannot be combined with restart-bench, panic-flight or fake-armed");

use core::cell::Cell;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use dshot::{CaptureError, LINES, LineCapture};
use embassy_executor::Spawner;
use embassy_rp::pac;
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Ticker};
use embassy_usb::Builder;
use embedded_io_async::{Read, Write};
use fw_core::health::ErrorKind;
use fw_core::hil::{
    Batt, Deframer, Fed, MAX_FRAME, Mag, Message, Motors, REPLY_SILENT, Rc, Sense, Staleness, encode, substitute_imu,
    substitute_slow,
};
use fw_core::sample::{BaroReading, GnssReading, MagExpected};
use fw_core::xcore::{Seqlock, TripleBuffer, TripleReader, TripleWriter};
use fw_flight::imu::ImuReading;
use mavlink_device::dialect::MavSeverity;
use static_cell::StaticCell;
use usb_cdc::{Link, Rx, Tx, UsbCdc};

use crate::UsbDriver;
use crate::device::Reading;

const FUNCSEL_NULL: u8 = 0x1F;
const MOTOR_GPIOS: [usize; 4] = [36, 37, 38, 39];
#[cfg(not(feature = "hil-motor-negative"))]
const CAPTURE_MAX_US: u64 = 20_000;
const TX_PERIOD_US: u64 = 500;
const READ_ATTEMPTS: u32 = 8;
const SUB_BARO: usize = 0;
const SUB_MAG: usize = 1;
const SUB_GNSS: usize = 2;
const SUB_BATT: usize = 3;
const SUB_NAMES: [&str; 4] = ["baro", "mag", "GNSS", "battery"];
const SUB_TEXTS: [&str; 4] = [
    "HIL: baro muted (fed data stale)",
    "HIL: mag muted (fed data stale)",
    "HIL: GNSS muted (fed data stale)",
    "HIL: battery muted (fed data stale)",
];

#[derive(Clone, Copy)]
struct Out {
    seq: u32,
    t_us: u64,
    words: [u16; LINES],
}

#[cfg_attr(
    feature = "hil-motor-negative",
    expect(dead_code, reason = "the negative control keeps the DShot driver, so no Wire reads the captures")
)]
#[derive(Clone, Copy)]
struct Captures {
    at_us: u64,
    lines: [LineCapture; LINES],
}

#[derive(Clone, Copy)]
struct Slow {
    baro: Option<Fed<BaroReading>>,
    mag: Option<Fed<Mag>>,
    gnss: Option<Fed<GnssReading>>,
    batt: Option<Fed<Batt>>,
}

static WIRE_OUT: Seqlock<Out> = Seqlock::new(Out {
    seq: 0,
    t_us: 0,
    words: [0; LINES],
});
static CAPTURES: TripleBuffer<Captures> = TripleBuffer::new(Captures {
    at_us: 0,
    lines: [LineCapture::Silent; LINES],
});
static IMU_FED: TripleBuffer<Option<Fed<ImuReading>>> = TripleBuffer::new(None);
static SLOW: Mutex<CriticalSectionRawMutex, Cell<Slow>> = Mutex::new(Cell::new(Slow {
    baro: None,
    mag: None,
    gnss: None,
    batt: None,
}));
static STALE: Mutex<CriticalSectionRawMutex, Cell<[Staleness; 4]>> = Mutex::new(Cell::new([Staleness::NEW; 4]));
static ECHO: Mutex<CriticalSectionRawMutex, Cell<Option<(u16, u64)>>> = Mutex::new(Cell::new(None));
static RC_FED: AtomicBool = AtomicBool::new(false);
static RESET_TAKEN: AtomicBool = AtomicBool::new(false);
static LOST: AtomicBool = AtomicBool::new(false);
pub static RC: Signal<CriticalSectionRawMutex, Rc> = Signal::new();
static FRAMES: AtomicU32 = AtomicU32::new(0);
static REJECTED: AtomicU32 = AtomicU32::new(0);
static SENT: AtomicU32 = AtomicU32::new(0);

#[cfg(not(feature = "hil-motor-negative"))]
pub struct Exchange {
    pub captures: [LineCapture; LINES],
}

#[cfg(not(feature = "hil-motor-negative"))]
pub struct Wire {
    _parts: crate::esc::Parts,
    out: fw_core::xcore::SeqlockWriter<'static, Out>,
    captures: TripleReader<'static, Captures>,
    seq: u32,
}

#[cfg(not(feature = "hil-motor-negative"))]
impl Wire {
    pub fn new(parts: crate::esc::Parts) -> Option<Self> {
        Some(Self {
            _parts: parts,
            out: WIRE_OUT.take_writer()?,
            captures: CAPTURES.take_reader()?,
            seq: 0,
        })
    }

    pub async fn start<D>(&mut self, _delay: &mut D) {}

    pub async fn exchange(&mut self, frames: [dshot::LineFrame; LINES]) -> Exchange {
        let t_us = crate::now_us();
        self.seq = self.seq.wrapping_add(1);
        self.out.write(Out {
            seq: self.seq,
            t_us,
            words: frames.map(dshot::LineFrame::word),
        });
        let (c, _) = self.captures.read();
        Exchange {
            captures: if t_us.saturating_sub(c.at_us) < CAPTURE_MAX_US {
                c.lines
            } else {
                [LineCapture::Silent; LINES]
            },
        }
    }
}

pub struct ImuFeed(Option<TripleReader<'static, Option<Fed<ImuReading>>>>);

impl ImuFeed {
    pub fn new() -> Self {
        Self(IMU_FED.take_reader())
    }

    pub fn substitute(&mut self, real: ImuReading, now_us: u64) -> Result<ImuReading, ErrorKind> {
        match &mut self.0 {
            Some(reader) => substitute_imu(real, reader.read().0, now_us),
            None => Err(ErrorKind::Timeout),
        }
    }
}

fn note<T>(sensor: usize, fed: Option<&Fed<T>>, now_us: u64) {
    let entered = STALE.lock(|c| {
        let mut all = c.get();
        let entered = all.get_mut(sensor).is_some_and(|s| s.note(fed, now_us));
        c.set(all);
        entered
    });
    if entered {
        let (Some(&name), Some(&text)) = (SUB_NAMES.get(sensor), SUB_TEXTS.get(sensor)) else {
            return;
        };
        defmt::warn!(
            "[WARN] HIL: {=str} muted from {=u64} us: the fed reading is older than {=u64} us, the real one is not used",
            name,
            now_us,
            fw_core::hil::HOLD_US
        );
        crate::text(MavSeverity::MAV_SEVERITY_WARNING, text);
    }
}

pub fn slow(reading: Reading, now_us: u64) -> Option<Reading> {
    let s = SLOW.lock(Cell::get);
    match reading {
        Reading::Baro(_) => {
            note(SUB_BARO, s.baro.as_ref(), now_us);
            substitute_slow(s.baro, now_us).map(Reading::Baro)
        }
        Reading::Mag { .. } => {
            note(SUB_MAG, s.mag.as_ref(), now_us);
            substitute_slow(s.mag, now_us).map(|m| Reading::Mag {
                reading: m.reading,
                raw_ut: m.reading.field_ut,
            })
        }
        Reading::Batt { .. } => {
            note(SUB_BATT, s.batt.as_ref(), now_us);
            substitute_slow(s.batt, now_us).map(|b| Reading::Batt {
                voltage_v: b.voltage_v,
                current_a: b.current_a,
            })
        }
        Reading::Gnss(_) => {
            note(SUB_GNSS, s.gnss.as_ref(), now_us);
            substitute_slow(s.gnss, now_us).map(Reading::Gnss)
        }
        Reading::Imu { .. } => Some(reading),
    }
}

pub fn mag_expected(t_us: u64) -> Option<MagExpected> {
    substitute_slow(SLOW.lock(Cell::get).mag, t_us).and_then(|m| m.expected)
}

pub fn rc_fed() -> bool {
    RC_FED.load(Ordering::Relaxed)
}

pub fn motor_path_idle() {
    let funcsel = MOTOR_GPIOS.map(|n| pac::IO_BANK0.gpio(n).ctrl().read().funcsel());
    let ctrl = pac::PIO2.ctrl().read().0;
    if funcsel != [FUNCSEL_NULL; 4] || ctrl != 0 {
        defmt::panic!(
            "[FAIL] HIL: a motor output is configured: GPIO36-39 FUNCSEL {=[u8]:#x} (0x1f required), PIO2 CTRL {=u32:#010x} (0 required)",
            funcsel.as_slice(),
            ctrl
        );
    }
}

pub fn watch() {
    let Some((_, at_us)) = ECHO.lock(Cell::get) else {
        return;
    };
    let lost = crate::now_us().saturating_sub(at_us) >= fw_core::hil::HOLD_US;
    if lost != LOST.swap(lost, Ordering::Relaxed) {
        if lost {
            defmt::warn!(
                "[INFO] HIL: simulator lost: last Sense at {=u64} us, so IMU1 reads Timeout from {=u64} us",
                at_us,
                at_us.saturating_add(fw_core::hil::HOLD_US)
            );
        } else {
            defmt::info!("[INFO] HIL: simulator back: Sense at {=u64} us", at_us);
        }
    }
}

pub fn boot_check() {
    motor_path_idle();
    defmt::info!(
        "[PASS] HIL: GPIO36-39 FUNCSEL NULL (0x1f) and PIO2 CTRL 0, checked again every second"
    );
    defmt::warn!(
        "[INFO] HIL build: sensor values from the simulator on the second USB port, no motor output, no flash write"
    );
    crate::text(
        MavSeverity::MAV_SEVERITY_WARNING,
        "HIL build: simulator sensors, no motor output",
    );
}

pub fn stat() {
    let s = SLOW.lock(Cell::get);
    defmt::info!(
        "[STAT] HIL: {=u32} frames in, {=u32} rejected, {=u32} motor frames out; fed IMU {=bool}, baro {=bool}, mag {=bool}, GNSS {=bool}, battery {=bool}, RC {=bool}",
        FRAMES.load(Ordering::Relaxed),
        REJECTED.load(Ordering::Relaxed),
        SENT.load(Ordering::Relaxed),
        ECHO.lock(Cell::get).is_some(),
        s.baro.is_some(),
        s.mag.is_some(),
        s.gnss.is_some(),
        s.batt.is_some(),
        rc_fed()
    );
    let [baro, mag, gnss, batt] = STALE.lock(Cell::get);
    defmt::info!(
        "[STAT] HILSUB: readings muted, never fed: baro {=u32}, mag {=u32}, GNSS {=u32}, battery {=u32}; stale (older than {=u64} us): baro {=u32}, mag {=u32}, GNSS {=u32}, battery {=u32}; longest fed age baro {=u64} us, mag {=u64} us, GNSS {=u64} us, battery {=u64} us; stale now baro {=bool}, mag {=bool}, GNSS {=bool}, battery {=bool}",
        baro.muted_unfed,
        mag.muted_unfed,
        gnss.muted_unfed,
        batt.muted_unfed,
        fw_core::hil::HOLD_US,
        baro.muted_stale,
        mag.muted_stale,
        gnss.muted_stale,
        batt.muted_stale,
        baro.age_max_us,
        mag.age_max_us,
        gnss.age_max_us,
        batt.age_max_us,
        baro.stale,
        mag.stale,
        gnss.stale,
        batt.stale
    );
}

pub fn no_flash(what: &str) -> Result<(), &'static str> {
    defmt::error!(
        "[FAIL] settings: {=str} refused, no flash write in HIL",
        what
    );
    Err("no flash write in HIL")
}

pub fn cdc(builder: &mut Builder<'static, UsbDriver>) -> UsbCdc<'static, UsbDriver> {
    static STATE: StaticCell<usb_cdc::State<'static>> = StaticCell::new();
    UsbCdc::new(
        builder,
        STATE.init(usb_cdc::State::new()),
        usb_cdc::Config::new(),
    )
}

pub fn spawn(spawner: Spawner, cdc: UsbCdc<'static, UsbDriver>) {
    let (tx, rx, link) = cdc.split();
    spawner.spawn(defmt::unwrap!(rx_task(rx, link)));
    spawner.spawn(defmt::unwrap!(tx_task(tx)));
}

fn capture(word: u32) -> LineCapture {
    if word == REPLY_SILENT {
        return LineCapture::Silent;
    }
    match dshot::decode_reply(word) {
        Ok(reply) => LineCapture::Reply(reply),
        Err(e) => LineCapture::Invalid(CaptureError::Rejected(e)),
    }
}

struct Feeds {
    imu: Option<TripleWriter<'static, Option<Fed<ImuReading>>>>,
    captures: Option<TripleWriter<'static, Captures>>,
}

impl Feeds {
    fn take(&mut self, message: Message, at_us: u64) {
        FRAMES.fetch_add(1, Ordering::Relaxed);
        match message {
            Message::Sense(Sense {
                token,
                gyro_rads,
                accel_mps2,
                temperature_c,
                reply_words,
            }) => {
                if let Some(w) = &mut self.imu {
                    w.write(Some(Fed {
                        value: ImuReading {
                            gyro_rads,
                            accel_mps2,
                            temperature_c,
                        },
                        at_us,
                    }));
                }
                if let Some(w) = &mut self.captures {
                    w.write(Captures {
                        at_us,
                        lines: reply_words.map(capture),
                    });
                }
                ECHO.lock(|c| c.set(Some((token, at_us))));
            }
            Message::Baro(value) => SLOW.lock(|c| c.set(Slow { baro: Some(Fed { value, at_us }), ..c.get() })),
            Message::Mag(value) => SLOW.lock(|c| c.set(Slow { mag: Some(Fed { value, at_us }), ..c.get() })),
            Message::Gnss(value) => SLOW.lock(|c| c.set(Slow { gnss: Some(Fed { value, at_us }), ..c.get() })),
            Message::Batt(value) => SLOW.lock(|c| c.set(Slow { batt: Some(Fed { value, at_us }), ..c.get() })),
            Message::Rc(rc) => {
                RC_FED.store(true, Ordering::Relaxed);
                RC.signal(rc);
            }
            Message::Reset => reset(),
            Message::Motors(_) => {}
        }
    }
}

fn reset() {
    if crate::settings::HANDSHAKE.armed() || crate::esc::flight_spin() {
        defmt::warn!("[INFO] HIL: Reset refused, armed");
        crate::text(MavSeverity::MAV_SEVERITY_WARNING, "HIL: reset refused while armed");
        return;
    }
    if RESET_TAKEN.swap(true, Ordering::Relaxed) {
        return;
    }
    let now_ms = u32::try_from(crate::now_us() / 1000).unwrap_or(u32::MAX);
    defmt::info!("[INFO] HIL: Reset from the simulator, disarmed: reboot requested at {=u32} ms", now_ms);
    crate::text(MavSeverity::MAV_SEVERITY_INFO, "HIL: reset requested by the simulator");
    crate::watchdog::request_reboot(now_ms);
}

#[embassy_executor::task]
async fn rx_task(mut rx: Rx<'static, UsbDriver>, link: Link<'static>) -> ! {
    let mut feeds = Feeds {
        imu: IMU_FED.take_writer(),
        captures: CAPTURES.take_writer(),
    };
    let mut deframer = Deframer::new();
    let mut buf = [0u8; 64];
    loop {
        link.wait_up().await;
        while let Ok(n) = rx.read(&mut buf).await {
            let at_us = crate::now_us();
            deframer.feed(buf.get(..n).unwrap_or(&[]), |m| feeds.take(m, at_us));
            REJECTED.store(deframer.rejected(), Ordering::Relaxed);
        }
    }
}

#[embassy_executor::task]
async fn tx_task(mut tx: Tx<'static, UsbDriver>) -> ! {
    let mut ticker = Ticker::every(Duration::from_micros(TX_PERIOD_US));
    let mut last_seq = 0;
    let mut buf = [0u8; MAX_FRAME];
    loop {
        ticker.next().await;
        let Some(out) = WIRE_OUT.try_read(READ_ATTEMPTS) else {
            continue;
        };
        if out.seq == last_seq {
            continue;
        }
        last_seq = out.seq;
        let (token, echo_age_us) = match ECHO.lock(Cell::get) {
            Some((token, at_us)) => (
                token,
                u32::try_from(out.t_us.saturating_sub(at_us)).unwrap_or(u32::MAX),
            ),
            None => (0, u32::MAX),
        };
        let motors = Message::Motors(Motors {
            seq: out.seq,
            t_us: out.t_us,
            words: out.words,
            token,
            echo_age_us,
        });
        let Some(frame) = encode(&motors, &mut buf).and_then(|n| buf.get(..n)) else {
            continue;
        };
        if tx.write_all(frame).await.is_ok() {
            SENT.fetch_add(1, Ordering::Relaxed);
        }
    }
}
