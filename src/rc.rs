use core::cell::RefCell;
use core::future::{Future, poll_fn};
use core::pin::pin;
use core::sync::atomic::{AtomicU8, AtomicU32, Ordering};
use embassy_executor::InterruptExecutor;
use embassy_rp::bind_interrupts;
use embassy_rp::interrupt;
use embassy_rp::peripherals::{PIN_14, PIN_17, UART0};
use embassy_rp::uart::{self, BufferedInterruptHandler, BufferedUart};
use embassy_rp::{Peri, pac};
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_time::{Delay, Duration, Instant, Timer};
use embedded_io_async::{ErrorType, Read, Write};
use fw_core::flight_cmd::SendersSeen;
use fw_core::health::Counters;
use fw_core::rc::{
    PortMode, RcInput, RcSample, RcSource, RcVerdict, crsf_gps, crsf_sticks, gps_frame_due, receiver_report,
    verdict,
};
use fw_core::sample::GnssReading;
use fw_core::sys_status::{DeviceRow, StatusInput, device_status};
use fw_core::watchdog::task;
use fw_core::xcore::{TripleBuffer, TripleWriter};
use fw_settings::rc::{MARK_HACC_MAX_CM, MarkText, MarkTracker, RcMap, arm_switch, mark_fix, mode_switch};
use mavlink_device::dialect::{MANUAL_CONTROL_DATA, MavState, RC_CHANNELS_DATA};
use mavlink_device::marv::{MARV_DEVICE_STATUS_DATA, MarvDevice};
use mavlink_device::{
    CommandOutcome, CommandRequest, Config as NodeConfig, LateAck, Outgoing, ParamStore,
    ParamValue, Stream, StreamSlot, Telemetry, Texts,
};
use rc_port::crsf_codec::{
    Battery, Gps, LinkStatistics, MAX_FRAME_LEN, encode_battery, encode_gps,
};
use rc_port::{
    Config, Hooks, MAVLINK_BAUD, Mode, RadioStatus, RcPort, Report, SetBaud, Source, Stats, TxBusy,
};
use static_cell::StaticCell;

use crate::device::{BATT, GNSS, Reading, Sample};

bind_interrupts!(struct Irqs {
    UART0_IRQ => BufferedInterruptHandler<UART0>;
});

const RX_GPIO: usize = 17;
const RING_LEN: usize = 256;
static TX_BUF: StaticCell<[u8; RING_LEN]> = StaticCell::new();
static RX_BUF: StaticCell<[u8; RING_LEN]> = StaticCell::new();
static SLOTS: StaticCell<[StreamSlot; 9]> = StaticCell::new();

const SYS_STATUS_ID: u32 = 1;
const DEVICE_STATUS_ID: u32 = 42421;
const GPS_RAW_INT_ID: u32 = 24;
const HIGHRES_IMU_ID: u32 = 105;
const SCALED_IMU2_ID: u32 = 116;
const SCALED_PRESSURE_ID: u32 = 29;
const HOME_POSITION_ID: u32 = 242;
const BATTERY_STATUS_ID: u32 = 147;
const RADIO_STREAMS: [(u32, i32); 9] = [
    (SYS_STATUS_ID, 1_000_000),
    (DEVICE_STATUS_ID, 1_000_000),
    (GPS_RAW_INT_ID, 2_000_000),
    (HIGHRES_IMU_ID, 1_000_000),
    (SCALED_IMU2_ID, 1_000_000),
    (SCALED_PRESSURE_ID, 1_000_000),
    (HOME_POSITION_ID, 2_000_000),
    (BATTERY_STATUS_ID, 1_000_000),
    (crate::mission::SLOT_ID, crate::mission::RADIO_INTERVAL_US),
];
const FRESH_US: u64 = 1_000_000;
const RESTART_MS: u64 = 100;
const GPS_FRAME_MIN_US: u64 = 1_000_000;
const MAP_EVERY: u32 = 64;

pub static FLIGHT_RC: TripleBuffer<RcSample> = TripleBuffer::new(RcSample {
    sticks: fw_core::rc::Sticks {
        roll_norm: 0.0,
        pitch_norm: 0.0,
        throttle_norm: 0.0,
        yaw_norm: 0.0,
    },
    arm: false,
    switch6: fw_core::rc::Switch3::Low,
    source: RcSource::Crsf,
    mission: false,
    excite: false,
    t_us: 0,
});

static TX_CRSF: AtomicU32 = AtomicU32::new(0);
static TX_MAV: AtomicU32 = AtomicU32::new(0);
static RX_BYTES: AtomicU32 = AtomicU32::new(0);
static BAUD_CHANGES: AtomicU32 = AtomicU32::new(0);
static RESTARTS: AtomicU32 = AtomicU32::new(0);

#[derive(Clone, Copy)]
struct Shared {
    stats: Option<Stats>,
    ever_locked: bool,
    lock_losses: u32,
    sticks: Option<([u16; 16], u64)>,
    sticks_crsf: bool,
    crsf_link: Option<(LinkStatistics, u64)>,
    radio: Option<(RadioStatus, u64)>,
}

static SHARED: Mutex<CriticalSectionRawMutex, RefCell<Shared>> = Mutex::new(RefCell::new(Shared {
    stats: None,
    ever_locked: false,
    lock_losses: 0,
    sticks: None,
    sticks_crsf: false,
    crsf_link: None,
    radio: None,
}));

fn shared() -> Shared {
    SHARED.lock(|s| *s.borrow())
}

fn locked(mode: Option<Mode>) -> bool {
    matches!(mode, Some(Mode::Crsf | Mode::Mavlink))
}

impl Shared {
    fn mode(&self) -> Option<Mode> {
        self.stats.map(|s| s.mode)
    }

    fn verdict(&self, now_us: u64) -> RcVerdict {
        verdict(&RcInput {
            mode: match self.mode() {
                Some(Mode::Crsf) => PortMode::Crsf,
                Some(Mode::Mavlink) => PortMode::Mavlink,
                _ => PortMode::Searching,
            },
            ever_locked: self.ever_locked,
            now_us,
            last_sticks_us: self.sticks.map(|(_, t)| t),
            radio_status: self.radio.map(|(r, t)| (r.rssi, t)),
        })
    }

    fn errors(&self) -> u32 {
        self.stats.map_or(0, |s| {
            s.crc_errors
                .saturating_add(s.uart_framing)
                .saturating_add(s.uart_parity)
                .saturating_add(s.uart_break)
                .saturating_add(s.uart_overrun)
                .saturating_add(s.uart_other)
        })
    }
}

pub fn row() -> DeviceRow {
    let s = shared();
    let v = s.verdict(crate::now_us());
    DeviceRow {
        device: MarvDevice::MARV_DEVICE_RC,
        present: s.ever_locked,
        state: v.state,
        stuck: false,
        locked: v.link_up,
    }
}

pub fn link_counters(now_us: u64) -> Option<fw_core::dflog::Rcl> {
    let s = shared();
    if !s.verdict(now_us).link_up {
        return None;
    }
    let st = s.stats?;
    Some(fw_core::dflog::Rcl {
        mode: match st.mode {
            Mode::Crsf => 1,
            Mode::Mavlink => 2,
            _ => 0,
        },
        sticks: st.sticks,
        link_reports: st.crsf_links,
        radio_reports: st.radio_status,
        rx_bytes: RX_BYTES.load(Ordering::Relaxed),
        crc_errors: st.crc_errors,
        garbage_bytes: st.garbage_bytes,
        uart_errors: s.errors().saturating_sub(st.crc_errors),
        heartbeat_age_ms: st.last_gcs_heartbeat_us.map_or(u32::MAX, |t| {
            u32::try_from(now_us.saturating_sub(t) / 1000).unwrap_or(u32::MAX)
        }),
    })
}

pub fn message(now_us: u64) -> MARV_DEVICE_STATUS_DATA {
    let s = shared();
    let v = s.verdict(now_us);
    let ms = |us: u64| u32::try_from(us / 1000).unwrap_or(u32::MAX);
    let (samples, last) = s.stats.map_or((0, None), |st| {
        (
            st.sticks.wrapping_add(st.radio_status),
            st.last_sticks_us.max(st.last_radio_status_us),
        )
    });
    device_status(&StatusInput {
        device: MarvDevice::MARV_DEVICE_RC,
        state: v.state,
        counters: Counters {
            errors: s.errors(),
            timeouts: s.lock_losses,
            recoveries: 0,
            attempts: 0,
            config_restored: 0,
            overflows: 0,
            last_error: v.last_error,
            present: s.ever_locked,
        },
        stuck: false,
        samples,
        last_sample_age_ms: last.map(|t| ms(now_us.saturating_sub(t))),
        self_test: false,
        time_boot_ms: ms(now_us),
    })
}

pub fn rc_channels(now_us: u64) -> Option<RC_CHANNELS_DATA> {
    let s = shared();
    let fresh = |t: u64| now_us.saturating_sub(t) < FRESH_US;
    let (ch, t_us) = s.sticks.filter(|&(_, t)| fresh(t))?;
    let rssi = match (s.mode(), s.crsf_link, s.radio) {
        (Some(Mode::Crsf), Some((l, t)), _) if fresh(t) => {
            (u16::from(l.uplink_link_quality.min(100)) * 254 / 100) as u8
        }
        (Some(Mode::Mavlink), _, Some((r, t))) if fresh(t) => r.rssi.min(254),
        _ => u8::MAX,
    };
    Some(RC_CHANNELS_DATA {
        time_boot_ms: u32::try_from(t_us / 1000).unwrap_or(u32::MAX),
        chan1_raw: ch[0],
        chan2_raw: ch[1],
        chan3_raw: ch[2],
        chan4_raw: ch[3],
        chan5_raw: ch[4],
        chan6_raw: ch[5],
        chan7_raw: ch[6],
        chan8_raw: ch[7],
        chan9_raw: ch[8],
        chan10_raw: ch[9],
        chan11_raw: ch[10],
        chan12_raw: ch[11],
        chan13_raw: ch[12],
        chan14_raw: ch[13],
        chan15_raw: ch[14],
        chan16_raw: ch[15],
        chan17_raw: u16::MAX,
        chan18_raw: u16::MAX,
        chancount: 16,
        rssi,
    })
}

pub fn manual_control(now_us: u64) -> Option<MANUAL_CONTROL_DATA> {
    let (latest, from_crsf) = SHARED.lock(|s| {
        let s = s.borrow();
        (s.sticks, s.sticks_crsf)
    });
    let pwm = crsf_sticks(latest, from_crsf, now_us)?;
    let values = crate::store::with(|p| {
        core::array::from_fn(|i| {
            u16::try_from(fw_settings::rc::RC_OFFSET + i)
                .ok()
                .and_then(|n| ParamStore::get(p, n))
        })
    })
    .unwrap_or([None::<ParamValue>; fw_settings::rc::COUNT]);
    let axes = fw_settings::rc::RcMap::from_values(&values).axes(&pwm);
    Some(MANUAL_CONTROL_DATA {
        target: 1,
        x: axes.x,
        y: axes.y,
        z: axes.z,
        r: axes.r,
        buttons: 0,
        ..Default::default()
    })
}

struct RcHooks {
    last_gps_us: Option<u64>,
    last_gps_sent_us: Option<u64>,
    flight: Option<TripleWriter<'static, RcSample>>,
    map: Option<RcMap>,
    crsf_reports: u32,
    arm_on: bool,
    marks: MarkTracker,
    gcs_seen: SendersSeen,
    gcs_hb_us: Option<u64>,
}

impl Hooks for RcHooks {
    fn report(&mut self, report: Report) {
        let crsf = match &report {
            Report::Sticks(r) => match r.source {
                Source::Crsf => Some((r.channels_us, r.at_us, RcSource::Crsf)),
                Source::Mavlink { system_id, component_id }
                    if receiver_report(system_id, component_id, &r.channels_us) =>
                {
                    Some((r.channels_us, r.at_us, RcSource::Receiver))
                }
                _ => None,
            },
            _ => None,
        };
        SHARED.lock(|s| {
            let mut s = s.borrow_mut();
            match report {
                Report::Sticks(r) => {
                    s.sticks = Some((r.channels_us, r.at_us));
                    s.sticks_crsf = matches!(r.source, Source::Crsf);
                }
                Report::CrsfLink(r) => s.crsf_link = Some((r.stats, r.at_us)),
                Report::RadioStatus(r) => s.radio = Some((r.status, r.at_us)),
                _ => {}
            }
        });
        let Some((ch, t_us, source)) = crsf else {
            return;
        };
        if self.crsf_reports.is_multiple_of(MAP_EVERY) {
            let fresh = crate::store::with(|p| {
                core::array::from_fn(|i| {
                    u16::try_from(fw_settings::rc::RC_OFFSET + i)
                        .ok()
                        .and_then(|n| ParamStore::get(p, n))
                })
            })
            .map(|values: [Option<ParamValue>; fw_settings::rc::COUNT]| {
                RcMap::from_values(&values)
            });
            if fresh.is_some() {
                self.map = fresh;
            }
        }
        self.crsf_reports = self.crsf_reports.wrapping_add(1);
        if let (Some(map), Some(w)) = (&self.map, &mut self.flight) {
            w.write(RcSample {
                sticks: map.sticks(&ch),
                arm: arm_switch(ch[4]),
                switch6: mode_switch(ch[5], &map.channels[5]),
                source,
                mission: arm_switch(ch[7]),
                excite: arm_switch(ch[6]),
                t_us,
            });
        }
        if let Some(n) = self.marks.update(matches!(source, RcSource::Receiver), ch[8], t_us) {
            let pos = match GNSS.latest.try_get() {
                Some(Sample {
                    reading:
                        Reading::Gnss(GnssReading {
                            fix_type,
                            lat_e7: Some(lat),
                            lon_e7: Some(lon),
                            lat_std_mm,
                            ..
                        }),
                    t_us: gnss_us,
                    ..
                }) if mark_fix(fix_type) && crate::now_us().saturating_sub(gnss_us) < 2_000_000 => {
                    Some((lat, lon, (lat_std_mm.unwrap_or(0) / 10).min(MARK_HACC_MAX_CM)))
                }
                _ => None,
            };
            crate::text_fmt(
                mavlink_device::dialect::MavSeverity::MAV_SEVERITY_INFO,
                format_args!("{}", MarkText { n, pos }),
            );
        }
        let arm = arm_switch(ch[4]);
        let edge = arm && !self.arm_on;
        self.arm_on = arm;
        if edge && !crate::settings::HANDSHAKE.armed() && !crate::settings::HANDSHAKE.permitted() {
            crate::text(
                mavlink_device::dialect::MavSeverity::MAV_SEVERITY_WARNING,
                crate::actions::refusal(),
            );
            crate::led::event(false);
        }
    }

    #[inline(never)]
    fn crsf_frame(&mut self, now_us: u64, out: &mut [u8; MAX_FRAME_LEN]) -> Option<usize> {
        if let Some(Sample {
            reading:
                Reading::Gnss(GnssReading {
                    lat_e7,
                    lon_e7,
                    alt_mm,
                    speed_mm_s,
                    course_cdeg,
                    sats_used,
                    ..
                }),
            t_us,
            ..
        }) = GNSS.latest.try_get()
            && gps_frame_due(Some(t_us), self.last_gps_us)
            && self
                .last_gps_sent_us
                .is_none_or(|sent| now_us.saturating_sub(sent) >= GPS_FRAME_MIN_US)
        {
            let g = crsf_gps(lat_e7, lon_e7, alt_mm, speed_mm_s, course_cdeg, sats_used);
            let gps = Gps {
                latitude_e7: g.latitude_e7,
                longitude_e7: g.longitude_e7,
                groundspeed_dkmh: g.groundspeed_dkmh,
                heading_cdeg: g.heading_cdeg,
                altitude_m: g.altitude_m,
                satellites: g.satellites,
            };
            if let Ok(n) = encode_gps(&gps, out) {
                self.last_gps_us = Some(t_us);
                self.last_gps_sent_us = Some(now_us);
                return Some(n);
            }
        }
        let Some(Sample {
            reading:
                Reading::Batt {
                    voltage_v,
                    current_a,
                },
            t_us,
            ..
        }) = BATT.latest.try_get()
        else {
            return None;
        };
        if now_us.saturating_sub(t_us) >= FRESH_US {
            return None;
        }
        let battery = Battery {
            voltage_dv: (voltage_v * 10.0 + 0.5).clamp(0.0, 65_535.0) as u16,
            current_da: (current_a * 10.0 + 0.5).clamp(0.0, 65_535.0) as u16,
            capacity_used_mah: 0,
            remaining_percent: 0,
        };
        encode_battery(&battery, out).ok()
    }

    fn stats(&mut self, stats: &Stats) {
        crate::station::station_heartbeat(stats.last_gcs_heartbeat_us, stats.last_gcs_heartbeat_sender);
        if let Some((sys, comp)) = stats.last_gcs_heartbeat_sender
            && self.gcs_seen.first((sys, comp))
        {
            crate::text_fmt(
                mavlink_device::dialect::MavSeverity::MAV_SEVERITY_INFO,
                format_args!("GCS HB {},{}", sys, comp),
            );
        }
        if let Some(t) = stats.last_gcs_heartbeat_us
            && self.gcs_hb_us != Some(t)
        {
            if self.gcs_hb_us.is_none_or(|prev| t.saturating_sub(prev) > crate::logdl::GCS_TIMEOUT_US) {
                crate::flight::announce_identity();
            }
            self.gcs_hb_us = Some(t);
        }
        let before = SHARED.lock(|s| {
            let mut s = s.borrow_mut();
            let before = s.mode();
            if locked(Some(stats.mode)) {
                s.ever_locked = true;
            } else if locked(before) {
                s.lock_losses = s.lock_losses.saturating_add(1);
            }
            s.stats = Some(*stats);
            before
        });
        if before == Some(Mode::Mavlink) && stats.mode != Mode::Mavlink {
            crate::actions::link_lost(crate::LINK_RADIO as u8);
            crate::mission::link_down(fw_core::mission::Link::Radio);
        }
    }

    fn mavlink(&mut self, msg: mavlink_device::Incoming<'_>) {
        crate::mission::message(fw_core::mission::Link::Radio, msg);
    }
}

struct CountingUart {
    uart: BufferedUart,
    baud: u32,
}

impl ErrorType for CountingUart {
    type Error = uart::Error;
}

impl Read for CountingUart {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, uart::Error> {
        let r = self.uart.read(buf).await;
        if let Ok(n) = r {
            RX_BYTES.fetch_add(n as u32, Ordering::Relaxed);
        }
        r
    }
}

impl Write for CountingUart {
    async fn write(&mut self, buf: &[u8]) -> Result<usize, uart::Error> {
        let r = self.uart.write(buf).await;
        if let Ok(n) = r {
            let counter = if self.baud == MAVLINK_BAUD {
                &TX_MAV
            } else {
                &TX_CRSF
            };
            counter.fetch_add(n as u32, Ordering::Relaxed);
        }
        r
    }

    async fn flush(&mut self) -> Result<(), uart::Error> {
        self.uart.flush().await
    }
}

impl SetBaud for CountingUart {
    fn set_baud(&mut self, baud: u32) {
        self.uart.set_baud(baud);
        self.baud = baud;
        BAUD_CHANGES.fetch_add(1, Ordering::Relaxed);
    }
}

impl TxBusy for CountingUart {
    fn tx_busy(&self) -> bool {
        self.uart.tx_busy()
    }
}

struct RadioBoard {
    cursor: usize,
    last_out_of_turn: bool,
    sent_state: [Option<u8>; crate::ROWS],
}

impl Telemetry for RadioBoard {
    fn sample(&mut self, message_id: u32, now_us: u64, out: &mut Outgoing<'_>) -> bool {
        match message_id {
            SYS_STATUS_ID => crate::push_sys_status(now_us, out),
            BATTERY_STATUS_ID => crate::push_battery_status(now_us, out),
            GPS_RAW_INT_ID => crate::push_gps_raw_int(now_us, out),
            HIGHRES_IMU_ID => crate::push_highres_imu(now_us, out),
            SCALED_IMU2_ID => crate::push_scaled_imu2(now_us, out),
            SCALED_PRESSURE_ID => crate::push_scaled_pressure(now_us, out),
            HOME_POSITION_ID => crate::push_home_position(out),
            crate::mission::SLOT_ID => crate::mission::sample(fw_core::mission::Link::Radio, now_us, out),
            DEVICE_STATUS_ID => {
                let messages: [Option<MARV_DEVICE_STATUS_DATA>; crate::ROWS] =
                    core::array::from_fn(|i| crate::device_message(i, now_us));
                let changed = messages.iter().zip(self.sent_state.iter()).position(
                    |(m, sent)| matches!((m, sent), (Some(m), Some(s)) if m.state as u8 != *s),
                );
                let (i, cursor, out_of_turn) =
                    fw_core::rc::pick_row(changed, self.cursor, crate::ROWS, self.last_out_of_turn);
                self.cursor = cursor;
                self.last_out_of_turn = out_of_turn;
                let Some(Some(message)) = messages.get(i) else {
                    return false;
                };
                if let Some(sent) = self.sent_state.get_mut(i) {
                    *sent = Some(message.state as u8);
                }
                out.push(message).is_ok()
            }
            _ => false,
        }
    }

    fn status(&mut self, now_us: u64) -> Option<MavState> {
        Some(crate::heartbeat_state(now_us))
    }

    fn texts(&mut self, _now_us: u64, out: &mut Texts<'_>) {
        if let Some((severity, text)) = crate::take_text(crate::LINK_RADIO) {
            defmt::info!("[INFO] text to the radio: {=str}", text.as_str());
            let _ = out.push(severity, text.as_str());
        }
    }

    fn command(&mut self, req: &CommandRequest, now_us: u64) -> CommandOutcome {
        crate::actions::command(req, crate::LINK_RADIO as u8, now_us / 1000)
    }

    fn command_deferrable(&mut self, req: &CommandRequest, now_us: u64) -> Option<CommandOutcome> {
        crate::actions::command_deferrable(req, crate::LINK_RADIO as u8, now_us / 1000)
    }

    fn custom_mode(&mut self, _now_us: u64) -> u32 {
        crate::station::custom_mode()
    }

    fn acks(&mut self, now_us: u64) -> Option<LateAck> {
        crate::actions::next_ack(crate::LINK_RADIO as u8, now_us / 1000)
    }
}

const RADIO_NODE: NodeConfig = match NodeConfig::new(fw_core::mission::VEHICLE_SYSTEM, fw_core::mission::VEHICLE_COMPONENT).with_accept_list(&crate::mission::ACCEPT) {
    Ok(config) => config,
    Err(_) => panic!("accept list too long"),
};

static EXECUTOR_RC: InterruptExecutor = InterruptExecutor::new();

#[cortex_m_rt::interrupt]
unsafe fn SWI_IRQ_0() {
    // SAFETY: MARV-S-001
    unsafe { EXECUTOR_RC.on_interrupt() }
}

pub fn start(uart0: Peri<'static, UART0>, tx: Peri<'static, PIN_14>, rx: Peri<'static, PIN_17>) {
    crate::edge::set_core0_level(interrupt::SWI_IRQ_0);
    let spawner = EXECUTOR_RC.start(interrupt::SWI_IRQ_0);
    spawner.spawn(defmt::unwrap!(task(uart0, tx, rx)));
}

#[embassy_executor::task]
async fn task(
    uart0: Peri<'static, UART0>,
    tx: Peri<'static, PIN_14>,
    rx: Peri<'static, PIN_17>,
) -> ! {
    preempting(&crate::watchdog::RUNNING0, task::RC, rc_link(uart0, tx, rx)).await
}

async fn preempting<F: Future>(running: &AtomicU8, id: u8, fut: F) -> F::Output {
    let mut fut = pin!(fut);
    poll_fn(|cx| {
        let before = running.swap(id, Ordering::Relaxed);
        let poll = fut.as_mut().poll(cx);
        running.store(before, Ordering::Relaxed);
        poll
    })
    .await
}

async fn rc_link(
    uart0: Peri<'static, UART0>,
    tx: Peri<'static, PIN_14>,
    rx: Peri<'static, PIN_17>,
) -> ! {
    let mut cfg = uart::Config::default();
    cfg.baudrate = MAVLINK_BAUD;
    let uart = BufferedUart::new(
        uart0,
        tx,
        rx,
        Irqs,
        TX_BUF.init([0; RING_LEN]),
        RX_BUF.init([0; RING_LEN]),
        cfg,
    );
    pac::PADS_BANK0.gpio(RX_GPIO).modify(|w| w.set_pue(true));
    let pad = pac::PADS_BANK0.gpio(RX_GPIO).read();
    let level = (pac::SIO.gpio_in(0).read() >> RX_GPIO) & 1;
    defmt::info!(
        "[INFO] rc_link: UART0 BufferedUart (no DMA), TX GPIO14, RX GPIO17 pull-up {=bool} pull-down {=bool} level {=u32}; rings {=usize} B; SWI_IRQ_0 executor at NVIC priority {=u8:#04x}; radio node system 1 component 1, link 1",
        pad.pue(),
        pad.pde(),
        level,
        RING_LEN,
        cortex_m::peripheral::NVIC::get_priority(interrupt::SWI_IRQ_0)
    );
    let mut uart = CountingUart {
        uart,
        baud: MAVLINK_BAUD,
    };
    let slots = SLOTS.init(RADIO_STREAMS.map(|(message_id, interval)| {
        StreamSlot::new(Stream {
            message_id,
            default_interval_us: interval,
            min_interval_us: interval.unsigned_abs(),
        })
    }));
    let Ok(mut port) = RcPort::new(Config::new(), RADIO_NODE, slots) else {
        defmt::panic!("[FAIL] rc_link: port not built");
    };
    let mut params = crate::store::Store;
    let mut radio = RadioBoard {
        cursor: 0,
        last_out_of_turn: false,
        sent_state: [None; crate::ROWS],
    };
    let mut hooks = RcHooks {
        last_gps_us: None,
        last_gps_sent_us: None,
        flight: FLIGHT_RC.take_writer(),
        map: None,
        crsf_reports: 0,
        arm_on: false,
        marks: MarkTracker::new(),
        gcs_seen: SendersSeen::new(),
        gcs_hb_us: None,
    };
    loop {
        #[cfg(not(feature = "hil"))]
        let end = port
            .run(
                &mut uart,
                &mut Delay,
                crate::now_us,
                &mut params,
                &mut radio,
                &mut hooks,
            )
            .await;
        #[cfg(feature = "hil")]
        let end = {
            let cell = RefCell::new(&mut hooks);
            match embassy_futures::select::select(
                port.run(
                    &mut uart,
                    &mut Delay,
                    crate::now_us,
                    &mut params,
                    &mut radio,
                    &mut virtual_rc::Hooked(&cell),
                ),
                virtual_rc::feed(&cell),
            )
            .await
            {
                embassy_futures::select::Either::First(end) => end,
                embassy_futures::select::Either::Second(never) => match never {},
            }
        };
        let n = RESTARTS.fetch_add(1, Ordering::Relaxed) + 1;
        defmt::warn!(
            "[INFO] rc_link: run returned ({=str}), restart {=u32}",
            match end {
                rc_port::RunError::Write(_) => "write error",
                rc_port::RunError::WriteZero => "write zero",
                rc_port::RunError::EndOfStream => "end of stream",
            },
            n
        );
        Timer::after(Duration::from_millis(RESTART_MS)).await;
    }
}

pub fn stat(now: Instant) {
    static LAST: Mutex<CriticalSectionRawMutex, RefCell<(u32, u32, u64)>> =
        Mutex::new(RefCell::new((0, 0, 0)));
    let s = shared();
    let st = s.stats.unwrap_or_default();
    let now_us = now.as_micros();
    let v = s.verdict(now_us);
    let (sticks0, radio0, at0) = LAST.lock(|l| l.replace((st.sticks, st.radio_status, now_us)));
    let ms = (now_us.saturating_sub(at0) / 1000).max(1);
    let per_s = |n: u32| (u64::from(n) * 1000 / ms) as u32;
    let fresh = |t: u64| now_us.saturating_sub(t) < FRESH_US;
    let (lq, rssi_dbm) = match s.crsf_link {
        Some((l, t)) if fresh(t) => (
            i16::from(l.uplink_link_quality),
            -i16::from(l.uplink_rssi_1),
        ),
        _ => (-1, 0),
    };
    let (radio_rssi, txbuf) = match s.radio {
        Some((r, t)) if fresh(t) => (i16::from(r.rssi), i16::from(r.txbuf)),
        _ => (-1, -1),
    };
    defmt::info!(
        "[STAT] RC: {=str} for {=u64} ms, state {=str}, radio link {=str}, {=u32} stick/s, {=u32} radio-status/s, LQ {=i16} RSSI {=i16} dBm, radio rssi {=i16} txbuf {=i16}, slowdown {=u32} ms; CRC {=u32}, UART framing {=u32} parity {=u32} break {=u32} overrun {=u32} other {=u32}, garbage {=u32} B; locks lost {=u32}, mode changes {=u32}, baud changes {=u32}, run restarts {=u32}; sent CRSF {=u32} B MAVLink {=u32} B",
        match st.mode {
            Mode::Crsf => "Crsf",
            Mode::Mavlink => "Mavlink",
            _ => "Searching",
        },
        now_us.saturating_sub(st.mode_since_us) / 1000,
        crate::device::state_name(v.state),
        if v.link_up { "up" } else { "down" },
        per_s(st.sticks.wrapping_sub(sticks0)),
        per_s(st.radio_status.wrapping_sub(radio0)),
        lq,
        rssi_dbm,
        radio_rssi,
        txbuf,
        st.stream_slowdown_ms,
        st.crc_errors,
        st.uart_framing,
        st.uart_parity,
        st.uart_break,
        st.uart_overrun,
        st.uart_other,
        st.garbage_bytes,
        s.lock_losses,
        st.mode_changes,
        BAUD_CHANGES.load(Ordering::Relaxed),
        RESTARTS.load(Ordering::Relaxed),
        TX_CRSF.load(Ordering::Relaxed),
        TX_MAV.load(Ordering::Relaxed)
    );
}

#[cfg(feature = "hil")]
mod virtual_rc {
    use core::cell::RefCell;
    use core::convert::Infallible;

    use mavlink_device::Incoming;
    use rc_port::crsf_codec::MAX_FRAME_LEN;
    use rc_port::{Hooks, Report, Source, Stats, StickReport};

    use super::RcHooks;

    pub(super) struct Hooked<'a, 'b>(pub(super) &'a RefCell<&'b mut RcHooks>);

    impl Hooks for Hooked<'_, '_> {
        fn report(&mut self, report: Report) {
            if crate::hil::rc_fed() && matches!(report, Report::Sticks(_)) {
                return;
            }
            self.0.borrow_mut().report(report);
        }

        fn crsf_frame(&mut self, now_us: u64, out: &mut [u8; MAX_FRAME_LEN]) -> Option<usize> {
            self.0.borrow_mut().crsf_frame(now_us, out)
        }

        fn mavlink(&mut self, msg: Incoming<'_>) {
            self.0.borrow_mut().mavlink(msg);
        }

        fn stats(&mut self, stats: &Stats) {
            self.0.borrow_mut().stats(stats);
        }
    }

    pub(super) async fn feed(hooks: &RefCell<&mut RcHooks>) -> Infallible {
        let mut seq: u32 = 0;
        loop {
            let rc = crate::hil::RC.wait().await;
            seq = seq.wrapping_add(1);
            hooks.borrow_mut().report(Report::Sticks(StickReport {
                channels_us: rc.channels_us,
                source: Source::Mavlink {
                    system_id: fw_core::rc::RECEIVER_SYSTEM_ID,
                    component_id: fw_core::rc::RECEIVER_COMPONENT_ID,
                },
                at_us: crate::now_us(),
                seq,
            }));
        }
    }
}
