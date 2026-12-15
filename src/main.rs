#![no_std]
#![no_main]
#![recursion_limit = "256"]
#![deny(
    clippy::undocumented_unsafe_blocks,
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::unreachable,
    clippy::todo,
    clippy::unimplemented
)]

mod actions;
mod baro;
mod batt;
mod batt_fs;
mod busclear;
mod calibration;
mod device;
mod edge;
mod esc;
mod flight;
mod flight_latency;
mod gnss;
#[cfg(feature = "hil")]
mod hil;
mod i2cbus;
mod imu1;
mod imu2;
#[cfg(feature = "ctl-plantest")]
mod lab_link;
mod led;
mod logdl;
mod logger;
mod mag;
mod mission;
mod psram;
mod ram;
mod rawdl;
mod rc;
mod sd;
mod settings;
mod station;
mod step_profile;
mod store;
mod watchdog;
#[cfg(feature = "xip-park")]
mod xip_park;

use core::any::type_name;
use core::cell::{RefCell, UnsafeCell};
use core::fmt;
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, Ordering};

use defmt_rtt as _;
use device::{
    BARO, BATT, DEVICE_COUNT, DEVICES, Device, GNSS, IMU1, IMU2, MAG, Reading, Sample, Supervision,
    TextLine,
};
use embassy_executor::{Executor, Spawner};
use embassy_futures::select::{Either, select};
use embassy_rp::interrupt::{self, InterruptExt};
use embassy_rp::multicore::{Stack, spawn_core1};
use embassy_rp::peripherals::{DMA_CH0, DMA_CH1, DMA_CH2, DMA_CH3, DMA_CH5, USB};
use embassy_rp::usb::{Driver, InterruptHandler};
use embassy_rp::{bind_interrupts, dma};
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_time::{Duration, Instant, Ticker, Timer};
use embassy_usb::{Builder, Config as UsbConfig, UsbDevice};
use embedded_io_async::{ErrorType, Read, Write};
use fw_core::sample::{BaroReading, MagReading};
use fw_core::sys_status::{DeviceRow, sensor_masks, system_status};
use fw_core::text_ring::TextRing;
use fw_core::watchdog::task;
use fw_core::xcore::Kick;
use fw_flight::tagged;
use mavlink_device::dialect::{
    BATTERY_STATUS_DATA, HIGHRES_IMU_DATA, HOME_POSITION_DATA, HighresImuUpdatedFlags, MavSeverity, MavState, MavSysStatusSensor,
    RC_CHANNELS_DATA, SCALED_IMU2_DATA, SCALED_PRESSURE_DATA, SYS_STATUS_DATA,
};
use mavlink_device::marv::MARV_DEVICE_STATUS_DATA;
use mavlink_device::{
    CommandOutcome, CommandRequest, Config as NodeConfig, FRAME_BUF, LateAck, MAX_BATCH, Node,
    Outgoing, ParamStore, RunError, Stream, StreamSlot, Telemetry, Texts,
};
use panic_probe as _;
use static_cell::{ConstStaticCell, StaticCell};
use usb_cdc::UsbCdc;

bind_interrupts!(struct Irqs {
    USBCTRL_IRQ => InterruptHandler<USB>;
});

bind_interrupts!(pub struct DmaIrqs {
    DMA_IRQ_0 => dma::InterruptHandler<DMA_CH0>, dma::InterruptHandler<DMA_CH1>,
        dma::InterruptHandler<DMA_CH2>, dma::InterruptHandler<DMA_CH3>,
        dma::InterruptHandler<DMA_CH5>;
});

type UsbDriver = Driver<'static, USB>;

static PING: AtomicU32 = AtomicU32::new(0);
pub static PONG: AtomicU32 = AtomicU32::new(0);
static PONG_FRESH_MS: AtomicU32 = AtomicU32::new(0);
static HEARTBEAT_STATE: AtomicU8 = AtomicU8::new(u8::MAX);
static KICK: Kick = Kick::new();
static CORE1_ACTLR: AtomicU32 = AtomicU32::new(0);
static CORE1_ACTLR_READ: AtomicBool = AtomicBool::new(false);
static CORE1_DMA_IRQ0: AtomicU8 = AtomicU8::new(0);
pub static CORE1_DMA_IRQ1: AtomicU8 = AtomicU8::new(0);
static CORE1_PIO2_IRQ0: AtomicU8 = AtomicU8::new(0);
static CORE1_VTOR: AtomicU32 = AtomicU32::new(0);
static CORE1_EDGE: AtomicU32 = AtomicU32::new(0);
static CORE1_PRIORITIES: AtomicU32 = AtomicU32::new(0);

const CORE1_VECTORS: usize = 128;
#[repr(C, align(512))]
struct Vectors(UnsafeCell<[u32; CORE1_VECTORS]>);
// SAFETY: MARV-S-012
unsafe impl Sync for Vectors {}
static CORE1_VECTOR_TABLE: Vectors = Vectors(UnsafeCell::new([0; CORE1_VECTORS]));
static CORE0_VECTOR_TABLE: Vectors = Vectors(UnsafeCell::new([0; CORE1_VECTORS]));
static CORE0_VTOR: AtomicU32 = AtomicU32::new(0);

const CORE1_STACK_BYTES: usize = 20 * 1024;
static CORE1_STACK: ConstStaticCell<Stack<CORE1_STACK_BYTES>> = ConstStaticCell::new(Stack::new());
static EXECUTOR1: StaticCell<Executor> = StaticCell::new();

pub static BEAT0: AtomicU32 = AtomicU32::new(0);
static TX_BYTES: AtomicU32 = AtomicU32::new(0);
static TX_FRAMES: AtomicU32 = AtomicU32::new(0);
static RX_BYTES: AtomicU32 = AtomicU32::new(0);
static LINK_STATE: AtomicU8 = AtomicU8::new(LINK_DOWN);
const LINK_DOWN: u8 = 0;
const LINK_GATE: u8 = 1;
const LINK_RUN: u8 = 2;
const LINK_RAW: u8 = 3;
pub const LINK_USB: usize = 0;
pub const LINK_RADIO: usize = 1;
pub const LINK_LOG: usize = 2;
type Ring = TextRing<(MavSeverity, TextLine), 3, TEXTS_DEPTH>;
static TEXTS: Mutex<CriticalSectionRawMutex, RefCell<Ring>> = Mutex::new(RefCell::new(Ring::new()));
const TEXTS_DEPTH: usize = 8;
pub const ROWS: usize = DEVICE_COUNT + 2;

const KICK_PING: u8 = 1;
const EXTEXCLALL: u32 = 1 << 29;
const PONG_STALE: Duration = Duration::from_millis(200);
const SYS_STATUS_ID: u32 = 1;
const DEVICE_STATUS_ID: u32 = 42421;
const DEVICE_STATUS_INTERVAL_US: i32 = 1_000_000 / ROWS.div_ceil(MAX_BATCH) as i32;
const HIGHRES_IMU_ID: u32 = 105;
const SCALED_IMU2_ID: u32 = 116;
const STANDARD_GRAVITY: f32 = 9.80665;
const SCALED_PRESSURE_ID: u32 = 29;
const VALUES_INTERVAL_US: i32 = 40_000;
const GPS_RAW_INT_ID: u32 = 24;
const GPS_INTERVAL_US: i32 = 1_000_000;
const HOME_POSITION_ID: u32 = 242;
const RC_CHANNELS_ID: u32 = 65;
const RC_CHANNELS_INTERVAL_US: i32 = 200_000;
const MANUAL_CONTROL_ID: u32 = 69;
const MANUAL_CONTROL_INTERVAL_US: i32 = 200_000;
const ESC_STATUS_ID: u32 = 291;
const ESC_STATUS_INTERVAL_US: i32 = 100_000;
const ESC_INFO_ID: u32 = 290;
const ESC_INFO_INTERVAL_US: i32 = 1_000_000;
const ATTITUDE_QUATERNION_ID: u32 = 31;
const LOCAL_POSITION_NED_ID: u32 = 32;
const ESTIMATOR_STATUS_ID: u32 = 230;
const NAV_INTERVAL_US: i32 = 100_000;
const GPS_STALE_US: u64 = 3_000_000;
const STALE_US: u64 = 1_000_000;
const _: () = assert!(STALE_US == fw_core::arming::BARO_STALE_US);
const _: () = assert!(fw_core::arming::BARO_FREE_MS * 1_000 >= fw_flight::gate::RESTART_WINDOW_US);
const TEXT_UP: &str = concat!("MARV V2 fw ", env!("CARGO_PKG_VERSION"), ": flight core up");

#[cfg_attr(
    feature = "ram-negative",
    unsafe(link_section = ".text.ram_negative"),
    inline(never)
)]
fn now_us() -> u64 {
    #[cfg(feature = "psram-negative")]
    let _ = psram::negative_touch();
    #[cfg(feature = "rodata-negative")]
    // SAFETY: MARV-S-013
    let _ = unsafe { core::ptr::addr_of!(embassy_rp::binary_info::MAPPING_TABLE).cast::<u32>().read_volatile() };
    Instant::now().as_micros()
}

fn read_actlr() -> u32 {
    // SAFETY: MARV-S-014
    unsafe { (*cortex_m::peripheral::ICB::PTR).actlr.read() }
}

fn check(pass: bool, what: &str, value: u32) {
    if pass {
        defmt::info!("[PASS] {=str} ({=u32:#010x})", what, value);
    } else {
        defmt::error!("[FAIL] {=str} ({=u32:#010x})", what, value);
    }
}

#[cfg(not(feature = "no-fbeat"))]
#[embassy_executor::task]
async fn fbeat() -> ! {
    tagged(
        &watchdog::RUNNING1,
        task::FBEAT,
        fw_flight::liveness(&KICK, &PING, &PONG),
    )
    .await
}

fn core1_main(
    imu1_parts: imu1::Parts,
    imu2_parts: imu2::Parts,
    esc_parts: esc::Parts,
    esc_test: fw_core::xcore::TripleReader<'static, fw_core::esc::TestCmd>,
    flight_rc: Option<fw_core::xcore::TripleReader<'static, fw_core::rc::RcSample>>,
    steer: Option<&'static mut crate::flight::BoardEst>,
) -> ! {
    let table = CORE1_VECTOR_TABLE.0.get() as u32;
    // SAFETY: MARV-S-015
    let vtor = unsafe {
        let scb = &*cortex_m::peripheral::SCB::PTR;
        scb.vtor.write(table);
        cortex_m::asm::dsb();
        cortex_m::asm::isb();
        scb.vtor.read()
    };
    CORE1_VTOR.store(vtor, Ordering::Release);
    CORE1_EDGE.store(edge::handler as *const () as usize as u32, Ordering::Release);
    edge::prioritise(&edge::CORE1_PRIORITIES);
    CORE1_ACTLR.store(read_actlr(), Ordering::Relaxed);
    CORE1_ACTLR_READ.store(true, Ordering::Release);
    let (imu1_period_us, imu2_period_us) = (imu1_parts.setup.period_us, imu2_parts.setup.period_us);
    let rate_p_lpf_hz = imu1_parts.rate_p_lpf_hz;
    let exchange_first = imu1_parts.exchange_first;
    let imu1 = imu1::adapter(imu1_parts);
    let imu2 = imu2::adapter(imu2_parts);
    let esc_sync = esc_parts.sync;
    #[cfg(any(not(feature = "hil"), feature = "hil-motor-negative"))]
    let esc_driver = esc::driver(esc_parts);
    #[cfg(all(feature = "hil", not(feature = "hil-motor-negative")))]
    let esc_driver = hil::Wire::new(esc_parts);
    let pio2_irq0 = if esc_driver.is_some() {
        1 + u8::from(interrupt::PIO2_IRQ_0.is_enabled())
    } else {
        3
    };
    CORE1_PIO2_IRQ0.store(pio2_irq0, Ordering::Release);
    CORE1_DMA_IRQ1.store(
        1 + u8::from(interrupt::DMA_IRQ_1.is_enabled()),
        Ordering::Release,
    );
    CORE1_PRIORITIES.store(edge::priorities(&edge::CORE1_PRIORITIES), Ordering::Release);
    let dma_on = interrupt::DMA_IRQ_0.is_enabled();
    CORE1_DMA_IRQ0.store(1 + u8::from(dma_on), Ordering::Release);
    let executor = EXECUTOR1.init(Executor::new());
    executor.run(|spawner| {
        #[cfg(not(feature = "no-fbeat"))]
        if let Ok(token) = fbeat() {
            spawner.spawn(token);
        }
        if let Ok(token) = imu1::task(imu1, imu1_period_us, rate_p_lpf_hz, exchange_first, flight_rc, steer) {
            spawner.spawn(token);
        }
        if let Ok(token) = imu2::task(imu2, imu2_period_us) {
            spawner.spawn(token);
        }
        if let Some(Ok(token)) = esc_driver.map(|driver| esc::task(driver, esc_test, esc_sync)) {
            spawner.spawn(token);
        }
    })
}

struct Counted<T>(T);

impl<T: ErrorType> ErrorType for Counted<T> {
    type Error = T::Error;
}

impl<T: Read> Read for Counted<T> {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, Self::Error> {
        let n = self.0.read(buf).await?;
        RX_BYTES.fetch_add(n as u32, Ordering::Relaxed);
        Ok(n)
    }
}

impl<T: Write> Write for Counted<T> {
    async fn write(&mut self, buf: &[u8]) -> Result<usize, Self::Error> {
        let n = self.0.write(buf).await?;
        TX_BYTES.fetch_add(n as u32, Ordering::Relaxed);
        Ok(n)
    }

    async fn flush(&mut self) -> Result<(), Self::Error> {
        self.0.flush().await
    }

    async fn write_all(&mut self, buf: &[u8]) -> Result<(), Self::Error> {
        self.0.write_all(buf).await?;
        TX_BYTES.fetch_add(buf.len() as u32, Ordering::Relaxed);
        TX_FRAMES.fetch_add(1, Ordering::Relaxed);
        Ok(())
    }
}

struct Board {
    cursor: usize,
    logs: logdl::Usb,
    raw: bool,
}

fn rows() -> [DeviceRow; ROWS] {
    let devices = DEVICES.map(Device::row);
    core::array::from_fn(|i| match devices.get(i) {
        Some(row) => *row,
        None if i == DEVICE_COUNT => rc::row(),
        None => esc::row(),
    })
}

pub fn device_message(i: usize, now_us: u64) -> Option<MARV_DEVICE_STATUS_DATA> {
    match DEVICES.get(i) {
        Some(dev) => Some(dev.message(now_us)),
        None if i == DEVICE_COUNT => Some(rc::message(now_us)),
        None => (i == DEVICE_COUNT + 1).then(|| esc::message(now_us)),
    }
}

pub fn push_gps_raw_int(now_us: u64, out: &mut Outgoing<'_>) -> bool {
    let Some(sample) = GNSS.latest.try_get() else {
        return false;
    };
    if now_us.saturating_sub(sample.t_us) >= GPS_STALE_US {
        return false;
    }
    gnss::raw_int(&sample.reading, sample.t_us).is_some_and(|message| out.push(&message).is_ok())
}

#[inline(never)]
pub fn push_home_position(out: &mut Outgoing<'_>) -> bool {
    let Some((home, origin)) = station::home() else {
        return false;
    };
    let [x, y] = home.ne_m;
    let p = fw_flight::eskf::geo_from_ned(&origin, [x, y, home.d_m]);
    out.push(&HOME_POSITION_DATA {
        latitude: p.lat_e7,
        longitude: p.lon_e7,
        altitude: p.alt_mm,
        x,
        y,
        z: home.d_m,
        q: [1.0, 0.0, 0.0, 0.0],
        approach_x: 0.0,
        approach_y: 0.0,
        approach_z: 0.0,
        time_usec: 0,
    })
    .is_ok()
}

pub fn heartbeat_state(now_us: u64) -> MavState {
    system_status(&rows(), now_us / 1000, calibration::calibrating())
}

pub fn push_sys_status(now_us: u64, out: &mut Outgoing<'_>) -> bool {
    let (voltage_battery, current_battery) = match BATT.latest.try_get() {
        Some(Sample {
            reading:
                Reading::Batt {
                    voltage_v,
                    current_a,
                },
            t_us,
            ..
        }) if now_us.saturating_sub(t_us) < STALE_US => (
            (voltage_v * 1000.0).clamp(0.0, 65_534.0) as u16,
            (current_a * 100.0).clamp(-32_768.0, 32_767.0) as i16,
        ),
        _ => (u16::MAX, -1),
    };
    let masks = sensor_masks(&rows());
    out.push(&SYS_STATUS_DATA {
        onboard_control_sensors_present: MavSysStatusSensor::from_bits_truncate(masks.present),
        onboard_control_sensors_enabled: MavSysStatusSensor::from_bits_truncate(masks.enabled),
        onboard_control_sensors_health: MavSysStatusSensor::from_bits_truncate(masks.health),
        voltage_battery,
        current_battery,
        battery_remaining: -1,
        ..SYS_STATUS_DATA::DEFAULT
    })
    .is_ok()
}

pub fn push_battery_status(now_us: u64, out: &mut Outgoing<'_>) -> bool {
    let (voltage_mv, current_battery) = match BATT.latest.try_get() {
        Some(Sample {
            reading:
                Reading::Batt {
                    voltage_v,
                    current_a,
                },
            t_us,
            ..
        }) if now_us.saturating_sub(t_us) < STALE_US => (
            (voltage_v * 1000.0).clamp(0.0, 65_534.0) as u16,
            (current_a * 100.0).clamp(-32_768.0, 32_767.0) as i16,
        ),
        _ => (u16::MAX, -1),
    };
    let mut voltages = [u16::MAX; 10];
    voltages[0] = voltage_mv;
    out.push(&BATTERY_STATUS_DATA {
        current_consumed: -1,
        energy_consumed: -1,
        temperature: i16::MAX,
        voltages,
        current_battery,
        battery_remaining: -1,
        ..BATTERY_STATUS_DATA::DEFAULT
    })
    .is_ok()
}

pub fn push_highres_imu(now_us: u64, out: &mut Outgoing<'_>) -> bool {
    let Some(sample) = IMU1.latest.try_get() else {
        return false;
    };
    let Reading::Imu {
        gyro_rads: [xgyro, ygyro, zgyro],
        accel_mps2: [xacc, yacc, zacc],
        temperature_c,
    } = sample.reading
    else {
        return false;
    };
    let fresh = |t_us: u64| now_us.saturating_sub(t_us) < STALE_US;
    let (imu_values, imu_flags) = if fresh(sample.t_us) {
        (
            [xacc, yacc, zacc, xgyro, ygyro, zgyro, temperature_c],
            HighresImuUpdatedFlags::HIGHRES_IMU_UPDATED_XACC
                | HighresImuUpdatedFlags::HIGHRES_IMU_UPDATED_YACC
                | HighresImuUpdatedFlags::HIGHRES_IMU_UPDATED_ZACC
                | HighresImuUpdatedFlags::HIGHRES_IMU_UPDATED_XGYRO
                | HighresImuUpdatedFlags::HIGHRES_IMU_UPDATED_YGYRO
                | HighresImuUpdatedFlags::HIGHRES_IMU_UPDATED_ZGYRO
                | HighresImuUpdatedFlags::HIGHRES_IMU_UPDATED_TEMPERATURE,
        )
    } else {
        ([f32::NAN; 7], HighresImuUpdatedFlags::empty())
    };
    let [xacc, yacc, zacc, xgyro, ygyro, zgyro, temperature_c] = imu_values;
    let (mag, mag_flags) = match MAG.latest.try_get() {
        Some(Sample {
            reading:
                Reading::Mag {
                    reading:
                        MagReading {
                            field_ut: [x, y, z],
                            ..
                        },
                    ..
                },
            t_us,
            ..
        }) if fresh(t_us) => (
            [x / 100.0, y / 100.0, z / 100.0],
            HighresImuUpdatedFlags::HIGHRES_IMU_UPDATED_XMAG
                | HighresImuUpdatedFlags::HIGHRES_IMU_UPDATED_YMAG
                | HighresImuUpdatedFlags::HIGHRES_IMU_UPDATED_ZMAG,
        ),
        _ => ([f32::NAN; 3], HighresImuUpdatedFlags::empty()),
    };
    out.push(&HIGHRES_IMU_DATA {
        time_usec: sample.t_us,
        xacc,
        yacc,
        zacc,
        xgyro,
        ygyro,
        zgyro,
        xmag: mag[0],
        ymag: mag[1],
        zmag: mag[2],
        abs_pressure: f32::NAN,
        diff_pressure: f32::NAN,
        pressure_alt: f32::NAN,
        temperature: temperature_c,
        fields_updated: imu_flags | mag_flags,
        id: 0,
    })
    .is_ok()
}

pub fn push_scaled_imu2(now_us: u64, out: &mut Outgoing<'_>) -> bool {
    let Some(sample) = IMU2.latest.try_get() else {
        return false;
    };
    let Reading::Imu {
        gyro_rads: [xgyro, ygyro, zgyro],
        accel_mps2: [xacc, yacc, zacc],
        temperature_c,
    } = sample.reading
    else {
        return false;
    };
    if now_us.saturating_sub(sample.t_us) >= STALE_US {
        return false;
    }
    let mg = |a: f32| (a * (1000.0 / STANDARD_GRAVITY)) as i16;
    let mrads = |w: f32| (w * 1000.0) as i16;
    let temperature = match (temperature_c * 100.0) as i16 {
        0 => 1,
        t => t,
    };
    out.push(&SCALED_IMU2_DATA {
        time_boot_ms: u32::try_from(sample.t_us / 1000).unwrap_or(u32::MAX),
        xacc: mg(xacc),
        yacc: mg(yacc),
        zacc: mg(zacc),
        xgyro: mrads(xgyro),
        ygyro: mrads(ygyro),
        zgyro: mrads(zgyro),
        xmag: 0,
        ymag: 0,
        zmag: 0,
        temperature,
    })
    .is_ok()
}

pub fn push_scaled_pressure(now_us: u64, out: &mut Outgoing<'_>) -> bool {
    let Some(sample) = BARO.latest.try_get() else {
        return false;
    };
    let Reading::Baro(BaroReading {
        pressure_pa,
        temperature_c,
    }) = sample.reading
    else {
        return false;
    };
    if now_us.saturating_sub(sample.t_us) >= STALE_US {
        return false;
    }
    out.push(&SCALED_PRESSURE_DATA {
        time_boot_ms: u32::try_from(sample.t_us / 1000).unwrap_or(u32::MAX),
        press_abs: pressure_pa / 100.0,
        press_diff: 0.0,
        temperature: (temperature_c * 100.0) as i16,
        temperature_press_diff: 0,
    })
    .is_ok()
}

impl Telemetry for Board {
    fn sample(&mut self, message_id: u32, now_us: u64, out: &mut Outgoing<'_>) -> bool {
        if message_id == HIGHRES_IMU_ID {
            return push_highres_imu(now_us, out);
        }
        if message_id == SCALED_IMU2_ID {
            return push_scaled_imu2(now_us, out);
        }
        if message_id == SCALED_PRESSURE_ID {
            return push_scaled_pressure(now_us, out);
        }
        if message_id == GPS_RAW_INT_ID {
            return push_gps_raw_int(now_us, out);
        }
        if message_id == HOME_POSITION_ID {
            return push_home_position(out);
        }
        if message_id == RC_CHANNELS_ID {
            return rc::rc_channels(now_us).is_some_and(|m: RC_CHANNELS_DATA| out.push(&m).is_ok());
        }
        if message_id == MANUAL_CONTROL_ID {
            return rc::manual_control(now_us).is_some_and(|m| out.push(&m).is_ok());
        }
        if message_id == ESC_STATUS_ID {
            return esc::esc_status(now_us).is_some_and(|m| out.push(&m).is_ok());
        }
        if message_id == ESC_INFO_ID {
            return esc::esc_info(now_us).is_some_and(|m| out.push(&m).is_ok());
        }
        if message_id == ATTITUDE_QUATERNION_ID {
            return flight::push_attitude_quaternion(now_us, out);
        }
        if message_id == LOCAL_POSITION_NED_ID {
            return flight::push_local_position_ned(now_us, out);
        }
        if message_id == ESTIMATOR_STATUS_ID {
            return flight::push_estimator_status(now_us, out);
        }
        if message_id == logdl::LOG_DATA_ID {
            return self.logs.sample(out);
        }
        if message_id == mission::SLOT_ID {
            return mission::sample(fw_core::mission::Link::Usb, now_us, out);
        }
        if message_id == DEVICE_STATUS_ID {
            let mut sent = false;
            for _ in 0..ROWS.min(MAX_BATCH) {
                if self.cursor >= ROWS {
                    self.cursor = 0;
                }
                let Some(message) = device_message(self.cursor, now_us) else {
                    break;
                };
                self.cursor += 1;
                sent |= out.push(&message).is_ok();
            }
            return sent;
        }
        if message_id != SYS_STATUS_ID {
            return false;
        }
        push_sys_status(now_us, out)
    }

    fn status(&mut self, now_us: u64) -> Option<MavState> {
        let state = heartbeat_state(now_us);
        if HEARTBEAT_STATE.swap(state as u8, Ordering::Relaxed) != state as u8 {
            defmt::info!(
                "[INFO] HEARTBEAT system_status {=str}",
                match state {
                    MavState::MAV_STATE_CALIBRATING => "CALIBRATING",
                    MavState::MAV_STATE_STANDBY => "STANDBY",
                    _ => "other",
                }
            );
        }
        Some(state)
    }

    fn texts(&mut self, _now_us: u64, out: &mut Texts<'_>) {
        if let Some((severity, text)) = take_text(LINK_USB) {
            defmt::info!("[INFO] text to the link: {=str}", text.as_str());
            let _ = out.push(severity, text.as_str());
        }
    }

    fn command(&mut self, req: &CommandRequest, now_us: u64) -> CommandOutcome {
        actions::command(req, LINK_USB as u8, now_us / 1000)
    }

    fn command_deferrable(&mut self, req: &CommandRequest, now_us: u64) -> Option<CommandOutcome> {
        if req.command == rawdl::COMMAND {
            let outcome = rawdl::command(req);
            self.raw = outcome.result == mavlink_device::marv::MavResult::MAV_RESULT_ACCEPTED;
            return Some(outcome);
        }
        actions::command_deferrable(req, LINK_USB as u8, now_us / 1000)
    }

    fn custom_mode(&mut self, _now_us: u64) -> u32 {
        station::custom_mode()
    }

    fn acks(&mut self, now_us: u64) -> Option<LateAck> {
        actions::next_ack(LINK_USB as u8, now_us / 1000)
    }
}

fn texts_pending(link: usize) -> bool {
    TEXTS.lock(|r| r.borrow().pending(link))
}

fn take_text(link: usize) -> Option<(MavSeverity, TextLine)> {
    TEXTS.lock(|r| r.borrow_mut().pop(link))
}

fn text_sticky(severity: MavSeverity, text: &str) {
    let line = TextLine::new(format_args!("{}", text));
    if !TEXTS.lock(|r| r.borrow_mut().push_sticky((severity, line))) {
        text_fmt(severity, format_args!("{}", text));
    }
}

fn text(severity: MavSeverity, text: &str) {
    text_fmt(severity, format_args!("{}", text));
}

fn text_fmt(severity: MavSeverity, args: fmt::Arguments<'_>) {
    let line = TextLine::new(args);
    let losers = TEXTS.lock(|r| r.borrow_mut().push((severity, line)));
    if losers > 0 {
        defmt::warn!(
            "[INFO] text ring: the oldest unread text dropped for {=usize} link(s)",
            losers
        );
    }
}

async fn start_gate(
    rx: &mut impl Read,
    link: &usb_cdc::Link<'_>,
    node: &mut Node<'_>,
    params: &mut impl ParamStore,
) -> bool {
    let begun = Instant::now();
    let mut dtr_since: Option<Instant> = None;
    let mut buf = [0u8; 64];
    loop {
        match select(rx.read(&mut buf), Timer::after(Duration::from_millis(5))).await {
            Either::First(Ok(n)) if n > 0 => {
                if let Some(bytes) = buf.get(..n) {
                    node.receive(bytes, now_us(), params);
                }
            }
            Either::First(_) => return false,
            Either::Second(()) => {}
        }
        let now = Instant::now();
        let gcs = node.gcs_present(now.as_micros());
        if link.dtr() {
            dtr_since.get_or_insert(now);
        } else {
            dtr_since = None;
        }
        let dtr_held = dtr_since.is_some_and(|t| (now - t) >= Duration::from_millis(100));
        if gcs || dtr_held {
            defmt::info!(
                "[INFO] usb_link: gate open by {=str} after {=u64} ms",
                if gcs { "HEARTBEAT" } else { "DTR" },
                (now - begun).as_millis()
            );
            return true;
        }
    }
}

#[embassy_executor::task]
async fn usb_device(mut device: UsbDevice<'static, UsbDriver>) -> ! {
    tagged(&watchdog::RUNNING0, task::USB, device.run()).await
}

#[embassy_executor::task]
async fn usb_link(
    tx: usb_cdc::Tx<'static, UsbDriver>,
    rx: usb_cdc::Rx<'static, UsbDriver>,
    link: usb_cdc::Link<'static>,
) -> ! {
    tagged(&watchdog::RUNNING0, task::LINK, link_loop(tx, rx, link)).await
}

async fn link_loop(
    tx: usb_cdc::Tx<'static, UsbDriver>,
    rx: usb_cdc::Rx<'static, UsbDriver>,
    link: usb_cdc::Link<'static>,
) -> ! {
    let (mut tx, mut rx) = (Counted(tx), Counted(rx));
    let mut slots = [
        StreamSlot::new(Stream {
            message_id: SYS_STATUS_ID,
            default_interval_us: 1_000_000,
            min_interval_us: 100_000,
        }),
        StreamSlot::new(Stream {
            message_id: DEVICE_STATUS_ID,
            default_interval_us: DEVICE_STATUS_INTERVAL_US,
            min_interval_us: 100_000,
        }),
        StreamSlot::new(Stream {
            message_id: HIGHRES_IMU_ID,
            default_interval_us: VALUES_INTERVAL_US,
            min_interval_us: 5_000,
        }),
        StreamSlot::new(Stream {
            message_id: SCALED_IMU2_ID,
            default_interval_us: VALUES_INTERVAL_US,
            min_interval_us: 5_000,
        }),
        StreamSlot::new(Stream {
            message_id: SCALED_PRESSURE_ID,
            default_interval_us: VALUES_INTERVAL_US,
            min_interval_us: 20_000,
        }),
        StreamSlot::new(Stream {
            message_id: GPS_RAW_INT_ID,
            default_interval_us: GPS_INTERVAL_US,
            min_interval_us: 100_000,
        }),
        StreamSlot::new(Stream {
            message_id: HOME_POSITION_ID,
            default_interval_us: GPS_INTERVAL_US,
            min_interval_us: 100_000,
        }),
        StreamSlot::new(Stream {
            message_id: RC_CHANNELS_ID,
            default_interval_us: RC_CHANNELS_INTERVAL_US,
            min_interval_us: 20_000,
        }),
        StreamSlot::new(Stream {
            message_id: MANUAL_CONTROL_ID,
            default_interval_us: MANUAL_CONTROL_INTERVAL_US,
            min_interval_us: 20_000,
        }),
        StreamSlot::new(Stream {
            message_id: ESC_STATUS_ID,
            default_interval_us: ESC_STATUS_INTERVAL_US,
            min_interval_us: 20_000,
        }),
        StreamSlot::new(Stream {
            message_id: ESC_INFO_ID,
            default_interval_us: ESC_INFO_INTERVAL_US,
            min_interval_us: 100_000,
        }),
        StreamSlot::new(Stream {
            message_id: ATTITUDE_QUATERNION_ID,
            default_interval_us: NAV_INTERVAL_US,
            min_interval_us: 20_000,
        }),
        StreamSlot::new(Stream {
            message_id: LOCAL_POSITION_NED_ID,
            default_interval_us: NAV_INTERVAL_US,
            min_interval_us: 20_000,
        }),
        StreamSlot::new(Stream {
            message_id: ESTIMATOR_STATUS_ID,
            default_interval_us: NAV_INTERVAL_US,
            min_interval_us: 20_000,
        }),
        StreamSlot::new(Stream {
            message_id: logdl::LOG_DATA_ID,
            default_interval_us: logdl::INTERVAL_US,
            min_interval_us: logdl::INTERVAL_US as u32,
        }),
        StreamSlot::new(Stream {
            message_id: mission::SLOT_ID,
            default_interval_us: mission::USB_INTERVAL_US,
            min_interval_us: mission::USB_INTERVAL_US as u32,
        }),
    ];
    let mut node = Node::new(USB_NODE, &mut slots);
    let mut params = store::Store;
    let mut board = Board {
        cursor: 0,
        logs: logdl::Usb::new(fw_core::mission::VEHICLE_SYSTEM, fw_core::mission::VEHICLE_COMPONENT),
        raw: false,
    };
    loop {
        LINK_STATE.store(LINK_DOWN, Ordering::Relaxed);
        link.wait_up().await;
        LINK_STATE.store(LINK_GATE, Ordering::Relaxed);
        if !start_gate(&mut rx, &link, &mut node, &mut params).await {
            node.on_link_down();
            actions::link_lost(LINK_USB as u8);
            mission::link_down(fw_core::mission::Link::Usb);
            continue;
        }
        LINK_STATE.store(LINK_RUN, Ordering::Relaxed);
        flight::announce_identity();
        let end = match drive(&mut node, &mut rx, &mut tx, &mut params, &mut board).await {
            Ok(()) => {
                board.raw = false;
                board.logs.stop();
                node.on_link_down();
                actions::link_lost(LINK_USB as u8);
                mission::link_down(fw_core::mission::Link::Usb);
                LINK_STATE.store(LINK_RAW, Ordering::Relaxed);
                rawdl::serve(&mut rx, &mut tx, board.logs.consumer()).await;
                continue;
            }
            Err(end) => end,
        };
        if core::mem::take(&mut board.raw) {
            rawdl::abort();
        }
        let why = match end {
            RunError::Read(_) => "read error",
            RunError::Write(_) => "write error",
            RunError::EndOfStream => "end of stream",
        };
        defmt::info!(
            "[INFO] usb_link: node stopped ({=str}): {}",
            why,
            node.stats()
        );
        node.on_link_down();
        board.logs.stop();
        actions::link_lost(LINK_USB as u8);
        mission::link_down(fw_core::mission::Link::Usb);
    }
}

const USB_ACCEPT: [(u32, u8); logdl::ACCEPT.len() + mission::ACCEPT.len()] = {
    let mut list = [(0, 0); logdl::ACCEPT.len() + mission::ACCEPT.len()];
    let mut i = 0;
    while i < logdl::ACCEPT.len() {
        list[i] = logdl::ACCEPT[i];
        i += 1;
    }
    let mut j = 0;
    while j < mission::ACCEPT.len() {
        list[logdl::ACCEPT.len() + j] = mission::ACCEPT[j];
        j += 1;
    }
    list
};

const USB_NODE: NodeConfig = match NodeConfig::new(fw_core::mission::VEHICLE_SYSTEM, fw_core::mission::VEHICLE_COMPONENT)
    .with_gcs_timeout_us(logdl::GCS_TIMEOUT_US)
    .with_accept_list(&USB_ACCEPT)
{
    Ok(config) => config,
    Err(_) => panic!("accept list too long"),
};
const READ_BUF: usize = 64;
const MAX_WAIT_US: u64 = 100_000;

async fn drive<R: Read, W: Write>(
    node: &mut Node<'_>,
    rx: &mut R,
    tx: &mut W,
    params: &mut store::Store,
    board: &mut Board,
) -> Result<(), RunError<R::Error, W::Error>> {
    let mut frame = [0u8; FRAME_BUF];
    let mut buf = [0u8; READ_BUF];
    loop {
        while let Some(n) = node.poll_transmit(now_us(), &*params, board, &mut frame) {
            let Some(bytes) = frame.get(..n) else {
                continue;
            };
            if let Err(e) = tx.write_all(bytes).await {
                return Err(RunError::Write(e));
            }
            if board.raw && rawdl::is_ack(bytes) {
                return Ok(());
            }
        }
        if board.raw {
            return Ok(());
        }
        if !node.gcs_present(now_us()) {
            board.logs.stop();
        }
        let wait_us = (node.next_deadline_us().saturating_sub(now_us())).clamp(1, MAX_WAIT_US);
        let wait_us = u32::try_from(wait_us).unwrap_or(u32::MAX);
        match select(rx.read(&mut buf), Timer::after_micros(u64::from(wait_us))).await {
            Either::Second(()) => {}
            Either::First(Err(e)) => return Err(RunError::Read(e)),
            Either::First(Ok(0)) => return Err(RunError::EndOfStream),
            Either::First(Ok(n)) => {
                if let Some(bytes) = buf.get(..n) {
                    node.receive_with(bytes, now_us(), params, &mut |m| {
                        if !mission::message(fw_core::mission::Link::Usb, m) {
                            board.logs.message(m);
                        }
                    });
                }
            }
        }
    }
}

#[embassy_executor::task]
async fn supervisor() -> ! {
    tagged(&watchdog::RUNNING0, task::SUPERVISOR, supervise()).await
}

fn baro_healthy(now_us: u64) -> bool {
    let row = BARO.row();
    let newest = BARO.latest.try_get().and_then(|sample| match sample.reading {
        Reading::Baro(BaroReading { pressure_pa, .. }) => Some((sample.t_us, pressure_pa)),
        _ => None,
    });
    fw_core::arming::baro_healthy(row.state, row.stuck, newest, now_us)
}

async fn supervise() -> ! {
    let mut ticker = Ticker::every(Duration::from_millis(10));
    let mut tick: u32 = 0;
    let mut fresh_at = Instant::now();
    let mut max_age_us: u64 = 0;
    let mut first_ping_at: Option<Instant> = None;
    let mut checked = false;
    let mut up_sent = false;
    let mut answering = true;
    let mut devices = Supervision::new(Instant::now());
    let mut battery = batt_fs::Watch::new();
    let mut refusal_seen = [0u32; 2];
    let mut exc_seen = [0u32; 3];
    let mut gains_ratio_seen = 0u32;
    let (mut stalls_begun, mut stalls_ended) = (0, 0);
    let sd_required = store::log_arm_check();
    let mut sd_check = fw_core::arming::SdCheck::new();
    let mut baro_check = fw_core::arming::BaroCheck::new();
    loop {
        ticker.next().await;
        let now = Instant::now();
        watchdog::report(&mut stalls_begun, &mut stalls_ended);
        devices.tick(now);
        actions::tick(now.as_millis());
        actions::permit(
            now.as_millis(),
            IMU1.row().state,
            esc::row().state,
            baro_check.refuses(now.as_millis(), settings::HANDSHAKE.armed(), settings::HANDSHAKE.arms(), baro_healthy(now.as_micros())),
            sd_check.refuses(sd_required, device::SD.row().state),
        );
        esc::report();
        let ping = PING.load(Ordering::Relaxed);
        let pong = PONG.load(Ordering::Acquire);
        if pong == ping {
            fresh_at = now;
            PONG_FRESH_MS.store(now.as_millis() as u32, Ordering::Release);
        }
        let age = now - fresh_at;
        max_age_us = max_age_us.max(age.as_micros());

        if let Some(sent) = first_ping_at {
            if !checked && pong == ping {
                checked = true;
                defmt::info!(
                    "[PASS] PONG follows PING within 200 ms ({=u64} us)",
                    (now - sent).as_micros()
                );
            } else if !checked && now - sent > PONG_STALE {
                checked = true;
                defmt::error!("[FAIL] PONG follows PING within 200 ms (PONG {=u32})", pong);
            }
            if !up_sent && pong == ping {
                up_sent = true;
                text_fmt(
                    MavSeverity::MAV_SEVERITY_INFO,
                    format_args!("{}, reset: {}", TEXT_UP, watchdog::cause()),
                );
                flight::announce_identity();
            }
        }
        if answering && age > PONG_STALE {
            answering = false;
            defmt::warn!(
                "[INFO] flight core not answering (PONG age {=u64} ms)",
                age.as_millis()
            );
            text(
                MavSeverity::MAV_SEVERITY_WARNING,
                "flight core not answering",
            );
        } else if !answering && age <= PONG_STALE {
            answering = true;
            defmt::info!("[INFO] flight core answering");
            text(MavSeverity::MAV_SEVERITY_INFO, "flight core answering");
        }

        #[cfg(feature = "hil")]
        if tick.is_multiple_of(100) {
            hil::motor_path_idle();
        }
        #[cfg(feature = "hil")]
        hil::watch();
        if tick.is_multiple_of(10) {
            battery.tick(now.as_micros());
            flight::refusal_texts(&mut refusal_seen);
            flight::exc_texts(&mut exc_seen);
            flight::gains_ratio_text(&mut gains_ratio_seen);
            flight::hover_poll();
            PING.store(ping.wrapping_add(1), Ordering::Release);
            KICK.kick(KICK_PING);
            first_ping_at.get_or_insert(now);
        }
        if tick.is_multiple_of(1000) && tick > 0 {
            psram::periodic();
            if !cfg!(feature = "quiet-stat") {
                defmt::info!(
                    "[STAT] uptime {=u64} s, PONG age max {=u64} us, PING {=u32} PONG {=u32}, usb wrote {=u32} B {=u32} frames, read {=u32} B, link {=str}; log download: {=u32} transfers, {=u32} B sent, SD step max {=u32} us, piece or flush late max {=u32} us; psram {=str}, canary checks {=u32} failed {=u32}, remaps {=u32}, context violations {=u32}",
                    now.as_secs(),
                    max_age_us,
                    PING.load(Ordering::Relaxed),
                    pong,
                    TX_BYTES.load(Ordering::Relaxed),
                    TX_FRAMES.load(Ordering::Relaxed),
                    RX_BYTES.load(Ordering::Relaxed),
                    match LINK_STATE.load(Ordering::Relaxed) {
                        LINK_RUN => "up, node running",
                        LINK_GATE => "up, start gate closed",
                        LINK_RAW => "up, download mode",
                        _ => "down",
                    },
                    logdl::TRANSFERS.load(Ordering::Relaxed),
                    logdl::BYTES_SENT.load(Ordering::Relaxed),
                    logdl::STEP_MAX_US.load(Ordering::Relaxed),
                    logdl::LATE_MAX_US.load(Ordering::Relaxed),
                    psram::status_text(),
                    psram::checks(),
                    psram::check_fails(),
                    psram::remaps(),
                    psram::violations()
                );
            }
            devices.stat(now);
            edge::stat();
            gnss::clock_stat();
            gnss::epoch_stat();
            rc::stat(now);
            esc::stat(now);
            #[cfg(feature = "hil")]
            hil::stat();
            flight::stat();
            step_profile::stat();
            #[cfg(feature = "ctl-plantest")]
            lab_link::stat();
            flight::hover_retry();
            calibration::stat();
            watchdog::stat();
        }
        if mission::changed() {
            flight::push_gdn("mission changed");
        }
        tick = tick.wrapping_add(1);
    }
}

#[embassy_executor::task]
async fn beat0() -> ! {
    tagged(&watchdog::RUNNING0, task::BEAT, async {
        let mut ticker = Ticker::every(Duration::from_millis(50));
        loop {
            ticker.next().await;
            BEAT0.fetch_add(1, Ordering::Relaxed);
        }
    })
    .await
}

fn imu_setups() -> (
    fw_settings::imu::Imu1Setup,
    fw_settings::imu::Imu2Setup,
    fw_core::rotation::Rotation,
) {
    let board = store::board();
    defmt::info!(
        "[INFO] AHRS_ORIENTATION {=i32}, MAG_ORIENT {=i32} (until the next reboot for the first)",
        board.as_i32(),
        store::mag_frame().0.as_i32()
    );
    for n in 0..2usize {
        let (g, dps, hz) = store::imu_values(n).unwrap_or((0, 0, 0));
        defmt::info!(
            "[INFO] IMU{=usize}: {=i32} g, {=i32} dps, {=i32} Hz (until the next reboot)",
            n + 1,
            g,
            dps,
            hz
        );
    }
    let (Ok(setup1), Ok(setup2)) = (store::imu1_setup(), store::imu2_setup()) else {
        defmt::panic!("[FAIL] IMU setup refused after the boot reset");
    };
    device::IMU1.set_period_us(setup1.period_us);
    device::IMU2.set_period_us(setup2.period_us);
    (setup1.with_board(board), setup2.with_board(board), board)
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    defmt::unwrap!(embassy_rp::install_core0_stack_guard());
    watchdog::paint_core0();
    let p = embassy_rp::init(Default::default());
    watchdog::RUNNING0.store(task::MAIN, Ordering::Relaxed);
    #[cfg(feature = "lab-negative")]
    core::hint::black_box(
        <fw_flight::lab::Contract<fw_flight::mahony::Mahony> as fw_flight::gnc::Estimator>::update
            as fn(&mut fw_flight::lab::Contract<fw_flight::mahony::Mahony>, &fw_flight::gnc::Sensors) -> fw_flight::gnc::NavState,
    );
    let mut wd = embassy_rp::watchdog::Watchdog::new(p.WATCHDOG);
    watchdog::boot(&mut wd);
    #[cfg(not(feature = "no-fbeat"))]
    {
        wd.pause_on_debug(true);
        wd.start(Duration::from_millis(u64::from(
            fw_core::watchdog::PERIOD_MS,
        )));
        defmt::info!(
            "[INFO] watchdog started: {=u32} ms, paused while a core is halted by the debugger; the monitor on SWI_IRQ_1 feeds it while BEAT0 and PONG are younger than {=u32} ms",
            fw_core::watchdog::PERIOD_MS,
            fw_core::watchdog::STALL_MS
        );
    }
    #[cfg(feature = "no-fbeat")]
    defmt::info!(
        "[INFO] watchdog NOT started (no-fbeat: the flight core never answers, so it would reset the board in a loop); the monitor runs without effect and still carries out a reboot"
    );
    defmt::info!(
        "[INFO] MARV V2 fw {=str}: two cores",
        env!("CARGO_PKG_VERSION")
    );
    defmt::info!("[INFO] icm45686: {}", type_name::<icm45686::Info>());
    defmt::info!("[INFO] lsm6dsk320x: {}", type_name::<lsm6dsk320x::Info>());
    defmt::info!("[INFO] bmp581: {}", type_name::<bmp581::Info>());
    defmt::info!("[INFO] bmm350: {}", type_name::<bmm350::Info>());
    defmt::info!("[INFO] sam-m10q: {}", type_name::<sam_m10q::Config>());
    defmt::info!("[INFO] pio-sdmmc: {}", type_name::<pio_sdmmc::Config>());

    let actlr0 = read_actlr();
    check(
        actlr0 & EXTEXCLALL != 0,
        "EXTEXCLALL set on core 0, ACTLR",
        actlr0,
    );

    interrupt::DMA_IRQ_0.disable();
    let dma_irq0_on = interrupt::DMA_IRQ_0.is_enabled();
    check(
        !dma_irq0_on,
        "DMA_IRQ_0 not enabled on core 0, enabled",
        u32::from(dma_irq0_on),
    );

    store::init();
    settings::init(p.FLASH);
    settings::boot();
    let core0_stamp = store::core0_edge_stamp();
    edge::CORE0_STAMP.store(core0_stamp, Ordering::Relaxed);
    if core0_stamp {
        install_core0_vectors();
    }
    edge::prioritise_core0();
    let slow_edge_time = store::slow_edge_time();
    edge::SLOW_EDGE_TIME.store(slow_edge_time, Ordering::Relaxed);
    defmt::info!(
        "[INFO] SLOW_EDGE_TIME {=bool}: baro and mag samples timed {=str} (until the next reboot)",
        slow_edge_time,
        if slow_edge_time {
            "at their data-ready edge when core 0 stamped it clean and the read ended within 3/4 of a period of it, at the task wake otherwise"
        } else {
            "at the task wake"
        }
    );
    defmt::info!(
        "[INFO] CORE0_EDGE_STAMP {=bool}: baro GPIO21, mag GPIO4 and PPS GPIO5 edges {=str} (until the next reboot)",
        core0_stamp,
        if core0_stamp {
            "stamped by core 0's IO_IRQ_BANK0 handler at the top NVIC level (logged only), the receiver's timepulse and UBX-TIM-TP configured"
        } else {
            "not stamped, PPS timed at the task wake, no timepulse configuration"
        }
    );
    let gnss_epoch = store::gnss_epoch();
    gnss::EPOCH_ON.store(gnss_epoch, Ordering::Relaxed);
    defmt::info!(
        "[INFO] GNSS_EPOCH {=bool}: {=str}, GNSS delay {=u64} us (until the next reboot)",
        gnss_epoch,
        if gnss_epoch {
            "each fix to the flight core stamped at its epoch on the GPS clock plus the GNSS delay and held until then, at arrival while the clock is not locked or refuses the epoch"
        } else {
            "each fix to the flight core stamped at arrival"
        },
        fw_flight::tuning::Tuning::DEFAULT.nav_gps_delay_us
    );
    let (imu1_setup, imu2_setup, board) = imu_setups();
    calibration::init(board);
    flight::init_speed();
    flight::init_notch();
    flight::init_gdn();
    flight::init_gains();
    flight::init_exc();
    flight::init_hover();
    let [imu1_offsets, imu2_offsets] = calibration::readers();
    let stamp = store::edge_stamp();
    defmt::info!(
        "[INFO] IMU_EDGE_STAMP {=bool}: IMU1 and IMU2 samples timed at {=str} (until the next reboot)",
        stamp,
        if stamp { "the INT1 edge" } else { "the task wake" }
    );
    let rate_p_lpf_hz = store::rate_p_lpf_hz();
    defmt::info!(
        "[INFO] RATE_P_LPF_HZ {=f32}: rate P and I from {=str} (until the next reboot)",
        rate_p_lpf_hz,
        if rate_p_lpf_hz > 0.0 { "a PT1 of the bias-corrected gyro, once the flight step supplies it" } else { "the notched nav rates" }
    );
    let esc_sync = store::esc_sync();
    let exchange_first = store::esc_exchange_first();
    defmt::info!(
        "[INFO] ESC_SYNC {=bool}: DShot frames sent {=str} (until the next reboot)",
        esc_sync,
        if exchange_first {
            "after each flight step and before its logging, 2 ms fallback"
        } else if esc_sync {
            "after each flight step, 2 ms fallback"
        } else {
            "on a free 1 ms pace"
        }
    );
    #[cfg(feature = "fake-armed")]
    settings::fake_arm();
    psram::init(p.QMI_CS1, p.PIN_0);
    let imu1_parts = imu1::Parts {
        spi: p.SPI0,
        sck: p.PIN_18,
        mosi: p.PIN_19,
        miso: p.PIN_16,
        cs: p.PIN_20,
        int1: p.PIN_15,
        tx_dma: p.DMA_CH0,
        rx_dma: p.DMA_CH1,
        offsets: imu1_offsets,
        setup: imu1_setup,
        stamp,
        rate_p_lpf_hz,
        exchange_first,
    };
    let imu2_parts = imu2::Parts {
        spi: p.SPI1,
        sck: p.PIN_10,
        mosi: p.PIN_11,
        miso: p.PIN_8,
        cs: p.PIN_9,
        int1: p.PIN_7,
        tx_dma: p.DMA_CH2,
        rx_dma: p.DMA_CH3,
        offsets: imu2_offsets,
        setup: imu2_setup,
        stamp,
    };
    let esc_parts = esc::Parts {
        pio: p.PIO2,
        pin36: p.PIN_36,
        pin37: p.PIN_37,
        pin38: p.PIN_38,
        pin39: p.PIN_39,
        dma: p.DMA_CH5,
        clk_sys_hz: embassy_rp::clocks::clk_sys_freq(),
        sync: esc_sync,
    };
    let esc_test = esc::test_reader();
    actions::init_motor_test();
    let flight_rc = rc::FLIGHT_RC.take_reader();
    let steer = flight::board_est();
    unsafe extern "C" {
        static __vector_table: u32;
        static __vector_table_end: u32;
    }
    let vectors = &raw const __vector_table;
    let words = (&raw const __vector_table_end as usize - vectors as usize) / 4;
    defmt::assert!(words <= CORE1_VECTORS);
    // SAFETY: MARV-S-018
    unsafe {
        core::ptr::copy_nonoverlapping(vectors, CORE1_VECTOR_TABLE.0.get().cast::<u32>(), words);
    }
    // SAFETY: MARV-S-012
    let installed = unsafe { (*CORE1_VECTOR_TABLE.0.get()).get_mut(edge::VECTOR) }
        .map(|slot| *slot = edge::handler as *const () as usize as u32)
        .is_some();
    defmt::assert!(installed);
    let stack1 = CORE1_STACK.take();
    watchdog::paint_core1(&mut stack1.mem);
    spawn_core1(p.CORE1, stack1, move || {
        core1_main(
            imu1_parts,
            imu2_parts,
            esc_parts,
            esc_test,
            flight_rc,
            steer,
        )
    });

    let mut config = UsbConfig::new(0xc0de, 0xcafe);
    config.manufacturer = Some("MARV");
    config.product = Some("MARV V2 firmware");
    config.serial_number = Some("marv-v2-fw");
    config.max_power = 100;
    config.max_packet_size_0 = 64;

    static CONFIG_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static BOS_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static MSOS_DESC: StaticCell<[u8; 0]> = StaticCell::new();
    static CONTROL_BUF: StaticCell<[u8; 64]> = StaticCell::new();
    static STATE: StaticCell<usb_cdc::State<'static>> = StaticCell::new();

    let driver = Driver::new(p.USB, Irqs);
    let mut builder = Builder::new(
        driver,
        config,
        CONFIG_DESC.init([0; 256]),
        BOS_DESC.init([0; 256]),
        MSOS_DESC.init([]),
        CONTROL_BUF.init([0; 64]),
    );
    let cdc = UsbCdc::new(
        &mut builder,
        STATE.init(usb_cdc::State::new()),
        usb_cdc::Config::new(),
    );
    #[cfg(feature = "hil")]
    let hil_cdc = hil::cdc(&mut builder);
    let (tx, rx, link) = cdc.split();
    let device = builder.build();
    spawner.spawn(defmt::unwrap!(usb_device(device)));
    spawner.spawn(defmt::unwrap!(usb_link(tx, rx, link)));
    #[cfg(feature = "hil")]
    hil::spawn(spawner, hil_cdc);
    #[cfg(feature = "ctl-plantest")]
    spawner.spawn(defmt::unwrap!(lab_link::solver()));
    spawner.spawn(defmt::unwrap!(supervisor()));
    spawner.spawn(defmt::unwrap!(actions::flash_saver()));
    spawner.spawn(defmt::unwrap!(beat0()));
    spawner.spawn(defmt::unwrap!(led::task(p.PIO1, p.PIN_43)));
    spawner.spawn(defmt::unwrap!(baro::task(baro::adapter(
        p.I2C1, p.PIN_23, p.PIN_22, p.PIN_21
    ))));
    spawner.spawn(defmt::unwrap!(mag::task(mag::adapter(
        p.I2C0, p.PIN_13, p.PIN_12, p.PIN_4
    ))));
    spawner.spawn(defmt::unwrap!(gnss::task(gnss::adapter(
        p.UART1, p.PIN_24, p.PIN_25
    ))));
    spawner.spawn(defmt::unwrap!(gnss::pps_task(p.PIN_5)));
    spawner.spawn(defmt::unwrap!(batt::task(batt::adapter(
        p.ADC, p.PIN_41, p.PIN_42
    ))));
    rc::start(p.UART0, p.PIN_14, p.PIN_17);
    watchdog::start_monitor(wd);
    #[cfg(feature = "hang-flight")]
    spawner.spawn(defmt::unwrap!(watchdog::hang_flight_arm()));
    #[cfg(feature = "xip-park")]
    spawner.spawn(defmt::unwrap!(xip_park::task()));

    tagged(&watchdog::RUNNING0, task::MAIN, startup_checks()).await;
    spawner.spawn(defmt::unwrap!(logger::task()));
    spawner.spawn(defmt::unwrap!(sd::task(sd::Parts {
        pio: p.PIO0,
        dma: p.DMA_CH4,
        clk: p.PIN_32,
        cmd: p.PIN_33,
        dat0: p.PIN_28,
        dat1: p.PIN_29,
        dat2: p.PIN_30,
        dat3: p.PIN_31,
    })));
}

fn install_core0_vectors() {
    unsafe extern "C" {
        static __vector_table: u32;
        static __vector_table_end: u32;
    }
    let vectors = &raw const __vector_table;
    let words = (&raw const __vector_table_end as usize - vectors as usize) / 4;
    defmt::assert!(words <= CORE1_VECTORS);
    // SAFETY: MARV-S-045
    let installed = unsafe {
        core::ptr::copy_nonoverlapping(vectors, CORE0_VECTOR_TABLE.0.get().cast::<u32>(), words);
        (*CORE0_VECTOR_TABLE.0.get()).get_mut(edge::VECTOR)
    }
    .map(|slot| *slot = edge::handler0 as *const () as usize as u32)
    .is_some();
    defmt::assert!(installed);
    // SAFETY: MARV-S-046
    let vtor = unsafe {
        let scb = &*cortex_m::peripheral::SCB::PTR;
        scb.vtor.write(CORE0_VECTOR_TABLE.0.get() as u32);
        cortex_m::asm::dsb();
        cortex_m::asm::isb();
        scb.vtor.read()
    };
    CORE0_VTOR.store(vtor, Ordering::Release);
}

fn core0_checks() {
    let stamp = edge::CORE0_STAMP.load(Ordering::Relaxed);
    // SAFETY: MARV-S-046
    let vtor0 = unsafe { (*cortex_m::peripheral::SCB::PTR).vtor.read() };
    let table0 = CORE0_VECTOR_TABLE.0.get() as u32;
    check(
        if stamp { vtor0 == table0 && CORE0_VTOR.load(Ordering::Acquire) == table0 } else { vtor0 < 0x2000_0000 },
        "core 0 VTOR: its RAM vector table with CORE0_EDGE_STAMP 1, the flash table with 0",
        vtor0,
    );
    if stamp {
        // SAFETY: MARV-S-045
        let slot0 = unsafe { (*CORE0_VECTOR_TABLE.0.get()).get(edge::VECTOR).copied() };
        check(
            slot0 == Some(edge::handler0 as *const () as usize as u32),
            "core 0 IO_IRQ_BANK0 vector is the core-0 edge-stamp handler",
            slot0.unwrap_or(0),
        );
    }
    let level = cortex_m::peripheral::NVIC::get_priority(interrupt::IO_IRQ_BANK0);
    check(
        edge::core0_mismatches() == 0,
        "core 0 NVIC priorities as set (0 = every one of the 14 matches): CORE0_EDGE_STAMP 1 puts IO_IRQ_BANK0 at 0x00 and every other one 0x10 below today's (0x10, SWI_IRQ_1 0x50, SWI_IRQ_0 and DMA_IRQ_1 0xd0); 0 keeps today's, bit i = entry i of edge::CORE0_PRIORITIES differs",
        edge::core0_mismatches(),
    );
    check(
        level == edge::core0_level(interrupt::IO_IRQ_BANK0),
        "core 0 IO_IRQ_BANK0 NVIC priority byte (0x00 stamped, 0xc0 not)",
        u32::from(level),
    );
}

async fn startup_checks() {
    core0_checks();
    let started = Instant::now();
    while !CORE1_ACTLR_READ.load(Ordering::Acquire) && started.elapsed() < PONG_STALE {
        Timer::after(Duration::from_millis(1)).await;
    }
    let actlr1 = CORE1_ACTLR.load(Ordering::Relaxed);
    check(
        CORE1_ACTLR_READ.load(Ordering::Acquire) && actlr1 & EXTEXCLALL != 0,
        "EXTEXCLALL set on core 1, ACTLR",
        actlr1,
    );
    let vtor1 = CORE1_VTOR.load(Ordering::Acquire);
    check(
        vtor1 == CORE1_VECTOR_TABLE.0.get() as u32 && (0x2000_0000..0x2008_0000).contains(&vtor1),
        "core 1 VTOR is its RAM vector table",
        vtor1,
    );
    let edge1 = CORE1_EDGE.load(Ordering::Acquire);
    // SAFETY: MARV-S-012
    let slot1 = unsafe { (*CORE1_VECTOR_TABLE.0.get()).get(edge::VECTOR).copied() };
    check(
        edge1 != 0 && slot1 == Some(edge1),
        "core 1 IO_IRQ_BANK0 vector is the edge-stamp handler",
        slot1.unwrap_or(0),
    );
    let started = Instant::now();
    while CORE1_DMA_IRQ0.load(Ordering::Acquire) == 0 && started.elapsed() < PONG_STALE {
        Timer::after(Duration::from_millis(1)).await;
    }
    let dma1 = CORE1_DMA_IRQ0.load(Ordering::Acquire);
    check(
        dma1 == 2,
        "DMA_IRQ_0 enabled on core 1 after IMU1's and IMU2's SPI were built there (0 not read, 1 off, 2 on)",
        u32::from(dma1),
    );
    let priorities1 = CORE1_PRIORITIES.load(Ordering::Acquire);
    check(
        priorities1 == edge::expected(&edge::CORE1_PRIORITIES),
        "core 1 NVIC priorities, a byte each: IO_IRQ_BANK0 P0 (the highest), DMA_IRQ_0, SIO_IRQ_FIFO and PIO2_IRQ_0 P1",
        priorities1,
    );
    let dma0_on = interrupt::DMA_IRQ_0.is_enabled();
    check(
        !dma0_on,
        "DMA_IRQ_0 still not enabled on core 0 after core 1 started, enabled",
        u32::from(dma0_on),
    );
    let pio2_1 = CORE1_PIO2_IRQ0.load(Ordering::Acquire);
    #[cfg(not(feature = "hil"))]
    check(
        pio2_1 == 2,
        "PIO2_IRQ_0 enabled on core 1 after the ESC driver was built there (0 not read, 1 off, 2 on, 3 driver refused its parts)",
        u32::from(pio2_1),
    );
    #[cfg(feature = "hil")]
    check(
        pio2_1 == 1,
        "PIO2_IRQ_0 not enabled on core 1, HIL builds no ESC driver (0 not read, 1 off, 2 on, 3 driver refused its parts)",
        u32::from(pio2_1),
    );
    let pio2_0 = interrupt::PIO2_IRQ_0.is_enabled();
    check(
        !pio2_0,
        "PIO2_IRQ_0 not enabled on core 0, enabled",
        u32::from(pio2_0),
    );
    #[cfg(feature = "hil")]
    hil::boot_check();
    #[cfg(not(feature = "no-fbeat"))]
    {
        Timer::after(Duration::from_millis(500)).await;
        let feeds = watchdog::FEEDS.load(Ordering::Relaxed);
        check(
            feeds >= 3,
            "watchdog fed by its monitor (feeds by 500 ms after the checks above)",
            feeds,
        );
    }
}
