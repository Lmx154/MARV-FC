use core::sync::atomic::{AtomicU8, Ordering};

use embassy_rp::peripherals::{PIN_43, PIO1};
use embassy_rp::pio::{self, Pio};
use embassy_rp::{Peri, bind_interrupts};
use embassy_time::{Duration, Instant, Ticker};
use fw_core::health::State;
use fw_core::led::{Inputs, Led, Output, ROWS};
use fw_core::sample::GnssReading;
use fw_core::watchdog::task;
use fw_flight::tagged;
use mavlink_device::ParamValue;
use mavlink_device::marv::MarvDevice;
use ws2812c::pio::PioTransport;
use ws2812c::{Rgb, Ws2812c};

use crate::device::{BARO, BATT, GNSS, IMU1, IMU2, MAG, Reading, find};

bind_interrupts!(struct Irqs {
    PIO1_IRQ_0 => pio::InterruptHandler<PIO1>;
});

const TICK_MS: u64 = 20;
const LEVEL_EVERY: u32 = 13;
const GNSS_FRESH_US: u64 = 3_000_000;
const DEFAULT_LEVEL: i32 = 1;

const NONE: u8 = 0;
const GOOD: u8 = 1;
const BAD: u8 = 2;

static EVENT: AtomicU8 = AtomicU8::new(NONE);

pub fn event(good: bool) {
    EVENT.store(if good { GOOD } else { BAD }, Ordering::Relaxed);
}

fn level() -> i32 {
    crate::store::with(|p| match p.get_named(fw_settings::led::BRIGHT) {
        Some(ParamValue::I32(v)) => Some(v),
        _ => None,
    })
    .flatten()
    .unwrap_or(DEFAULT_LEVEL)
}

fn log_open() -> bool {
    crate::logger::OPEN.load(Ordering::Relaxed) != 0
}

fn inputs(now_us: u64, level: i32) -> Inputs {
    let sd = find(MarvDevice::MARV_DEVICE_SD).map_or(State::Absent, |d| d.row().state);
    let (esc_state, flight_spin) = crate::esc::led_inputs();
    let rows: [State; ROWS] = [
        IMU1.row().state,
        IMU2.row().state,
        BARO.row().state,
        MAG.row().state,
        GNSS.row().state,
        BATT.row().state,
        crate::rc::row().state,
        sd,
        esc_state,
    ];
    let gnss_fix = GNSS.latest.try_get().is_some_and(|s| {
        now_us.saturating_sub(s.t_us) < GNSS_FRESH_US
            && matches!(s.reading, Reading::Gnss(GnssReading { fix_type, .. }) if fix_type >= 3)
    });
    Inputs {
        rows,
        motor_spin: crate::actions::motor_spin() || flight_spin,
        calibrating: crate::calibration::calibrating(),
        log_open: log_open(),
        gnss_fix,
        level,
        battery: crate::batt_fs::level(),
    }
}

#[embassy_executor::task]
pub async fn task(pio: Peri<'static, PIO1>, pin: Peri<'static, PIN_43>) {
    tagged(&crate::watchdog::RUNNING0, task::LED, run(pio, pin)).await
}

async fn run(pio: Peri<'static, PIO1>, pin: Peri<'static, PIN_43>) {
    let Pio {
        mut common, sm1, ..
    } = Pio::new(pio, Irqs);
    let bus = match PioTransport::new(&mut common, sm1, pin) {
        Ok(bus) => bus,
        Err(e) => {
            defmt::warn!(
                "[INFO] LED: no PIO timing at this clock ({}): the status LED stays off",
                e
            );
            return;
        }
    };
    let mut strip = Ws2812c::new(bus);
    let mut led = Led::new();
    let mut shown: Option<Output> = None;
    let mut ticker = Ticker::every(Duration::from_millis(TICK_MS));
    let mut tick: u32 = 0;
    let mut level_now = DEFAULT_LEVEL;
    loop {
        if tick.is_multiple_of(LEVEL_EVERY) {
            level_now = level();
        }
        tick = tick.wrapping_add(1);
        match EVENT.swap(NONE, Ordering::Relaxed) {
            GOOD => led.event(true),
            BAD => led.event(false),
            _ => {}
        }
        let now = Instant::now();
        let out = led.show(
            &inputs(now.as_micros(), level_now),
            u32::try_from(now.as_millis()).unwrap_or(u32::MAX),
        );
        if shown != Some(out) {
            strip.set_brightness(out.brightness);
            let _ = strip
                .set(Rgb::new(out.colour.r, out.colour.g, out.colour.b))
                .await;
            shown = Some(out);
        }
        ticker.next().await;
    }
}
