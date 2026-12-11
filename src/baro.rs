use bmp581::{Bmp581, Config, DEFAULT_ADDRESS, Error};
use embassy_rp::gpio::{Input, Pull};
use embassy_rp::i2c::{self, I2c};
use embassy_rp::peripherals::{I2C1, PIN_21, PIN_22, PIN_23};
use embassy_rp::{Peri, bind_interrupts};
use embassy_time::Delay;
use fw_core::health::{ErrorKind, Limits};
use fw_core::i2c::Gate;
use fw_core::sample::{BaroReading, BaroSample};
use fw_core::xcore::TripleWriter;

pub use fw_settings::baro as settings;

use crate::device::{
    AdapterCounters, BARO, DeviceAdapter, Pending, Reading, Sample, StartFailure, VerifyError,
    run_device,
};
use crate::i2cbus::Timed;

bind_interrupts!(struct Irqs {
    I2C1_IRQ => i2c::InterruptHandler<I2C1>;
});

pub const PERIOD_US: u32 = 19_978;
const I2C_HZ: u32 = 400_000;

fn config() -> Config {
    Config::new()
}

type Raw = I2c<'static, I2C1, i2c::Async>;
type Bus = Timed<Raw>;

static GATE: Gate = Gate::new();

pub struct Bmp581Adapter {
    i2c: Peri<'static, I2C1>,
    scl: Peri<'static, PIN_23>,
    sda: Peri<'static, PIN_22>,
    drdy: Input<'static>,
    edge: Option<crate::edge::Watch>,
    chip: Option<Bmp581<Bus>>,
    config: Config,
    calls: u32,
    flight: Option<TripleWriter<'static, BaroSample>>,
}

impl Bmp581Adapter {
    pub fn new(
        i2c: Peri<'static, I2C1>,
        mut scl: Peri<'static, PIN_23>,
        mut sda: Peri<'static, PIN_22>,
        int: Peri<'static, PIN_21>,
    ) -> Self {
        crate::busclear::clear_at_boot("I2C1", &mut scl, &mut sda);
        let mut adapter = Self {
            i2c,
            scl,
            sda,
            drdy: Input::new(int, Pull::None),
            edge: crate::edge::Watch::baro(),
            chip: None,
            config: config(),
            calls: 0,
            flight: crate::flight::FLIGHT_BARO.take_writer(),
        };
        adapter.chip = Some(Bmp581::new(adapter.bus(), DEFAULT_ADDRESS));
        defmt::info!(
            "[INFO] BARO: BMP581 on I2C1 at {=u32} Hz, output data rate {=f32} Hz, nominal period {=u32} us",
            I2C_HZ,
            adapter.config.odr.hz(),
            PERIOD_US
        );
        adapter
    }

    fn bus(&mut self) -> Bus {
        let mut cfg = i2c::Config::default();
        cfg.frequency = I2C_HZ;
        cfg.sda_pullup = false;
        cfg.scl_pullup = false;
        // SAFETY: MARV-S-007
        let (i2c, scl, sda) = unsafe {
            (
                self.i2c.clone_unchecked(),
                self.scl.clone_unchecked(),
                self.sda.clone_unchecked(),
            )
        };
        Timed::new(
            Raw::from(I2c::new_async(i2c, scl, sda, Irqs, cfg)),
            I2C_HZ,
            &GATE,
            "I2C1",
        )
    }

    fn refresh_config(&mut self) {
        match crate::store::baro_config() {
            Ok(config) => self.config = config,
            Err(reason) => defmt::warn!(
                "[INFO] BARO: stored settings refused ({=str}), keeping the previous configuration",
                reason
            ),
        }
        let period = settings::period_us(self.config.odr);
        BARO.set_period_us(period);
        defmt::info!(
            "[INFO] BARO: configuration: output data rate {=f32} Hz, pressure {=u8} (code), temperature {=u8} (code), IIR pressure {=u8} temperature {=u8} (codes), nominal period {=u32} us",
            self.config.odr.hz(),
            self.config.pressure_oversampling.code(),
            self.config.temperature_oversampling.code(),
            self.config.pressure_iir.code(),
            self.config.temperature_iir.code(),
            period
        );
    }

    fn chip(&mut self) -> Result<&mut Bmp581<Bus>, ErrorKind> {
        self.calls = self.calls.wrapping_add(1);
        self.chip.as_mut().ok_or(ErrorKind::Bus)
    }

    fn rebuild(&mut self) {
        self.chip = None;
        let (sda_low, scl_low, pulses) = crate::busclear::bus_clear(&mut self.scl, &mut self.sda);
        defmt::info!(
            "[INFO] BARO: bus clear: SDA low {=bool}, SCL low {=bool}, {=u8} pulses",
            sda_low,
            scl_low,
            pulses
        );
        self.chip = Some(Bmp581::new(self.bus(), DEFAULT_ADDRESS));
    }
}

fn kind<E>(error: &Error<E>) -> ErrorKind {
    match error {
        Error::WrongId { .. } => ErrorKind::IdMismatch,
        Error::ConfigMismatch(_) => ErrorKind::ConfigMismatch,
        _ => ErrorKind::Bus,
    }
}

impl DeviceAdapter for Bmp581Adapter {
    async fn data_ready(&mut self) {
        if let Some(edge) = &mut self.edge {
            edge.begin();
        }
        self.drdy.wait_for_rising_edge().await;
        if let Some(edge) = &mut self.edge {
            edge.take(crate::now_us());
        }
    }

    fn sample_us(&mut self, wake_us: u64, read_us: u64) -> u64 {
        let edge_us = self.edge.as_mut().and_then(crate::edge::Watch::edge_us);
        crate::edge::sample_us(&crate::edge::BARO_TIMING, edge_us, wake_us, read_us, BARO.period_us())
    }

    async fn start(&mut self) -> Result<(), StartFailure> {
        if GATE.dirty() {
            defmt::info!(
                "[INFO] BARO: start on a bus refused after a time-out: clear and rebuild first"
            );
            self.rebuild();
        }
        self.refresh_config();
        let config = self.config;
        let chip = self
            .chip()
            .map_err(|_| StartFailure { identified: false })?;
        match chip.init(&mut Delay, &config).await {
            Ok(info) => {
                defmt::info!("[INFO] BARO: started: {}", info);
                Ok(())
            }
            Err(e) => {
                defmt::warn!("[INFO] BARO: start failed: {}", e);
                Err(StartFailure {
                    identified: !matches!(e, Error::Bus(_) | Error::WrongId { .. }),
                })
            }
        }
    }

    async fn acquire(&mut self) -> Result<Reading, ErrorKind> {
        #[cfg(any(feature = "hang-core0", feature = "hang-irqoff"))]
        crate::watchdog::hang_point_core0();
        let chip = self.chip()?;
        let int = chip.interrupt_status().await.map_err(|e| kind(&e))?;
        if int.power_on_reset {
            return Err(ErrorKind::Por);
        }
        let sample = chip.read().await.map_err(|e| kind(&e))?;
        Ok(Reading::Baro(BaroReading {
            pressure_pa: sample.pascals(),
            temperature_c: sample.celsius(),
        }))
    }

    async fn status(&mut self) -> Result<Pending, ErrorKind> {
        let status = self
            .chip()?
            .interrupt_status()
            .await
            .map_err(|e| kind(&e))?;
        Ok(if status.power_on_reset {
            Pending::PowerOnReset
        } else if status.data_ready {
            Pending::Data
        } else {
            Pending::Nothing
        })
    }

    async fn verify(&mut self) -> Result<(), VerifyError> {
        let chip = self.chip().map_err(VerifyError::Failed)?;
        match chip.verify().await {
            Ok(()) => Ok(()),
            Err(Error::ConfigMismatch(m)) => {
                defmt::warn!("[INFO] BARO: verify: {}", m);
                Err(VerifyError::Mismatch)
            }
            Err(e) => Err(VerifyError::Failed(kind(&e))),
        }
    }

    async fn apply(&mut self) -> Result<(), ErrorKind> {
        self.refresh_config();
        let config = self.config;
        let result = self
            .chip()?
            .configure(&mut Delay, &config)
            .await
            .map(|_| ())
            .map_err(|e| kind(&e));
        match &result {
            Ok(()) => defmt::info!("[INFO] BARO: applied"),
            Err(error) => defmt::warn!(
                "[INFO] BARO: apply failed ({=str})",
                crate::device::error_name(*error)
            ),
        }
        result
    }

    async fn recover(&mut self) -> Result<(), ErrorKind> {
        self.chip()?.recover(&mut Delay).await.map_err(|e| kind(&e))
    }

    async fn restart(&mut self) -> Result<(), ErrorKind> {
        self.calls = self.calls.wrapping_add(1);
        self.rebuild();
        self.start().await.map_err(|_| ErrorKind::Bus)
    }

    fn counters(&self) -> AdapterCounters {
        AdapterCounters { calls: self.calls }
    }

    fn to_flight(&mut self, sample: &Sample) {
        if let (Reading::Baro(r), Some(w)) = (sample.reading, &mut self.flight) {
            w.write(r.sample(sample.t_us, sample.seq));
        }
    }
}

pub fn adapter(
    i2c: Peri<'static, I2C1>,
    scl: Peri<'static, PIN_23>,
    sda: Peri<'static, PIN_22>,
    int: Peri<'static, PIN_21>,
) -> Bmp581Adapter {
    Bmp581Adapter::new(i2c, scl, sda, int)
}

#[embassy_executor::task]
pub async fn task(mut adapter: Bmp581Adapter) -> ! {
    fw_flight::tagged(
        &crate::watchdog::RUNNING0,
        fw_core::watchdog::task::BARO,
        run_device(&BARO, &mut adapter, Limits::DESIGN),
    )
    .await
}
