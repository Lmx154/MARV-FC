use core::convert::Infallible;
use core::future::poll_fn;
use core::task::Poll;

use crate::edge::{Line, Wait};
use crate::flight_latency::{Stretch, measured};
use embassy_rp::Peri;
use embassy_rp::gpio::{Level, Output};
use embassy_rp::peripherals::{DMA_CH0, DMA_CH1, PIN_15, PIN_16, PIN_18, PIN_19, PIN_20, SPI0};
use embassy_rp::spi::{self, Spi};
use embassy_time::{Duration, Instant, block_for};
use embedded_hal_async::delay::DelayNs;
use embedded_hal_bus::spi::{DeviceError, ExclusiveDevice, NoDelay};
use fw_core::calib::{GyroAccel, ImuOffsets};
use fw_core::edge::Mark;
use fw_core::health::{ErrorKind, Limits};
use fw_core::selftest::{Verdict, axes};
use fw_core::xcore::TripleReader;
use fw_flight::imu::{
    ImuAdapter, ImuCells, ImuReading, ImuTask, Latency, Pending, StartFailure, VerifyError,
    VerifyStep,
};
use fw_settings::imu::{IMU1_MOUNT as MOUNT, Imu1Setup};
use icm45686::{AxisVerdict, Error, Icm45686, SelfTestConfig};

pub static CELLS: ImuCells = ImuCells::new();
static STRETCH: Stretch = Stretch::new();

const SPI_HZ: u32 = 8_000_000;

pub struct Parts {
    pub spi: Peri<'static, SPI0>,
    pub sck: Peri<'static, PIN_18>,
    pub mosi: Peri<'static, PIN_19>,
    pub miso: Peri<'static, PIN_16>,
    pub cs: Peri<'static, PIN_20>,
    pub int1: Peri<'static, PIN_15>,
    pub tx_dma: Peri<'static, DMA_CH0>,
    pub rx_dma: Peri<'static, DMA_CH1>,
    pub offsets: TripleReader<'static, ImuOffsets>,
    pub setup: Imu1Setup,
    pub stamp: bool,
    pub rate_p_lpf_hz: f32,
    pub exchange_first: bool,
}

type Dev = ExclusiveDevice<Spi<'static, SPI0, spi::Async>, Output<'static>, NoDelay>;
type DevError = DeviceError<spi::Error, Infallible>;

pub struct SpinDelay;

impl SpinDelay {
    async fn wait(time: Duration) {
        if time < Duration::from_micros(50) {
            block_for(time);
            return;
        }
        let until = Instant::now() + time;
        poll_fn(|cx| {
            if Instant::now() >= until {
                Poll::Ready(())
            } else {
                cx.waker().wake_by_ref();
                Poll::Pending
            }
        })
        .await
    }
}

impl DelayNs for SpinDelay {
    async fn delay_ns(&mut self, ns: u32) {
        Self::wait(Duration::from_micros(u64::from(ns.div_ceil(1000)))).await
    }

    async fn delay_us(&mut self, us: u32) {
        Self::wait(Duration::from_micros(u64::from(us))).await
    }

    async fn delay_ms(&mut self, ms: u32) {
        Self::wait(Duration::from_millis(u64::from(ms))).await
    }
}

pub struct Icm45686Adapter {
    chip: Icm45686<Dev>,
    int1: Line,
    calls: u32,
    step: usize,
    steps: usize,
    offsets: TripleReader<'static, ImuOffsets>,
    setup: Imu1Setup,
    #[cfg(feature = "hil")]
    hil: crate::hil::ImuFeed,
}

fn kind<E>(error: &Error<E>) -> ErrorKind {
    match error {
        Error::WrongId { .. } => ErrorKind::IdMismatch,
        Error::ConfigMismatch(_) => ErrorKind::ConfigMismatch,
        _ => ErrorKind::Bus,
    }
}

impl Icm45686Adapter {
    fn new(p: Parts) -> Self {
        let mut cfg = spi::Config::default();
        cfg.frequency = SPI_HZ;
        let bus = Spi::new(
            p.spi,
            p.sck,
            p.mosi,
            p.miso,
            p.tx_dma,
            p.rx_dma,
            crate::DmaIrqs,
            cfg,
        );
        let cs = Output::new(p.cs, Level::High);
        let device = match ExclusiveDevice::new_no_delay(bus, cs) {
            Ok(device) => device,
            Err(never) => match never {},
        };
        Self {
            chip: Icm45686::new(device),
            int1: Line::imu1(p.int1, p.stamp),
            calls: 0,
            step: 0,
            steps: 0,
            offsets: p.offsets,
            setup: p.setup,
            #[cfg(feature = "hil")]
            hil: crate::hil::ImuFeed::new(),
        }
    }

    fn call(&mut self) -> &mut Icm45686<Dev> {
        self.calls = self.calls.wrapping_add(1);
        &mut self.chip
    }

    async fn init<D: DelayNs>(&mut self, delay: &mut D) -> Result<(), Error<DevError>> {
        let config = self.setup.config;
        self.step = 0;
        let init = self.call().init(delay, &config).await;
        self.steps = self.chip.verify_steps();
        init?;
        self.call().interrupt_status().await?;
        Ok(())
    }
}

impl ImuAdapter for Icm45686Adapter {
    async fn data_ready(&mut self) -> Mark {
        match self.int1.wait() {
            Wait::Stamped(line) => line.wait().await,
            Wait::Level(input) => {
                input.wait_for_high().await;
                Mark::Level
            }
        }
    }

    async fn start<D: DelayNs>(&mut self, delay: &mut D) -> Result<(), StartFailure> {
        self.init(delay).await.map_err(|e| StartFailure {
            identified: !matches!(e, Error::Bus(_) | Error::WrongId { .. }),
        })
    }

    async fn acquire(&mut self) -> Result<ImuReading, ErrorKind> {
        #[cfg(feature = "hang-flight")]
        crate::watchdog::hang_point_flight();
        let int = self.call().interrupt_status().await.map_err(|e| kind(&e))?;
        if int.reset_done {
            return Err(ErrorKind::Por);
        }
        let sample = self.call().read().await.map_err(|e| kind(&e))?;
        let (offsets, _) = self.offsets.read();
        let GyroAccel {
            gyro_rads,
            accel_mps2: accel_ms2,
        } = offsets.publish(
            MOUNT,
            self.setup.board,
            sample.gyro_rads(self.setup.gyro_fs),
            sample.accel_ms2(self.setup.accel_fs),
        );
        let reading = ImuReading {
            gyro_rads,
            accel_mps2: accel_ms2,
            temperature_c: sample.temperature_c(),
        };
        #[cfg(feature = "hil")]
        let reading = self.hil.substitute(reading, crate::now_us())?;
        Ok(reading)
    }

    async fn status(&mut self) -> Result<Pending, ErrorKind> {
        let int = self.call().interrupt_status().await.map_err(|e| kind(&e))?;
        Ok(if int.reset_done {
            Pending::PowerOnReset
        } else if int.data_ready {
            Pending::Data
        } else {
            Pending::Nothing
        })
    }

    async fn verify_step(&mut self) -> Result<VerifyStep, VerifyError> {
        let index = self.step;
        let result = self.call().verify_step(&mut SpinDelay, index).await;
        self.step = index + 1;
        if self.step >= self.steps {
            self.step = 0;
        }
        match result {
            Ok(()) if self.step == 0 => Ok(VerifyStep::PassComplete),
            Ok(()) => Ok(VerifyStep::More),
            Err(Error::ConfigMismatch(_)) => Err(VerifyError::Mismatch),
            Err(e) => Err(VerifyError::Failed(kind(&e))),
        }
    }

    fn verify_every(&self) -> u32 {
        let steps = u32::try_from(self.steps).unwrap_or(u32::MAX);
        (1_000_000 / self.setup.period_us.max(1) / steps.max(1)).max(1)
    }

    fn data_waiting(&mut self) -> bool {
        self.int1.is_high()
    }

    async fn apply<D: DelayNs>(&mut self, delay: &mut D) -> Result<(), ErrorKind> {
        let config = self.setup.config;
        self.step = 0;
        let configured = self.call().configure(delay, &config).await;
        self.steps = self.chip.verify_steps();
        configured.map(|_| ()).map_err(|e| kind(&e))
    }

    async fn recover<D: DelayNs>(&mut self, delay: &mut D) -> Result<(), ErrorKind> {
        let recovered = self.call().recover(delay).await;
        self.steps = self.chip.verify_steps();
        recovered.map_err(|e| kind(&e))
    }

    async fn restart<D: DelayNs>(&mut self, delay: &mut D) -> Result<(), ErrorKind> {
        self.init(delay).await.map_err(|e| kind(&e))
    }

    async fn self_test<D: DelayNs>(&mut self, delay: &mut D) -> Verdict {
        self.step = 0;
        let result = self.call().self_test(delay, &SelfTestConfig::new()).await;
        self.steps = self.chip.verify_steps();
        let failed = |v: Option<AxisVerdict>| v.map_or([false; 3], |a| [!a.x, !a.y, !a.z]);
        match result {
            Ok(report) if report.passed() => Verdict::Pass,
            Ok(report) => {
                let [ax, ay, az] = failed(report.accel);
                let [gx, gy, gz] = failed(report.gyro);
                Verdict::Fail(axes(0, ax, ay, az) | axes(1, gx, gy, gz))
            }
            Err(e) => Verdict::Error(kind(&e)),
        }
    }

    fn calls(&self) -> u32 {
        self.calls
    }

    fn latency(&self) -> Latency {
        STRETCH.get()
    }
}

pub fn adapter(parts: Parts) -> Icm45686Adapter {
    Icm45686Adapter::new(parts)
}

#[embassy_executor::task]
pub async fn task(
    adapter: Icm45686Adapter,
    period_us: u32,
    rate_p_lpf_hz: f32,
    exchange_first: bool,
    rc: Option<TripleReader<'static, fw_core::rc::RcSample>>,
    steer: Option<&'static mut crate::flight::BoardEst>,
) -> ! {
    let task = crate::flight::Stepper::new(rc, steer, period_us, rate_p_lpf_hz, exchange_first).and_then(|stepper| {
        ImuTask::new(
            &CELLS,
            adapter,
            SpinDelay,
            crate::now_us,
            period_us,
            Limits::DESIGN,
            stepper,
        )
    });
    match task {
        Some(task) => {
            measured(
                &STRETCH,
                fw_flight::tagged(
                    &crate::watchdog::RUNNING1,
                    fw_core::watchdog::task::IMU1,
                    task.run(),
                ),
            )
            .await
        }
        None => match core::future::pending::<Infallible>().await {},
    }
}
