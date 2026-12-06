use core::convert::Infallible;

use crate::flight_latency::{Stretch, measured};
use crate::imu1::SpinDelay;
use embassy_rp::Peri;
use embassy_rp::gpio::{Input, Level, Output, Pull};
use embassy_rp::peripherals::{DMA_CH2, DMA_CH3, PIN_7, PIN_8, PIN_9, PIN_10, PIN_11, SPI1};
use embassy_rp::spi::{self, Spi};
use embedded_hal_async::delay::DelayNs;
use embedded_hal_bus::spi::{DeviceError, ExclusiveDevice, NoDelay};
use fw_core::calib::{GyroAccel, ImuOffsets};
use fw_core::health::{ErrorKind, Limits};
use fw_core::selftest::{Verdict, axes};
use fw_core::xcore::TripleReader;
use fw_flight::imu::{
    ImuAdapter, ImuCells, ImuReading, ImuTask, Latency, Pending, StartFailure, VerifyError,
    VerifyStep,
};
use fw_settings::imu::{IMU2_MOUNT as MOUNT, Imu2Setup};
use lsm6dsk320x::{ChannelResult, Error, Lsm6dsk320x, SelfTestConfig};

pub static CELLS: ImuCells = ImuCells::new();
static STRETCH: Stretch = Stretch::new();

const SPI_HZ: u32 = 8_000_000;

pub struct Parts {
    pub spi: Peri<'static, SPI1>,
    pub sck: Peri<'static, PIN_10>,
    pub mosi: Peri<'static, PIN_11>,
    pub miso: Peri<'static, PIN_8>,
    pub cs: Peri<'static, PIN_9>,
    pub int1: Peri<'static, PIN_7>,
    pub tx_dma: Peri<'static, DMA_CH2>,
    pub rx_dma: Peri<'static, DMA_CH3>,
    pub offsets: TripleReader<'static, ImuOffsets>,
    pub setup: Imu2Setup,
}

type Dev = ExclusiveDevice<Spi<'static, SPI1, spi::Async>, Output<'static>, NoDelay>;
type DevError = DeviceError<spi::Error, Infallible>;

pub struct Lsm6dsk320xAdapter {
    chip: Lsm6dsk320x<Dev>,
    int1: Input<'static>,
    calls: u32,
    step: usize,
    offsets: TripleReader<'static, ImuOffsets>,
    setup: Imu2Setup,
}

fn kind<E>(error: &Error<E>) -> ErrorKind {
    match error {
        Error::WrongId { .. } => ErrorKind::IdMismatch,
        Error::ConfigMismatch(_) => ErrorKind::ConfigMismatch,
        _ => ErrorKind::Bus,
    }
}

impl Lsm6dsk320xAdapter {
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
            chip: Lsm6dsk320x::new(device),
            int1: Input::new(p.int1, Pull::None),
            calls: 0,
            step: 0,
            offsets: p.offsets,
            setup: p.setup,
        }
    }

    fn call(&mut self) -> &mut Lsm6dsk320x<Dev> {
        self.calls = self.calls.wrapping_add(1);
        &mut self.chip
    }

    async fn init<D: DelayNs>(&mut self, delay: &mut D) -> Result<(), Error<DevError>> {
        self.step = 0;
        let config = self.setup.config;
        self.call().init(delay, &config).await.map(|_| ())
    }
}

impl ImuAdapter for Lsm6dsk320xAdapter {
    async fn data_ready(&mut self) {
        self.int1.wait_for_high().await;
    }

    async fn start<D: DelayNs>(&mut self, delay: &mut D) -> Result<(), StartFailure> {
        self.init(delay).await.map_err(|e| StartFailure {
            identified: !matches!(e, Error::Bus(_) | Error::WrongId { .. }),
        })
    }

    async fn acquire(&mut self) -> Result<ImuReading, ErrorKind> {
        let all = self.call().read_all().await.map_err(|e| kind(&e))?;
        let (offsets, _) = self.offsets.read();
        let GyroAccel {
            gyro_rads,
            accel_mps2: accel_ms2,
        } = offsets.publish(
            MOUNT,
            self.setup.board,
            all.gyro.gyro_rads(self.setup.gyro_fs),
            all.accel.accel_ms2(self.setup.accel_fs),
        );
        Ok(ImuReading {
            gyro_rads,
            accel_mps2: accel_ms2,
            temperature_c: all.temperature_c(),
        })
    }

    async fn status(&mut self) -> Result<Pending, ErrorKind> {
        let status = self.call().status().await.map_err(|e| kind(&e))?;
        Ok(if status.accel {
            Pending::Data
        } else {
            Pending::Nothing
        })
    }

    async fn verify_step(&mut self) -> Result<VerifyStep, VerifyError> {
        let index = self.step;
        let result = self.call().verify_step(index).await;
        self.step = index + 1;
        if self.step >= self.chip.verify_steps() {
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
        let steps = u32::try_from(self.chip.verify_steps()).unwrap_or(u32::MAX);
        (1_000_000 / self.setup.period_us.max(1) / steps.max(1)).max(1)
    }

    fn data_waiting(&mut self) -> bool {
        self.int1.is_high()
    }

    async fn apply<D: DelayNs>(&mut self, delay: &mut D) -> Result<(), ErrorKind> {
        self.step = 0;
        let config = self.setup.config;
        self.call()
            .configure(delay, &config)
            .await
            .map_err(|e| kind(&e))?;
        self.call()
            .read_all()
            .await
            .map(|_| ())
            .map_err(|e| kind(&e))
    }

    async fn recover<D: DelayNs>(&mut self, _delay: &mut D) -> Result<(), ErrorKind> {
        self.call().recover().await.map_err(|e| kind(&e))
    }

    async fn restart<D: DelayNs>(&mut self, delay: &mut D) -> Result<(), ErrorKind> {
        self.init(delay).await.map_err(|e| kind(&e))
    }

    async fn self_test<D: DelayNs>(&mut self, delay: &mut D) -> Verdict {
        self.step = 0;
        let result = self.call().self_test(delay, &SelfTestConfig::new()).await;
        let failed = |c: Option<ChannelResult>| c.map_or([false; 3], |c| c.axes.map(|a| !a.pass));
        match result {
            Ok(report) if report.passed() => Verdict::Pass,
            Ok(report) => {
                let [lx, ly, lz] = failed(report.low_g);
                let [gx, gy, gz] = failed(report.gyro);
                let [hx, hy, hz] = failed(report.high_g);
                Verdict::Fail(axes(0, lx, ly, lz) | axes(1, gx, gy, gz) | axes(2, hx, hy, hz))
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

#[cfg(not(feature = "inject-imu2"))]
pub type Adapter = Lsm6dsk320xAdapter;
#[cfg(feature = "inject-imu2")]
pub type Adapter = crate::imu_inject::Inject<Lsm6dsk320xAdapter>;

pub fn adapter(parts: Parts) -> Adapter {
    #[cfg(not(feature = "inject-imu2"))]
    return Lsm6dsk320xAdapter::new(parts);
    #[cfg(feature = "inject-imu2")]
    return crate::imu_inject::Inject::new(Lsm6dsk320xAdapter::new(parts), &CELLS, INJECT);
}

#[cfg(feature = "inject-imu2-persistent")]
const INJECT: crate::imu_inject::Mode = crate::imu_inject::Mode::Persistent;
#[cfg(all(
    feature = "inject-imu2-verify",
    not(feature = "inject-imu2-persistent")
))]
const INJECT: crate::imu_inject::Mode = crate::imu_inject::Mode::VerifyMismatch;

#[embassy_executor::task]
pub async fn task(adapter: Adapter, period_us: u32) -> ! {
    match ImuTask::new(
        &CELLS,
        adapter,
        SpinDelay,
        crate::now_us,
        period_us,
        Limits::DESIGN,
        (),
    ) {
        Some(task) => {
            measured(
                &STRETCH,
                fw_flight::tagged(
                    &crate::watchdog::RUNNING1,
                    fw_core::watchdog::task::IMU2,
                    task.run(),
                ),
            )
            .await
        }
        None => match core::future::pending::<Infallible>().await {},
    }
}
