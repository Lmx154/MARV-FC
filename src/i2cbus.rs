use core::future::Future;
use core::pin::pin;

use embassy_futures::select::{Either, select};
use embassy_time::{Duration, Instant, Timer};
use embedded_hal_async::i2c::{Error, ErrorKind, ErrorType, I2c, Operation};
use fw_core::i2c::{Gate, timeout_ms};

#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum BusError<E> {
    I2c(E),
    TimedOut,
}

impl<E: Error> Error for BusError<E> {
    fn kind(&self) -> ErrorKind {
        match self {
            Self::I2c(e) => e.kind(),
            Self::TimedOut => ErrorKind::Other,
        }
    }
}

pub struct Timed<B> {
    inner: B,
    bus_hz: u32,
    gate: &'static Gate,
    name: &'static str,
}

impl<B> Timed<B> {
    pub fn new(inner: B, bus_hz: u32, gate: &'static Gate, name: &'static str) -> Self {
        gate.rebuilt();
        Self {
            inner,
            bus_hz,
            gate,
            name,
        }
    }
}

impl<B: ErrorType> ErrorType for Timed<B> {
    type Error = BusError<B::Error>;
}

impl<B: I2c> I2c for Timed<B> {
    async fn read(&mut self, address: u8, read: &mut [u8]) -> Result<(), Self::Error> {
        let bytes = read.len();
        guarded(
            self.gate,
            self.name,
            self.bus_hz,
            bytes,
            self.inner.read(address, read),
        )
        .await
    }

    async fn write(&mut self, address: u8, write: &[u8]) -> Result<(), Self::Error> {
        let bytes = write.len();
        guarded(
            self.gate,
            self.name,
            self.bus_hz,
            bytes,
            self.inner.write(address, write),
        )
        .await
    }

    async fn write_read(
        &mut self,
        address: u8,
        write: &[u8],
        read: &mut [u8],
    ) -> Result<(), Self::Error> {
        let bytes = write.len().saturating_add(read.len());
        let transfer = self.inner.write_read(address, write, read);
        guarded(self.gate, self.name, self.bus_hz, bytes, transfer).await
    }

    async fn transaction(
        &mut self,
        address: u8,
        operations: &mut [Operation<'_>],
    ) -> Result<(), Self::Error> {
        let bytes = operations
            .iter()
            .map(|op| match op {
                Operation::Read(buf) => buf.len(),
                Operation::Write(buf) => buf.len(),
            })
            .fold(0usize, usize::saturating_add);
        let transfer = self.inner.transaction(address, operations);
        guarded(self.gate, self.name, self.bus_hz, bytes, transfer).await
    }
}

async fn guarded<E>(
    gate: &Gate,
    name: &str,
    bus_hz: u32,
    bytes: usize,
    transfer: impl Future<Output = Result<(), E>>,
) -> Result<(), BusError<E>> {
    if gate.dirty() {
        return Err(BusError::TimedOut);
    }
    let limit = Duration::from_millis(u64::from(timeout_ms(bytes, bus_hz)));
    let mut transfer = pin!(transfer);
    let mut from = Instant::now();
    loop {
        match select(transfer.as_mut(), Timer::after(limit)).await {
            Either::First(result) => return result.map_err(BusError::I2c),
            Either::Second(()) => {
                let now = Instant::now();
                if crate::settings::overlaps_save(from, now) {
                    from = now;
                    continue;
                }
                gate.timed_out();
                defmt::warn!(
                    "[INFO] {=str}: transaction of {=usize} bytes timed out after {=u64} ms at {=u64} ms: abandoned, the bus is refused until it is cleared and rebuilt",
                    name,
                    bytes,
                    limit.as_millis(),
                    now.as_millis()
                );
                return Err(BusError::TimedOut);
            }
        }
    }
}
