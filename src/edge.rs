use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use embassy_rp::Peri;
use embassy_rp::gpio::{Input, Pull};
use embassy_rp::interrupt::{self, InterruptExt, Priority};
use embassy_rp::pac;
use embassy_rp::pac::common::{RW, Reg};
use embassy_rp::pac::io::regs::Int;
use embassy_rp::peripherals::{PIN_7, PIN_15};
use fw_core::edge::{Blackout, EdgeSlot, Lags, Mark, Observer, Stamped};

pub static IMU1: EdgeSlot = EdgeSlot::new();
pub static IMU2: EdgeSlot = EdgeSlot::new();
pub static BLACKOUT: Blackout = Blackout::new();
pub static BARO: EdgeSlot = EdgeSlot::new();
pub static MAG: EdgeSlot = EdgeSlot::new();
pub static PPS: EdgeSlot = EdgeSlot::new();
pub static CORE0_STAMP: AtomicBool = AtomicBool::new(false);
pub static SLOW_EDGE_TIME: AtomicBool = AtomicBool::new(false);

pub struct Pin {
    gpio: usize,
    slot: &'static EdgeSlot,
    onboard: bool,
}

pub struct Table<const N: usize> {
    core: usize,
    pins: [Pin; N],
}

const IMU1_PIN: Pin = Pin {
    gpio: 15,
    slot: &IMU1,
    onboard: true,
};
const IMU2_PIN: Pin = Pin {
    gpio: 7,
    slot: &IMU2,
    onboard: true,
};

pub const CORE1: Table<2> = Table {
    core: 1,
    pins: [IMU1_PIN, IMU2_PIN],
};

const BARO_PIN: Pin = Pin {
    gpio: 21,
    slot: &BARO,
    onboard: true,
};
const MAG_PIN: Pin = Pin {
    gpio: 4,
    slot: &MAG,
    onboard: true,
};
const PPS_PIN: Pin = Pin {
    gpio: 5,
    slot: &PPS,
    onboard: false,
};

pub const CORE0: Table<3> = Table {
    core: 0,
    pins: [BARO_PIN, MAG_PIN, PPS_PIN],
};

pub const NVIC_STEP: u8 = 0x10;

pub const CORE0_PRIORITIES: [(interrupt::Interrupt, Priority); 14] = [
    (interrupt::IO_IRQ_BANK0, Priority::P3),
    (interrupt::TIMER0_IRQ_0, Priority::P0),
    (interrupt::USBCTRL_IRQ, Priority::P0),
    (interrupt::PIO0_IRQ_0, Priority::P0),
    (interrupt::PIO1_IRQ_0, Priority::P0),
    (interrupt::UART0_IRQ, Priority::P0),
    (interrupt::UART1_IRQ, Priority::P0),
    (interrupt::ADC_IRQ_FIFO, Priority::P0),
    (interrupt::I2C0_IRQ, Priority::P0),
    (interrupt::I2C1_IRQ, Priority::P0),
    (interrupt::SIO_IRQ_FIFO, Priority::P0),
    (interrupt::SWI_IRQ_1, Priority::P1),
    (interrupt::SWI_IRQ_0, Priority::P3),
    (interrupt::DMA_IRQ_1, Priority::P3),
];

pub fn core0_level(irq: interrupt::Interrupt) -> u8 {
    let stamped = CORE0_STAMP.load(Ordering::Relaxed);
    if stamped && irq == interrupt::IO_IRQ_BANK0 {
        return u8::from(Priority::P0);
    }
    let today = CORE0_PRIORITIES
        .iter()
        .find(|&&(i, _)| i == irq)
        .map_or(0, |&(_, p)| u8::from(p));
    if stamped { today + NVIC_STEP } else { today }
}

pub fn set_core0_level(irq: interrupt::Interrupt) {
    // SAFETY: MARV-S-047
    unsafe { cortex_m::Peripherals::steal().NVIC.set_priority(irq, core0_level(irq)) };
}

pub fn prioritise_core0() {
    for &(irq, _) in &CORE0_PRIORITIES {
        set_core0_level(irq);
    }
}

pub fn core0_mismatches() -> u32 {
    CORE0_PRIORITIES
        .iter()
        .enumerate()
        .filter(|&(_, &(irq, _))| cortex_m::peripheral::NVIC::get_priority(irq) != core0_level(irq))
        .fold(0, |mask, (i, _)| mask | 1 << i)
}

pub extern "C" fn handler0() {
    CORE0.observe();
    IO_IRQ_BANK0();
}

pub struct Tally {
    edges: AtomicU32,
    blackouts: AtomicU32,
    missing: AtomicU32,
    lag_max_us: AtomicU32,
}

impl Tally {
    const fn new() -> Self {
        Self {
            edges: AtomicU32::new(0),
            blackouts: AtomicU32::new(0),
            missing: AtomicU32::new(0),
            lag_max_us: AtomicU32::new(0),
        }
    }
}

static TALLIES: [Tally; 3] = [Tally::new(), Tally::new(), Tally::new()];

fn count(counter: &AtomicU32) {
    counter.store(counter.load(Ordering::Relaxed).wrapping_add(1), Ordering::Relaxed);
}

pub struct Timing {
    at_edge: AtomicU32,
    at_wake: AtomicU32,
    lags: Lags,
}

impl Timing {
    const fn new() -> Self {
        Self {
            at_edge: AtomicU32::new(0),
            at_wake: AtomicU32::new(0),
            lags: Lags::new(),
        }
    }
}

pub static BARO_TIMING: Timing = Timing::new();
pub static MAG_TIMING: Timing = Timing::new();

pub fn sample_us(timing: &Timing, edge_us: Option<u64>, wake_us: u64, read_us: u64, period_us: u32) -> u64 {
    let paired_us = fw_core::edge::paired_us(edge_us, wake_us, read_us, period_us);
    if let Some(edge_us) = paired_us {
        timing.lags.add(wake_us - edge_us);
    }
    match paired_us.filter(|_| SLOW_EDGE_TIME.load(Ordering::Relaxed)) {
        Some(edge_us) => {
            count(&timing.at_edge);
            edge_us
        }
        None => {
            count(&timing.at_wake);
            wake_us
        }
    }
}

pub struct Watch {
    observer: Observer<'static>,
    tally: &'static Tally,
    edge_us: Option<u64>,
}

impl Watch {
    fn new(pin: usize) -> Option<Self> {
        let (pin, tally) = (CORE0.pins.get(pin)?, TALLIES.get(pin)?);
        CORE0_STAMP.load(Ordering::Relaxed).then(|| Self {
            observer: Observer::new(pin.slot, &BLACKOUT),
            tally,
            edge_us: None,
        })
    }

    pub fn baro() -> Option<Self> {
        Self::new(0)
    }

    pub fn mag() -> Option<Self> {
        Self::new(1)
    }

    pub fn pps() -> Option<Self> {
        Self::new(2)
    }

    pub fn begin(&mut self) {
        self.edge_us = None;
        self.observer.begin();
    }

    pub fn edge_us(&mut self) -> Option<u64> {
        self.edge_us.take()
    }

    pub fn take(&mut self, wake_us: u64) -> Option<u64> {
        let mark = self.observer.take();
        let t_us = match mark {
            Mark::Edge { t_us } => {
                count(&self.tally.edges);
                Some(t_us)
            }
            Mark::Blackout { .. } => {
                count(&self.tally.blackouts);
                None
            }
            Mark::Level => {
                count(&self.tally.missing);
                None
            }
        };
        if let Some(t_us) = t_us {
            let lag_us = u32::try_from(wake_us.saturating_sub(t_us)).unwrap_or(u32::MAX);
            self.tally.lag_max_us.fetch_max(lag_us, Ordering::Relaxed);
        }
        self.edge_us = t_us;
        t_us
    }
}

pub const VECTOR: usize = 16 + pac::Interrupt::IO_IRQ_BANK0 as usize;

pub const CORE1_PRIORITIES: [(interrupt::Interrupt, Priority); 4] = [
    (interrupt::IO_IRQ_BANK0, Priority::P0),
    (interrupt::DMA_IRQ_0, Priority::P1),
    (interrupt::SIO_IRQ_FIFO, Priority::P1),
    (interrupt::PIO2_IRQ_0, Priority::P1),
];

unsafe extern "C" {
    safe fn IO_IRQ_BANK0();
}

pub extern "C" fn handler() {
    CORE1.service();
}

impl<const N: usize> Table<N> {
    #[inline(always)]
    fn service(&self) {
        let t_us = crate::now_us();
        let proc = pac::IO_BANK0.int_proc(self.core);
        let mut enabled = [false; N];
        for (pin, on) in self.pins.iter().zip(enabled.iter_mut()) {
            let (reg, group) = (pin.gpio / 8, pin.gpio % 8);
            *on = proc.inte(reg).read().edge_high(group);
            if *on && pin.slot.armed() && proc.ints(reg).read().edge_high(group) {
                pac::IO_BANK0.intr(reg).write(|w| w.set_edge_high(group, true));
                if !pin.slot.stamp(t_us, pin.onboard) {
                    proc.inte(reg).modify(|w| w.set_edge_high(group, false));
                    *on = false;
                }
            }
        }
        IO_IRQ_BANK0();
        for (pin, on) in self.pins.iter().zip(enabled) {
            let (reg, group) = (pin.gpio / 8, pin.gpio % 8);
            if on && pin.slot.armed() && !proc.inte(reg).read().edge_high(group) {
                proc.inte(reg).modify(|w| w.set_edge_high(group, true));
            }
        }
    }

    #[inline(always)]
    fn observe(&self) {
        let t_us = crate::now_us();
        let proc = pac::IO_BANK0.int_proc(self.core);
        for pin in &self.pins {
            let (reg, group) = (pin.gpio / 8, pin.gpio % 8);
            if pin.slot.armed() && proc.ints(reg).read().edge_high(group) {
                pin.slot.stamp(t_us, pin.onboard);
            }
        }
    }

    fn pad(&self, pin: &Pin) -> Pad {
        let (reg, group) = (pin.gpio / 8, pin.gpio % 8);
        let mut edge = Int(0);
        edge.set_edge_high(group, true);
        Pad {
            level: pac::SIO.gpio_in(pin.gpio / 32),
            mask: 1 << (pin.gpio % 32),
            intr: pac::IO_BANK0.intr(reg),
            inte: pac::IO_BANK0.int_proc(self.core).inte(reg),
            edge,
        }
    }
}

pub fn prioritise<const N: usize>(table: &[(interrupt::Interrupt, Priority); N]) {
    for &(irq, priority) in table {
        irq.set_priority(priority);
    }
}

pub fn priorities<const N: usize>(table: &[(interrupt::Interrupt, Priority); N]) -> u32 {
    table
        .iter()
        .fold(0, |packed, &(irq, _)| packed << 8 | u32::from(u8::from(irq.get_priority())))
}

pub fn expected<const N: usize>(table: &[(interrupt::Interrupt, Priority); N]) -> u32 {
    table
        .iter()
        .fold(0, |packed, &(_, priority)| packed << 8 | u32::from(u8::from(priority)))
}

pub struct Pad {
    level: Reg<u32, RW>,
    mask: u32,
    intr: Reg<Int, RW>,
    inte: Reg<Int, RW>,
    edge: Int,
}

impl fw_core::edge::Pad for Pad {
    fn is_high(&self) -> bool {
        self.level.read() & self.mask != 0
    }

    fn arm(&self) {
        self.intr.write_value(self.edge);
        cortex_m::interrupt::free(|_| self.inte.modify(|w| w.0 |= self.edge.0));
    }
}

pub enum Wait<'a> {
    Stamped(&'a mut Stamped<'static, Pad>),
    Level(&'a mut Input<'static>),
}

pub struct Line {
    input: Input<'static>,
    stamped: Option<Stamped<'static, Pad>>,
}

impl Line {
    pub fn imu1(pin: Peri<'static, PIN_15>, stamp: bool) -> Self {
        Self::new(Input::new(pin, Pull::None), &CORE1, &IMU1_PIN, stamp)
    }

    pub fn imu2(pin: Peri<'static, PIN_7>, stamp: bool) -> Self {
        Self::new(Input::new(pin, Pull::None), &CORE1, &IMU2_PIN, stamp)
    }

    fn new<const N: usize>(input: Input<'static>, table: &Table<N>, pin: &Pin, stamp: bool) -> Self {
        Self {
            input,
            stamped: stamp.then(|| Stamped::new(table.pad(pin), pin.slot, &BLACKOUT)),
        }
    }

    pub fn is_high(&self) -> bool {
        self.input.is_high()
    }

    pub fn wait(&mut self) -> Wait<'_> {
        match &mut self.stamped {
            Some(stamped) => Wait::Stamped(stamped),
            None => Wait::Level(&mut self.input),
        }
    }
}

pub fn stat() {
    if cfg!(feature = "quiet-stat") {
        return;
    }
    for pin in &CORE1.pins {
        defmt::info!(
            "[STAT] edge stamps GPIO{=usize} (core {=usize}): {=str}, storm disarms {=u32}, flash blackouts {=u32}",
            pin.gpio,
            CORE1.core,
            if pin.slot.armed() { "armed" } else { "not armed" },
            pin.slot.storms(),
            BLACKOUT.read() / 2
        );
    }
    for (pin, tally) in CORE0.pins.iter().zip(&TALLIES) {
        defmt::info!(
            "[STAT] edge stamps GPIO{=usize} (core {=usize}): {=str}, storm disarms {=u32}, flash blackouts {=u32}; wakes timed at the edge {=u32}, across a blackout {=u32}, no stamp {=u32}, wake after the edge max {=u32} us (last 10 s window)",
            pin.gpio,
            CORE0.core,
            if pin.slot.armed() { "armed" } else { "not armed" },
            pin.slot.storms(),
            BLACKOUT.read() / 2,
            tally.edges.load(Ordering::Relaxed),
            tally.blackouts.load(Ordering::Relaxed),
            tally.missing.load(Ordering::Relaxed),
            tally.lag_max_us.swap(0, Ordering::Relaxed)
        );
    }
    for (name, pin, timing) in [("BARO", &BARO_PIN, &BARO_TIMING), ("MAG", &MAG_PIN, &MAG_TIMING)] {
        let lags = timing.lags.drain();
        defmt::info!(
            "[STAT] {=str} sample time (SLOW_EDGE_TIME {=bool}): at the GPIO{=usize} edge {=u32}, at the wake (fallback) {=u32}; wake - edge over {=u32} paired samples: median {=u32}..{=u32} us, max {=u32} us (last 10 s window)",
            name,
            SLOW_EDGE_TIME.load(Ordering::Relaxed),
            pin.gpio,
            timing.at_edge.load(Ordering::Relaxed),
            timing.at_wake.load(Ordering::Relaxed),
            lags.count,
            lags.median_from_us,
            lags.median_to_us,
            lags.max_us
        );
    }
}
