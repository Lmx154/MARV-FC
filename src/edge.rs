use embassy_rp::Peri;
use embassy_rp::gpio::{Input, Pull};
use embassy_rp::interrupt::{self, InterruptExt, Priority};
use embassy_rp::pac;
use embassy_rp::pac::common::{RW, Reg};
use embassy_rp::pac::io::regs::Int;
use embassy_rp::peripherals::{PIN_7, PIN_15};
use fw_core::edge::{Blackout, EdgeSlot, Stamped};

pub static IMU1: EdgeSlot = EdgeSlot::new();
pub static IMU2: EdgeSlot = EdgeSlot::new();
pub static BLACKOUT: Blackout = Blackout::new();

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
}
