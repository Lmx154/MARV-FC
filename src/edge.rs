use embassy_rp::Peri;
use embassy_rp::gpio::{Input, Pull};
use embassy_rp::pac;
use embassy_rp::peripherals::{PIN_7, PIN_15};
use fw_core::edge::{EdgeSlot, Level, Stamped};

pub static IMU1: EdgeSlot = EdgeSlot::new();
pub static IMU2: EdgeSlot = EdgeSlot::new();

const CORE1: usize = 1;
const IMU1_GPIO: usize = 15;
const IMU2_GPIO: usize = 7;
const PINS: [(usize, &EdgeSlot); 2] = [(IMU1_GPIO, &IMU1), (IMU2_GPIO, &IMU2)];

pub const VECTOR: usize = 16 + pac::Interrupt::IO_IRQ_BANK0 as usize;

unsafe extern "C" {
    safe fn IO_IRQ_BANK0();
}

pub extern "C" fn handler() {
    let t_us = crate::now_us();
    let proc = pac::IO_BANK0.int_proc(CORE1);
    for (gpio, slot) in PINS {
        let (reg, group) = (gpio / 8, gpio % 8);
        if slot.armed() && proc.ints(reg).read().edge_high(group) {
            pac::IO_BANK0.intr(reg).write(|w| w.set_edge_high(group, true));
            slot.stamp(t_us);
        }
    }
    IO_IRQ_BANK0();
    for (gpio, slot) in PINS {
        let (reg, group) = (gpio / 8, gpio % 8);
        if slot.armed() && !proc.inte(reg).read().edge_high(group) {
            proc.inte(reg).modify(|w| w.set_edge_high(group, true));
        }
    }
}

struct Pad(Input<'static>);

impl Level for Pad {
    fn is_high(&self) -> bool {
        self.0.is_high()
    }
}

enum Mode {
    Stamped(Stamped<'static, Pad>),
    Waited(Input<'static>),
}

pub struct Line(Mode);

impl Line {
    pub fn imu1(pin: Peri<'static, PIN_15>, stamp: bool) -> Self {
        Self::new(Input::new(pin, Pull::None), IMU1_GPIO, &IMU1, stamp)
    }

    pub fn imu2(pin: Peri<'static, PIN_7>, stamp: bool) -> Self {
        Self::new(Input::new(pin, Pull::None), IMU2_GPIO, &IMU2, stamp)
    }

    fn new(input: Input<'static>, gpio: usize, slot: &'static EdgeSlot, stamp: bool) -> Self {
        if !stamp {
            return Self(Mode::Waited(input));
        }
        let stamped = Stamped::new(Pad(input), slot);
        let (reg, group) = (gpio / 8, gpio % 8);
        pac::IO_BANK0.intr(reg).write(|w| w.set_edge_high(group, true));
        pac::IO_BANK0
            .int_proc(CORE1)
            .inte(reg)
            .modify(|w| w.set_edge_high(group, true));
        Self(Mode::Stamped(stamped))
    }

    pub fn is_high(&self) -> bool {
        match &self.0 {
            Mode::Stamped(s) => s.is_high(),
            Mode::Waited(input) => input.is_high(),
        }
    }

    pub async fn wait(&mut self) -> Option<u64> {
        match &mut self.0 {
            Mode::Stamped(s) => s.wait().await,
            Mode::Waited(input) => {
                input.wait_for_high().await;
                None
            }
        }
    }
}
