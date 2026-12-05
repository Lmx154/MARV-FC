use fw_core::params::{Apply, ParamDef};
use mavlink_device::marv::MarvDevice;

const DEVICE: u8 = MarvDevice::MARV_DEVICE_ESC as u8;

pub const POLES: &str = "MOT_POLES";

pub const COUNT: usize = 1;

pub static TABLE: [ParamDef; COUNT] = [ParamDef::i32(POLES, DEVICE, 14, 2, 64, Apply::Live)];
