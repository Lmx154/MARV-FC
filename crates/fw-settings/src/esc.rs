use fw_core::params::{Apply, ParamDef};
use fw_flight::step::{NOTCH_POLES_DEFAULT, NOTCH_POLES_RANGE};
use mavlink_device::ParamValue;
use mavlink_device::marv::MarvDevice;

const DEVICE: u8 = MarvDevice::MARV_DEVICE_ESC as u8;

pub const POLES: &str = "MOT_POLES";

pub const COUNT: usize = 1;

pub static TABLE: [ParamDef; COUNT] = [ParamDef::i32(POLES, DEVICE, NOTCH_POLES_DEFAULT, 2, 64, Apply::Live)];

const _: () = assert!(
    matches!(TABLE[0].min, ParamValue::I32(v) if v == *NOTCH_POLES_RANGE.start())
        && matches!(TABLE[0].max, ParamValue::I32(v) if v == *NOTCH_POLES_RANGE.end())
);
