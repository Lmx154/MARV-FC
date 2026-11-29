//! The ESC's parameter: the motors' pole count, for the rpm of ESC_STATUS; and `MOT_MAP`, the allocator's map source.

use fw_core::params::{Apply, ParamDef};
use mavlink_device::marv::MarvDevice;

const DEVICE: u8 = MarvDevice::MARV_DEVICE_ESC as u8;

/// Magnets per motor (poles, not pole pairs): mechanical rpm = eRPM / (`MOT_POLES` / 2).
pub const POLES: &str = "MOT_POLES";

/// The number of ESC parameters.
pub const COUNT: usize = 1;

/// `MOT_POLES`, appended to the firmware's table at index 78: `I32`, default 14, range 2 to 64, `Live` (core 0 reads it for every message; it never reaches the flight core).
pub static TABLE: [ParamDef; COUNT] = [ParamDef::i32(POLES, DEVICE, 14, 2, 64, Apply::Live)];

/// The allocator's motor map: 0 the saved learned map (the default), 1 the card's line (decision-m4-allocator-20261129).
pub const MAP: &str = "MOT_MAP";

/// The number of motor-map parameters.
pub const MAP_COUNT: usize = 1;

/// `MOT_MAP`, appended last to the firmware's table (after `LRN_*`): `I32`, default 0, range 0 to 1, `Reboot` (read once
/// at boot; a saved learned map is used from the next boot).
pub static MAP_TABLE: [ParamDef; MAP_COUNT] = [ParamDef::i32(MAP, 0, 0, 0, 1, Apply::Reboot)];
