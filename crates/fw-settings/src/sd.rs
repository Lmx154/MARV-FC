use fw_core::params::{Apply, ParamDef};
use mavlink_device::marv::MarvDevice;

const DEVICE: u8 = MarvDevice::MARV_DEVICE_SD as u8;

pub const BACKEND_TYPE: &str = "LOG_BACKEND_TYPE";

pub const COUNT: usize = 1;

const DEFAULT_BACKEND_TYPE: i32 = 1;

pub static TABLE: [ParamDef; COUNT] = [ParamDef::i32(BACKEND_TYPE, DEVICE, DEFAULT_BACKEND_TYPE, 0, 1, Apply::Reboot)];

pub fn file_backend(backend_type: Option<i32>) -> bool {
    backend_type.unwrap_or(DEFAULT_BACKEND_TYPE) != 0
}

#[cfg(test)]
mod tests {
    use super::*;
    use fw_core::params::Params;
    use mavlink_device::{ParamError, ParamStore, ParamValue};

    #[test]
    fn the_parameter_is_reboot_only_and_0_or_1() {
        let mut params = Params::<COUNT>::new(&TABLE).unwrap();
        assert_eq!(params.count() as usize, COUNT);
        let def = &TABLE[0];
        assert_eq!(def.name, "LOG_BACKEND_TYPE");
        assert!(def.name.len() <= 16);
        assert_eq!(def.device, DEVICE);
        assert_eq!(def.apply, Apply::Reboot);
        assert!(!def.calibration);
        assert_eq!(def.default, ParamValue::I32(1));
        assert_eq!(params.get(0), Some(ParamValue::I32(1)));
        assert_eq!(params.set(0, ParamValue::I32(0)), Ok(ParamValue::I32(0)));
        assert_eq!(
            params.set(0, ParamValue::I32(2)),
            Err(ParamError::OutOfRange)
        );
        assert_eq!(
            params.set(0, ParamValue::I32(-1)),
            Err(ParamError::OutOfRange)
        );
        assert_eq!(params.get(0), Some(ParamValue::I32(0)));
        assert_eq!(params.take_configure_mask(), 0);
        assert_eq!(params.take_live_mask(), 0);
    }

    #[test]
    fn only_0_turns_the_card_off() {
        assert!(file_backend(None));
        assert!(file_backend(Some(1)));
        assert!(!file_backend(Some(0)));
    }
}
