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

pub const SYNC: &str = "ESC_SYNC";

pub const SYNC_COUNT: usize = 1;

pub const SYNC_AT: usize = crate::flight::RATE_P_AT - SYNC_COUNT;

pub static SYNC_TABLE: [ParamDef; SYNC_COUNT] = [ParamDef::i32(SYNC, 0, 1, 0, 2, Apply::Reboot)];

pub fn sync(value: Option<i32>) -> bool {
    value != Some(0)
}

pub fn exchange_first(value: Option<i32>) -> bool {
    value == Some(2)
}

#[cfg(test)]
mod tests {
    use super::*;
    use fw_core::params::Params;
    use mavlink_device::{ParamError, ParamName, ParamStore};

    #[test]
    fn the_esc_sync_is_last_before_the_rate_p_filter_reboot_class_on_by_default_only_0_turns_it_off_and_2_sends_before_the_log() {
        let def = &crate::TABLE[SYNC_AT];
        assert_eq!(SYNC_AT, crate::COUNT - 16);
        assert_eq!((def.name, def.apply, def.device, def.calibration), (SYNC, Apply::Reboot, 0, false));
        assert_eq!((def.default, def.min, def.max), (ParamValue::I32(1), ParamValue::I32(0), ParamValue::I32(2)));
        assert!(sync(None));
        assert!(sync(Some(1)));
        assert!(sync(Some(2)));
        assert!(!sync(Some(0)));
        assert!(exchange_first(Some(2)));
        assert!(!exchange_first(None));
        assert!(!exchange_first(Some(1)));
        assert!(!exchange_first(Some(0)));
        let mut p = Params::<{ crate::COUNT }>::new(&crate::TABLE).unwrap();
        let i = p.find(&ParamName::new(SYNC).unwrap()).unwrap();
        assert_eq!(p.set(i, ParamValue::I32(3)), Err(ParamError::OutOfRange));
        assert_eq!(p.set(i, ParamValue::I32(2)), Ok(ParamValue::I32(2)));
        assert_eq!(p.set(i, ParamValue::I32(0)), Ok(ParamValue::I32(0)));
    }
}
