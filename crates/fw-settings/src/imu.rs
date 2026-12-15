use fw_core::calib::{ACCEL_OFFSET_MAX_MPS2, GYRO_FULL_SCALE_RADS, IMUS};
use fw_core::params::{Apply, ParamDef};
use fw_core::rotation::{self, Rotation};
use mavlink_device::marv::MarvDevice;

const IMU1: u8 = MarvDevice::MARV_DEVICE_IMU1 as u8;
const IMU2: u8 = MarvDevice::MARV_DEVICE_IMU2 as u8;

pub const GYR_OFF_RADS: [[&str; 3]; IMUS] = [
    ["IMU1_GYR_OFFX", "IMU1_GYR_OFFY", "IMU1_GYR_OFFZ"],
    ["IMU2_GYR_OFFX", "IMU2_GYR_OFFY", "IMU2_GYR_OFFZ"],
];
pub const ACC_OFF_MSS: [[&str; 3]; IMUS] = [
    ["IMU1_ACC_OFFX", "IMU1_ACC_OFFY", "IMU1_ACC_OFFZ"],
    ["IMU2_ACC_OFFX", "IMU2_ACC_OFFY", "IMU2_ACC_OFFZ"],
];
pub const DEVICES: [u8; IMUS] = [IMU1, IMU2];

pub const ACC_FS_G: [&str; IMUS] = ["IMU1_ACC_FS", "IMU2_ACC_FS"];
pub const GYR_FS_DPS: [&str; IMUS] = ["IMU1_GYR_FS", "IMU2_GYR_FS"];
pub const ODR_HZ: [&str; IMUS] = ["IMU1_ODR_HZ", "IMU2_ODR_HZ"];

pub const AHRS_ORIENTATION: &str = "AHRS_ORIENTATION";

pub const IMU1_MOUNT: Rotation = Rotation::Roll180;
pub const IMU2_MOUNT: Rotation = Rotation::Roll180;

pub const COUNT: usize = 12;
pub const SETTINGS_COUNT: usize = 6;

const fn gyr(name: &'static str, device: u8) -> ParamDef {
    ParamDef::f32(
        name,
        device,
        0.0,
        -GYRO_FULL_SCALE_RADS,
        GYRO_FULL_SCALE_RADS,
        Apply::Live,
    )
    .with_calibration()
}

const fn acc(name: &'static str, device: u8) -> ParamDef {
    ParamDef::f32(
        name,
        device,
        0.0,
        -ACCEL_OFFSET_MAX_MPS2,
        ACCEL_OFFSET_MAX_MPS2,
        Apply::Live,
    )
    .with_calibration()
}

pub static TABLE: [ParamDef; COUNT] = [
    gyr(GYR_OFF_RADS[0][0], IMU1),
    gyr(GYR_OFF_RADS[0][1], IMU1),
    gyr(GYR_OFF_RADS[0][2], IMU1),
    acc(ACC_OFF_MSS[0][0], IMU1),
    acc(ACC_OFF_MSS[0][1], IMU1),
    acc(ACC_OFF_MSS[0][2], IMU1),
    gyr(GYR_OFF_RADS[1][0], IMU2),
    gyr(GYR_OFF_RADS[1][1], IMU2),
    gyr(GYR_OFF_RADS[1][2], IMU2),
    acc(ACC_OFF_MSS[1][0], IMU2),
    acc(ACC_OFF_MSS[1][1], IMU2),
    acc(ACC_OFF_MSS[1][2], IMU2),
];

const SINGLE_SAMPLE_PATH_MAX_ODR_HZ: i32 = 800;

pub static SETTINGS: [ParamDef; SETTINGS_COUNT] = [
    ParamDef::i32("IMU1_ACC_FS", IMU1, 16, 2, 32, Apply::Reboot),
    ParamDef::i32("IMU1_GYR_FS", IMU1, 2000, 125, 4000, Apply::Reboot),
    ParamDef::i32("IMU1_ODR_HZ", IMU1, SINGLE_SAMPLE_PATH_MAX_ODR_HZ, 25, SINGLE_SAMPLE_PATH_MAX_ODR_HZ, Apply::Reboot),
    ParamDef::i32("IMU2_ACC_FS", IMU2, 16, 2, 16, Apply::Reboot),
    ParamDef::i32("IMU2_GYR_FS", IMU2, 2000, 250, 4000, Apply::Reboot),
    ParamDef::i32("IMU2_ODR_HZ", IMU2, SINGLE_SAMPLE_PATH_MAX_ODR_HZ, 25, SINGLE_SAMPLE_PATH_MAX_ODR_HZ, Apply::Reboot),
];

pub const BOARD_COUNT: usize = 1;

pub static BOARD: [ParamDef; BOARD_COUNT] = [ParamDef::i32(
    AHRS_ORIENTATION,
    0,
    0,
    rotation::MIN,
    rotation::MAX,
    Apply::Reboot,
)];

pub const EDGE_STAMP: &str = "IMU_EDGE_STAMP";

pub const STAMP_COUNT: usize = 1;

pub const STAMP_AT: usize = crate::esc::SYNC_AT - STAMP_COUNT;

pub static STAMP: [ParamDef; STAMP_COUNT] = [ParamDef::i32(EDGE_STAMP, 0, 1, 0, 1, Apply::Reboot)];

pub fn edge_stamp(value: Option<i32>) -> bool {
    value != Some(0)
}

pub fn board_rotation(value: Option<i32>) -> Rotation {
    value.and_then(Rotation::from_i32).unwrap_or_default()
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ImuSetup<C, A, G> {
    pub config: C,
    pub accel_fs: A,
    pub gyro_fs: G,
    pub period_us: u32,
    pub board: Rotation,
}

impl<C, A, G> ImuSetup<C, A, G> {
    pub fn with_board(self, board: Rotation) -> Self {
        Self { board, ..self }
    }
}

pub type Imu1Setup = ImuSetup<icm45686::Config, icm45686::AccelFullScale, icm45686::GyroFullScale>;
pub type Imu2Setup =
    ImuSetup<lsm6dsk320x::Config, lsm6dsk320x::AccelFullScale, lsm6dsk320x::GyroFullScale>;

const BAD_ACC_1: &str = "not 2, 4, 8, 16 or 32";
const BAD_ACC_2: &str = "not 2, 4, 8 or 16";
const BAD_GYR_1: &str = "not 125, 250, 500, 1000, 2000 or 4000";
const BAD_GYR_2: &str = "not 250, 500, 1000, 2000 or 4000";
const BAD_RATE: &str = "rate not offered by the chip";
const NOT_ALLOWED: &str = "combination not allowed by the chip";

const OFFERED_ODR_HZ: [u32; 6] = [25, 50, 100, 200, 400, 800];

const _: () = {
    let mut rest: &[u32] = &OFFERED_ODR_HZ;
    while let [hz, tail @ ..] = rest {
        assert!(1_000_000 % *hz == 0);
        rest = tail;
    }
    assert!(matches!(OFFERED_ODR_HZ.last(), Some(&max) if max == SINGLE_SAMPLE_PATH_MAX_ODR_HZ as u32));
};

fn period_us(odr_hz: i32) -> Option<u32> {
    u32::try_from(odr_hz)
        .ok()
        .and_then(|hz| 1_000_000u32.checked_div(hz))
}

pub fn imu1_setup(acc_fs: i32, gyr_fs: i32, odr_hz: i32) -> Result<Imu1Setup, &'static str> {
    use icm45686::{AccelFullScale, ClockSource, Config, GyroFullScale, Int1Config, Int1Mode, Odr};
    let accel_fs = match acc_fs {
        2 => AccelFullScale::G2,
        4 => AccelFullScale::G4,
        8 => AccelFullScale::G8,
        16 => AccelFullScale::G16,
        32 => AccelFullScale::G32,
        _ => return Err(BAD_ACC_1),
    };
    let gyro_fs = match gyr_fs {
        125 => GyroFullScale::Dps125,
        250 => GyroFullScale::Dps250,
        500 => GyroFullScale::Dps500,
        1000 => GyroFullScale::Dps1000,
        2000 => GyroFullScale::Dps2000,
        4000 => GyroFullScale::Dps4000,
        _ => return Err(BAD_GYR_1),
    };
    let odr = match odr_hz {
        25 => Odr::Hz25,
        50 => Odr::Hz50,
        100 => Odr::Hz100,
        200 => Odr::Hz200,
        400 => Odr::Hz400,
        800 => Odr::Hz800,
        _ => return Err(BAD_RATE),
    };
    let config = Config::new()
        .with_accel_fs(accel_fs)
        .with_gyro_fs(gyro_fs)
        .with_accel_odr(odr)
        .with_gyro_odr(odr)
        .with_clock(ClockSource::Internal)
        .with_int1(
            Int1Config::new()
                .with_data_ready(true)
                .with_mode(Int1Mode::Latched),
        );
    config.validate().map_err(|_| NOT_ALLOWED)?;
    Ok(ImuSetup {
        config,
        accel_fs,
        gyro_fs,
        period_us: period_us(odr_hz).ok_or(BAD_RATE)?,
        board: Rotation::None,
    })
}

pub fn imu2_setup(acc_fs: i32, gyr_fs: i32, odr_hz: i32) -> Result<Imu2Setup, &'static str> {
    use lsm6dsk320x::{
        AccelFullScale, Config, DataReady, DataReadyMode, GyroFullScale, HaodrSet, IntRouting, Odr,
        OperatingMode,
    };
    let accel_fs = match acc_fs {
        2 => AccelFullScale::G2,
        4 => AccelFullScale::G4,
        8 => AccelFullScale::G8,
        16 => AccelFullScale::G16,
        _ => return Err(BAD_ACC_2),
    };
    let gyro_fs = match gyr_fs {
        250 => GyroFullScale::Dps250,
        500 => GyroFullScale::Dps500,
        1000 => GyroFullScale::Dps1000,
        2000 => GyroFullScale::Dps2000,
        4000 => GyroFullScale::Dps4000,
        _ => return Err(BAD_GYR_2),
    };
    let odr = match odr_hz {
        25 => Odr::Hz30,
        50 => Odr::Hz60,
        100 => Odr::Hz120,
        200 => Odr::Hz240,
        400 => Odr::Hz480,
        800 => Odr::Hz960,
        _ => return Err(BAD_RATE),
    };
    let config = Config::new()
        .with_accel_fs(accel_fs)
        .with_accel_odr(odr)
        .with_gyro_fs(gyro_fs)
        .with_gyro_odr(odr)
        .with_mode(OperatingMode::HighAccuracyOdr(HaodrSet::Base800))
        .with_int1(IntRouting::new().with_data_ready(DataReady::new().with_accel(true)))
        .with_int2(IntRouting::new())
        .with_data_ready_mode(DataReadyMode::Latched);
    config.validate().map_err(|_| NOT_ALLOWED)?;
    Ok(ImuSetup {
        config,
        accel_fs,
        gyro_fs,
        period_us: period_us(odr_hz).ok_or(BAD_RATE)?,
        board: Rotation::None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use fw_core::params::Params;
    use mavlink_device::{ParamError, ParamName, ParamStore, ParamValue};

    const STATUSTEXT_TEXT_FIELD_BYTES: usize = 50;
    const LONGEST_NAME_PREFIX: &str = "IMU1_ACC_FS: ";

    fn name(n: &str) -> ParamName {
        ParamName::new(n).unwrap()
    }

    #[test]
    fn twelve_live_calibration_offsets_default_zero() {
        let mut p = Params::<COUNT>::new(&TABLE).unwrap();
        assert_eq!(p.count() as usize, COUNT);
        for (i, def) in TABLE.iter().enumerate() {
            let imu = i / 6;
            assert_eq!(def.device, DEVICES[imu]);
            assert!(def.name.starts_with(["IMU1_", "IMU2_"][imu]) && def.name.len() <= 16);
            assert_eq!(def.apply, Apply::Live);
            assert!(def.calibration);
            assert_eq!(def.default, ParamValue::F32(0.0));
        }
        for imu in 0..IMUS {
            for n in GYR_OFF_RADS[imu].iter().chain(ACC_OFF_MSS[imu].iter()) {
                assert!(p.find(&name(n)).is_some(), "{n}");
            }
        }
        assert_eq!(p.take_live_mask(), 0);
    }

    #[test]
    fn the_setups_with_todays_values_are_todays_configs() {
        let today1 = icm45686::Config::new()
            .with_accel_fs(icm45686::AccelFullScale::G4)
            .with_gyro_fs(icm45686::GyroFullScale::Dps250)
            .with_accel_odr(icm45686::Odr::Hz800)
            .with_gyro_odr(icm45686::Odr::Hz800)
            .with_clock(icm45686::ClockSource::Internal)
            .with_int1(
                icm45686::Int1Config::new()
                    .with_data_ready(true)
                    .with_mode(icm45686::Int1Mode::Latched),
            );
        let s1 = imu1_setup(4, 250, 800).unwrap();
        assert_eq!(s1.config, today1);
        assert_eq!((s1.accel_fs, s1.gyro_fs), (today1.accel_fs, today1.gyro_fs));
        assert_eq!(s1.period_us, 1250);
        use lsm6dsk320x as l;
        let today2 = l::Config::new()
            .with_accel_fs(l::AccelFullScale::G4)
            .with_accel_odr(l::Odr::Hz960)
            .with_gyro_fs(l::GyroFullScale::Dps500)
            .with_gyro_odr(l::Odr::Hz960)
            .with_mode(l::OperatingMode::HighAccuracyOdr(l::HaodrSet::Base800))
            .with_int1(l::IntRouting::new().with_data_ready(l::DataReady::new().with_accel(true)))
            .with_int2(l::IntRouting::new())
            .with_data_ready_mode(l::DataReadyMode::Latched);
        let s2 = imu2_setup(4, 500, 800).unwrap();
        assert_eq!(s2.config, today2);
        assert_eq!((s2.accel_fs, s2.gyro_fs), (today2.accel_fs, today2.gyro_fs));
        assert_eq!(s2.period_us, 1250);
    }

    #[test]
    fn every_offered_value_makes_a_setup_and_no_other_does() {
        let rates = OFFERED_ODR_HZ.map(|hz| hz as i32);
        for fs in 0..=40 {
            let ok1 = [2, 4, 8, 16, 32].contains(&fs);
            let ok2 = [2, 4, 8, 16].contains(&fs);
            assert_eq!(imu1_setup(fs, 2000, 800).is_ok(), ok1, "{fs}");
            assert_eq!(imu2_setup(fs, 2000, 800).is_ok(), ok2, "{fs}");
        }
        for dps in 0..=4100 {
            let ok1 = [125, 250, 500, 1000, 2000, 4000].contains(&dps);
            let ok2 = [250, 500, 1000, 2000, 4000].contains(&dps);
            assert_eq!(imu1_setup(16, dps, 800).is_ok(), ok1, "{dps}");
            assert_eq!(imu2_setup(16, dps, 800).is_ok(), ok2, "{dps}");
        }
        for hz in 0..=1700 {
            let ok = rates.contains(&hz);
            assert_eq!(imu1_setup(16, 2000, hz).is_ok(), ok, "{hz}");
            assert_eq!(imu2_setup(16, 2000, hz).is_ok(), ok, "{hz}");
            if ok {
                assert_eq!(
                    imu1_setup(16, 2000, hz).unwrap().period_us,
                    1_000_000 / hz as u32
                );
                assert_eq!(
                    imu2_setup(16, 2000, hz).unwrap().period_us,
                    1_000_000 / hz as u32
                );
            }
        }
    }

    #[test]
    fn imu2_rates_are_the_codes_of_the_high_accuracy_odr_800_set() {
        for (hz, code) in [
            (25, lsm6dsk320x::Odr::Hz30),
            (50, lsm6dsk320x::Odr::Hz60),
            (100, lsm6dsk320x::Odr::Hz120),
            (200, lsm6dsk320x::Odr::Hz240),
            (400, lsm6dsk320x::Odr::Hz480),
            (800, lsm6dsk320x::Odr::Hz960),
        ] {
            let config = imu2_setup(16, 2000, hz).unwrap().config;
            assert_eq!((config.accel_odr, config.gyro_odr), (code, code), "{hz}");
        }
    }

    #[test]
    fn an_in_range_value_the_chip_does_not_offer_is_stored_and_the_setup_refuses_it() {
        let mut p = the_firmware_store();
        let i = p.find(&name("IMU1_GYR_FS")).unwrap();
        assert_eq!(p.set(i, ParamValue::I32(126)), Ok(ParamValue::I32(126)));
        assert_eq!(imu1_setup(16, 126, 800), Err(BAD_GYR_1));
    }

    #[test]
    fn the_edge_stamp_is_last_before_the_esc_sync_reboot_class_on_by_default_and_only_0_turns_it_off() {
        let def = &crate::TABLE[STAMP_AT];
        assert_eq!(STAMP_AT, crate::COUNT - 17);
        assert_eq!((def.name, def.apply, def.device, def.calibration), (EDGE_STAMP, Apply::Reboot, 0, false));
        assert_eq!((def.default, def.min, def.max), (ParamValue::I32(1), ParamValue::I32(0), ParamValue::I32(1)));
        assert!(edge_stamp(None));
        assert!(edge_stamp(Some(1)));
        assert!(!edge_stamp(Some(0)));
        let mut p = the_firmware_store();
        let i = p.find(&name(EDGE_STAMP)).unwrap();
        assert_eq!(p.set(i, ParamValue::I32(2)), Err(ParamError::OutOfRange));
        assert_eq!(p.set(i, ParamValue::I32(0)), Ok(ParamValue::I32(0)));
    }

    #[test]
    fn the_orientation_follows_the_imu_settings_is_reboot_class_and_nothing_or_out_of_range_is_no_rotation() {
        let def = &crate::TABLE[crate::rc::RC_OFFSET + crate::rc::COUNT + SETTINGS_COUNT];
        assert_eq!((def.name, def.apply), (AHRS_ORIENTATION, Apply::Reboot));
        assert_eq!(board_rotation(None), Rotation::None);
        assert_eq!(board_rotation(Some(rotation::MAX + 1)), Rotation::None);
        assert_eq!(board_rotation(Some(rotation::MIN - 1)), Rotation::None);
        let mut p = the_firmware_store();
        let i = p.find(&name(AHRS_ORIENTATION)).unwrap();
        assert_eq!(p.set(i, ParamValue::I32(rotation::MAX + 1)), Err(ParamError::OutOfRange));
    }

    #[test]
    fn every_refusal_has_its_text_of_at_most_50_bytes() {
        assert_eq!(imu1_setup(3, 2000, 800), Err(BAD_ACC_1));
        assert_eq!(imu1_setup(16, 3, 800), Err(BAD_GYR_1));
        assert_eq!(imu1_setup(16, 2000, 3), Err(BAD_RATE));
        assert_eq!(imu2_setup(32, 2000, 800), Err(BAD_ACC_2));
        assert_eq!(imu2_setup(16, 125, 800), Err(BAD_GYR_2));
        assert_eq!(imu2_setup(16, 2000, 1600), Err(BAD_RATE));
        for text in [
            BAD_ACC_1,
            BAD_ACC_2,
            BAD_GYR_1,
            BAD_GYR_2,
            BAD_RATE,
            NOT_ALLOWED,
        ] {
            assert!(LONGEST_NAME_PREFIX.len() + text.len() <= STATUSTEXT_TEXT_FIELD_BYTES, "{text}");
        }
        assert_eq!(BAD_ACC_1, "not 2, 4, 8, 16 or 32");
        assert_eq!(BAD_GYR_1, "not 125, 250, 500, 1000, 2000 or 4000");
        assert_eq!(NOT_ALLOWED, "combination not allowed by the chip");
    }

    #[test]
    fn h2_the_imu_mounts_turn_chip_gravity_at_rest_into_minus_z_frd_and_x_forward_and_y_left_into_forward_and_right() {
        for mount in [IMU1_MOUNT, IMU2_MOUNT] {
            assert_eq!(mount.rotate_any([0.0, 0.0, 9.81]), [0.0, 0.0, -9.81]);
            assert_eq!(mount.rotate_any([1.0, 0.0, 0.0]), [1.0, 0.0, 0.0]);
            assert_eq!(mount.rotate_any([0.0, 1.0, 0.0]), [0.0, -1.0, 0.0]);
        }
    }

    fn the_firmware_store() -> Params<{ crate::COUNT }> {
        Params::<{ crate::COUNT }>::new(&crate::TABLE).unwrap()
    }

    #[test]
    fn the_six_settings_follow_rc_with_their_defaults_ranges_and_reboot_class() {
        let expected = [
            ("IMU1_ACC_FS", IMU1, 16, 2, 32),
            ("IMU1_GYR_FS", IMU1, 2000, 125, 4000),
            ("IMU1_ODR_HZ", IMU1, 800, 25, 800),
            ("IMU2_ACC_FS", IMU2, 16, 2, 16),
            ("IMU2_GYR_FS", IMU2, 2000, 250, 4000),
            ("IMU2_ODR_HZ", IMU2, 800, 25, 800),
        ];
        for (k, (n, device, default, min, max)) in expected.iter().enumerate() {
            let d = &crate::TABLE[crate::rc::RC_OFFSET + crate::rc::COUNT + k];
            assert_eq!(d.name, *n);
            assert_eq!(d.device, *device);
            assert_eq!(d.default, ParamValue::I32(*default));
            assert_eq!(d.min, ParamValue::I32(*min));
            assert_eq!(d.max, ParamValue::I32(*max));
            assert_eq!(d.apply, Apply::Reboot);
            assert_eq!(SETTINGS[k].name, *n);
        }
    }

    #[test]
    fn a_rate_above_800_hz_and_32_g_on_imu2_are_outside_the_range_and_refused_at_the_write() {
        let mut p = the_firmware_store();
        for n in ["IMU1_ODR_HZ", "IMU2_ODR_HZ"] {
            let i = p.find(&name(n)).unwrap();
            assert_eq!(p.set(i, ParamValue::I32(1600)), Err(ParamError::OutOfRange));
            assert_eq!(p.get(i), Some(ParamValue::I32(800)));
        }
        let i = p.find(&name("IMU2_ACC_FS")).unwrap();
        assert_eq!(p.set(i, ParamValue::I32(32)), Err(ParamError::OutOfRange));
        assert_eq!(p.get(i), Some(ParamValue::I32(16)));
        assert_eq!(imu2_setup(32, 2000, 800), Err(BAD_ACC_2));
        let j = p.find(&name("IMU1_ACC_FS")).unwrap();
        assert_eq!(p.set(j, ParamValue::I32(32)), Ok(ParamValue::I32(32)));
    }

    #[test]
    fn a_setting_write_applies_after_reboot_and_changes_no_live_or_configure_mask() {
        let mut p = the_firmware_store();
        let i = p.find(&name("IMU1_ODR_HZ")).unwrap();
        assert_eq!(p.set(i, ParamValue::I32(400)), Ok(ParamValue::I32(400)));
        assert_eq!(p.take_configure_mask(), 0);
        assert_eq!(p.take_live_mask(), 0);
        assert_eq!(
            p.take_notice().unwrap().kind,
            fw_core::params::NoticeKind::AppliesAfterReboot
        );
    }

    #[test]
    fn ranges_are_the_calibration_limits_and_a_set_is_live() {
        let mut p = Params::<COUNT>::new(&TABLE).unwrap();
        let g = p.find(&name("IMU2_GYR_OFFZ")).unwrap();
        let max = GYRO_FULL_SCALE_RADS;
        assert_eq!(p.set(g, ParamValue::F32(max)), Ok(ParamValue::F32(max)));
        assert_eq!(
            p.set(g, ParamValue::F32(-max * 1.01)),
            Err(ParamError::OutOfRange)
        );
        assert_eq!(
            p.set(g, ParamValue::F32(f32::NAN)),
            Err(ParamError::OutOfRange)
        );
        assert_eq!(p.take_live_mask(), 1 << IMU2);
        let a = p.find(&name("IMU1_ACC_OFFX")).unwrap();
        assert_eq!(p.set(a, ParamValue::F32(-9.8)), Ok(ParamValue::F32(-9.8)));
        assert_eq!(p.set(a, ParamValue::F32(9.81)), Err(ParamError::OutOfRange));
        assert_eq!(p.take_live_mask(), 1 << IMU1);
        assert_eq!(p.take_configure_mask(), 0);
        assert!(p.dirty());
        assert_eq!(p.reset_calibration(), 2);
        assert_eq!(p.get(g), Some(ParamValue::F32(0.0)));
        assert_eq!(p.get(a), Some(ParamValue::F32(0.0)));
    }
}
