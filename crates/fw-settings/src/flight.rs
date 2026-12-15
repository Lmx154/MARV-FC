use fw_core::mission::{ALT_MAX_DEFAULT_M, ALT_MIN_DEFAULT_M};
use fw_core::params::{Apply, ParamDef};
use fw_flight::step::MISSION_OFF;
use fw_flight::tuning::{ATC_GAIN_COUNT, GAIN_COUNT, GAIN_NAMES, Gains, PILOT_SPEED_XY_MAX_MPS, PILOT_SPEED_XY_MIN_MPS, Tuning};
use mavlink_device::ParamValue;

pub const SPEED_XY: &str = "PILOT_SPEED_XY";

pub const GDN_RADIUS: &str = "GDN_RADIUS";

pub const GDN_ALT_MIN: &str = "GDN_ALT_MIN";

pub const GDN_ALT_MAX: &str = "GDN_ALT_MAX";

pub const COUNT: usize = 4 + ATC_GAIN_COUNT;

pub static TABLE: [ParamDef; COUNT] = [
    ParamDef::f32(SPEED_XY, 0, Tuning::DEFAULT.pilot_speed_xy_mps, PILOT_SPEED_XY_MIN_MPS, PILOT_SPEED_XY_MAX_MPS, Apply::Live),
    ParamDef::f32(GDN_RADIUS, 0, 2.0, 0.05, 10.0, Apply::Live),
    gain(0),
    gain(1),
    gain(2),
    gain(3),
    gain(4),
    gain(5),
    gain(6),
    gain(7),
    gain(8),
    gain(9),
    gain(10),
    gain(11),
    gain(12),
    gain(13),
    ParamDef::f32(GDN_ALT_MIN, 0, ALT_MIN_DEFAULT_M, 3.0, 120.0, Apply::Live),
    ParamDef::f32(GDN_ALT_MAX, 0, ALT_MAX_DEFAULT_M, 3.0, 120.0, Apply::Live),
];

const _: () = assert!(matches!(TABLE[1].default, ParamValue::F32(v) if v == MISSION_OFF.radius_m));

pub const RATE_P_LPF: &str = "RATE_P_LPF_HZ";

pub const RATE_P_LPF_MIN_HZ: f32 = 30.0;

pub const RATE_P_LPF_MAX_HZ: f32 = 400.0;

pub const RATE_P_COUNT: usize = 1;

pub const RATE_P_AT: usize = crate::gnss::CORE0_AT - RATE_P_COUNT;

pub static RATE_P_TABLE: [ParamDef; RATE_P_COUNT] =
    [ParamDef::f32(RATE_P_LPF, 0, Tuning::DEFAULT.rate_p_lpf_hz, 0.0, RATE_P_LPF_MAX_HZ, Apply::Reboot)];

pub fn rate_p_lpf_hz(value_hz: Option<f32>) -> f32 {
    match value_hz {
        Some(hz) if (RATE_P_LPF_MIN_HZ..=RATE_P_LPF_MAX_HZ).contains(&hz) => hz,
        _ => 0.0,
    }
}

pub const PSC_COUNT: usize = GAIN_COUNT - ATC_GAIN_COUNT;

pub const PSC_AT: usize = EXC_AT - PSC_COUNT;

pub static PSC_TABLE: [ParamDef; PSC_COUNT] = [gain(14), gain(15), gain(16), gain(17), gain(18), gain(19), gain(20)];

pub const EXC_AXIS: &str = "EXC_AXIS";

pub const EXC_WAVE: &str = "EXC_WAVE";

pub const EXC_SCALE: &str = "EXC_SCALE";

pub const EXC_COUNT: usize = 3;

pub const EXC_AT: usize = crate::COUNT - EXC_COUNT;

pub static EXC_TABLE: [ParamDef; EXC_COUNT] = [
    ParamDef::i32(EXC_AXIS, 0, 0, 0, 5, Apply::Live),
    ParamDef::i32(EXC_WAVE, 0, 0, 0, 1, Apply::Live),
    ParamDef::f32(EXC_SCALE, 0, 1.0, 0.25, 1.0, Apply::Live),
];

#[allow(clippy::indexing_slicing, reason = "`i` is a literal below `GAIN_COUNT`; the table's length is checked by its type")]
const fn gain(i: usize) -> ParamDef {
    const DEFAULT: Gains = Gains::of(&Tuning::DEFAULT);
    ParamDef::f32(GAIN_NAMES[i], 0, DEFAULT.values_any[i], Gains::MIN.values_any[i], Gains::MAX.values_any[i], Apply::Live)
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use fw_core::params::Params;
    use mavlink_device::{ParamError, ParamStore, ParamValue};

    fn index_in_the_firmware_table(name: &str) -> u16 {
        u16::try_from(crate::TABLE.iter().position(|d| d.name == name).unwrap()).unwrap()
    }

    #[test]
    fn the_gain_defaults_are_the_tuning_fields_bit_for_bit() {
        let t = Tuning::DEFAULT;
        let fields = [
            ("ATC_ANG_RP_P", t.atc_ang_rp_p_per_s),
            ("ATC_ANG_YAW_P", t.atc_ang_yaw_p_per_s),
            ("ATC_RAT_RLL_P", t.atc_rat_p_nm_per_rads[0]),
            ("ATC_RAT_PIT_P", t.atc_rat_p_nm_per_rads[1]),
            ("ATC_RAT_YAW_P", t.atc_rat_p_nm_per_rads[2]),
            ("ATC_RAT_RLL_I", t.atc_rat_i_nm_per_rad[0]),
            ("ATC_RAT_PIT_I", t.atc_rat_i_nm_per_rad[1]),
            ("ATC_RAT_YAW_I", t.atc_rat_i_nm_per_rad[2]),
            ("ATC_RAT_RLL_D", t.atc_rat_d_nm_per_rads2[0]),
            ("ATC_RAT_PIT_D", t.atc_rat_d_nm_per_rads2[1]),
            ("ATC_RAT_RLL_IMAX", t.atc_rat_imax_nm[0]),
            ("ATC_RAT_PIT_IMAX", t.atc_rat_imax_nm[1]),
            ("ATC_RAT_YAW_IMAX", t.atc_rat_imax_nm[2]),
            ("ATC_RAT_FLTD", t.atc_rat_fltd_hz),
            ("PSC_POSZ_P", t.psc_posz_p_per_s),
            ("PSC_VELZ_P", t.psc_velz_p_per_s),
            ("PSC_VELZ_I", t.psc_velz_i_per_s2),
            ("PSC_VELZ_IMAX", t.psc_velz_imax_mps2),
            ("PSC_POSXY_P", t.psc_posxy_p_per_s),
            ("PSC_VELXY_P", t.psc_velxy_p_per_s),
            ("PSC_VELXY_I", t.psc_velxy_i_per_s2),
        ];
        assert_eq!(fields.len(), GAIN_COUNT);
        for (k, (name, field)) in fields.into_iter().enumerate() {
            let def = &crate::TABLE[usize::from(index_in_the_firmware_table(name))];
            let ParamValue::F32(d) = def.default else { panic!("{name}") };
            assert_eq!(d.to_bits(), field.to_bits(), "{name}");
            let (ParamValue::F32(lo), ParamValue::F32(hi)) = (def.min, def.max) else { panic!("{name}") };
            assert_eq!(lo.to_bits(), Gains::MIN.values_any[k].to_bits(), "{name}");
            assert_eq!(hi.to_bits(), Gains::MAX.values_any[k].to_bits(), "{name}");
        }
    }

    #[test]
    fn the_last_ten_parameters_are_the_seven_outer_loop_gains_then_the_excitation_off_by_default_all_live() {
        let last: std::vec::Vec<&ParamDef> = crate::TABLE.iter().skip(crate::COUNT - 10).collect();
        let names: std::vec::Vec<&str> = last.iter().map(|d| d.name).collect();
        assert_eq!(names[..7], GAIN_NAMES[ATC_GAIN_COUNT..]);
        assert_eq!(names[7..], [EXC_AXIS, EXC_WAVE, EXC_SCALE]);
        assert!(last.iter().all(|d| d.apply == Apply::Live && d.device == 0 && !d.calibration));
        let range = |k: usize| (last[k].default, last[k].min, last[k].max);
        assert_eq!(range(7), (ParamValue::I32(0), ParamValue::I32(0), ParamValue::I32(5)));
        assert_eq!(range(8), (ParamValue::I32(0), ParamValue::I32(0), ParamValue::I32(1)));
        assert_eq!(range(9), (ParamValue::F32(1.0), ParamValue::F32(0.25), ParamValue::F32(1.0)));
    }

    #[test]
    fn the_gain_range_is_the_whole_check_and_a_refused_value_leaves_the_stored_one() {
        for k in 0..GAIN_COUNT {
            let name = GAIN_NAMES[k];
            let mut p = Params::<{ crate::COUNT }>::new(&crate::TABLE).unwrap();
            let i = index_in_the_firmware_table(name);
            let (lo, hi) = (Gains::MIN.values_any[k], Gains::MAX.values_any[k]);
            assert_eq!(p.set(i, ParamValue::F32(lo)), Ok(ParamValue::F32(lo)), "{name}");
            assert_eq!(p.set(i, ParamValue::F32(hi)), Ok(ParamValue::F32(hi)), "{name}");
            let below = f32::from_bits(lo.to_bits() - 1);
            let above = f32::from_bits(hi.to_bits() + 1);
            for bad in [below, above, f32::NAN, f32::INFINITY, f32::NEG_INFINITY, 0.0, -lo] {
                assert_eq!(p.set(i, ParamValue::F32(bad)), Err(ParamError::OutOfRange), "{name} = {bad}");
            }
            assert_eq!(p.get_named(name), Some(ParamValue::F32(hi)), "{name}: a refused value leaves the stored one");
            assert!(p.set(i, ParamValue::I32(1)).is_err(), "{name}");
        }
    }

    #[test]
    fn every_parameter_as_a_non_default_value_fits_one_record_and_one_sector() {
        use fw_core::record::{self, Boot, ENTRY_LEN, Entry, HEADER_LEN, MAX_ENTRIES, SECTOR_LEN};
        assert!(crate::COUNT <= MAX_ENTRIES);
        let entries = crate::TABLE.iter().map(|def| Entry {
            name: mavlink_device::ParamName::new(def.name).unwrap(),
            value: match def.default {
                ParamValue::I32(v) => ParamValue::I32(v + 1),
                ParamValue::F32(v) => ParamValue::F32(v * 1.5 + 1.0),
            },
        });
        let mut a = [0u8; SECTOR_LEN];
        let b = [0xFFu8; SECTOR_LEN];
        let len = record::encode(1, entries, &mut a).unwrap();
        assert_eq!(len, HEADER_LEN + crate::COUNT * ENTRY_LEN + 4);
        assert!(len <= SECTOR_LEN, "{len} B");
        let Boot::Current { record, .. } = record::choose(&a, &b).boot else {
            panic!("the record is not current");
        };
        assert_eq!(record.declared_count(), crate::COUNT);
        assert_eq!(record.entries().count(), crate::COUNT);
    }

    #[test]
    fn pilot_speed_xy_range_is_enforced() {
        let mut p = Params::<{ crate::COUNT }>::new(&crate::TABLE).unwrap();
        let i = index_in_the_firmware_table(SPEED_XY);
        for ok in [3.0_f32, 5.0, 7.5, 20.0] {
            assert_eq!(p.set(i, ParamValue::F32(ok)), Ok(ParamValue::F32(ok)));
        }
        for bad in [2.99, 20.01, 0.0, -5.0, f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            assert_eq!(p.set(i, ParamValue::F32(bad)), Err(ParamError::OutOfRange), "{bad}");
        }
        assert_eq!(p.get(i), Some(ParamValue::F32(20.0)), "a refused value leaves the stored one");
        assert_eq!(p.get_named(SPEED_XY), Some(ParamValue::F32(20.0)));
    }

    #[test]
    fn the_rate_p_filter_is_last_before_the_core0_edge_stamp_reboot_class_off_by_default_and_on_only_from_30_to_400_hz() {
        let def = &crate::TABLE[RATE_P_AT];
        assert_eq!(RATE_P_AT, crate::COUNT - 15);
        assert_eq!((def.name, def.apply, def.device, def.calibration), (RATE_P_LPF, Apply::Reboot, 0, false));
        assert_eq!((def.default, def.min, def.max), (ParamValue::F32(0.0), ParamValue::F32(0.0), ParamValue::F32(400.0)));
        assert_eq!(rate_p_lpf_hz(None), 0.0);
        assert_eq!(rate_p_lpf_hz(Some(0.0)), 0.0);
        assert_eq!(rate_p_lpf_hz(Some(29.9)), 0.0);
        assert_eq!(rate_p_lpf_hz(Some(f32::NAN)), 0.0);
        assert_eq!(rate_p_lpf_hz(Some(30.0)), 30.0);
        assert_eq!(rate_p_lpf_hz(Some(150.0)), 150.0);
        assert_eq!(rate_p_lpf_hz(Some(400.0)), 400.0);
        assert_eq!(rate_p_lpf_hz(Some(400.1)), 0.0);
        let mut p = Params::<{ crate::COUNT }>::new(&crate::TABLE).unwrap();
        let i = p.find(&mavlink_device::ParamName::new(RATE_P_LPF).unwrap()).unwrap();
        assert_eq!(p.set(i, ParamValue::F32(401.0)), Err(ParamError::OutOfRange));
        assert_eq!(p.set(i, ParamValue::F32(-1.0)), Err(ParamError::OutOfRange));
        assert_eq!(p.set(i, ParamValue::F32(150.0)), Ok(ParamValue::F32(150.0)));
    }
}
