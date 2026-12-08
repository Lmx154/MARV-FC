use bmm350::{Averaging, Config, ConfigError, OutputDataRate};
use fw_core::calib::MAG_OFFSET_MAX_UT;
use fw_core::params::{Apply, Candidate, ParamDef};
use fw_core::rotation::{self, Rotation};
use fw_core::sample::MagExpected;
use mavlink_device::marv::MarvDevice;
use mavlink_device::{ParamName, ParamStore, ParamValue};

const DEVICE: u8 = MarvDevice::MARV_DEVICE_MAG as u8;

pub const ODR_HZ: &str = "MAG_ODR_HZ";
pub const AVG: &str = "MAG_AVG";
pub const OFF_X: &str = "MAG_OFFX";
pub const OFF_Y: &str = "MAG_OFFY";
pub const OFF_Z: &str = "MAG_OFFZ";

pub const ORIENT: &str = "MAG_ORIENT";

pub const COUNT: usize = 5;

pub static TABLE: [ParamDef; COUNT] = [
    ParamDef::f32(ODR_HZ, DEVICE, 100.0, 1.5625, 400.0, Apply::Configure),
    ParamDef::i32(AVG, DEVICE, 2, 1, 8, Apply::Configure),
    ParamDef::f32(OFF_X, DEVICE, 0.0, -MAG_OFFSET_MAX_UT, MAG_OFFSET_MAX_UT, Apply::Live).with_calibration(),
    ParamDef::f32(OFF_Y, DEVICE, 0.0, -MAG_OFFSET_MAX_UT, MAG_OFFSET_MAX_UT, Apply::Live).with_calibration(),
    ParamDef::f32(OFF_Z, DEVICE, 0.0, -MAG_OFFSET_MAX_UT, MAG_OFFSET_MAX_UT, Apply::Live).with_calibration(),
];

pub const ORIENT_COUNT: usize = 1;

const DEFAULT_ORIENTATION: Rotation = Rotation::Roll180Yaw90;

pub static ORIENT_TABLE: [ParamDef; ORIENT_COUNT] = [ParamDef::i32(
    ORIENT,
    DEVICE,
    DEFAULT_ORIENTATION as i32,
    rotation::MIN,
    rotation::MAX,
    Apply::Live,
)];

pub const DIAG_X: &str = "MAG_DIAGX";
pub const DIAG_Y: &str = "MAG_DIAGY";
pub const DIAG_Z: &str = "MAG_DIAGZ";
pub const ODIAG_XY: &str = "MAG_ODIAGXY";
pub const ODIAG_XZ: &str = "MAG_ODIAGXZ";
pub const ODIAG_YZ: &str = "MAG_ODIAGYZ";
pub const CAL_TYPE: &str = "MAG_CAL_TYPE";
pub const FLD_UT: &str = "MAG_FLD_UT";
pub const FLD_INC: &str = "MAG_FLD_INC";
pub const HLT_STR: &str = "MAG_HLT_STR";
pub const HLT_INC: &str = "MAG_HLT_INC";

pub const CAL_TYPE_QUICK: i32 = 1;

const CAL_TYPE_NONE: i32 = 0;

pub const CAL_COUNT: usize = 11;

pub const CAL_OFFSET: usize =
    crate::COUNT - CAL_COUNT - crate::gnss::SET_COUNT - crate::flight::COUNT - crate::batt::FS_COUNT - crate::learn::COUNT - crate::hover::COUNT;

pub static CAL_TABLE: [ParamDef; CAL_COUNT] = [
    ParamDef::f32(DIAG_X, DEVICE, 1.0, 0.2, 5.0, Apply::Live).with_calibration(),
    ParamDef::f32(DIAG_Y, DEVICE, 1.0, 0.2, 5.0, Apply::Live).with_calibration(),
    ParamDef::f32(DIAG_Z, DEVICE, 1.0, 0.2, 5.0, Apply::Live).with_calibration(),
    ParamDef::f32(ODIAG_XY, DEVICE, 0.0, -1.0, 1.0, Apply::Live).with_calibration(),
    ParamDef::f32(ODIAG_XZ, DEVICE, 0.0, -1.0, 1.0, Apply::Live).with_calibration(),
    ParamDef::f32(ODIAG_YZ, DEVICE, 0.0, -1.0, 1.0, Apply::Live).with_calibration(),
    ParamDef::i32(CAL_TYPE, DEVICE, CAL_TYPE_NONE, CAL_TYPE_NONE, CAL_TYPE_GUIDED, Apply::Live).with_calibration(),
    ParamDef::f32(FLD_UT, DEVICE, 0.0, 0.0, 95.0, Apply::Live).with_calibration(),
    ParamDef::f32(FLD_INC, DEVICE, 0.0, -90.0, 90.0, Apply::Live).with_calibration(),
    ParamDef::f32(HLT_STR, DEVICE, 10.0, 1.0, 50.0, Apply::Live),
    ParamDef::f32(HLT_INC, DEVICE, 10.0, 1.0, 45.0, Apply::Live),
];

pub fn orientation(value: Option<i32>) -> Rotation {
    value
        .and_then(Rotation::from_i32)
        .unwrap_or(DEFAULT_ORIENTATION)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rate {
    pub rate_hz: f32,
    pub odr: OutputDataRate,
}

pub const RATES: [Rate; 9] = [
    Rate { rate_hz: 400.0, odr: OutputDataRate::Hz400 },
    Rate { rate_hz: 200.0, odr: OutputDataRate::Hz200 },
    Rate { rate_hz: 100.0, odr: OutputDataRate::Hz100 },
    Rate { rate_hz: 50.0, odr: OutputDataRate::Hz50 },
    Rate { rate_hz: 25.0, odr: OutputDataRate::Hz25 },
    Rate { rate_hz: 12.5, odr: OutputDataRate::Hz12_5 },
    Rate { rate_hz: 6.25, odr: OutputDataRate::Hz6_25 },
    Rate { rate_hz: 3.125, odr: OutputDataRate::Hz3_125 },
    Rate { rate_hz: 1.5625, odr: OutputDataRate::Hz1_5625 },
];

const BAD_RATE: &str = "rate not offered by the chip";
const BAD_AVG: &str = "not 1, 2, 4 or 8";
const TOO_AVERAGED: &str = "averaging too high for the rate";
const NOT_ALLOWED: &str = "combination not allowed by the chip";
const MISSING: &str = "parameter missing";

fn averaging(x: i32) -> Option<Averaging> {
    Some(match x {
        1 => Averaging::Avg1,
        2 => Averaging::Avg2,
        4 => Averaging::Avg4,
        8 => Averaging::Avg8,
        _ => return None,
    })
}

pub fn settings_to_config(rate_hz: Option<f32>, avg: Option<i32>) -> Result<Config, &'static str> {
    let rate_hz = rate_hz.ok_or(MISSING)?;
    let odr = RATES
        .iter()
        .find_map(|Rate { rate_hz: hz, odr: code }| (*hz == rate_hz).then_some(*code))
        .ok_or(BAD_RATE)?;
    let avg = averaging(avg.ok_or(MISSING)?).ok_or(BAD_AVG)?;
    let config = Config::new().with_odr(odr).with_averaging(avg);
    match config.validate() {
        Ok(()) => Ok(config),
        Err(ConfigError::AveragingTooHigh { .. }) => Err(TOO_AVERAGED),
        Err(_) => Err(NOT_ALLOWED),
    }
}

pub fn validate(candidate: &Candidate<'_>) -> Result<(), &'static str> {
    settings_to_config(candidate.f32_any(ODR_HZ), candidate.i32(AVG)).map(|_| ())
}

pub fn period_us(odr: OutputDataRate) -> u32 {
    odr.period_us()
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Calibration {
    pub offsets_ut: [f32; 3],
    pub diag_ratio: [f32; 3],
    pub odiag_ratio: [f32; 3],
}

impl Calibration {
    pub const NONE: Self = Self {
        offsets_ut: [0.0; 3],
        diag_ratio: [1.0; 3],
        odiag_ratio: [0.0; 3],
    };
}

pub fn apply_ut(raw_ut: [f32; 3], cal: &Calibration) -> [f32; 3] {
    let [rx, ry, rz] = raw_ut;
    let [ox, oy, oz] = cal.offsets_ut;
    let [xx, yy, zz] = cal.diag_ratio;
    let [xy, xz, yz] = cal.odiag_ratio;
    let (dx, dy, dz) = (rx - ox, ry - oy, rz - oz);
    [
        (xx * dx + xy * dy) + xz * dz,
        (xy * dx + yy * dy) + yz * dz,
        (xz * dx + yz * dy) + zz * dz,
    ]
}

pub const CAL_TYPE_GUIDED: i32 = 2;

const EXPECTED_AT: usize = 6;

pub fn expected(
    cal_type: Option<i32>,
    field_ut: Option<f32>,
    inclination_deg: Option<f32>,
    tol_strength_pct: Option<f32>,
    tol_inclination_deg: Option<f32>,
) -> Option<MagExpected> {
    let strength_ut = field_ut.filter(|f| *f > 0.0)?;
    if cal_type? != CAL_TYPE_GUIDED {
        return None;
    }
    Some(MagExpected {
        strength_ut,
        inclination_rad: inclination_deg?.to_radians(),
        tol_strength_frac: tol_strength_pct? / 100.0,
        tol_inclination_rad: tol_inclination_deg?.to_radians(),
    })
}

pub fn expected_from_store<P: ParamStore>(params: &P) -> Option<MagExpected> {
    let at = |k: usize| {
        u16::try_from(CAL_OFFSET + EXPECTED_AT + k)
            .ok()
            .and_then(|i| params.get(i))
    };
    let f = |k: usize| match at(k) {
        Some(ParamValue::F32(v)) => Some(v),
        _ => None,
    };
    let kind = match at(0) {
        Some(ParamValue::I32(v)) => Some(v),
        _ => None,
    };
    expected(kind, f(1), f(2), f(3), f(4))
}

pub fn write_quick_result<P: ParamStore>(params: &mut P, offsets_ut: [f32; 3]) -> bool {
    let [ox, oy, oz] = offsets_ut;
    let set = [
        (OFF_X, ParamValue::F32(ox)),
        (OFF_Y, ParamValue::F32(oy)),
        (OFF_Z, ParamValue::F32(oz)),
        (DIAG_X, ParamValue::F32(1.0)),
        (DIAG_Y, ParamValue::F32(1.0)),
        (DIAG_Z, ParamValue::F32(1.0)),
        (ODIAG_XY, ParamValue::F32(0.0)),
        (ODIAG_XZ, ParamValue::F32(0.0)),
        (ODIAG_YZ, ParamValue::F32(0.0)),
        (CAL_TYPE, ParamValue::I32(CAL_TYPE_QUICK)),
        (FLD_UT, ParamValue::F32(0.0)),
    ];
    let mut all = true;
    for (name, value) in set {
        let index = ParamName::new(name).ok().and_then(|n| params.find(&n));
        let written = index.map(|i| params.set(i, value));
        all &= matches!(written, Some(Ok(_)));
    }
    all
}

#[cfg(test)]
mod tests {
    use super::*;
    use fw_core::params::Params;
    use mavlink_device::{ParamError, ParamName, ParamStore, ParamValue};
    use std::vec::Vec;

    const AVGS: [i32; 4] = [1, 2, 4, 8];

    fn with(rate: f32, avg: i32) -> Result<Config, &'static str> {
        settings_to_config(Some(rate), Some(avg))
    }

    fn name(n: &str) -> ParamName {
        ParamName::new(n).unwrap()
    }

    #[test]
    fn defaults_are_the_drivers_bench_config() {
        assert_eq!(with(100.0, 2), Ok(Config::new()));
        assert_eq!(
            Config::new(),
            Config::new()
                .with_odr(OutputDataRate::Hz100)
                .with_averaging(Averaging::Avg2)
        );
        assert_eq!(period_us(OutputDataRate::Hz100), 10_000);
        let defaults = settings_to_config(
            match TABLE[0].default {
                ParamValue::F32(v) => Some(v),
                ParamValue::I32(_) => None,
            },
            match TABLE[1].default {
                ParamValue::I32(v) => Some(v),
                ParamValue::F32(_) => None,
            },
        );
        assert_eq!(defaults, Ok(Config::new()));
    }

    #[test]
    fn every_refusal_has_its_text() {
        assert_eq!(with(33.0, 2), Err(BAD_RATE));
        assert_eq!(with(0.0, 2), Err(BAD_RATE));
        assert_eq!(with(12.0, 2), Err(BAD_RATE));
        assert_eq!(with(100.0, 3), Err(BAD_AVG));
        assert_eq!(with(100.0, 0), Err(BAD_AVG));
        assert_eq!(with(400.0, 2), Err(TOO_AVERAGED));
        assert_eq!(with(100.0, 8), Err(TOO_AVERAGED));
        assert_eq!(settings_to_config(None, Some(2)), Err(MISSING));
        assert_eq!(settings_to_config(Some(100.0), None), Err(MISSING));
        for text in [BAD_RATE, BAD_AVG, TOO_AVERAGED, NOT_ALLOWED, MISSING] {
            assert!(
                text.len() + "MAG_ODR_HZ: ".len() <= 50,
                "a refusal text with its parameter name must fit a 50-byte STATUSTEXT: {text}"
            );
        }
    }

    #[test]
    fn every_offered_value_alone_is_accepted_or_refused_only_by_the_averaging_rule() {
        let refused_rates: Vec<f32> = RATES
            .iter()
            .map(|Rate { rate_hz: hz, .. }| *hz)
            .filter(|hz| match with(*hz, 2) {
                Ok(_) => false,
                Err(reason) => {
                    assert_eq!(reason, TOO_AVERAGED, "{hz}");
                    true
                }
            })
            .collect();
        assert_eq!(refused_rates, [400.0]);
        let refused_avgs: Vec<i32> = AVGS
            .iter()
            .copied()
            .filter(|avg| match with(100.0, *avg) {
                Ok(_) => false,
                Err(reason) => {
                    assert_eq!(reason, TOO_AVERAGED, "{avg}");
                    true
                }
            })
            .collect();
        assert_eq!(refused_avgs, [8]);
        for Rate { rate_hz: hz, odr: code } in RATES {
            assert_eq!(with(hz, 1).map(|c| c.odr), Ok(code), "{hz}");
            let p = period_us(code) as f32;
            assert!((p * hz / 1e6 - 1.0).abs() < 0.001, "{hz}");
        }
        for Rate { rate_hz: hz, odr: code } in RATES {
            let max = match code.max_averaging() {
                Averaging::Avg1 => 1,
                Averaging::Avg2 => 2,
                Averaging::Avg4 => 4,
                Averaging::Avg8 => 8,
            };
            assert!(with(hz, max).is_ok(), "{hz} x{max}");
        }
    }

    #[test]
    fn h2_the_default_orientation_turns_chip_x_right_y_forward_z_up_into_frd() {
        let ParamValue::I32(default) = ORIENT_TABLE[0].default else {
            panic!("MAG_ORIENT is an i32");
        };
        let r = orientation(Some(default));
        assert_eq!(default, 10);
        assert_eq!(r, Rotation::Roll180Yaw90);
        assert_eq!(r.rotate_any([0.0, 1.0, 0.0]), [1.0, 0.0, 0.0]);
        assert_eq!(r.rotate_any([1.0, 0.0, 0.0]), [0.0, 1.0, 0.0]);
        assert_eq!(r.rotate_any([0.0, 0.0, 1.0]), [0.0, 0.0, -1.0]);
        assert_eq!(orientation(None), r);
    }

    fn offsets(offsets_ut: [f32; 3]) -> Calibration {
        Calibration {
            offsets_ut,
            ..Calibration::NONE
        }
    }

    #[test]
    fn every_offered_rate_is_exact_in_f32_so_the_comparison_by_equality_is_exact() {
        for Rate { rate_hz: hz, .. } in RATES {
            assert_eq!(f64::from(hz) * 64.0, (f64::from(hz) * 64.0).trunc(), "{hz}");
        }
    }

    #[test]
    fn no_calibration_is_the_tables_defaults() {
        let default = |n: &str| match CAL_TABLE.iter().chain(TABLE.iter()).find(|d| d.name == n).unwrap().default {
            ParamValue::F32(v) => v,
            ParamValue::I32(_) => panic!("{n}"),
        };
        assert_eq!(
            Calibration::NONE,
            Calibration {
                offsets_ut: [default(OFF_X), default(OFF_Y), default(OFF_Z)],
                diag_ratio: [default(DIAG_X), default(DIAG_Y), default(DIAG_Z)],
                odiag_ratio: [default(ODIAG_XY), default(ODIAG_XZ), default(ODIAG_YZ)],
            }
        );
    }

    #[test]
    fn expected_from_store_reads_by_index_and_never_searches_by_name() {
        use core::cell::Cell;
        struct NoNameSearch<'a>(&'a Params<{ crate::COUNT }>, Cell<u32>);
        impl ParamStore for NoNameSearch<'_> {
            fn count(&self) -> u16 {
                self.0.count()
            }
            fn name(&self, i: u16) -> Option<ParamName> {
                self.0.name(i)
            }
            fn get(&self, i: u16) -> Option<ParamValue> {
                self.0.get(i)
            }
            fn find(&self, n: &ParamName) -> Option<u16> {
                self.1.set(self.1.get() + 1);
                self.0.find(n)
            }
            fn set(&mut self, _: u16, _: ParamValue) -> Result<ParamValue, ParamError> {
                Err(ParamError::Rejected)
            }
        }
        let p = Params::<{ crate::COUNT }>::new(&crate::TABLE).unwrap();
        let store = NoNameSearch(&p, Cell::new(0));
        let _ = expected_from_store(&store);
        assert_eq!(store.1.get(), 0);
    }

    #[test]
    fn offsets_are_subtracted_per_axis() {
        assert_eq!(
            apply_ut([30.0, -10.0, 40.0], &offsets([10.0, -5.0, 0.0])),
            [20.0, -5.0, 40.0]
        );
        assert_eq!(
            apply_ut([1.5, 2.5, 3.5], &offsets([0.0; 3])),
            [1.5, 2.5, 3.5]
        );
    }

    fn sample_minus_offset_per_axis(field_ut: [f32; 3], offsets_ut: [f32; 3]) -> [f32; 3] {
        let [x, y, z] = field_ut;
        let [ox, oy, oz] = offsets_ut;
        [x - ox, y - oy, z - oz]
    }

    #[test]
    fn with_the_default_matrix_the_output_is_sample_minus_offset_bit_for_bit_except_that_a_negative_zero_difference_may_come_out_as_positive_zero() {
        let mut state = 0x9E37_79B9_7F4A_7C15u64;
        let mut next = move || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            state
        };
        let edges = [0.0f32, -0.0, 1e-30, -1e-30, 199.99, -200.0, 200.0, 0.1, -67.25];
        let mut neg_zero = 0;
        for k in 0..200_000u32 {
            let mut pick = |range: f32| {
                let bits = next();
                if bits % 8 == 0 {
                    edges[(bits >> 8) as usize % edges.len()]
                } else {
                    ((bits >> 40) as f32 / (1u64 << 24) as f32 * 2.0 - 1.0) * range
                }
            };
            let r = [pick(400.0), pick(400.0), pick(400.0)];
            let o = [pick(200.0), pick(200.0), pick(200.0)];
            let old = sample_minus_offset_per_axis(r, o);
            let new = apply_ut(r, &offsets(o));
            for i in 0..3 {
                if old[i].to_bits() == (-0.0f32).to_bits() {
                    neg_zero += 1;
                    assert!(new[i] == old[i], "{k}: {r:?} {o:?}");
                } else {
                    assert_eq!(new[i].to_bits(), old[i].to_bits(), "{k}: {r:?} {o:?}");
                }
            }
        }
        assert!(neg_zero > 0, "the -0.0 case was exercised");
        let new = apply_ut([-0.0, 1.0, 0.0], &offsets([0.0; 3]));
        assert_eq!(new[0].to_bits(), 0.0f32.to_bits());
        assert_eq!(sample_minus_offset_per_axis([-0.0, 1.0, 0.0], [0.0; 3])[0].to_bits(), (-0.0f32).to_bits());
    }

    #[test]
    fn the_worked_vector_shared_with_the_station_bit_for_bit() {
        let cal = Calibration {
            offsets_ut: [-14.2, -4.2, 1.5],
            diag_ratio: [1.0625, 0.9375, 0.78125],
            odiag_ratio: [0.03125, -0.046875, 0.0625],
        };
        let r = [20.5f32, -3.25, 38.0];
        let d = [r[0] - cal.offsets_ut[0], r[1] - cal.offsets_ut[1], r[2] - cal.offsets_ut[2]];
        assert_eq!(d.map(f32::to_bits), [0x420A_CCCD, 0x3F73_3330, 0x4212_0000]);
        assert_eq!(
            apply_ut(r, &cal).map(f32::to_bits),
            [0x420C_C000, 0x4088_3333, 0x41D7_9666]
        );
    }

    #[test]
    fn the_quick_result_is_written_as_one_coherent_set() {
        use crate::{COUNT as ALL, TABLE as FIRMWARE};
        let mut p = Params::<ALL>::new(&FIRMWARE).unwrap();
        let before = [
            (OFF_X, ParamValue::F32(3.0)),
            (DIAG_X, ParamValue::F32(1.0625)),
            (DIAG_Z, ParamValue::F32(0.78125)),
            (ODIAG_XZ, ParamValue::F32(-0.046875)),
            (CAL_TYPE, ParamValue::I32(2)),
            (FLD_UT, ParamValue::F32(48.5)),
            (FLD_INC, ParamValue::F32(58.0)),
            (HLT_STR, ParamValue::F32(15.0)),
            (HLT_INC, ParamValue::F32(12.0)),
        ];
        for (n, v) in before {
            let i = p.find(&name(n)).unwrap();
            assert_eq!(p.set(i, v), Ok(v), "{n}");
        }
        let _ = (p.take_notice(), p.take_configure_mask(), p.take_live_mask());
        assert!(write_quick_result(&mut p, [10.0, -20.5, 30.25]));
        let expected = [
            (OFF_X, ParamValue::F32(10.0)),
            (OFF_Y, ParamValue::F32(-20.5)),
            (OFF_Z, ParamValue::F32(30.25)),
            (DIAG_X, ParamValue::F32(1.0)),
            (DIAG_Y, ParamValue::F32(1.0)),
            (DIAG_Z, ParamValue::F32(1.0)),
            (ODIAG_XY, ParamValue::F32(0.0)),
            (ODIAG_XZ, ParamValue::F32(0.0)),
            (ODIAG_YZ, ParamValue::F32(0.0)),
            (CAL_TYPE, ParamValue::I32(1)),
            (FLD_UT, ParamValue::F32(0.0)),
            (FLD_INC, ParamValue::F32(58.0)),
            (HLT_STR, ParamValue::F32(15.0)),
            (HLT_INC, ParamValue::F32(12.0)),
        ];
        for (n, v) in expected {
            assert_eq!(p.get_named(n), Some(v), "{n}");
        }
        assert_eq!(p.take_configure_mask(), 0);
        assert!(p.dirty());
        assert!(!write_quick_result(&mut p, [250.0, 0.0, 0.0]));
    }

    #[test]
    fn the_expected_field_is_none_unless_guided_with_a_field() {
        use crate::{COUNT as ALL, TABLE as FIRMWARE};
        for (k, n) in [CAL_TYPE, FLD_UT, FLD_INC, HLT_STR, HLT_INC].into_iter().enumerate() {
            assert_eq!(FIRMWARE[CAL_OFFSET + EXPECTED_AT + k].name, n);
        }
        let mut p = Params::<ALL>::new(&FIRMWARE).unwrap();
        let mut put = |p: &mut Params<ALL>, n: &str, v: ParamValue| {
            let i = p.find(&name(n)).unwrap();
            assert_eq!(p.set(i, v), Ok(v), "{n}");
        };
        assert_eq!(expected_from_store(&p), None);
        put(&mut p, FLD_UT, ParamValue::F32(48.5));
        put(&mut p, FLD_INC, ParamValue::F32(58.0));
        assert_eq!(expected_from_store(&p), None, "type 0 with a field");
        put(&mut p, CAL_TYPE, ParamValue::I32(1));
        assert_eq!(expected_from_store(&p), None, "type 1 with a field");
        put(&mut p, CAL_TYPE, ParamValue::I32(2));
        put(&mut p, FLD_UT, ParamValue::F32(0.0));
        assert_eq!(expected_from_store(&p), None, "type 2 with field 0");
        put(&mut p, FLD_UT, ParamValue::F32(48.5));
        let e = expected_from_store(&p).unwrap();
        assert_eq!(e.strength_ut, 48.5);
        assert_eq!(e.inclination_rad, 58.0f32.to_radians());
        assert_eq!(e.tol_strength_frac, 10.0f32 / 100.0);
        assert_eq!(e.tol_inclination_rad, 10.0f32.to_radians());
        put(&mut p, HLT_STR, ParamValue::F32(25.0));
        put(&mut p, HLT_INC, ParamValue::F32(5.0));
        put(&mut p, FLD_INC, ParamValue::F32(-12.5));
        let e = expected_from_store(&p).unwrap();
        assert_eq!(e.tol_strength_frac, 0.25);
        assert_eq!(e.tol_inclination_rad, 5.0f32.to_radians());
        assert_eq!(e.inclination_rad, (-12.5f32).to_radians());
        assert_eq!(expected(Some(2), Some(0.0), Some(1.0), Some(10.0), Some(10.0)), None);
        assert_eq!(expected(Some(3), Some(50.0), Some(1.0), Some(10.0), Some(10.0)), None);
        assert_eq!(expected(None, Some(50.0), Some(1.0), Some(10.0), Some(10.0)), None);
        assert_eq!(expected(Some(2), Some(50.0), Some(1.0), None, Some(10.0)), None);
    }

    #[test]
    fn the_quick_calibration_gives_the_same_offsets_whatever_calibration_is_in_force() {
        use fw_core::calib::{MagCal, MagOutcome};
        const CENTRE: [f32; 3] = [10.0, -20.0, 30.0];
        let raw = |i: u32| {
            let z = 1.0 - 2.0 * (i as f32 + 0.5) / 3_000.0;
            let r = (1.0 - z * z).sqrt();
            let a = i as f32 * 2.399_963;
            [
                CENTRE[0] + 50.0 * r * a.cos(),
                CENTRE[1] + 50.0 * r * a.sin(),
                CENTRE[2] + 50.0 * z,
            ]
        };
        let run = |fed: &dyn Fn([f32; 3]) -> [f32; 3]| {
            let mut cal = MagCal::new();
            for i in 0..3_100u32 {
                cal.push(i, 1_000_000 + i as u64 * 10_000, fed(raw(i)));
            }
            match cal.outcome() {
                MagOutcome::Done(fit) => fit.offset_ut,
                other => panic!("{other:?}"),
            }
        };
        let in_force = [
            Calibration::NONE,
            offsets([3.0, -4.0, 5.0]),
            Calibration {
                offsets_ut: [-14.2, -4.2, 1.5],
                diag_ratio: [1.0625, 0.9375, 0.78125],
                odiag_ratio: [0.03125, -0.046875, 0.0625],
            },
            Calibration {
                offsets_ut: [40.0, 0.0, -60.0],
                diag_ratio: [0.5, 2.0, 1.25],
                odiag_ratio: [-0.5, 0.25, 0.75],
            },
        ];
        let reference = run(&|r| r);
        assert!(reference.iter().zip(CENTRE).all(|(a, b)| (a - b).abs() < 0.5));
        for cal in &in_force {
            let fed = |r: [f32; 3]| {
                let _published = apply_ut(r, cal);
                r
            };
            assert_eq!(run(&fed), reference, "{cal:?}");
        }
        let cal = in_force[2];
        let undone = run(&|r| {
            let m = apply_ut(r, &cal);
            [
                m[0] + cal.offsets_ut[0],
                m[1] + cal.offsets_ut[1],
                m[2] + cal.offsets_ut[2],
            ]
        });
        assert!(
            undone.iter().zip(reference).any(|(a, b)| (a - b).abs() > 1.0),
            "undoing only the offsets of a published m is not the raw field once S is not the identity: {undone:?}"
        );
    }

    #[test]
    fn each_matrix_term_lands_in_its_row_and_column() {
        let cal = Calibration {
            offsets_ut: [0.0; 3],
            diag_ratio: [2.0, 3.0, 4.0],
            odiag_ratio: [0.5, 0.25, 0.125],
        };
        assert_eq!(apply_ut([1.0, 0.0, 0.0], &cal), [2.0, 0.5, 0.25]);
        assert_eq!(apply_ut([0.0, 1.0, 0.0], &cal), [0.5, 3.0, 0.125]);
        assert_eq!(apply_ut([0.0, 0.0, 1.0], &cal), [0.25, 0.125, 4.0]);
    }

    #[test]
    fn table_is_accepted_and_its_defaults_pass_the_validator() {
        let mut params = Params::<COUNT>::new(&TABLE).unwrap();
        assert!(params.set_validator(DEVICE, validate));
        assert_eq!(params.count() as usize, COUNT);
        for (i, def) in TABLE.iter().enumerate() {
            assert!(def.name.starts_with("MAG_") && def.name.len() <= 16);
            assert_eq!(def.device, DEVICE);
            let i = u16::try_from(i).unwrap();
            assert_eq!(params.set(i, def.default), Ok(def.default));
        }
        for def in &TABLE[2..] {
            assert_eq!(def.apply, Apply::Live);
            assert!(def.calibration);
            assert_eq!(def.default, ParamValue::F32(0.0));
        }
        for def in &TABLE[..2] {
            assert_eq!(def.apply, Apply::Configure);
            assert!(!def.calibration);
        }
        assert_eq!(params.take_configure_mask(), 0);
        assert_eq!(params.take_live_mask(), 0);
    }

    #[test]
    fn the_store_refuses_before_storing_and_offsets_are_live() {
        let mut p = Params::<COUNT>::new(&TABLE).unwrap();
        assert!(p.set_validator(DEVICE, validate));
        let avg = p.find(&name(AVG)).unwrap();
        assert_eq!(p.set(avg, ParamValue::I32(3)), Err(ParamError::Rejected));
        assert_eq!(p.take_notice().unwrap().kind.text(), BAD_AVG);
        assert_eq!(p.set(avg, ParamValue::I32(9)), Err(ParamError::OutOfRange));
        assert_eq!(p.set(avg, ParamValue::I32(8)), Err(ParamError::Rejected));
        assert_eq!(p.take_notice().unwrap().kind.text(), TOO_AVERAGED);
        assert_eq!(p.get(avg), Some(ParamValue::I32(2)));
        let odr = p.find(&name(ODR_HZ)).unwrap();
        assert_eq!(p.set(odr, ParamValue::F32(33.0)), Err(ParamError::Rejected));
        assert_eq!(
            p.set(odr, ParamValue::F32(500.0)),
            Err(ParamError::OutOfRange)
        );
        assert_eq!(
            p.set(odr, ParamValue::F32(f32::NAN)),
            Err(ParamError::OutOfRange)
        );
        assert_eq!(p.set(odr, ParamValue::F32(50.0)), Ok(ParamValue::F32(50.0)));
        assert_eq!(p.take_configure_mask(), 1 << DEVICE);
        assert_eq!(p.set(avg, ParamValue::I32(8)), Ok(ParamValue::I32(8)));
        let off = p.find(&name(OFF_X)).unwrap();
        assert_eq!(p.set(off, ParamValue::F32(10.0)), Ok(ParamValue::F32(10.0)));
        assert_eq!(p.take_configure_mask(), 1 << DEVICE);
        assert_eq!(p.take_live_mask(), 1 << DEVICE);
        assert_eq!(
            p.set(off, ParamValue::F32(250.0)),
            Err(ParamError::OutOfRange)
        );
        assert_eq!(p.reset_calibration(), 1);
        assert_eq!(p.get(off), Some(ParamValue::F32(0.0)));
    }
}
