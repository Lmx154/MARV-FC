use fw_core::calib::GRAVITY_MPS2;
use fw_core::esc::ANSWER_US;
use marv_card::{K_F, MAX_ROTOR_SPEED};

pub fn full_thrust_ref_n(pilot_thrust_max_g: f32, weight_ref_n: f32) -> f32 {
    (pilot_thrust_max_g * weight_ref_n).min(4.0 * K_F * MAX_ROTOR_SPEED * MAX_ROTOR_SPEED)
}

pub const PILOT_SPEED_XY_MIN_MPS: f32 = 3.0;

pub const PILOT_SPEED_XY_MAX_MPS: f32 = 20.0;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tuning {
    pub atc_ang_rp_p_per_s: f32,
    pub atc_ang_yaw_p_per_s: f32,
    pub atc_rat_p_nm_per_rads: [f32; 3],
    pub atc_rat_i_nm_per_rad: [f32; 3],
    pub atc_rat_d_nm_per_rads2: [f32; 3],
    pub atc_rat_imax_nm: [f32; 3],
    pub atc_rat_fltd_hz: f32,
    pub rate_p_lpf_hz: f32,
    pub ins_gyro_lpf_hz: f32,
    pub ins_accel_lpf_hz: f32,
    pub angle_max_rad: f32,
    pub pilot_y_rate_rads: f32,
    pub pilot_thrust_max_g: f32,
    pub rc_fs_timeout_us: u64,
    pub arm_thr_max_norm: f32,
    pub ground_thrust_g: f32,
    pub nav_predict_us: u64,
    pub nav_baro_delay_us: u64,
    pub nav_baro_sigma_m: f32,
    pub nav_gate_sigma_ratio: f32,
    pub nav_aid_timeout_us: u64,
    pub nav_vrw_mps_per_sqrt_s: f32,
    pub nav_ba_rw_mps2_per_sqrt_s: f32,
    pub nav_p0_vel_mps: f32,
    pub nav_p0_ba_mps2: f32,
    pub psc_posz_p_per_s: f32,
    pub psc_velz_p_per_s: f32,
    pub psc_velz_i_per_s2: f32,
    pub psc_velz_imax_mps2: f32,
    pub pilot_speed_up_mps: f32,
    pub pilot_speed_dn_mps: f32,
    pub pilot_thr_dz_frac: f32,
    pub pilot_alt_lead_s: f32,
    pub thr_tilt_cos_min_norm: f32,
    pub thr_inverted_gain_ratio: f32,
    pub psc_posxy_p_per_s: f32,
    pub psc_velxy_p_per_s: f32,
    pub psc_velxy_i_per_s2: f32,
    pub pilot_speed_xy_mps: f32,
    pub pilot_xy_dz_frac: f32,
    pub pilot_y_dz_frac: f32,
    pub pilot_hold_speed_mps: f32,
    pub land_detect_us: u64,
    pub nav_buffer_us: u64,
    pub nav_gps_delay_us: u64,
    pub nav_gps_min_rate_hz: f32,
    pub nav_gps_pos_sigma_min_m: f32,
    pub nav_gps_vel_sigma_mps: f32,
    pub nav_gps_vd_sigma_mps: f32,
    pub nav_gps_course_min_mps: f32,
    pub nav_noaid_sigma_m: f32,
    pub nav_noaid_sigma_dis_m: f32,
    pub nav_p0_tilt_rad: f32,
    pub nav_p0_bg_rads: f32,
    pub nav_arw_rad_per_sqrt_s: f32,
    pub nav_bg_rw_rads_per_sqrt_s: f32,
    pub nav_heading_valid_sigma_rad: f32,
    pub nav_mag_heading_sigma_rad: f32,
    pub nav_mag_fuse_us: u64,
    pub nav_gps_spd_ratio: f32,
    pub nav_gps_spd_min_mps: f32,
    pub nav_mag_declination_rad: f32,
    pub nav_out_tau_vel_s: f32,
    pub nav_out_tau_pos_s: f32,
    pub nav_out_att_gain_frac: f32,
    pub nav_out_int_gain_ratio: f32,
    pub notch_harmonics: usize,
    pub notch_q_ratio: f32,
    pub notch_min_hz: f32,
    pub notch_fade_hz: f32,
    pub notch_max_fs_frac: f32,
    pub notch_hold_us: u64,
}

impl Tuning {
    pub const DEFAULT: Tuning = Tuning {
        atc_ang_rp_p_per_s: 4.5,
        atc_ang_yaw_p_per_s: 1.35,
        atc_rat_p_nm_per_rads: [0.166, 0.159, 0.0886],
        atc_rat_i_nm_per_rad: [0.166, 0.159, 0.00886],
        atc_rat_d_nm_per_rads2: [7.46e-3, 7.16e-3, 0.0],
        atc_rat_imax_nm: [0.273, 0.249, 0.0355],
        atc_rat_fltd_hz: 20.0,
        rate_p_lpf_hz: 0.0,
        ins_gyro_lpf_hz: 60.0,
        ins_accel_lpf_hz: 10.0,
        angle_max_rad: 30.0_f32.to_radians(),
        pilot_y_rate_rads: 150.0_f32.to_radians(),
        pilot_thrust_max_g: 2.0,
        rc_fs_timeout_us: 1_000_000,
        arm_thr_max_norm: 0.05,
        ground_thrust_g: 0.5 / 0.7,
        nav_predict_us: 10_000,
        nav_baro_delay_us: 11_500,
        nav_baro_sigma_m: 2.0,
        nav_gate_sigma_ratio: 5.0,
        nav_aid_timeout_us: 5_000_000,
        nav_vrw_mps_per_sqrt_s: 0.05,
        nav_ba_rw_mps2_per_sqrt_s: 3e-3,
        nav_p0_vel_mps: 0.5,
        nav_p0_ba_mps2: 0.2,
        nav_buffer_us: 500_000,
        nav_gps_delay_us: 70_000,
        nav_gps_min_rate_hz: 1000.0 / 245.0,
        nav_gps_pos_sigma_min_m: 0.3,
        nav_gps_vel_sigma_mps: 0.2,
        nav_gps_vd_sigma_mps: 0.5,
        nav_gps_course_min_mps: 0.3,
        nav_noaid_sigma_m: 10.0,
        nav_noaid_sigma_dis_m: 0.5,
        nav_p0_tilt_rad: 0.1,
        nav_p0_bg_rads: 0.1,
        nav_arw_rad_per_sqrt_s: 1e-3,
        nav_bg_rw_rads_per_sqrt_s: 1e-4,
        nav_heading_valid_sigma_rad: 0.262,
        nav_mag_heading_sigma_rad: 0.218,
        nav_mag_fuse_us: 1_000_000,
        nav_gps_spd_ratio: 0.3,
        nav_gps_spd_min_mps: 0.5,
        nav_mag_declination_rad: 3.195_f32.to_radians(),
        psc_posz_p_per_s: 1.0,
        psc_velz_p_per_s: 4.0,
        psc_velz_i_per_s2: 2.0,
        psc_velz_imax_mps2: GRAVITY_MPS2,
        pilot_speed_up_mps: 3.0,
        pilot_speed_dn_mps: 1.5,
        pilot_thr_dz_frac: 0.10,
        pilot_alt_lead_s: 1.0,
        thr_tilt_cos_min_norm: 0.1,
        thr_inverted_gain_ratio: 10.0,
        nav_out_tau_vel_s: 0.25,
        nav_out_tau_pos_s: 0.25,
        nav_out_att_gain_frac: 0.5,
        nav_out_int_gain_ratio: 0.1,
        notch_harmonics: 3,
        notch_q_ratio: 5.0,
        notch_min_hz: 50.0,
        notch_fade_hz: 10.0,
        notch_max_fs_frac: 0.48,
        notch_hold_us: ANSWER_US,
        psc_posxy_p_per_s: 0.95,
        psc_velxy_p_per_s: 1.8,
        psc_velxy_i_per_s2: 0.4,
        pilot_speed_xy_mps: 5.0,
        pilot_xy_dz_frac: 0.10,
        pilot_y_dz_frac: 0.0375,
        pilot_hold_speed_mps: 0.8,
        land_detect_us: 1_000_000,
    };

    pub const GUIDANCE_ACC_MPS2: f32 = 3.0;
}

pub const ATC_GAIN_COUNT: usize = 14;

pub const GAIN_COUNT: usize = 21;

pub const GAIN_NAMES: [&str; GAIN_COUNT] = [
    "ATC_ANG_RP_P",
    "ATC_ANG_YAW_P",
    "ATC_RAT_RLL_P",
    "ATC_RAT_PIT_P",
    "ATC_RAT_YAW_P",
    "ATC_RAT_RLL_I",
    "ATC_RAT_PIT_I",
    "ATC_RAT_YAW_I",
    "ATC_RAT_RLL_D",
    "ATC_RAT_PIT_D",
    "ATC_RAT_RLL_IMAX",
    "ATC_RAT_PIT_IMAX",
    "ATC_RAT_YAW_IMAX",
    "ATC_RAT_FLTD",
    "PSC_POSZ_P",
    "PSC_VELZ_P",
    "PSC_VELZ_I",
    "PSC_VELZ_IMAX",
    "PSC_POSXY_P",
    "PSC_VELXY_P",
    "PSC_VELXY_I",
];

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gains {
    pub values_any: [f32; GAIN_COUNT],
}

impl Gains {
    pub const MIN: Gains = Gains { values_any: [
        1.5,
        0.45,
        0.0553,
        0.0530,
        0.0295,
        0.0553,
        0.0530,
        0.00295,
        0.00248,
        0.00238,
        0.0910,
        0.0830,
        0.0118,
        6.66,
        0.333,
        1.33,
        0.666,
        6.02,
        0.316,
        0.60,
        0.133,
    ] };

    pub const MAX: Gains = Gains { values_any: [
        12.0,
        4.05,
        0.498,
        0.477,
        0.266,
        0.498,
        0.477,
        0.0266,
        0.0224,
        0.0215,
        0.819,
        0.747,
        0.107,
        60.0,
        3.00,
        12.0,
        6.00,
        29.4,
        1.80,
        5.40,
        1.20,
    ] };

    pub const fn of(tuning: &Tuning) -> Gains {
        let [p0, p1, p2] = tuning.atc_rat_p_nm_per_rads;
        let [i0, i1, i2] = tuning.atc_rat_i_nm_per_rad;
        let [d0, d1, _] = tuning.atc_rat_d_nm_per_rads2;
        let [m0, m1, m2] = tuning.atc_rat_imax_nm;
        Gains { values_any: [
            tuning.atc_ang_rp_p_per_s,
            tuning.atc_ang_yaw_p_per_s,
            p0,
            p1,
            p2,
            i0,
            i1,
            i2,
            d0,
            d1,
            m0,
            m1,
            m2,
            tuning.atc_rat_fltd_hz,
            tuning.psc_posz_p_per_s,
            tuning.psc_velz_p_per_s,
            tuning.psc_velz_i_per_s2,
            tuning.psc_velz_imax_mps2,
            tuning.psc_posxy_p_per_s,
            tuning.psc_velxy_p_per_s,
            tuning.psc_velxy_i_per_s2,
        ] }
    }

    pub fn in_range(&self) -> bool {
        self.values_any
            .iter()
            .zip(Self::MIN.values_any.iter().zip(Self::MAX.values_any.iter()))
            .all(|(v, (lo, hi))| (*lo..=*hi).contains(v))
    }

    pub const POS_P_TO_VEL_P_MAX_RATIO: f32 = 0.6;

    pub const VEL_I_TO_VEL_P_MAX_RATIO: f32 = 0.8;

    pub const fn ratios_ok(&self) -> bool {
        let [.., posz_p, velz_p, velz_i, _, posxy_p, velxy_p, velxy_i] = self.values_any;
        posz_p <= Self::POS_P_TO_VEL_P_MAX_RATIO * velz_p
            && velz_i <= Self::VEL_I_TO_VEL_P_MAX_RATIO * velz_p
            && posxy_p <= Self::POS_P_TO_VEL_P_MAX_RATIO * velxy_p
            && velxy_i <= Self::VEL_I_TO_VEL_P_MAX_RATIO * velxy_p
    }
}

impl Tuning {
    pub fn with_gains(self, gains: Gains) -> Tuning {
        let Gains {
            values_any: [rp, yaw, p0, p1, p2, i0, i1, i2, d0, d1, m0, m1, m2, fltd, posz_p, velz_p, velz_i, velz_imax, posxy_p, velxy_p, velxy_i],
        } = gains;
        let [_, _, d2] = self.atc_rat_d_nm_per_rads2;
        Tuning {
            atc_ang_rp_p_per_s: rp,
            atc_ang_yaw_p_per_s: yaw,
            atc_rat_p_nm_per_rads: [p0, p1, p2],
            atc_rat_i_nm_per_rad: [i0, i1, i2],
            atc_rat_d_nm_per_rads2: [d0, d1, d2],
            atc_rat_imax_nm: [m0, m1, m2],
            atc_rat_fltd_hz: fltd,
            psc_posz_p_per_s: posz_p,
            psc_velz_p_per_s: velz_p,
            psc_velz_i_per_s2: velz_i,
            psc_velz_imax_mps2: velz_imax,
            psc_posxy_p_per_s: posxy_p,
            psc_velxy_p_per_s: velxy_p,
            psc_velxy_i_per_s2: velxy_i,
            ..self
        }
    }
}

const fn bounds_are_thirds_and_triples(default: &[f32], lower: &[f32], upper: &[f32], first: bool, count: usize) -> bool {
    match (default, lower, upper) {
        _ if count == 0 => true,
        ([d, d_rest @ ..], [lo, lo_rest @ ..], [hi, hi_rest @ ..]) => {
            let lower_ok = *lo <= *d / 3.0 * 1.000_001 && *lo >= *d / 3.0 * 0.99;
            let upper_ok = if first {
                *hi < *d * 3.0
            } else {
                *hi >= *d * 3.0 * 0.999_999 && *hi <= *d * 3.0 * 1.01
            };
            lower_ok && upper_ok && bounds_are_thirds_and_triples(d_rest, lo_rest, hi_rest, false, count - 1)
        }
        _ => true,
    }
}

const _: () = assert!(
    bounds_are_thirds_and_triples(&Gains::of(&Tuning::DEFAULT).values_any, &Gains::MIN.values_any, &Gains::MAX.values_any, true, ATC_GAIN_COUNT),
    "a gain's bounds are default / 3 and default x 3 rounded outward to 3 significant figures (ATC_ANG_RP_P's upper below)"
);

const fn outer_bounds_enclose_the_defaults(default: &[f32], lower: &[f32], upper: &[f32], skip: usize) -> bool {
    match (default, lower, upper) {
        ([_, d_rest @ ..], [_, lo_rest @ ..], [_, hi_rest @ ..]) if skip > 0 => outer_bounds_enclose_the_defaults(d_rest, lo_rest, hi_rest, skip - 1),
        ([d, d_rest @ ..], [lo, lo_rest @ ..], [hi, hi_rest @ ..]) => {
            *lo > 0.0 && *lo < *d && *d < *hi && *hi < f32::INFINITY && outer_bounds_enclose_the_defaults(d_rest, lo_rest, hi_rest, 0)
        }
        _ => true,
    }
}

const _: () = assert!(
    outer_bounds_enclose_the_defaults(&Gains::of(&Tuning::DEFAULT).values_any, &Gains::MIN.values_any, &Gains::MAX.values_any, ATC_GAIN_COUNT),
    "each position, velocity and altitude gain has a positive finite lower bound below its default and an upper bound above it"
);

const _: () = assert!(Gains::of(&Tuning::DEFAULT).ratios_ok(), "the default gains satisfy the ratio rule");

const _: () = {
    let [p0, p1, p2] = Tuning::DEFAULT.atc_rat_p_nm_per_rads;
    let [i0, i1, i2] = Tuning::DEFAULT.atc_rat_i_nm_per_rad;
    let [d0, d1, _] = Tuning::DEFAULT.atc_rat_d_nm_per_rads2;
    assert!(i0 == p0, "roll rate I is rate P x 1.0");
    assert!(i1 == p1, "pitch rate I is rate P x 1.0");
    assert!(i2 >= p2 * 0.1 * 0.999_99 && i2 <= p2 * 0.1 * 1.000_01, "yaw rate I is rate P x 0.1");
    assert!(d0 / p0 >= 0.045 * 0.99 && d0 / p0 <= 0.045 * 1.01, "roll Kd/Kp is 0.045 s");
    assert!(d1 / p1 >= 0.045 * 0.99 && d1 / p1 <= 0.045 * 1.01, "pitch Kd/Kp is 0.045 s");
};

const _: () = assert!(
    PILOT_SPEED_XY_MIN_MPS <= Tuning::DEFAULT.pilot_speed_xy_mps && Tuning::DEFAULT.pilot_speed_xy_mps <= PILOT_SPEED_XY_MAX_MPS,
    "the default horizontal pilot speed is inside the accepted range"
);

const _: () = assert!(
    Tuning::DEFAULT.notch_harmonics >= 1 && Tuning::DEFAULT.notch_harmonics <= crate::notch::HARMONICS,
    "the default notch harmonics are used in full"
);

const _: () = assert!(Tuning::DEFAULT.ins_gyro_lpf_hz >= 50.0, "the gyro filter is at least 50 Hz");

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use std::string::ToString;

    fn named(t: &Tuning) -> [f32; GAIN_COUNT] {
        [
            t.atc_ang_rp_p_per_s,
            t.atc_ang_yaw_p_per_s,
            t.atc_rat_p_nm_per_rads[0],
            t.atc_rat_p_nm_per_rads[1],
            t.atc_rat_p_nm_per_rads[2],
            t.atc_rat_i_nm_per_rad[0],
            t.atc_rat_i_nm_per_rad[1],
            t.atc_rat_i_nm_per_rad[2],
            t.atc_rat_d_nm_per_rads2[0],
            t.atc_rat_d_nm_per_rads2[1],
            t.atc_rat_imax_nm[0],
            t.atc_rat_imax_nm[1],
            t.atc_rat_imax_nm[2],
            t.atc_rat_fltd_hz,
            t.psc_posz_p_per_s,
            t.psc_velz_p_per_s,
            t.psc_velz_i_per_s2,
            t.psc_velz_imax_mps2,
            t.psc_posxy_p_per_s,
            t.psc_velxy_p_per_s,
            t.psc_velxy_i_per_s2,
        ]
    }

    fn with_field(mut t: Tuning, i: usize, v: f32) -> Tuning {
        match GAIN_NAMES[i] {
            "ATC_ANG_RP_P" => t.atc_ang_rp_p_per_s = v,
            "ATC_ANG_YAW_P" => t.atc_ang_yaw_p_per_s = v,
            "ATC_RAT_RLL_P" => t.atc_rat_p_nm_per_rads[0] = v,
            "ATC_RAT_PIT_P" => t.atc_rat_p_nm_per_rads[1] = v,
            "ATC_RAT_YAW_P" => t.atc_rat_p_nm_per_rads[2] = v,
            "ATC_RAT_RLL_I" => t.atc_rat_i_nm_per_rad[0] = v,
            "ATC_RAT_PIT_I" => t.atc_rat_i_nm_per_rad[1] = v,
            "ATC_RAT_YAW_I" => t.atc_rat_i_nm_per_rad[2] = v,
            "ATC_RAT_RLL_D" => t.atc_rat_d_nm_per_rads2[0] = v,
            "ATC_RAT_PIT_D" => t.atc_rat_d_nm_per_rads2[1] = v,
            "ATC_RAT_RLL_IMAX" => t.atc_rat_imax_nm[0] = v,
            "ATC_RAT_PIT_IMAX" => t.atc_rat_imax_nm[1] = v,
            "ATC_RAT_YAW_IMAX" => t.atc_rat_imax_nm[2] = v,
            "ATC_RAT_FLTD" => t.atc_rat_fltd_hz = v,
            "PSC_POSZ_P" => t.psc_posz_p_per_s = v,
            "PSC_VELZ_P" => t.psc_velz_p_per_s = v,
            "PSC_VELZ_I" => t.psc_velz_i_per_s2 = v,
            "PSC_VELZ_IMAX" => t.psc_velz_imax_mps2 = v,
            "PSC_POSXY_P" => t.psc_posxy_p_per_s = v,
            "PSC_VELXY_P" => t.psc_velxy_p_per_s = v,
            "PSC_VELXY_I" => t.psc_velxy_i_per_s2 = v,
            other => panic!("{other}"),
        }
        t
    }

    #[test]
    fn the_names_are_the_table_and_distinct() {
        assert_eq!(GAIN_NAMES.len(), 21);
        assert_eq!(ATC_GAIN_COUNT, 14);
        for (i, a) in GAIN_NAMES.iter().enumerate() {
            assert!(GAIN_NAMES[..i].iter().all(|b| a != b), "{a}");
        }
        assert_eq!(GAIN_NAMES[0], "ATC_ANG_RP_P");
        assert_eq!(GAIN_NAMES[13], "ATC_RAT_FLTD");
        assert_eq!(
            GAIN_NAMES[14..],
            ["PSC_POSZ_P", "PSC_VELZ_P", "PSC_VELZ_I", "PSC_VELZ_IMAX", "PSC_POSXY_P", "PSC_VELXY_P", "PSC_VELXY_I"]
        );
    }

    #[test]
    fn the_defaults_round_trip_through_gains_bit_for_bit() {
        let d = Tuning::DEFAULT;
        let back = d.with_gains(Gains::of(&d));
        assert_eq!(back, d);
        assert_eq!(std::format!("{back:?}"), std::format!("{d:?}"));
        let mut other = d;
        other.atc_rat_d_nm_per_rads2[2] = 0.125;
        assert_eq!(other.with_gains(Gains::of(&d)).atc_rat_d_nm_per_rads2[2].to_bits(), 0.125f32.to_bits());
        assert_eq!(Gains::of(&d).values_any.map(f32::to_bits), named(&d).map(f32::to_bits));
    }

    #[test]
    fn changing_gain_i_changes_exactly_its_named_field() {
        let d = Tuning::DEFAULT;
        let base = Gains::of(&d);
        for i in 0..GAIN_COUNT {
            let marker = 1234.5 + i as f32;
            let mut g = base;
            g.values_any[i] = marker;
            let t = d.with_gains(g);
            let want = with_field(d, i, marker);
            assert_eq!(std::format!("{t:?}"), std::format!("{want:?}"), "{}", GAIN_NAMES[i]);
            for (j, v) in named(&t).into_iter().enumerate() {
                let expect = if i == j { marker } else { named(&d)[j] };
                assert_eq!(v.to_bits(), expect.to_bits(), "{} set, {} read", GAIN_NAMES[i], GAIN_NAMES[j]);
            }
            assert_eq!(Gains::of(&t), g, "{}", GAIN_NAMES[i]);
        }
    }

    #[test]
    fn the_defaults_are_inside_the_bounds_and_the_ends_are_accepted() {
        let d = Gains::of(&Tuning::DEFAULT);
        assert!(d.in_range());
        assert!(Gains::MIN.in_range() && Gains::MAX.in_range());
        for i in 0..GAIN_COUNT {
            let name = GAIN_NAMES[i];
            assert!(Gains::MIN.values_any[i] < d.values_any[i] && d.values_any[i] < Gains::MAX.values_any[i], "{name}");
            let below = f32::from_bits(Gains::MIN.values_any[i].to_bits() - 1);
            let above = f32::from_bits(Gains::MAX.values_any[i].to_bits() + 1);
            for (v, ok) in [
                (Gains::MIN.values_any[i], true),
                (Gains::MAX.values_any[i], true),
                (below, false),
                (above, false),
                (f32::NAN, false),
                (f32::INFINITY, false),
                (f32::NEG_INFINITY, false),
                (0.0, false),
                (-d.values_any[i], false),
            ] {
                let mut g = d;
                g.values_any[i] = v;
                assert_eq!(g.in_range(), ok, "{name} = {v}");
            }
        }
    }

    #[test]
    fn the_outer_loop_bounds_are_the_approved_table() {
        assert_eq!(Gains::MIN.values_any[14..], [0.333, 1.33, 0.666, 6.02, 0.316, 0.60, 0.133]);
        assert_eq!(Gains::MAX.values_any[14..], [3.00, 12.0, 6.00, 29.4, 1.80, 5.40, 1.20]);
        assert_eq!(Gains::of(&Tuning::DEFAULT).values_any[14..], [1.0, 4.0, 2.0, GRAVITY_MPS2, 0.95, 1.8, 0.4]);
    }

    fn next_up(v: f32) -> f32 {
        f32::from_bits(v.to_bits() + 1)
    }

    fn next_down(v: f32) -> f32 {
        f32::from_bits(v.to_bits() - 1)
    }

    #[test]
    fn the_ratio_rule_holds_at_the_limit_and_fails_just_outside_each() {
        let d = Gains::of(&Tuning::DEFAULT);
        assert!(d.ratios_ok());
        assert!(Gains::MIN.ratios_ok() && Gains::MAX.ratios_ok());
        assert_eq!((Gains::POS_P_TO_VEL_P_MAX_RATIO, Gains::VEL_I_TO_VEL_P_MAX_RATIO), (0.6, 0.8));
        let [pos_z, vel_z, i_z, pos_xy, vel_xy, i_xy] = [14, 15, 16, 18, 19, 20];
        for (dep, parent, ratio) in [
            (pos_z, vel_z, Gains::POS_P_TO_VEL_P_MAX_RATIO),
            (i_z, vel_z, Gains::VEL_I_TO_VEL_P_MAX_RATIO),
            (pos_xy, vel_xy, Gains::POS_P_TO_VEL_P_MAX_RATIO),
            (i_xy, vel_xy, Gains::VEL_I_TO_VEL_P_MAX_RATIO),
        ] {
            let limit = ratio * d.values_any[parent];
            for (v, ok) in [
                (next_down(limit), true),
                (limit, true),
                (next_up(limit), false),
                (limit * 1.01, false),
                (f32::NAN, false),
                (f32::INFINITY, false),
            ] {
                let mut g = d;
                g.values_any[dep] = v;
                assert_eq!(g.ratios_ok(), ok, "{} = {v}", GAIN_NAMES[dep]);
            }
            let mut g = d;
            g.values_any[parent] = f32::NAN;
            assert!(!g.ratios_ok(), "{} NaN", GAIN_NAMES[parent]);
            let mut g = d;
            g.values_any[dep] = limit * 1.5;
            g.values_any[parent] = d.values_any[parent] * 1.6;
            assert!(g.ratios_ok(), "a larger parent admits a larger {}", GAIN_NAMES[dep]);
        }
    }

    #[test]
    fn in_range_does_not_include_the_ratio_rule() {
        let mut g = Gains::of(&Tuning::DEFAULT);
        g.values_any[14] = Gains::MAX.values_any[14];
        assert!(g.in_range() && !g.ratios_ok());
    }

    #[test]
    fn the_defaults_and_the_bounds_survive_the_text_round_trip() {
        let sets = [("default", Gains::of(&Tuning::DEFAULT)), ("min", Gains::MIN), ("max", Gains::MAX)];
        for (which, g) in sets {
            for (name, d) in GAIN_NAMES.iter().zip(g.values_any) {
                let back = d.to_string().parse::<f64>().unwrap() as f32;
                assert_eq!(back.to_bits(), d.to_bits(), "{which} {name}: {d}");
            }
        }
    }

    #[test]
    fn full_thrust_is_the_pilots_multiple_of_the_weight_capped_by_four_rotors() {
        let weight = crate::RIG_MASS_KG * GRAVITY_MPS2;
        let rotors = 4.0 * K_F * MAX_ROTOR_SPEED * MAX_ROTOR_SPEED;
        assert_eq!(full_thrust_ref_n(1.0, weight), weight);
        assert_eq!(full_thrust_ref_n(Tuning::DEFAULT.pilot_thrust_max_g, weight), 2.0 * weight, "the default makes the stick one straight line");
        assert!(full_thrust_ref_n(Tuning::DEFAULT.pilot_thrust_max_g, weight) < rotors);
        assert_eq!(full_thrust_ref_n(1e6, weight), rotors);
    }
}
