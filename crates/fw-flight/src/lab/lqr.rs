use super::ctl::{LawInput, TORQUE_ENVELOPE_NM, Target, TorqueLaw, wind_any};
use crate::quat::{conj_quat, mul_quat};

pub const DESIGN_PERIOD_S: f32 = 1.25e-3;

pub const INERTIA_MARV_TOML_CAD_NM_PER_RADS2: [f32; 3] = [5.154_68e-3, 4.953_42e-3, 9.219_342e-3];

pub const LAG_UP_MARV_TOML_S: f32 = 0.045;

pub const LAG_DOWN_MARV_TOML_S: f32 = 0.06;

pub const LAG_DESIGN_S: f32 = 0.5 * (LAG_UP_MARV_TOML_S + LAG_DOWN_MARV_TOML_S);

pub const BRYSON_ANGLE_RAD: [f32; 3] = [0.15, 0.15, 0.2];

pub const BRYSON_RATE_RADS: [f32; 3] = [2.0, 2.0, 1.0];

pub const BRYSON_TORQUE_NM: [f32; 3] = [0.25, 0.25, 0.1];

pub const K_ANGLE_NM_PER_RAD: [f32; 3] = [1.638_655_2, 1.638_063_4, 0.495_976_78];

pub const K_RATE_NM_PER_RADS: [f32; 3] = [0.236_320_59, 0.233_913_53, 0.158_638_18];

pub const K_LAG_RATIO: [f32; 3] = [1.411_771, 1.441_592_6, 0.675_898];

pub fn attitude_error_rad(q_quat: [f32; 4], q_sp_quat: [f32; 4]) -> [f32; 3] {
    let mut q_e = mul_quat(conj_quat(q_quat), q_sp_quat);
    if q_e[0] < 0.0 {
        q_e = q_e.map(|v| -v);
    }
    let [_, x, y, z] = q_e;
    [2.0 * x, 2.0 * y, 2.0 * z]
}

fn axis(
    lag_nm: &mut f32,
    u_prev_nm: f32,
    a_frac: f32,
    limited: bool,
    ground: bool,
    feedback_nm: f32,
    k_lag_ratio: f32,
    envelope_nm: f32,
) -> f32 {
    let next = *lag_nm + a_frac * (u_prev_nm - *lag_nm);
    *lag_nm = wind_any(*lag_nm, next, limited, ground);
    (feedback_nm - k_lag_ratio * *lag_nm).clamp(-envelope_nm, envelope_nm)
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Lqr {
    lag_nm: [f32; 3],
    u_prev_nm: [f32; 3],
}

impl Lqr {
    pub fn new() -> Self {
        Lqr {
            lag_nm: [0.0; 3],
            u_prev_nm: [0.0; 3],
        }
    }

    pub fn lag_state_nm(&self) -> [f32; 3] {
        self.lag_nm
    }
}

impl TorqueLaw for Lqr {
    fn torque_nm(&mut self, input: &LawInput) -> [f32; 3] {
        let (angle_rad, rate_ref_rads) = match input.target {
            Target::Attitude {
                attitude_quat,
                rates_ff_rads,
            } => (
                attitude_error_rad(input.nav.attitude_quat, attitude_quat),
                rates_ff_rads,
            ),
            Target::Rates { rates_rads } => ([0.0; 3], rates_rads),
        };
        let a_frac = 1.0 - libm::expf(-input.dt_s / LAG_DESIGN_S);
        let ground = input.below_ground;
        let lim = input.limited;
        let [k0, k1, k2] = K_ANGLE_NM_PER_RAD;
        let [r0, r1, r2] = K_RATE_NM_PER_RADS;
        let [g0, g1, g2] = K_LAG_RATIO;
        let [e0, e1, e2] = TORQUE_ENVELOPE_NM;
        let [a0, a1, a2] = angle_rad;
        let [s0, s1, s2] = rate_ref_rads;
        let [m0, m1, m2] = input.rates_rads;
        let [p0, p1, p2] = self.u_prev_nm;
        let [l0, l1, l2] = &mut self.lag_nm;
        let out_nm = [
            axis(l0, p0, a_frac, lim.roll, ground, k0 * a0 + r0 * (s0 - m0), g0, e0),
            axis(l1, p1, a_frac, lim.pitch, ground, k1 * a1 + r1 * (s1 - m1), g1, e1),
            axis(l2, p2, a_frac, lim.yaw, ground, k2 * a2 + r2 * (s2 - m2), g2, e2),
        ];
        self.u_prev_nm = out_nm;
        out_nm
    }

    fn reset(&mut self) {
        *self = Lqr::new();
    }
}
