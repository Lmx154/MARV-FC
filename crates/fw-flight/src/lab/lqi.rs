use super::ctl::{LawInput, TORQUE_ENVELOPE_NM, Target, TorqueLaw, wind_any};
use super::lqr::{self, LAG_DESIGN_S, attitude_error_rad};

pub const ANGLE_TO_RATE_PER_S: [f32; 3] = [
    lqr::K_ANGLE_NM_PER_RAD[0] / lqr::K_RATE_NM_PER_RADS[0],
    lqr::K_ANGLE_NM_PER_RAD[1] / lqr::K_RATE_NM_PER_RADS[1],
    lqr::K_ANGLE_NM_PER_RAD[2] / lqr::K_RATE_NM_PER_RADS[2],
];

pub const BRYSON_INTEGRAL_RAD: [f32; 3] = [
    0.5 * lqr::BRYSON_ANGLE_RAD[0],
    0.5 * lqr::BRYSON_ANGLE_RAD[1],
    0.5 * lqr::BRYSON_ANGLE_RAD[2],
];

pub const K_INTEGRAL_NM_PER_RAD: [f32; 3] = [3.248_876_8, 3.247_404, 0.988_133_67];

pub const K_ANGLE_NM_PER_RAD: [f32; 3] = [2.466_854_6, 2.460_273_7, 0.697_435_1];

pub const K_RATE_NM_PER_RADS: [f32; 3] = [0.432_256_22, 0.426_442_27, 0.262_292];

pub const K_LAG_RATIO: [f32; 3] = [2.128_34, 2.165_452_7, 0.996_773_9];

pub const INTEGRAL_TORQUE_SHARE_FRAC: f32 = 0.1;

pub const INTEGRAL_LIMIT_RAD: [f32; 3] = [
    DESIGN[0].integral_limit_rad,
    DESIGN[1].integral_limit_rad,
    DESIGN[2].integral_limit_rad,
];

#[derive(Clone, Copy)]
struct Design {
    k_integral_nm_per_rad: f32,
    k_angle_nm_per_rad: f32,
    k_rate_nm_per_rads: f32,
    k_lag_ratio: f32,
    angle_to_rate_per_s: f32,
    integral_limit_rad: f32,
    envelope_nm: f32,
}

const fn design(
    k_integral_nm_per_rad: f32,
    k_angle_nm_per_rad: f32,
    k_rate_nm_per_rads: f32,
    k_lag_ratio: f32,
    angle_to_rate_per_s: f32,
    envelope_nm: f32,
) -> Design {
    Design {
        k_integral_nm_per_rad,
        k_angle_nm_per_rad,
        k_rate_nm_per_rads,
        k_lag_ratio,
        angle_to_rate_per_s,
        integral_limit_rad: (1.0 + k_lag_ratio) * INTEGRAL_TORQUE_SHARE_FRAC * envelope_nm / k_integral_nm_per_rad,
        envelope_nm,
    }
}

const DESIGN: [Design; 3] = [
    design(
        K_INTEGRAL_NM_PER_RAD[0],
        K_ANGLE_NM_PER_RAD[0],
        K_RATE_NM_PER_RADS[0],
        K_LAG_RATIO[0],
        ANGLE_TO_RATE_PER_S[0],
        TORQUE_ENVELOPE_NM[0],
    ),
    design(
        K_INTEGRAL_NM_PER_RAD[1],
        K_ANGLE_NM_PER_RAD[1],
        K_RATE_NM_PER_RADS[1],
        K_LAG_RATIO[1],
        ANGLE_TO_RATE_PER_S[1],
        TORQUE_ENVELOPE_NM[1],
    ),
    design(
        K_INTEGRAL_NM_PER_RAD[2],
        K_ANGLE_NM_PER_RAD[2],
        K_RATE_NM_PER_RADS[2],
        K_LAG_RATIO[2],
        ANGLE_TO_RATE_PER_S[2],
        TORQUE_ENVELOPE_NM[2],
    ),
];

struct Shared {
    a_frac: f32,
    dt_s: f32,
    ground: bool,
}

fn clamp_within(x: f32, limit: f32) -> f32 {
    let mut out = x;
    if out < -limit {
        out = -limit;
    }
    if out > limit {
        out = limit;
    }
    out
}

fn axis(
    integral_rad: &mut f32,
    lag_nm: &mut f32,
    u_prev_nm: f32,
    angle_rad: f32,
    rate_error_rads: f32,
    limited: bool,
    shared: &Shared,
    d: &Design,
) -> f32 {
    let lag_next_nm = *lag_nm + shared.a_frac * (u_prev_nm - *lag_nm);
    *lag_nm = wind_any(*lag_nm, lag_next_nm, limited, shared.ground);
    let integral_next_rad = *integral_rad + shared.dt_s * (d.angle_to_rate_per_s * angle_rad + rate_error_rads);
    *integral_rad =
        clamp_within(wind_any(*integral_rad, integral_next_rad, limited, shared.ground), d.integral_limit_rad);
    let u_nm = d.k_integral_nm_per_rad * *integral_rad + d.k_angle_nm_per_rad * angle_rad + d.k_rate_nm_per_rads * rate_error_rads
        - d.k_lag_ratio * *lag_nm;
    clamp_within(u_nm, d.envelope_nm)
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Lqi {
    integral_rad: [f32; 3],
    lag_nm: [f32; 3],
    u_prev_nm: [f32; 3],
}

impl Lqi {
    pub fn new() -> Self {
        Lqi {
            integral_rad: [0.0; 3],
            lag_nm: [0.0; 3],
            u_prev_nm: [0.0; 3],
        }
    }

    pub fn integral_state_rad(&self) -> [f32; 3] {
        self.integral_rad
    }

    pub fn lag_state_nm(&self) -> [f32; 3] {
        self.lag_nm
    }
}

impl TorqueLaw for Lqi {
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
        let shared = Shared {
            a_frac: 1.0 - libm::expf(-input.dt_s / LAG_DESIGN_S),
            dt_s: input.dt_s,
            ground: input.below_ground,
        };
        let lim = input.limited;
        let [d0, d1, d2] = &DESIGN;
        let [a0, a1, a2] = angle_rad;
        let [s0, s1, s2] = rate_ref_rads;
        let [m0, m1, m2] = input.rates_rads;
        let [p0, p1, p2] = self.u_prev_nm;
        let [i0, i1, i2] = &mut self.integral_rad;
        let [l0, l1, l2] = &mut self.lag_nm;
        let out_nm = [
            axis(i0, l0, p0, a0, s0 - m0, lim.roll, &shared, d0),
            axis(i1, l1, p1, a1, s1 - m1, lim.pitch, &shared, d1),
            axis(i2, l2, p2, a2, s2 - m2, lim.yaw, &shared, d2),
        ];
        self.u_prev_nm = out_nm;
        out_nm
    }

    fn reset(&mut self) {
        *self = Lqi::new();
    }
}
