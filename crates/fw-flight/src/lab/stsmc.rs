use super::ctl::{LawInput, TORQUE_ENVELOPE_NM, Target, TorqueLaw, wind_any};
use super::lqr::{INERTIA_MARV_TOML_CAD_NM_PER_RADS2, attitude_error_rad};

pub const SURFACE_LAG_RATIO: f32 = 0.25;

pub const GAIN_LAG_RATIO: f32 = 0.75;

pub const TWIST_GAIN_RATIO: f32 = 0.2;

pub const LAYER_ANGLE_RAD: f32 = 0.1;

pub const TWIST_TORQUE_SHARE_FRAC: f32 = 0.1;

pub const LAMBDA_PER_S: f32 = 4.761_904_7;

pub const KP_PER_S: f32 = 14.285_714;

pub const TWIST_RATE_PER_S: f32 = 2.857_142_7;

pub const LAYER_RADS: f32 = 0.476_190_48;

pub const EDGE_NM: [f32; 3] = [0.035_065_85, 0.033_696_73, 0.062_716_61];

pub const TWIST_LIMIT_NM: [f32; 3] = [
    TWIST_TORQUE_SHARE_FRAC * TORQUE_ENVELOPE_NM[0],
    TWIST_TORQUE_SHARE_FRAC * TORQUE_ENVELOPE_NM[1],
    TWIST_TORQUE_SHARE_FRAC * TORQUE_ENVELOPE_NM[2],
];

#[derive(Clone, Copy)]
struct Axis {
    inertia_nm_per_rads2: f32,
    edge_nm: f32,
    limit_nm: f32,
    envelope_nm: f32,
}

const AXES: [Axis; 3] = {
    let [j0, j1, j2] = INERTIA_MARV_TOML_CAD_NM_PER_RADS2;
    let [k0, k1, k2] = EDGE_NM;
    let [l0, l1, l2] = TWIST_LIMIT_NM;
    let [e0, e1, e2] = TORQUE_ENVELOPE_NM;
    [
        Axis { inertia_nm_per_rads2: j0, edge_nm: k0, limit_nm: l0, envelope_nm: e0 },
        Axis { inertia_nm_per_rads2: j1, edge_nm: k1, limit_nm: l1, envelope_nm: e1 },
        Axis { inertia_nm_per_rads2: j2, edge_nm: k2, limit_nm: l2, envelope_nm: e2 },
    ]
};

struct Shared {
    lambda_per_s: f32,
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
    twist_nm: &mut f32,
    a: &Axis,
    angle_rad: f32,
    rate_error_rads: f32,
    gyro_nm: f32,
    limited: bool,
    shared: &Shared,
) -> f32 {
    let layer_norm = (rate_error_rads + shared.lambda_per_s * angle_rad) / LAYER_RADS;
    let root_norm = libm::sqrtf(layer_norm.abs().max(1.0));
    let root_sign_norm = layer_norm / root_norm;
    let sign_norm = root_sign_norm / root_norm;
    let twist_next_nm = *twist_nm + shared.dt_s * TWIST_RATE_PER_S * a.edge_nm * sign_norm;
    *twist_nm = clamp_within(wind_any(*twist_nm, twist_next_nm, limited, shared.ground), a.limit_nm);
    let model_nm = a.inertia_nm_per_rads2 * shared.lambda_per_s * rate_error_rads + gyro_nm;
    clamp_within(model_nm + a.edge_nm * root_sign_norm + *twist_nm, a.envelope_nm)
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Stsmc {
    twist_nm: [f32; 3],
}

impl Stsmc {
    pub fn new() -> Self {
        Stsmc { twist_nm: [0.0; 3] }
    }

    pub fn twist_state_nm(&self) -> [f32; 3] {
        self.twist_nm
    }
}

impl TorqueLaw for Stsmc {
    fn torque_nm(&mut self, input: &LawInput) -> [f32; 3] {
        let (angle_rad, rate_ref_rads, lambda_per_s) = match input.target {
            Target::Attitude {
                attitude_quat,
                rates_ff_rads,
            } => (
                attitude_error_rad(input.nav.attitude_quat, attitude_quat),
                rates_ff_rads,
                LAMBDA_PER_S,
            ),
            Target::Rates { rates_rads } => ([0.0; 3], rates_rads, 0.0),
        };
        let shared = Shared {
            lambda_per_s,
            dt_s: input.dt_s,
            ground: input.below_ground,
        };
        let lim = input.limited;
        let [j0, j1, j2] = INERTIA_MARV_TOML_CAD_NM_PER_RADS2;
        let [m0, m1, m2] = input.rates_rads;
        let gyro_nm = [(j2 - j1) * m1 * m2, (j0 - j2) * m2 * m0, (j1 - j0) * m0 * m1];
        let [x0, x1, x2] = &AXES;
        let [a0, a1, a2] = angle_rad;
        let [s0, s1, s2] = rate_ref_rads;
        let [g0, g1, g2] = gyro_nm;
        let [v0, v1, v2] = &mut self.twist_nm;
        [
            axis(v0, x0, a0, s0 - m0, g0, lim.roll, &shared),
            axis(v1, x1, a1, s1 - m1, g1, lim.pitch, &shared),
            axis(v2, x2, a2, s2 - m2, g2, lim.yaw, &shared),
        ]
    }

    fn reset(&mut self) {
        *self = Stsmc::new();
    }
}
