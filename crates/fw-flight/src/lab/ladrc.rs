use super::ctl::{LawInput, TORQUE_ENVELOPE_NM, Target, TorqueLaw, wind_any};
use super::lqr::{INERTIA_MARV_TOML_CAD_NM_PER_RADS2, LAG_DESIGN_S, attitude_error_rad};

pub const BANDWIDTH_CTL_RADS: [f32; 3] = [23.0, 23.0, 9.0];

pub const ESO_PER_CTL_RATIO: f32 = 4.0;

pub const BANDWIDTH_ESO_RADS: [f32; 3] = [92.0, 92.0, 36.0];

pub const KP_NM_PER_RAD: [f32; 3] = [3.292_642, 3.164_083_7, 0.352_847_28];

pub const KD_NM_PER_RADS: [f32; 3] = [0.429_475_07, 0.412_706_58, 0.117_615_76];

pub const K_TORQUE_RATIO: [f32; 3] = [-2.622_500_2, -2.622_500_2, -0.417_500_05];

pub const L_RATE_PER_S: [f32; 3] = [256.952_4, 256.952_4, 88.952_385];

pub const L_TORQUE_NM_PER_RAD: [f32; 3] = [105.658_93, 101.533_56, 20.224_184];

pub const L_DIST_NM_PER_RAD: [f32; 3] = [210.729_1, 202.501_36, 22.582_226];

const POLE_LAG_PER_S: f32 = 1.0 / LAG_DESIGN_S;

#[derive(Clone, Copy, Debug)]
struct AxisGains {
    kp_nm_per_rad: f32,
    kd_nm_per_rads: f32,
    k_torque_ratio: f32,
    l_rate_per_s: f32,
    l_torque_nm_per_rad: f32,
    l_dist_nm_per_rad: f32,
    b0: f32,
    envelope_nm: f32,
}

const fn gains(kp: f32, kd: f32, kt: f32, lr: f32, lt: f32, ld: f32, inertia: f32, envelope_nm: f32) -> AxisGains {
    AxisGains {
        kp_nm_per_rad: kp,
        kd_nm_per_rads: kd,
        k_torque_ratio: kt,
        l_rate_per_s: lr,
        l_torque_nm_per_rad: lt,
        l_dist_nm_per_rad: ld,
        b0: 1.0 / inertia,
        envelope_nm,
    }
}

const AXES: [AxisGains; 3] = {
    let [kp0, kp1, kp2] = KP_NM_PER_RAD;
    let [kd0, kd1, kd2] = KD_NM_PER_RADS;
    let [kt0, kt1, kt2] = K_TORQUE_RATIO;
    let [lr0, lr1, lr2] = L_RATE_PER_S;
    let [lt0, lt1, lt2] = L_TORQUE_NM_PER_RAD;
    let [ld0, ld1, ld2] = L_DIST_NM_PER_RAD;
    let [j0, j1, j2] = INERTIA_MARV_TOML_CAD_NM_PER_RADS2;
    let [e0, e1, e2] = TORQUE_ENVELOPE_NM;
    [
        gains(kp0, kd0, kt0, lr0, lt0, ld0, j0, e0),
        gains(kp1, kd1, kt1, lr1, lt1, ld1, j1, e1),
        gains(kp2, kd2, kt2, lr2, lt2, ld2, j2, e2),
    ]
};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Eso {
    rate_rads: f32,
    torque_nm: f32,
    dist_nm: f32,
    applied_nm: f32,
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
    eso: &mut Eso,
    g: &AxisGains,
    h_s: f32,
    measured_rads: f32,
    angle_rad: f32,
    rate_ref_rads: f32,
    limited: bool,
    ground: bool,
) -> f32 {
    let envelope_nm = g.envelope_nm;
    let innovation_rads = measured_rads - eso.rate_rads;
    let rate_next = eso.rate_rads + h_s * (g.b0 * eso.torque_nm + g.l_rate_per_s * innovation_rads);
    let lag_nm = eso.applied_nm + eso.dist_nm - eso.torque_nm;
    let torque_next = eso.torque_nm + h_s * (POLE_LAG_PER_S * lag_nm + g.l_torque_nm_per_rad * innovation_rads);
    let dist_next = eso.dist_nm + h_s * g.l_dist_nm_per_rad * innovation_rads;
    eso.rate_rads = if ground { measured_rads } else { rate_next };
    eso.torque_nm = wind_any(eso.torque_nm, torque_next, false, ground);
    eso.dist_nm = clamp_within(wind_any(eso.dist_nm, dist_next, limited, ground), envelope_nm);
    let u_nm = g.kp_nm_per_rad * angle_rad + g.kd_nm_per_rads * (rate_ref_rads - eso.rate_rads)
        + g.k_torque_ratio * eso.torque_nm
        - eso.dist_nm;
    eso.applied_nm = clamp_within(u_nm, envelope_nm);
    eso.applied_nm
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Ladrc {
    eso: [Eso; 3],
}

impl Ladrc {
    pub fn new() -> Self {
        Ladrc { eso: [Eso::default(); 3] }
    }

    pub fn rate_estimate_rads(&self) -> [f32; 3] {
        self.eso.map(|e| e.rate_rads)
    }

    pub fn torque_estimate_nm(&self) -> [f32; 3] {
        self.eso.map(|e| e.torque_nm)
    }

    pub fn disturbance_estimate_nm(&self) -> [f32; 3] {
        self.eso.map(|e| e.dist_nm)
    }
}

impl TorqueLaw for Ladrc {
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
        let h_s = input.dt_s;
        let ground = input.below_ground;
        let lim = input.limited;
        let [a0, a1, a2] = angle_rad;
        let [s0, s1, s2] = rate_ref_rads;
        let [m0, m1, m2] = input.rates_rads;
        let [g0, g1, g2] = &AXES;
        let [e0, e1, e2] = &mut self.eso;
        [
            axis(e0, g0, h_s, m0, a0, s0, lim.roll, ground),
            axis(e1, g1, h_s, m1, a1, s1, lim.pitch, ground),
            axis(e2, g2, h_s, m2, a2, s2, lim.yaw, ground),
        ]
    }

    fn reset(&mut self) {
        *self = Ladrc::new();
    }
}
