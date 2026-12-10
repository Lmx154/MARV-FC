use super::ctl::{LawInput, TORQUE_ENVELOPE_NM, TorqueLaw, wind_any};
use super::lqr::{INERTIA_MARV_TOML_CAD_NM_PER_RADS2, LAG_DESIGN_S};
use super::so3::{BANDWIDTH_RADS, So3};
use crate::quat::cross_any;

pub const PREDICTOR_POLE_PER_S: f32 = BANDWIDTH_RADS;

pub const FILTER_CUTOFF_RADS: f32 = 4.0 / LAG_DESIGN_S;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Adaptive {
    rate_hat_rads: f32,
    rate_prev_rads: f32,
    sigma_nm: f32,
    stage_nm: f32,
    filtered_nm: f32,
    model_nm: f32,
    applied_nm: f32,
    u_prev_nm: f32,
}

struct Step {
    hold_frac: f32,
    phi_s: f32,
    gain_per_s: f32,
    lag_frac: f32,
    filter_frac: f32,
    ground: bool,
    fresh: bool,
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
    s: &mut Adaptive,
    step: &Step,
    inertia_nm_per_rads2: f32,
    envelope_nm: f32,
    measured_rads: f32,
    gyro_prev_nm: f32,
    baseline_nm: f32,
    limited: bool,
) -> f32 {
    let model_next_nm = s.model_nm + step.lag_frac * (s.applied_nm - s.model_nm);
    let torque_mid_nm = 0.5 * (s.model_nm + model_next_nm);
    s.model_nm = wind_any(s.model_nm, model_next_nm, false, step.ground);
    if step.ground || step.fresh {
        s.rate_hat_rads = measured_rads;
        s.sigma_nm = if step.ground { 0.0 } else { s.sigma_nm };
    } else {
        let accel_rads2 = (torque_mid_nm - gyro_prev_nm + s.sigma_nm) / inertia_nm_per_rads2;
        let rate_pred_rads =
            s.rate_prev_rads + step.hold_frac * (s.rate_hat_rads - s.rate_prev_rads) + step.phi_s * accel_rads2;
        let error_rads = rate_pred_rads - measured_rads;
        s.rate_hat_rads = rate_pred_rads;
        s.sigma_nm = clamp_within(-inertia_nm_per_rads2 * step.gain_per_s * error_rads, envelope_nm);
    }
    let stage_next_nm = s.stage_nm + step.filter_frac * (s.sigma_nm - s.stage_nm);
    s.stage_nm = wind_any(s.stage_nm, stage_next_nm, limited, step.ground);
    let filtered_next_nm = s.filtered_nm + step.filter_frac * (s.stage_nm - s.filtered_nm);
    s.filtered_nm = wind_any(s.filtered_nm, filtered_next_nm, limited, step.ground);
    s.rate_prev_rads = measured_rads;
    let u_nm = clamp_within(baseline_nm - s.filtered_nm, envelope_nm);
    s.applied_nm = s.u_prev_nm;
    s.u_prev_nm = u_nm;
    u_nm
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct GeoL1 {
    baseline: So3,
    adaptive: [Adaptive; 3],
}

impl GeoL1 {
    pub fn new() -> Self {
        GeoL1 {
            baseline: So3::new(),
            adaptive: [Adaptive::default(); 3],
        }
    }

    pub fn disturbance_estimate_nm(&self) -> [f32; 3] {
        self.adaptive.map(|a| a.sigma_nm)
    }

    pub fn adaptive_torque_nm(&self) -> [f32; 3] {
        self.adaptive.map(|a| a.filtered_nm)
    }

    pub fn rate_estimate_rads(&self) -> [f32; 3] {
        self.adaptive.map(|a| a.rate_hat_rads)
    }
}

impl TorqueLaw for GeoL1 {
    fn torque_nm(&mut self, input: &LawInput) -> [f32; 3] {
        let [b0, b1, b2] = self.baseline.torque_nm(input);
        let dt_s = input.dt_s;
        let decay_frac = -libm::expm1f(-PREDICTOR_POLE_PER_S * dt_s);
        let hold_frac = 1.0 - decay_frac;
        let phi_s = decay_frac / PREDICTOR_POLE_PER_S;
        let step = Step {
            hold_frac,
            phi_s,
            gain_per_s: if dt_s > 0.0 { hold_frac / phi_s } else { 0.0 },
            lag_frac: -libm::expm1f(-dt_s / LAG_DESIGN_S),
            filter_frac: -libm::expm1f(-FILTER_CUTOFF_RADS * dt_s),
            ground: input.below_ground,
            fresh: dt_s <= 0.0,
        };
        let [j0, j1, j2] = INERTIA_MARV_TOML_CAD_NM_PER_RADS2;
        let [a0, a1, a2] = &mut self.adaptive;
        let w_prev = [a0.rate_prev_rads, a1.rate_prev_rads, a2.rate_prev_rads];
        let [p0, p1, p2] = w_prev;
        let [g0, g1, g2] = cross_any(w_prev, [j0 * p0, j1 * p1, j2 * p2]);
        let [m0, m1, m2] = input.rates_rads;
        let [v0, v1, v2] = TORQUE_ENVELOPE_NM;
        let lim = input.limited;
        [
            axis(a0, &step, j0, v0, m0, g0, b0, lim.roll),
            axis(a1, &step, j1, v1, m1, g1, b1, lim.pitch),
            axis(a2, &step, j2, v2, m2, g2, b2, lim.yaw),
        ]
    }

    fn reset(&mut self) {
        *self = GeoL1::new();
    }
}
