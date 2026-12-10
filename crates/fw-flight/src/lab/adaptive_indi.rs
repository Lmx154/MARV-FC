use super::ctl::{LawInput, TORQUE_ENVELOPE_NM, Target, TorqueLaw, wind_any};
use super::indi::{FILTER_TIME_S, ROTOR_ARM_M, rotor_torque_nm, usable_rotor_hz};
use super::lqr::{
    INERTIA_MARV_TOML_CAD_NM_PER_RADS2, K_ANGLE_NM_PER_RAD, K_LAG_RATIO, K_RATE_NM_PER_RADS, LAG_DESIGN_S,
    LAG_DOWN_MARV_TOML_S, LAG_UP_MARV_TOML_S, attitude_error_rad,
};
use fw_core::esc::LINES;
use marv_card::MIX;

pub const GAIN_START_RATIO: f32 = 1.0;

pub const GAIN_MIN_RATIO: f32 = 0.5;

pub const GAIN_MAX_RATIO: f32 = 1.5;

pub const FORGET_FRAC: f32 = 0.998;

pub const ESTIMATE_START_COV: f32 = 100.0;

pub const ESTIMATE_MAX_COV: f32 = 1000.0;

pub const EXCITE_NM: [f32; 3] = [2e-3, 2e-3, 1e-3];

pub const SETTLE_S: f32 = 0.1;

fn clamp_range(x: f32, lo: f32, hi: f32) -> f32 {
    let mut out = x;
    if out < lo {
        out = lo;
    }
    if out > hi {
        out = hi;
    }
    out
}

fn clamp_within(x: f32, limit: f32) -> f32 {
    clamp_range(x, -limit, limit)
}

fn clamp_envelope(v_nm: [f32; 3]) -> [f32; 3] {
    let mut out = v_nm;
    for (o, e) in out.iter_mut().zip(TORQUE_ENVELOPE_NM) {
        *o = clamp_within(*o, e);
    }
    out
}

fn lowpass(state: &mut [f32; 2], a_frac: f32, x: f32) -> f32 {
    state[0] += a_frac * (x - state[0]);
    state[1] += a_frac * (state[0] - state[1]);
    state[1]
}

#[derive(Clone, Copy)]
struct Design {
    inertia_nm_per_rads2: f32,
    k_angle_nm_per_rad: f32,
    k_rate_nm_per_rads: f32,
    k_lag_ratio: f32,
    envelope_nm: f32,
    excite_nm: f32,
}

const DESIGN: [Design; 3] = designs();

const fn designs() -> [Design; 3] {
    let [j0, j1, j2] = INERTIA_MARV_TOML_CAD_NM_PER_RADS2;
    let [k0, k1, k2] = K_ANGLE_NM_PER_RAD;
    let [r0, r1, r2] = K_RATE_NM_PER_RADS;
    let [g0, g1, g2] = K_LAG_RATIO;
    let [e0, e1, e2] = TORQUE_ENVELOPE_NM;
    let [x0, x1, x2] = EXCITE_NM;
    [design(j0, k0, r0, g0, e0, x0), design(j1, k1, r1, g1, e1, x1), design(j2, k2, r2, g2, e2, x2)]
}

const fn design(j: f32, k: f32, r: f32, g: f32, e: f32, x: f32) -> Design {
    Design {
        inertia_nm_per_rads2: j,
        k_angle_nm_per_rad: k,
        k_rate_nm_per_rads: r,
        k_lag_ratio: g,
        envelope_nm: e,
        excite_nm: x,
    }
}

struct Sample {
    angle_rad: f32,
    reference_rads: f32,
    rate_rads: f32,
    source_nm: f32,
    limited: bool,
}

struct Shared {
    dt_s: f32,
    filter_frac: f32,
    lag_frac: f32,
    ground: bool,
    prime: bool,
    adapt: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Axis {
    accel_filter_nm: [f32; 2],
    torque_filter_nm: [f32; 2],
    rate_prev_rads: f32,
    source_prev_nm: f32,
    accel_nm: f32,
    accel_prev_nm: f32,
    torque_prev_nm: f32,
    feedback_nm: f32,
    lag_nm: f32,
    virtual_prev_nm: f32,
    gain_ratio: f32,
    estimate_cov: f32,
}

impl Axis {
    const START: Axis = Axis {
        accel_filter_nm: [0.0; 2],
        torque_filter_nm: [0.0; 2],
        rate_prev_rads: 0.0,
        source_prev_nm: 0.0,
        accel_nm: 0.0,
        accel_prev_nm: 0.0,
        torque_prev_nm: 0.0,
        feedback_nm: 0.0,
        lag_nm: 0.0,
        virtual_prev_nm: 0.0,
        gain_ratio: GAIN_START_RATIO,
        estimate_cov: ESTIMATE_START_COV,
    };

    fn adapt(&mut self, regressor_nm: f32, response_nm: f32) -> bool {
        let den = FORGET_FRAC + self.estimate_cov * regressor_nm * regressor_nm;
        let gain = self.estimate_cov * regressor_nm / den;
        let next_ratio = self.gain_ratio + gain * (response_nm - self.gain_ratio * regressor_nm);
        let next_cov = self.estimate_cov / den;
        if !(next_ratio.is_finite() && next_cov.is_finite()) {
            return false;
        }
        self.gain_ratio = clamp_range(next_ratio, GAIN_MIN_RATIO, GAIN_MAX_RATIO);
        self.estimate_cov = clamp_range(next_cov, 0.0, ESTIMATE_MAX_COV);
        true
    }

    fn step(&mut self, d: &Design, s: &Sample, c: &Shared) -> (f32, bool) {
        if c.prime {
            self.rate_prev_rads = s.rate_rads;
            self.source_prev_nm = s.source_nm;
            self.torque_filter_nm = [s.source_nm; 2];
            self.accel_prev_nm = self.accel_nm;
            self.torque_prev_nm = s.source_nm;
        }
        let mut adapted = false;
        if c.dt_s > 0.0 {
            let raw_nm = d.inertia_nm_per_rads2 * (s.rate_rads - self.rate_prev_rads) / c.dt_s;
            self.accel_nm = lowpass(&mut self.accel_filter_nm, c.filter_frac, raw_nm);
            let torque_nm = lowpass(&mut self.torque_filter_nm, c.filter_frac, 0.5 * (s.source_nm + self.source_prev_nm));
            self.rate_prev_rads = s.rate_rads;
            self.source_prev_nm = s.source_nm;
            let slew_ratio = FILTER_TIME_S / c.dt_s;
            let regressor_nm = (torque_nm - self.torque_prev_nm) * slew_ratio;
            let response_nm = (self.accel_nm - self.accel_prev_nm) * slew_ratio;
            self.torque_prev_nm = torque_nm;
            self.accel_prev_nm = self.accel_nm;
            if c.adapt && !s.limited && regressor_nm.abs() >= d.excite_nm {
                adapted = self.adapt(regressor_nm, response_nm);
            }
        }
        let [_, filtered_nm] = self.torque_filter_nm;
        self.feedback_nm = wind_any(self.feedback_nm, filtered_nm, s.limited, c.ground);
        let next = self.lag_nm + c.lag_frac * (self.virtual_prev_nm - self.lag_nm);
        self.lag_nm = wind_any(self.lag_nm, next, s.limited, c.ground);
        let e = d.envelope_nm;
        self.virtual_prev_nm = clamp_within(
            d.k_angle_nm_per_rad * s.angle_rad + d.k_rate_nm_per_rads * (s.reference_rads - s.rate_rads)
                - d.k_lag_ratio * self.lag_nm,
            e,
        );
        let out_nm = clamp_within(self.feedback_nm + (self.virtual_prev_nm - self.accel_nm) / self.gain_ratio, e);
        (out_nm, adapted)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AdaptiveIndi {
    axes: [Axis; 3],
    model_nm: [f32; 3],
    out_prev_nm: [f32; 3],
    erpm_run_s: f32,
    primed: bool,
    on_model: bool,
    rotor_hz: Option<[f32; LINES]>,
    model_entries: u32,
    model_steps: u32,
    adapt_steps: [u32; 3],
}

impl Default for AdaptiveIndi {
    fn default() -> Self {
        AdaptiveIndi::new()
    }
}

impl AdaptiveIndi {
    pub const fn new() -> Self {
        AdaptiveIndi {
            axes: [Axis::START; 3],
            model_nm: [0.0; 3],
            out_prev_nm: [0.0; 3],
            erpm_run_s: 0.0,
            primed: false,
            on_model: true,
            rotor_hz: None,
            model_entries: 0,
            model_steps: 0,
            adapt_steps: [0; 3],
        }
    }

    pub fn on_model(&self) -> bool {
        self.on_model
    }

    pub fn adapting(&self) -> bool {
        self.erpm_run_s >= SETTLE_S
    }

    pub fn model_entries(&self) -> u32 {
        self.model_entries
    }

    pub fn model_steps(&self) -> u32 {
        self.model_steps
    }

    pub fn adapt_steps(&self) -> [u32; 3] {
        self.adapt_steps
    }

    pub fn gain_ratio(&self) -> [f32; 3] {
        self.axes.map(|a| a.gain_ratio)
    }

    pub fn estimate_cov(&self) -> [f32; 3] {
        self.axes.map(|a| a.estimate_cov)
    }

    pub fn accel_nm(&self) -> [f32; 3] {
        self.axes.map(|a| a.accel_nm)
    }

    pub fn filtered_torque_nm(&self) -> [f32; 3] {
        self.axes.map(|a| a.torque_filter_nm[1])
    }

    pub fn feedback_nm(&self) -> [f32; 3] {
        self.axes.map(|a| a.feedback_nm)
    }

    pub fn lag_state_nm(&self) -> [f32; 3] {
        self.axes.map(|a| a.lag_nm)
    }

    pub fn model_nm(&self) -> [f32; 3] {
        self.model_nm
    }

    fn advance_model(&mut self, dt_s: f32, limited: [bool; 3], ground: bool) {
        let up_frac = 1.0 - libm::expf(-dt_s / LAG_UP_MARV_TOML_S);
        let down_frac = 1.0 - libm::expf(-dt_s / LAG_DOWN_MARV_TOML_S);
        let mut gap_nm = self.out_prev_nm;
        for (g, m) in gap_nm.iter_mut().zip(self.model_nm) {
            *g -= m;
        }
        let [e0, e1, e2] = gap_nm;
        let step_n = MIX.map(|[_, x, y, z]| {
            let d = x * e0 + y * e1 + z * e2;
            d * if d > 0.0 { up_frac } else { down_frac }
        });
        for ((m, row), lim) in self.model_nm.iter_mut().zip(ROTOR_ARM_M).zip(limited) {
            let next = *m + row.iter().zip(step_n).map(|(arm, s)| arm * s).sum::<f32>();
            *m = wind_any(*m, next, lim, ground);
        }
        self.model_nm = clamp_envelope(self.model_nm);
    }
}

impl TorqueLaw for AdaptiveIndi {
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
        let dt_s = input.dt_s;
        let ground = input.below_ground;
        let lim = input.limited;
        let limited = [lim.roll, lim.pitch, lim.yaw];
        let source_nm = match self.rotor_hz.take() {
            Some(f1_hz) => {
                self.on_model = false;
                self.model_nm = clamp_envelope(rotor_torque_nm(f1_hz));
                self.model_nm
            }
            None => {
                if !self.on_model {
                    self.on_model = true;
                    self.model_entries = self.model_entries.wrapping_add(1);
                }
                self.model_steps = self.model_steps.wrapping_add(1);
                self.advance_model(dt_s, limited, ground);
                self.model_nm
            }
        };
        self.erpm_run_s = if self.on_model || ground || !self.primed {
            0.0
        } else {
            clamp_range(self.erpm_run_s + dt_s, 0.0, SETTLE_S)
        };
        let shared = Shared {
            dt_s,
            filter_frac: 1.0 - libm::expf(-dt_s / FILTER_TIME_S),
            lag_frac: 1.0 - libm::expf(-dt_s / LAG_DESIGN_S),
            ground,
            prime: !self.primed,
            adapt: self.adapting(),
        };
        self.primed = true;
        let [a0, a1, a2] = angle_rad;
        let [s0, s1, s2] = rate_ref_rads;
        let [m0, m1, m2] = input.rates_rads;
        let [t0, t1, t2] = source_nm;
        let [l0, l1, l2] = limited;
        let sample = |angle_rad, reference_rads, rate_rads, source_nm, limited| Sample {
            angle_rad,
            reference_rads,
            rate_rads,
            source_nm,
            limited,
        };
        let samples = [sample(a0, s0, m0, t0, l0), sample(a1, s1, m1, t1, l1), sample(a2, s2, m2, t2, l2)];
        let mut out_nm = [0.0; 3];
        for ((((axis, design), s), out), count) in
            self.axes.iter_mut().zip(&DESIGN).zip(&samples).zip(&mut out_nm).zip(&mut self.adapt_steps)
        {
            let (torque_nm, adapted) = axis.step(design, s, &shared);
            *out = torque_nm;
            *count = count.wrapping_add(u32::from(adapted));
        }
        self.out_prev_nm = out_nm;
        out_nm
    }

    fn reset(&mut self) {
        let kept = self.axes;
        self.forget();
        for (axis, k) in self.axes.iter_mut().zip(kept) {
            axis.gain_ratio = k.gain_ratio;
            axis.estimate_cov = k.estimate_cov;
        }
    }

    fn forget(&mut self) {
        *self = AdaptiveIndi {
            rotor_hz: self.rotor_hz,
            model_entries: self.model_entries,
            model_steps: self.model_steps,
            adapt_steps: self.adapt_steps,
            ..AdaptiveIndi::new()
        };
    }

    fn set_rotor_hz(&mut self, f1_hz: [Option<f32>; LINES], _on: bool) {
        self.rotor_hz = usable_rotor_hz(f1_hz);
    }
}
