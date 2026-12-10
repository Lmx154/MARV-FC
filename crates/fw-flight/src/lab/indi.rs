use super::ctl::{LawInput, TORQUE_ENVELOPE_NM, Target, TorqueLaw, wind_any};
use super::lqr::{
    INERTIA_MARV_TOML_CAD_NM_PER_RADS2, K_ANGLE_NM_PER_RAD, K_LAG_RATIO, K_RATE_NM_PER_RADS, LAG_DESIGN_S,
    LAG_DOWN_MARV_TOML_S, LAG_UP_MARV_TOML_S, attitude_error_rad,
};
use core::f32::consts::PI;
use fw_core::esc::LINES;
use marv_card::{K_F, K_M, MAX_ROTOR_SPEED, MIX, ROTORS, Rotor};

pub const FILTER_POLE_HZ: f32 = 20.0;

pub const FILTER_TIME_S: f32 = 1.0 / (2.0 * PI * FILTER_POLE_HZ);

pub const ROTOR_MAX_HZ: f32 = MAX_ROTOR_SPEED / PI;

pub const ROTOR_ARM_M: [[f32; LINES]; 3] = arms_m();

const fn arm_m(r: &Rotor) -> [f32; 3] {
    [-r.position_m[1], r.position_m[0], r.spin * K_M]
}

const fn arms_m() -> [[f32; LINES]; 3] {
    let [r0, r1, r2, r3] = &ROTORS;
    let ([x0, y0, z0], [x1, y1, z1], [x2, y2, z2], [x3, y3, z3]) = (arm_m(r0), arm_m(r1), arm_m(r2), arm_m(r3));
    [[x0, x1, x2, x3], [y0, y1, y2, y3], [z0, z1, z2, z3]]
}

pub fn usable_rotor_hz(f1_hz: [Option<f32>; LINES]) -> Option<[f32; LINES]> {
    let mut out = [0.0; LINES];
    for (o, f) in out.iter_mut().zip(f1_hz) {
        *o = f.filter(|v| (0.0..=ROTOR_MAX_HZ).contains(v))?;
    }
    Some(out)
}

pub fn rotor_torque_nm(f1_hz: [f32; LINES]) -> [f32; 3] {
    let thrust_n = f1_hz.map(|f| {
        let w_rads = 2.0 * PI * f;
        K_F * w_rads * w_rads
    });
    ROTOR_ARM_M.map(|row| row.iter().zip(thrust_n).map(|(arm, t)| arm * t).sum())
}

fn clamp_envelope(v_nm: [f32; 3]) -> [f32; 3] {
    let mut out = v_nm;
    for (o, e) in out.iter_mut().zip(TORQUE_ENVELOPE_NM) {
        *o = o.clamp(-e, e);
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
}

const DESIGN: [Design; 3] = designs();

const fn designs() -> [Design; 3] {
    let [j0, j1, j2] = INERTIA_MARV_TOML_CAD_NM_PER_RADS2;
    let [k0, k1, k2] = K_ANGLE_NM_PER_RAD;
    let [r0, r1, r2] = K_RATE_NM_PER_RADS;
    let [g0, g1, g2] = K_LAG_RATIO;
    let [e0, e1, e2] = TORQUE_ENVELOPE_NM;
    [design(j0, k0, r0, g0, e0), design(j1, k1, r1, g1, e1), design(j2, k2, r2, g2, e2)]
}

const fn design(j: f32, k: f32, r: f32, g: f32, e: f32) -> Design {
    Design {
        inertia_nm_per_rads2: j,
        k_angle_nm_per_rad: k,
        k_rate_nm_per_rads: r,
        k_lag_ratio: g,
        envelope_nm: e,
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
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Axis {
    accel_filter_nm: [f32; 2],
    torque_filter_nm: [f32; 2],
    rate_prev_rads: f32,
    source_prev_nm: f32,
    accel_nm: f32,
    feedback_nm: f32,
    lag_nm: f32,
    virtual_prev_nm: f32,
}

impl Axis {
    const ZERO: Axis = Axis {
        accel_filter_nm: [0.0; 2],
        torque_filter_nm: [0.0; 2],
        rate_prev_rads: 0.0,
        source_prev_nm: 0.0,
        accel_nm: 0.0,
        feedback_nm: 0.0,
        lag_nm: 0.0,
        virtual_prev_nm: 0.0,
    };

    fn step(&mut self, d: &Design, s: &Sample, c: &Shared) -> f32 {
        if c.prime {
            self.rate_prev_rads = s.rate_rads;
            self.source_prev_nm = s.source_nm;
            self.torque_filter_nm = [s.source_nm; 2];
        }
        if c.dt_s > 0.0 {
            let raw_nm = d.inertia_nm_per_rads2 * (s.rate_rads - self.rate_prev_rads) / c.dt_s;
            self.accel_nm = lowpass(&mut self.accel_filter_nm, c.filter_frac, raw_nm);
            lowpass(&mut self.torque_filter_nm, c.filter_frac, 0.5 * (s.source_nm + self.source_prev_nm));
            self.rate_prev_rads = s.rate_rads;
            self.source_prev_nm = s.source_nm;
        }
        let [_, filtered_nm] = self.torque_filter_nm;
        self.feedback_nm = wind_any(self.feedback_nm, filtered_nm, s.limited, c.ground);
        let next = self.lag_nm + c.lag_frac * (self.virtual_prev_nm - self.lag_nm);
        self.lag_nm = wind_any(self.lag_nm, next, s.limited, c.ground);
        let e = d.envelope_nm;
        self.virtual_prev_nm = (d.k_angle_nm_per_rad * s.angle_rad
            + d.k_rate_nm_per_rads * (s.reference_rads - s.rate_rads)
            - d.k_lag_ratio * self.lag_nm)
            .clamp(-e, e);
        (self.feedback_nm + self.virtual_prev_nm - self.accel_nm).clamp(-e, e)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Indi {
    axes: [Axis; 3],
    model_nm: [f32; 3],
    out_prev_nm: [f32; 3],
    primed: bool,
    on_model: bool,
    rotor_hz: Option<[f32; LINES]>,
    model_entries: u32,
    model_steps: u32,
}

impl Default for Indi {
    fn default() -> Self {
        Indi::new()
    }
}

impl Indi {
    pub const fn new() -> Self {
        Indi {
            axes: [Axis::ZERO; 3],
            model_nm: [0.0; 3],
            out_prev_nm: [0.0; 3],
            primed: false,
            on_model: true,
            rotor_hz: None,
            model_entries: 0,
            model_steps: 0,
        }
    }

    pub fn on_model(&self) -> bool {
        self.on_model
    }

    pub fn model_entries(&self) -> u32 {
        self.model_entries
    }

    pub fn model_steps(&self) -> u32 {
        self.model_steps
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

impl TorqueLaw for Indi {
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
        let shared = Shared {
            dt_s,
            filter_frac: 1.0 - libm::expf(-dt_s / FILTER_TIME_S),
            lag_frac: 1.0 - libm::expf(-dt_s / LAG_DESIGN_S),
            ground,
            prime: !self.primed,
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
        for (((axis, design), s), out) in self.axes.iter_mut().zip(&DESIGN).zip(&samples).zip(&mut out_nm) {
            *out = axis.step(design, s, &shared);
        }
        self.out_prev_nm = out_nm;
        out_nm
    }

    fn reset(&mut self) {
        *self = Indi {
            rotor_hz: self.rotor_hz,
            model_entries: self.model_entries,
            model_steps: self.model_steps,
            ..Indi::new()
        };
    }

    fn set_rotor_hz(&mut self, f1_hz: [Option<f32>; LINES], _on: bool) {
        self.rotor_hz = usable_rotor_hz(f1_hz);
    }
}
