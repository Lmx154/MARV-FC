#![allow(clippy::indexing_slicing, clippy::needless_range_loop, reason = "fixed-size filter arrays indexed by constants and bounded loops")]

use crate::gnc::{Estimator, NavSigma, NavState, Sensors, Valid};
use crate::lab::ekf2::{
    ACCEL_CLAMP_MPS2, ACCEL_MAX_G, ACCEL_MIN_G, ACCEL_SIGMA_ARMED_NORM, ACCEL_SIGMA_DISARMED_NORM, ARW_RAD_PER_SQRT_S, BARO_AGE_MAX_US, BAZ_MAX_MPS2,
    BB_MAX_M, BB_WALK_M, BB_WALK_S, BG_MAX_RADS, BG_RW_RADS_PER_SQRT_S, D_VALID_SIGMA_M, DT_MAX_US, GYRO_CLAMP_RADS, P_BAZ_MAX_COV, P_BB_MAX_COV,
    P_BG_MAX_COV, P_MIN_COV, P_PD_MAX_COV, P_VD_MAX_COV, P0_BB_M, P0_BG_RADS, P0_TILT_RAD, PD_MAX_M, VD_MAX_MPS, VD_VALID_SIGMA_MPS, ZUPT_D_SIGMA_M,
    ZUPT_VD_SIGMA_MPS,
};
use crate::mahony_baro::isa_height_m;
use crate::quat::{conj_quat, down_in_body_norm, mul_quat, normalise_quat, pt1_any};
use crate::tuning::Tuning;
use fw_core::calib::GRAVITY_MPS2;
use fw_core::sample::BaroSample;

pub const STATES: usize = 10;
pub const TH: usize = 0;
pub const BG: usize = 3;
pub const PD: usize = 6;
pub const VD: usize = 7;
pub const BB: usize = 8;
pub const BAZ: usize = 9;
pub const SIGMA_POINTS: usize = 2 * STATES + 1;
pub const MEAS_MAX: usize = 6;
pub const SLICES: usize = 8;
pub const SLICE_UPDATE_GAIN: usize = SLICES - 1;
pub const UT_ALPHA_RATIO: f32 = 1.0;
pub const UT_BETA_RATIO: f32 = 2.0;
pub const UT_KAPPA_COUNT: f32 = 0.0;
pub const JITTER_FRAC: f32 = 1e-5;
pub const P_TH_MAX_COV: f32 = 0.25;

const POINTS: usize = 2 * STATES;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Part {
    PredictStart,
    PredictChol(usize, usize),
    PredictPoints(usize, usize),
    PredictFinish,
    UpdateStart,
    UpdateChol(usize, usize),
    DrawPoints(usize, usize),
    DrawMean,
    Pzz(usize, usize),
    Pxz(usize, usize),
    Gain,
    Covariance(usize, usize),
    Correct,
}

const PLAN: [&[Part]; SLICES] = [
    &[Part::PredictStart, Part::PredictChol(0, STATES), Part::PredictPoints(0, 3)],
    &[Part::PredictPoints(3, 8)],
    &[Part::PredictPoints(8, 16)],
    &[Part::PredictPoints(16, POINTS), Part::PredictFinish, Part::UpdateStart, Part::UpdateChol(0, 5)],
    &[Part::UpdateChol(5, STATES), Part::DrawPoints(0, POINTS)],
    &[Part::DrawMean, Part::Pzz(0, MEAS_MAX), Part::Pxz(0, 7)],
    &[Part::Pxz(7, STATES), Part::Gain, Part::Covariance(0, 3)],
    &[Part::Covariance(3, STATES), Part::Correct],
];

const fn stage_of(part: Part) -> (usize, usize, usize, usize) {
    match part {
        Part::PredictStart => (0, 0, 1, 1),
        Part::PredictChol(a, b) => (1, a, b, STATES),
        Part::PredictPoints(a, b) => (2, a, b, POINTS),
        Part::PredictFinish => (3, 0, 1, 1),
        Part::UpdateStart => (4, 0, 1, 1),
        Part::UpdateChol(a, b) => (5, a, b, STATES),
        Part::DrawPoints(a, b) => (6, a, b, POINTS),
        Part::DrawMean => (7, 0, 1, 1),
        Part::Pzz(a, b) => (8, a, b, MEAS_MAX),
        Part::Pxz(a, b) => (9, a, b, STATES),
        Part::Gain => (10, 0, 1, 1),
        Part::Covariance(a, b) => (11, a, b, STATES),
        Part::Correct => (12, 0, 1, 1),
    }
}

const fn plan_covers_each_stage_once_in_order() -> bool {
    let (mut stage, mut next) = (0, 0);
    let mut s = 0;
    while s < SLICES {
        let parts = PLAN[s];
        if parts.is_empty() {
            return false;
        }
        let mut p = 0;
        while p < parts.len() {
            let (st, from, to, end) = stage_of(parts[p]);
            if st != stage || from != next || to <= from || to > end {
                return false;
            }
            next = to;
            if next == end {
                stage += 1;
                next = 0;
            }
            p += 1;
        }
        s += 1;
    }
    let last = PLAN[SLICE_UPDATE_GAIN];
    stage == 13 && matches!(last[last.len() - 1], Part::Correct)
}

const STATES_COUNT: f32 = STATES as f32;
const LAMBDA_COUNT: f32 = UT_ALPHA_RATIO * UT_ALPHA_RATIO * (STATES_COUNT + UT_KAPPA_COUNT) - STATES_COUNT;
const SPREAD_COUNT: f32 = STATES_COUNT + LAMBDA_COUNT;
const WM0_FRAC: f32 = LAMBDA_COUNT / SPREAD_COUNT;
const WC0_RATIO: f32 = WM0_FRAC + 1.0 - UT_ALPHA_RATIO * UT_ALPHA_RATIO + UT_BETA_RATIO;
const WI_FRAC: f32 = 0.5 / SPREAD_COUNT;
const MEAN_OUTER_RATIO: f32 = UT_BETA_RATIO - UT_ALPHA_RATIO * UT_ALPHA_RATIO;
const DECIMATION_COUNT: f32 = SLICES as f32;

const P_MAX_COV: [f32; STATES] = [
    P_TH_MAX_COV,
    P_TH_MAX_COV,
    P_TH_MAX_COV,
    P_BG_MAX_COV,
    P_BG_MAX_COV,
    P_BG_MAX_COV,
    P_PD_MAX_COV,
    P_VD_MAX_COV,
    P_BB_MAX_COV,
    P_BAZ_MAX_COV,
];
const TILT_ARMED: [bool; STATES] = [true, true, true, false, false, false, false, false, false, false];
const TILT_DISARMED: [bool; STATES] = [true, true, true, true, true, true, false, false, false, false];
const VERT_ARMED: [bool; STATES] = [false, false, false, false, false, false, true, true, false, true];
const VERT_DISARMED: [bool; STATES] = [false, false, false, false, false, false, true, true, true, true];

const QUAT_MUL_FLOPS: u32 = 28;
const NORMALISE_FLOPS: u32 = 7;
const NORMALISE_ROOTS: u32 = 5;
const DOWN_FLOPS: u32 = 15;
const EXP_FLOPS: u32 = 9;
const EXP_ROOTS: u32 = 2;
const EXP_CALLS: u32 = 2;
const LOG_FLOPS: u32 = 14;
const LOG_ROOTS: u32 = 2;
const LOG_CALLS: u32 = 1;
const PT1_FLOPS: u32 = 6;
const PT1_ROOTS: u32 = 2;
const CORRECT_FLOPS: u32 = QUAT_MUL_FLOPS + NORMALISE_FLOPS + 12;
const CONDITION_FLOPS: u32 = 3 * 45 + 22 * STATES as u32 + STATES as u32;
const CONDITION_ROOTS: u32 = 2 * STATES as u32;
const HEALTH_FLOPS: u32 = 3 * 11 + (STATES * STATES) as u32;

const _: () = assert!(TH == 0 && BG == TH + 3 && PD == BG + 3 && VD == PD + 1 && BB == VD + 1 && BAZ == BB + 1 && STATES == BAZ + 1);
const _: () = assert!(SPREAD_COUNT > 0.0 && WI_FRAC > 0.0 && WC0_RATIO >= 0.0 && MEAN_OUTER_RATIO >= 0.0);
const _: () = assert!(WM0_FRAC + 2.0 * STATES_COUNT * WI_FRAC > 0.999_999 && WM0_FRAC + 2.0 * STATES_COUNT * WI_FRAC < 1.000_001);
const _: () = assert!(plan_covers_each_stage_once_in_order());
const _: () = assert!(3.0 * SPREAD_COUNT * P_TH_MAX_COV < core::f32::consts::PI * core::f32::consts::PI);
const _: () = assert!(P_MIN_COV < P0_TILT_RAD * P0_TILT_RAD && P0_TILT_RAD * P0_TILT_RAD < P_TH_MAX_COV);
const _: () = assert!(JITTER_FRAC > 0.0 && JITTER_FRAC < 1e-3);

type Mat = [[f32; STATES]; STATES];
type ErrorState = [f32; STATES];

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Ukf2Work {
    pub slice: Option<usize>,
    pub flops: u32,
    pub roots: u32,
    pub calls: u32,
}

impl Ukf2Work {
    fn add(&mut self, flops: u32, roots: u32, calls: u32) {
        self.flops = self.flops.saturating_add(flops);
        self.roots = self.roots.saturating_add(roots);
        self.calls = self.calls.saturating_add(calls);
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Ukf2Stats {
    pub fused: u32,
    pub gated: u32,
    pub recovered: u32,
    pub factorisation_failures: u32,
    pub baro_fused: u32,
    pub baro_gated: u32,
    pub baro_stale: u32,
    pub height_resets: u32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Nominal {
    q: [f32; 4],
    bg: [f32; 3],
    pd: f32,
    vd: f32,
    bb: f32,
    baz: f32,
}

const REST: Nominal = Nominal {
    q: [1.0, 0.0, 0.0, 0.0],
    bg: [0.0; 3],
    pd: 0.0,
    vd: 0.0,
    bb: 0.0,
    baz: 0.0,
};

#[derive(Clone, Copy, Debug)]
struct Window {
    theta_rad: [f32; 3],
    dv_mps: [f32; 3],
    t_s: f32,
}

const STILL: Window = Window {
    theta_rad: [0.0; 3],
    dv_mps: [0.0; 3],
    t_s: 0.0,
};

#[derive(Clone, Copy, Debug)]
struct Baro {
    h_m: f32,
    sample_us: u64,
    arrived_us: u64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Row {
    Tilt(usize),
    RestD,
    RestV,
    Baro,
}

fn exp_rotvec(v: [f32; 3], work: &mut Ukf2Work) -> [f32; 4] {
    work.add(EXP_FLOPS, EXP_ROOTS, EXP_CALLS);
    let angle = libm::sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    if angle.is_nan() || angle <= 1e-6 {
        return [1.0, 0.5 * v[0], 0.5 * v[1], 0.5 * v[2]];
    }
    let half = 0.5 * angle;
    let s = libm::sinf(half) / angle;
    [libm::cosf(half), s * v[0], s * v[1], s * v[2]]
}

fn log_quat(q: [f32; 4], work: &mut Ukf2Work) -> [f32; 3] {
    work.add(LOG_FLOPS, LOG_ROOTS, LOG_CALLS);
    let q = if q[0] < 0.0 { q.map(|v| -v) } else { q };
    let s = libm::sqrtf(q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    let k = if s > 0.0 { 2.0 * libm::atan2f(s, q[0]) / s } else { 2.0 };
    [k * q[1], k * q[2], k * q[3]]
}

fn rotate(e: [f32; 4], q: [f32; 4], work: &mut Ukf2Work) -> [f32; 4] {
    work.add(QUAT_MUL_FLOPS + NORMALISE_FLOPS, NORMALISE_ROOTS, 0);
    normalise_quat(mul_quat(e, q))
}

const fn cholesky_flops(m: usize) -> u32 {
    let m = m as u32;
    m * (m + 1) * (2 * m + 1) / 6 + 2 * m * (m + 1)
}

#[inline(always)]
fn cholesky_rows<const D: usize>(a: &[[f32; D]; D], l: &mut [[f32; D]; D], (from, to): (usize, usize), scale: f32, work: &mut Ukf2Work) -> bool {
    let to = to.min(D);
    let from = from.min(to);
    work.add(cholesky_flops(to) - cholesky_flops(from), ((to * (to + 1) - from * (from + 1)) / 2) as u32, 0);
    for i in from..to {
        l[i] = [0.0; D];
        for j in 0..=i {
            let mut s = scale * a[i][j];
            if i == j {
                s += scale * JITTER_FRAC * a[i][i];
            }
            for k in 0..j {
                s -= l[i][k] * l[j][k];
            }
            if i == j {
                if !(s.is_finite() && s > 0.0) {
                    return false;
                }
                l[i][i] = libm::sqrtf(s);
            } else {
                l[i][j] = s / l[j][j];
            }
        }
    }
    true
}

impl Nominal {
    fn correct(&mut self, dx: &ErrorState, lag_s: f32, work: &mut Ukf2Work) {
        let e = exp_rotvec([dx[TH], dx[TH + 1], dx[TH + 2]], work);
        self.q = rotate(e, self.q, work);
        work.add(CORRECT_FLOPS - QUAT_MUL_FLOPS - NORMALISE_FLOPS, 0, 0);
        for i in 0..3 {
            self.bg[i] += dx[BG + i];
        }
        self.pd += dx[PD] + dx[VD] * lag_s;
        self.vd += dx[VD];
        self.bb += dx[BB];
        self.baz += dx[BAZ];
        self.clamp();
    }

    fn clamp(&mut self) {
        self.bg = self.bg.map(|b| b.clamp(-BG_MAX_RADS, BG_MAX_RADS));
        self.pd = self.pd.clamp(-PD_MAX_M, PD_MAX_M);
        self.vd = self.vd.clamp(-VD_MAX_MPS, VD_MAX_MPS);
        self.bb = self.bb.clamp(-BB_MAX_M, BB_MAX_M);
        self.baz = self.baz.clamp(-BAZ_MAX_MPS2, BAZ_MAX_MPS2);
    }

    fn finite(&self) -> bool {
        self.q.iter().chain(&self.bg).chain(&[self.pd, self.vd, self.bb, self.baz]).all(|v| v.is_finite())
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Ukf2 {
    nom: Nominal,
    head: Nominal,
    base: Nominal,
    p: Mat,
    l: Mat,
    s2: Mat,
    mean: ErrorState,
    centre_q: [f32; 4],
    centre_at_mps: f32,
    acc: Window,
    win: Window,
    phase: usize,
    ready: bool,
    cycle_learns_bias: bool,
    t_head_us: u64,
    z_down: [f32; 3],
    z_accepted: bool,
    z_baro: Option<Baro>,
    pending: Option<Baro>,
    rows: [Row; MEAS_MAX],
    rows_n: usize,
    innov: [f32; MEAS_MAX],
    baro_used: Option<(Baro, f32)>,
    pzz: [[f32; MEAS_MAX]; MEAS_MAX],
    pxz: [[f32; MEAS_MAX]; STATES],
    dh: [[f32; MEAS_MAX]; SIGMA_POINTS],
    d0: [f32; 3],
    gain_sa: [[f32; MEAS_MAX]; MEAS_MAX],
    gain_k: [[f32; MEAS_MAX]; STATES],
    gain_dx: ErrorState,
    gain_idx: [usize; MEAS_MAX],
    gain_n: usize,
    gain_armed: bool,
    baro_ok: bool,
    rates_lpf: [f32; 3],
    accel_lpf: [f32; 3],
    accel_last: [f32; 3],
    t_prev_us: Option<u64>,
    last_aid_us: u64,
    datum_m: Option<f32>,
    gyro_seen: bool,
    accel_seen: bool,
    aligned: bool,
    vertical: bool,
    armed: bool,
    gyro_lpf_hz: f32,
    accel_lpf_hz: f32,
    baro_sigma_m: f32,
    gate_sigma_ratio: f32,
    aid_timeout_us: u64,
    baro_delay_us: u64,
    vrw_mps_per_sqrt_s: f32,
    baz_rw_mps2_per_sqrt_s: f32,
    p0_vd_mps: f32,
    p0_baz_mps2: f32,
    stats: Ukf2Stats,
    work: Ukf2Work,
}

fn covariance_at_alignment() -> Mat {
    let mut p = [[0.0; STATES]; STATES];
    for i in TH..BG {
        p[i][i] = P0_TILT_RAD * P0_TILT_RAD;
    }
    for i in BG..PD {
        p[i][i] = P0_BG_RADS * P0_BG_RADS;
    }
    for i in PD..STATES {
        p[i][i] = P_MIN_COV;
    }
    p
}

impl Ukf2 {
    pub fn new(tuning: &Tuning) -> Self {
        Ukf2 {
            nom: REST,
            head: REST,
            base: REST,
            p: [[0.0; STATES]; STATES],
            l: [[0.0; STATES]; STATES],
            s2: [[0.0; STATES]; STATES],
            mean: [0.0; STATES],
            centre_q: [1.0, 0.0, 0.0, 0.0],
            centre_at_mps: 0.0,
            acc: STILL,
            win: STILL,
            phase: 0,
            ready: false,
            cycle_learns_bias: false,
            t_head_us: 0,
            z_down: [0.0; 3],
            z_accepted: false,
            z_baro: None,
            pending: None,
            rows: [Row::Baro; MEAS_MAX],
            rows_n: 0,
            innov: [0.0; MEAS_MAX],
            baro_used: None,
            pzz: [[0.0; MEAS_MAX]; MEAS_MAX],
            pxz: [[0.0; MEAS_MAX]; STATES],
            dh: [[0.0; MEAS_MAX]; SIGMA_POINTS],
            d0: [0.0; 3],
            gain_sa: [[0.0; MEAS_MAX]; MEAS_MAX],
            gain_k: [[0.0; MEAS_MAX]; STATES],
            gain_dx: [0.0; STATES],
            gain_idx: [0; MEAS_MAX],
            gain_n: 0,
            gain_armed: false,
            baro_ok: false,
            rates_lpf: [0.0; 3],
            accel_lpf: [0.0; 3],
            accel_last: [0.0; 3],
            t_prev_us: None,
            last_aid_us: 0,
            datum_m: None,
            gyro_seen: false,
            accel_seen: false,
            aligned: false,
            vertical: false,
            armed: false,
            gyro_lpf_hz: tuning.ins_gyro_lpf_hz,
            accel_lpf_hz: tuning.ins_accel_lpf_hz,
            baro_sigma_m: tuning.nav_baro_sigma_m,
            gate_sigma_ratio: tuning.nav_gate_sigma_ratio,
            aid_timeout_us: tuning.nav_aid_timeout_us,
            baro_delay_us: tuning.nav_baro_delay_us,
            vrw_mps_per_sqrt_s: tuning.nav_vrw_mps_per_sqrt_s,
            baz_rw_mps2_per_sqrt_s: tuning.nav_ba_rw_mps2_per_sqrt_s,
            p0_vd_mps: tuning.nav_p0_vel_mps,
            p0_baz_mps2: tuning.nav_p0_ba_mps2,
            stats: Ukf2Stats::default(),
            work: Ukf2Work::default(),
        }
    }

    pub fn gyro_bias_rads(&self) -> [f32; 3] {
        self.nom.bg
    }

    pub fn accel_z_bias_mps2(&self) -> f32 {
        self.nom.baz
    }

    pub fn baro_bias_m(&self) -> f32 {
        self.nom.bb
    }

    pub fn tilt_aligned(&self) -> bool {
        self.aligned
    }

    pub fn vertical_initialised(&self) -> bool {
        self.vertical
    }

    pub fn stats(&self) -> &Ukf2Stats {
        &self.stats
    }

    pub fn work(&self) -> Ukf2Work {
        self.work
    }

    pub fn force_indefinite_covariance(&mut self) {
        let c = 10.0 * libm::sqrtf(self.p[TH][TH] * self.p[TH + 1][TH + 1]) + 1.0;
        self.p[TH][TH + 1] = c;
        self.p[TH + 1][TH] = c;
    }

    fn reset_cycle(&mut self) {
        self.acc = STILL;
        self.phase = 0;
        self.ready = false;
        self.base = self.nom;
        self.head = self.nom;
        self.z_baro = None;
    }

    fn lose(&mut self) {
        self.aligned = false;
        self.vertical = false;
        self.nom = REST;
        self.reset_cycle();
    }

    fn predict_nominal(&mut self, omega_rads: [f32; 3], f_mps2: [f32; 3], dt: f32) {
        self.work.add(6 + QUAT_MUL_FLOPS + NORMALISE_FLOPS + 1 + DOWN_FLOPS + 13 + 13, NORMALISE_ROOTS, 0);
        let n = &mut self.nom;
        let h = 0.5 * dt;
        let [wx, wy, wz] = [0, 1, 2].map(|i| (omega_rads[i] - n.bg[i]) * h);
        let a = [[1.0, -wx, -wy, -wz], [wx, 1.0, wz, -wy], [wy, -wz, 1.0, wx], [wz, wy, -wx, 1.0]];
        let q0 = n.q;
        for i in 0..4 {
            n.q[i] = (0..4).map(|k| a[i][k] * q0[k]).sum();
        }
        n.q = normalise_quat(n.q);
        if self.vertical {
            let d = down_in_body_norm(n.q);
            let a_d = d[0] * f_mps2[0] + d[1] * f_mps2[1] + d[2] * (f_mps2[2] - n.baz) + GRAVITY_MPS2;
            n.pd += n.vd * dt + 0.5 * a_d * dt * dt;
            n.vd += a_d * dt;
        }
        for i in 0..3 {
            self.acc.theta_rad[i] += omega_rads[i] * dt;
            self.acc.dv_mps[i] += f_mps2[i] * dt;
        }
        self.acc.t_s += dt;
    }

    fn baro_arrival(&mut self, t_us: u64, baro: Option<&BaroSample>) {
        let Some(b) = baro.filter(|b| b.reading.pressure_pa.is_finite() && b.reading.pressure_pa > 0.0) else {
            return;
        };
        self.work.add(8, 1, 1);
        if t_us.saturating_sub(b.t_us) > BARO_AGE_MAX_US {
            self.stats.baro_stale = self.stats.baro_stale.wrapping_add(1);
            return;
        }
        let h_abs = isa_height_m(b.reading.pressure_pa);
        let datum = *self.datum_m.get_or_insert(h_abs);
        let h_b = h_abs - datum;
        if !h_b.is_finite() || h_b.abs() > PD_MAX_M {
            self.stats.baro_gated = self.stats.baro_gated.wrapping_add(1);
            return;
        }
        self.pending = Some(Baro {
            h_m: h_b,
            sample_us: b.t_us,
            arrived_us: t_us,
        });
    }

    fn boundary(&mut self, t_us: u64, accepted: bool, d_meas: [f32; 3]) {
        self.win = self.acc;
        self.acc = STILL;
        self.head = self.nom;
        self.t_head_us = t_us;
        self.z_down = d_meas;
        self.z_accepted = accepted;
        self.z_baro = self.pending.take();
        self.ready = true;
        self.phase = 0;
    }

    #[inline(always)]
    fn run_slice(&mut self) -> bool {
        let Some(parts) = PLAN.get(self.phase) else {
            return true;
        };
        for &part in parts.iter() {
            if !self.run_part(part) {
                return false;
            }
        }
        true
    }

    #[inline(always)]
    fn run_part(&mut self, part: Part) -> bool {
        match part {
            Part::PredictStart => self.predict_start(),
            Part::PredictChol(from, to) => cholesky_rows(&self.p, &mut self.l, (from, to), SPREAD_COUNT, &mut self.work),
            Part::PredictPoints(from, to) => self.predict_points((from, to)),
            Part::PredictFinish => self.predict_finish(),
            Part::UpdateStart => self.update_start(),
            Part::UpdateChol(from, to) => cholesky_rows(&self.p, &mut self.l, (from, to), SPREAD_COUNT, &mut self.work),
            Part::DrawPoints(from, to) => self.draw_points((from, to)),
            Part::DrawMean => self.draw_mean(),
            Part::Pzz(from, to) => self.draw_pzz((from, to)),
            Part::Pxz(from, to) => self.draw_pxz((from, to)),
            Part::Gain => self.update_gain(),
            Part::Covariance(from, to) => self.update_covariance((from, to)),
            Part::Correct => self.update_correct(),
        }
    }

    fn predict_start(&mut self) -> bool {
        self.cycle_learns_bias = !self.armed;
        let (q, at) = self.propagate(&[0.0; STATES], false);
        self.centre_q = q;
        self.centre_at_mps = at;
        self.s2 = [[0.0; STATES]; STATES];
        self.mean = [0.0; STATES];
        true
    }

    fn propagate(&mut self, chi: &ErrorState, attitude: bool) -> ([f32; 4], f32) {
        let b = self.base;
        let w = self.win;
        let q = if attitude {
            let e = exp_rotvec([chi[TH], chi[TH + 1], chi[TH + 2]], &mut self.work);
            rotate(e, b.q, &mut self.work)
        } else {
            b.q
        };
        let bg = if self.cycle_learns_bias { [0, 1, 2].map(|i| b.bg[i] + chi[BG + i]) } else { b.bg };
        let th = [0, 1, 2].map(|i| w.theta_rad[i] - bg[i] * w.t_s);
        let q1 = rotate(q, [1.0, 0.5 * th[0], 0.5 * th[1], 0.5 * th[2]], &mut self.work);
        self.work.add(12 + DOWN_FLOPS + 9, 0, 0);
        if !self.vertical {
            return (q1, 0.0);
        }
        let d = down_in_body_norm(q1);
        let accel_bias = b.baz + chi[BAZ];
        let at = d[0] * w.dv_mps[0] + d[1] * w.dv_mps[1] + d[2] * (w.dv_mps[2] - accel_bias * w.t_s) + GRAVITY_MPS2 * w.t_s;
        (q1, at)
    }

    fn deviation(&mut self, chi: &ErrorState, attitude: bool) -> ErrorState {
        let (q1, at) = self.propagate(chi, attitude);
        self.work.add(QUAT_MUL_FLOPS + 7, 0, 0);
        let th = log_quat(mul_quat(q1, conj_quat(self.centre_q)), &mut self.work);
        let mut d = *chi;
        d[TH..BG].copy_from_slice(&th);
        if self.vertical {
            let t = self.win.t_s;
            let dat = at - self.centre_at_mps;
            d[PD] = chi[PD] + chi[VD] * t + 0.5 * t * dat;
            d[VD] = chi[VD] + dat;
        }
        d
    }

    fn sigma_column(&self, point: usize) -> (usize, ErrorState) {
        let j = point / 2;
        let mut chi = [0.0; STATES];
        for i in 0..STATES {
            let v = self.l[i][j];
            chi[i] = if point.is_multiple_of(2) { v } else { -v };
        }
        (j, chi)
    }

    fn predict_points(&mut self, (from, to): (usize, usize)) -> bool {
        for point in from..to.min(POINTS) {
            let (j, chi) = self.sigma_column(point);
            let d = self.deviation(&chi, j < BG);
            self.work.add((2 * STATES * (STATES + 1) / 2 + 2 * STATES) as u32, 0, 0);
            for a in 0..STATES {
                for b in a..STATES {
                    self.s2[a][b] += WI_FRAC * d[a] * d[b];
                }
                self.mean[a] += WI_FRAC * d[a];
            }
        }
        true
    }

    fn predict_finish(&mut self) -> bool {
        self.work.add((3 * STATES * (STATES + 1) / 2 + 12) as u32, 0, 0);
        let m = self.mean;
        for a in 0..STATES {
            for b in a..STATES {
                let v = self.s2[a][b] + MEAN_OUTER_RATIO * m[a] * m[b];
                self.p[a][b] = v;
                self.p[b][a] = v;
            }
        }
        let t = self.win.t_s;
        for i in TH..BG {
            self.p[i][i] += t * ARW_RAD_PER_SQRT_S * ARW_RAD_PER_SQRT_S;
        }
        for i in BG..PD {
            self.p[i][i] += t * BG_RW_RADS_PER_SQRT_S * BG_RW_RADS_PER_SQRT_S;
        }
        self.p[VD][VD] += t * self.vrw_mps_per_sqrt_s * self.vrw_mps_per_sqrt_s;
        self.p[BAZ][BAZ] += t * self.baz_rw_mps2_per_sqrt_s * self.baz_rw_mps2_per_sqrt_s;
        if !self.armed {
            self.p[BB][BB] += t * BB_WALK_M * BB_WALK_M / BB_WALK_S;
        }
        self.apply(&m);
        self.condition();
        true
    }

    fn apply(&mut self, dx: &ErrorState) {
        let lag_s = self.acc.t_s;
        self.head.correct(dx, 0.0, &mut self.work);
        self.nom.correct(dx, lag_s, &mut self.work);
    }

    fn init_vertical(&mut self, b: Baro) {
        for n in [&mut self.head, &mut self.nom] {
            n.pd = -b.h_m;
            n.vd = 0.0;
            n.bb = 0.0;
            n.baz = 0.0;
        }
        for i in PD..STATES {
            for j in 0..STATES {
                self.p[i][j] = 0.0;
                self.p[j][i] = 0.0;
            }
        }
        self.p[PD][PD] = self.baro_sigma_m * self.baro_sigma_m;
        self.p[VD][VD] = self.p0_vd_mps * self.p0_vd_mps;
        self.p[BB][BB] = P0_BB_M * P0_BB_M;
        self.p[BAZ][BAZ] = self.p0_baz_mps2 * self.p0_baz_mps2;
        self.vertical = true;
        self.last_aid_us = b.arrived_us;
    }

    fn update_start(&mut self) -> bool {
        let rest = self.z_accepted && self.vertical && !self.armed;
        let mut init = false;
        if let Some(b) = self.z_baro.filter(|_| !self.vertical) {
            self.init_vertical(b);
            init = true;
        }
        let mut n = 0;
        if self.z_accepted {
            for a in 0..3 {
                self.rows[n] = Row::Tilt(a);
                n += 1;
            }
        }
        if rest {
            self.rows[n] = Row::RestD;
            self.rows[n + 1] = Row::RestV;
            n += 2;
        }
        self.baro_used = None;
        if let Some(b) = self.z_baro.filter(|_| !init) {
            let tau = (self.t_head_us.saturating_sub(b.sample_us) + self.baro_delay_us) as f32 * 1e-6;
            self.baro_used = Some((b, tau));
            self.rows[n] = Row::Baro;
            n += 1;
        }
        self.rows_n = n;
        self.work.add(DOWN_FLOPS, 0, 0);
        self.d0 = down_in_body_norm(self.head.q);
        self.dh[0] = [0.0; MEAS_MAX];
        true
    }

    fn draw_points(&mut self, (from, to): (usize, usize)) -> bool {
        let n = self.rows_n;
        let tau = self.baro_used.map_or(0.0, |(_, t)| t);
        let head_q = self.head.q;
        let d0 = self.d0;
        for point in from..to.min(POINTS) {
            let (j, chi) = self.sigma_column(point);
            let down = if j < BG {
                let e = exp_rotvec([chi[TH], chi[TH + 1], chi[TH + 2]], &mut self.work);
                self.work.add(DOWN_FLOPS + 3, 0, 0);
                down_in_body_norm(rotate(e, head_q, &mut self.work))
            } else {
                d0
            };
            self.work.add(4 * n as u32, 0, 0);
            for r in 0..n {
                self.dh[1 + point][r] = match self.rows[r] {
                    Row::Tilt(a) => down[a] - d0[a],
                    Row::RestD => chi[PD],
                    Row::RestV => chi[VD],
                    Row::Baro => -chi[PD] + chi[VD] * tau + chi[BB],
                };
            }
        }
        true
    }

    fn draw_mean(&mut self) -> bool {
        let n = self.rows_n;
        let tau = self.baro_used.map_or(0.0, |(_, t)| t);
        let head = self.head;
        let pts = SIGMA_POINTS as u32;
        let rows = n as u32;
        self.work.add(rows * (2 * (pts - 1) + 4) + pts * rows, 0, 0);
        let mut dmean = [0.0; MEAS_MAX];
        for r in 0..n {
            dmean[r] = (0..STATES).map(|j| WI_FRAC * self.dh[1 + 2 * j][r] + WI_FRAC * self.dh[2 + 2 * j][r]).sum();
            let (z, h0) = match self.rows[r] {
                Row::Tilt(a) => (self.z_down[a], self.d0[a]),
                Row::RestD => (0.0, head.pd),
                Row::RestV => (0.0, head.vd),
                Row::Baro => (self.baro_used.map_or(0.0, |(b, _)| b.h_m), -head.pd + head.vd * tau + head.bb),
            };
            self.innov[r] = (z - h0) - dmean[r];
        }
        for k in 0..SIGMA_POINTS {
            for r in 0..n {
                self.dh[k][r] -= dmean[r];
            }
        }
        true
    }

    fn draw_pzz(&mut self, (from, to): (usize, usize)) -> bool {
        let n = self.rows_n;
        for r in from..to.min(n) {
            self.work.add((r as u32 + 1) * 3 * SIGMA_POINTS as u32, 0, 0);
            for c in 0..=r {
                let mut s = WC0_RATIO * self.dh[0][r] * self.dh[0][c];
                for k in 1..SIGMA_POINTS {
                    s += WI_FRAC * self.dh[k][r] * self.dh[k][c];
                }
                self.pzz[r][c] = s;
                self.pzz[c][r] = s;
            }
        }
        true
    }

    fn draw_pxz(&mut self, (from, to): (usize, usize)) -> bool {
        let n = self.rows_n;
        for i in from..to.min(STATES) {
            self.work.add((i as u32 + 1) * n as u32 * 4, 0, 0);
            for r in 0..n {
                self.pxz[i][r] = (0..=i).map(|j| WI_FRAC * self.l[i][j] * (self.dh[1 + 2 * j][r] - self.dh[2 + 2 * j][r])).sum();
            }
        }
        true
    }

    fn update_gain(&mut self) -> bool {
        let armed = self.armed;
        let sigma_tilt = if armed { ACCEL_SIGMA_ARMED_NORM } else { ACCEL_SIGMA_DISARMED_NORM };
        let n = self.rows_n;
        let mut idx = [0usize; MEAS_MAX];
        let mut r_of = [0.0; MEAS_MAX];
        let mut ma = 0;
        let mut baro_ok = false;
        for r in 0..n {
            let row = self.rows[r];
            let rr = match row {
                Row::Tilt(_) => sigma_tilt * sigma_tilt / DECIMATION_COUNT,
                Row::RestD => ZUPT_D_SIGMA_M * ZUPT_D_SIGMA_M / DECIMATION_COUNT,
                Row::RestV => ZUPT_VD_SIGMA_MPS * ZUPT_VD_SIGMA_MPS / DECIMATION_COUNT,
                Row::Baro => self.baro_sigma_m * self.baro_sigma_m,
            };
            let s = self.pzz[r][r] + rr;
            let v = self.innov[r];
            let ok = v.is_finite() && s.is_finite() && s > 0.0;
            let take = match row {
                Row::Tilt(_) => ok,
                Row::RestD | Row::RestV => ok && !armed,
                Row::Baro => ok && v * v <= self.gate_sigma_ratio * self.gate_sigma_ratio * s,
            };
            if row == Row::Baro {
                baro_ok = take;
            }
            if take {
                idx[ma] = r;
                r_of[ma] = rr;
                ma += 1;
            }
        }
        let mut sa = [[0.0; MEAS_MAX]; MEAS_MAX];
        for a in 0..ma {
            for b in 0..ma {
                sa[a][b] = self.pzz[idx[a]][idx[b]];
            }
            sa[a][a] += r_of[a];
        }
        let mut ls = [[0.0; MEAS_MAX]; MEAS_MAX];
        if !cholesky_rows(&sa, &mut ls, (0, ma), 1.0, &mut self.work) {
            return false;
        }
        let m32 = ma as u32;
        let s32 = STATES as u32;
        self.work.add(m32 * m32 + s32 * (2 * m32 * m32 + 2 * m32) + s32 * m32 * 2 + s32, m32, 0);
        let mut inv_diag = [0.0; MEAS_MAX];
        for a in 0..ma {
            inv_diag[a] = 1.0 / ls[a][a];
        }
        let mut k = [[0.0; MEAS_MAX]; STATES];
        let mut dx = [0.0; STATES];
        for i in 0..STATES {
            let mut y = [0.0; MEAS_MAX];
            for a in 0..ma {
                let mut s = self.pxz[i][idx[a]];
                for b in 0..a {
                    s -= ls[a][b] * y[b];
                }
                y[a] = s * inv_diag[a];
            }
            for a in (0..ma).rev() {
                let mut s = y[a];
                for b in a + 1..ma {
                    s -= ls[b][a] * k[i][b];
                }
                k[i][a] = s * inv_diag[a];
            }
            for a in 0..ma {
                let keep = match self.rows[idx[a]] {
                    Row::Tilt(_) => (if armed { &TILT_ARMED } else { &TILT_DISARMED })[i],
                    Row::RestD | Row::RestV => VERT_DISARMED[i],
                    Row::Baro => (if armed { &VERT_ARMED } else { &VERT_DISARMED })[i],
                };
                if !keep {
                    k[i][a] = 0.0;
                }
                dx[i] += k[i][a] * self.innov[idx[a]];
            }
        }
        self.gain_sa = sa;
        self.gain_k = k;
        self.gain_dx = dx;
        self.gain_idx = idx;
        self.gain_n = ma;
        self.gain_armed = armed;
        self.baro_ok = baro_ok;
        true
    }

    fn update_covariance(&mut self, (from, to): (usize, usize)) -> bool {
        let ma = self.gain_n;
        let idx = self.gain_idx;
        let m32 = ma as u32;
        for i in from..to.min(STATES) {
            self.work.add(m32 * (2 * m32 + 1) + (i as u32 + 1) * m32 * 4, 0, 0);
            let mut g = [0.0; MEAS_MAX];
            for a in 0..ma {
                g[a] = (0..ma).map(|b| self.gain_k[i][b] * self.gain_sa[b][a]).sum::<f32>() - self.pxz[i][idx[a]];
            }
            for j in 0..=i {
                let d: f32 = (0..ma).map(|a| g[a] * self.gain_k[j][a] - self.gain_k[i][a] * self.pxz[j][idx[a]]).sum();
                self.s2[i][j] = self.p[i][j] + d;
            }
        }
        true
    }

    fn update_correct(&mut self) -> bool {
        let fuse = !(self.armed && !self.gain_armed);
        let dx = if fuse {
            for i in 0..STATES {
                for j in 0..=i {
                    let v = self.s2[i][j];
                    self.p[i][j] = v;
                    self.p[j][i] = v;
                }
            }
            self.gain_dx
        } else {
            [0.0; STATES]
        };
        if self.z_accepted {
            self.stats.fused = self.stats.fused.wrapping_add(1);
        } else {
            self.stats.gated = self.stats.gated.wrapping_add(1);
        }
        self.apply(&dx);
        if let Some((b, tau)) = self.baro_used {
            if fuse && self.baro_ok {
                self.last_aid_us = b.arrived_us;
                self.stats.baro_fused = self.stats.baro_fused.wrapping_add(1);
            } else {
                self.stats.baro_gated = self.stats.baro_gated.wrapping_add(1);
                if b.arrived_us.saturating_sub(self.last_aid_us) >= self.aid_timeout_us {
                    self.height_reset(b, tau);
                }
            }
        }
        self.condition();
        self.base = self.head;
        true
    }

    fn height_reset(&mut self, b: Baro, tau: f32) {
        let r = self.baro_sigma_m * self.baro_sigma_m;
        let mut dx = [0.0; STATES];
        if !self.armed {
            dx[VD] = -self.head.vd;
        }
        let vd = self.head.vd + dx[VD];
        dx[PD] = self.head.bb + vd * tau - b.h_m - self.head.pd;
        self.apply(&dx);
        for j in 0..STATES {
            self.p[PD][j] = 0.0;
            self.p[j][PD] = 0.0;
        }
        self.p[PD][PD] = r;
        self.last_aid_us = b.arrived_us;
        self.stats.height_resets = self.stats.height_resets.wrapping_add(1);
    }

    fn condition(&mut self) {
        self.work.add(CONDITION_FLOPS, CONDITION_ROOTS, 0);
        for i in 0..STATES {
            for j in 0..i {
                let s = 0.5 * (self.p[i][j] + self.p[j][i]);
                self.p[i][j] = s;
                self.p[j][i] = s;
            }
        }
        for i in 0..STATES {
            let max = P_MAX_COV[i];
            if self.p[i][i] > max {
                let c = libm::sqrtf(max / self.p[i][i]);
                for j in 0..STATES {
                    self.p[i][j] *= c;
                    self.p[j][i] *= c;
                }
            }
            if self.p[i][i].is_nan() || self.p[i][i] < P_MIN_COV {
                self.p[i][i] = P_MIN_COV;
            }
        }
    }

    fn healthy(&mut self) -> bool {
        self.work.add(HEALTH_FLOPS, 0, 0);
        self.nom.finite() && self.head.finite() && self.base.finite() && self.p.iter().flatten().all(|v| v.is_finite())
    }

    fn tilt_sigma_rad(&self) -> f32 {
        if !self.aligned {
            return f32::INFINITY;
        }
        libm::sqrtf((self.p[TH][TH] + self.p[TH + 1][TH + 1]).max(0.0))
    }

    fn vertical_sigma(&self) -> (f32, f32) {
        if !(self.aligned && self.vertical) {
            return (f32::INFINITY, f32::INFINITY);
        }
        (libm::sqrtf(self.p[PD][PD].max(0.0)), libm::sqrtf(self.p[VD][VD].max(0.0)))
    }
}

impl Estimator for Ukf2 {
    fn update(&mut self, sensors: &Sensors) -> NavState {
        self.work = Ukf2Work::default();
        let imu = &sensors.imu1;
        let t_us = imu.t_us;
        let dt = match self.t_prev_us {
            Some(prev) => t_us.saturating_sub(prev).min(DT_MAX_US) as f32 * 1e-6,
            None => 0.0,
        };
        self.t_prev_us = Some(t_us);

        self.work.add(6 * PT1_FLOPS + 8, 6 * PT1_ROOTS + 4, 0);
        let gyro = imu.reading.gyro_rads;
        let gyro_ok = gyro.iter().all(|v| v.is_finite());
        let omega = gyro.map(|v| v.clamp(-GYRO_CLAMP_RADS, GYRO_CLAMP_RADS));
        if gyro_ok {
            if self.gyro_seen {
                let hz = self.gyro_lpf_hz;
                for (r, w) in self.rates_lpf.iter_mut().zip(omega) {
                    *r = pt1_any(*r, w, dt, hz);
                }
            } else {
                self.rates_lpf = omega;
                self.gyro_seen = true;
            }
        }
        let accel = imu.reading.accel_mps2;
        if accel.iter().all(|v| v.is_finite()) {
            let f = accel.map(|v| v.clamp(-ACCEL_CLAMP_MPS2, ACCEL_CLAMP_MPS2));
            self.accel_last = f;
            if self.accel_seen {
                let hz = self.accel_lpf_hz;
                for (a, x) in self.accel_lpf.iter_mut().zip(f) {
                    *a = pt1_any(*a, x, dt, hz);
                }
            } else {
                self.accel_lpf = f;
                self.accel_seen = true;
            }
        }

        let fl = self.accel_lpf;
        let norm = libm::sqrtf(fl.iter().map(|v| v * v).sum());
        let accepted = self.accel_seen && (ACCEL_MIN_G * GRAVITY_MPS2..=ACCEL_MAX_G * GRAVITY_MPS2).contains(&norm);
        let d_meas = fl.map(|v| -v / norm);

        if !self.aligned {
            let [dx, dy, dz] = d_meas;
            if accepted && dz > 0.0 {
                self.work.add(NORMALISE_FLOPS + 2, NORMALISE_ROOTS, 0);
                self.nom = Nominal {
                    q: normalise_quat([1.0 + dz, dy, -dx, 0.0]),
                    ..REST
                };
                self.p = covariance_at_alignment();
                self.aligned = true;
                self.vertical = false;
                self.reset_cycle();
            }
        } else {
            if gyro_ok && dt > 0.0 {
                self.predict_nominal(omega, self.accel_last, dt);
            }
            self.baro_arrival(t_us, sensors.baro.as_ref());
            let ok = if self.ready {
                self.work.slice = Some(self.phase);
                self.run_slice()
            } else {
                true
            };
            if ok {
                self.phase += 1;
                if self.phase == SLICES {
                    self.boundary(t_us, accepted, d_meas);
                }
                self.nom.clamp();
                if !self.healthy() {
                    self.lose();
                    self.stats.recovered = self.stats.recovered.wrapping_add(1);
                }
            } else {
                self.lose();
                self.stats.factorisation_failures = self.stats.factorisation_failures.wrapping_add(1);
            }
        }

        let q = if self.nom.q[0] < 0.0 { self.nom.q.map(|v| -v) } else { self.nom.q };
        let [r0, r1, r2] = self.rates_lpf;
        let [b0, b1, b2] = self.nom.bg;
        let (sigma_d, sigma_vd) = self.vertical_sigma();
        let vertical_valid = self.aligned
            && self.vertical
            && t_us.saturating_sub(self.last_aid_us) < self.aid_timeout_us
            && sigma_d <= D_VALID_SIGMA_M
            && sigma_vd <= VD_VALID_SIGMA_MPS;
        let (pd, vd) = if self.aligned && self.vertical { (self.nom.pd, self.nom.vd) } else { (0.0, 0.0) };
        let inf = f32::INFINITY;
        NavState {
            t_us,
            attitude_quat: q,
            rates_rads: [r0 - b0, r1 - b1, r2 - b2],
            velocity_mps: [0.0, 0.0, vd],
            position_m: [0.0, 0.0, pd],
            valid: Valid {
                tilt: self.aligned,
                rates: self.gyro_seen,
                velocity_d: vertical_valid,
                position_d: vertical_valid,
                ..Valid::NONE
            },
            sigma: Some(NavSigma {
                tilt_rad: self.tilt_sigma_rad(),
                heading_rad: inf,
                velocity_ne_mps: inf,
                velocity_d_mps: sigma_vd,
                position_ne_m: inf,
                position_d_m: sigma_d,
            }),
        }
    }

    fn set_armed(&mut self, armed: bool) {
        self.armed = armed;
    }
}
