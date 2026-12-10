#![allow(clippy::indexing_slicing, clippy::needless_range_loop, reason = "fixed-size filter arrays indexed by constants and bounded loops")]

use crate::gnc::{Estimator, NavSigma, NavState, Sensors, Valid};
use crate::mahony_baro::isa_height_m;
use crate::quat::{down_in_body_norm, normalise_quat, pt1_any};
use crate::tuning::Tuning;
use fw_core::calib::GRAVITY_MPS2;
use fw_core::sample::BaroSample;

pub const STATES: usize = 11;
pub const BG: usize = 4;
pub const PD: usize = 7;
pub const VD: usize = 8;
pub const BB: usize = 9;
pub const BAZ: usize = 10;
pub const ARW_RAD_PER_SQRT_S: f32 = 1e-3;
pub const BG_RW_RADS_PER_SQRT_S: f32 = 2e-5;
pub const P0_TILT_RAD: f32 = 0.1;
pub const P0_BG_RADS: f32 = 0.01;
pub const P0_BB_M: f32 = 1.0;
pub const BB_WALK_M: f32 = 0.5;
pub const BB_WALK_S: f32 = 60.0;
pub const ZUPT_D_SIGMA_M: f32 = 0.1;
pub const ZUPT_VD_SIGMA_MPS: f32 = 0.1;
pub const ACCEL_SIGMA_ARMED_NORM: f32 = 0.113;
pub const ACCEL_SIGMA_DISARMED_NORM: f32 = 0.0113;
pub const ACCEL_MIN_G: f32 = 0.9;
pub const ACCEL_MAX_G: f32 = 1.1;
pub const DT_MAX_US: u64 = 5_000;
pub const BARO_AGE_MAX_US: u64 = 100_000;
pub const GYRO_CLAMP_RADS: f32 = 69.8;
pub const ACCEL_CLAMP_MPS2: f32 = 32.0 * GRAVITY_MPS2;
pub const BG_MAX_RADS: f32 = 0.02;
pub const BAZ_MAX_MPS2: f32 = 1.5;
pub const BB_MAX_M: f32 = 100.0;
pub const PD_MAX_M: f32 = 10_000.0;
pub const VD_MAX_MPS: f32 = 100.0;
pub const D_VALID_SIGMA_M: f32 = 1.0;
pub const VD_VALID_SIGMA_MPS: f32 = 0.5;
pub const P_QUAT_MAX_COV: f32 = 0.25;
pub const P_BG_MAX_COV: f32 = 4.0 * P0_BG_RADS * P0_BG_RADS;
pub const P_PD_MAX_COV: f32 = 1e6;
pub const P_VD_MAX_COV: f32 = VD_MAX_MPS * VD_MAX_MPS;
pub const P_BB_MAX_COV: f32 = 4.0 * P0_BB_M * P0_BB_M;
pub const P_BAZ_MAX_COV: f32 = BAZ_MAX_MPS2 * BAZ_MAX_MPS2;
pub const P_MIN_COV: f32 = 1e-12;

const P_MAX_COV: [f32; STATES] = [
    P_QUAT_MAX_COV,
    P_QUAT_MAX_COV,
    P_QUAT_MAX_COV,
    P_QUAT_MAX_COV,
    P_BG_MAX_COV,
    P_BG_MAX_COV,
    P_BG_MAX_COV,
    P_PD_MAX_COV,
    P_VD_MAX_COV,
    P_BB_MAX_COV,
    P_BAZ_MAX_COV,
];
const TILT_ARMED: [bool; STATES] = [true, true, true, true, false, false, false, false, false, false, false];
const TILT_DISARMED: [bool; STATES] = [true, true, true, true, true, true, true, false, false, false, false];
const VERT_ARMED: [bool; STATES] = [false, false, false, false, false, false, false, true, true, false, true];
const VERT_DISARMED: [bool; STATES] = [false, false, false, false, false, false, false, true, true, true, true];

const _: () = assert!(BG == 4 && PD == BG + 3 && VD == PD + 1 && BB == VD + 1 && BAZ == BB + 1 && STATES == BAZ + 1);
const _: () = assert!(ACCEL_MIN_G < 1.0 && 1.0 < ACCEL_MAX_G);
const _: () = assert!(ACCEL_SIGMA_DISARMED_NORM > 0.0 && ACCEL_SIGMA_DISARMED_NORM < ACCEL_SIGMA_ARMED_NORM);
const _: () = assert!(P_MIN_COV < P0_BG_RADS * P0_BG_RADS && P0_BG_RADS * P0_BG_RADS < P_BG_MAX_COV);
const _: () = assert!(0.25 * P0_TILT_RAD * P0_TILT_RAD < P_QUAT_MAX_COV);
const _: () = assert!(P0_BB_M * P0_BB_M < P_BB_MAX_COV && P0_BB_M < BB_MAX_M);
const _: () = assert!(D_VALID_SIGMA_M * D_VALID_SIGMA_M < P_PD_MAX_COV && VD_VALID_SIGMA_MPS * VD_VALID_SIGMA_MPS < P_VD_MAX_COV);

type Mat = [[f32; STATES]; STATES];

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Ekf2Stats {
    pub fused: u32,
    pub gated: u32,
    pub recovered: u32,
    pub baro_fused: u32,
    pub baro_gated: u32,
    pub baro_stale: u32,
    pub height_resets: u32,
}

#[derive(Clone, Copy, Debug)]
pub struct Ekf2 {
    q: [f32; 4],
    bg: [f32; 3],
    pd: f32,
    vd: f32,
    bb: f32,
    baz: f32,
    p: Mat,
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
    stats: Ekf2Stats,
}

fn xi(q: [f32; 4]) -> [[f32; 3]; 4] {
    let [w, x, y, z] = q;
    [[-x, -y, -z], [w, -z, y], [z, w, -x], [-y, x, w]]
}

fn down_jacobian(q: [f32; 4]) -> [[f32; 4]; 3] {
    let [w, x, y, z] = q;
    [
        [-2.0 * y, 2.0 * z, -2.0 * w, 2.0 * x],
        [2.0 * x, 2.0 * w, 2.0 * z, 2.0 * y],
        [2.0 * w, -2.0 * x, -2.0 * y, 2.0 * z],
    ]
}

fn covariance_at(q: [f32; 4]) -> Mat {
    let mut p = [[0.0; STATES]; STATES];
    let s = 0.25 * P0_TILT_RAD * P0_TILT_RAD;
    for i in 0..4 {
        for j in 0..4 {
            p[i][j] = s * (f32::from(u8::from(i == j)) - q[i] * q[j]);
        }
    }
    for i in BG..PD {
        p[i][i] = P0_BG_RADS * P0_BG_RADS;
    }
    for i in PD..STATES {
        p[i][i] = P_MIN_COV;
    }
    p
}

impl Ekf2 {
    pub fn new(tuning: &Tuning) -> Self {
        Ekf2 {
            q: [1.0, 0.0, 0.0, 0.0],
            bg: [0.0; 3],
            pd: 0.0,
            vd: 0.0,
            bb: 0.0,
            baz: 0.0,
            p: [[0.0; STATES]; STATES],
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
            stats: Ekf2Stats::default(),
        }
    }

    pub fn gyro_bias_rads(&self) -> [f32; 3] {
        self.bg
    }

    pub fn accel_z_bias_mps2(&self) -> f32 {
        self.baz
    }

    pub fn baro_bias_m(&self) -> f32 {
        self.bb
    }

    pub fn tilt_aligned(&self) -> bool {
        self.aligned
    }

    pub fn vertical_initialised(&self) -> bool {
        self.vertical
    }

    pub fn stats(&self) -> &Ekf2Stats {
        &self.stats
    }

    fn predict(&mut self, omega_rads: [f32; 3], f_mps2: [f32; 3], dt: f32) {
        let learn_bias = !self.armed;
        let h = 0.5 * dt;
        let [wx, wy, wz] = [0, 1, 2].map(|i| (omega_rads[i] - self.bg[i]) * h);
        let a = [[1.0, -wx, -wy, -wz], [wx, 1.0, wz, -wy], [wy, -wz, 1.0, wx], [wz, wy, -wx, 1.0]];
        let b = xi(self.q);
        let mut g = [[0.0; PD]; 4];
        for i in 0..4 {
            for j in 0..4 {
                g[i][j] = a[i][j];
            }
            if learn_bias {
                for j in 0..3 {
                    g[i][BG + j] = -h * b[i][j];
                }
            }
        }
        let q0 = self.q;
        for i in 0..4 {
            self.q[i] = (0..4).map(|k| a[i][k] * q0[k]).sum();
        }
        self.q = normalise_quat(self.q);

        let fc = [f_mps2[0], f_mps2[1], f_mps2[2] - self.baz];
        let d = down_in_body_norm(self.q);
        if self.vertical {
            let a_d = d[0] * fc[0] + d[1] * fc[1] + d[2] * fc[2] + GRAVITY_MPS2;
            self.pd += self.vd * dt + 0.5 * a_d * dt * dt;
            self.vd += a_d * dt;
        }
        let jd = down_jacobian(self.q);
        let jq = [0, 1, 2, 3].map(|c| dt * (fc[0] * jd[0][c] + fc[1] * jd[1][c] + fc[2] * jd[2][c]));
        let jb = -dt * d[2];

        let p = self.p;
        let mut m = p;
        for i in 0..4 {
            for j in 0..STATES {
                m[i][j] = (0..PD).map(|k| g[i][k] * p[k][j]).sum();
            }
        }
        for j in 0..STATES {
            m[PD][j] = p[PD][j] + dt * p[VD][j];
            m[VD][j] = p[VD][j] + (0..4).map(|c| jq[c] * p[c][j]).sum::<f32>() + jb * p[BAZ][j];
        }
        for i in 0..STATES {
            let row = m[i];
            for j in 0..4 {
                self.p[i][j] = (0..PD).map(|k| g[j][k] * row[k]).sum();
            }
            self.p[i][BG..].copy_from_slice(&row[BG..]);
            self.p[i][PD] = row[PD] + dt * row[VD];
            self.p[i][VD] = row[VD] + (0..4).map(|c| jq[c] * row[c]).sum::<f32>() + jb * row[BAZ];
        }

        let qq = 0.25 * dt * ARW_RAD_PER_SQRT_S * ARW_RAD_PER_SQRT_S;
        let q = self.q;
        for i in 0..4 {
            for j in 0..4 {
                self.p[i][j] += qq * (f32::from(u8::from(i == j)) - q[i] * q[j]);
            }
        }
        let qb = dt * BG_RW_RADS_PER_SQRT_S * BG_RW_RADS_PER_SQRT_S;
        for i in BG..PD {
            self.p[i][i] += qb;
        }
        self.p[VD][VD] += dt * self.vrw_mps_per_sqrt_s * self.vrw_mps_per_sqrt_s;
        self.p[BAZ][BAZ] += dt * self.baz_rw_mps2_per_sqrt_s * self.baz_rw_mps2_per_sqrt_s;
        if !self.armed {
            self.p[BB][BB] += dt * BB_WALK_M * BB_WALK_M / BB_WALK_S;
        }
    }

    fn fuse(&mut self, h: &[(usize, f32)], innov: f32, r: f32, keep: &[bool; STATES], gate_sigma_ratio: f32) -> bool {
        let mut ph = [0.0; STATES];
        for j in 0..STATES {
            ph[j] = h.iter().map(|&(c, hc)| self.p[j][c] * hc).sum();
        }
        let s = h.iter().map(|&(c, hc)| hc * ph[c]).sum::<f32>() + r;
        if !(s.is_finite() && s > 0.0) {
            return false;
        }
        if !innov.is_finite() || innov * innov > gate_sigma_ratio * gate_sigma_ratio * s {
            return false;
        }
        let mut k = [0.0; STATES];
        for i in 0..STATES {
            if keep[i] {
                k[i] = ph[i] / s;
            }
        }
        for i in 0..4 {
            self.q[i] += k[i] * innov;
        }
        for i in 0..3 {
            self.bg[i] += k[BG + i] * innov;
        }
        self.pd += k[PD] * innov;
        self.vd += k[VD] * innov;
        self.bb += k[BB] * innov;
        self.baz += k[BAZ] * innov;
        let mut m = self.p;
        for i in 0..STATES {
            for j in 0..STATES {
                m[i][j] -= k[i] * ph[j];
            }
        }
        let mut mh = [0.0; STATES];
        for i in 0..STATES {
            mh[i] = h.iter().map(|&(c, hc)| m[i][c] * hc).sum();
        }
        for i in 0..STATES {
            for j in 0..STATES {
                self.p[i][j] = m[i][j] - mh[i] * k[j] + r * k[i] * k[j];
            }
        }
        true
    }

    fn fuse_tilt(&mut self, d_meas: [f32; 3]) {
        let sigma = if self.armed { ACCEL_SIGMA_ARMED_NORM } else { ACCEL_SIGMA_DISARMED_NORM };
        let keep = if self.armed { &TILT_ARMED } else { &TILT_DISARMED };
        for (axis, z) in d_meas.into_iter().enumerate() {
            let hx = down_in_body_norm(self.q)[axis];
            let hq = down_jacobian(self.q)[axis];
            let h = [(0, hq[0]), (1, hq[1]), (2, hq[2]), (3, hq[3])];
            self.fuse(&h, z - hx, sigma * sigma, keep, f32::INFINITY);
        }
    }

    fn fuse_rest(&mut self) {
        let rd = ZUPT_D_SIGMA_M * ZUPT_D_SIGMA_M;
        let rv = ZUPT_VD_SIGMA_MPS * ZUPT_VD_SIGMA_MPS;
        self.fuse(&[(PD, 1.0)], -self.pd, rd, &VERT_DISARMED, f32::INFINITY);
        self.fuse(&[(VD, 1.0)], -self.vd, rv, &VERT_DISARMED, f32::INFINITY);
    }

    fn init_vertical(&mut self, t_us: u64, h_b: f32) {
        self.pd = -h_b;
        self.vd = 0.0;
        self.bb = 0.0;
        self.baz = 0.0;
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
        self.last_aid_us = t_us;
    }

    fn fuse_baro(&mut self, t_us: u64, baro: Option<&BaroSample>) {
        let Some(b) = baro.filter(|b| b.reading.pressure_pa.is_finite() && b.reading.pressure_pa > 0.0) else {
            return;
        };
        let age_us = t_us.saturating_sub(b.t_us);
        if age_us > BARO_AGE_MAX_US {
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
        if !self.vertical {
            self.init_vertical(t_us, h_b);
            return;
        }
        let tau = (age_us + self.baro_delay_us) as f32 * 1e-6;
        let r = self.baro_sigma_m * self.baro_sigma_m;
        let innov = h_b - (-self.pd + self.vd * tau + self.bb);
        let keep = if self.armed { &VERT_ARMED } else { &VERT_DISARMED };
        if self.fuse(&[(PD, -1.0), (VD, tau), (BB, 1.0)], innov, r, keep, self.gate_sigma_ratio) {
            self.last_aid_us = t_us;
            self.stats.baro_fused = self.stats.baro_fused.wrapping_add(1);
            return;
        }
        self.stats.baro_gated = self.stats.baro_gated.wrapping_add(1);
        if t_us.saturating_sub(self.last_aid_us) >= self.aid_timeout_us {
            if !self.armed {
                self.vd = 0.0;
            }
            self.pd = self.bb + self.vd * tau - h_b;
            for j in 0..STATES {
                self.p[PD][j] = 0.0;
                self.p[j][PD] = 0.0;
            }
            self.p[PD][PD] = r;
            self.last_aid_us = t_us;
            self.stats.height_resets = self.stats.height_resets.wrapping_add(1);
        }
    }

    fn condition(&mut self) {
        self.q = normalise_quat(self.q);
        let q = self.q;
        let mut v = [0.0; 4];
        for i in 0..4 {
            v[i] = (0..4).map(|k| self.p[i][k] * q[k]).sum();
        }
        let c: f32 = (0..4).map(|k| q[k] * v[k]).sum();
        for i in 0..4 {
            for j in 0..4 {
                self.p[i][j] += -q[i] * v[j] - v[i] * q[j] + c * q[i] * q[j];
            }
        }
        for j in BG..STATES {
            let u: f32 = (0..4).map(|i| q[i] * self.p[i][j]).sum();
            for i in 0..4 {
                self.p[i][j] -= q[i] * u;
            }
        }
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
        self.bg = self.bg.map(|b| b.clamp(-BG_MAX_RADS, BG_MAX_RADS));
        self.pd = self.pd.clamp(-PD_MAX_M, PD_MAX_M);
        self.vd = self.vd.clamp(-VD_MAX_MPS, VD_MAX_MPS);
        self.bb = self.bb.clamp(-BB_MAX_M, BB_MAX_M);
        self.baz = self.baz.clamp(-BAZ_MAX_MPS2, BAZ_MAX_MPS2);
    }

    fn healthy(&self) -> bool {
        self.q
            .iter()
            .chain(&self.bg)
            .chain(&[self.pd, self.vd, self.bb, self.baz])
            .chain(self.p.iter().flatten())
            .all(|v| v.is_finite())
    }

    fn quadratic(&self, psi: [f32; 4]) -> f32 {
        let mut s = 0.0;
        for i in 0..4 {
            for j in 0..4 {
                s += psi[i] * self.p[i][j] * psi[j];
            }
        }
        4.0 * s
    }

    fn tilt_sigma_rad(&self) -> f32 {
        if !self.aligned {
            return f32::INFINITY;
        }
        let [w, x, y, z] = self.q;
        libm::sqrtf((self.quadratic([-x, w, -z, y]) + self.quadratic([-y, z, w, -x])).max(0.0))
    }

    fn vertical_sigma(&self) -> (f32, f32) {
        if !(self.aligned && self.vertical) {
            return (f32::INFINITY, f32::INFINITY);
        }
        (libm::sqrtf(self.p[PD][PD].max(0.0)), libm::sqrtf(self.p[VD][VD].max(0.0)))
    }
}

impl Estimator for Ekf2 {
    fn update(&mut self, sensors: &Sensors) -> NavState {
        let imu = &sensors.imu1;
        let t_us = imu.t_us;
        let dt = match self.t_prev_us {
            Some(prev) => t_us.saturating_sub(prev).min(DT_MAX_US) as f32 * 1e-6,
            None => 0.0,
        };
        self.t_prev_us = Some(t_us);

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
                self.q = normalise_quat([1.0 + dz, dy, -dx, 0.0]);
                self.bg = [0.0; 3];
                self.p = covariance_at(self.q);
                self.aligned = true;
                self.vertical = false;
            }
        } else {
            if gyro_ok && dt > 0.0 {
                self.predict(omega, self.accel_last, dt);
            }
            if accepted {
                self.fuse_tilt(d_meas);
                if self.vertical && !self.armed {
                    self.fuse_rest();
                }
                self.stats.fused = self.stats.fused.wrapping_add(1);
            } else {
                self.stats.gated = self.stats.gated.wrapping_add(1);
            }
            self.fuse_baro(t_us, sensors.baro.as_ref());
            self.condition();
            if !self.healthy() {
                self.aligned = false;
                self.vertical = false;
                self.q = [1.0, 0.0, 0.0, 0.0];
                self.bg = [0.0; 3];
                self.pd = 0.0;
                self.vd = 0.0;
                self.bb = 0.0;
                self.baz = 0.0;
                self.stats.recovered = self.stats.recovered.wrapping_add(1);
            }
        }

        let q = if self.q[0] < 0.0 { self.q.map(|v| -v) } else { self.q };
        let [r0, r1, r2] = self.rates_lpf;
        let [b0, b1, b2] = self.bg;
        let (sigma_d, sigma_vd) = self.vertical_sigma();
        let vertical_valid = self.aligned
            && self.vertical
            && t_us.saturating_sub(self.last_aid_us) < self.aid_timeout_us
            && sigma_d <= D_VALID_SIGMA_M
            && sigma_vd <= VD_VALID_SIGMA_MPS;
        let (pd, vd) = if self.aligned && self.vertical { (self.pd, self.vd) } else { (0.0, 0.0) };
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
