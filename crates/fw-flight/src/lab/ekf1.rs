#![allow(clippy::indexing_slicing, clippy::needless_range_loop, reason = "fixed-size filter arrays indexed by constants and bounded loops")]

use crate::gnc::{Estimator, NavSigma, NavState, Sensors, Valid};
use crate::quat::{normalise_quat, pt1_any};
use crate::tuning::Tuning;
use fw_core::calib::GRAVITY_MPS2;

pub const STATES: usize = 7;
pub const ARW_RAD_PER_SQRT_S: f32 = 1e-3;
pub const BG_RW_RADS_PER_SQRT_S: f32 = 2e-5;
pub const P0_TILT_RAD: f32 = 0.1;
pub const P0_BG_RADS: f32 = 0.01;
pub const ACCEL_SIGMA_ARMED_NORM: f32 = 0.113;
pub const ACCEL_SIGMA_DISARMED_NORM: f32 = 0.0113;
pub const ACCEL_MIN_G: f32 = 0.9;
pub const ACCEL_MAX_G: f32 = 1.1;
pub const DT_MAX_US: u64 = 5_000;
pub const GYRO_CLAMP_RADS: f32 = 69.8;
pub const ACCEL_CLAMP_MPS2: f32 = 32.0 * GRAVITY_MPS2;
pub const BG_MAX_RADS: f32 = 0.02;
pub const P_QUAT_MAX_COV: f32 = 0.25;
pub const P_BG_MAX_COV: f32 = 4.0 * P0_BG_RADS * P0_BG_RADS;
pub const P_MIN_COV: f32 = 1e-12;

const _: () = assert!(ACCEL_MIN_G < 1.0 && 1.0 < ACCEL_MAX_G);
const _: () = assert!(ACCEL_SIGMA_DISARMED_NORM > 0.0 && ACCEL_SIGMA_DISARMED_NORM < ACCEL_SIGMA_ARMED_NORM);
const _: () = assert!(P_MIN_COV < P0_BG_RADS * P0_BG_RADS && P0_BG_RADS * P0_BG_RADS < P_BG_MAX_COV);
const _: () = assert!(0.25 * P0_TILT_RAD * P0_TILT_RAD < P_QUAT_MAX_COV);

type Mat = [[f32; STATES]; STATES];

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Ekf1Stats {
    pub fused: u32,
    pub gated: u32,
    pub recovered: u32,
}

#[derive(Clone, Copy, Debug)]
pub struct Ekf1 {
    q: [f32; 4],
    bg: [f32; 3],
    p: Mat,
    rates_lpf: [f32; 3],
    accel_lpf: [f32; 3],
    t_prev_us: Option<u64>,
    gyro_seen: bool,
    accel_seen: bool,
    aligned: bool,
    armed: bool,
    gyro_lpf_hz: f32,
    accel_lpf_hz: f32,
    stats: Ekf1Stats,
}

fn xi(q: [f32; 4]) -> [[f32; 3]; 4] {
    let [w, x, y, z] = q;
    [[-x, -y, -z], [w, -z, y], [z, w, -x], [-y, x, w]]
}

fn covariance_at(q: [f32; 4]) -> Mat {
    let mut p = [[0.0; STATES]; STATES];
    let s = 0.25 * P0_TILT_RAD * P0_TILT_RAD;
    for i in 0..4 {
        for j in 0..4 {
            p[i][j] = s * (f32::from(u8::from(i == j)) - q[i] * q[j]);
        }
    }
    for i in 4..STATES {
        p[i][i] = P0_BG_RADS * P0_BG_RADS;
    }
    p
}

impl Ekf1 {
    pub fn new(tuning: &Tuning) -> Self {
        Ekf1 {
            q: [1.0, 0.0, 0.0, 0.0],
            bg: [0.0; 3],
            p: [[0.0; STATES]; STATES],
            rates_lpf: [0.0; 3],
            accel_lpf: [0.0; 3],
            t_prev_us: None,
            gyro_seen: false,
            accel_seen: false,
            aligned: false,
            armed: false,
            gyro_lpf_hz: tuning.ins_gyro_lpf_hz,
            accel_lpf_hz: tuning.ins_accel_lpf_hz,
            stats: Ekf1Stats::default(),
        }
    }

    pub fn gyro_bias_rads(&self) -> [f32; 3] {
        self.bg
    }

    pub fn tilt_aligned(&self) -> bool {
        self.aligned
    }

    pub fn stats(&self) -> &Ekf1Stats {
        &self.stats
    }

    fn predict(&mut self, omega_rads: [f32; 3], dt: f32, learn_bias: bool) {
        let h = 0.5 * dt;
        let [wx, wy, wz] = [0, 1, 2].map(|i| (omega_rads[i] - self.bg[i]) * h);
        let a = [[1.0, -wx, -wy, -wz], [wx, 1.0, wz, -wy], [wy, -wz, 1.0, wx], [wz, wy, -wx, 1.0]];
        let b = xi(self.q);
        let mut g = [[0.0; STATES]; 4];
        for i in 0..4 {
            for j in 0..4 {
                g[i][j] = a[i][j];
            }
            if learn_bias {
                for j in 0..3 {
                    g[i][4 + j] = -h * b[i][j];
                }
            }
        }
        let q0 = self.q;
        for i in 0..4 {
            self.q[i] = (0..4).map(|k| a[i][k] * q0[k]).sum();
        }
        self.q = normalise_quat(self.q);

        let mut gp = [[0.0; STATES]; 4];
        for i in 0..4 {
            for j in 0..STATES {
                let mut s = 0.0;
                for k in 0..STATES {
                    s += g[i][k] * self.p[k][j];
                }
                gp[i][j] = s;
            }
        }
        let qq = 0.25 * dt * ARW_RAD_PER_SQRT_S * ARW_RAD_PER_SQRT_S;
        let q = self.q;
        for i in 0..4 {
            for j in 0..4 {
                let mut s = 0.0;
                for k in 0..STATES {
                    s += gp[i][k] * g[j][k];
                }
                self.p[i][j] = s + qq * (f32::from(u8::from(i == j)) - q[i] * q[j]);
            }
            for j in 4..STATES {
                self.p[i][j] = gp[i][j];
                self.p[j][i] = gp[i][j];
            }
        }
        let qb = dt * BG_RW_RADS_PER_SQRT_S * BG_RW_RADS_PER_SQRT_S;
        for i in 4..STATES {
            self.p[i][i] += qb;
        }
    }

    fn fuse(&mut self, axis: usize, z_norm: f32, r: f32, learn_bias: bool) {
        let [w, x, y, z] = self.q;
        let (hx, hq) = match axis {
            0 => (2.0 * (x * z - w * y), [-2.0 * y, 2.0 * z, -2.0 * w, 2.0 * x]),
            1 => (2.0 * (y * z + w * x), [2.0 * x, 2.0 * w, 2.0 * z, 2.0 * y]),
            _ => (w * w - x * x - y * y + z * z, [2.0 * w, -2.0 * x, -2.0 * y, 2.0 * z]),
        };
        let mut ph = [0.0; STATES];
        for j in 0..STATES {
            ph[j] = (0..4).map(|c| self.p[j][c] * hq[c]).sum();
        }
        let s = (0..4).map(|c| hq[c] * ph[c]).sum::<f32>() + r;
        if !(s.is_finite() && s > 0.0) {
            return;
        }
        let mut k = ph.map(|v| v / s);
        if !learn_bias {
            for kb in k.iter_mut().skip(4) {
                *kb = 0.0;
            }
        }
        let innov = z_norm - hx;
        for i in 0..4 {
            self.q[i] += k[i] * innov;
        }
        for i in 0..3 {
            self.bg[i] += k[4 + i] * innov;
        }
        let mut m = self.p;
        for i in 0..STATES {
            for j in 0..STATES {
                m[i][j] -= k[i] * ph[j];
            }
        }
        let mut mh = [0.0; STATES];
        for i in 0..STATES {
            mh[i] = (0..4).map(|c| m[i][c] * hq[c]).sum();
        }
        for i in 0..STATES {
            for j in 0..STATES {
                self.p[i][j] = m[i][j] - mh[i] * k[j] + r * k[i] * k[j];
            }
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
        for j in 4..STATES {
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
            let max = if i < 4 { P_QUAT_MAX_COV } else { P_BG_MAX_COV };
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
    }

    fn healthy(&self) -> bool {
        self.q.iter().chain(&self.bg).chain(self.p.iter().flatten()).all(|v| v.is_finite())
    }

    fn tilt_sigma_rad(&self) -> f32 {
        if !self.aligned {
            return f32::INFINITY;
        }
        let [w, x, y, z] = self.q;
        let var = |psi: [f32; 4]| -> f32 {
            let mut s = 0.0;
            for i in 0..4 {
                for j in 0..4 {
                    s += psi[i] * self.p[i][j] * psi[j];
                }
            }
            4.0 * s
        };
        libm::sqrtf((var([-x, w, -z, y]) + var([-y, z, w, -x])).max(0.0))
    }
}

impl Estimator for Ekf1 {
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
            }
        } else {
            if gyro_ok && dt > 0.0 {
                self.predict(omega, dt, !self.armed);
            }
            if accepted {
                let sigma = if self.armed { ACCEL_SIGMA_ARMED_NORM } else { ACCEL_SIGMA_DISARMED_NORM };
                let r = sigma * sigma;
                for (axis, z) in d_meas.into_iter().enumerate() {
                    self.fuse(axis, z, r, !self.armed);
                }
                self.stats.fused = self.stats.fused.wrapping_add(1);
            } else {
                self.stats.gated = self.stats.gated.wrapping_add(1);
            }
            self.condition();
            if !self.healthy() {
                self.aligned = false;
                self.q = [1.0, 0.0, 0.0, 0.0];
                self.bg = [0.0; 3];
                self.stats.recovered = self.stats.recovered.wrapping_add(1);
            }
        }

        let q = if self.q[0] < 0.0 { self.q.map(|v| -v) } else { self.q };
        let [r0, r1, r2] = self.rates_lpf;
        let [b0, b1, b2] = self.bg;
        let inf = f32::INFINITY;
        NavState {
            t_us,
            attitude_quat: q,
            rates_rads: [r0 - b0, r1 - b1, r2 - b2],
            velocity_mps: [0.0; 3],
            position_m: [0.0; 3],
            valid: Valid {
                tilt: self.aligned,
                rates: self.gyro_seen,
                ..Valid::NONE
            },
            sigma: Some(NavSigma {
                tilt_rad: self.tilt_sigma_rad(),
                heading_rad: inf,
                velocity_ne_mps: inf,
                velocity_d_mps: inf,
                position_ne_m: inf,
                position_d_m: inf,
            }),
        }
    }

    fn set_armed(&mut self, armed: bool) {
        self.armed = armed;
    }
}
