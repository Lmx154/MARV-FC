
use crate::gnc::{Controller, GyroRates, NavState, RateLog, Refused, Saturation, Setpoint, ThrustTorque};
use crate::mahony::DT_MAX_US;
use crate::notch::{Notch, usable_hz};
use crate::quat::{conj_quat, down_in_body_norm, mul_quat, pt1_any};
use crate::tuning::{Gains, Tuning, full_thrust_ref_n};
use fw_core::calib::GRAVITY_MPS2;
use fw_core::esc::LINES;

fn tilt_factor(cos: f32, cos_min: f32, gain: f32) -> f32 {
    let inverted = (gain * cos).clamp(0.0, 1.0);
    let lift = if cos < cos_min {
        cos_min
    } else if cos > 1.0 {
        1.0
    } else {
        cos
    };
    inverted / lift
}

#[derive(Clone, Copy, Debug)]
struct Axis {
    kp_nm_per_rads: f32,
    ki_nm_per_rad: f32,
    kd_nm_per_rads2: f32,
    imax_nm: f32,
    i_nm: f32,
    m_rads: f32,
}

impl Axis {
    fn new(kp: f32, ki: f32, kd: f32, imax: f32) -> Self {
        Axis {
            kp_nm_per_rads: kp,
            ki_nm_per_rad: ki,
            kd_nm_per_rads2: kd,
            imax_nm: imax,
            i_nm: 0.0,
            m_rads: 0.0,
        }
    }

    fn step(
        &mut self,
        err: f32,
        rate: f32,
        dt_s: f32,
        first: bool,
        limited: bool,
        ground: bool,
        fltd_hz: f32,
    ) -> [f32; 3] {
        let m = if first {
            rate
        } else {
            pt1_any(self.m_rads, rate, dt_s, fltd_hz)
        };
        let d = if dt_s > 0.0 {
            -self.kd_nm_per_rads2 * (m - self.m_rads) / dt_s
        } else {
            0.0
        };
        self.m_rads = m;
        if ground {
            self.i_nm = 0.0;
        } else {
            let i_next = self.i_nm + self.ki_nm_per_rad * err * dt_s;
            if !(limited && i_next.abs() > self.i_nm.abs()) {
                self.i_nm = i_next;
            }
            self.i_nm = self.i_nm.max(-self.imax_nm).min(self.imax_nm);
        }
        [self.kp_nm_per_rads * err, self.i_nm, d]
    }
}

fn limit_length(v: [f32; 2], limit: f32) -> ([f32; 2], bool) {
    let n = libm::sqrtf(v[0] * v[0] + v[1] * v[1]);
    if n > limit {
        let k = limit / n;
        ([v[0] * k, v[1] * k], true)
    } else {
        (v, false)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct CascadedPid {
    k_rp_per_s: f32,
    k_y_per_s: f32,
    fltd_hz: f32,
    ground_thrust_g: f32,
    mass_ref: f32,
    ground_thrust_n: f32,
    axes: [Axis; 3],
    t_prev_us: Option<u64>,
    posz_p_per_s: f32,
    velz_p_per_s: f32,
    velz_i_per_s2: f32,
    velz_imax_mps2: f32,
    speed_up_mps: f32,
    speed_dn_mps: f32,
    tilt_cos_min: f32,
    tilt_inverted_gain: f32,
    thrust_full_n: f32,
    alt_i_down_mps2: f32,
    alt_active: bool,
    posxy_p_per_s: f32,
    velxy_p_per_s: f32,
    velxy_i_per_s2: f32,
    speed_xy_mps: f32,
    angle_max_rad: f32,
    a_max_mps2: f32,
    xy_i_mps2: [f32; 2],
    pos_active: bool,
    q_sp_pos: [f32; 4],
    notch: Notch,
    notch_on: bool,
    rate_p_hz: f32,
    rates_p_in: Option<[f32; 3]>,
    rates_p_lpf: Option<[f32; 3]>,
    rate_log: RateLog,
    #[cfg(test)]
    pub(crate) antiwindup_off: bool,
    #[cfg(test)]
    pub(crate) position_clears_alt_active: bool,
    #[cfg(test)]
    pub(crate) rotation_flipped: bool,
    #[cfg(test)]
    pub(crate) entry_keeps_integrator: bool,
}

impl CascadedPid {
    pub fn new(tuning: &Tuning, fs_hz: f32, weight_ref_n: f32) -> Self {
        let mass = weight_ref_n / GRAVITY_MPS2;
        let [p0, p1, p2] = tuning.atc_rat_p_nm_per_rads;
        let [i0, i1, i2] = tuning.atc_rat_i_nm_per_rad;
        let [d0, d1, d2] = tuning.atc_rat_d_nm_per_rads2;
        let [m0, m1, m2] = tuning.atc_rat_imax_nm;
        CascadedPid {
            k_rp_per_s: tuning.atc_ang_rp_p_per_s,
            k_y_per_s: tuning.atc_ang_yaw_p_per_s,
            fltd_hz: tuning.atc_rat_fltd_hz,
            ground_thrust_g: tuning.ground_thrust_g,
            mass_ref: mass,
            ground_thrust_n: tuning.ground_thrust_g * mass * GRAVITY_MPS2,
            axes: [
                Axis::new(p0, i0, d0, m0),
                Axis::new(p1, i1, d1, m1),
                Axis::new(p2, i2, d2, m2),
            ],
            t_prev_us: None,
            posz_p_per_s: tuning.psc_posz_p_per_s,
            velz_p_per_s: tuning.psc_velz_p_per_s,
            velz_i_per_s2: tuning.psc_velz_i_per_s2,
            velz_imax_mps2: tuning.psc_velz_imax_mps2,
            speed_up_mps: tuning.pilot_speed_up_mps,
            speed_dn_mps: tuning.pilot_speed_dn_mps,
            tilt_cos_min: tuning.thr_tilt_cos_min_norm,
            tilt_inverted_gain: tuning.thr_inverted_gain_ratio,
            thrust_full_n: full_thrust_ref_n(tuning.pilot_thrust_max_g, weight_ref_n),
            alt_i_down_mps2: 0.0,
            alt_active: false,
            posxy_p_per_s: tuning.psc_posxy_p_per_s,
            velxy_p_per_s: tuning.psc_velxy_p_per_s,
            velxy_i_per_s2: tuning.psc_velxy_i_per_s2,
            speed_xy_mps: tuning.pilot_speed_xy_mps,
            angle_max_rad: tuning.angle_max_rad,
            a_max_mps2: GRAVITY_MPS2 * libm::tanf(tuning.angle_max_rad),
            xy_i_mps2: [0.0; 2],
            pos_active: false,
            q_sp_pos: [0.0; 4],
            notch: Notch::new(tuning, fs_hz),
            notch_on: false,
            rate_p_hz: tuning.rate_p_lpf_hz,
            rates_p_in: None,
            rates_p_lpf: None,
            rate_log: RateLog::NONE,
            #[cfg(test)]
            antiwindup_off: false,
            #[cfg(test)]
            position_clears_alt_active: false,
            #[cfg(test)]
            rotation_flipped: false,
            #[cfg(test)]
            entry_keeps_integrator: false,
        }
    }

    fn vertical_thrust(
        &mut self,
        nav: &NavState,
        down_m: f32,
        v_ff: f32,
        a_ff: f32,
        dt_s: f32,
        limited: &Saturation,
    ) -> f32 {
        let entry = !self.alt_active;
        if entry {
            self.alt_i_down_mps2 = 0.0;
            self.alt_active = true;
        }
        let (d, v_d) = (nav.position_m[2], nav.velocity_mps[2]);
        let v_sp = (self.posz_p_per_s * (down_m - d) + v_ff)
            .max(-self.speed_up_mps)
            .min(self.speed_dn_mps);
        let e_v = v_sp - v_d;
        let a_d = self.velz_p_per_s * e_v + self.alt_i_down_mps2 + a_ff;
        let cos = down_in_body_norm(nav.attitude_quat)[2];
        let wanted = self.mass_ref * (GRAVITY_MPS2 - a_d) * tilt_factor(cos, self.tilt_cos_min, self.tilt_inverted_gain);
        let thrust_n = wanted.max(0.0).min(self.thrust_full_n);
        let at_min = wanted <= 0.0 || limited.thrust_low;
        let at_max = wanted >= self.thrust_full_n || limited.thrust_high;
        let frozen = (at_min && e_v >= 0.0) || (at_max && e_v <= 0.0);
        #[cfg(test)]
        let frozen = frozen && !self.antiwindup_off;
        if !entry && !frozen {
            self.alt_i_down_mps2 += self.velz_i_per_s2 * e_v * dt_s;
        }
        self.alt_i_down_mps2 = self.alt_i_down_mps2.max(-self.velz_imax_mps2).min(self.velz_imax_mps2);
        thrust_n
    }

    #[cfg(test)]
    pub(crate) fn vertical_integrator(&self) -> f32 {
        self.alt_i_down_mps2
    }

    #[cfg(test)]
    pub(crate) fn speed_limit_xy(&self) -> f32 {
        self.speed_xy_mps
    }

    #[cfg(test)]
    pub(crate) fn horizontal_integrator(&self) -> [f32; 2] {
        self.xy_i_mps2
    }

    fn horizontal(
        &mut self,
        nav: &NavState,
        target: [f32; 3],
        v_ff: [f32; 3],
        a_ff: [f32; 2],
        heading_rad: f32,
        dt_s: f32,
        entry: bool,
    ) -> [f32; 4] {
        #[cfg(test)]
        let keep = self.entry_keeps_integrator;
        #[cfg(not(test))]
        let keep = false;
        if entry && !keep {
            self.xy_i_mps2 = [0.0; 2];
        }
        let [pn, pe, _] = nav.position_m;
        let [vn, ve, _] = nav.velocity_mps;
        let (v_sp, _) = limit_length(
            [
                self.posxy_p_per_s * (target[0] - pn) + v_ff[0],
                self.posxy_p_per_s * (target[1] - pe) + v_ff[1],
            ],
            self.speed_xy_mps,
        );
        let e_v = [v_sp[0] - vn, v_sp[1] - ve];
        let [i_n, i_e] = self.xy_i_mps2;
        let (a, clipped) = limit_length(
            [self.velxy_p_per_s * e_v[0] + i_n + a_ff[0], self.velxy_p_per_s * e_v[1] + i_e + a_ff[1]],
            self.a_max_mps2,
        );
        #[cfg(test)]
        let clipped = clipped && !self.antiwindup_off;
        let next = [
            i_n + self.velxy_i_per_s2 * e_v[0] * dt_s,
            i_e + self.velxy_i_per_s2 * e_v[1] * dt_s,
        ];
        let longer = next[0] * next[0] + next[1] * next[1] > i_n * i_n + i_e * i_e;
        if !entry && !(clipped && longer) {
            self.xy_i_mps2 = next;
        }
        self.xy_i_mps2 = limit_length(self.xy_i_mps2, self.a_max_mps2).0;
        let (s, c) = (libm::sinf(heading_rad), libm::cosf(heading_rad));
        #[cfg(test)]
        let s = if self.rotation_flipped { -s } else { s };
        let (ax, ay) = (c * a[0] + s * a[1], -s * a[0] + c * a[1]);
        let n = libm::sqrtf(ax * ax + ay * ay);
        let tilt = if n > 0.0 {
            let theta = libm::atanf(n / GRAVITY_MPS2);
            let half = (if theta > self.angle_max_rad { self.angle_max_rad } else { theta }) / 2.0;
            let k = libm::sinf(half) / n;
            [libm::cosf(half), k * ay, -k * ax, 0.0]
        } else {
            [1.0, 0.0, 0.0, 0.0]
        };
        let h = heading_rad / 2.0;
        mul_quat([libm::cosf(h), 0.0, 0.0, libm::sinf(h)], tilt)
    }

    fn attitude_to_rates(&self, q: [f32; 4], q_sp: [f32; 4], heading_rate_rads: f32) -> [f32; 3] {
        let mut q_e = mul_quat(conj_quat(q), q_sp);
        if q_e[0] < 0.0 {
            q_e = q_e.map(|v| -v);
        }
        let [_, x, y, z] = q_e;
        let [dx, dy, dz] = down_in_body_norm(q);
        [
            self.k_rp_per_s * 2.0 * x + heading_rate_rads * dx,
            self.k_rp_per_s * 2.0 * y + heading_rate_rads * dy,
            self.k_y_per_s * 2.0 * z + heading_rate_rads * dz,
        ]
    }
}

impl Controller for CascadedPid {
    fn update(
        &mut self,
        nav: &NavState,
        sp: &Setpoint,
        limited: &Saturation,
    ) -> Result<ThrustTorque, Refused> {
        let is_position = matches!(*sp, Setpoint::Position { .. });
        let entry_xy = is_position && !self.pos_active;
        self.pos_active = is_position;
        self.q_sp_pos = [0.0; 4];
        let first = self.t_prev_us.is_none();
        let dt = match self.t_prev_us {
            Some(prev) => nav.t_us.saturating_sub(prev).min(DT_MAX_US) as f32 * 1e-6,
            None => 0.0,
        };
        let (rate_sp, thrust_n, alt) = match *sp {
            Setpoint::Rates {
                rates_rads,
                thrust_n,
            } => (rates_rads, Some(thrust_n), None),
            Setpoint::Attitude {
                attitude_quat,
                heading_rate_rads,
                thrust_n,
            } => (
                self.attitude_to_rates(nav.attitude_quat, attitude_quat, heading_rate_rads),
                Some(thrust_n),
                None,
            ),
            Setpoint::Altitude {
                attitude_quat,
                heading_rate_rads,
                down_m,
                velocity_d_mps,
            } => (
                self.attitude_to_rates(nav.attitude_quat, attitude_quat, heading_rate_rads),
                None,
                Some((down_m, velocity_d_mps, 0.0)),
            ),
            Setpoint::Position {
                position_m,
                velocity_mps,
                heading_rad,
                heading_rate_rads,
                accel_d_mps2,
                accel_ne_mps2,
            } => {
                #[cfg(test)]
                if self.position_clears_alt_active {
                    self.alt_active = false;
                }
                let q_sp = self.horizontal(nav, position_m, velocity_mps, accel_ne_mps2, heading_rad, dt, entry_xy);
                self.q_sp_pos = q_sp;
                (
                    self.attitude_to_rates(nav.attitude_quat, q_sp, heading_rate_rads),
                    None,
                    Some((position_m[2], velocity_mps[2], accel_d_mps2)),
                )
            }
            Setpoint::Waypoint { .. } => {
                self.alt_active = false;
                return Err(Refused);
            }
        };
        self.t_prev_us = Some(nav.t_us);
        let thrust_n = match (thrust_n, alt) {
            (_, Some((down_m, v_ff, a_ff))) => self.vertical_thrust(nav, down_m, v_ff, a_ff, dt, limited),
            (stick, None) => {
                self.alt_active = false;
                stick.unwrap_or(0.0)
            }
        };

        let [sx, sy, sz] = rate_sp;
        let rates = if self.notch_on {
            self.notch.apply_rads(nav.rates_rads)
        } else {
            nav.rates_rads
        };
        let rates_p = match (self.rates_p_in.take(), self.rate_p_hz > 0.0) {
            (Some(x), true) => {
                let p_hz = self.rate_p_hz;
                let y = match self.rates_p_lpf {
                    Some([a, b, c]) if !first => [pt1_any(a, x[0], dt, p_hz), pt1_any(b, x[1], dt, p_hz), pt1_any(c, x[2], dt, p_hz)],
                    _ => x,
                };
                self.rates_p_lpf = Some(y);
                y
            }
            _ => {
                self.rates_p_lpf = None;
                rates
            }
        };
        let [mx, my, mz] = rates;
        let [px, py, pz] = rates_p;
        let hz = self.fltd_hz;
        let ground = thrust_n < self.ground_thrust_n;
        let [roll, pitch, yaw] = &mut self.axes;
        let [rp, ri, rd] = roll.step(sx - px, mx, dt, first, limited.roll, ground, hz);
        let [pp, pi, pd] = pitch.step(sy - py, my, dt, first, limited.pitch, ground, hz);
        let [yp, yi, yd] = yaw.step(sz - pz, mz, dt, first, limited.yaw, ground, hz);
        self.rate_log = RateLog {
            target_rads: rate_sp,
            p_nm: [rp, pp, yp],
            i_nm: [ri, pi, yi],
            d_nm: [rd, pd, yd],
            rate_rads: rates,
            ..self.rate_log
        };
        Ok(ThrustTorque {
            thrust_n: thrust_n.max(0.0),
            torque_nm: [rp + ri + rd, pp + pi + pd, yp + yi + yd],
        })
    }

    fn reset(&mut self) {
        for axis in self.axes.iter_mut() {
            axis.i_nm = 0.0;
            axis.m_rads = 0.0;
        }
        self.t_prev_us = None;
        self.alt_i_down_mps2 = 0.0;
        self.alt_active = false;
        self.xy_i_mps2 = [0.0; 2];
        self.pos_active = false;
        self.q_sp_pos = [0.0; 4];
        self.notch.reset();
        self.rates_p_in = None;
        self.rates_p_lpf = None;
        self.rate_log = RateLog {
            f1_hz: self.rate_log.f1_hz,
            on: self.rate_log.on,
            ..RateLog::NONE
        };
    }

    fn set_speed_limit_xy(&mut self, speed_mps: f32) {
        self.speed_xy_mps = speed_mps;
    }

    fn set_gains(&mut self, gains: &Gains) {
        let Gains {
            values_any: [rp, yaw, p0, p1, p2, i0, i1, i2, d0, d1, m0, m1, m2, fltd, posz_p, velz_p, velz_i, velz_imax, posxy_p, velxy_p, velxy_i],
        } = *gains;
        self.posz_p_per_s = posz_p;
        self.velz_p_per_s = velz_p;
        self.velz_i_per_s2 = velz_i;
        self.velz_imax_mps2 = velz_imax;
        self.posxy_p_per_s = posxy_p;
        self.velxy_p_per_s = velxy_p;
        self.velxy_i_per_s2 = velxy_i;
        self.k_rp_per_s = rp;
        self.k_y_per_s = yaw;
        self.fltd_hz = fltd;
        let [a0, a1, a2] = &mut self.axes;
        (a0.kp_nm_per_rads, a0.ki_nm_per_rad, a0.kd_nm_per_rads2, a0.imax_nm) = (p0, i0, d0, m0);
        (a1.kp_nm_per_rads, a1.ki_nm_per_rad, a1.kd_nm_per_rads2, a1.imax_nm) = (p1, i1, d1, m1);
        (a2.kp_nm_per_rads, a2.ki_nm_per_rad, a2.imax_nm) = (p2, i2, m2);
    }

    fn set_thrust_ref(&mut self, weight_ref_n: f32, pilot_thrust_max_g: f32) {
        let mass = weight_ref_n / GRAVITY_MPS2;
        self.mass_ref = mass;
        self.ground_thrust_n = self.ground_thrust_g * mass * GRAVITY_MPS2;
        self.thrust_full_n = full_thrust_ref_n(pilot_thrust_max_g, weight_ref_n);
    }

    fn attitude_setpoint_quat(&self) -> [f32; 4] {
        self.q_sp_pos
    }

    fn set_rotor_hz(&mut self, f1_hz: [Option<f32>; LINES], on: bool) {
        self.notch_on = on;
        self.rate_log.on = on;
        self.rate_log.f1_hz = f1_hz.map(|f| usable_hz(f).unwrap_or(0.0));
        if on {
            self.notch.set_rotor_hz(f1_hz);
        }
    }

    fn set_gyro_rates(&mut self, gyro: Option<GyroRates>) {
        self.rates_p_in = gyro.map(|g| g.rates_rads);
    }

    fn rate_log(&self) -> RateLog {
        self.rate_log
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use crate::gnc::Valid;
    use std::vec::Vec;

    const PERIOD_US: u64 = 1_250;

    fn nav(t_us: u64) -> NavState {
        NavState {
            t_us,
            attitude_quat: [1.0, 0.0, 0.0, 0.0],
            rates_rads: [0.0; 3],
            velocity_mps: [0.0; 3],
            position_m: [0.0; 3],
            valid: Valid {
                tilt: true,
                rates: true,
                ..Valid::NONE
            },
            sigma: None,
        }
    }

    fn limited(roll: bool) -> Saturation {
        Saturation {
            roll,
            pitch: false,
            yaw: false,
            thrust_low: false,
            thrust_high: false,
        }
    }

    fn rates(roll_rads: f32) -> Setpoint {
        Setpoint::Rates {
            rates_rads: [roll_rads, 0.0, 0.0],
            thrust_n: crate::RIG_MASS_KG * GRAVITY_MPS2,
        }
    }

    #[test]
    fn integrator_holds_when_its_axis_is_limited() {
        let tuning = Tuning::DEFAULT;
        let imax = tuning.atc_rat_imax_nm[0];
        let mut pid = CascadedPid::new(&tuning, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
        let mut t = 0;
        let mut step = |pid: &mut CascadedPid, sp: f32, lim: bool| {
            pid.update(&nav(t), &rates(sp), &limited(lim)).unwrap();
            t += PERIOD_US;
            pid.axes[0].i_nm
        };
        let mut i = step(&mut pid, 1.0, false);
        assert_eq!(i, 0.0);
        for _ in 0..100 {
            let next = step(&mut pid, 1.0, false);
            assert!(next > i, "{next} <= {i}");
            i = next;
        }
        for _ in 0..100 {
            let next = step(&mut pid, 1.0, true);
            assert!(next.abs() <= i.abs(), "{next} grew from {i}");
            i = next;
        }
        assert!(i > 0.0);
        for _ in 0..10 {
            let next = step(&mut pid, -1.0, true);
            assert!(next < i, "{next} did not shrink from {i}");
            i = next;
        }
        for _ in 0..4000 {
            i = step(&mut pid, 1.0, false);
            assert!(i.abs() <= imax, "{i} > {imax}");
        }
        assert_eq!(i, imax);
        pid.reset();
        assert_eq!(pid.axes[0].i_nm, 0.0);
        assert_eq!(step(&mut pid, 1.0, false), 0.0);
        let waypoint = Setpoint::Waypoint {
            position_m: [0.0; 3],
            heading_rad: 0.0,
        };
        assert_eq!(
            pid.update(&nav(t), &waypoint, &limited(false)),
            Err(Refused)
        );
    }

    #[test]
    fn integrator_zero_below_ground_thrust() {
        let tuning = Tuning::DEFAULT;
        assert!(
            0.5_f32 / 0.7_f32 <= tuning.ground_thrust_g
                && tuning.ground_thrust_g < 1.0_f32 / 1.3_f32,
            "ground_thrust_g {} outside [0.5/0.7, 1/1.3)",
            tuning.ground_thrust_g
        );
        let threshold = tuning.ground_thrust_g * crate::RIG_MASS_KG * GRAVITY_MPS2;
        let below = threshold * 0.999;
        let above = threshold * 1.001;
        assert!(below < threshold && threshold < above);
        let setpoint = |thrust_n: f32| Setpoint::Rates {
            rates_rads: [1.0, -0.5, 0.25],
            thrust_n,
        };
        let mut pid = CascadedPid::new(&tuning, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
        let mut t = 0;
        let mut step = |pid: &mut CascadedPid, thrust_n: f32| {
            let out = pid
                .update(&nav(t), &setpoint(thrust_n), &limited(false))
                .unwrap();
            t += PERIOD_US;
            out.torque_nm
        };
        let p_part = [
            tuning.atc_rat_p_nm_per_rads[0] * 1.0,
            tuning.atc_rat_p_nm_per_rads[1] * -0.5,
            tuning.atc_rat_p_nm_per_rads[2] * 0.25,
        ];
        for _ in 0..1000 {
            let torque = step(&mut pid, below);
            assert_eq!(torque, p_part);
            for axis in &pid.axes {
                assert_eq!(axis.i_nm, 0.0);
            }
        }
        for _ in 0..100 {
            let before = [pid.axes[0].i_nm, pid.axes[1].i_nm, pid.axes[2].i_nm];
            step(&mut pid, above);
            assert!(pid.axes[0].i_nm > before[0], "roll I did not grow");
            assert!(pid.axes[1].i_nm < before[1], "pitch I did not grow");
            assert!(pid.axes[2].i_nm > before[2], "yaw I did not grow");
        }
        assert!(pid.axes.iter().all(|axis| axis.i_nm != 0.0));
        let torque = step(&mut pid, below);
        assert_eq!(torque, p_part);
        for axis in &pid.axes {
            assert_eq!(axis.i_nm, 0.0);
        }
    }


    fn alt_nav(t_us: u64, d: f32, v_d: f32) -> NavState {
        let mut n = nav(t_us);
        n.position_m = [0.0, 0.0, d];
        n.velocity_mps = [0.0, 0.0, v_d];
        n.valid.velocity_d = true;
        n.valid.position_d = true;
        n
    }

    fn alt(down_m: f32, v_ff: f32) -> Setpoint {
        Setpoint::Altitude {
            attitude_quat: [1.0, 0.0, 0.0, 0.0],
            heading_rate_rads: 0.0,
            down_m,
            velocity_d_mps: v_ff,
        }
    }

    fn flags(low: bool, high: bool) -> Saturation {
        Saturation {
            thrust_low: low,
            thrust_high: high,
            ..limited(false)
        }
    }

    fn run_alt(pid: &mut CascadedPid, v_ff: f32, v_d: f32, sat: Saturation, steps: u32) -> (f32, f32) {
        let mut thrust = 0.0;
        for k in 0..=steps {
            let t = u64::from(k) * PERIOD_US;
            thrust = pid
                .update(&alt_nav(t, 0.0, v_d), &alt(0.0, v_ff), &sat)
                .unwrap()
                .thrust_n;
        }
        (pid.vertical_integrator(), thrust)
    }

    #[test]
    fn altitude_thrust_is_the_weight_at_rest_and_follows_the_velocity_law() {
        let t = Tuning::DEFAULT;
        let hover = crate::RIG_MASS_KG * GRAVITY_MPS2;
        let mut pid = CascadedPid::new(&t, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
        let out = pid.update(&alt_nav(0, 3.0, 0.0), &alt(3.0, 0.0), &limited(false)).unwrap();
        assert_eq!(out.thrust_n, hover);
        assert_eq!(pid.vertical_integrator(), 0.0);
        let err = 0.2;
        let out = pid
            .update(&alt_nav(PERIOD_US, 3.0, 0.0), &alt(3.0 + err, 0.0), &limited(false))
            .unwrap();
        let v_sp = t.psc_posz_p_per_s * err;
        assert!(v_sp < t.pilot_speed_dn_mps);
        let want = crate::RIG_MASS_KG * (GRAVITY_MPS2 - t.psc_velz_p_per_s * v_sp);
        assert!((out.thrust_n - want).abs() <= 1e-4 * hover, "{} vs {want}", out.thrust_n);
        let mut pid = CascadedPid::new(&t, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
        pid.update(&alt_nav(0, 0.0, 0.0), &alt(0.0, 0.0), &limited(false)).unwrap();
        let out = pid.update(&alt_nav(PERIOD_US, 0.0, 0.0), &alt(100.0, 0.0), &limited(false)).unwrap();
        let want = crate::RIG_MASS_KG * (GRAVITY_MPS2 - t.psc_velz_p_per_s * t.pilot_speed_dn_mps);
        assert!((out.thrust_n - want).abs() <= 1e-3 * hover);
        let out = pid.update(&alt_nav(2 * PERIOD_US, 0.0, 0.0), &alt(-100.0, 0.0), &limited(false)).unwrap();
        let want = (crate::RIG_MASS_KG * (GRAVITY_MPS2 + t.psc_velz_p_per_s * t.pilot_speed_up_mps))
            .min(full_thrust_ref_n(t.pilot_thrust_max_g, crate::RIG_MASS_KG * GRAVITY_MPS2));
        assert!((out.thrust_n - want).abs() <= 1e-3 * hover);
    }

    #[test]
    fn the_tilt_factor_at_each_cosine_and_the_thrust_it_gives() {
        let t = Tuning::DEFAULT;
        let hover = crate::RIG_MASS_KG * GRAVITY_MPS2;
        let full = full_thrust_ref_n(t.pilot_thrust_max_g, crate::RIG_MASS_KG * GRAVITY_MPS2);
        let table = [(1.0, 1.0), (0.5, 2.0), (0.1, 10.0), (0.05, 5.0), (0.0, 0.0), (-0.1, 0.0)];
        for (cos, factor) in table {
            let (cos_min, gain) = (t.thr_tilt_cos_min_norm, t.thr_inverted_gain_ratio);
            assert!((tilt_factor(cos, cos_min, gain) - factor).abs() <= 1e-5, "cos {cos}: {}", tilt_factor(cos, cos_min, gain));
            let a = libm::acosf(cos);
            let mut n = alt_nav(0, 0.0, 0.0);
            n.attitude_quat = [libm::cosf(a / 2.0), libm::sinf(a / 2.0), 0.0, 0.0];
            let mut pid = CascadedPid::new(&t, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
            let out = pid.update(&n, &alt(0.0, 0.0), &limited(false)).unwrap();
            let want = (hover * factor).min(full);
            assert!((out.thrust_n - want).abs() <= 1e-3 * hover, "cos {cos}: {} vs {want}", out.thrust_n);
            assert!(out.thrust_n >= 0.0 && out.thrust_n <= full);
        }
    }

    #[test]
    fn anti_windup_freezes_the_integrator_for_each_flag_and_direction() {
        let t = Tuning::DEFAULT;
        let cases = [
            ("low flag, e_v >= 0", true, false, 1.0, 0.0, true, 1.0),
            ("low flag, e_v < 0", true, false, -1.0, 0.0, false, -1.0),
            ("high flag, e_v <= 0", false, true, -1.0, 0.0, true, -1.0),
            ("high flag, e_v > 0", false, true, 1.0, 0.0, false, 1.0),
        ];
        for (name, low, high, v_ff, v_d, frozen, sign) in cases {
            let mut pid = CascadedPid::new(&t, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
            let (i, _) = run_alt(&mut pid, v_ff, v_d, flags(low, high), 200);
            if frozen {
                assert_eq!(i, 0.0, "{name}");
                let mut off = CascadedPid::new(&t, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
                off.antiwindup_off = true;
                let (i, _) = run_alt(&mut off, v_ff, v_d, flags(low, high), 200);
                assert!(i * sign > 0.0, "{name}: control {i}");
            } else {
                assert!(i * sign > 0.0, "{name}: {i}");
            }
        }
        let full = full_thrust_ref_n(t.pilot_thrust_max_g, crate::RIG_MASS_KG * GRAVITY_MPS2);
        let mut pid = CascadedPid::new(&t, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
        let (i, thrust) = run_alt(&mut pid, t.pilot_speed_dn_mps, -t.pilot_speed_dn_mps, flags(false, false), 200);
        assert_eq!(thrust, 0.0);
        assert_eq!(i, 0.0, "own minimum clamp");
        let mut off = CascadedPid::new(&t, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
        off.antiwindup_off = true;
        assert!(run_alt(&mut off, t.pilot_speed_dn_mps, -t.pilot_speed_dn_mps, flags(false, false), 200).0 > 0.0);
        let mut pid = CascadedPid::new(&t, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
        let (i, thrust) = run_alt(&mut pid, 0.0, 3.0 * t.pilot_speed_dn_mps, flags(false, false), 200);
        assert_eq!(thrust, full);
        assert_eq!(i, 0.0, "own maximum clamp");
        let mut off = CascadedPid::new(&t, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
        off.antiwindup_off = true;
        assert!(run_alt(&mut off, 0.0, 3.0 * t.pilot_speed_dn_mps, flags(false, false), 200).0 < 0.0);
    }

    #[test]
    fn the_integrator_starts_at_0_at_each_entry_and_stays_within_its_limit() {
        let t = Tuning::DEFAULT;
        let mut pid = CascadedPid::new(&t, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
        let (i, thrust) = run_alt(&mut pid, 0.0, 0.5, flags(false, false), 400);
        assert!(i < 0.0 && thrust > 0.0);
        pid.update(&nav(10_000), &rates(0.0), &limited(false)).unwrap();
        let out = pid.update(&alt_nav(10_000 + PERIOD_US, 0.0, 0.5), &alt(0.0, 0.0), &flags(false, false)).unwrap();
        assert_eq!(pid.vertical_integrator(), 0.0);
        let want = crate::RIG_MASS_KG * (GRAVITY_MPS2 - t.psc_velz_p_per_s * -0.5);
        assert!((out.thrust_n - want).abs() <= 1e-4 * want, "{} vs {want}", out.thrust_n);
        run_alt(&mut pid, 0.0, 0.5, flags(false, false), 400);
        assert!(pid.vertical_integrator() < 0.0);
        pid.reset();
        assert_eq!(pid.vertical_integrator(), 0.0);
        let (_, _) = run_alt(&mut pid, 0.0, 0.5, flags(false, false), 0);
        assert_eq!(pid.vertical_integrator(), 0.0);
        pid.alt_i_down_mps2 = 10.0 * t.psc_velz_imax_mps2;
        pid.update(&alt_nav(20_000, 0.0, 0.0), &alt(0.0, 0.0), &flags(false, false)).unwrap();
        assert_eq!(pid.vertical_integrator(), t.psc_velz_imax_mps2);
        pid.alt_i_down_mps2 = -10.0 * t.psc_velz_imax_mps2;
        pid.update(&alt_nav(21_250, 0.0, 0.0), &alt(0.0, 0.0), &flags(false, false)).unwrap();
        assert_eq!(pid.vertical_integrator(), -t.psc_velz_imax_mps2);
    }

    #[test]
    fn the_ground_rule_in_altitude_uses_this_steps_clamped_thrust() {
        let t = Tuning::DEFAULT;
        let ground = t.ground_thrust_g * crate::RIG_MASS_KG * GRAVITY_MPS2;
        let tilted = |v_ff: f32| Setpoint::Altitude {
            attitude_quat: [libm::cosf(0.05), libm::sinf(0.05), 0.0, 0.0],
            heading_rate_rads: 0.0,
            down_m: 0.0,
            velocity_d_mps: v_ff,
        };
        let low = crate::RIG_MASS_KG * (GRAVITY_MPS2 - t.psc_velz_p_per_s * t.pilot_speed_dn_mps);
        assert!(low < ground);
        let mut pid = CascadedPid::new(&t, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
        for k in 0..200u64 {
            let out = pid.update(&alt_nav(k * PERIOD_US, 0.0, 0.0), &tilted(t.pilot_speed_dn_mps), &limited(false)).unwrap();
            assert!(out.thrust_n < ground);
            assert_eq!(pid.axes[0].i_nm, 0.0, "step {k}");
        }
        let mut pid = CascadedPid::new(&t, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
        for k in 0..200u64 {
            pid.update(&alt_nav(k * PERIOD_US, 0.0, 0.0), &tilted(0.0), &limited(false)).unwrap();
        }
        assert!(pid.axes[0].i_nm > 0.0);
    }

    const DRAG_N_PER_MS: f32 = 0.197;

    fn pnav(t_us: u64, p: [f32; 3], v: [f32; 3], yaw: f32) -> NavState {
        let mut n = nav(t_us);
        n.attitude_quat = [libm::cosf(yaw / 2.0), 0.0, 0.0, libm::sinf(yaw / 2.0)];
        n.position_m = p;
        n.velocity_mps = v;
        n.valid = Valid {
            tilt: true,
            heading: true,
            rates: true,
            velocity_ne: true,
            velocity_d: true,
            position_ne: true,
            position_d: true,
        };
        n
    }

    fn pos(target: [f32; 3], v_ff: [f32; 3], heading_rad: f32) -> Setpoint {
        Setpoint::Position {
            position_m: target,
            velocity_mps: v_ff,
            heading_rad,
            heading_rate_rads: 0.0,
            accel_d_mps2: 0.0,
            accel_ne_mps2: [0.0; 2],
        }
    }

    fn accel_ne(q: [f32; 4]) -> [f32; 2] {
        let [w, x, y, z] = q;
        let col = [2.0 * (x * z + w * y), 2.0 * (y * z - w * x), w * w - x * x - y * y + z * z];
        [-GRAVITY_MPS2 * col[0] / col[2], -GRAVITY_MPS2 * col[1] / col[2]]
    }

    fn tilt_of(q: [f32; 4]) -> f32 {
        let [w, x, y, z] = q;
        libm::acosf((w * w - x * x - y * y + z * z).min(1.0))
    }

    fn point_mass(
        pid: &mut CascadedPid,
        yaw: f32,
        p0: [f32; 2],
        seconds: f32,
        extra: impl Fn([f32; 2]) -> [f32; 2],
    ) -> [f32; 2] {
        let dt = PERIOD_US as f32 * 1e-6;
        let (mut p, mut v) = (p0, [0.0_f32; 2]);
        for k in 0..(seconds / dt) as u64 {
            let t = k * PERIOD_US;
            pid.update(
                &pnav(t, [p[0], p[1], 0.0], [v[0], v[1], 0.0], yaw),
                &pos([0.0; 3], [0.0; 3], yaw),
                &limited(false),
            )
            .unwrap();
            let a = accel_ne(pid.attitude_setpoint_quat());
            let e = extra(v);
            v = [v[0] + (a[0] + e[0]) * dt, v[1] + (a[1] + e[1]) * dt];
            p = [p[0] + v[0] * dt, p[1] + v[1] * dt];
        }
        p
    }

    const YAWS: [f32; 4] = [
        0.0,
        core::f32::consts::FRAC_PI_2,
        core::f32::consts::PI,
        3.0 * core::f32::consts::FRAC_PI_2,
    ];

    #[test]
    fn n5_the_tilt_gives_the_commanded_acceleration_at_every_heading() {
        let t = Tuning::DEFAULT;
        let cmds: [[f32; 2]; 4] = [[1.0, 0.0], [-1.0, 0.0], [0.0, 1.0], [0.0, -1.0]];
        for yaw in YAWS {
            for c in cmds {
                let mut pid = CascadedPid::new(&t, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
                pid.update(&pnav(0, [0.0; 3], [0.0; 3], yaw), &pos([0.0; 3], [c[0], c[1], 0.0], yaw), &limited(false)).unwrap();
                let a = accel_ne(pid.attitude_setpoint_quat());
                let want = [t.psc_velxy_p_per_s * c[0], t.psc_velxy_p_per_s * c[1]];
                near_f(a[0], want[0], 1e-3);
                near_f(a[1], want[1], 1e-3);
                let (s, co) = (libm::sinf(yaw), libm::cosf(yaw));
                let (fwd, right) = (co * c[0] + s * c[1], -s * c[0] + co * c[1]);
                let q = pid.attitude_setpoint_quat();
                let body = down_in_body_norm(q);
                if libm::fabsf(fwd) > 0.5 {
                    assert!(body[0] * fwd > 0.0, "yaw {yaw} cmd {c:?}: nose {body:?}");
                }
                if libm::fabsf(right) > 0.5 {
                    assert!(body[1] * right > 0.0, "yaw {yaw} cmd {c:?}: right side {body:?}");
                }
            }
        }
    }

    #[test]
    fn n5_a_point_mass_converges_from_2_m_at_every_heading_and_the_flipped_rotation_diverges() {
        let t = Tuning::DEFAULT;
        let norm = |p: [f32; 2]| libm::sqrtf(p[0] * p[0] + p[1] * p[1]);
        for (n, yaw) in YAWS.into_iter().enumerate() {
            let mut pid = CascadedPid::new(&t, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
            let end = point_mass(&mut pid, yaw, [1.2, 1.6], 40.0, |_| [0.0; 2]);
            std::println!("yaw {} deg: 2 m -> {:.5} m after 40 s", n * 90, norm(end));
            assert!(norm(end) < 0.01, "yaw {yaw}: {end:?}");
            let mut flipped = CascadedPid::new(&t, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
            flipped.rotation_flipped = true;
            let end = point_mass(&mut flipped, yaw, [1.2, 1.6], 10.0, |_| [0.0; 2]);
            std::println!("  control, rotation sign flipped: {:.3} m after 10 s", norm(end));
            if n % 2 == 1 {
                assert!(norm(end) > 2.0, "flipped at yaw {yaw} should diverge: {end:?}");
            } else {
                assert!(norm(end) < 2.0, "flipped at yaw {yaw} is the same rotation: {end:?}");
            }
        }
    }

    #[test]
    fn n5_p1_drag_and_steady_wind_the_offset_without_the_integrator_and_zero_with_it() {
        let t = Tuning::DEFAULT;
        let c = DRAG_N_PER_MS / crate::RIG_MASS_KG;
        let norm = |p: [f32; 2]| libm::sqrtf(p[0] * p[0] + p[1] * p[1]);
        for (n, yaw) in YAWS.into_iter().enumerate() {
            for wind in [[5.0_f32, 0.0], [0.0, 5.0]] {
                let drag = |v: [f32; 2]| [-c * (v[0] - wind[0]), -c * (v[1] - wind[1])];
                let a_w = c * norm(wind);
                let want = a_w / (t.psc_posxy_p_per_s * t.psc_velxy_p_per_s);
                let mut no_i = t;
                no_i.psc_velxy_i_per_s2 = 0.0;
                let mut pid = CascadedPid::new(&no_i, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
                let end = point_mass(&mut pid, yaw, [0.0; 2], 80.0, drag);
                std::println!("yaw {} wind {wind:?}: no integrator offset {:.4} m (a_w/(kp kv) = {want:.4}); ", n * 90, norm(end));
                near_f(norm(end), want, 0.02 * want);
                assert!(end[0] * wind[0] + end[1] * wind[1] > 0.0);
                let mut pid = CascadedPid::new(&t, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
                let end = point_mass(&mut pid, yaw, [0.0; 2], 200.0, drag);
                std::println!("  with the integrator: {:.5} m after 200 s", norm(end));
                assert!(norm(end) < 0.01, "{end:?}");
            }
        }
    }

    fn near_f(a: f32, b: f32, tol: f32) {
        assert!((a - b).abs() <= tol, "{a} vs {b} (tol {tol})");
    }

    #[test]
    fn n4_tilt_integrator_limit_and_anti_windup() {
        let t = Tuning::DEFAULT;
        let a_max = GRAVITY_MPS2 * libm::tanf(t.angle_max_rad);
        let run = |off: bool| {
            let mut pid = CascadedPid::new(&t, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
            pid.antiwindup_off = off;
            let mut worst_tilt: f32 = 0.0;
            let mut worst_i: f32 = 0.0;
            for k in 0..16_000u64 {
                pid.update(&pnav(k * PERIOD_US, [0.0; 3], [0.0; 3], 0.4), &pos([100.0, -60.0, 0.0], [0.0; 3], 0.4), &limited(false)).unwrap();
                worst_tilt = worst_tilt.max(tilt_of(pid.attitude_setpoint_quat()));
                let [i_n, i_e] = pid.horizontal_integrator();
                worst_i = worst_i.max(libm::sqrtf(i_n * i_n + i_e * i_e));
            }
            (worst_tilt, worst_i)
        };
        let (tilt, i) = run(false);
        std::println!("clipped for 20 s: peak tilt {:.4} deg (limit {:.4}), peak |I| {i:.4} (limit {a_max:.4})", tilt.to_degrees(), t.angle_max_rad.to_degrees());
        assert!(tilt <= t.angle_max_rad + 1e-5);
        assert_eq!(i, 0.0, "the integrator did not grow while clipped");
        let (tilt, i) = run(true);
        std::println!("control, anti-windup off: peak tilt {:.4} deg, peak |I| {i:.4}", tilt.to_degrees());
        assert!(tilt <= t.angle_max_rad + 1e-5);
        assert!(i > 0.5 * a_max && i <= a_max * (1.0 + 1e-5), "{i}");
        let mut pid = CascadedPid::new(&t, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
        pid.update(&pnav(0, [0.0; 3], [10.0, 0.0, 0.0], 0.0), &pos([0.0; 3], [0.0; 3], 0.0), &limited(false)).unwrap();
        pid.xy_i_mps2 = [4.0, 0.0];
        let mut last = 4.0;
        for k in 1..200u64 {
            pid.update(&pnav(k * PERIOD_US, [0.0; 3], [10.0, 0.0, 0.0], 0.0), &pos([0.0; 3], [0.0; 3], 0.0), &limited(false)).unwrap();
            let i = pid.horizontal_integrator()[0];
            assert!(i < last, "step {k}: {i} did not shrink from {last}");
            last = i;
        }
        let mut worst: f32 = 0.0;
        for yaw in YAWS {
            for (px, py) in [(50.0, 0.0), (0.0, -50.0), (-3.0, 4.0), (0.0, 0.0)] {
                for (vx, vy) in [(0.0, 0.0), (15.0, 0.0), (-8.0, 12.0)] {
                    let mut pid = CascadedPid::new(&t, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
                    for k in 0..3u64 {
                        pid.update(&pnav(k * PERIOD_US, [0.0; 3], [vx, vy, 0.0], yaw), &pos([px, py, 0.0], [3.0, -2.0, 0.0], yaw), &limited(false)).unwrap();
                        worst = worst.max(tilt_of(pid.attitude_setpoint_quat()));
                    }
                }
            }
        }
        assert!(worst <= t.angle_max_rad + 1e-5, "{worst}");
    }

    #[test]
    fn the_velocity_setpoint_is_limited_to_the_speed_in_force() {
        let t = Tuning::DEFAULT;
        for speed in [3.0_f32, 3.1, t.pilot_speed_xy_mps] {
            let mut pid = CascadedPid::new(&t, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
            pid.set_speed_limit_xy(speed);
            pid.update(&pnav(0, [0.0; 3], [0.0; 3], 0.0), &pos([100.0, 0.0, 0.0], [0.0; 3], 0.0), &limited(false)).unwrap();
            let a = accel_ne(pid.attitude_setpoint_quat());
            let want = (t.psc_velxy_p_per_s * speed).min(GRAVITY_MPS2 * libm::tanf(t.angle_max_rad));
            near_f(a[0], want, 1e-3);
        }
    }

    #[test]
    fn n2_the_entry_zeroes_the_horizontal_integrator_and_does_not_advance_it() {
        let t = Tuning::DEFAULT;
        for keep in [false, true] {
            let mut pid = CascadedPid::new(&t, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
            pid.entry_keeps_integrator = keep;
            for k in 0..4_000u64 {
                pid.update(&pnav(k * PERIOD_US, [0.0; 3], [0.0; 3], 0.0), &pos([0.0; 3], [0.5, 0.0, 0.0], 0.0), &limited(false)).unwrap();
            }
            let wound = pid.horizontal_integrator();
            assert!(wound[0] > 0.5, "{wound:?}");
            let others: [(&str, Setpoint); 2] = [
                ("Altitude", alt(0.0, 0.0)),
                ("Attitude", Setpoint::Attitude { attitude_quat: [1.0, 0.0, 0.0, 0.0], heading_rate_rads: 0.0, thrust_n: crate::RIG_MASS_KG * GRAVITY_MPS2 }),
            ];
            for (name, other) in others {
                let mut pid2 = pid;
                pid2.update(&pnav(10_000_000, [0.0; 3], [0.0; 3], 0.0), &other, &limited(false)).unwrap();
                pid2.update(&pnav(10_001_250, [0.0; 3], [0.0; 3], 0.0), &pos([0.0; 3], [1.0, 0.0, 0.0], 0.0), &limited(false)).unwrap();
                if keep {
                    assert_eq!(pid2.horizontal_integrator(), wound, "control, {name}: kept");
                } else {
                    assert_eq!(pid2.horizontal_integrator(), [0.0, 0.0], "{name}: entry");
                    pid2.update(&pnav(10_002_500, [0.0; 3], [0.0; 3], 0.0), &pos([0.0; 3], [1.0, 0.0, 0.0], 0.0), &limited(false)).unwrap();
                    assert!(pid2.horizontal_integrator()[0] > 0.0);
                }
            }
            if !keep {
                pid.reset();
                assert_eq!(pid.horizontal_integrator(), [0.0, 0.0]);
                pid.update(&pnav(0, [0.0; 3], [0.0; 3], 0.0), &pos([0.0; 3], [1.0, 0.0, 0.0], 0.0), &limited(false)).unwrap();
                assert_eq!(pid.horizontal_integrator(), [0.0, 0.0]);
            }
        }
    }

    #[test]
    fn n3_altitude_and_position_share_the_vertical_loop_bit_for_bit() {
        let t = Tuning::DEFAULT;
        let run = |clear: bool| {
            let mut stay = CascadedPid::new(&t, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
            let mut change = CascadedPid::new(&t, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
            change.position_clears_alt_active = clear;
            let mut same = true;
            for k in 0..3_000u64 {
                let n = pnav(k * PERIOD_US, [0.0, 0.0, -2.0], [0.0, 0.0, 0.5], 0.3);
                let a = stay.update(&n, &alt(-2.0, 0.1), &flags(false, false)).unwrap();
                let in_position = (k / 500) % 2 == 1;
                let b = if in_position {
                    change.update(&n, &pos([0.0, 0.0, -2.0], [0.0, 0.0, 0.1], 0.3), &flags(false, false)).unwrap()
                } else {
                    change.update(&n, &alt(-2.0, 0.1), &flags(false, false)).unwrap()
                };
                same &= a.thrust_n.to_bits() == b.thrust_n.to_bits()
                    && stay.vertical_integrator().to_bits() == change.vertical_integrator().to_bits();
            }
            assert!(stay.vertical_integrator() < 0.0);
            same
        };
        assert!(run(false), "the loops differ");
        assert!(!run(true), "control: clearing the flag must make them differ");
    }

    #[test]
    fn position_with_a_far_target_height_asks_the_same_thrust_as_altitude() {
        let t = Tuning::DEFAULT;
        let mut a = CascadedPid::new(&t, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
        let mut p = CascadedPid::new(&t, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
        let n = pnav(0, [0.0, 0.0, 0.0], [0.0; 3], 0.0);
        let ra = a.update(&n, &alt(1.0, 0.0), &limited(false)).unwrap();
        let rp = p.update(&n, &pos([0.0, 0.0, 1.0], [0.0; 3], 0.0), &limited(false)).unwrap();
        assert_eq!(ra.thrust_n.to_bits(), rp.thrust_n.to_bits());
    }

    fn noisy_rates(k: u32, seed: &mut u32) -> [f32; 3] {
        let mut noise = || {
            *seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (*seed >> 8) as f32 / (1u32 << 24) as f32 - 0.5
        };
        let t = k as f32 / 800.0;
        let tone = 0.4 * libm::sinf(core::f32::consts::TAU * 120.0 * t);
        if k % 97 == 0 {
            return [-0.0, 0.0, -0.0];
        }
        [0.3 * libm::sinf(2.0 * t) + tone + 0.05 * noise(), 0.2 * noise() + tone, 0.1 * noise()]
    }

    fn run_noisy(pid: &mut CascadedPid, steps: u32, each: impl Fn(&mut CascadedPid)) -> Vec<([f32; 3], [f32; 3])> {
        let mut seed = 7;
        let mut out = Vec::new();
        for k in 0..steps {
            each(pid);
            let mut n = nav(u64::from(k) * PERIOD_US);
            n.rates_rads = noisy_rates(k, &mut seed);
            let sp = rates(0.5 * libm::sinf(k as f32 * 0.01));
            let torque = pid.update(&n, &sp, &limited(false)).unwrap().torque_nm;
            out.push((torque, pid.rate_log().rate_rads));
        }
        out
    }

    #[test]
    fn a_notch_with_no_weight_leaves_the_torques_bit_identical() {
        let t = Tuning::DEFAULT;
        let base = run_noisy(&mut CascadedPid::new(&t, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n), 3000, |_| {});
        let same = |f1: [Option<f32>; LINES], on: bool| {
            let got = run_noisy(&mut CascadedPid::new(&t, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n), 3000, |p| p.set_rotor_hz(f1, on));
            got.iter().zip(base.iter()).all(|(a, b)| {
                a.0.iter().zip(b.0.iter()).all(|(x, y)| x.to_bits() == y.to_bits())
                    && a.1.iter().zip(b.1.iter()).all(|(x, y)| x.to_bits() == y.to_bits())
            })
        };
        assert!(same([Some(100.0), Some(110.0), Some(120.0), Some(130.0)], false), "switch off");
        assert!(same([None; LINES], true), "all eRPM missing");
        assert!(same([Some(16.6); LINES], true), "every h f1 below 50 Hz");
        assert!(same([Some(0.0); LINES], true), "eRPM 0");
        assert!(same([Some(f32::NAN), Some(-3.0), None, Some(0.0)], true), "unusable values");
        assert!(!same([Some(100.0), Some(110.0), Some(120.0), Some(130.0)], true), "control: a live notch must differ");
        assert!(!same([Some(100.0), None, None, None], true), "control: one live line must differ");
    }

    #[test]
    fn rate_log_reports_the_frequencies_the_switch_and_the_loop() {
        let t = Tuning::DEFAULT;
        let mut pid = CascadedPid::new(&t, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
        pid.set_rotor_hz([Some(100.0), None, Some(f32::NAN), Some(0.0)], true);
        let mut n = nav(0);
        n.rates_rads = [0.25, -0.5, 1.0];
        pid.update(&n, &rates(2.0), &limited(false)).unwrap();
        let log = pid.rate_log();
        assert_eq!(log.f1_hz, [100.0, 0.0, 0.0, 0.0]);
        assert!(log.on);
        assert_eq!(log.target_rads, [2.0, 0.0, 0.0]);
        assert_eq!(log.rate_rads, [0.25, -0.5, 1.0]);
        let torque = pid.update(&nav(PERIOD_US), &rates(2.0), &limited(false)).unwrap().torque_nm;
        let log = pid.rate_log();
        for axis in 0..3 {
            assert_eq!((log.p_nm[axis] + log.i_nm[axis]) + log.d_nm[axis], torque[axis]);
        }
        pid.reset();
        let log = pid.rate_log();
        assert_eq!((log.f1_hz, log.on), ([100.0, 0.0, 0.0, 0.0], true), "reset keeps the frequencies and the switch");
        assert_eq!((log.target_rads, log.p_nm, log.i_nm, log.d_nm, log.rate_rads), ([0.0; 3], [0.0; 3], [0.0; 3], [0.0; 3], [0.0; 3]));
    }

    #[test]
    fn the_d_term_acts_on_the_filtered_measurement_not_on_the_error() {
        let tuning = Tuning::DEFAULT;
        assert!(tuning.atc_rat_d_nm_per_rads2[0] > 0.0);
        let mut pid = CascadedPid::new(&tuning, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
        pid.update(&nav(0), &rates(0.0), &limited(false)).unwrap();
        pid.update(&nav(PERIOD_US), &rates(5.0), &limited(false)).unwrap();
        assert_eq!(pid.rate_log().d_nm, [0.0; 3], "a setpoint step");
        let mut moving = nav(2 * PERIOD_US);
        moving.rates_rads = [1.0, 0.0, 0.0];
        pid.update(&moving, &rates(5.0), &limited(false)).unwrap();
        let dt = PERIOD_US as f32 * 1e-6;
        let m = pt1_any(0.0, 1.0, dt, tuning.atc_rat_fltd_hz);
        assert_eq!(pid.rate_log().d_nm[0], -tuning.atc_rat_d_nm_per_rads2[0] * m / dt);
    }

    #[test]
    fn limit_length_scales_a_longer_vector_to_the_limit_and_says_so() {
        assert_eq!(limit_length([3.0, 4.0], 5.0), ([3.0, 4.0], false));
        assert_eq!(limit_length([0.3, 0.4], 5.0), ([0.3, 0.4], false));
        let (v, clipped) = limit_length([6.0, 8.0], 5.0);
        assert!(clipped);
        assert!((v[0] - 3.0).abs() <= 1e-6 && (v[1] - 4.0).abs() <= 1e-6, "{v:?}");
    }

    #[test]
    fn the_attitude_error_gives_rates_by_the_angle_gains_plus_the_heading_rate_along_down() {
        let t = Tuning::DEFAULT;
        let pid = CascadedPid::new(&t, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
        let (s, c) = (libm::sinf(0.05), libm::cosf(0.05));
        let level = [1.0, 0.0, 0.0, 0.0];
        let near = |got: [f32; 3], want: [f32; 3]| got.iter().zip(want).all(|(g, w)| (g - w).abs() <= 1e-6);
        for sign in [1.0_f32, -1.0] {
            let q = |w: f32, x: f32, y: f32, z: f32| [sign * w, sign * x, sign * y, sign * z];
            assert!(near(pid.attitude_to_rates(level, q(c, s, 0.0, 0.0), 0.0), [t.atc_ang_rp_p_per_s * 2.0 * s, 0.0, 0.0]));
            assert!(near(pid.attitude_to_rates(level, q(c, 0.0, s, 0.0), 0.0), [0.0, t.atc_ang_rp_p_per_s * 2.0 * s, 0.0]));
            assert!(near(pid.attitude_to_rates(level, q(c, 0.0, 0.0, s), 0.0), [0.0, 0.0, t.atc_ang_yaw_p_per_s * 2.0 * s]));
            assert!(near(pid.attitude_to_rates(level, q(1.0, 0.0, 0.0, 0.0), 0.3), [0.0, 0.0, 0.3]));
        }
    }

    #[test]
    fn the_attitude_setpoint_is_the_latest_position_updates_and_zero_after_any_other_update() {
        let mut pid = CascadedPid::new(&Tuning::DEFAULT, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
        let position = |t: u64| (pnav(t, [0.0; 3], [0.0; 3], 0.0), pos([5.0, 0.0, 0.0], [0.0; 3], 0.0));
        let (n, sp) = position(0);
        pid.update(&n, &sp, &limited(false)).unwrap();
        assert_ne!(pid.attitude_setpoint_quat(), [0.0; 4]);
        pid.update(&nav(PERIOD_US), &rates(0.0), &limited(false)).unwrap();
        assert_eq!(pid.attitude_setpoint_quat(), [0.0; 4]);
        let (n, sp) = position(2 * PERIOD_US);
        pid.update(&n, &sp, &limited(false)).unwrap();
        assert_ne!(pid.attitude_setpoint_quat(), [0.0; 4]);
        pid.reset();
        assert_eq!(pid.attitude_setpoint_quat(), [0.0; 4]);
    }

    fn p_path_inputs(k: u64) -> ([f32; 3], [f32; 3], f32) {
        let t_s = k as f32 * PERIOD_US as f32 * 1e-6;
        let nav_rads = [
            0.3 * libm::sinf(2.0 * core::f32::consts::PI * 7.0 * t_s) + 0.02 * libm::sinf(2.0 * core::f32::consts::PI * 240.0 * t_s),
            -0.2 * libm::cosf(2.0 * core::f32::consts::PI * 3.0 * t_s),
            0.1 * libm::sinf(2.0 * core::f32::consts::PI * 11.0 * t_s),
        ];
        let raw_rads = [nav_rads[0] + 0.05 * libm::sinf(2.0 * core::f32::consts::PI * 310.0 * t_s), nav_rads[1] - 0.01, nav_rads[2] + 0.03];
        (nav_rads, raw_rads, 0.5 * libm::sinf(2.0 * core::f32::consts::PI * 1.5 * t_s))
    }

    fn p_path_run(hz: f32, feed: impl Fn(u64) -> Option<Option<[f32; 3]>>) -> Vec<([u32; 3], [[u32; 3]; 4])> {
        let t = Tuning { rate_p_lpf_hz: hz, ..Tuning::DEFAULT };
        let mut pid = CascadedPid::new(&t, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
        let mut out = Vec::new();
        for k in 0..2000u64 {
            if k == 1200 {
                pid.reset();
            }
            let (nav_rads, _, sp) = p_path_inputs(k);
            pid.set_rotor_hz([Some(120.0); LINES], true);
            if let Some(v) = feed(k) {
                pid.set_gyro_rates(v.map(|r| GyroRates { rates_rads: r }));
            }
            let n = NavState { rates_rads: nav_rads, ..nav(k * PERIOD_US) };
            let tt = pid.update(&n, &rates(sp), &limited(false)).unwrap();
            let r = pid.rate_log();
            let bits = |v: [f32; 3]| v.map(f32::to_bits);
            out.push((bits(tt.torque_nm), [bits(r.p_nm), bits(r.i_nm), bits(r.d_nm), bits(r.rate_rads)]));
        }
        out
    }

    #[test]
    fn at_rate_p_lpf_0_or_without_p_rates_the_torque_is_bit_identical_to_the_nav_rate_path() {
        let base = p_path_run(0.0, |_| None);
        let raw = |k| Some(Some(p_path_inputs(k).1));
        assert_eq!(p_path_run(0.0, raw), base, "RATE_P_LPF_HZ 0 must ignore the P-path rates");
        assert_eq!(p_path_run(150.0, |_| Some(None)), base, "no P-path rates must keep the nav rate path at 150 Hz");
        assert_eq!(p_path_run(150.0, |_| None), base);
        let used = p_path_run(150.0, raw);
        let differ = used.iter().zip(&base).filter(|(a, b)| a.0 != b.0).count();
        assert!(differ > 1900, "negative control: at 150 Hz with P-path rates the torque must differ from the nav rate path, {differ} of 2000 steps did");
        assert!(used.iter().zip(&base).all(|(a, b)| a.1[2] == b.1[2] && a.1[3] == b.1[3]), "D and the logged rate keep the notched nav rates");
    }

    #[test]
    fn at_rate_p_lpf_150_p_and_i_follow_a_150_hz_pt1_of_the_p_rates_and_d_keeps_the_nav_rates() {
        let t = Tuning { rate_p_lpf_hz: 150.0, ..Tuning::DEFAULT };
        let mut pid = CascadedPid::new(&t, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
        let input = [1.0_f32, -0.5, 0.25];
        let mut p_nm = Vec::new();
        let mut i_last = [0.0_f32; 3];
        let mut d_last = [1.0_f32; 3];
        for k in 0..60u64 {
            pid.set_gyro_rates(Some(GyroRates { rates_rads: if k < 10 { [0.0; 3] } else { input } }));
            pid.update(&nav(k * PERIOD_US), &rates(0.0), &limited(false)).unwrap();
            let r = pid.rate_log();
            p_nm.push(r.p_nm);
            (i_last, d_last) = (r.i_nm, r.d_nm);
        }
        assert_eq!(d_last, [0.0; 3], "D must see the nav rates, which are zero");
        let dt_s = PERIOD_US as f64 * 1e-6;
        let model = |hz: Option<f64>| -> (Vec<[f64; 3]>, [f64; 3]) {
            let a = hz.map_or(1.0, |hz| dt_s / (dt_s + 1.0 / (2.0 * core::f64::consts::PI * hz)));
            let (mut y, mut ys, mut i) = ([0.0_f64; 3], Vec::new(), [0.0_f64; 3]);
            for k in 0..60u64 {
                let x = if k < 10 { [0.0; 3] } else { input.map(f64::from) };
                for ax in 0..3 {
                    y[ax] += a * (x[ax] - y[ax]);
                    if k > 0 {
                        i[ax] -= f64::from(t.atc_rat_i_nm_per_rad[ax]) * y[ax] * dt_s;
                    }
                }
                ys.push(core::array::from_fn(|ax| -f64::from(t.atc_rat_p_nm_per_rads[ax]) * y[ax]));
            }
            (ys, i)
        };
        let worst = |want: &[[f64; 3]]| p_nm.iter().zip(want).flat_map(|(g, w)| (0..3).map(move |ax| (f64::from(g[ax]) - w[ax]).abs())).fold(0.0, f64::max);
        let (want, want_i) = model(Some(150.0));
        let err_150 = worst(&want);
        assert!(err_150 < 1e-6, "P against the 150 Hz PT1: {err_150}");
        let first = p_nm[10][0] / (-t.atc_rat_p_nm_per_rads[0]);
        assert!((first - 0.5409).abs() < 1e-3, "one 1.25 ms step of a 150 Hz PT1 reaches 0.541 of a step: {first}");
        for ax in 0..3 {
            assert!((f64::from(i_last[ax]) - want_i[ax]).abs() < 1e-6, "axis {ax}: I {} against {}", i_last[ax], want_i[ax]);
            assert!(i_last[ax] != 0.0, "axis {ax}: I must integrate the P-path error");
        }
        let err_100 = worst(&model(Some(100.0)).0);
        let err_raw = worst(&model(None).0);
        assert!(err_100 > 1e-2 && err_raw > 1e-2, "negative controls: the comparison must reject a 100 Hz PT1 ({err_100}) and no filter ({err_raw})");
    }

    #[test]
    fn p_rates_are_used_once_so_a_step_without_them_falls_back_to_the_nav_rates_and_restarts_the_filter() {
        let t = Tuning { rate_p_lpf_hz: 150.0, ..Tuning::DEFAULT };
        let kp = t.atc_rat_p_nm_per_rads[0];
        let mut pid = CascadedPid::new(&t, 800.0, crate::hover_ref::Settings::DEFAULT.ref_n);
        let n = |k: u64| NavState { rates_rads: [0.2, 0.0, 0.0], ..nav(k * PERIOD_US) };
        pid.set_gyro_rates(Some(GyroRates { rates_rads: [0.0; 3] }));
        pid.update(&n(0), &rates(0.0), &limited(false)).unwrap();
        assert_eq!(pid.rate_log().p_nm[0], 0.0);
        pid.update(&n(1), &rates(0.0), &limited(false)).unwrap();
        assert_eq!(pid.rate_log().p_nm[0], -kp * 0.2, "no new P-path rates: P uses the nav rate");
        pid.set_gyro_rates(Some(GyroRates { rates_rads: [1.0, 0.0, 0.0] }));
        pid.update(&n(2), &rates(0.0), &limited(false)).unwrap();
        assert_eq!(pid.rate_log().p_nm[0], -kp, "the filter restarts from the next P-path rate");
        pid.reset();
        pid.set_gyro_rates(Some(GyroRates { rates_rads: [0.5, 0.0, 0.0] }));
        pid.update(&n(3), &rates(0.0), &limited(false)).unwrap();
        assert_eq!(pid.rate_log().p_nm[0], -kp * 0.5, "after a reset the filter starts at its input");
        pid.set_gyro_rates(Some(GyroRates { rates_rads: [1.5, 0.0, 0.0] }));
        pid.update(&n(4), &rates(0.0), &limited(false)).unwrap();
        let held = pid.rate_log().p_nm[0] / -kp;
        assert!(held > 0.5 && held < 1.5, "negative control: a held filter moves part way, {held}");
    }
}
