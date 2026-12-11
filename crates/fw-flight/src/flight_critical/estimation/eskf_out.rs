#![allow(clippy::indexing_slicing, clippy::needless_range_loop, reason = "fixed-size filter arrays indexed by constants and bounded loops")]

use crate::eskf::{Biases, Eskf, EskfN, NominalState, Reset, Snapshot};
#[cfg(test)]
use crate::eskf::EskfZ;
use crate::eskf_n0::{self as n0, Nominal, rotation_norm};
use crate::gnc::{Estimator, GeoPoint, GyroRates, NavState, Sensors};
use crate::mahony::DT_MAX_US;
use crate::quat::{conj_quat, mul_quat, normalise_quat, pt1_any};
use crate::tuning::Tuning;
use libm::sqrtf;

#[cfg(test)]
extern crate std;

pub const OUT: usize = (Tuning::DEFAULT.nav_buffer_us / Tuning::DEFAULT.nav_predict_us + 1) as usize;
pub const DT_CORR_MIN_S: f32 = 1e-4;
pub const DT_CORR_MAX_S: f32 = 0.03;
pub const TAU_MAX_S: f32 = 10.0;
const _: () = assert!(DT_CORR_MIN_S < DT_CORR_MAX_S && DT_CORR_MAX_S < TAU_MAX_S);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OutError {
    RingTooSmall,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct OutEntry {
    t_us: u64,
    q: [f32; 4],
    v: [f32; 3],
    p: [f32; 3],
}

#[derive(Clone, Copy, Debug)]
struct OutRing {
    buf: [OutEntry; OUT],
    head: usize,
    len: usize,
}

impl OutRing {
    fn new() -> Self {
        OutRing { buf: [OutEntry::default(); OUT], head: 0, len: 0 }
    }
    fn clear(&mut self) {
        self.head = 0;
        self.len = 0;
    }
    fn front(&self) -> Option<OutEntry> {
        (self.len > 0).then(|| self.buf[self.head])
    }
    fn pop(&mut self) -> Option<OutEntry> {
        let e = self.front()?;
        self.head = (self.head + 1) % OUT;
        self.len -= 1;
        Some(e)
    }
    fn push(&mut self, e: OutEntry) -> bool {
        let full = self.len == OUT;
        if full {
            self.pop();
        }
        self.buf[(self.head + self.len) % OUT] = e;
        self.len += 1;
        full
    }
    fn for_each(&mut self, mut f: impl FnMut(&mut OutEntry)) {
        for i in 0..self.len {
            f(&mut self.buf[(self.head + i) % OUT]);
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Tracking {
    pub att_rad: f32,
    pub vel_mps: f32,
    pub pos_m: f32,
    pub t_d_s: f32,
}

#[derive(Clone, Copy, Debug)]
struct Gains {
    tau_vel_s: f32,
    tau_pos_s: f32,
    att_gain: f32,
    int_gain: f32,
    gyro_lpf_hz: f32,
    predict_us: u64,
}

#[derive(Clone, Copy, Debug, Default)]
struct Moved {
    heading: bool,
    ne: bool,
    d: bool,
}

#[derive(Clone, Debug)]
struct Predictor {
    nom: Nominal,
    t_us: u64,
    live: bool,
    buf: OutRing,
    rate_corr: [f32; 3],
    iv: [f32; 3],
    ip: [f32; 3],
    since_push_us: u64,
    t_corr_prev: Option<u64>,
    corr_us: u64,
    rates_lpf: [f32; 3],
    rates_prev_us: Option<u64>,
    gyro: Option<GyroRates>,
    skipped: u32,
    pushed: u32,
    corrected: u32,
    reset_older: u32,
    ring_dropped: u32,
    track: Tracking,
    g: Gains,
}

#[cfg(test)]
std::thread_local! {
    static MATCH_HORIZON: core::cell::Cell<bool> = const { core::cell::Cell::new(false) };
    static FLIP_ATT: core::cell::Cell<bool> = const { core::cell::Cell::new(false) };
    static SLEW_BODY: core::cell::Cell<bool> = const { core::cell::Cell::new(false) };
    static RESET_SKIP_RING: core::cell::Cell<bool> = const { core::cell::Cell::new(false) };
    static NO_BIAS_COPY: core::cell::Cell<bool> = const { core::cell::Cell::new(false) };
    static RAW_RATES: core::cell::Cell<bool> = const { core::cell::Cell::new(false) };
    static RESET_NO_DV_TERM: core::cell::Cell<bool> = const { core::cell::Cell::new(false) };
    static RESET_BODY_SIDE: core::cell::Cell<bool> = const { core::cell::Cell::new(false) };
}

fn limit(x: f32, lo: f32, hi: f32) -> f32 {
    if x < lo {
        lo
    } else if x > hi {
        hi
    } else {
        x
    }
}

fn now_minus(t: u64, t0: u64) -> f32 {
    t.saturating_sub(t0) as f32 * 1e-6
}

fn norm3(a: &[f32; 3]) -> f32 {
    sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])
}

impl Predictor {
    fn new(t: &Tuning) -> Self {
        Predictor {
            nom: Nominal { q_quat: [1.0, 0.0, 0.0, 0.0], v_mps: [0.0; 3], p_m: [0.0; 3], bg_rads: [0.0; 3], ba_mps2: [0.0; 3], dvel_mps: [0.0; 3], dt_sum_s: 0.0 },
            t_us: 0,
            live: false,
            buf: OutRing::new(),
            rate_corr: [0.0; 3],
            iv: [0.0; 3],
            ip: [0.0; 3],
            since_push_us: 0,
            t_corr_prev: None,
            corr_us: 0,
            rates_lpf: [0.0; 3],
            rates_prev_us: None,
            gyro: None,
            skipped: 0,
            pushed: 0,
            corrected: 0,
            reset_older: 0,
            ring_dropped: 0,
            track: Tracking::default(),
            g: Gains {
                tau_vel_s: t.nav_out_tau_vel_s,
                tau_pos_s: t.nav_out_tau_pos_s,
                att_gain: t.nav_out_att_gain_frac,
                int_gain: t.nav_out_int_gain_ratio,
                gyro_lpf_hz: t.ins_gyro_lpf_hz,
                predict_us: t.nav_predict_us,
            },
        }
    }

    fn copy_from(&mut self, core: &Eskf, now: u64) {
        let NominalState { q_quat: q, v_mps: v, p_m: p } = core.nominal();
        let Biases { bg_rads: bg, ba_mps2: ba } = core.biases();
        self.nom = Nominal { q_quat: q, v_mps: v, p_m: p, bg_rads: bg, ba_mps2: ba, dvel_mps: [0.0; 3], dt_sum_s: 0.0 };
        self.buf.clear();
        self.rate_corr = [0.0; 3];
        self.iv = [0.0; 3];
        self.ip = [0.0; 3];
        self.t_us = now;
        self.since_push_us = 0;
        self.t_corr_prev = None;
        self.corr_us = now;
        self.track = Tracking::default();
        self.live = true;
    }

    fn take(&mut self, t_e: u64) -> Option<OutEntry> {
        while let Some(f) = self.buf.front() {
            if f.t_us > t_e {
                break;
            }
            self.buf.pop();
            if f.t_us == t_e {
                return Some(f);
            }
            self.skipped = self.skipped.wrapping_add(1);
        }
        None
    }

    fn drop_passed(&mut self, horizon_us: Option<u64>) {
        let Some(h) = horizon_us else {
            return;
        };
        while let Some(f) = self.buf.front() {
            if f.t_us > h {
                break;
            }
            self.buf.pop();
            self.skipped = self.skipped.wrapping_add(1);
        }
    }

    fn correct(&mut self, core: &Eskf, now: u64, dt: f32) {
        let snap = core.snapshot();
        #[cfg(test)]
        let snap = if MATCH_HORIZON.get() {
            core.horizon_us().map(|t| {
                let NominalState { q_quat: q, v_mps: v, p_m: p } = core.nominal();
                Snapshot { t_us: t, q_quat: q, v_mps: v, p_m: p }
            })
        } else {
            snap
        };
        let Some(Snapshot { t_us: t_e, q_quat: q_h, v_mps: v_h, p_m: p_h }) = snap else {
            self.drop_passed(core.horizon_us());
            return;
        };
        let Some(e) = self.take(t_e) else {
            return;
        };
        let mut dq = normalise_quat(mul_quat(q_h, conj_quat(e.q)));
        if dq[0] < 0.0 {
            dq = dq.map(|x| -x);
        }
        #[allow(unused_mut, reason = "mutated only under cfg(test)")]
        let mut e_th = [2.0 * dq[1], 2.0 * dq[2], 2.0 * dq[3]];
        #[cfg(test)]
        if FLIP_ATT.get() {
            e_th = e_th.map(|x| -x);
        }
        let mut t_d = now.saturating_sub(t_e) as f32 * 1e-6;
        if t_d < dt {
            t_d = dt;
        }
        if t_d < DT_CORR_MIN_S {
            t_d = DT_CORR_MIN_S;
        }
        let k = self.g.att_gain / t_d;
        self.rate_corr = [e_th[0] * k, e_th[1] * k, e_th[2] * k];
        let dt_c = match self.t_corr_prev {
            Some(prev) => limit(t_e.saturating_sub(prev) as f32 * 1e-6, DT_CORR_MIN_S, DT_CORR_MAX_S),
            None => self.g.predict_us as f32 * 1e-6,
        };
        self.t_corr_prev = Some(t_e);
        let g_v = dt_c / limit(self.g.tau_vel_s, dt_c, TAU_MAX_S);
        let g_p = dt_c / limit(self.g.tau_pos_s, dt_c, TAU_MAX_S);
        let e_v: [f32; 3] = core::array::from_fn(|i| v_h[i] - e.v[i]);
        let e_p: [f32; 3] = core::array::from_fn(|i| p_h[i] - e.p[i]);
        let mut dv = [0.0f32; 3];
        let mut dp = [0.0f32; 3];
        for i in 0..3 {
            self.iv[i] += e_v[i];
            self.ip[i] += e_p[i];
            dv[i] = e_v[i] * g_v + self.iv[i] * g_v * g_v * self.g.int_gain;
            dp[i] = e_p[i] * g_p + self.ip[i] * g_p * g_p * self.g.int_gain;
        }
        self.buf.for_each(|x| {
            for i in 0..3 {
                x.v[i] += dv[i];
                x.p[i] += dp[i];
            }
        });
        for i in 0..3 {
            self.nom.v_mps[i] += dv[i];
            self.nom.p_m[i] += dp[i];
        }
        self.track = Tracking { att_rad: norm3(&e_th), vel_mps: norm3(&e_v), pos_m: norm3(&e_p), t_d_s: t_d };
        self.corr_us = now;
        self.corrected = self.corrected.wrapping_add(1);
    }

    fn apply_reset(&mut self, r: Option<Reset>, t_r: u64) -> Moved {
        let Some(r) = r else {
            return Moved::default();
        };
        let rot = |q: [f32; 4]| {
            #[cfg(test)]
            if RESET_BODY_SIDE.get() {
                return normalise_quat(mul_quat(q, r.dq_quat));
            }
            normalise_quat(mul_quat(r.dq_quat, q))
        };
        #[cfg(test)]
        let dv_term = if RESET_NO_DV_TERM.get() { 0.0 } else { 1.0 };
        #[cfg(not(test))]
        let dv_term = 1.0f32;
        let ahead = |t: u64| now_minus(t, t_r) * dv_term;
        self.nom.q_quat = rot(self.nom.q_quat);
        let dt_now = ahead(self.t_us);
        for i in 0..3 {
            self.nom.v_mps[i] += r.dv_mps[i];
            self.nom.p_m[i] += r.dp_m[i] + r.dv_mps[i] * dt_now;
        }
        #[cfg(test)]
        let skip_ring = RESET_SKIP_RING.get();
        #[cfg(not(test))]
        let skip_ring = false;
        if !skip_ring {
            let mut older = 0u32;
            self.buf.for_each(|x| {
                x.q = rot(x.q);
                let dt = if x.t_us >= t_r {
                    ahead(x.t_us)
                } else {
                    older += 1;
                    0.0
                };
                for i in 0..3 {
                    x.v[i] += r.dv_mps[i];
                    x.p[i] += r.dp_m[i] + r.dv_mps[i] * dt;
                }
            });
            self.reset_older = self.reset_older.wrapping_add(older);
        }
        let m = rotation_norm(&r.dq_quat);
        let c = self.rate_corr;
        self.rate_corr = core::array::from_fn(|i| m[i][0] * c[0] + m[i][1] * c[1] + m[i][2] * c[2]);
        Moved {
            heading: r.dq_quat[3] != 0.0,
            ne: r.dv_mps[0] != 0.0 || r.dv_mps[1] != 0.0 || r.dp_m[0] != 0.0 || r.dp_m[1] != 0.0,
            d: r.dv_mps[2] != 0.0 || r.dp_m[2] != 0.0,
        }
    }

    fn propagate(&mut self, core: &Eskf, s: &Sensors, dt_us: u64) {
        let now = s.imu1.t_us;
        let dt = dt_us as f32 * 1e-6;
        let Biases { bg_rads: bg, ba_mps2: ba } = core.biases();
        #[cfg(test)]
        let keep = NO_BIAS_COPY.get();
        #[cfg(not(test))]
        let keep = false;
        if !keep {
            self.nom.bg_rads = bg;
            self.nom.ba_mps2 = ba;
        }
        let r = &s.imu1.reading;
        n0::nominal_step(&mut self.nom, &r.gyro_rads, &r.accel_mps2, dt);
        self.nom.dvel_mps = [0.0; 3];
        self.nom.dt_sum_s = 0.0;
        if now_minus(now, self.corr_us) > DT_CORR_MAX_S {
            self.rate_corr = [0.0; 3];
        }
        let c = self.rate_corr;
        let slew = [1.0, 0.5 * c[0] * dt, 0.5 * c[1] * dt, 0.5 * c[2] * dt];
        #[cfg(test)]
        let body = SLEW_BODY.get();
        #[cfg(not(test))]
        let body = false;
        self.nom.q_quat = if body { normalise_quat(mul_quat(self.nom.q_quat, slew)) } else { normalise_quat(mul_quat(slew, self.nom.q_quat)) };
        self.t_us = now;
        self.since_push_us += dt_us;
        if self.since_push_us >= self.g.predict_us {
            if self.buf.push(OutEntry { t_us: now, q: self.nom.q_quat, v: self.nom.v_mps, p: self.nom.p_m }) {
                self.ring_dropped = self.ring_dropped.wrapping_add(1);
            }
            self.pushed = self.pushed.wrapping_add(1);
            self.since_push_us = 0;
        }
    }
}

#[derive(Debug)]
pub struct EskfSteer<'a> {
    core: &'a mut Eskf,
    out: Predictor,
}

impl<'a> EskfSteer<'a> {
    pub fn new(core: &'a mut Eskf, tuning: &Tuning) -> Result<Self, OutError> {
        if tuning.nav_predict_us == 0 || tuning.nav_buffer_us / tuning.nav_predict_us + 1 > OUT as u64 {
            return Err(OutError::RingTooSmall);
        }
        Ok(EskfSteer { core, out: Predictor::new(tuning) })
    }

    pub fn core(&self) -> &Eskf {
        self.core
    }

    pub fn tracking(&self) -> Tracking {
        self.out.track
    }

    pub fn skipped(&self) -> u32 {
        self.out.skipped
    }

    pub fn pushed(&self) -> u32 {
        self.out.pushed
    }

    pub fn reset_older(&self) -> u32 {
        self.out.reset_older
    }

    pub fn ring_dropped(&self) -> u32 {
        self.out.ring_dropped
    }

    pub fn corrected(&self) -> u32 {
        self.out.corrected
    }
}

#[cfg(test)]
impl EskfSteer<'_> {
    pub(crate) fn inject_tilt(&mut self, rad: f32) {
        let inj = [libm::cosf(0.5 * rad), libm::sinf(0.5 * rad), 0.0, 0.0];
        self.out.nom.q_quat = normalise_quat(mul_quat(inj, self.out.nom.q_quat));
    }
}

impl Estimator for EskfSteer<'_> {
    fn update(&mut self, sensors: &Sensors) -> NavState {
        let now = sensors.imu1.t_us;
        let r = &sensors.imu1.reading;
        let finite = r.gyro_rads.iter().chain(&r.accel_mps2).all(|v| v.is_finite());
        self.core.set_snap_request(self.out.buf.front().map(|e| e.t_us));
        let h = self.core.update(sensors);
        let core = &*self.core;
        let o = &mut self.out;
        let dt_us = now.saturating_sub(o.t_us).min(DT_MAX_US);
        let mut moved = Moved::default();
        if !core.tilt_aligned() {
            o.live = false;
        } else if !o.live {
            o.copy_from(core, now);
        } else {
            o.correct(core, now, dt_us as f32 * 1e-6);
            moved = o.apply_reset(core.last_reset(), core.horizon_us().unwrap_or(now));
            if finite {
                o.propagate(core, sensors, dt_us);
            }
        }
        if finite {
            o.rates_lpf = match o.rates_prev_us {
                Some(prev) => {
                    let dt = now.saturating_sub(prev).min(DT_MAX_US) as f32 * 1e-6;
                    let hz = o.g.gyro_lpf_hz;
                    let [a, b, c] = o.rates_lpf;
                    [pt1_any(a, r.gyro_rads[0], dt, hz), pt1_any(b, r.gyro_rads[1], dt, hz), pt1_any(c, r.gyro_rads[2], dt, hz)]
                }
                None => r.gyro_rads,
            };
            o.rates_prev_us = Some(now);
        }
        let Biases { bg_rads: bg, .. } = core.biases();
        #[cfg(test)]
        let raw = RAW_RATES.get();
        #[cfg(not(test))]
        let raw = false;
        let g = if raw { r.gyro_rads } else { o.rates_lpf };
        o.gyro = finite.then(|| GyroRates { rates_rads: [r.gyro_rads[0] - bg[0], r.gyro_rads[1] - bg[1], r.gyro_rads[2] - bg[2]] });
        let mut valid = h.valid;
        valid.tilt = valid.tilt && o.live;
        if moved.d {
            valid.velocity_d = false;
            valid.position_d = false;
        }
        if moved.ne {
            valid.velocity_ne = false;
            valid.position_ne = false;
        }
        if moved.heading {
            valid.heading = false;
        }
        let q = o.nom.q_quat;
        NavState {
            t_us: now,
            attitude_quat: if q[0] < 0.0 { q.map(|x| -x) } else { q },
            rates_rads: [g[0] - bg[0], g[1] - bg[1], g[2] - bg[2]],
            velocity_mps: o.nom.v_mps,
            position_m: o.nom.p_m,
            valid,
            sigma: h.sigma,
        }
    }

    fn origin(&self) -> Option<GeoPoint> {
        self.core.origin()
    }

    fn set_armed(&mut self, armed: bool) {
        self.core.set_armed(armed);
    }

    fn gyro_rates(&self) -> Option<GyroRates> {
        self.out.gyro
    }
}

#[derive(Debug)]
pub struct SteerMix<'a, const RV: usize = 1> {
    h: EskfSteer<'a>,
    v: &'a mut EskfN<RV>,
    z: Option<NavState>,
}

impl<'a, const RV: usize> SteerMix<'a, RV> {
    pub fn new(h: EskfSteer<'a>, v: &'a mut EskfN<RV>) -> Self {
        SteerMix { h, v, z: None }
    }

    pub fn steer(&self) -> &EskfSteer<'a> {
        &self.h
    }

    pub fn vert(&self) -> &EskfN<RV> {
        self.v
    }

    pub fn vert_nav(&self) -> Option<&NavState> {
        self.z.as_ref()
    }
}

#[cfg(test)]
impl<const RV: usize> SteerMix<'_, RV> {
    pub(crate) fn vert_mut(&mut self) -> &mut EskfN<RV> {
        self.v
    }
}

impl<const RV: usize> SteerMix<'_, RV> {
    #[inline]
    fn compose(&mut self, sensors: &Sensors) -> NavState {
        let mut nav = self.h.update(sensors);
        let z = self.v.update(sensors);
        self.z = Some(z);
        let vmoved = self.v.last_reset().is_some_and(|r| r.dp_m[2] != 0.0 || r.dv_mps[2] != 0.0);
        nav.position_m[2] = z.position_m[2];
        nav.velocity_mps[2] = z.velocity_mps[2];
        nav.valid.velocity_d = z.valid.velocity_d && !vmoved;
        nav.valid.position_d = z.valid.position_d && !vmoved;
        nav.sigma = match (nav.sigma, z.sigma) {
            (Some(mut s), Some(zs)) => {
                s.position_d_m = zs.position_d_m;
                s.velocity_d_mps = zs.velocity_d_mps;
                Some(s)
            }
            _ => None,
        };
        nav
    }
}

macro_rules! steer_mix_estimator {
    ($ring:expr) => {
        impl Estimator for SteerMix<'_, { $ring }> {
            fn update(&mut self, sensors: &Sensors) -> NavState {
                self.compose(sensors)
            }

            fn origin(&self) -> Option<GeoPoint> {
                self.h.origin()
            }

            fn set_armed(&mut self, armed: bool) {
                self.h.set_armed(armed);
                self.v.set_armed(armed);
            }

            fn gyro_rates(&self) -> Option<GyroRates> {
                self.h.gyro_rates()
            }
        }
    };
}
steer_mix_estimator!(crate::eskf::RING);
#[cfg(test)]
steer_mix_estimator!(1);

#[cfg(feature = "sim-fault")]
impl EskfSteer<'_> {
    pub fn sim_rotate_yaw(&mut self, dpsi_rad: f32) {
        self.core.sim_rotate_yaw(dpsi_rad);
        let turn = [libm::cosf(0.5 * dpsi_rad), 0.0, 0.0, libm::sinf(0.5 * dpsi_rad)];
        self.out.nom.q_quat = normalise_quat(mul_quat(turn, self.out.nom.q_quat));
        self.out.buf.for_each(|e| e.q = normalise_quat(mul_quat(turn, e.q)));
    }
}

#[cfg(feature = "sim-fault")]
impl<const RV: usize> SteerMix<'_, RV> {
    pub fn sim_rotate_yaw(&mut self, dpsi_rad: f32) {
        self.h.sim_rotate_yaw(dpsi_rad);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::eskf::tests::{Fault, PERIOD_US, World, pressure_at};
    use crate::mahony::Mahony;
    use core::f32::consts::PI;
    use libm::{cosf, fabsf, sinf};
    use std::println;
    use std::vec::Vec;

    const LC76G_GPS_DELAY_US: u64 = 430_000;

    #[test]
    fn the_ring_reports_the_oldest_entry_it_drops_when_full() {
        let (mut r, e) = (OutRing::new(), OutEntry::default());
        for i in 0..OUT {
            assert!(!r.push(OutEntry { t_us: i as u64, ..e }));
        }
        assert!(r.push(OutEntry { t_us: OUT as u64, ..e }) && r.front().unwrap().t_us == 1);
    }

    #[test]
    fn sizes_and_the_ring_capacity_rule() {
        println!("size_of EskfSteer {} Predictor {} OutEntry {} OutRing {} OUT {OUT}", size_of::<EskfSteer>(), size_of::<Predictor>(), size_of::<OutEntry>(), size_of::<OutRing>());
        assert_eq!(size_of::<OutEntry>(), 48);
        assert_eq!(OUT, 51);
        let mut core = Eskf::new(&Tuning::DEFAULT).unwrap();
        let long = Tuning { nav_buffer_us: Tuning::DEFAULT.nav_buffer_us + Tuning::DEFAULT.nav_predict_us, ..Tuning::DEFAULT };
        assert!(matches!(EskfSteer::new(&mut core, &long), Err(OutError::RingTooSmall)));
        let zero = Tuning { nav_predict_us: 0, ..Tuning::DEFAULT };
        assert!(matches!(EskfSteer::new(&mut core, &zero), Err(OutError::RingTooSmall)));
        assert!(EskfSteer::new(&mut core, &Tuning::DEFAULT).is_ok());
    }

    fn stream(t: &Tuning, secs: u64) -> Vec<Sensors> {
        stream_yaw(t, secs, 0.4)
    }

    fn stream_yaw(t: &Tuning, secs: u64, yaw0: f64) -> Vec<Sensors> {
        let mut w = World::new(t);
        w.yaw = yaw0;
        w.v = [2.0, 0.5, 0.0];
        w.gps_vel = true;
        let sigma = (f64::from(w.std_mm) * 1e-3).max(f64::from(t.nav_gps_pos_sigma_min_m));
        let mut out = Vec::new();
        while w.t_us() < secs * 1_000_000 {
            if w.t_us() >= 20_000_000 && w.fault == Fault::None {
                w.fault = Fault::North(w.t_us(), 10.0 * sigma);
            }
            if w.t_us() >= 60_000_000 {
                w.mag_rot = 90.0_f64.to_radians();
            }
            let mut s = w.step();
            if let Some(b) = s.baro.as_mut().filter(|_| w.t_us() >= 85_000_000) {
                b.reading.pressure_pa = pressure_at(40.0 - w.p[2]);
            }
            out.push(s);
        }
        out
    }

    fn armed_at(s: &Sensors) -> bool {
        s.imu1.t_us >= 5_000_000
    }

    fn armed_but(s: &Sensors, from_us: u64, to_us: u64) -> bool {
        armed_at(s) && !(from_us..to_us).contains(&s.imu1.t_us)
    }

    fn core_bits(e: &Eskf) -> Vec<u32> {
        let NominalState { q_quat: q, v_mps: v, p_m: p } = e.nominal();
        let Biases { bg_rads: bg, ba_mps2: ba } = e.biases();
        let mut b: Vec<u32> = q.iter().chain(&v).chain(&p).chain(&bg).chain(&ba).map(|x| x.to_bits()).collect();
        let sg = e.sigmas();
        b.extend(sg.att_rad.iter().chain(&sg.vel_mps).chain(&sg.pos_m).chain(&sg.gyro_bias_rads).chain(&sg.accel_bias_mps2).map(|x| x.to_bits()));
        let h = e.horizon_us().unwrap_or(u64::MAX);
        b.extend([h as u32, (h >> 32) as u32, u32::from(e.tilt_aligned()), u32::from(e.yaw_aligned())]);
        b
    }

    #[test]
    fn t1_z_out_the_output_is_at_the_imu_sample_time_and_the_bare_core_lags_by_the_delay() {
        let t = Tuning::DEFAULT;
        let st = stream(&t, 20);
        let mut core = Eskf::new(&t).unwrap();
        let mut bare = Eskf::new(&t).unwrap();
        let mut steer = EskfSteer::new(&mut core, &t).unwrap();
        let (mut checked, mut lag_ok) = (0, 0);
        for s in &st {
            steer.set_armed(armed_at(s));
            bare.set_armed(armed_at(s));
            let nav = steer.update(s);
            let b = bare.update(s);
            assert_eq!(nav.t_us, s.imu1.t_us);
            checked += 1;
            if s.imu1.t_us >= 2 * t.nav_gps_delay_us {
                assert_eq!(s.imu1.t_us - b.t_us, t.nav_gps_delay_us);
                lag_ok += 1;
            }
        }
        println!("t1: {checked} steps with t_us == imu1.t_us; the bare core lagged by {} us on {lag_ok} of them", t.nav_gps_delay_us);
        assert!(lag_ok > 10_000);
    }

    #[test]
    fn t2_f_core_the_wrapped_core_equals_a_bare_core_bit_for_bit_over_100_s() {
        let t = Tuning::DEFAULT;
        let st = stream(&t, 100);
        let mut core = Eskf::new(&t).unwrap();
        let mut bare = Eskf::new(&t).unwrap();
        let mut steer = EskfSteer::new(&mut core, &t).unwrap();
        let (mut resets, mut nav_sigma_eq) = (0, 0);
        for (k, s) in st.iter().enumerate() {
            steer.set_armed(armed_but(s, 61_000_000, 70_000_000));
            bare.set_armed(armed_but(s, 61_000_000, 70_000_000));
            let nav = steer.update(s);
            let b = bare.update(s);
            assert_eq!(core_bits(steer.core()), core_bits(&bare), "step {k}");
            assert_eq!(steer.core().stats(), bare.stats(), "step {k}");
            assert!(steer.core().events().eq(bare.events()), "step {k}");
            assert_eq!(steer.core().last_reset(), bare.last_reset(), "step {k}");
            assert_eq!(steer.origin(), bare.origin(), "step {k}");
            assert_eq!(nav.sigma, b.sigma, "step {k}");
            resets += usize::from(bare.last_reset().is_some());
            nav_sigma_eq += 1;
        }
        let s = *bare.stats();
        println!("t2: {nav_sigma_eq} steps identical; {resets} reset steps; yaw aligns {} resets {}, gps resets {}, height resets {}", s.yaw_aligns, s.yaw_resets, s.gps_resets, s.height_resets);
        assert!(s.yaw_aligns >= 1 && s.yaw_resets >= 1 && s.gps_resets >= 2 && s.height_resets >= 1);
    }

    #[test]
    fn a_run_through_every_reset_kind_loses_no_correction_and_drops_no_ring_entry() {
        let t = Tuning::DEFAULT;
        let st = stream(&t, 100);
        let mut core = Eskf::new(&t).unwrap();
        let mut steer = EskfSteer::new(&mut core, &t).unwrap();
        for s in &st {
            steer.set_armed(armed_but(s, 61_000_000, 70_000_000));
            steer.update(s);
        }
        let s = *steer.core().stats();
        assert!(s.yaw_resets >= 1 && s.gps_resets >= 2 && s.height_resets >= 1);
        assert_eq!((steer.skipped(), steer.reset_older(), steer.ring_dropped()), (0, 0, 0));
        assert!(steer.pushed() as usize > 10 * OUT && steer.corrected() > 0);
    }

    #[test]
    fn a_non_finite_imu_sample_propagates_nothing_and_does_not_move_the_propagated_time() {
        let t = Tuning::DEFAULT;
        let st = stream(&t, 12);
        let mut core = Eskf::new(&t).unwrap();
        let mut steer = EskfSteer::new(&mut core, &t).unwrap();
        let k = st.iter().position(|s| s.imu1.t_us >= 9_000_000).unwrap();
        for s in &st[..k] {
            steer.set_armed(armed_at(s));
            steer.update(s);
        }
        assert!(steer.out.live);
        let (t_before, pushed, since) = (steer.out.t_us, steer.out.pushed, steer.out.since_push_us);
        let mut bad = st[k];
        bad.imu1.reading.gyro_rads[0] = f32::NAN;
        steer.set_armed(armed_at(&bad));
        let n = steer.update(&bad);
        assert_eq!(steer.out.t_us, t_before);
        assert_eq!((steer.out.pushed, steer.out.since_push_us), (pushed, since));
        assert!(n.attitude_quat.iter().chain(&n.velocity_mps).chain(&n.position_m).all(|x| x.is_finite()));
        steer.update(&st[k + 1]);
        assert_eq!(steer.out.t_us, st[k + 1].imu1.t_us);
    }

    #[test]
    fn limit_keeps_the_closed_interval_and_now_minus_is_zero_when_the_time_is_not_later() {
        assert_eq!((limit(-1.0, 0.0, 2.0), limit(0.0, 0.0, 2.0), limit(1.0, 0.0, 2.0), limit(2.0, 0.0, 2.0), limit(3.0, 0.0, 2.0)), (0.0, 0.0, 1.0, 2.0, 2.0));
        assert_eq!((now_minus(10, 10), now_minus(9, 10), now_minus(0, u64::MAX)), (0.0, 0.0, 0.0));
        assert_eq!(now_minus(1_000_010, 10), 1.0);
    }

    fn rates_vs_mahony(t: &Tuning, secs: u64) -> f32 {
        let mut core = Eskf::new(t).unwrap();
        let mut steer = EskfSteer::new(&mut core, t).unwrap();
        let mut m = Mahony::new(t);
        let mut w = World::new(t);
        w.yaw = 0.4;
        let mut moved = 0.0f32;
        for k in 0..secs * 1_000_000 / PERIOD_US {
            let mut s = w.step();
            let ph = k as f32 * PERIOD_US as f32 * 1e-6;
            s.imu1.reading.gyro_rads = [0.3 * sinf(2.0 * PI * 1.7 * ph), 0.2 * cosf(2.0 * PI * 0.6 * ph), 0.1 * sinf(2.0 * PI * 3.1 * ph)];
            let armed = w.t_us() >= 4_000_000;
            steer.set_armed(armed);
            m.set_armed(armed);
            let (a, b) = (steer.update(&s), m.update(&s));
            assert_eq!(steer.core().biases().bg_rads.map(f32::to_bits), [0; 3], "step {k}: the gyro bias moved");
            assert_eq!(a.rates_rads.map(f32::to_bits), b.rates_rads.map(f32::to_bits), "step {k}: with bias 0 the rates are Mahony's");
            moved = moved.max(a.rates_rads.iter().fold(0.0, |x, v| fabsf(*v).max(x)));
        }
        moved
    }

    #[test]
    fn t10_r_out_rates_are_mahonys_with_bias_learning_off_and_differ_by_the_bias_on_all_three_axes_with_it_on() {
        let off = Tuning { nav_p0_bg_rads: 0.0, nav_bg_rw_rads_per_sqrt_s: 0.0, ..Tuning::DEFAULT };
        let moved = rates_vs_mahony(&off, 10);
        assert!(moved > 0.1, "the gyro did not move: {moved}");
        let t = Tuning::DEFAULT;
        let mut core = Eskf::new(&t).unwrap();
        let mut steer = EskfSteer::new(&mut core, &t).unwrap();
        let mut m = Mahony::new(&t);
        let mut w = World::new(&t);
        let off = [0.02f32, -0.015, 0.01];
        let (mut worst, mut bg) = (0.0f64, [0.0f32; 3]);
        for _ in 0..60_000_000 / PERIOD_US {
            let mut s = w.step();
            s.imu1.reading.gyro_rads = off;
            steer.set_armed(w.t_us() >= 4_000_000);
            let (a, b) = (steer.update(&s), m.update(&s));
            bg = steer.core().biases().bg_rads;
            for i in 0..3 {
                let d = f64::from(b.rates_rads[i]) - f64::from(a.rates_rads[i]) - f64::from(bg[i]);
                let tol = f64::from(f32::EPSILON) * f64::from(b.rates_rads[i].abs().max(bg[i].abs()));
                assert!(d.abs() <= tol, "axis {i}: difference minus bias {d:e}, tolerance {tol:e}");
                worst = worst.max(d.abs());
            }
        }
        println!("t10: gyro offset {off:?}, bias estimate after 60 s {bg:?}, worst |difference - bias| {worst:e}");
        assert!(bg.iter().all(|b| fabsf(*b) > 1e-4), "every axis must have learned: {bg:?}");
        let att = steer.tracking().att_rad;
        println!("t10: attitude tracking error at 60 s {att:.2e} rad");
        assert!(att < 1e-4, "tracking error {att}");
    }


    fn qmul64(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
        [
            a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
            a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
            a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
            a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
        ]
    }

    fn err_vec(a: [f32; 4], b: [f32; 4]) -> [f64; 3] {
        let (a, b) = (a.map(f64::from), b.map(f64::from));
        let d = qmul64(a, [b[0], -b[1], -b[2], -b[3]]);
        let s = if d[0] < 0.0 { -2.0 } else { 2.0 };
        [s * d[1], s * d[2], s * d[3]]
    }

    fn angle(a: [f32; 4], b: [f32; 4]) -> f64 {
        let (a, b) = (a.map(f64::from), b.map(f64::from));
        let d = qmul64(a, [b[0], -b[1], -b[2], -b[3]]);
        2.0 * (d[1] * d[1] + d[2] * d[2] + d[3] * d[3]).sqrt().atan2(d[0].abs())
    }

    fn tilt_diff(a: [f32; 4], b: [f32; 4]) -> f64 {
        let (x, y) = (crate::quat::down_in_body_norm(a).map(f64::from), crate::quat::down_in_body_norm(b).map(f64::from));
        let c = (x[0] * y[0] + x[1] * y[1] + x[2] * y[2]).clamp(-1.0, 1.0);
        c.acos()
    }

    fn yaw_q(yaw: f64) -> [f32; 4] {
        [(0.5 * yaw).cos() as f32, 0.0, 0.0, (0.5 * yaw).sin() as f32]
    }

    #[derive(Default)]
    struct Stat {
        n: usize,
        s: f64,
        m: f64,
    }
    impl Stat {
        fn add(&mut self, x: f64) {
            self.n += 1;
            self.s += x * x;
            self.m = self.m.max(x);
        }
        fn rms(&self) -> f64 {
            (self.s / self.n.max(1) as f64).sqrt()
        }
    }

    #[derive(Default)]
    struct Errs {
        att: Stat,
        tilt: Stat,
        v: Stat,
        p: Stat,
        h_att: Stat,
        h_tilt: Stat,
        h_v: Stat,
        h_p: Stat,
    }

    fn report(name: &str, e: &Errs) {
        let d = |x: f64| x.to_degrees();
        println!(
            "{name}: n {} | output att rms/max {:.3}/{:.3} deg, tilt {:.3}/{:.3} deg, v {:.3}/{:.3} m/s, p {:.3}/{:.3} m | horizon passed through: att {:.2}/{:.2} deg, tilt {:.2}/{:.2} deg, v {:.3}/{:.3} m/s, p {:.3}/{:.3} m",
            e.att.n, d(e.att.rms()), d(e.att.m), d(e.tilt.rms()), d(e.tilt.m), e.v.rms(), e.v.m, e.p.rms(), e.p.m,
            d(e.h_att.rms()), d(e.h_att.m), d(e.h_tilt.rms()), d(e.h_tilt.m), e.h_v.rms(), e.h_v.m, e.h_p.rms(), e.h_p.m
        );
    }

    fn add_errs(e: &mut Errs, steer: &EskfSteer, nav: &NavState, q_true: [f32; 4], v_true: [f64; 3], p_true: [f64; 3]) {
        let n3 = |a: [f32; 3], b: [f64; 3]| (0..3).map(|i| (f64::from(a[i]) - b[i]).powi(2)).sum::<f64>().sqrt();
        e.att.add(angle(nav.attitude_quat, q_true));
        e.tilt.add(tilt_diff(nav.attitude_quat, q_true));
        e.v.add(n3(nav.velocity_mps, v_true));
        e.p.add(n3(nav.position_m, p_true));
        let NominalState { q_quat: qh, v_mps: vh, p_m: ph } = steer.core().nominal();
        e.h_att.add(angle(qh, q_true));
        e.h_tilt.add(tilt_diff(qh, q_true));
        e.h_v.add(n3(vh, v_true));
        e.h_p.add(n3(ph, p_true));
    }

    fn truth_p(steer: &EskfSteer, w: &World) -> [f64; 3] {
        let off = steer.origin().map_or([0.0; 3], |o| crate::eskf::ned_from_geo_m(&crate::eskf::tests::ORIGIN, &o).map(f64::from));
        [w.p[0] - off[0], w.p[1] - off[1], w.p[2]]
    }

    #[test]
    fn t3_truth_the_output_tracks_the_truth_at_the_current_time_through_turns_and_accelerations() {
        let t = Tuning { nav_gps_delay_us: LC76G_GPS_DELAY_US, ..Tuning::DEFAULT };
        let mut core = Eskf::new(&t).unwrap();
        let mut steer = EskfSteer::new(&mut core, &t).unwrap();
        let mut w = World::new(&t);
        w.yaw = 0.4;
        w.v = [2.0, 0.5, 0.0];
        w.gps_vel = true;
        let (mut all, mut turn) = (Errs::default(), Errs::default());
        while w.t_us() < 70_000_000 {
            let secs = w.t_us() as f64 * 1e-6;
            w.yaw_rate = if (20.0..25.0).contains(&secs) || (50.0..53.0).contains(&secs) { 100.0_f64.to_radians() } else { 0.0 };
            w.a = if (30.0..35.0).contains(&secs) {
                [1.5, -1.0, 0.0]
            } else if (40.0..45.0).contains(&secs) {
                [-1.5, 1.0, 0.0]
            } else {
                [0.0; 3]
            };
            let s = w.step();
            steer.set_armed(s.imu1.t_us >= 5_000_000);
            let nav = steer.update(&s);
            let secs = w.t_us() as f64 * 1e-6;
            if secs >= 15.0 {
                let (qt, vt, pt) = (yaw_q(w.yaw), w.v, truth_p(&steer, &w));
                add_errs(&mut all, &steer, &nav, qt, vt, pt);
                if (21.0..25.0).contains(&secs) || (51.0..53.0).contains(&secs) {
                    add_errs(&mut turn, &steer, &nav, qt, vt, pt);
                }
            }
        }
        report("t3 all", &all);
        report("t3 turns at 100 deg/s", &turn);
        let order = 100.0_f64.to_radians() * 0.43;
        println!("t3: rate x delay = {:.1} deg", order.to_degrees());
        assert!(turn.h_att.m > 0.5 * order && turn.h_att.m < 1.5 * order, "horizon error {}", turn.h_att.m);
        assert!(turn.att.m < 0.03 * turn.h_att.m, "output attitude error {} rad", turn.att.m);
        assert!(turn.att.m < 0.1_f64.to_radians());
        assert!(all.h_v.m > 0.5, "the manoeuvres must cost the horizon something: {}", all.h_v.m);
        assert!(all.v.m < 0.05 && all.p.m < 0.1, "v {} p {}", all.v.m, all.p.m);
        assert!(all.v.m < 0.35 * all.h_v.m && all.p.m < 0.35 * all.h_p.m);
    }

    fn rock_step(w: &mut World) -> (Sensors, f64) {
        let (amp, f) = (30.0_f64.to_radians(), 0.6);
        let g = f64::from(fw_core::calib::GRAVITY_MPS2);
        let mut s = w.step();
        let ts = w.t_us() as f64 * 1e-6;
        let (phi, rate) = if ts >= 15.0 {
            let ph = 2.0 * core::f64::consts::PI * f * (ts - 15.0);
            (amp * ph.sin(), amp * 2.0 * core::f64::consts::PI * f * ph.cos())
        } else {
            (0.0, 0.0)
        };
        let (c, sn) = (phi.cos(), phi.sin());
        s.imu1.reading.gyro_rads = [rate as f32, 0.0, 0.0];
        s.imu1.reading.accel_mps2 = [0.0, (-g * sn) as f32, (-g * c) as f32];
        if let Some(m) = s.mag.as_mut() {
            let f = m.reading.field_ut.map(f64::from);
            m.reading.field_ut = [f[0] as f32, (c * f[1] + sn * f[2]) as f32, (-sn * f[1] + c * f[2]) as f32];
        }
        (s, phi)
    }

    fn rock(w: &mut World, steer: &mut EskfSteer, secs: f64, e: &mut Errs) {
        while (w.t_us() as f64) < secs * 1e6 {
            let (s, phi) = rock_step(w);
            let ts = w.t_us() as f64 * 1e-6;
            steer.set_armed(s.imu1.t_us >= 5_000_000);
            let nav = steer.update(&s);
            if ts >= 20.0 {
                let qt = [(0.5 * phi).cos() as f32, (0.5 * phi).sin() as f32, 0.0, 0.0];
                let pt = truth_p(steer, w);
                add_errs(e, steer, &nav, qt, [0.0; 3], pt);
            }
        }
    }

    #[test]
    fn t3b_a_roll_rocking_at_113_deg_s_has_a_small_tilt_error_in_the_output_and_a_large_one_in_the_horizon() {
        let t = Tuning { nav_gps_delay_us: LC76G_GPS_DELAY_US, ..Tuning::DEFAULT };
        let mut core = Eskf::new(&t).unwrap();
        let mut steer = EskfSteer::new(&mut core, &t).unwrap();
        let mut w = World::new(&t);
        let mut e = Errs::default();
        rock(&mut w, &mut steer, 50.0, &mut e);
        report("t3b rocking", &e);
        assert!(e.h_tilt.m > 15.0_f64.to_radians(), "horizon tilt error {}", e.h_tilt.m);
        assert!(e.tilt.m < 0.1 * e.h_tilt.m, "output tilt error {} against the horizon's {}", e.tilt.m, e.h_tilt.m);
        assert!(e.att.m < 5.0_f64.to_radians(), "output attitude error {}", e.att.m);
        assert_eq!(steer.skipped(), 0);
    }


    fn frozen(t: &Tuning, secs: f64, mut each: impl FnMut(&mut EskfSteer, bool)) {
        let mut core = Eskf::new(t).unwrap();
        let mut steer = EskfSteer::new(&mut core, t).unwrap();
        let mut w = World::new(t);
        let step = |steer: &mut EskfSteer, w: &mut World| {
            w.yaw_rate = if (1_000_000..2_000_000).contains(&w.t_us()) { 0.9 } else { 0.0 };
            let mut s = w.step();
            (s.baro, s.mag, s.gnss) = (None, None, None);
            steer.update(&s);
        };
        while w.t_us() < 3_000_000 {
            step(&mut steer, &mut w);
        }
        assert!(steer.out.live && steer.corrected() > 100);
        each(&mut steer, true);
        for _ in 0..(secs * 1e6) as u64 / PERIOD_US {
            step(&mut steer, &mut w);
            each(&mut steer, false);
        }
    }

    fn dominant_pole(g: f64) -> (f64, f64) {
        let (mut re, mut im) = (-0.3f64, 0.6f64);
        for _ in 0..100 {
            let (er, ei) = ((-re).exp() * im.cos(), -(-re).exp() * im.sin());
            let (fr, fi) = (re + g * er, im + g * ei);
            let (dr, di) = (1.0 - g * er, -g * ei);
            let den = dr * dr + di * di;
            let (nr, ni) = ((fr * dr + fi * di) / den, (fi * dr - fr * di) / den);
            re -= nr;
            im -= ni;
        }
        (re, im)
    }

    fn dde(k: f64, d: f64, secs: f64) -> (f64, Vec<f64>) {
        let h = 1e-4;
        let (nd, n) = ((d / h).round() as usize, (secs / h) as usize);
        let mut e = std::vec![0.0; n + 1];
        e[0] = 1.0;
        let mut t63 = f64::NAN;
        for i in 0..n {
            let delayed = if i >= nd { e[i - nd] } else { 0.0 };
            e[i + 1] = e[i] - h * k * delayed;
            if t63.is_nan() && e[i + 1] <= (-1.0f64).exp() {
                t63 = (i + 1) as f64 * h;
            }
        }
        (t63, e)
    }

    fn att_series(t: &Tuning, theta: f64, secs: f64) -> (Vec<f64>, Vec<f64>) {
        use std::collections::VecDeque;
        let (mut meas, mut model) = (Vec::new(), Vec::new());
        let d = t.nav_gps_delay_us as f64 * 1e-6;
        let dt = PERIOD_US as f64 * 1e-6;
        let (mut m_eps, mut rate, mut hist, mut counts) = (0.0f64, 0.0f64, VecDeque::<f64>::new(), (0, 0));
        frozen(t, secs, |st, inject| {
            if inject {
                let inj = [(0.5 * theta).cos() as f32, (0.5 * theta).sin() as f32, 0.0, 0.0];
                st.out.nom.q_quat = normalise_quat(mul_quat(inj, st.out.nom.q_quat));
                let h = st.core().nominal().q_quat;
                m_eps = err_vec(st.out.nom.q_quat, h)[0];
                hist.extend(std::iter::repeat_n(0.0, st.out.buf.len));
                counts = (st.pushed(), st.corrected());
                return;
            }
            if st.corrected() > counts.1 {
                rate = (st.out.g.att_gain as f64 / d) * hist.pop_front().unwrap();
                counts.1 = st.corrected();
            }
            m_eps -= dt * rate;
            if st.pushed() > counts.0 {
                hist.push_back(m_eps);
                counts.0 = st.pushed();
            }
            let h = st.core().nominal().q_quat;
            meas.push(err_vec(st.out.nom.q_quat, h)[0]);
            model.push(m_eps);
        });
        (meas, model)
    }

    #[test]
    fn t7_attitude_offset_decays_by_the_delayed_first_order_loop_and_never_with_gain_zero() {
        let t = Tuning { nav_gps_delay_us: LC76G_GPS_DELAY_US, ..Tuning::DEFAULT };
        let theta = 5.0_f64.to_radians();
        let secs = 12.0;
        let d = t.nav_gps_delay_us as f64 * 1e-6;
        let (meas, model) = att_series(&t, theta, secs);
        let dt = PERIOD_US as f64 * 1e-6;
        let worst = meas.iter().zip(&model).fold(0.0f64, |a, (m, e)| a.max((m - e).abs()));
        println!("t7 attitude: worst |measured - model| {:.3e} rad ({:.2e} of theta)", worst, worst / theta);
        assert!(worst < 2e-3 * theta, "worst {worst}");
        let th0 = meas[0];
        let (t63_cont, _) = dde(t.nav_out_att_gain_frac as f64 / d, d, secs);
        let t63 = (meas.iter().position(|x| *x <= th0 * (-1.0f64).exp()).unwrap() + 1) as f64 * dt;
        let (xr, xi) = dominant_pole(t.nav_out_att_gain_frac as f64);
        println!("t7 attitude: 63 % at {t63:.3} s (continuous loop {t63_cont:.3} s); dominant pole x = {xr:.4} {xi:+.4}i, sigma {:.3} /s, damping {:.2}", xr / d, -xr / (xr * xr + xi * xi).sqrt());
        assert!(fabsf(((t63 - t63_cont) / t63_cont) as f32) < 0.03);
        let mut ext: Vec<f64> = Vec::new();
        for i in 1..meas.len() - 1 {
            if (meas[i] - meas[i - 1]) * (meas[i + 1] - meas[i]) < 0.0 && fabsf((meas[i] / th0) as f32) > 1e-3 {
                ext.push(meas[i]);
            }
        }
        println!("t7 attitude: extrema / theta {:?}", ext.iter().map(|x| (x / th0 * 1e4).round() / 1e4).collect::<Vec<_>>());
        assert!(ext.len() >= 2);
        assert!(ext.windows(2).all(|w| fabsf(w[1] as f32) < fabsf(w[0] as f32)), "{ext:?}");
        assert!(meas.iter().all(|x| *x <= th0 * 1.001 && *x >= -0.1 * th0));
        let ratio = ext[1] / ext[0];
        let want = (xr / d * (core::f64::consts::PI / (xi / d))).exp();
        println!("t7 attitude: successive-extrema ratio {ratio:.4}, pole prediction {:.4}", -want);
        assert!(fabsf(((-ratio - want) / want) as f32) < 0.15);
        assert!(fabsf((*meas.last().unwrap() / th0) as f32) < 1e-3);
        let zero = Tuning { nav_out_att_gain_frac: 0.0, ..t };
        let (m0, _) = att_series(&zero, theta, secs);
        println!("t7 attitude control (gain 0): error after {secs} s is {:.4} of theta", m0.last().unwrap() / m0[0]);
        assert!(m0.iter().all(|x| fabsf((x / m0[0] - 1.0) as f32) < 1e-3));
    }

    fn pi_series(t: &Tuning, pos: bool, secs: f64) -> (Vec<f64>, Vec<f64>) {
        let (mut meas, mut model) = (Vec::new(), Vec::new());
        let tau = if pos { t.nav_out_tau_pos_s } else { t.nav_out_tau_vel_s } as f64;
        let g = t.nav_predict_us as f64 * 1e-6 / tau;
        let (mut e_model, mut integ, mut seen) = (1.0f64, 0.0f64, 0);
        frozen(t, secs, |st, inject| {
            let core = st.core().nominal();
            let core = (core.q_quat, core.v_mps, core.p_m);
            if inject {
                st.out.nom.v_mps[0] += if pos { 0.0 } else { 1.0 };
                st.out.nom.p_m[0] += if pos { 1.0 } else { 0.0 };
                st.out.buf.for_each(|x| {
                    x.v[0] += if pos { 0.0 } else { 1.0 };
                    x.p[0] += if pos { 1.0 } else { 0.0 };
                });
                seen = st.corrected();
                return;
            }
            if st.corrected() > seen {
                assert_eq!(st.corrected(), seen + 1, "one correction per step");
                seen = st.corrected();
                let e = -e_model;
                integ += e;
                e_model += e * g + integ * g * g * f64::from(t.nav_out_int_gain_ratio);
                meas.push(f64::from(if pos { st.out.nom.p_m[0] - core.2[0] } else { st.out.nom.v_mps[0] - core.1[0] }));
                model.push(e_model);
            }
        });
        (meas, model)
    }

    fn pi_t63(tau: f64, ki: f64) -> f64 {
        let disc = (1.0 / (tau * tau) - 4.0 * ki / (tau * tau)).sqrt();
        let (s1, s2) = ((-1.0 / tau + disc) / 2.0, (-1.0 / tau - disc) / 2.0);
        let a = (s2 + 1.0 / tau) / (s2 - s1);
        let e = |t: f64| a * (s1 * t).exp() + (1.0 - a) * (s2 * t).exp();
        (0..100_000).map(|i| i as f64 * 1e-4).find(|t| e(*t) <= (-1.0f64).exp()).unwrap()
    }

    #[test]
    fn t7_velocity_and_position_offsets_follow_the_tau_and_integral_gain_law_and_a_slow_tau_does_not_converge() {
        let t = Tuning::DEFAULT;
        let secs = 6.0;
        for pos in [false, true] {
            let name = if pos { "position 1 m" } else { "velocity 1 m/s" };
            let (meas, model) = pi_series(&t, pos, secs);
            let worst = meas.iter().zip(&model).fold(0.0f64, |a, (m, e)| a.max((m - e).abs()));
            let tau = if pos { t.nav_out_tau_pos_s } else { t.nav_out_tau_vel_s } as f64;
            let dtc = t.nav_predict_us as f64 * 1e-6;
            let t63 = (meas.iter().position(|x| *x <= (-1.0f64).exp()).unwrap() + 1) as f64 * dtc;
            let t63_cont = pi_t63(tau, f64::from(t.nav_out_int_gain_ratio));
            let min = meas.iter().cloned().fold(f64::MAX, f64::min);
            println!("t7 {name}: worst |measured - recursion| {worst:.2e}; 63 % at {t63:.3} s (continuous law {t63_cont:.3} s); undershoot {min:.4}; after {secs} s {:.4}", meas.last().unwrap());
            assert!(worst < 1e-3, "{name}: {worst}");
            assert!(fabsf(((t63 - t63_cont) / t63_cont) as f32) < 0.08, "{name}: {t63} against {t63_cont}");
            assert!(min < 0.0 && min > -0.2 && fabsf(*meas.last().unwrap() as f32) < 0.05);
            let slow = if pos {
                Tuning { nav_out_tau_pos_s: TAU_MAX_S, nav_out_int_gain_ratio: 0.0, ..t }
            } else {
                Tuning { nav_out_tau_vel_s: TAU_MAX_S, nav_out_int_gain_ratio: 0.0, ..t }
            };
            let (m, _) = pi_series(&slow, pos, 2.0);
            println!("t7 {name} control (tau 10 s, no integral): offset after 2 s {:.3}", m.last().unwrap());
            assert!(*m.last().unwrap() > 0.75);
        }
    }


    fn jittered(t: &Tuning, secs: u64) -> Vec<Sensors> {
        let mut w = World::new(t);
        w.yaw = 0.4;
        w.v = [2.0, 0.5, 0.0];
        w.gps_vel = true;
        let (mut out, mut now, mut lcg) = (Vec::new(), 0u64, 12345u32);
        while w.t_us() < secs * 1_000_000 {
            let mut s = w.step();
            lcg = lcg.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let u = f64::from(lcg >> 8) / f64::from(1u32 << 24) * 2.0 - 1.0;
            let gap = if out.len() % 500 == 499 { 2.0 * 1250.0 } else { 1250.0 * (1.0 + 0.3 * u) };
            now += gap.round() as u64;
            s.imu1.t_us = now;
            if out.len() == 20_000 || out.len() == 30_001 {
                s.imu1.reading.gyro_rads[0] = f32::NAN;
            }
            out.push(s);
        }
        out
    }

    fn jitter_run(t: &Tuning, control: bool) -> (u32, u32, u32, usize, usize) {
        let st = jittered(t, 60);
        let mut core = Eskf::new(t).unwrap();
        let mut steer = EskfSteer::new(&mut core, t).unwrap();
        MATCH_HORIZON.set(control);
        let (mut exact, mut snaps) = (0usize, 0usize);
        for s in &st {
            steer.set_armed(s.imu1.t_us >= 5_000_000);
            let front = steer.out.buf.front();
            steer.update(s);
            if let Some(Snapshot { t_us: t_e, .. }) = steer.core().snapshot() {
                snaps += 1;
                exact += usize::from(Some(t_e) == front.map(|e| e.t_us));
            }
        }
        MATCH_HORIZON.set(false);
        (steer.skipped(), steer.corrected(), steer.pushed(), exact, snaps)
    }

    #[test]
    fn t12_exact_time_every_correction_uses_the_snapshot_of_the_popped_entry_on_a_jittered_stream() {
        let t = Tuning::DEFAULT;
        let (skipped, corrected, pushed, exact, snaps) = jitter_run(&t, false);
        println!("t12: pushed {pushed}, corrected {corrected}, skipped {skipped}; snapshots {snaps}, equal to the popped entry's time {exact}");
        assert_eq!(skipped, 0);
        assert!(corrected > 4_000 && exact == snaps && snaps as u32 == corrected);
        let (cskipped, ccorrected, _, _, _) = jitter_run(&t, true);
        println!("t12 control (match on the horizon time): skipped {cskipped}, corrected {ccorrected}");
        assert!(cskipped > 100);
    }

    const STALL_AT_US: u64 = 20_000_000;
    const STALL_INJECT_US: u64 = 100_000;
    const STALL_REARM_US: u64 = 25_000_000;
    const STALL_JUDGE_US: u64 = 27_000_000;
    const STALL_END_US: u64 = 45_000_000;

    struct StallRun {
        corrected_after: u32,
        skipped: u32,
        ring_dropped: u32,
        longest_wait_us: u64,
        slewed_stale: usize,
        expired_steps: usize,
        gap_slew_rads: f32,
        errs: Errs,
        track: Tracking,
    }

    fn stall_run(t: &Tuning, moving: bool, stall_us: u64, rearm: bool) -> StallRun {
        let mut core = Eskf::new(t).unwrap();
        let mut steer = EskfSteer::new(&mut core, t).unwrap();
        let mut w = World::new(t);
        w.gps_vel = true;
        if moving {
            w.yaw = 0.4;
            w.v = [2.0, 0.5, 0.0];
        }
        let mut errs = Errs::default();
        let (mut corrected_at_stall, mut last_corr_us, mut longest_wait_us) = (0u32, 0u64, 0u64);
        let (mut slewed_stale, mut expired_steps) = (0usize, 0usize);
        let mut gap_slew_rads = None;
        while w.t_us() < STALL_END_US {
            let s = w.step();
            let now = s.imu1.t_us;
            if (STALL_AT_US..STALL_AT_US + stall_us).contains(&now) {
                continue;
            }
            if now < STALL_AT_US {
                corrected_at_stall = steer.corrected();
                if now + STALL_INJECT_US == STALL_AT_US {
                    steer.inject_tilt(0.02);
                }
            }
            steer.set_armed(now >= 5_000_000 && !(rearm && (STALL_AT_US - STALL_INJECT_US..STALL_REARM_US).contains(&now)));
            let c0 = steer.corrected();
            let nav = steer.update(&s);
            if steer.corrected() != c0 || last_corr_us == 0 {
                last_corr_us = now;
            }
            if now >= STALL_AT_US {
                gap_slew_rads.get_or_insert(norm3(&steer.out.rate_corr));
                let wait_us = now - last_corr_us;
                longest_wait_us = longest_wait_us.max(wait_us);
                if wait_us as f32 * 1e-6 > DT_CORR_MAX_S {
                    expired_steps += 1;
                    slewed_stale += usize::from(steer.out.rate_corr != [0.0; 3]);
                }
            }
            if now >= STALL_JUDGE_US {
                let qt = yaw_q(w.yaw);
                let pt = truth_p(&steer, &w);
                add_errs(&mut errs, &steer, &nav, qt, w.v, pt);
            }
        }
        StallRun {
            corrected_after: steer.corrected() - corrected_at_stall,
            skipped: steer.skipped(),
            ring_dropped: steer.ring_dropped(),
            longest_wait_us,
            slewed_stale,
            expired_steps,
            gap_slew_rads: gap_slew_rads.unwrap_or(0.0),
            errs,
            track: steer.tracking(),
        }
    }

    #[test]
    fn t13_after_a_stall_of_the_stream_the_corrections_resume_and_the_output_tracks_the_truth_as_without_one() {
        let t = Tuning::DEFAULT;
        let wanted = ((STALL_END_US - STALL_AT_US) / t.nav_predict_us) as u32;
        for (moving, rearm) in [(true, false), (false, true)] {
            let ctrl = stall_run(&t, moving, 0, rearm);
            assert_eq!((ctrl.skipped, ctrl.ring_dropped, ctrl.expired_steps), (0, 0, 0));
            for stall_us in [12_000u64, 50_000, 200_000] {
                let r = stall_run(&t, moving, stall_us, rearm);
                println!(
                    "t13 moving {moving} rearm {rearm} stall {stall_us} us: corrected after {} (no stall {}), skipped {}, ring dropped {}, longest wait {} us, slew at the gap {:.5} rad/s, steps past the hold {} of which slewing {}, tilt max {:.4} deg (no stall {:.4}), v max {:.4} m/s ({:.4}), p max {:.4} m ({:.4}), tracking att {:.5} rad vel {:.4} m/s pos {:.4} m",
                    r.corrected_after, ctrl.corrected_after, r.skipped, r.ring_dropped, r.longest_wait_us, r.gap_slew_rads, r.expired_steps, r.slewed_stale,
                    r.errs.tilt.m.to_degrees(), ctrl.errs.tilt.m.to_degrees(), r.errs.v.m, ctrl.errs.v.m, r.errs.p.m, ctrl.errs.p.m, r.track.att_rad, r.track.vel_mps, r.track.pos_m
                );
                assert!(r.corrected_after + (stall_us / t.nav_predict_us) as u32 + 12 >= ctrl.corrected_after && ctrl.corrected_after + 12 >= wanted, "corrections after the stall: {} against {}", r.corrected_after, ctrl.corrected_after);
                assert!(r.longest_wait_us <= stall_us + t.nav_gps_delay_us + 2 * t.nav_predict_us, "longest wait {}", r.longest_wait_us);
                assert!(r.skipped + 2 >= (stall_us.min(t.nav_gps_delay_us) / t.nav_predict_us) as u32 && r.skipped > 0 && r.ring_dropped == 0, "skipped {} ring dropped {}", r.skipped, r.ring_dropped);
                assert!(r.gap_slew_rads > 1e-3, "the stall must begin with a rate correction in force: {}", r.gap_slew_rads);
                assert_eq!(r.slewed_stale, 0, "a rate correction older than DT_CORR_MAX_S was applied");
                assert!(r.errs.tilt.m < 0.1_f64.to_radians() && r.errs.v.m < 0.05 && r.errs.p.m < 0.1, "tilt {} v {} p {}", r.errs.tilt.m, r.errs.v.m, r.errs.p.m);
                assert!(r.track.att_rad < 1e-3 && r.track.vel_mps < 0.01 && r.track.pos_m < 0.01, "tracking {:?}", r.track);
            }
            let long = stall_run(&t, moving, 200_000, rearm);
            assert!(long.expired_steps > 10, "the 200 ms stall must leave steps past the hold: {}", long.expired_steps);
        }
    }


    #[derive(Clone, Copy, Debug)]
    struct Rec {
        k: usize,
        src: u8,
        t_us: u64,
        tilt_step: f64,
        tilt_bound: f64,
        yaw_err: f64,
        yaw_bound: f64,
        dpsi: f64,
    }

    fn yaw64(q: [f32; 4]) -> f64 {
        let r = rotation_norm(&q);
        f64::from(r[1][0]).atan2(f64::from(r[0][0]))
    }

    fn wrap64(a: f64) -> f64 {
        let t = 2.0 * core::f64::consts::PI;
        a - t * (a / t).round()
    }

    fn watch(steer: &mut EskfSteer, s: &Sensors, k: usize, recs: &mut Vec<Rec>) -> NavState {
        let (live, q0, t0) = (steer.out.live, steer.out.nom.q_quat, steer.out.t_us);
        let nav = steer.update(s);
        if let (true, true, Some(r)) = (live, steer.out.live, steer.core().last_reset()) {
            let d = |q: [f32; 4]| crate::quat::down_in_body_norm(q).map(f64::from);
            let (d0, d1) = (d(q0), d(steer.out.nom.q_quat));
            let tilt_step = (0..3).map(|i| (d1[i] - d0[i]).powi(2)).sum::<f64>().sqrt();
            let dt = s.imu1.t_us.saturating_sub(t0).min(DT_MAX_US) as f64 * 1e-6;
            let n3 = |a: [f32; 3]| a.iter().map(|x| f64::from(*x).powi(2)).sum::<f64>().sqrt();
            let bound = (n3(s.imu1.reading.gyro_rads) + n3(steer.core().biases().bg_rads) + n3(steer.out.rate_corr)) * dt + 4e-6;
            let dpsi = 2.0 * f64::from(r.dq_quat[3]).atan2(f64::from(r.dq_quat[0]));
            let yaw_err = wrap64(yaw64(steer.out.nom.q_quat) - yaw64(q0) - dpsi);
            let src = steer.core().events().find(|e| [6, 8, 9].contains(&e.src) && e.ok == 1).map_or(255, |e| e.src);
            recs.push(Rec { k, src, t_us: s.imu1.t_us, tilt_step, tilt_bound: bound, yaw_err, yaw_bound: bound + 1e-5, dpsi });
        }
        nav
    }

    fn watch_all(t: &Tuning, st: &[Sensors], armed: impl Fn(&Sensors) -> bool) -> Vec<Rec> {
        let mut core = Eskf::new(t).unwrap();
        let mut steer = EskfSteer::new(&mut core, t).unwrap();
        let mut recs = Vec::new();
        for (k, s) in st.iter().enumerate() {
            steer.set_armed(armed(s));
            watch(&mut steer, s, k, &mut recs);
        }
        recs
    }

    fn rocking_stream(t: &Tuning, secs: f64) -> Vec<Sensors> {
        let mut w = World::new(t);
        let mut out = Vec::new();
        while (w.t_us() as f64) < secs * 1e6 {
            if w.t_us() >= 20_000_000 {
                w.mag_rot = 90.0_f64.to_radians();
            }
            out.push(rock_step(&mut w).0);
        }
        out
    }

    fn worst_ratio(recs: &[Rec]) -> (f64, f64) {
        recs.iter().fold((0.0, 0.0), |(a, b): (f64, f64), r| (a.max(r.tilt_step / r.tilt_bound), b.max(fabsf((r.yaw_err / r.yaw_bound) as f32) as f64)))
    }

    #[test]
    fn t4_no_tilt_step_across_yaw_alignment_resets_src9_c3_and_height_and_the_yaw_moves_by_the_reset() {
        let t = Tuning::DEFAULT;
        let a = watch_all(&t, &stream_yaw(&t, 100, 90.0_f64.to_radians()), |s| armed_but(s, 61_000_000, 70_000_000));
        let mut w = World::new(&t);
        w.yaw = 0.4;
        let b_stream: Vec<Sensors> = (0..45_000_000 / PERIOD_US)
            .map(|_| {
                w.mag_rot = if w.t_us() >= 30_000_000 { 90.0_f64.to_radians() } else { 0.0 };
                w.step()
            })
            .collect();
        let b = watch_all(&t, &b_stream, |_| false);
        for (name, recs) in [("A", &a), ("B", &b)] {
            for r in recs.iter() {
                println!("t4 {name}: step {} t {:.3} s src {} dpsi {:+.2} deg: tilt step {:.2e} (bound {:.2e}), yaw error {:+.2e} (bound {:.2e})", r.k, r.t_us as f64 * 1e-6, r.src, r.dpsi.to_degrees(), r.tilt_step, r.tilt_bound, r.yaw_err, r.yaw_bound);
            }
        }
        let count = |recs: &[Rec], src: u8| recs.iter().filter(|r| r.src == src).count();
        assert!(a.iter().any(|r| r.src == 8 && fabsf(r.dpsi.to_degrees() as f32) > 80.0), "a yaw alignment by about 90 deg");
        assert!(count(&a, 9) >= 2 && count(&a, 6) >= 1 && count(&a, 8) >= 2, "A: kinds {} {} {}", count(&a, 9), count(&a, 6), count(&a, 8));
        assert!(count(&b, 8) >= 2, "B: the alignment and the disarmed yaw reset");
        for r in a.iter().chain(&b) {
            assert!(r.tilt_step <= r.tilt_bound, "{r:?}");
            assert!(fabsf(r.yaw_err as f32) as f64 <= r.yaw_bound, "{r:?}");
        }
        let c_stream = rocking_stream(&t, 40.0);
        let c = watch_all(&t, &c_stream, |s| armed_but(s, 21_000_000, 28_000_000));
        let (tc, yc) = worst_ratio(&c);
        println!("t4 C (rocking): {} reset steps, worst tilt step / bound {tc:.3}, worst yaw error / bound {yc:.3}", c.len());
        assert!(c.iter().any(|r| r.src == 8 && fabsf(r.dpsi.to_degrees() as f32) > 45.0 && r.t_us > 20_000_000), "the yaw reset while rocking");
        assert!(tc <= 1.0 && yc <= 1.0);
        RESET_BODY_SIDE.set(true);
        let c2 = watch_all(&t, &c_stream, |s| armed_but(s, 21_000_000, 28_000_000));
        RESET_BODY_SIDE.set(false);
        let (tc2, _) = worst_ratio(&c2);
        println!("t4 control (delta on the body side): worst tilt step / bound {tc2:.1}");
        assert!(tc2 > 20.0, "the control must fail the test: {tc2}");
    }

    fn errors_after(t: &Tuning, st: &[Sensors], armed: impl Fn(&Sensors) -> bool, k0: usize, n: usize) -> (f32, f32, usize) {
        let mut core = Eskf::new(t).unwrap();
        let mut steer = EskfSteer::new(&mut core, t).unwrap();
        let (mut ev, mut ep, mut seen, mut last) = (0.0f32, 0.0f32, 0usize, 0u32);
        for (k, s) in st.iter().enumerate() {
            steer.set_armed(armed(s));
            steer.update(s);
            if k == k0 {
                last = steer.corrected();
            }
            if k > k0 && steer.corrected() > last && seen < n {
                last = steer.corrected();
                seen += 1;
                ev = ev.max(steer.tracking().vel_mps);
                ep = ep.max(steer.tracking().pos_m);
            }
        }
        (ev, ep, seen)
    }

    fn rest_stream(t: &Tuning, fault: bool, baro_off: bool) -> Vec<Sensors> {
        let mut w = World::new(t);
        if fault {
            w.fault = Fault::North(20_000_000, 3.0);
        }
        (0..32_000_000 / PERIOD_US)
            .map(|_| {
                let mut s = w.step();
                if let Some(b) = s.baro.as_mut().filter(|_| baro_off && w.t_us() >= 20_000_000) {
                    b.reading.pressure_pa = pressure_at(40.0 - w.p[2]);
                }
                s
            })
            .collect()
    }

    fn reset_after_20s(t: &Tuning, st: &[Sensors], moved: impl Fn(&crate::eskf::Reset) -> bool) -> (usize, crate::eskf::Reset) {
        let mut core = Eskf::new(t).unwrap();
        let mut steer = EskfSteer::new(&mut core, t).unwrap();
        for (k, s) in st.iter().enumerate() {
            steer.set_armed(armed_at(s));
            steer.update(s);
            if let Some(r) = steer.core().last_reset().filter(|r| s.imu1.t_us > 20_000_000 && moved(r)) {
                return (k, r);
            }
        }
        panic!("no such reset");
    }

    #[test]
    fn t5_reset_exactness_a_reset_leaves_no_tracking_error_and_a_ring_without_the_delta_shows_the_delta() {
        let t = Tuning::DEFAULT;
        let armed = |s: &Sensors| s.imu1.t_us >= 5_000_000;
        for (name, fault, baro_off, ne) in [("C3 (position N/E)", true, false, true), ("height reset (D)", false, true, false)] {
            let st = rest_stream(&t, fault, baro_off);
            let twin = rest_stream(&t, false, false);
            let (k0, r) = reset_after_20s(&t, &st, |r| if ne { r.dp_m[0] != 0.0 } else { r.dp_m[2] != 0.0 });
            let delta = if ne { norm3(&r.dp_m) } else { fabsf(r.dp_m[2]) };
            let dv = norm3(&r.dv_mps);
            let (ev_twin, ep_twin, n0) = errors_after(&t, &twin, armed, k0, 10);
            let (ev, ep, n1) = errors_after(&t, &st, armed, k0, 10);
            let tol = 16.0 * f32::EPSILON * delta.max(1.0);
            println!("t5 {name}: reset at step {k0}, delta {delta:.3} m, dv {dv:.2e}; next {n1} corrections: e_v {ev:.3e} (twin {ev_twin:.3e}), e_p {ep:.3e} (twin {ep_twin:.3e}); tolerance {tol:.2e} over the twin");
            assert!(n0 == 10 && n1 == 10 && delta > 2.0 && dv < 1e-3);
            assert!(ev <= ev_twin + tol && ep <= ep_twin + tol, "{name}");
            RESET_SKIP_RING.set(true);
            let (_, epc, _) = errors_after(&t, &st, armed, k0, 10);
            RESET_SKIP_RING.set(false);
            println!("t5 {name} control (no delta on the ring): e_p {epc:.3} against the delta {delta:.3}");
            assert!(fabsf(epc - delta) < 0.05 * delta && epc > 1000.0 * tol);
        }
    }

    fn vel_reset_case(t: &Tuning, st: &[Sensors], arm_from_us: u64) -> (usize, crate::eskf::Reset, u32, u32, f32, f32, u32) {
        let mut core = Eskf::new(t).unwrap();
        let mut steer = EskfSteer::new(&mut core, t).unwrap();
        let (mut at, mut noaid0, mut noaid1) = (None, 0, 0);
        let (mut ev, mut ep, mut seen, mut last) = (0.0f32, 0.0f32, 0u32, 0u32);
        for (k, s) in st.iter().enumerate() {
            steer.set_armed(s.imu1.t_us >= arm_from_us);
            steer.update(s);
            if at.is_none() && steer.core().stats().gps_resets == 1 {
                at = Some((k, steer.core().last_reset().unwrap()));
                noaid0 = steer.core().stats().noaid;
                last = steer.corrected();
            }
            if let Some((k0, _)) = at {
                if k > k0 && k <= k0 + 90 {
                    noaid1 = steer.core().stats().noaid;
                }
                if k > k0 && steer.corrected() > last && seen < 10 {
                    last = steer.corrected();
                    seen += 1;
                    ev = ev.max(steer.tracking().vel_mps);
                    ep = ep.max(steer.tracking().pos_m);
                }
            }
        }
        let (k0, r) = at.expect("a GNSS reset");
        (k0, r, noaid1 - noaid0, steer.core().stats().noaid_dropped, ev, ep, steer.reset_older())
    }

    #[test]
    fn t5_reset_exactness_with_a_velocity_part_the_position_follows_dv_times_the_time_since_the_reset() {
        let t = Tuning { nav_gps_delay_us: LC76G_GPS_DELAY_US, ..Tuning::DEFAULT };
        let st = stream(&t, 12);
        let (k0, r, fused_after, dropped, ev, ep, older) = vel_reset_case(&t, &st, 5_000_000);
        let (ev_twin, ep_twin, _) = errors_after(&t, &st, |_| false, k0, 10);
        let (dv, dp) = (norm3(&r.dv_mps), norm3(&r.dp_m));
        let tol = 16.0 * f32::EPSILON * dp.max(30.0);
        println!("t5 GNSS reset with velocity: step {k0}, dv {dv:.3} m/s, dp {dp:.3} m; no-aid scalars dropped {dropped}, fused in the next 90 steps {fused_after}; next 10 corrections: e_v {ev:.3e} (twin {ev_twin:.3e}), e_p {ep:.3e} (twin {ep_twin:.3e}); tolerance {tol:.2e} over the twin; ring entries older than the reset {older}");
        assert!(dv > 1.5 && older == 0 && dropped == 1 && fused_after == 0);
        assert!(ev <= ev_twin + tol && ep <= ep_twin + tol);
        RESET_NO_DV_TERM.set(true);
        let (_, _, _, _, evo, epo, _) = vel_reset_case(&t, &st, 5_000_000);
        RESET_NO_DV_TERM.set(false);
        println!("t5 GNSS reset with velocity, control (old rule): e_v {evo:.3e}, e_p {epo:.3} m (|dv| x D = {:.3} m)", dv * t.nav_gps_delay_us as f32 * 1e-6);
        assert!(epo > 0.1 && epo > 1000.0 * tol && evo <= ev_twin + tol);
    }

    fn outputs(t: &Tuning, st: &[Sensors], arm_from_us: u64) -> (Vec<([f32; 3], [f32; 3])>, Option<(usize, crate::eskf::Reset, u64, u64)>) {
        let mut core = Eskf::new(t).unwrap();
        let mut steer = EskfSteer::new(&mut core, t).unwrap();
        let (mut out, mut at) = (Vec::new(), None);
        for (k, s) in st.iter().enumerate() {
            steer.set_armed(s.imu1.t_us >= arm_from_us);
            let t_prev = steer.out.t_us;
            let n = steer.update(s);
            out.push((n.position_m, n.velocity_mps));
            if at.is_none() && steer.core().stats().gps_resets == 1 {
                at = Some((k, steer.core().last_reset().unwrap(), steer.core().horizon_us().unwrap(), t_prev));
            }
        }
        (out, at)
    }

    #[test]
    fn t5c_the_output_steps_by_the_exact_delta_at_the_reset_step_and_follows_the_twin_plus_the_delta_trajectory() {
        let t = Tuning::DEFAULT;
        let st = stream(&t, 12);
        let (a, at) = outputs(&t, &st, 5_000_000);
        let (twin, _) = outputs(&t, &st, u64::MAX);
        let (k0, r, t_r, t_prev) = at.expect("a GNSS reset");
        assert!(norm3(&r.dv_mps) > 1.5);
        let now = st[k0].imu1.t_us;
        let dt = (now - t_prev) as f32 * 1e-6;
        let (p0, v0) = a[k0 - 1];
        let before = (t_prev as i64 - t_r as i64) as f32 * 1e-6;
        let step_p: [f32; 3] = core::array::from_fn(|i| r.dp_m[i] + r.dv_mps[i] * before + (v0[i] + r.dv_mps[i]) * dt);
        let step_v: [f32; 3] = core::array::from_fn(|i| r.dv_mps[i]);
        let tol_p = 16.0 * f32::EPSILON * 30.0;
        let tol_v = 16.0 * f32::EPSILON * 3.0;
        let (mut ep, mut ev) = (0.0f32, 0.0f32);
        for i in 0..3 {
            ep = ep.max(fabsf(a[k0].0[i] - p0[i] - step_p[i]));
            ev = ev.max(fabsf(a[k0].1[i] - v0[i] - step_v[i]));
        }
        println!("t5c: step {k0}: position step {:?} expected {:?} (worst difference {ep:.2e}, tolerance {tol_p:.2e}); velocity worst difference {ev:.2e} (tolerance {tol_v:.2e})", [0, 1, 2].map(|i| a[k0].0[i] - p0[i]), step_p);
        assert!(ep <= tol_p && ev <= tol_v);
        let tol_w = 64.0 * f32::EPSILON * 30.0;
        let mut worst = (0.0f32, 0.0f32);
        for k in k0..k0 + 150 {
            let age = (st[k].imu1.t_us as i64 - t_r as i64) as f32 * 1e-6;
            for i in 0..3 {
                let want_p = twin[k].0[i] + r.dp_m[i] + r.dv_mps[i] * age;
                let want_v = twin[k].1[i] + r.dv_mps[i];
                worst.0 = worst.0.max(fabsf(a[k].0[i] - want_p));
                worst.1 = worst.1.max(fabsf(a[k].1[i] - want_v));
            }
        }
        println!("t5c: next 150 steps: worst |output - (twin + delta trajectory)| position {:.2e} m (tolerance {tol_w:.2e}), velocity {:.2e} m/s", worst.0, worst.1);
        assert!(worst.0 <= tol_w && worst.1 <= tol_w);
    }

    fn att_errors(t: &Tuning, st: &[Sensors], inject: f32, at: usize, from: usize, to: usize) -> (Vec<(usize, [f64; 3])>, Option<crate::eskf::Reset>) {
        let mut core = Eskf::new(t).unwrap();
        let mut steer = EskfSteer::new(&mut core, t).unwrap();
        let (mut v, mut reset) = (Vec::new(), None);
        for (k, s) in st.iter().enumerate().take(to) {
            steer.set_armed(armed_but(s, 21_000_000, 28_000_000));
            if k == at && inject != 0.0 {
                steer.inject_tilt(inject);
            }
            let front = steer.out.buf.front();
            steer.update(s);
            if let (Some(sn), Some(f)) = (steer.core().snapshot(), front) {
                if k >= from {
                    v.push((k, err_vec(sn.q_quat, f.q)));
                }
            }
            if k >= from && steer.core().stats().yaw_resets > 0 && reset.is_none() {
                reset = steer.core().last_reset();
            }
        }
        (v, reset)
    }

    #[test]
    fn t5d_the_rate_correction_is_rotated_by_a_yaw_reset_and_the_tracking_continues_on_the_new_axis() {
        let t = Tuning { nav_gps_delay_us: LC76G_GPS_DELAY_US, ..Tuning::DEFAULT };
        let st = rocking_stream(&t, 40.0);
        let recs = watch_all(&t, &st, |s| armed_but(s, 21_000_000, 28_000_000));
        let rr = recs.iter().find(|r| r.src == 8 && r.t_us > 20_000_000).expect("a yaw reset while rocking");
        let k_r = rr.k;
        let theta = 0.05f32;
        let (x, reset) = att_errors(&t, &st, theta, k_r - 800, k_r - 20, k_r + 400);
        let (y, _) = att_errors(&t, &st, 0.0, 0, k_r - 20, k_r + 400);
        let r = reset.expect("the reset");
        let d: Vec<(usize, [f64; 3])> = x.iter().zip(&y).map(|(a, b)| (a.0, [a.1[0] - b.1[0], a.1[1] - b.1[1], a.1[2] - b.1[2]])).collect();
        assert!(x.iter().zip(&y).all(|(a, b)| a.0 == b.0));
        let pre = d.iter().rev().find(|(k, _)| *k <= k_r).unwrap();
        let post = d.iter().find(|(k, _)| *k > k_r + 360).unwrap();
        let m = rotation_norm(&r.dq_quat);
        let rot = |v: [f64; 3]| -> [f64; 3] { core::array::from_fn(|i| (0..3).map(|j| f64::from(m[i][j]) * v[j]).sum()) };
        let n = |v: [f64; 3]| (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        let ang = |a: [f64; 3], b: [f64; 3]| ((a[0] * b[0] + a[1] * b[1] + a[2] * b[2]) / (n(a) * n(b))).clamp(-1.0, 1.0).acos().to_degrees();
        let want = rot(pre.1);
        let (a_rot, a_raw) = (ang(post.1, want), ang(post.1, pre.1));
        println!("t5d: yaw reset at step {k_r} (dpsi {:+.1} deg); offset's error vector before |{:.4}| after |{:.4}| rad; direction against the rotated one {a_rot:.3} deg, against the unrotated one {a_raw:.1} deg", rr.dpsi.to_degrees(), n(pre.1), n(post.1));
        assert!(n(pre.1) > 0.04 && n(post.1) < n(pre.1));
        assert!(a_raw > 60.0, "the reset must turn the error vector: {a_raw}");
        assert!(a_rot < 0.15, "rotated direction {a_rot} deg");
    }

    #[test]
    fn t5b_the_flags_of_the_fields_a_reset_moved_are_false_for_exactly_that_step() {
        let t = Tuning::DEFAULT;
        let st = stream(&t, 100);
        let mut core = Eskf::new(&t).unwrap();
        let mut bare = Eskf::new(&t).unwrap();
        let mut steer = EskfSteer::new(&mut core, &t).unwrap();
        let (mut differ, mut kinds) = (Vec::new(), [0usize; 3]);
        for (k, s) in st.iter().enumerate() {
            steer.set_armed(armed_but(s, 61_000_000, 70_000_000));
            bare.set_armed(armed_but(s, 61_000_000, 70_000_000));
            let live = steer.out.live;
            let (n, b) = (steer.update(s), bare.update(s));
            let r = bare.last_reset().filter(|_| live && steer.out.live);
            let (ov, bv) = (n.valid, b.valid);
            let mut want = bv;
            if let Some(r) = r {
                if r.dv_mps[2] != 0.0 || r.dp_m[2] != 0.0 {
                    want.velocity_d = false;
                    want.position_d = false;
                    kinds[0] += 1;
                }
                if r.dv_mps[0] != 0.0 || r.dv_mps[1] != 0.0 || r.dp_m[0] != 0.0 || r.dp_m[1] != 0.0 {
                    want.velocity_ne = false;
                    want.position_ne = false;
                    kinds[1] += 1;
                }
                if r.dq_quat[3] != 0.0 {
                    want.heading = false;
                    kinds[2] += 1;
                }
            }
            assert_eq!(ov, want, "step {k}");
            if ov != bv {
                differ.push(k);
            }
        }
        println!("t5b: steps whose flags differ from the core's: {differ:?}; D resets {}, NE resets {}, yaw resets {}", kinds[0], kinds[1], kinds[2]);
        assert!(differ.windows(2).all(|w| w[1] > w[0] + 1), "a field was false for two steps in a row");
        assert!(kinds.iter().all(|k| *k >= 1) && differ.len() >= 4);
    }

    #[test]
    fn t5b_p2_after_a_gnss_outage_longer_than_the_timeout_the_reset_step_drops_the_ne_flags_and_the_output_steps_by_the_exact_delta() {
        let t = Tuning::DEFAULT;
        let mut w = World::new(&t);
        w.yaw = 0.4;
        w.v = [2.0, 0.5, 0.0];
        w.gps_vel = true;
        w.fault = Fault::Gone(25_000_000, 33_000_000);
        let mut st = Vec::new();
        while w.t_us() < 45_000_000 {
            st.push(w.step());
        }
        let mut core = Eskf::new(&t).unwrap();
        let mut bare = Eskf::new(&t).unwrap();
        let mut steer = EskfSteer::new(&mut core, &t).unwrap();
        let (mut prev, mut prev2, mut dropped_at, mut at) = (None::<([f32; 3], [f32; 3])>, None::<[f32; 3]>, None, None);
        let (mut ne_false_steps, mut resets_after) = (0usize, 0usize);
        for (k, s) in st.iter().enumerate() {
            steer.set_armed(armed_at(s));
            bare.set_armed(armed_at(s));
            let t_prev = steer.out.t_us;
            let live = steer.out.live;
            let (n, b) = (steer.update(s), bare.update(s));
            if s.imu1.t_us > 25_000_000 && dropped_at.is_none() && !b.valid.position_ne {
                dropped_at = Some(k);
            }
            let reset_now = s.imu1.t_us > 30_000_000 && bare.last_reset().is_some() && bare.stats().gps_resets > 1 && at.is_none();
            if reset_now {
                let r = bare.last_reset().unwrap();
                at = Some(k);
                assert!(live && steer.out.live);
                assert!(b.valid.position_ne && b.valid.velocity_ne && !n.valid.position_ne && !n.valid.velocity_ne, "step {k}: core {:?} output {:?}", b.valid, n.valid);
                let (p0, v0) = prev.unwrap();
                let dv_ord: [f32; 3] = core::array::from_fn(|i| v0[i] - prev2.unwrap()[i]);
                let t_r = steer.core().horizon_us().unwrap();
                let dt = (s.imu1.t_us - t_prev) as f32 * 1e-6;
                let before = (t_prev as i64 - t_r as i64) as f32 * 1e-6;
                let step_p: [f32; 3] = core::array::from_fn(|i| r.dp_m[i] + r.dv_mps[i] * before + (v0[i] + r.dv_mps[i]) * dt);
                let tol_p = 16.0 * f32::EPSILON * 30.0;
                let tol_v = 16.0 * f32::EPSILON * 3.0;
                let (mut ep, mut ev) = (0.0f32, 0.0f32);
                for i in 0..3 {
                    ep = ep.max(fabsf(n.position_m[i] - p0[i] - step_p[i]));
                    ev = ev.max(fabsf(n.velocity_mps[i] - v0[i] - r.dv_mps[i] - dv_ord[i]));
                }
                println!("t5b P-2: outage reset at step {k} (t {} us), dp {:?}, dv {:?}; exact-delta difference position {ep:.2e} (tol {tol_p:.2e}) velocity {ev:.2e} (tol {tol_v:.2e}); core NE flags dropped at step {dropped_at:?}", s.imu1.t_us, r.dp_m, r.dv_mps);
                assert!(norm3(&r.dp_m) > 3.0, "the outage moved the hold position away: {:?}", r.dp_m);
                assert!(ep <= tol_p && ev <= tol_v);
            } else if let Some(kr) = at {
                if k == kr + 1 {
                    assert!(n.valid.position_ne && n.valid.velocity_ne, "NE flags back one step after the reset");
                }
                if k > kr {
                    resets_after += usize::from(bare.last_reset().is_some());
                }
            } else if s.imu1.t_us > 30_000_000 {
                ne_false_steps += usize::from(!n.valid.position_ne);
            }
            prev2 = prev.map(|p| p.1);
            prev = Some((n.position_m, n.velocity_mps));
        }
        let kr = at.expect("a Src 9 reset after the outage");
        assert!(dropped_at.is_some_and(|d| d < kr), "NE flags false from the timeout to the reset");
        assert!(ne_false_steps > 0 && resets_after == 0, "no second reset after it: {resets_after}");
    }

    #[test]
    fn t8_a_non_finite_core_state_drops_tilt_the_same_step_keeps_the_output_finite_and_the_next_alignment_recopies() {
        let t = Tuning::DEFAULT;
        let st = stream(&t, 20);
        let mut core = Eskf::new(&t).unwrap();
        let mut steer = EskfSteer::new(&mut core, &t).unwrap();
        let poke = st.iter().position(|s| s.imu1.t_us >= 10_000_000).unwrap();
        let (mut dropped, mut back) = (None, None);
        for (k, s) in st.iter().enumerate() {
            steer.set_armed(armed_at(s));
            if k == poke {
                assert!(steer.out.live && steer.corrected() > 100);
                crate::eskf::tests::poison(steer.core);
            }
            let nav = steer.update(s);
            assert!(nav.attitude_quat.iter().chain(&nav.rates_rads).chain(&nav.velocity_mps).chain(&nav.position_m).all(|v| v.is_finite()), "step {k}");
            if k == poke {
                assert!(!nav.valid.tilt && !steer.out.live, "tilt must drop in the step of the re-initialisation");
                dropped = Some(k);
            }
            if k > poke && back.is_none() && nav.valid.tilt {
                let NominalState { q_quat: q, v_mps: v, p_m: p } = steer.core().nominal();
                assert!(steer.out.live && steer.out.buf.len == 0 && steer.out.rate_corr == [0.0; 3]);
                assert_eq!((steer.out.nom.q_quat, steer.out.nom.v_mps, steer.out.nom.p_m), (q, v, p));
                assert_eq!(nav.velocity_mps, v);
                back = Some(k);
            }
        }
        println!("t8: tilt dropped at step {dropped:?}, back at step {back:?} ({} steps later); reinits {}", back.unwrap() - poke, steer.core().stats().reinits);
        assert_eq!(steer.core().stats().reinits, 1);
        assert!(back.unwrap() > poke);
    }

    fn drop_step(t: &Tuning, st: &[Sensors], from: usize, f: impl Fn(&NavState) -> bool) -> (usize, usize) {
        let mut core = Eskf::new(t).unwrap();
        let mut bare = Eskf::new(t).unwrap();
        let mut steer = EskfSteer::new(&mut core, t).unwrap();
        let (mut a, mut b) = (None, None);
        for (k, s) in st.iter().enumerate() {
            steer.set_armed(armed_at(s));
            bare.set_armed(armed_at(s));
            let (n, m) = (steer.update(s), bare.update(s));
            if k >= from {
                if a.is_none() && !f(&n) {
                    a = Some(k);
                }
                if b.is_none() && !f(&m) {
                    b = Some(k);
                }
            }
        }
        (a.expect("the flag never dropped"), b.expect("the core's flag never dropped"))
    }

    #[test]
    fn t9_loss_latency_the_flags_drop_the_timeout_plus_the_horizon_delay_after_the_last_measurement() {
        let t = Tuning::DEFAULT;
        let st = stream(&t, 60);
        let cut = st.iter().position(|s| s.imu1.t_us >= 30_000_000).unwrap();
        let step = PERIOD_US;
        let d = t.nav_gps_delay_us;
        let mut no_baro = st.clone();
        let last_baro = no_baro[..cut].iter().rev().find_map(|s| s.baro.map(|b| b.t_us)).unwrap();
        for s in &mut no_baro[cut..] {
            s.baro = None;
        }
        let (a, b) = drop_step(&t, &no_baro, cut, |n| n.valid.velocity_d && n.valid.position_d);
        let t_drop = no_baro[a].imu1.t_us;
        let want = last_baro - t.nav_baro_delay_us + t.nav_aid_timeout_us + d;
        println!("t9 barometer: last sample {last_baro} us; flags dropped at {t_drop} us = last + {:.4} s (timeout + delay - baro delay = {:.4} s); wrapper step {a}, bare core step {b}", (t_drop - last_baro) as f64 * 1e-6, (want - last_baro) as f64 * 1e-6);
        assert_eq!(a, b, "the wrapper's flag drops in the core's step");
        assert!(t_drop + step >= want && t_drop <= want + 3 * step, "dropped at {t_drop}, expected {want}");
        let mut no_gps = st.clone();
        let last_gps = no_gps[..cut].iter().rev().find_map(|s| s.gnss.map(|g| g.t_us)).unwrap();
        for s in &mut no_gps[cut..] {
            s.gnss = None;
        }
        let (a, b) = drop_step(&t, &no_gps, cut, |n| n.valid.velocity_ne && n.valid.position_ne);
        let t_drop = no_gps[a].imu1.t_us;
        let want = last_gps + t.nav_aid_timeout_us;
        println!("t9 GNSS: last epoch {last_gps} us; flags dropped at {t_drop} us = last + {:.4} s (timeout = {:.4} s; = timeout + delay after the measurement time); wrapper step {a}, bare core step {b}", (t_drop - last_gps) as f64 * 1e-6, t.nav_aid_timeout_us as f64 * 1e-6);
        assert_eq!(a, b);
        assert!(t_drop + step >= want && t_drop <= want + 6 * step, "dropped at {t_drop}, expected {want}");
    }

    #[test]
    fn t11_i2_the_core_does_at_most_one_job_and_the_wrapper_one_correction_per_step() {
        let t = Tuning::DEFAULT;
        let st = stream(&t, 100);
        let mut core = Eskf::new(&t).unwrap();
        let mut steer = EskfSteer::new(&mut core, &t).unwrap();
        let (mut worst, mut steps_with) = (0u32, 0usize);
        for s in &st {
            steer.set_armed(armed_at(s));
            let c0 = steer.corrected();
            steer.update(s);
            let n = steer.corrected() - c0;
            worst = worst.max(n);
            steps_with += usize::from(n == 1);
        }
        let jobs = steer.core().stats().max_jobs_per_step;
        println!("t11: max jobs per step {jobs}, max corrections per step {worst}, steps with a correction {steps_with}");
        assert!(jobs <= 1 && worst == 1 && steps_with > 5_000);
    }

    fn mix_stream(t: &Tuning, secs: u64) -> Vec<Sensors> {
        let mut w = World::new(t);
        w.yaw = 0.4;
        w.v = [2.0, 0.5, 0.0];
        w.gps_vel = true;
        let sigma = (f64::from(w.std_mm) * 1e-3).max(f64::from(t.nav_gps_pos_sigma_min_m));
        let mut out = Vec::new();
        while w.t_us() < secs * 1_000_000 {
            let ts = w.t_us() as f64 * 1e-6;
            w.a[2] = if (10.0..12.0).contains(&ts) {
                -1.0
            } else if (20.0..24.0).contains(&ts) {
                1.0
            } else if (30.0..32.0).contains(&ts) {
                -1.0
            } else {
                0.0
            };
            if w.t_us() >= 25_000_000 && w.fault == Fault::None {
                w.fault = Fault::North(w.t_us(), 10.0 * sigma);
            }
            let mut s = w.step();
            if let Some(b) = s.baro.as_mut().filter(|_| w.t_us() >= 36_000_000) {
                b.reading.pressure_pa = pressure_at(40.0 - w.p[2]);
            }
            out.push(s);
        }
        out
    }

    fn zero_delay(t: &Tuning) -> EskfZ {
        EskfZ::with_aiding(t, crate::eskf::Aiding::ImuBaro).unwrap()
    }

    fn nonvertical_bits(n: &NavState) -> Vec<u32> {
        let mut b: Vec<u32> = std::vec![n.t_us as u32, (n.t_us >> 32) as u32];
        b.extend(n.attitude_quat.iter().chain(&n.rates_rads).chain(&n.velocity_mps[..2]).chain(&n.position_m[..2]).map(|x| x.to_bits()));
        let v = n.valid;
        b.extend([v.tilt, v.heading, v.rates, v.velocity_ne, v.position_ne].map(u32::from));
        let s = n.sigma.unwrap();
        b.extend([s.tilt_rad, s.heading_rad, s.velocity_ne_mps, s.position_ne_m].map(f32::to_bits));
        b
    }

    #[test]
    fn m1_the_mix_equals_an_output_predictor_twin_off_the_vertical_and_a_zero_delay_twin_on_it() {
        let t = Tuning::DEFAULT;
        let st = mix_stream(&t, 45);
        let (mut core, mut vz) = (Eskf::new(&t).unwrap(), zero_delay(&t));
        let mut mix = SteerMix::new(EskfSteer::new(&mut core, &t).unwrap(), &mut vz);
        let mut core_b = Eskf::new(&t).unwrap();
        let mut bare_h = EskfSteer::new(&mut core_b, &t).unwrap();
        let mut bare_z = zero_delay(&t);
        let (mut h_vs_z, mut moved_steps, mut rule_mattered, mut valid_steps) = (0usize, 0usize, 0usize, 0usize);
        let (mut vd_min, mut vd_max, mut d_min, mut d_max, mut worst) = (f32::MAX, f32::MIN, f32::MAX, f32::MIN, 0.0f32);
        for (k, s) in st.iter().enumerate() {
            let armed = armed_at(s);
            mix.set_armed(armed);
            bare_h.set_armed(armed);
            bare_z.set_armed(armed);
            let m = mix.update(s);
            let h = bare_h.update(s);
            let z = bare_z.update(s);
            assert_eq!(nonvertical_bits(&m), nonvertical_bits(&h), "step {k}");
            assert_eq!(m.position_m[2].to_bits(), z.position_m[2].to_bits(), "step {k}: D");
            assert_eq!(m.velocity_mps[2].to_bits(), z.velocity_mps[2].to_bits(), "step {k}: v_D");
            let (ms, zs) = (m.sigma.unwrap(), z.sigma.unwrap());
            assert_eq!(ms.position_d_m.to_bits(), zs.position_d_m.to_bits(), "step {k}: sigma D");
            assert_eq!(ms.velocity_d_mps.to_bits(), zs.velocity_d_mps.to_bits(), "step {k}: sigma v_D");
            let vmoved = bare_z.last_reset().is_some_and(|r| r.dp_m[2] != 0.0 || r.dv_mps[2] != 0.0);
            assert_eq!(m.valid.position_d, z.valid.position_d && !vmoved, "step {k}: flag D");
            assert_eq!(m.valid.velocity_d, z.valid.velocity_d && !vmoved, "step {k}: flag v_D");
            moved_steps += usize::from(vmoved);
            rule_mattered += usize::from(vmoved && z.valid.position_d && z.valid.velocity_d);
            valid_steps += usize::from(m.valid.position_d && m.valid.velocity_d);
            h_vs_z += usize::from(h.position_m[2].to_bits() != z.position_m[2].to_bits());
            if m.valid.position_d {
                (vd_min, vd_max) = (vd_min.min(m.velocity_mps[2]), vd_max.max(m.velocity_mps[2]));
                (d_min, d_max) = (d_min.min(m.position_m[2]), d_max.max(m.position_m[2]));
                worst = worst.max(fabsf(m.position_m[2] - h.position_m[2]));
            }
        }
        println!(
            "m1: {} steps; D {d_min:.2} .. {d_max:.2} m, vD {vd_min:.2} .. {vd_max:.2} m/s; flags true in {valid_steps} steps; ESKF2 reset moved D or vD in {moved_steps} step(s), of which {rule_mattered} with ESKF2's own flags true; the output's D differs from ESKF2's in {h_vs_z} steps, by up to {worst:.4} m",
            st.len()
        );
        assert!(vd_min < -1.9 && vd_max > 1.9 && d_max - d_min > 10.0, "the manoeuvre must be flown: {vd_min} {vd_max} {d_min} {d_max}");
        assert!(moved_steps >= 1 && rule_mattered >= 1, "the vmoved rule must matter in this stream");
        assert!(h_vs_z > 1_000 && worst > 1e-4, "taking D from the output predictor must be visible: {h_vs_z}, {worst}");
    }


    #[test]
    fn v8_with_veld_on_the_mix_and_its_core_equal_the_mix_with_it_off_off_the_vertical() {
        let t = Tuning::DEFAULT;
        let st = mix_stream(&t, 45);
        let (mut core_a, mut vz_a) = (Eskf::new(&t).unwrap(), EskfZ::with_gps_vd(&t).unwrap());
        assert!(!core_a.gps_vd() && vz_a.gps_vd());
        let mut on = SteerMix::new(EskfSteer::new(&mut core_a, &t).unwrap(), &mut vz_a);
        let (mut core_b, mut vz_b) = (Eskf::new(&t).unwrap(), zero_delay(&t));
        let mut off = SteerMix::new(EskfSteer::new(&mut core_b, &t).unwrap(), &mut vz_b);
        let mut differ = 0usize;
        for (k, s) in st.iter().enumerate() {
            let armed = armed_at(s);
            on.set_armed(armed);
            off.set_armed(armed);
            let (m, o) = (on.update(s), off.update(s));
            assert_eq!(nonvertical_bits(&m), nonvertical_bits(&o), "step {k}");
            assert!(on.steer().core().events().eq(off.steer().core().events()), "step {k}");
            assert_eq!(on.steer().core().nominal(), off.steer().core().nominal(), "step {k}");
            differ += usize::from(m.position_m[2] != o.position_m[2] || m.velocity_mps[2] != o.velocity_mps[2]);
        }
        assert_eq!(on.steer().core().stats(), off.steer().core().stats());
        let vs = on.vert().stats();
        println!("v8: {} steps: non-vertical fields and the ESKF3 core bit-identical with VelD on and off; VelD fused {} gated {}; D or vD differ in {differ} steps (control)", st.len(), vs.gps_vd_fused, vs.gps_vd_gated);
        assert!(vs.gps_vd_fused > 100 && differ > 1_000, "the control: VelD must change the vertical fields");
    }

    #[test]
    fn v10_with_veld_on_the_mix_still_takes_only_the_vertical_from_eskf2() {
        let t = Tuning::DEFAULT;
        let st = mix_stream(&t, 45);
        let (mut core, mut vz) = (Eskf::new(&t).unwrap(), EskfZ::with_gps_vd(&t).unwrap());
        let mut mix = SteerMix::new(EskfSteer::new(&mut core, &t).unwrap(), &mut vz);
        let mut core_b = Eskf::new(&t).unwrap();
        let mut bare_h = EskfSteer::new(&mut core_b, &t).unwrap();
        let mut bare_z = EskfZ::with_gps_vd(&t).unwrap();
        let (mut h_vs_z, mut moved_steps) = (0usize, 0usize);
        for (k, s) in st.iter().enumerate() {
            let armed = armed_at(s);
            mix.set_armed(armed);
            bare_h.set_armed(armed);
            bare_z.set_armed(armed);
            let (m, h, z) = (mix.update(s), bare_h.update(s), bare_z.update(s));
            assert_eq!(nonvertical_bits(&m), nonvertical_bits(&h), "step {k}");
            assert_eq!(m.position_m[2].to_bits(), z.position_m[2].to_bits(), "step {k}: D");
            assert_eq!(m.velocity_mps[2].to_bits(), z.velocity_mps[2].to_bits(), "step {k}: v_D");
            let (ms, zs) = (m.sigma.unwrap(), z.sigma.unwrap());
            assert_eq!(ms.position_d_m.to_bits(), zs.position_d_m.to_bits(), "step {k}: sigma D");
            assert_eq!(ms.velocity_d_mps.to_bits(), zs.velocity_d_mps.to_bits(), "step {k}: sigma v_D");
            let vmoved = bare_z.last_reset().is_some_and(|r| r.dp_m[2] != 0.0 || r.dv_mps[2] != 0.0);
            assert_eq!(m.valid.position_d, z.valid.position_d && !vmoved, "step {k}: flag D");
            assert_eq!(m.valid.velocity_d, z.valid.velocity_d && !vmoved, "step {k}: flag v_D");
            moved_steps += usize::from(vmoved);
            h_vs_z += usize::from(h.position_m[2].to_bits() != z.position_m[2].to_bits());
        }
        let vs = bare_z.stats();
        println!("v10: {} steps; VelD fused {} gated {}; ESKF2 reset moved D or vD in {moved_steps} step(s); the output's D differs from ESKF2's in {h_vs_z} steps (control)", st.len(), vs.gps_vd_fused, vs.gps_vd_gated);
        assert!(vs.gps_vd_fused > 100 && moved_steps >= 1);
        assert!(h_vs_z > 1_000, "the control: taking D from the output predictor must be visible: {h_vs_z}");
    }

    #[test]
    fn size_of_the_mix() {
        println!("size_of SteerMix {} EskfSteer {} EskfZ {} Eskf {}", size_of::<SteerMix>(), size_of::<EskfSteer>(), size_of::<EskfZ>(), size_of::<Eskf>());
    }

    #[test]
    fn the_gyro_rates_are_the_raw_gyro_less_the_bias_unfiltered_none_on_a_non_finite_sample_and_the_mix_forwards_them() {
        let t = Tuning::DEFAULT;
        let st = mix_stream(&t, 45);
        let (mut core, mut vz) = (Eskf::new(&t).unwrap(), zero_delay(&t));
        let mut mix = SteerMix::new(EskfSteer::new(&mut core, &t).unwrap(), &mut vz);
        assert_eq!(mix.gyro_rates(), None);
        let (mut differ, mut biased) = (0usize, 0usize);
        for (k, s) in st.iter().enumerate() {
            let mut s = *s;
            let ph = k as f32 * PERIOD_US as f32 * 1e-6;
            s.imu1.reading.gyro_rads[0] += 0.05 * sinf(2.0 * PI * 310.0 * ph);
            mix.set_armed(armed_at(&s));
            let nav = mix.update(&s);
            let bg = mix.steer().core().biases().bg_rads;
            let want: [f32; 3] = core::array::from_fn(|i| s.imu1.reading.gyro_rads[i] - bg[i]);
            let got = mix.gyro_rates().unwrap();
            assert_eq!(got.rates_rads.map(f32::to_bits), want.map(f32::to_bits), "step {k}");
            assert_eq!(mix.gyro_rates(), mix.steer().gyro_rates());
            differ += usize::from(got.rates_rads[0] != nav.rates_rads[0]);
            biased += usize::from(bg.iter().any(|b| *b != 0.0));
        }
        assert!(differ * 10 > st.len() * 9, "negative control: the gyro rates must not be the filtered nav rates, {differ} of {} differ", st.len());
        assert!(biased * 2 > st.len(), "the bias must be learnt for the test to show its subtraction, {biased} of {}", st.len());
        let mut bad = st[st.len() - 1];
        bad.imu1.reading.gyro_rads[1] = f32::NAN;
        bad.imu1.t_us += PERIOD_US;
        mix.update(&bad);
        assert_eq!(mix.gyro_rates(), None);
    }
}
