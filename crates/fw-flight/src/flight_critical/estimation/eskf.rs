#![allow(clippy::indexing_slicing, clippy::needless_range_loop, reason = "fixed-size filter arrays indexed by constants and bounded loops")]

use crate::eskf_n0::{
    self as n0, ACCEL_BIAS, ATT, Cov, GYRO_BIAS, N, Noise, Nominal, POS, VEL, rotation_norm,
};
use crate::gnc::{Estimator, GeoPoint, NavSigma, NavState, Sensors, Valid};
use crate::mahony::{ACCEL_MAX_G, ACCEL_MIN_G, DT_MAX_US};
use crate::mahony_baro::isa_height_m;
use crate::quat::pt1_any;
use crate::tuning::Tuning;
use core::f32::consts::PI;
use fw_core::calib::GRAVITY_MPS2;
use fw_core::sample::{GnssSample, MagExpected};
use libm::{atan2f, cosf, fabsf, sinf, sqrtf};

pub const RING: usize = 402;
pub const WGS84_A_M: f32 = 6_378_137.0;
pub const WGS84_FLATTENING_RATIO: f32 = 1.0 / 298.257_23;
pub const SPD_SPAN_US: u64 = 1_000_000;
const FIX_HIST: usize = 12;
const BARO_RATE_HZ: u64 = 50;
const MAG_RATE_HZ: u64 = 100;
pub const BARO_WAIT: usize = (Tuning::DEFAULT.nav_buffer_us * BARO_RATE_HZ).div_ceil(1_000_000) as usize;
pub const MAG_WAIT: usize = (Tuning::DEFAULT.nav_buffer_us * MAG_RATE_HZ).div_ceil(1_000_000) as usize;
pub const VD_RING: usize = (Tuning::DEFAULT.nav_buffer_us / Tuning::DEFAULT.nav_predict_us + 1) as usize;
const E7_TURN: i64 = 3_600_000_000;

pub fn ned_from_geo_m(origin: &GeoPoint, point: &GeoPoint) -> [f32; 3] {
    let e2 = WGS84_FLATTENING_RATIO * (2.0 - WGS84_FLATTENING_RATIO);
    let lat0 = origin.lat_e7 as f32 * 1e-7 * PI / 180.0;
    let s = sinf(lat0);
    let w = 1.0 - e2 * s * s;
    let (rm, rn) = (WGS84_A_M * (1.0 - e2) / (w * sqrtf(w)), WGS84_A_M / sqrtf(w));
    let dlat = i64::from(point.lat_e7) - i64::from(origin.lat_e7);
    let dlon = (i64::from(point.lon_e7) - i64::from(origin.lon_e7) + E7_TURN / 2).rem_euclid(E7_TURN) - E7_TURN / 2;
    let rad = |e7: i64| e7 as f32 * 1e-7 * PI / 180.0;
    let dalt = i64::from(point.alt_mm) - i64::from(origin.alt_mm);
    [rad(dlat) * rm, rad(dlon) * rn * cosf(lat0), -(dalt as f32) * 1e-3]
}

pub fn geo_from_ned(origin: &GeoPoint, ned_m: [f32; 3]) -> GeoPoint {
    let e2 = WGS84_FLATTENING_RATIO * (2.0 - WGS84_FLATTENING_RATIO);
    let lat0 = origin.lat_e7 as f32 * 1e-7 * PI / 180.0;
    let s = sinf(lat0);
    let w = 1.0 - e2 * s * s;
    let (rm, rn) = (WGS84_A_M * (1.0 - e2) / (w * sqrtf(w)), WGS84_A_M / sqrtf(w));
    let e7 = |rad: f32| libm::roundf(rad * 180.0 / PI * 1e7) as i64;
    let lat = i64::from(origin.lat_e7) + e7(ned_m[0] / rm);
    let lon = i64::from(origin.lon_e7) + e7(ned_m[1] / (rn * cosf(lat0)));
    GeoPoint {
        lat_e7: lat as i32,
        lon_e7: ((lon + E7_TURN / 2).rem_euclid(E7_TURN) - E7_TURN / 2) as i32,
        alt_mm: (i64::from(origin.alt_mm) - libm::roundf(ned_m[2] * 1e3) as i64) as i32,
    }
}

pub mod code {
    pub const GPS_N: u8 = 0;
    pub const GPS_E: u8 = 1;
    pub const VN: u8 = 2;
    pub const VE: u8 = 3;
    pub const BARO: u8 = 4;
    pub const NOAID: u8 = 5;
    pub const HEIGHT_RESET: u8 = 6;
    pub const MAG_YAW: u8 = 7;
    pub const YAW_RESET: u8 = 8;
    pub const GPS_RESET: u8 = 9;
    pub const GPS_VD: u8 = 12;
    pub const GATED: u8 = 0;
    pub const FUSED: u8 = 1;
    pub const REFUSED: u8 = 2;
    pub const SCREENED: u8 = 3;
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Nki {
    pub t_us: u64,
    pub src: u8,
    pub inn_meas: f32,
    pub var_meas2: f32,
    pub ok: u8,
}

pub const EVENTS: usize = 3;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct EskfStats {
    pub predicts: u32,
    pub baro_fused: u32,
    pub baro_gated: u32,
    pub height_resets: u32,
    pub noaid: u32,
    pub mag_refused: u32,
    pub mag_fused: u32,
    pub mag_gated: u32,
    pub yaw_aligns: u32,
    pub yaw_resets: u32,
    pub gps_epochs: u32,
    pub gps_unaccepted: u32,
    pub gps_prealign: u32,
    pub gps_disarmed: u32,
    pub gps_e1s: u32,
    pub gps_e3b: u32,
    pub gps_pos_fused: u32,
    pub gps_pos_gated: u32,
    pub gps_vel_fused: u32,
    pub gps_vel_gated: u32,
    pub gps_resets: u32,
    pub reinits: u32,
    pub noaid_dropped: u32,
    pub max_jobs_per_step: u32,
    pub replaced: u32,
    pub dropped: u32,
    pub stale: u32,
    pub gps_vd_fused: u32,
    pub gps_vd_gated: u32,
    pub gps_vd_screened: u32,
    pub gps_vd_stale: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Aiding {
    Imu,
    ImuBaro,
    Full,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum EskfError {
    DelayBeyondBuffer,
    RingTooSmall,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Reset {
    pub dq_quat: [f32; 4],
    pub dv_mps: [f32; 3],
    pub dp_m: [f32; 3],
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NominalState {
    pub q_quat: [f32; 4],
    pub v_mps: [f32; 3],
    pub p_m: [f32; 3],
}

#[derive(Clone, Copy, Debug)]
pub struct Snapshot {
    pub t_us: u64,
    pub q_quat: [f32; 4],
    pub v_mps: [f32; 3],
    pub p_m: [f32; 3],
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Biases {
    pub bg_rads: [f32; 3],
    pub ba_mps2: [f32; 3],
}

#[derive(Clone, Copy)]
pub struct ErrorSigmas {
    pub att_rad: [f32; 3],
    pub vel_mps: [f32; 3],
    pub pos_m: [f32; 3],
    pub gyro_bias_rads: [f32; 3],
    pub accel_bias_mps2: [f32; 3],
}

#[derive(Clone, Copy, Debug)]
struct Fifo<T: Copy + Default, const C: usize> {
    buf: [T; C],
    head: usize,
    len: usize,
}

impl<T: Copy + Default, const C: usize> Fifo<T, C> {
    fn new() -> Self {
        Fifo { buf: [T::default(); C], head: 0, len: 0 }
    }
    fn full(&self) -> bool {
        self.len == C
    }
    fn get(&self, i: usize) -> T {
        self.buf[(self.head + i) % C]
    }
    fn front(&self) -> Option<T> {
        (self.len > 0).then(|| self.buf[self.head])
    }
    fn pop(&mut self) -> Option<T> {
        let v = self.front()?;
        self.head = (self.head + 1) % C;
        self.len -= 1;
        Some(v)
    }
    fn push(&mut self, v: T) -> Option<T> {
        let dropped = if self.full() { self.pop() } else { None };
        self.buf[(self.head + self.len) % C] = v;
        self.len += 1;
        dropped
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct ImuEntry {
    t_us: u64,
    gyro: [f32; 3],
    accel: [f32; 3],
}
const _: () = assert!(size_of::<ImuEntry>() == 32);

#[derive(Clone, Copy, Debug, Default)]
struct BaroWait {
    t_valid_us: u64,
    pressure_pa: f32,
}

#[derive(Clone, Copy, Debug, Default)]
struct MagWait {
    t_us: u64,
    field_ut: [f32; 3],
    expected: bool,
}

#[derive(Clone, Copy, Debug)]
struct BaroJob {
    h_b: f32,
    stage: u8,
}

#[derive(Clone, Copy, Debug)]
enum GpsPlan {
    Reset,
    Fuse { stage: u8, bad: bool },
}

#[derive(Clone, Copy, Debug)]
struct GpsJob {
    plan: GpsPlan,
    ne: [f32; 2],
    sigma_ne: [f32; 2],
    vel: Option<([f32; 2], f32)>,
}

#[derive(Clone, Debug)]
pub struct EskfN<const R: usize> {
    t: Tuning,
    aiding_set: Aiding,
    noise: Noise,
    ring: Fifo<ImuEntry, R>,
    baro_wait: Fifo<BaroWait, BARO_WAIT>,
    mag_wait: Fifo<MagWait, MAG_WAIT>,
    fix_hist: Fifo<(u64, i32, i32), FIX_HIST>,
    mag_expected: Option<MagExpected>,
    nom: Nominal,
    p: Cov,
    horizon_us: Option<u64>,
    horizon_gyro: [f32; 3],
    since_predict_us: u64,
    predict_due: bool,
    align_dv: [f32; 3],
    align_us: u64,
    tilt_aligned: bool,
    yaw_aligned: bool,
    armed: bool,
    datum_m: Option<f32>,
    last_baro_aid_us: Option<u64>,
    last_baro_us: Option<u64>,
    baro_reinit: bool,
    origin: Option<GeoPoint>,
    gps_prev: Option<(u64, i32, i32)>,
    started: bool,
    global_off: bool,
    last_sigma_ne: Option<[f32; 2]>,
    last_pos_us: u64,
    latest_ok: bool,
    rej_since: [Option<u64>; 2],
    aiding_prev: bool,
    hold_ne: [f32; 2],
    next_mag_us: u64,
    next_refusal_us: u64,
    last_mag_acc_us: u64,
    mag_rej_since: Option<u64>,
    gps_job: Option<GpsJob>,
    baro_job: Option<BaroJob>,
    mag_job: Option<[f32; 3]>,
    events: [Option<Nki>; EVENTS],
    stats: EskfStats,
    noaid_inhibit: bool,
    next_hold_us: u64,
    rates_lpf: [f32; 3],
    arm_f: Option<[f32; 3]>,
    arm_edge: bool,
    interval_armed: bool,
    arm_realign: bool,
    snap_req: Option<u64>,
    snap: Option<Snapshot>,
    reset: Option<Reset>,
    reset_job: bool,
    #[cfg(test)]
    baro_full_gain: bool,
    #[cfg(test)]
    baro_abias_z_mask: bool,
    #[cfg(test)]
    pub(crate) armed_yaw_reset: bool,
    #[cfg(test)]
    pub(crate) keep_started_at_timeout: bool,
    gps_vd: bool,
    vd_s: f32,
    vd_ring: Fifo<(u64, f32), VD_RING>,
    vd_job: Option<(f32, f32)>,
    #[cfg(test)]
    vd_align_off: bool,
    #[cfg(test)]
    vd_keep_on_reinit: bool,
    #[cfg(test)]
    vd_no_finite_check: bool,
    #[cfg(test)]
    baro_gap_reinit_off: bool,
}

pub type Eskf = EskfN<RING>;
pub type EskfZ = EskfN<1>;

const NOMINAL0: Nominal = Nominal {
    q_quat: [1.0, 0.0, 0.0, 0.0],
    v_mps: [0.0; 3],
    p_m: [0.0; 3],
    bg_rads: [0.0; 3],
    ba_mps2: [0.0; 3],
    dvel_mps: [0.0; 3],
    dt_sum_s: 0.0,
};

#[inline(always)]
fn qmul(a: &[f32; 4], b: &[f32; 4]) -> [f32; 4] {
    [
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    ]
}

#[inline(always)]
fn normalized(q: [f32; 4]) -> [f32; 4] {
    let inv = 1.0 / sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    [q[0] * inv, q[1] * inv, q[2] * inv, q[3] * inv]
}

fn wrap(a: f32) -> f32 {
    if a > PI {
        a - 2.0 * PI
    } else if a < -PI {
        a + 2.0 * PI
    } else {
        a
    }
}

pub fn healthy(m_ned_ut: &[f32; 3], e: &MagExpected) -> bool {
    let norm = sqrtf(m_ned_ut[0] * m_ned_ut[0] + m_ned_ut[1] * m_ned_ut[1] + m_ned_ut[2] * m_ned_ut[2]);
    let inc = atan2f(m_ned_ut[2], sqrtf(m_ned_ut[0] * m_ned_ut[0] + m_ned_ut[1] * m_ned_ut[1]));
    e.strength_ut > 0.0
        && fabsf(norm / e.strength_ut - 1.0) <= e.tol_strength_frac
        && fabsf(inc - e.inclination_rad) <= e.tol_inclination_rad
}

fn mag_ned(q: &[f32; 4], m_b: &[f32; 3]) -> [f32; 3] {
    let r = rotation_norm(q);
    core::array::from_fn(|i| r[i][0] * m_b[0] + r[i][1] * m_b[1] + r[i][2] * m_b[2])
}

pub fn yaw_innov_rad(q_quat: &[f32; 4], m_b_ut: &[f32; 3], dec_rad: f32) -> f32 {
    let m = mag_ned(q_quat, m_b_ut);
    wrap(dec_rad - atan2f(m[1], m[0]))
}

pub fn yaw_jacobian_ratio(q_quat: &[f32; 4], m_b_ut: &[f32; 3]) -> Option<[f32; 3]> {
    let m = mag_ned(q_quat, m_b_ut);
    let c = m[0] * m[0] + m[1] * m[1];
    let norm2 = c + m[2] * m[2];
    if !norm2.is_finite() || c <= f32::EPSILON * norm2 {
        return None;
    }
    Some([-m[0] * m[2] / c, -m[1] * m[2] / c, 1.0])
}

impl<const R: usize> EskfN<R> {
    pub fn new(tuning: &Tuning) -> Result<Self, EskfError> {
        Self::with_aiding(tuning, Aiding::Full)
    }

    pub fn with_aiding(tuning: &Tuning, aiding: Aiding) -> Result<Self, EskfError> {
        Self::build(tuning, aiding, false)
    }

    pub fn with_gps_vd(tuning: &Tuning) -> Result<Self, EskfError> {
        if tuning.nav_predict_us == 0 || tuning.nav_buffer_us / tuning.nav_predict_us + 1 > VD_RING as u64 {
            return Err(EskfError::RingTooSmall);
        }
        Self::build(tuning, Aiding::ImuBaro, true)
    }

    fn build(tuning: &Tuning, aiding: Aiding, gps_vd: bool) -> Result<Self, EskfError> {
        if R == 0 {
            return Err(EskfError::RingTooSmall);
        }
        if tuning.nav_gps_delay_us > tuning.nav_buffer_us {
            return Err(EskfError::DelayBeyondBuffer);
        }
        if aiding == Aiding::Full && tuning.nav_gps_delay_us > 0 && R < RING {
            return Err(EskfError::RingTooSmall);
        }
        let t = *tuning;
        Ok(EskfN {
            aiding_set: aiding,
            noise: Noise {
                gyro_rad2_per_s: t.nav_arw_rad_per_sqrt_s * t.nav_arw_rad_per_sqrt_s,
                accel_m2_per_s3: t.nav_vrw_mps_per_sqrt_s * t.nav_vrw_mps_per_sqrt_s,
                gyro_bias_rad2_per_s3: t.nav_bg_rw_rads_per_sqrt_s * t.nav_bg_rw_rads_per_sqrt_s,
                accel_bias_m2_per_s5: t.nav_ba_rw_mps2_per_sqrt_s * t.nav_ba_rw_mps2_per_sqrt_s,
            },
            t,
            ring: Fifo::new(),
            baro_wait: Fifo::new(),
            mag_wait: Fifo::new(),
            fix_hist: Fifo::new(),
            mag_expected: None,
            nom: NOMINAL0,
            p: [[0.0; N]; N],
            horizon_us: None,
            horizon_gyro: [0.0; 3],
            since_predict_us: 0,
            predict_due: false,
            align_dv: [0.0; 3],
            align_us: 0,
            tilt_aligned: false,
            yaw_aligned: false,
            armed: false,
            datum_m: None,
            last_baro_aid_us: None,
            last_baro_us: None,
            baro_reinit: false,
            origin: None,
            gps_prev: None,
            started: false,
            global_off: false,
            last_sigma_ne: None,
            last_pos_us: 0,
            latest_ok: false,
            rej_since: [None; 2],
            aiding_prev: false,
            hold_ne: [0.0; 2],
            next_mag_us: 0,
            next_refusal_us: 0,
            last_mag_acc_us: 0,
            mag_rej_since: None,
            gps_job: None,
            baro_job: None,
            mag_job: None,
            events: [None; EVENTS],
            stats: EskfStats::default(),
            noaid_inhibit: true,
            next_hold_us: 0,
            rates_lpf: [0.0; 3],
            arm_f: None,
            arm_edge: false,
            interval_armed: false,
            arm_realign: true,
            snap_req: None,
            snap: None,
            reset: None,
            reset_job: false,
            #[cfg(test)]
            baro_full_gain: false,
            #[cfg(test)]
            baro_abias_z_mask: false,
            #[cfg(test)]
            armed_yaw_reset: false,
            #[cfg(test)]
            keep_started_at_timeout: false,
            gps_vd,
            vd_s: 0.0,
            vd_ring: Fifo::new(),
            vd_job: None,
            #[cfg(test)]
            vd_align_off: false,
            #[cfg(test)]
            vd_keep_on_reinit: false,
            #[cfg(test)]
            vd_no_finite_check: false,
            #[cfg(test)]
            baro_gap_reinit_off: false,
        })
    }

    pub fn aiding(&self) -> Aiding {
        self.aiding_set
    }

    pub fn gps_vd(&self) -> bool {
        self.gps_vd
    }

    fn delay_us(&self) -> u64 {
        if self.aiding_set == Aiding::Full { self.t.nav_gps_delay_us } else { 0 }
    }

    pub fn stats(&self) -> &EskfStats {
        &self.stats
    }

    pub fn events(&self) -> impl Iterator<Item = &Nki> {
        self.events.iter().flatten()
    }

    pub fn tilt_aligned(&self) -> bool {
        self.tilt_aligned
    }

    pub fn yaw_aligned(&self) -> bool {
        self.yaw_aligned
    }

    pub fn horizon_us(&self) -> Option<u64> {
        self.horizon_us
    }

    pub fn nominal(&self) -> NominalState {
        NominalState { q_quat: self.nom.q_quat, v_mps: self.nom.v_mps, p_m: self.nom.p_m }
    }

    pub fn set_snap_request(&mut self, t_us: Option<u64>) {
        self.snap_req = t_us;
    }

    pub fn snapshot(&self) -> Option<Snapshot> {
        self.snap
    }

    pub fn last_reset(&self) -> Option<Reset> {
        self.reset
    }

    pub fn biases(&self) -> Biases {
        Biases { bg_rads: self.nom.bg_rads, ba_mps2: self.nom.ba_mps2 }
    }

    pub fn sigmas(&self) -> ErrorSigmas {
        let s: [f32; N] = core::array::from_fn(|i| sqrtf(self.p[i][i].max(0.0)));
        let block = |b: usize| [s[b], s[b + 1], s[b + 2]];
        ErrorSigmas { att_rad: block(ATT), vel_mps: block(VEL), pos_m: block(POS), gyro_bias_rads: block(GYRO_BIAS), accel_bias_mps2: block(ACCEL_BIAS) }
    }

    fn event(&mut self, src: u8, inn: f32, var: f32, ok: u8) {
        let t_us = self.horizon_us.unwrap_or(0);
        if let Some(slot) = self.events.iter_mut().find(|e| e.is_none()) {
            *slot = Some(Nki { t_us, src, inn_meas: inn, var_meas2: var, ok });
        }
    }

    fn horizon(&self) -> u64 {
        self.horizon_us.unwrap_or(0)
    }

    fn reinitialise(&mut self) {
        self.nom = NOMINAL0;
        self.p = [[0.0; N]; N];
        self.since_predict_us = 0;
        self.predict_due = false;
        self.align_dv = [0.0; 3];
        self.align_us = 0;
        self.tilt_aligned = false;
        self.yaw_aligned = false;
        self.last_baro_aid_us = None;
        self.baro_reinit = true;
        self.started = false;
        self.latest_ok = false;
        self.rej_since = [None; 2];
        self.aiding_prev = false;
        self.hold_ne = [0.0; 2];
        self.mag_rej_since = None;
        self.arm_f = None;
        self.gps_job = None;
        self.baro_job = None;
        self.mag_job = None;
        self.vd_job = None;
        #[cfg(test)]
        let keep = self.vd_keep_on_reinit;
        #[cfg(not(test))]
        let keep = false;
        if !keep {
            self.vd_ring = Fifo::new();
            self.vd_s = 0.0;
        }
        self.stats.reinits = self.stats.reinits.wrapping_add(1);
    }

    fn integrate(&mut self, s: ImuEntry) {
        let dt_us = match self.horizon_us {
            Some(h) => s.t_us.saturating_sub(h).min(DT_MAX_US),
            None => 0,
        };
        if self.aiding_set != Aiding::Full {
            let hz = self.t.ins_gyro_lpf_hz;
            self.rates_lpf = if self.horizon_us.is_some() {
                let dt = dt_us as f32 * 1e-6;
                let [r0, r1, r2] = self.rates_lpf;
                [pt1_any(r0, s.gyro[0], dt, hz), pt1_any(r1, s.gyro[1], dt, hz), pt1_any(r2, s.gyro[2], dt, hz)]
            } else {
                s.gyro
            };
        }
        self.horizon_us = Some(s.t_us);
        self.horizon_gyro = s.gyro;
        let dt = dt_us as f32 * 1e-6;
        if self.tilt_aligned {
            let v0 = self.nom.v_mps[2];
            n0::nominal_step(&mut self.nom, &s.gyro, &s.accel, dt);
            if self.gps_vd {
                self.vd_s += self.nom.v_mps[2] - v0;
            }
            if Some(s.t_us) == self.snap_req {
                self.snap = Some(Snapshot { t_us: s.t_us, q_quat: self.nom.q_quat, v_mps: self.nom.v_mps, p_m: self.nom.p_m });
            }
        } else {
            for i in 0..3 {
                self.align_dv[i] += s.accel[i] * dt;
            }
            self.align_us += dt_us;
        }
        self.since_predict_us += dt_us;
        if self.since_predict_us >= self.t.nav_predict_us {
            self.predict_due = true;
        }
        if self.gps_vd
            && (self.vd_ring.len == 0 || s.t_us >= self.vd_ring.get(self.vd_ring.len - 1).0.saturating_add(self.t.nav_predict_us))
        {
            self.vd_ring.push((s.t_us, self.vd_s));
        }
    }

    fn predict(&mut self) {
        self.predict_due = false;
        self.since_predict_us = 0;
        if self.tilt_aligned {
            let (dvel, dt) = (self.nom.dvel_mps, self.nom.dt_sum_s);
            if !self.armed && !self.interval_armed && self.aiding_set != Aiding::Full && dt > 0.0 {
                self.arm_f = Some([dvel[0] / dt, dvel[1] / dt, dvel[2] / dt]);
            }
            self.interval_armed = false;
            n0::covariance_predict(&mut self.p, &self.nom.q_quat, &dvel, dt, &self.noise);
            for i in 0..N {
                self.p[i][i] = self.p[i][i].max(0.0);
            }
            self.nom.dvel_mps = [0.0; 3];
            self.nom.dt_sum_s = 0.0;
            self.stats.predicts = self.stats.predicts.wrapping_add(1);
            return;
        }
        let t = self.align_us as f32 * 1e-6;
        let dv = self.align_dv;
        self.align_dv = [0.0; 3];
        self.align_us = 0;
        if t <= 0.0 {
            return;
        }
        let f = [dv[0] / t, dv[1] / t, dv[2] / t];
        let nf = sqrtf(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]);
        if !((ACCEL_MIN_G * GRAVITY_MPS2..=ACCEL_MAX_G * GRAVITY_MPS2).contains(&nf) && f[2] < 0.0) {
            return;
        }
        let roll = atan2f(-f[1], -f[2]);
        let pitch = atan2f(f[0], sqrtf(f[1] * f[1] + f[2] * f[2]));
        let (cr, sr, cp, sp) = (cosf(0.5 * roll), sinf(0.5 * roll), cosf(0.5 * pitch), sinf(0.5 * pitch));
        self.nom = Nominal { q_quat: normalized([cr * cp, sr * cp, cr * sp, -sr * sp]), ..NOMINAL0 };
        self.p = [[0.0; N]; N];
        let t = &self.t;
        let sig = [
            t.nav_p0_tilt_rad,
            t.nav_p0_tilt_rad,
            t.nav_p0_tilt_rad,
            t.nav_p0_vel_mps,
            t.nav_p0_vel_mps,
            t.nav_p0_vel_mps,
            t.nav_noaid_sigma_dis_m,
            t.nav_noaid_sigma_dis_m,
            t.nav_baro_sigma_m,
            t.nav_p0_bg_rads,
            t.nav_p0_bg_rads,
            t.nav_p0_bg_rads,
            t.nav_p0_ba_mps2,
            t.nav_p0_ba_mps2,
            t.nav_p0_ba_mps2,
        ];
        for i in 0..N {
            self.p[i][i] = sig[i] * sig[i];
        }
        self.tilt_aligned = true;
        self.hold_ne = [0.0; 2];
        self.aiding_prev = false;
    }

    fn realign_at_arming(&mut self, q_pre: &[f32; 4]) -> bool {
        let edge = self.arm_edge;
        self.arm_edge = false;
        if !edge || !self.arm_realign || !self.tilt_aligned || self.aiding_set == Aiding::Full {
            return false;
        }
        let Some(f) = self.arm_f.take() else {
            return false;
        };
        let nf = sqrtf(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]);
        if !((ACCEL_MIN_G * GRAVITY_MPS2..=ACCEL_MAX_G * GRAVITY_MPS2).contains(&nf) && f[2] < 0.0) {
            return false;
        }
        let roll = atan2f(-f[1], -f[2]);
        let pitch = atan2f(f[0], sqrtf(f[1] * f[1] + f[2] * f[2]));
        let r = rotation_norm(q_pre);
        let yaw = atan2f(r[1][0], r[0][0]);
        let (cr, sr, cp, sp) = (cosf(0.5 * roll), sinf(0.5 * roll), cosf(0.5 * pitch), sinf(0.5 * pitch));
        let qrp = [cr * cp, sr * cp, cr * sp, -sr * sp];
        self.nom.q_quat = normalized(qmul(&[cosf(0.5 * yaw), 0.0, 0.0, sinf(0.5 * yaw)], &qrp));
        self.reset_job = true;
        self.nom.v_mps[0] = 0.0;
        self.nom.v_mps[1] = 0.0;
        self.hold_ne = [self.nom.p_m[0], self.nom.p_m[1]];
        for i in [ATT, ATT + 1, ATT + 2, VEL, VEL + 1] {
            for j in 0..N {
                if j != i {
                    self.p[i][j] = 0.0;
                    self.p[j][i] = 0.0;
                }
            }
        }
        true
    }

    fn reset_state_var(&mut self, i: usize, var: f32) {
        for j in 0..N {
            self.p[i][j] = 0.0;
            self.p[j][i] = 0.0;
        }
        self.p[i][i] = var;
    }

    fn inject(&mut self, dx: &[f32; N]) {
        let dq = [1.0, 0.5 * dx[ATT], 0.5 * dx[ATT + 1], 0.5 * dx[ATT + 2]];
        self.nom.q_quat = normalized(qmul(&dq, &self.nom.q_quat));
        for i in 0..3 {
            self.nom.v_mps[i] += dx[VEL + i];
            self.nom.p_m[i] += dx[POS + i];
            self.nom.bg_rads[i] += dx[GYRO_BIAS + i];
            self.nom.ba_mps2[i] += dx[ACCEL_BIAS + i];
        }
    }

    fn fuse_unit(&mut self, idx: usize, innov: f32, var: f32) -> (bool, f32) {
        let s = self.p[idx][idx] + var;
        let ok = if (POS..POS + 3).contains(&idx) {
            n0::fuse_position(&mut self.nom, &mut self.p, idx - POS, innov, var, self.t.nav_gate_sigma_ratio)
        } else {
            let mut h = [0.0f32; N];
            h[idx] = 1.0;
            n0::fuse(&mut self.nom, &mut self.p, &h, innov, var, self.t.nav_gate_sigma_ratio)
        };
        (ok, s)
    }

    fn fuse_noaid(&mut self, axis: usize, innov: f32, var: f32) {
        let k = POS + axis;
        let ph = self.p[k];
        let s = ph[k] + var;
        if s.is_nan() || s <= 0.0 {
            return;
        }
        let mut kg: [f32; N] = core::array::from_fn(|i| ph[i] / s);
        if self.noaid_inhibit {
            kg[ACCEL_BIAS] = 0.0;
            kg[ACCEL_BIAS + 1] = 0.0;
            kg[ACCEL_BIAS + 2] = 0.0;
        }
        for i in 0..N {
            for j in i..N {
                let v = self.p[i][j] - kg[i] * ph[j] - ph[i] * kg[j] + kg[i] * kg[j] * s;
                self.p[i][j] = v;
                self.p[j][i] = v;
            }
            if self.p[i][i] < 0.0 {
                self.p[i][i] = 0.0;
            }
        }
        let dx: [f32; N] = core::array::from_fn(|i| kg[i] * innov);
        self.inject(&dx);
        self.stats.noaid = self.stats.noaid.wrapping_add(1);
        self.event(code::NOAID, innov, s, code::FUSED);
    }

    fn fuse_baro_masked(&mut self, innov: f32, var: f32) -> (bool, f32) {
        self.fuse_vertical_masked(POS + 2, innov, var)
    }

    fn fuse_vertical_masked(&mut self, k: usize, innov: f32, var: f32) -> (bool, f32) {
        let ph = self.p[k];
        let s = ph[k] + var;
        let gate = self.t.nav_gate_sigma_ratio;
        if s.is_nan() || s <= 0.0 || innov * innov > gate * gate * s {
            return (false, s);
        }
        let inv = 1.0 / s;
        let mut kg: [f32; N] = core::array::from_fn(|i| ph[i] * inv);
        #[cfg(test)]
        let (vertical_only, mask_z) = (!self.baro_full_gain, self.baro_abias_z_mask);
        #[cfg(not(test))]
        let (vertical_only, mask_z) = (true, false);
        if vertical_only {
            for i in 0..N {
                if i != POS + 2 && i != VEL + 2 && i != ACCEL_BIAS + 2 {
                    kg[i] = 0.0;
                }
            }
        }
        if mask_z {
            kg[ACCEL_BIAS + 2] = 0.0;
        }
        for i in 0..N {
            for j in i..N {
                let v = self.p[i][j] - kg[i] * ph[j] - ph[i] * kg[j] + kg[i] * kg[j] * s;
                self.p[i][j] = v;
                self.p[j][i] = v;
            }
            if self.p[i][i] < 0.0 {
                self.p[i][i] = 0.0;
            }
        }
        let dx: [f32; N] = core::array::from_fn(|i| kg[i] * innov);
        self.inject(&dx);
        (true, s)
    }

    fn horizontal_aiding(&self) -> bool {
        self.armed && self.started && self.horizon().saturating_sub(self.last_pos_us) < self.t.nav_aid_timeout_us
    }

    fn baro_job(&mut self, mut job: BaroJob) {
        let horizon = self.horizon();
        match job.stage {
            0 if self.baro_reinit => {
                let r = self.t.nav_baro_sigma_m * self.t.nav_baro_sigma_m;
                let change = -job.h_b - self.nom.p_m[2];
                self.nom.p_m[2] = -job.h_b;
                self.reset_job = true;
                self.reset_state_var(POS + 2, r);
                self.last_baro_aid_us = Some(horizon);
                self.baro_reinit = false;
                self.stats.height_resets = self.stats.height_resets.wrapping_add(1);
                self.event(code::HEIGHT_RESET, change, r, code::FUSED);
            }
            0 => {
                let r = self.t.nav_baro_sigma_m * self.t.nav_baro_sigma_m;
                let innov = -job.h_b - self.nom.p_m[2];
                let (ok, s) = if self.aiding_set == Aiding::ImuBaro {
                    self.fuse_baro_masked(innov, r)
                } else {
                    self.fuse_unit(POS + 2, innov, r)
                };
                if ok {
                    self.last_baro_aid_us = Some(horizon);
                    self.stats.baro_fused = self.stats.baro_fused.wrapping_add(1);
                    self.event(code::BARO, innov, s, code::FUSED);
                } else {
                    self.stats.baro_gated = self.stats.baro_gated.wrapping_add(1);
                    let since = self.last_baro_aid_us.unwrap_or(horizon);
                    if horizon.saturating_sub(since) >= self.t.nav_aid_timeout_us {
                        let change = -job.h_b - self.nom.p_m[2];
                        self.nom.p_m[2] = -job.h_b;
                        self.reset_job = true;
                        if !self.armed {
                            self.nom.v_mps[2] = 0.0;
                        }
                        self.reset_state_var(POS + 2, r);
                        self.last_baro_aid_us = Some(horizon);
                        self.stats.height_resets = self.stats.height_resets.wrapping_add(1);
                        self.event(code::HEIGHT_RESET, change, r, code::FUSED);
                    } else {
                        self.event(code::BARO, innov, s, code::GATED);
                    }
                }
            }
            axis => {
                if self.horizontal_aiding() {
                    self.stats.noaid_dropped = self.stats.noaid_dropped.wrapping_add(1);
                    self.baro_job = None;
                    return;
                }
                let axis = usize::from(axis - 1);
                let sg = if self.armed { self.t.nav_noaid_sigma_m } else { self.t.nav_noaid_sigma_dis_m };
                let held = if axis < 2 { self.hold_ne[axis] } else { 0.0 };
                let innov = held - self.nom.p_m[axis];
                self.fuse_noaid(axis, innov, sg * sg);
            }
        }
        job.stage += 1;
        let last = if self.aiding_set == Aiding::Imu { 4 } else { 3 };
        self.baro_job = (job.stage < last && !self.horizontal_aiding()).then_some(job);
    }

    fn yaw_set(&mut self, dpsi: f32) {
        let dq = [cosf(0.5 * dpsi), 0.0, 0.0, sinf(0.5 * dpsi)];
        self.nom.q_quat = normalized(qmul(&dq, &self.nom.q_quat));
        self.reset_job = true;
        let sm = self.t.nav_mag_heading_sigma_rad;
        self.reset_state_var(ATT + 2, sm * sm);
        self.nom.bg_rads[2] = 0.0;
        self.nom.ba_mps2[0] = 0.0;
        self.nom.ba_mps2[1] = 0.0;
        let (bg, ba) = (self.t.nav_p0_bg_rads, self.t.nav_p0_ba_mps2);
        self.reset_state_var(GYRO_BIAS + 2, bg * bg);
        self.reset_state_var(ACCEL_BIAS, ba * ba);
        self.reset_state_var(ACCEL_BIAS + 1, ba * ba);
        self.last_mag_acc_us = self.horizon();
        self.mag_rej_since = None;
        self.event(code::YAW_RESET, dpsi, sm * sm, code::FUSED);
    }

    fn mag_job(&mut self, m_b: [f32; 3]) {
        let q = self.nom.q_quat;
        let Some(hy) = yaw_jacobian_ratio(&q, &m_b) else {
            self.mag_refuse(self.horizon());
            return;
        };
        let y = yaw_innov_rad(&q, &m_b, self.t.nav_mag_declination_rad);
        if !y.is_finite() {
            return;
        }
        if !self.yaw_aligned {
            self.yaw_set(y);
            self.yaw_aligned = true;
            self.stats.yaw_aligns = self.stats.yaw_aligns.wrapping_add(1);
            return;
        }
        if !hy.iter().all(|v| v.is_finite()) {
            return;
        }
        let mut h = [0.0f32; N];
        h[ATT..ATT + 3].copy_from_slice(&hy);
        let var = self.t.nav_mag_heading_sigma_rad * self.t.nav_mag_heading_sigma_rad;
        let s: f32 = var + (0..3).map(|i| (0..3).map(|j| hy[i] * self.p[ATT + i][ATT + j] * hy[j]).sum::<f32>()).sum::<f32>();
        let horizon = self.horizon();
        if n0::fuse(&mut self.nom, &mut self.p, &h, y, var, self.t.nav_gate_sigma_ratio) {
            self.last_mag_acc_us = horizon;
            self.mag_rej_since = None;
            self.stats.mag_fused = self.stats.mag_fused.wrapping_add(1);
            self.event(code::MAG_YAW, y, s, code::FUSED);
            return;
        }
        self.stats.mag_gated = self.stats.mag_gated.wrapping_add(1);
        match self.mag_rej_since {
            None => {
                self.mag_rej_since = Some(horizon);
                self.event(code::MAG_YAW, y, s, code::GATED);
            }
            Some(t0) if horizon.saturating_sub(t0) >= self.t.nav_aid_timeout_us => {
                #[cfg(test)]
                let reset_armed = self.armed_yaw_reset;
                #[cfg(not(test))]
                let reset_armed = false;
                if !self.armed || reset_armed {
                    self.yaw_set(y);
                    self.stats.yaw_resets = self.stats.yaw_resets.wrapping_add(1);
                } else if !self.global_off {
                    self.global_off = true;
                    self.started = false;
                    self.event(code::YAW_RESET, y, s, code::GATED);
                } else {
                    self.event(code::MAG_YAW, y, s, code::GATED);
                }
            }
            Some(_) => self.event(code::MAG_YAW, y, s, code::GATED),
        }
    }

    fn mag_refuse(&mut self, t_us: u64) {
        self.stats.mag_refused = self.stats.mag_refused.wrapping_add(1);
        if t_us >= self.next_refusal_us {
            self.next_refusal_us = t_us.saturating_add(self.t.nav_mag_fuse_us);
            self.event(code::MAG_YAW, 0.0, 0.0, code::REFUSED);
        }
    }

    fn mag_due(&mut self, w: MagWait) {
        if !self.tilt_aligned {
            return;
        }
        if self.yaw_aligned && w.t_us < self.next_mag_us {
            return;
        }
        let Some(e) = self.mag_expected.filter(|_| w.expected) else {
            return;
        };
        let r = rotation_norm(&self.nom.q_quat);
        let m_b = w.field_ut;
        let m: [f32; 3] = core::array::from_fn(|i| r[i][0] * m_b[0] + r[i][1] * m_b[1] + r[i][2] * m_b[2]);
        if !healthy(&m, &e) || yaw_jacobian_ratio(&self.nom.q_quat, &m_b).is_none() {
            self.mag_refuse(w.t_us);
            return;
        }
        self.next_mag_us = w.t_us.saturating_add(self.t.nav_mag_fuse_us);
        if self.mag_job.replace(m_b).is_some() {
            self.stats.replaced = self.stats.replaced.wrapping_add(1);
        }
    }

    fn gnss_arrival(&mut self, g: &GnssSample) {
        self.stats.gps_epochs = self.stats.gps_epochs.wrapping_add(1);
        let r = &g.reading;
        let (Some(lat), Some(lon)) = (r.lat_e7, r.lon_e7) else {
            self.stats.gps_unaccepted = self.stats.gps_unaccepted.wrapping_add(1);
            return;
        };
        if r.fix_type < 3 {
            self.stats.gps_unaccepted = self.stats.gps_unaccepted.wrapping_add(1);
            return;
        }
        let prev = self.gps_prev.replace((g.t_us, lat, lon));
        let max_interval_us = 1e6 / self.t.nav_gps_min_rate_hz;
        let in_rate = prev.is_some_and(|(t0, _, _)| (g.t_us.saturating_sub(t0) as f32) <= max_interval_us);
        let (Some(lat_std), Some(lon_std)) = (r.lat_std_mm, r.lon_std_mm) else {
            self.stats.gps_unaccepted = self.stats.gps_unaccepted.wrapping_add(1);
            return;
        };
        if !in_rate {
            self.stats.gps_unaccepted = self.stats.gps_unaccepted.wrapping_add(1);
            return;
        }
        let alt = r.alt_mm.unwrap_or(0);
        let d_mm = (self.nom.p_m[2] * 1000.0) as i32;
        let origin = *self.origin.get_or_insert(GeoPoint { lat_e7: lat, lon_e7: lon, alt_mm: alt.saturating_add(d_mm) });
        let here = GeoPoint { lat_e7: lat, lon_e7: lon, alt_mm: origin.alt_mm };
        let ne3 = ned_from_geo_m(&origin, &here);
        let ne = [ne3[0], ne3[1]];
        let repeat = prev.is_some_and(|(_, la, lo)| la == lat && lo == lon);
        let pd_speed = (0..self.fix_hist.len)
            .rev()
            .map(|i| self.fix_hist.get(i))
            .find(|&(t0, _, _)| g.t_us.saturating_sub(t0) >= SPD_SPAN_US)
            .map(|(t0, la, lo)| {
                let d = ned_from_geo_m(&GeoPoint { lat_e7: la, lon_e7: lo, alt_mm: origin.alt_mm }, &here);
                sqrtf(d[0] * d[0] + d[1] * d[1]) / (g.t_us.saturating_sub(t0) as f32 * 1e-6)
            });
        self.fix_hist.push((g.t_us, lat, lon));
        if !self.yaw_aligned {
            self.stats.gps_prealign = self.stats.gps_prealign.wrapping_add(1);
            return;
        }
        if !self.armed || self.global_off {
            self.stats.gps_disarmed = self.stats.gps_disarmed.wrapping_add(1);
            return;
        }
        if repeat {
            self.stats.gps_e1s = self.stats.gps_e1s.wrapping_add(1);
            self.event(code::GPS_N, 0.0, 0.0, code::SCREENED);
            return;
        }
        let sv = self.t.nav_gps_vel_sigma_mps;
        let (vel, h_speed) = if let Some(v) = r.vel_ned_mm_s {
            let vn = [v[0] as f32 * 1e-3, v[1] as f32 * 1e-3];
            (Some((vn, sv)), sqrtf(vn[0] * vn[0] + vn[1] * vn[1]))
        } else if let Some(sp) = r.speed_mm_s {
            let s = sp as f32 * 1e-3;
            if s >= self.t.nav_gps_course_min_mps {
                let v = r.course_cdeg.map(|c| {
                    let a = f32::from(c) * 0.01 * PI / 180.0;
                    ([s * cosf(a), s * sinf(a)], sv)
                });
                (v, s)
            } else {
                (Some(([0.0, 0.0], sqrtf(s * s + sv * sv))), s)
            }
        } else {
            (None, 0.0)
        };
        let floor = self.t.nav_gps_pos_sigma_min_m;
        let sigma_ne = [(lat_std as f32 * 1e-3).max(floor), (lon_std as f32 * 1e-3).max(floor)];
        let horizon = self.horizon();
        let rejected_long = self
            .rej_since
            .iter()
            .flatten()
            .any(|&t0| horizon.saturating_sub(t0) >= self.t.nav_aid_timeout_us);
        let plan = if !self.started || rejected_long {
            GpsPlan::Reset
        } else {
            GpsPlan::Fuse { stage: 0, bad: false }
        };
        let mut vel = vel;
        if matches!(plan, GpsPlan::Fuse { .. })
            && vel.is_some()
            && pd_speed.is_some_and(|pd| pd >= self.t.nav_gps_spd_min_mps && h_speed < self.t.nav_gps_spd_ratio * pd)
        {
            self.stats.gps_e3b = self.stats.gps_e3b.wrapping_add(1);
            self.event(code::VN, 0.0, 0.0, code::SCREENED);
            vel = None;
        }
        if self.gps_job.replace(GpsJob { plan, ne, sigma_ne, vel }).is_some() {
            self.stats.replaced = self.stats.replaced.wrapping_add(1);
        }
    }

    fn gps_job(&mut self, job: GpsJob) {
        let horizon = self.horizon();
        self.last_sigma_ne = Some(job.sigma_ne);
        match job.plan {
            GpsPlan::Reset => {
                let change = job.ne[0] - self.nom.p_m[0];
                self.reset_job = true;
                self.nom.p_m[0] = job.ne[0];
                self.nom.p_m[1] = job.ne[1];
                self.reset_state_var(POS, job.sigma_ne[0] * job.sigma_ne[0]);
                self.reset_state_var(POS + 1, job.sigma_ne[1] * job.sigma_ne[1]);
                if let Some((v, _)) = job.vel {
                    let sv = self.t.nav_gps_vel_sigma_mps;
                    self.nom.v_mps[0] = v[0];
                    self.nom.v_mps[1] = v[1];
                    self.reset_state_var(VEL, sv * sv);
                    self.reset_state_var(VEL + 1, sv * sv);
                }
                self.started = true;
                self.rej_since = [None; 2];
                self.last_pos_us = horizon;
                self.latest_ok = true;
                self.stats.gps_resets = self.stats.gps_resets.wrapping_add(1);
                self.event(code::GPS_RESET, change, job.sigma_ne[0] * job.sigma_ne[0], code::FUSED);
                self.gps_job = None;
            }
            GpsPlan::Fuse { stage, bad } => {
                let i = usize::from(stage);
                let (ok, s, innov, src, pos) = if i < 2 {
                    let innov = job.ne[i] - self.nom.p_m[i];
                    let (ok, s) = self.fuse_unit(POS + i, innov, job.sigma_ne[i] * job.sigma_ne[i]);
                    (ok, s, innov, [code::GPS_N, code::GPS_E][i], true)
                } else if let Some((v, sv)) = job.vel {
                    let innov = v[i - 2] - self.nom.v_mps[i - 2];
                    let (ok, s) = self.fuse_unit(VEL + i - 2, innov, sv * sv);
                    (ok, s, innov, [code::VN, code::VE][i - 2], false)
                } else {
                    (true, 0.0, 0.0, 0, false)
                };
                if i < 2 || job.vel.is_some() {
                    self.event(src, innov, s, if ok { code::FUSED } else { code::GATED });
                }
                if pos {
                    if ok {
                        self.rej_since[i] = None;
                        self.last_pos_us = horizon;
                        self.stats.gps_pos_fused = self.stats.gps_pos_fused.wrapping_add(1);
                    } else {
                        self.rej_since[i].get_or_insert(horizon);
                        self.stats.gps_pos_gated = self.stats.gps_pos_gated.wrapping_add(1);
                    }
                } else if job.vel.is_some() {
                    if ok {
                        self.stats.gps_vel_fused = self.stats.gps_vel_fused.wrapping_add(1);
                    } else {
                        self.stats.gps_vel_gated = self.stats.gps_vel_gated.wrapping_add(1);
                    }
                }
                let bad = bad || !ok;
                let next = stage + 1;
                let last = if job.vel.is_some() { 4 } else { 2 };
                if next >= last {
                    self.latest_ok = !bad;
                    self.gps_job = None;
                } else {
                    self.gps_job = Some(GpsJob { plan: GpsPlan::Fuse { stage: next, bad }, ..job });
                }
            }
        }
    }

    fn vd_arrival(&mut self, g: &GnssSample) {
        let r = &g.reading;
        let (Some(lat), Some(lon)) = (r.lat_e7, r.lon_e7) else {
            return;
        };
        if r.fix_type < 3 {
            return;
        }
        let prev = self.gps_prev.replace((g.t_us, lat, lon));
        let max_interval_us = 1e6 / self.t.nav_gps_min_rate_hz;
        let in_rate = prev.is_some_and(|(t0, _, _)| (g.t_us.saturating_sub(t0) as f32) <= max_interval_us);
        if !in_rate || !self.armed || !self.tilt_aligned {
            return;
        }
        if prev.is_some_and(|(_, la, lo)| la == lat && lo == lon) {
            self.stats.gps_vd_screened = self.stats.gps_vd_screened.wrapping_add(1);
            self.event(code::GPS_VD, 0.0, 0.0, code::SCREENED);
            return;
        }
        let Some(v) = r.vel_ned_mm_s else {
            return;
        };
        let t_m = g.t_us.saturating_sub(self.t.nav_gps_delay_us);
        let Some((_, s_m)) = (0..self.vd_ring.len).rev().map(|i| self.vd_ring.get(i)).find(|&(t, _)| t <= t_m) else {
            self.stats.gps_vd_stale = self.stats.gps_vd_stale.wrapping_add(1);
            return;
        };
        if self.vd_job.replace((v[2] as f32 * 1e-3, s_m)).is_some() {
            self.stats.replaced = self.stats.replaced.wrapping_add(1);
        }
    }

    fn vd_job(&mut self, (z, s_m): (f32, f32)) {
        #[cfg(test)]
        let s_m = if self.vd_align_off { self.vd_s } else { s_m };
        let innov = z - (self.nom.v_mps[2] - (self.vd_s - s_m));
        #[cfg(test)]
        let check = !self.vd_no_finite_check;
        #[cfg(not(test))]
        let check = true;
        if check && !(z.is_finite() && innov.is_finite()) {
            self.stats.gps_vd_screened = self.stats.gps_vd_screened.wrapping_add(1);
            return;
        }
        let sv = self.t.nav_gps_vd_sigma_mps;
        let (ok, s) = self.fuse_vertical_masked(VEL + 2, innov, sv * sv);
        if ok {
            self.stats.gps_vd_fused = self.stats.gps_vd_fused.wrapping_add(1);
            self.event(code::GPS_VD, innov, s, code::FUSED);
        } else {
            self.stats.gps_vd_gated = self.stats.gps_vd_gated.wrapping_add(1);
            self.event(code::GPS_VD, innov, s, code::GATED);
        }
    }

    fn one_job(&mut self) -> u32 {
        if self.predict_due {
            self.predict();
        } else if let Some(job) = self.gps_job {
            self.gps_job(job);
        } else if let Some(job) = self.vd_job.take() {
            self.vd_job(job);
        } else if let Some(job) = self.baro_job {
            self.baro_job(job);
        } else if let Some(m) = self.mag_job.take() {
            self.mag_job(m);
        } else {
            return 0;
        }
        1
    }

    fn finite(&self) -> bool {
        let n = &self.nom;
        n.q_quat.iter().chain(&n.v_mps).chain(&n.p_m).chain(&n.bg_rads).chain(&n.ba_mps2).all(|v| v.is_finite())
            && self.p.iter().flatten().all(|v| v.is_finite())
    }

    fn nav(&self) -> NavState {
        let n = &self.nom;
        let horizon = self.horizon();
        let al = self.tilt_aligned;
        let aid_to = self.t.nav_aid_timeout_us;
        let vert = al && self.last_baro_aid_us.is_some_and(|t0| horizon.saturating_sub(t0) < aid_to);
        let heading = self.armed
            && al
            && self.yaw_aligned
            && !self.global_off
            && sqrtf(self.p[ATT + 2][ATT + 2].max(0.0)) <= self.t.nav_heading_valid_sigma_rad
            && horizon.saturating_sub(self.last_mag_acc_us) < aid_to;
        let ne = self.armed
            && al
            && self.yaw_aligned
            && self.origin.is_some()
            && self.started
            && horizon.saturating_sub(self.last_pos_us) < aid_to
            && self.latest_ok;
        let q = if n.q_quat[0] < 0.0 { n.q_quat.map(|x| -x) } else { n.q_quat };
        let v = |i: usize| self.p[i][i].max(0.0);
        let sigma = if al {
            NavSigma {
                tilt_rad: sqrtf(v(ATT) + v(ATT + 1)),
                heading_rad: sqrtf(v(ATT + 2)),
                velocity_ne_mps: sqrtf(v(VEL) + v(VEL + 1)),
                velocity_d_mps: sqrtf(v(VEL + 2)),
                position_ne_m: match self.last_sigma_ne {
                    Some(s) => sqrtf(v(POS) + v(POS + 1) + s[0] * s[0] + s[1] * s[1]),
                    None => sqrtf(v(POS) + v(POS + 1)),
                },
                position_d_m: sqrtf(v(POS + 2)),
            }
        } else {
            NavSigma {
                tilt_rad: f32::INFINITY,
                heading_rad: f32::INFINITY,
                velocity_ne_mps: f32::INFINITY,
                velocity_d_mps: f32::INFINITY,
                position_ne_m: f32::INFINITY,
                position_d_m: f32::INFINITY,
            }
        };
        let g = if self.aiding_set == Aiding::Full { self.horizon_gyro } else { self.rates_lpf };
        NavState {
            t_us: horizon,
            attitude_quat: q,
            rates_rads: [g[0] - n.bg_rads[0], g[1] - n.bg_rads[1], if self.aiding_set == Aiding::Full { g[2] - n.bg_rads[2] } else { g[2] }],
            velocity_mps: n.v_mps,
            position_m: n.p_m,
            valid: Valid {
                tilt: al,
                heading,
                rates: self.horizon_us.is_some(),
                velocity_ne: ne,
                velocity_d: vert,
                position_ne: ne,
                position_d: vert,
            },
            sigma: Some(sigma),
        }
    }
}

impl<const R: usize> Estimator for EskfN<R> {
    fn update(&mut self, sensors: &Sensors) -> NavState {
        self.events = [None; EVENTS];
        self.snap = None;
        self.reset = None;
        self.reset_job = false;
        let q_pre = self.nom.q_quat;
        let now = sensors.imu1.t_us;
        self.last_baro_us.get_or_insert(now);
        let r = &sensors.imu1.reading;
        if r.gyro_rads.iter().chain(&r.accel_mps2).all(|v| v.is_finite()) {
            let e = ImuEntry { t_us: now, gyro: r.gyro_rads, accel: r.accel_mps2 };
            if let Some(old) = self.ring.push(e) {
                self.integrate(old);
            }
        }
        while let Some(e) = self.ring.front() {
            if e.t_us.saturating_add(self.delay_us()) > now {
                break;
            }
            self.ring.pop();
            self.integrate(e);
        }
        let buffer_us = self.t.nav_buffer_us;
        let stale = |t_us: u64| t_us.saturating_add(buffer_us) < now;
        let full = self.aiding_set == Aiding::Full;
        let baro = sensors.baro.filter(|_| self.aiding_set != Aiding::Imu);
        if let Some(b) = baro.filter(|b| b.reading.pressure_pa.is_finite() && b.reading.pressure_pa > 0.0) {
            let since = self.last_baro_us.replace(now).unwrap_or(now);
            #[cfg(test)]
            let gap_reinit = !self.baro_gap_reinit_off;
            #[cfg(not(test))]
            let gap_reinit = true;
            if gap_reinit
                && self.aiding_set != Aiding::Imu
                && !self.armed
                && self.tilt_aligned
                && now.saturating_sub(since) >= self.t.nav_aid_timeout_us
            {
                self.reinitialise();
            }
            let w = BaroWait { t_valid_us: b.t_us.saturating_sub(self.t.nav_baro_delay_us), pressure_pa: b.reading.pressure_pa };
            if stale(w.t_valid_us) {
                self.stats.stale = self.stats.stale.wrapping_add(1);
            } else if self.baro_wait.push(w).is_some() {
                self.stats.dropped = self.stats.dropped.wrapping_add(1);
            }
        }
        if let Some(m) = sensors.mag.filter(|_| full).filter(|m| {
            let old = stale(m.t_us);
            if old {
                self.stats.stale = self.stats.stale.wrapping_add(1);
            }
            !old
        }) {
            if m.expected.is_some() {
                self.mag_expected = m.expected;
            }
            let w = MagWait { t_us: m.t_us, field_ut: m.reading.field_ut, expected: m.expected.is_some() };
            let skipped = self.yaw_aligned && m.t_us < self.next_mag_us;
            if !skipped && self.mag_wait.push(w).is_some() {
                self.stats.dropped = self.stats.dropped.wrapping_add(1);
            }
        }
        if let Some(g) = sensors.gnss.filter(|_| full) {
            if stale(g.t_us.saturating_sub(self.t.nav_gps_delay_us)) {
                self.stats.stale = self.stats.stale.wrapping_add(1);
            } else {
                self.gnss_arrival(&g);
            }
        }
        if let Some(g) = sensors.gnss.filter(|_| self.gps_vd) {
            self.vd_arrival(&g);
        }
        let horizon = self.horizon();
        while let Some(b) = self.baro_wait.front() {
            if self.horizon_us.is_none() || b.t_valid_us > horizon {
                break;
            }
            self.baro_wait.pop();
            if !self.tilt_aligned {
                continue;
            }
            let h_abs = isa_height_m(b.pressure_pa);
            let datum = *self.datum_m.get_or_insert(h_abs);
            if self.baro_job.replace(BaroJob { h_b: h_abs - datum, stage: 0 }).is_some() {
                self.stats.replaced = self.stats.replaced.wrapping_add(1);
            }
        }
        while let Some(m) = self.mag_wait.front() {
            if self.horizon_us.is_none() || m.t_us > horizon {
                break;
            }
            self.mag_wait.pop();
            self.mag_due(m);
        }
        if self.aiding_set == Aiding::Imu && self.tilt_aligned && self.horizon_us.is_some() && horizon >= self.next_hold_us {
            self.next_hold_us = horizon.saturating_add(1_000_000 / BARO_RATE_HZ);
            if self.baro_job.replace(BaroJob { h_b: 0.0, stage: 1 }).is_some() {
                self.stats.replaced = self.stats.replaced.wrapping_add(1);
            }
        }
        let aiding = self.horizontal_aiding();
        if self.aiding_prev && !aiding {
            self.hold_ne = [self.nom.p_m[0], self.nom.p_m[1]];
            #[cfg(test)]
            let keep = self.keep_started_at_timeout;
            #[cfg(not(test))]
            let keep = false;
            if !keep {
                self.started = false;
            }
        }
        self.aiding_prev = aiding;
        let (q_before, v_before, p_before) = (self.nom.q_quat, self.nom.v_mps, self.nom.p_m);
        let jobs = if self.realign_at_arming(&q_pre) { 1 } else { self.one_job() };
        self.stats.max_jobs_per_step = self.stats.max_jobs_per_step.max(jobs);
        if self.reset_job {
            self.reset = Some(Reset {
                dq_quat: normalized(qmul(&self.nom.q_quat, &[q_before[0], -q_before[1], -q_before[2], -q_before[3]])),
                dv_mps: core::array::from_fn(|i| self.nom.v_mps[i] - v_before[i]),
                dp_m: core::array::from_fn(|i| self.nom.p_m[i] - p_before[i]),
            });
        }
        if self.tilt_aligned && !self.finite() {
            self.reinitialise();
            self.reset = None;
        }
        self.nav()
    }

    fn origin(&self) -> Option<GeoPoint> {
        self.origin
    }

    fn set_armed(&mut self, armed: bool) {
        if armed != self.armed {
            self.started = false;
            self.gps_job = None;
            self.vd_job = None;
            self.rej_since = [None; 2];
            self.arm_edge = armed;
            if !armed {
                self.arm_f = None;
                self.interval_armed = true;
                self.global_off = false;
            }
            if armed {
                self.fix_hist = Fifo::new();
            }
        }
        self.armed = armed;
    }
}

#[cfg(feature = "sim-fault")]
impl<const R: usize> EskfN<R> {
    pub fn sim_rotate_yaw(&mut self, dpsi_rad: f32) {
        let turn = [cosf(0.5 * dpsi_rad), 0.0, 0.0, sinf(0.5 * dpsi_rad)];
        self.nom.q_quat = normalized(qmul(&turn, &self.nom.q_quat));
    }
}

#[cfg(test)]
pub(crate) mod tests {
    extern crate std;
    use super::*;
    use crate::imu::{ImuReading, ImuSample};
    use crate::mahony_baro::{ISA_GAS_CONSTANT_J_PER_KG_K, ISA_LAPSE_K_M, ISA_P0_PA, ISA_T0_K};
    use fw_core::sample::{BaroReading, BaroSample, GnssReading, MagReading, MagSample};
    use std::collections::VecDeque;
    use std::println;
    use std::vec::Vec;

    pub(crate) const PERIOD_US: u64 = 1_250;
    const BARO_EVERY: u64 = 16;
    const MAG_EVERY: u64 = 8;
    const GNSS_EVERY: u64 = 160;
    pub(crate) const ORIGIN: GeoPoint = GeoPoint { lat_e7: 100_000_000, lon_e7: 1_799_999_000, alt_mm: 100_000 };
    const STRENGTH_UT: f64 = 50.0;
    const INC_DEG: f64 = 60.0;
    const SIGMAS: f32 = 3.0;

    pub(crate) fn expected() -> MagExpected {
        MagExpected {
            strength_ut: STRENGTH_UT as f32,
            inclination_rad: (INC_DEG as f32).to_radians(),
            tol_strength_frac: 0.10,
            tol_inclination_rad: 10.0_f32.to_radians(),
        }
    }

    pub(crate) fn pressure_at(height_m: f64) -> f32 {
        let e = f64::from(GRAVITY_MPS2) / (f64::from(ISA_LAPSE_K_M) * f64::from(ISA_GAS_CONSTANT_J_PER_KG_K));
        let t0 = f64::from(ISA_T0_K);
        (f64::from(ISA_P0_PA) * ((t0 - f64::from(ISA_LAPSE_K_M) * height_m) / t0).powf(e)) as f32
    }

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub(crate) enum Fault {
        None,
        Freeze(u64, u64),
        North(u64, f64),
        Gone(u64, u64),
    }

    pub(crate) struct World {
        pub(crate) k: u64,
        pub(crate) t: Tuning,
        pub(crate) p: [f64; 3],
        pub(crate) v: [f64; 3],
        pub(crate) a: [f64; 3],
        pub(crate) yaw: f64,
        pub(crate) yaw_rate: f64,
        pub(crate) hist: VecDeque<(u64, [f64; 3], [f64; 3], f64)>,
        pub(crate) expected: Option<MagExpected>,
        pub(crate) mag_rot: f64,
        pub(crate) mag_field: (f64, f64),
        pub(crate) gps_every: u64,
        pub(crate) gps_vel: bool,
        pub(crate) std_mm: u32,
        pub(crate) fault: Fault,
        pub(crate) last_fix: Option<GnssReading>,
    }

    impl World {
        pub(crate) fn new(t: &Tuning) -> World {
            World {
                k: 0,
                t: *t,
                p: [0.0; 3],
                v: [0.0; 3],
                a: [0.0; 3],
                yaw: 0.0,
                yaw_rate: 0.0,
                hist: VecDeque::new(),
                expected: Some(expected()),
                mag_rot: 0.0,
                mag_field: (1.0, INC_DEG),
                gps_every: GNSS_EVERY,
                gps_vel: false,
                std_mm: 300,
                fault: Fault::None,
                last_fix: None,
            }
        }

        pub(crate) fn t_us(&self) -> u64 {
            self.k * PERIOD_US
        }

        pub(crate) fn at(&self, t_us: u64) -> ([f64; 3], [f64; 3], f64) {
            let e = self.hist.iter().rev().find(|h| h.0 <= t_us).or(self.hist.front()).copied().unwrap();
            (e.1, e.2, e.3)
        }

        pub(crate) fn step(&mut self) -> Sensors {
            self.k += 1;
            let dt = PERIOD_US as f64 * 1e-6;
            for i in 0..3 {
                self.p[i] += self.v[i] * dt + 0.5 * self.a[i] * dt * dt;
                self.v[i] += self.a[i] * dt;
            }
            self.yaw += self.yaw_rate * dt;
            let t_us = self.t_us();
            self.hist.push_back((t_us, self.p, self.v, self.yaw));
            while self.hist.len() > 1_000 {
                self.hist.pop_front();
            }
            let (c, s) = (self.yaw.cos(), self.yaw.sin());
            let g = f64::from(GRAVITY_MPS2);
            let a = self.a;
            let accel = [c * a[0] + s * a[1], -s * a[0] + c * a[1], a[2] - g].map(|x| x as f32);
            let seq = self.k as u32;
            let imu1 = ImuSample {
                reading: ImuReading { gyro_rads: [0.0, 0.0, self.yaw_rate as f32], accel_mps2: accel, temperature_c: 0.0 },
                t_us,
                seq,
            };
            let baro = self.k.is_multiple_of(BARO_EVERY).then(|| {
                let (p, _, _) = self.at(t_us.saturating_sub(self.t.nav_baro_delay_us));
                BaroSample { reading: BaroReading { pressure_pa: pressure_at(-p[2]), temperature_c: 15.0 }, t_us, seq }
            });
            let mag = self.k.is_multiple_of(MAG_EVERY).then(|| {
                let dec = f64::from(self.t.nav_mag_declination_rad);
                let (sf, inc) = (self.mag_field.0, self.mag_field.1.to_radians());
                let m = [inc.cos() * dec.cos(), inc.cos() * dec.sin(), inc.sin()].map(|x| x * STRENGTH_UT * sf);
                let y = self.yaw + self.mag_rot;
                let (c, s) = (y.cos(), y.sin());
                let mb = [c * m[0] + s * m[1], -s * m[0] + c * m[1], m[2]].map(|x| x as f32);
                MagSample { reading: MagReading { field_ut: mb, temperature_c: 0.0 }, t_us, seq, expected: self.expected }
            });
            let gnss = self.k.is_multiple_of(self.gps_every).then(|| {
                let (mut p, v, _) = self.at(t_us.saturating_sub(self.t.nav_gps_delay_us));
                if let Fault::North(from, m) = self.fault {
                    if t_us >= from {
                        p[0] += m;
                    }
                }
                let (lat, lon) = geo(p);
                let lat = lat + (self.k / self.gps_every % 2) as i32;
                let speed = v[0].hypot(v[1]);
                let course = (v[1].atan2(v[0]).to_degrees().rem_euclid(360.0) * 100.0) as u16;
                let mut r = GnssReading {
                    fix_type: 3,
                    lat_e7: Some(lat),
                    lon_e7: Some(lon),
                    alt_mm: Some(ORIGIN.alt_mm - (p[2] * 1e3) as i32),
                    speed_mm_s: Some((speed * 1e3) as u32),
                    course_cdeg: Some(course % 36_000),
                    sats_used: Some(12),
                    hdop_x100: Some(80),
                    vdop_x100: Some(120),
                    time: None,
                    date: None,
                    lat_std_mm: Some(self.std_mm),
                    lon_std_mm: Some(self.std_mm),
                    alt_std_mm: Some(self.std_mm),
                    vel_ned_mm_s: self.gps_vel.then(|| v.map(|x| (x * 1e3) as i32)),
                };
                if let (Fault::Freeze(from, to), Some(last)) = (self.fault, self.last_fix) {
                    if t_us >= from && t_us < to {
                        r.lat_e7 = last.lat_e7;
                        r.lon_e7 = last.lon_e7;
                        r.speed_mm_s = Some(0);
                        r.vel_ned_mm_s = r.vel_ned_mm_s.map(|_| [0; 3]);
                    }
                }
                self.last_fix = Some(r);
                GnssSample { reading: r, t_us, seq }
            });
            let gnss = gnss.filter(|g| !matches!(self.fault, Fault::Gone(from, to) if g.t_us >= from && g.t_us < to));
            Sensors { imu1, imu2: None, baro, mag, gnss, external: None }
        }
    }

    pub(crate) fn geo(p: [f64; 3]) -> (i32, i32) {
        let f = f64::from(WGS84_FLATTENING_RATIO);
        let a = f64::from(WGS84_A_M);
        let e2 = f * (2.0 - f);
        let lat0 = (f64::from(ORIGIN.lat_e7) * 1e-7).to_radians();
        let w = 1.0 - e2 * lat0.sin().powi(2);
        let (rm, rn) = (a * (1.0 - e2) / (w * w.sqrt()), a / w.sqrt());
        let lat = i64::from(ORIGIN.lat_e7) + ((p[0] / rm).to_degrees() * 1e7).round() as i64;
        let lon = i64::from(ORIGIN.lon_e7) + ((p[1] / (rn * lat0.cos())).to_degrees() * 1e7).round() as i64;
        (lat as i32, ((lon + E7_TURN / 2).rem_euclid(E7_TURN) - E7_TURN / 2) as i32)
    }

    fn run(e: &mut Eskf, w: &mut World, secs: f64, armed: impl Fn(f64) -> bool, mut each: impl FnMut(&Eskf, &NavState, &World)) {
        for _ in 0..(secs * 1e6) as u64 / PERIOD_US {
            let s = w.step();
            e.set_armed(armed(w.t_us() as f64 * 1e-6));
            let nav = e.update(&s);
            each(e, &nav, w);
        }
    }

    pub(crate) fn poison<const R: usize>(e: &mut EskfN<R>) {
        e.nom.v_mps[1] = f32::NAN;
    }

    fn core_bits_all(e: &Eskf) -> Vec<u32> {
        let n = &e.nom;
        let mut b: Vec<u32> = n.q_quat.iter().chain(&n.v_mps).chain(&n.p_m).chain(&n.bg_rads).chain(&n.ba_mps2).map(|x| x.to_bits()).collect();
        b.extend(e.p.iter().flatten().map(|x| x.to_bits()));
        let h = e.horizon_us.unwrap_or(u64::MAX);
        b.extend([h as u32, (h >> 32) as u32, u32::from(e.tilt_aligned), u32::from(e.yaw_aligned), u32::from(e.started), u32::from(e.global_off), u32::from(e.latest_ok)]);
        b
    }

    fn yaw_of(q: &[f32; 4]) -> f64 {
        let r = rotation_norm(q);
        f64::from(r[1][0]).atan2(f64::from(r[0][0]))
    }

    #[test]
    fn new_refuses_a_delay_beyond_the_buffer() {
        let t = Tuning { nav_gps_delay_us: Tuning::DEFAULT.nav_buffer_us + 1, ..Tuning::DEFAULT };
        assert_eq!(Eskf::new(&t).err(), Some(EskfError::DelayBeyondBuffer));
        assert!(Eskf::new(&Tuning::DEFAULT).is_ok());
    }

    #[test]
    fn a_delay_equal_to_the_buffer_is_accepted() {
        let t = Tuning { nav_gps_delay_us: Tuning::DEFAULT.nav_buffer_us, ..Tuning::DEFAULT };
        assert!(Eskf::new(&t).is_ok());
    }

    #[test]
    fn with_gps_vd_refuses_a_zero_predict_period_and_an_s_ring_too_short_and_accepts_the_exact_size() {
        let zero = Tuning { nav_predict_us: 0, ..Tuning::DEFAULT };
        assert_eq!(Eskf::with_gps_vd(&zero).err(), Some(EskfError::RingTooSmall));
        let long = Tuning { nav_buffer_us: Tuning::DEFAULT.nav_buffer_us + Tuning::DEFAULT.nav_predict_us, ..Tuning::DEFAULT };
        assert_eq!(Eskf::with_gps_vd(&long).err(), Some(EskfError::RingTooSmall));
        assert!(Eskf::with_gps_vd(&Tuning::DEFAULT).is_ok());
    }

    #[test]
    fn o1_ned_from_geo_across_the_wrap_and_by_hand() {
        let o = GeoPoint { lat_e7: 0, lon_e7: 1_799_999_000, alt_mm: 0 };
        let p = GeoPoint { lat_e7: 10_000, lon_e7: -1_799_999_000, alt_mm: -2_500 };
        let ned = ned_from_geo_m(&o, &p);
        let a = 6_378_137.0_f64;
        let e2 = (1.0 / 298.257_223_563) * (2.0 - 1.0 / 298.257_223_563);
        let east = a * 0.0002_f64.to_radians();
        let north = a * (1.0 - e2) * 0.001_f64.to_radians();
        println!("o1: ned {ned:?}, by hand [{north:.4}, {east:.4}, 2.5]");
        assert!((f64::from(ned[0]) - north).abs() < 0.01 && (f64::from(ned[1]) - east).abs() < 0.01);
        assert_eq!(ned[2], 2.5);
        let back = ned_from_geo_m(&p, &o);
        assert!((back[1] + ned[1]).abs() < 0.01, "{back:?}");
    }

    #[test]
    fn geo_from_ned_round_trips_ned_from_geo() {
        let origins = [ORIGIN, GeoPoint { lat_e7: -337_000_000, lon_e7: 1_799_999_000, alt_mm: 12_345 }, GeoPoint { lat_e7: 600_000_000, lon_e7: -1_799_999_500, alt_mm: -50 }];
        for o in origins {
            assert_eq!(geo_from_ned(&o, [0.0; 3]), o);
            for (dn, de, dalt) in [(1, 1, 1), (180_000, -150_000, 30_000), (-170_000, 160_000, -2_500), (5, -300_000, 0)] {
                let p = GeoPoint { lat_e7: o.lat_e7 + dn, lon_e7: ((i64::from(o.lon_e7) + de + E7_TURN / 2).rem_euclid(E7_TURN) - E7_TURN / 2) as i32, alt_mm: o.alt_mm + dalt };
                let back = geo_from_ned(&o, ned_from_geo_m(&o, &p));
                let dlon = (i64::from(back.lon_e7) - i64::from(p.lon_e7) + E7_TURN / 2).rem_euclid(E7_TURN) - E7_TURN / 2;
                assert!((back.lat_e7 - p.lat_e7).abs() <= 1 && dlon.abs() <= 1 && (back.alt_mm - p.alt_mm).abs() <= 1, "{o:?} {p:?} {back:?}");
            }
        }
    }

    #[test]
    fn c11_health_boundaries_h_against_finite_differences_of_the_innovation_and_a_known_yaw_recovery() {
        let e = expected();
        let inc = e.inclination_rad;
        let field = |sf: f32, inc: f32| [sf * e.strength_ut * cosf(inc), 0.0, sf * e.strength_ut * sinf(inc)];
        let d = 1e-3;
        assert!(healthy(&field(1.0 + e.tol_strength_frac - d, inc), &e));
        assert!(!healthy(&field(1.0 + e.tol_strength_frac + d, inc), &e));
        assert!(healthy(&field(1.0 - e.tol_strength_frac + d, inc), &e));
        assert!(!healthy(&field(1.0 - e.tol_strength_frac - d, inc), &e));
        assert!(healthy(&field(1.0, inc + e.tol_inclination_rad - d), &e));
        assert!(!healthy(&field(1.0, inc + e.tol_inclination_rad + d), &e));
        assert!(!healthy(&field(1.0, inc - e.tol_inclination_rad - d), &e));
        let dec = Tuning::DEFAULT.nav_mag_declination_rad;
        let axis_q = |ax: usize, ang: f32| {
            let mut q = [cosf(0.5 * ang), 0.0, 0.0, 0.0];
            q[ax + 1] = sinf(0.5 * ang);
            q
        };
        let (mut worst, mut n, mut h60) = (0.0f32, 0, None);
        for inc_deg in [0.0f32, 60.0, 75.0] {
            let inc = inc_deg.to_radians();
            let m_ned = [cosf(inc) * cosf(dec), cosf(inc) * sinf(dec), sinf(inc)].map(|x| x * e.strength_ut);
            for (roll, pitch) in [(0.0f32, 0.0f32), (30.0, 0.0), (0.0, 30.0), (-30.0, 0.0), (21.0, -21.0)] {
                for k in 0..8 {
                    let yaw = (k as f32 * 45.0 + 10.0).to_radians();
                    let q_true = qmul(&qmul(&axis_q(2, yaw), &axis_q(1, pitch.to_radians())), &axis_q(0, roll.to_radians()));
                    let r = rotation_norm(&q_true);
                    let m_b: [f32; 3] = core::array::from_fn(|i| (0..3).map(|j| r[j][i] * m_ned[j]).sum());
                    let err = 3.0f32.to_radians();
                    let q = normalized(qmul(&[cosf(0.5 * err), 0.6 * sinf(0.5 * err), -0.48 * sinf(0.5 * err), 0.64 * sinf(0.5 * err)], &q_true));
                    let h = yaw_jacobian_ratio(&q, &m_b).expect("a horizontal field");
                    if inc_deg == 60.0 && roll == 0.0 && pitch == 0.0 && k == 0 {
                        h60 = Some(yaw_jacobian_ratio(&q_true, &m_b).unwrap());
                    }
                    for j in 0..3 {
                        let eps = 1e-3f32;
                        let mut dq = [1.0, 0.0, 0.0, 0.0];
                        dq[j + 1] = 0.5 * eps;
                        let up = yaw_innov_rad(&normalized(qmul(&dq, &q)), &m_b, dec);
                        dq[j + 1] = -0.5 * eps;
                        let dn = yaw_innov_rad(&normalized(qmul(&dq, &q)), &m_b, dec);
                        let fd = -wrap(up - dn) / (2.0 * eps);
                        worst = worst.max(fabsf(fd - h[j]) / fabsf(h[j]).max(1.0));
                        n += 1;
                    }
                }
            }
        }
        println!("c11: H against finite differences of the innovation, {n} entries, worst relative difference {worst:e}; H at 60 deg, level {h60:?}");
        assert!(worst < 2e-3, "H differs by {worst}");
        assert_eq!(yaw_jacobian_ratio(&[1.0, 0.0, 0.0, 0.0], &[0.0, 0.0, 50.0]), None);
        let t = Tuning::DEFAULT;
        let mut f = Eskf::new(&t).unwrap();
        let mut w = World::new(&t);
        w.yaw = 40.0_f64.to_radians();
        let mut err = None;
        run(&mut f, &mut w, 3.0, |_| false, |f, nav, w| {
            if f.yaw_aligned() {
                err = Some(wrap((yaw_of(&nav.attitude_quat) - w.at(nav.t_us).2) as f32).to_degrees());
            }
        });
        println!("c11: known-yaw recovery, error {err:?} deg");
        assert!(err.unwrap().abs() < 0.1);
    }

    #[test]
    fn c12_b4_a_burst_still_gives_one_heavy_job_per_step_and_the_queue_drains() {
        let t = Tuning::DEFAULT;
        let mut f = Eskf::new(&t).unwrap();
        let mut w = World::new(&t);
        w.v = [1.0, 0.5, 0.0];
        run(&mut f, &mut w, 10.0, |_| true, |_, _, _| {});
        assert!(f.stats().gps_pos_fused > 0 && f.stats().mag_fused > 0 && f.stats().baro_fused > 0, "{:?}", f.stats());
        let before = *f.stats();
        let mut max_queue = 0;
        for _ in 0..2_000_000 / PERIOD_US {
            let mut s = w.step();
            let k = w.k;
            let (p, _, _) = w.at(w.t_us() - t.nav_gps_delay_us);
            let (lat, lon) = geo(p);
            s.baro = Some(BaroSample { reading: BaroReading { pressure_pa: pressure_at(-p[2]), temperature_c: 15.0 }, t_us: w.t_us(), seq: k as u32 });
            if s.mag.is_none() {
                let mut m = w.clone_mag();
                m.t_us = w.t_us();
                s.mag = Some(m);
            }
            if s.gnss.is_none() {
                let mut r = w.last_fix.unwrap();
                r.lat_e7 = Some(lat);
                r.lon_e7 = Some(lon);
                s.gnss = Some(GnssSample { reading: r, t_us: w.t_us(), seq: k as u32 });
            }
            f.set_armed(true);
            f.update(&s);
            let q = usize::from(f.gps_job.is_some()) + usize::from(f.baro_job.is_some()) + usize::from(f.mag_job.is_some());
            max_queue = max_queue.max(q);
        }
        assert_eq!(f.stats().max_jobs_per_step, 1, "I2: more than one heavy job in a step");
        let mut drained = None;
        let limit = (t.nav_gps_delay_us / PERIOD_US) as usize + 16;
        for i in 0..limit + 16 {
            let mut s = w.step();
            s.baro = None;
            s.mag = None;
            s.gnss = None;
            f.update(&s);
            let empty = f.baro_wait.len == 0 && f.mag_wait.len == 0;
            if drained.is_none() && empty && f.gps_job.is_none() && f.baro_job.is_none() && f.mag_job.is_none() {
                drained = Some(i + 1);
            }
        }
        println!(
            "c12: burst: queue depth max {max_queue} kinds, replaced {} (normal rates: {}), drained {drained:?} steps after",
            f.stats().replaced,
            before.replaced
        );
        assert_eq!(before.replaced, 0, "at normal rates no job is replaced unprocessed");
        assert!(drained.is_some_and(|n| n <= limit), "queue did not drain: {drained:?}");
        assert_eq!(f.stats().max_jobs_per_step, 1);
    }

    impl World {
        fn clone_mag(&self) -> MagSample {
            let dec = f64::from(self.t.nav_mag_declination_rad);
            let inc = INC_DEG.to_radians();
            let m = [inc.cos() * dec.cos(), inc.cos() * dec.sin(), inc.sin()].map(|x| x * STRENGTH_UT);
            let (c, s) = (self.yaw.cos(), self.yaw.sin());
            let mb = [c * m[0] + s * m[1], -s * m[0] + c * m[1], m[2]].map(|x| x as f32);
            MagSample { reading: MagReading { field_ut: mb, temperature_c: 0.0 }, t_us: 0, seq: 0, expected: self.expected }
        }
    }

    #[test]
    fn c3_without_the_expected_field_heading_and_ne_are_never_valid_and_gps_never_fused() {
        let t = Tuning::DEFAULT;
        let mut f = Eskf::new(&t).unwrap();
        let mut w = World::new(&t);
        w.expected = None;
        w.v = [2.0, 0.0, 0.0];
        let mut bad = 0;
        run(&mut f, &mut w, 30.0, |s| s > 5.0, |_, nav, _| {
            bad += usize::from(nav.valid.heading || nav.valid.velocity_ne || nav.valid.position_ne);
        });
        let s = f.stats();
        println!("c3: {s:?}");
        assert_eq!(bad, 0);
        assert_eq!((s.gps_pos_fused, s.gps_vel_fused, s.gps_resets, s.yaw_aligns), (0, 0, 0, 0));
        assert!(s.gps_prealign > 100);
    }

    #[test]
    fn c5_no_gps_before_alignment_none_disarmed_and_src9_at_the_first_epoch_after_arming() {
        let t = Tuning::DEFAULT;
        let mut f = Eskf::new(&t).unwrap();
        let mut w = World::new(&t);
        w.expected = None;
        w.v = [1.0, 0.0, 0.0];
        run(&mut f, &mut w, 10.0, |s| s > 2.0, |_, _, _| {});
        let s0 = *f.stats();
        assert!(s0.gps_prealign > 0 && s0.gps_pos_fused == 0 && s0.gps_resets == 0, "{s0:?}");
        w.expected = Some(expected());
        let mut first_gps_event = None;
        run(&mut f, &mut w, 5.0, |s| s > 2.0, |f, _, _| {
            if first_gps_event.is_none() {
                first_gps_event = f.events().find(|e| e.src <= code::VE || e.src == code::GPS_RESET).copied();
            }
        });
        println!("c5: before alignment {s0:?}; first GNSS event after it {first_gps_event:?}");
        assert_eq!(first_gps_event.map(|e| e.src), Some(code::GPS_RESET));
        let s1 = *f.stats();
        run(&mut f, &mut w, 3.0, |_| false, |_, nav, _| assert!(!nav.valid.position_ne && !nav.valid.heading));
        let s2 = *f.stats();
        assert_eq!((s2.gps_pos_fused, s2.gps_vel_fused), (s1.gps_pos_fused, s1.gps_vel_fused));
        assert!(s2.gps_disarmed > s1.gps_disarmed);
        run(&mut f, &mut w, 1.0, |_| true, |_, _, _| {});
        assert_eq!(f.stats().gps_resets, s2.gps_resets + 1);
    }

    fn fix(t_us: u64, std_mm: Option<u32>, fix_type: u8) -> GnssSample {
        let reading = GnssReading {
            fix_type,
            lat_e7: Some(ORIGIN.lat_e7),
            lon_e7: Some(ORIGIN.lon_e7),
            alt_mm: Some(ORIGIN.alt_mm),
            speed_mm_s: None,
            course_cdeg: None,
            sats_used: None,
            hdop_x100: None,
            vdop_x100: None,
            time: None,
            date: None,
            lat_std_mm: std_mm,
            lon_std_mm: std_mm,
            alt_std_mm: None,
            vel_ned_mm_s: None,
        };
        GnssSample { reading, t_us, seq: 0 }
    }

    #[test]
    fn the_first_fix_only_starts_the_interval_rule_and_the_origin_latches_at_the_second_with_the_filters_d_unaligned() {
        let mut f = Eskf::new(&Tuning::DEFAULT).unwrap();
        f.nom.p_m[2] = -2.0;
        assert!(!f.yaw_aligned && !f.armed);
        f.gnss_arrival(&fix(1_000_000, Some(500), 3));
        assert_eq!((f.origin, f.stats.gps_unaccepted, f.stats.gps_prealign), (None, 1, 0));
        f.gnss_arrival(&fix(1_200_000, Some(500), 3));
        assert_eq!((f.stats.gps_unaccepted, f.stats.gps_prealign), (1, 1));
        assert_eq!(f.origin, Some(GeoPoint { alt_mm: ORIGIN.alt_mm - 2000, ..ORIGIN }));
    }

    #[test]
    fn a_fix_without_the_accuracy_becomes_the_previous_fix_and_one_below_type_3_does_not() {
        let mut f = Eskf::new(&Tuning::DEFAULT).unwrap();
        f.gnss_arrival(&fix(1_000_000, None, 3));
        assert_eq!((f.origin, f.stats.gps_unaccepted), (None, 1));
        f.gnss_arrival(&fix(1_200_000, Some(500), 3));
        assert_eq!((f.origin.is_some(), f.stats.gps_unaccepted), (true, 1));
        let mut g = Eskf::new(&Tuning::DEFAULT).unwrap();
        g.gnss_arrival(&fix(1_000_000, Some(500), 2));
        g.gnss_arrival(&fix(1_200_000, Some(500), 3));
        assert_eq!((g.origin, g.stats.gps_unaccepted), (None, 2));
    }

    #[test]
    fn any_change_of_the_armed_state_drops_the_queued_jobs_and_the_reject_timers_and_no_change_keeps_them() {
        let job = GpsJob { plan: GpsPlan::Reset, ne: [0.0; 2], sigma_ne: [1.0; 2], vel: None };
        let mut f = Eskf::with_gps_vd(&Tuning::DEFAULT).unwrap();
        for armed in [true, true, false, false, true] {
            f.started = true;
            f.gps_job = Some(job);
            f.vd_job = Some((1.0, 1.0));
            f.rej_since = [Some(1), Some(2)];
            let edge = armed != f.armed;
            f.set_armed(armed);
            assert_eq!(f.started, !edge, "armed {armed}");
            assert_eq!(f.gps_job.is_none(), edge, "armed {armed}");
            assert_eq!(f.vd_job.is_none(), edge, "armed {armed}");
            assert_eq!(f.rej_since == [None; 2], edge, "armed {armed}");
        }
    }

    #[test]
    fn reinitialisation_goes_back_to_not_aligned_keeping_the_origin_the_datum_the_buffers_and_the_counters() {
        let (mut f, _) = flying(&Tuning::DEFAULT, 10.0, [1.0, 0.0, 0.0]);
        assert!(f.tilt_aligned && f.yaw_aligned && f.origin.is_some() && f.datum_m.is_some() && f.ring.len > 0 && f.fix_hist.len > 0);
        let (origin, datum, stats) = (f.origin, f.datum_m, f.stats);
        let lens = |f: &Eskf| [f.ring.len, f.baro_wait.len, f.mag_wait.len, f.fix_hist.len];
        let before = lens(&f);
        f.reinitialise();
        assert!(!f.tilt_aligned && !f.yaw_aligned);
        assert_eq!((f.origin, f.datum_m), (origin, datum));
        assert_eq!(f.stats, EskfStats { reinits: stats.reinits + 1, ..stats });
        assert_eq!(lens(&f), before);
    }

    #[test]
    fn the_yaw_row_is_refused_when_the_horizontal_field_is_below_sqrt_epsilon_of_the_field_and_wrap_keeps_minus_pi_to_pi() {
        let q = [1.0, 0.0, 0.0, 0.0];
        let edge = sqrtf(f32::EPSILON);
        let field = |horizontal: f32| [horizontal * 50.0, 0.0, 50.0 * sqrtf(1.0 - horizontal * horizontal)];
        assert_eq!(yaw_jacobian_ratio(&q, &field(0.5 * edge)), None);
        assert!(yaw_jacobian_ratio(&q, &field(2.0 * edge)).is_some());
        assert_eq!(yaw_jacobian_ratio(&q, &[f32::NAN, 0.0, 50.0]), None);
        assert_eq!((wrap(PI), wrap(-PI), wrap(0.0)), (PI, -PI, 0.0));
        assert!(wrap(PI + 0.5) < -PI + 0.6 && wrap(PI + 0.5) > -PI);
        assert!(wrap(-PI - 0.5) > PI - 0.6 && wrap(-PI - 0.5) < PI);
    }

    #[test]
    fn a_push_into_a_full_fifo_drops_and_returns_the_oldest_and_keeps_the_order() {
        let mut b = Fifo::<u32, 3>::new();
        assert_eq!((b.push(1), b.push(2), b.push(3)), (None, None, None));
        assert!(b.full());
        assert_eq!((b.push(4), b.len), (Some(1), 3));
        assert_eq!([b.get(0), b.get(1), b.get(2)], [2, 3, 4]);
        assert_eq!((b.pop(), b.front()), (Some(2), Some(3)));
    }

    #[test]
    fn i4_a_1_hz_stream_is_refused_at_the_default_and_fused_after_lowering_the_rate() {
        let fused = |t: &Tuning| {
            let mut f = Eskf::new(t).unwrap();
            let mut w = World::new(t);
            w.gps_every = 800;
            run(&mut f, &mut w, 20.0, |_| true, |_, _, _| {});
            *f.stats()
        };
        let d = fused(&Tuning::DEFAULT);
        let low = fused(&Tuning { nav_gps_min_rate_hz: 0.9, ..Tuning::DEFAULT });
        println!("i4: default {} fused / {} unaccepted; lowered {} fused", d.gps_pos_fused, d.gps_unaccepted, low.gps_pos_fused);
        assert_eq!(d.gps_pos_fused + d.gps_resets, 0);
        assert!(low.gps_pos_fused > 0 && low.gps_resets == 1);
    }

    #[test]
    fn g4_a_stream_alternating_178_and_219_ms_is_accepted_on_every_epoch_and_the_old_bound_refuses_the_long_half() {
        let run_stream = |t: &Tuning| {
            let mut f = Eskf::new(t).unwrap();
            let mut w = World::new(t);
            w.v = [2.0, 0.0, 0.0];
            w.gps_every = 1;
            let (mut next, mut long) = (142u64, false);
            let mut epochs = 0u32;
            for _ in 0..40_000_000 / PERIOD_US {
                let mut s = w.step();
                if w.k == next {
                    next += if long { 175 } else { 142 };
                    long = !long;
                    epochs += 1;
                } else {
                    s.gnss = None;
                }
                f.set_armed(true);
                f.update(&s);
            }
            assert_eq!(f.stats().gps_epochs, epochs);
            *f.stats()
        };
        let new = run_stream(&Tuning::DEFAULT);
        let old = run_stream(&Tuning { nav_gps_min_rate_hz: 1000.0 / 215.0, ..Tuning::DEFAULT });
        println!(
            "g4: {} epochs: default {} unaccepted ({} fused, {} resets); the old 1000/215: {} unaccepted ({} fused)",
            new.gps_epochs, new.gps_unaccepted, new.gps_pos_fused, new.gps_resets, old.gps_unaccepted, old.gps_pos_fused
        );
        assert_eq!(new.gps_unaccepted, 1);
        assert!(new.gps_pos_fused > 100 && new.gps_resets == 1);
        assert!(old.gps_unaccepted > new.gps_epochs / 3, "the control: the 219 ms half is refused at 215");
    }

    fn m10_stream(without_std: bool) -> EskfStats {
        let t = Tuning::DEFAULT;
        let mut f = Eskf::new(&t).unwrap();
        let mut w = World::new(&t);
        w.v = [2.0, 0.0, 0.0];
        w.gps_every = 160;
        let mut epochs = 0u32;
        for _ in 0..40_000_000 / PERIOD_US {
            let mut s = w.step();
            if let Some(g) = s.gnss.as_mut() {
                epochs += 1;
                let r = &mut g.reading;
                (r.hdop_x100, r.vdop_x100, r.time, r.date) = (None, None, None, None);
                (r.lat_std_mm, r.lon_std_mm, r.alt_std_mm) = (Some(1_500), Some(1_500), Some(2_500));
                if without_std {
                    r.lat_std_mm = None;
                }
            }
            f.set_armed(true);
            f.update(&s);
        }
        let stats = *f.stats();
        assert_eq!(stats.gps_epochs, epochs);
        stats
    }

    #[test]
    fn m10_5_hz_epochs_with_lat_and_lon_std_both_hacc_are_accepted_and_without_the_std_refused() {
        let m10 = m10_stream(false);
        let control = m10_stream(true);
        println!(
            "m10: {} epochs: {} unaccepted ({} fused, {} resets); control without lat_std: {} unaccepted ({} fused)",
            m10.gps_epochs, m10.gps_unaccepted, m10.gps_pos_fused, m10.gps_resets, control.gps_unaccepted, control.gps_pos_fused
        );
        assert_eq!(m10.gps_epochs, 200);
        assert_eq!(m10.gps_unaccepted, 1);
        assert!(m10.gps_pos_fused > 100 && m10.gps_resets == 1);
        assert_eq!(control.gps_unaccepted, control.gps_epochs);
        assert_eq!((control.gps_pos_fused, control.gps_resets), (0, 0));
    }

    fn flying(t: &Tuning, secs: f64, v: [f64; 3]) -> (Eskf, World) {
        let mut f = Eskf::new(t).unwrap();
        let mut w = World::new(t);
        w.v = v;
        run(&mut f, &mut w, secs, |_| true, |_, _, _| {});
        (f, w)
    }

    #[test]
    fn c6_a_frozen_fix_armed_is_screened_ne_drops_at_the_timeout_and_returns_after_a_fusion_or_reset() {
        let t = Tuning::DEFAULT;
        let (mut f, mut w) = flying(&t, 20.0, [2.0, 0.0, 0.0]);
        let (from, to) = (w.t_us(), w.t_us() + 10_000_000);
        w.fault = Fault::Freeze(from, to);
        let s0 = *f.stats();
        let mut drop = None;
        let mut last_valid = None;
        run(&mut f, &mut w, 10.0, |_| true, |_, nav, _| {
            if nav.valid.position_ne && drop.is_none() {
                last_valid = Some(nav.t_us);
            } else if drop.is_none() && !nav.valid.position_ne {
                drop = Some(nav.t_us);
            }
        });
        let s1 = *f.stats();
        let early_reset = s1.gps_resets > s0.gps_resets;
        let (mut fused_or_reset, mut outcome, mut back) = (early_reset, early_reset.then_some("reset"), None);
        run(&mut f, &mut w, 8.0, |_| true, |f, nav, _| {
            for e in f.events() {
                let pos = e.src == code::GPS_N || e.src == code::GPS_E;
                if outcome.is_none() && (pos || e.src == code::GPS_RESET) && e.ok != code::SCREENED {
                    outcome = Some(match (e.src, e.ok) {
                        (code::GPS_RESET, _) => "reset",
                        (_, code::FUSED) => "fused",
                        _ => "gated (C3 reset after the timeout)",
                    });
                }
                fused_or_reset |= (pos && e.ok == code::FUSED) || e.src == code::GPS_RESET;
            }
            if back.is_none() && nav.valid.position_ne {
                back = Some((nav.t_us, fused_or_reset));
            }
        });
        let horizon_from = from - t.nav_gps_delay_us;
        println!(
            "c6: screened {} epochs; NE dropped {:?} s after the hold began (horizon); the first fresh epoch: {outcome:?}; \
             NE back {:?} s after the hold began; stats {:?}",
            s1.gps_e1s - s0.gps_e1s,
            drop.map(|d| (d - horizon_from) as f64 * 1e-6),
            back.map(|b| (b.0 - horizon_from) as f64 * 1e-6),
            f.stats()
        );
        assert_eq!(s1.gps_e1s - s0.gps_e1s, 49, "every frozen epoch but the first (which repeats a moving fix) screened");
        let d = drop.expect("NE dropped") - horizon_from;
        assert!(d >= t.nav_aid_timeout_us - GNSS_EVERY * PERIOD_US && d <= t.nav_aid_timeout_us + GNSS_EVERY * PERIOD_US, "dropped at {d} us");
        assert!(last_valid.is_some_and(|v| v < from - t.nav_gps_delay_us + t.nav_aid_timeout_us + GNSS_EVERY * PERIOD_US));
        let (_, after_fusion) = back.expect("NE returns");
        assert!(after_fusion, "NE returned without an accepted fusion or a reset");
        assert!(outcome.is_some());
    }

    #[test]
    fn c6_disarmed_repeats_are_not_screened() {
        let t = Tuning::DEFAULT;
        let mut f = Eskf::new(&t).unwrap();
        let mut w = World::new(&t);
        w.fault = Fault::Freeze(2_000_000, 12_000_000);
        run(&mut f, &mut w, 12.0, |_| false, |_, _, _| {});
        let s = f.stats();
        assert_eq!((s.gps_e1s, s.gps_pos_fused), (0, 0), "{s:?}");
        assert!(s.gps_disarmed > 40);
    }

    #[test]
    fn c7_a_one_axis_fault_of_ten_sigma_held_resets_at_the_timeout() {
        let t = Tuning::DEFAULT;
        let (mut f, mut w) = flying(&t, 10.0, [0.0; 3]);
        let sigma = (f64::from(w.std_mm) * 1e-3).max(f64::from(t.nav_gps_pos_sigma_min_m));
        w.fault = Fault::North(w.t_us(), 10.0 * sigma);
        let mut first_rej = None;
        let mut reset = None;
        run(&mut f, &mut w, 7.0, |_| true, |f, nav, _| {
            for e in f.events() {
                if e.src == code::GPS_N && e.ok == code::GATED && first_rej.is_none() {
                    first_rej = Some(nav.t_us);
                }
                if e.src == code::GPS_RESET && reset.is_none() {
                    reset = Some(nav.t_us);
                }
            }
        });
        let (a, b) = (first_rej.expect("rejected"), reset.expect("reset"));
        println!("c7: first rejection to reset {} s; east gated {}", (b - a) as f64 * 1e-6, f.stats().gps_pos_gated);
        assert!(b - a >= t.nav_aid_timeout_us && b - a <= t.nav_aid_timeout_us + GNSS_EVERY * PERIOD_US);
        let (p, _, _) = w.at(f.horizon());
        assert!((f64::from(f.nom.p_m[0]) - (p[0] + 10.0 * sigma)).abs() < 3.0 * sigma, "position follows the faulted fix");
    }

    #[test]
    fn c8_a_compass_turned_90_deg_after_alignment_while_armed_latches_gnss_off_instead_of_resetting_the_yaw() {
        let t = Tuning::DEFAULT;
        let mut out = std::string::String::new();
        for secs in [10.0, 60.0] {
            let (mut f, mut w) = flying(&t, secs, [0.0; 3]);
            w.mag_rot = 90.0_f64.to_radians();
            let sig = (f.sigmas().att_rad[2], f.sigmas().gyro_bias_rads[2]);
            run(&mut f, &mut w, 8.0, |_| true, |_, _, _| {});
            out += &std::format!(" after {secs} s: yaw sigma {:.3} rad, bg_z sigma {:.4} rad/s, gated {}, resets {};", sig.0, sig.1, f.stats().mag_gated, f.stats().yaw_resets);
        }
        println!("c8:{out}");
        let (mut f, mut w) = flying(&t, 10.0, [0.0; 3]);
        w.mag_rot = 90.0_f64.to_radians();
        let t0 = f.horizon();
        let (mut follow, mut valid_wrong, mut first_invalid, mut resets_at) = (None, 0.0f64, None, Vec::new());
        run(&mut f, &mut w, 40.0, |_| true, |f, nav, w| {
            let truth = w.at(nav.t_us).2;
            let est = yaw_of(&nav.attitude_quat);
            let to_compass = wrap((est - truth - 90f64.to_radians()) as f32).abs().to_degrees();
            let to_truth = wrap((est - truth) as f32).abs().to_degrees();
            let s = (nav.t_us.saturating_sub(t0)) as f64 * 1e-6;
            if follow.is_none() && to_compass < 15.0 {
                follow = Some(s);
            }
            if nav.valid.heading && to_truth > 15.0 {
                valid_wrong += PERIOD_US as f64 * 1e-6;
            }
            if first_invalid.is_none() && !nav.valid.heading {
                first_invalid = Some(s);
            }
            if f.events().any(|e| e.src == code::YAW_RESET) {
                resets_at.push(s);
            }
        });
        println!(
            "c8/I3: turned 10 s after alignment: yaw within 15 deg of the turned compass after {follow:?} s; yaw resets at \
             {resets_at:?} s; gated {} fused {}; heading first invalid at {first_invalid:?} s; heading valid while more than 15 deg \
             from truth {valid_wrong:.2} s (of 40 s)",
            f.stats().mag_gated,
            f.stats().mag_fused
        );
        let (mut f, mut w) = flying(&t, 60.0, [0.0; 3]);
        assert!(f.stats().gps_pos_fused > 0 && f.nav().valid.position_ne && f.nav().valid.heading);
        w.mag_rot = 90.0_f64.to_radians();
        let (mut first_gated, mut latch, mut flags_true_after, mut fused_events_after) = (None, None::<(u64, f32)>, 0u32, 0u32);
        let mut at_latch = None;
        run(&mut f, &mut w, 8.0, |_| true, |f, nav, _| {
            for e in f.events() {
                if e.src == code::MAG_YAW && e.ok == code::GATED && first_gated.is_none() {
                    first_gated = Some(nav.t_us);
                }
                if e.src == code::YAW_RESET {
                    assert_eq!(e.ok, code::GATED, "no Src 8 record with Ok 1 while armed");
                    assert!(latch.is_none(), "one Src 8 record for the latch");
                    latch = Some((nav.t_us, e.inn_meas));
                    at_latch = Some(*f.stats());
                }
            }
            if latch.is_some() {
                let v = nav.valid;
                flags_true_after += u32::from(v.heading || v.velocity_ne || v.position_ne);
                fused_events_after += f.events().filter(|e| matches!(e.src, code::GPS_N | code::GPS_E | code::VN | code::VE | code::GPS_RESET)).count() as u32;
            }
        });
        let (a, (b, inn)) = (first_gated.expect("gated"), latch.unwrap_or_else(|| panic!("no Src 8 latch record: {:?}", f.stats())));
        let (s_latch, s_end) = (at_latch.unwrap(), *f.stats());
        println!(
            "c8: first gated to latch {} s; innovation {inn:.3} rad; yaw resets {}; gps fused pos/vel/resets {}/{}/{} -> {}/{}/{}; \
             epochs not fused after the latch {}",
            (b - a) as f64 * 1e-6,
            s_end.yaw_resets,
            s_latch.gps_pos_fused,
            s_latch.gps_vel_fused,
            s_latch.gps_resets,
            s_end.gps_pos_fused,
            s_end.gps_vel_fused,
            s_end.gps_resets,
            s_end.gps_disarmed - s_latch.gps_disarmed
        );
        assert!(b - a >= t.nav_aid_timeout_us && b - a <= t.nav_aid_timeout_us + t.nav_mag_fuse_us);
        assert!(inn.abs() > 1.0, "the innovation is the compass's disagreement: {inn}");
        assert_eq!(s_end.yaw_resets, 0);
        assert!(f.global_off && !f.started);
        assert_eq!((s_end.gps_pos_fused, s_end.gps_vel_fused, s_end.gps_resets), (s_latch.gps_pos_fused, s_latch.gps_vel_fused, s_latch.gps_resets));
        assert!(s_end.gps_disarmed > s_latch.gps_disarmed, "the epochs after the latch are counted");
        assert_eq!((flags_true_after, fused_events_after), (0, 0));
        w.mag_rot = 0.0;
        run(&mut f, &mut w, 8.0, |_| true, |_, nav, _| assert!(!nav.valid.heading && !nav.valid.position_ne && !nav.valid.velocity_ne));
        assert!(f.global_off && f.stats().yaw_resets == 0 && f.stats().gps_resets == s_end.gps_resets);
        w.mag_rot = 90.0_f64.to_radians();
        run(&mut f, &mut w, 6.0, |_| true, |_, _, _| {});
        let before = f.stats().yaw_resets;
        run(&mut f, &mut w, 3.0, |_| false, |_, _, _| {});
        assert!(!f.global_off);
        println!("c8: after the disarm edge, yaw resets {before} -> {}", f.stats().yaw_resets);
        assert_eq!(f.stats().yaw_resets, before + 1);
        let gr = f.stats().gps_resets;
        run(&mut f, &mut w, 10.0, |_| true, |_, _, _| {});
        assert!(f.stats().gps_resets > gr && !f.global_off && f.started && f.nav().valid.position_ne);
    }

    #[test]
    fn c8b_disarmed_a_compass_turned_90_deg_after_alignment_still_resets_the_yaw_at_the_timeout_with_the_biases() {
        let t = Tuning::DEFAULT;
        let mut f = Eskf::new(&t).unwrap();
        let mut w = World::new(&t);
        run(&mut f, &mut w, 60.0, |_| false, |_, _, _| {});
        w.mag_rot = 90.0_f64.to_radians();
        let (mut first_gated, mut reset, mut biases) = (None, None, None);
        run(&mut f, &mut w, 8.0, |_| false, |f, nav, _| {
            for e in f.events() {
                if e.src == code::MAG_YAW && e.ok == code::GATED && first_gated.is_none() {
                    first_gated = Some(nav.t_us);
                }
                if e.src == code::YAW_RESET && reset.is_none() {
                    assert_eq!(e.ok, code::FUSED);
                    reset = Some(nav.t_us);
                    biases = Some(f.biases());
                }
            }
        });
        let (a, b) = (first_gated.expect("gated"), reset.unwrap_or_else(|| panic!("no yaw reset: {:?}", f.stats())));
        let Biases { bg_rads: bg, ba_mps2: ba } = biases.unwrap();
        println!("c8b: first gated to reset {} s; biases at the reset {bg:?} {ba:?}; resets {}", (b - a) as f64 * 1e-6, f.stats().yaw_resets);
        assert_eq!(f.stats().yaw_resets, 1);
        assert!(!f.global_off);
        assert!(b - a >= t.nav_aid_timeout_us && b - a <= t.nav_aid_timeout_us + t.nav_mag_fuse_us);
        assert_eq!((bg[2], ba[0], ba[1]), (0.0, 0.0, 0.0));
    }

    #[test]
    fn g5_the_reported_ne_position_sigma_adds_the_latest_gst_sigmas_and_the_filter_does_not_read_it() {
        let t = Tuning::DEFAULT;
        let mut a = Eskf::new(&t).unwrap();
        let mut b = Eskf::new(&t).unwrap();
        let mut w = World::new(&t);
        w.v = [2.0, 0.0, 0.0];
        let (mut formula_rows, mut before_rows, mut differ_rows) = (0u32, 0u32, 0u32);
        for std_mm in [100u32, 500, 800] {
            w.std_mm = std_mm;
            let floored = (std_mm as f32 * 1e-3).max(t.nav_gps_pos_sigma_min_m);
            for _ in 0..10_000_000 / PERIOD_US {
                let s = w.step();
                a.set_armed(true);
                b.set_armed(true);
                let na = a.update(&s);
                let nb = b.update(&s);
                b.last_sigma_ne = Some([100.0, 100.0]);
                let v = |f: &Eskf, i: usize| f.p[i][i].max(0.0);
                let (sa, sb) = (na.sigma.unwrap(), nb.sigma.unwrap());
                match a.last_sigma_ne {
                    None if !a.tilt_aligned => assert_eq!(sa.position_ne_m, f32::INFINITY),
                    None => {
                        before_rows += 1;
                        assert_eq!(sa.position_ne_m.to_bits(), sqrtf(v(&a, POS) + v(&a, POS + 1)).to_bits());
                    }
                    Some(l) => {
                        formula_rows += 1;
                        assert_eq!(sa.position_ne_m.to_bits(), sqrtf(v(&a, POS) + v(&a, POS + 1) + l[0] * l[0] + l[1] * l[1]).to_bits());
                        assert!(sa.position_ne_m > sqrtf(v(&a, POS) + v(&a, POS + 1)));
                    }
                }
                differ_rows += u32::from(sa.position_ne_m.to_bits() != sb.position_ne_m.to_bits());
                assert_eq!(core_bits_all(&a), core_bits_all(&b));
                assert_eq!(a.stats(), b.stats());
                assert!(a.events().eq(b.events()));
                assert_eq!((na.t_us, na.valid, na.attitude_quat.map(f32::to_bits), na.rates_rads.map(f32::to_bits)), (nb.t_us, nb.valid, nb.attitude_quat.map(f32::to_bits), nb.rates_rads.map(f32::to_bits)));
                assert_eq!((na.velocity_mps.map(f32::to_bits), na.position_m.map(f32::to_bits)), (nb.velocity_mps.map(f32::to_bits), nb.position_m.map(f32::to_bits)));
                assert_eq!(
                    [sa.tilt_rad, sa.heading_rad, sa.velocity_ne_mps, sa.velocity_d_mps, sa.position_d_m].map(f32::to_bits),
                    [sb.tilt_rad, sb.heading_rad, sb.velocity_ne_mps, sb.velocity_d_mps, sb.position_d_m].map(f32::to_bits)
                );
            }
            assert_eq!(a.last_sigma_ne, Some([floored, floored]), "GST {std_mm} mm");
        }
        println!("g5: {before_rows} rows before the first accepted epoch (as before), {formula_rows} rows on the formula; {differ_rows} rows where the corrupted copy reports another position sigma; the rest bit-identical");
        assert!(before_rows > 0 && formula_rows > 20_000 && differ_rows > 1_000);
    }

    #[test]
    fn c9_a_velocity_jump_at_rest_drops_ne_at_the_next_epoch_and_it_returns_after_the_reset() {
        let t = Tuning::DEFAULT;
        let (mut f, mut w) = flying(&t, 10.0, [0.0; 3]);
        assert!(f.nav().valid.position_ne);
        let resets = f.stats().gps_resets;
        f.nom.v_mps[0] += 5.0;
        let (mut dropped_after_epochs, mut epochs, mut back) = (None, 0, None);
        run(&mut f, &mut w, 8.0, |_| true, |f, nav, _| {
            if f.events().any(|e| e.src == code::GPS_E) {
                epochs += 1;
            }
            if !nav.valid.position_ne && dropped_after_epochs.is_none() {
                dropped_after_epochs = Some(epochs);
            }
            if dropped_after_epochs.is_some() && nav.valid.position_ne && back.is_none() {
                back = Some(f.stats().gps_resets);
            }
        });
        println!("c9: dropped after {dropped_after_epochs:?} epochs; back with resets {back:?} (before {resets})");
        assert!(dropped_after_epochs.is_some_and(|n| n <= 1));
        assert!(back.is_some_and(|r| r > resets), "NE returned only after a reset");
    }

    fn p2_run(fault: impl Fn(u64) -> Fault, keep: bool) -> (Option<u64>, Option<u64>, Option<u64>, Option<u64>, bool) {
        let t = Tuning::DEFAULT;
        let (mut f, mut w) = flying(&t, 20.0, [2.0, 0.0, 0.0]);
        f.keep_started_at_timeout = keep;
        let from = w.t_us();
        let to = from + 8_000_000;
        w.fault = fault(from);
        let (mut lost, mut reset, mut first_epoch, mut flags_false_until_reset) = (None, None, None, true);
        run(&mut f, &mut w, 20.0, |_| true, |f, nav, w| {
            let after = w.t_us() >= to;
            for e in f.events() {
                if after && first_epoch.is_none() && (e.src == code::GPS_E || e.src == code::GPS_N || e.src == code::GPS_RESET) {
                    first_epoch = Some(nav.t_us);
                }
                if after && e.src == code::GPS_RESET && reset.is_none() {
                    reset = Some(nav.t_us);
                }
            }
            if !nav.valid.position_ne && lost.is_none() && w.t_us() > from {
                lost = Some(nav.t_us);
            }
            if lost.is_some() && reset.is_none() && nav.valid.position_ne {
                flags_false_until_reset = false;
            }
        });
        (lost, reset, first_epoch, Some(to), flags_false_until_reset)
    }

    #[test]
    fn c9_an_outage_longer_than_the_timeout_restarts_aiding_with_a_reset_at_the_first_epoch_back() {
        let (lost, reset, first, to, flags_false) = p2_run(|from| Fault::Gone(from, from + 8_000_000), false);
        let (c_lost, c_reset, c_first, _, _) = p2_run(|from| Fault::Gone(from, from + 8_000_000), true);
        println!("c9 P-2: lost {lost:?} reset {reset:?} first epoch {first:?} end {to:?}; control: lost {c_lost:?} reset {c_reset:?} first epoch {c_first:?}");
        let (lost, reset, first) = (lost.expect("NE lost at the timeout"), reset.expect("a Src 9 reset after the outage"), first.expect("an epoch"));
        assert_eq!(reset, first, "the first epoch back is the reset");
        assert!(lost < reset && flags_false, "NE flags false from the timeout to the reset");
        assert!(c_lost.is_some());
        assert!(c_reset.is_none_or(|r| r > c_first.unwrap() + 1_000_000), "control resets at its first epoch back");
    }

    #[test]
    fn c9b_a_receiver_hold_longer_than_the_timeout_resets_at_the_first_changed_fix() {
        let (lost, reset, _, to, flags_false) = p2_run(|from| Fault::Freeze(from, from + 8_000_000), false);
        let (c_lost, c_reset, _, _, _) = p2_run(|from| Fault::Freeze(from, from + 8_000_000), true);
        let to = to.unwrap();
        println!("c9b P-2: lost {lost:?} reset {reset:?} end {to}; control: lost {c_lost:?} reset {c_reset:?}");
        let (lost, reset) = (lost.expect("NE lost"), reset.expect("a reset"));
        assert!(lost < reset && flags_false);
        let end_h = to - Tuning::DEFAULT.nav_gps_delay_us;
        assert!(reset >= end_h && reset <= end_h + 2 * GNSS_EVERY * PERIOD_US, "the first changed fix resets: {reset} (hold ends at {end_h} on the horizon)");
        assert!(c_reset.is_none_or(|r| r > reset + 1_000_000), "the control fuses (or resets only at C3's timeout)");
    }

    #[test]
    fn c10_receiver_velocity_and_speed_course_paths_agree() {
        let t = Tuning::DEFAULT;
        let v = [1.5, 0.8, 0.0];
        let (a, _) = flying(&t, 20.0, v);
        let mut w = World::new(&t);
        w.gps_vel = true;
        w.v = v;
        let mut b = Eskf::new(&t).unwrap();
        run(&mut b, &mut w, 20.0, |_| true, |_, _, _| {});
        let (na, nb) = (a.nav(), b.nav());
        let s = na.sigma.unwrap().velocity_ne_mps.max(nb.sigma.unwrap().velocity_ne_mps);
        let d = (na.velocity_mps[0] - nb.velocity_mps[0]).hypot(na.velocity_mps[1] - nb.velocity_mps[1]);
        println!("c10: speed/course {:?} receiver {:?}; difference {d} m/s, sigma {s}", na.velocity_mps, nb.velocity_mps);
        assert!(b.stats().gps_vel_fused > 0 && a.stats().gps_vel_fused > 0);
        assert!(d <= SIGMAS * s);
    }

    #[test]
    fn b5_no_aid_leaves_the_accel_bias_and_without_the_inhibit_it_moves() {
        let t = Tuning::DEFAULT;
        let moved = |inhibit: bool| {
            let mut f = Eskf::new(&t).unwrap();
            f.noaid_inhibit = inhibit;
            let mut w = World::new(&t);
            w.expected = None;
            run(&mut f, &mut w, 2.0, |_| true, |_, _, _| {});
            let ba0 = f.biases().ba_mps2;
            let (mut by_noaid, mut by_noaid_z) = (0.0f32, 0.0f32);
            let mut prev = f.biases().ba_mps2;
            for a in [1.0, -1.0, 0.0] {
                w.a = [a, 0.0, 0.0];
                run(&mut f, &mut w, 2.0, |_| true, |f, _, _| {
                    let ba = f.biases().ba_mps2;
                    if f.events().any(|e| e.src == code::NOAID) {
                        by_noaid += (ba[0] - prev[0]).abs() + (ba[1] - prev[1]).abs();
                        by_noaid_z += (ba[2] - prev[2]).abs();
                    }
                    prev = ba;
                });
            }
            let ba = f.biases().ba_mps2;
            let c = 0.5 * sqrtf(f.p[POS][POS] * f.p[ACCEL_BIAS + 2][ACCEL_BIAS + 2]);
            f.p[POS][ACCEL_BIAS + 2] = c;
            f.p[ACCEL_BIAS + 2][POS] = c;
            let z0 = f.nom.ba_mps2[2];
            f.fuse_noaid(0, 1.0, t.nav_noaid_sigma_m * t.nav_noaid_sigma_m);
            let direct_z = (f.nom.ba_mps2[2] - z0).abs();
            (by_noaid, by_noaid_z, direct_z, (ba[0] - ba0[0]).abs() + (ba[1] - ba0[1]).abs(), f.stats().noaid)
        };
        let (with, without) = (moved(true), moved(false));
        println!(
            "b5: |d b_a x|+|d b_a y| and |d b_a z| by the no-aid scalars, |d b_a z| by one no-aid scalar with a north/b_a z \
             correlation of 0.5, |d b_a x|+|d b_a y| in total (barometer included), no-aid scalars: with the inhibit \
             {with:?}, without {without:?}"
        );
        assert!(with.4 > 0 && with.0 == 0.0, "the no-aid scalars moved b_a x/y: {with:?}");
        assert!(with.1 == 0.0 && with.2 == 0.0, "the no-aid scalars moved b_a z: {with:?}");
        assert!(without.0 > 0.0, "negative control: without the inhibit the no-aid scalars move b_a x/y");
        assert!(without.2 > 0.0, "negative control: without the inhibit a no-aid scalar moves b_a z");
    }

    #[test]
    fn b6_an_injected_velocity_disarmed_is_smaller_after_4_s_with_the_disarmed_no_aid_noise() {
        let left = |dis: f32| {
            let t = Tuning { nav_noaid_sigma_dis_m: dis, ..Tuning::DEFAULT };
            let mut f = Eskf::new(&t).unwrap();
            let mut w = World::new(&t);
            run(&mut f, &mut w, 3.0, |_| false, |_, _, _| {});
            f.nom.v_mps[0] += 5.0;
            let (mut sum, mut n, mut course) = (0.0f32, 0, Vec::new());
            run(&mut f, &mut w, 4.0, |_| false, |f, _, _| {
                sum += f.nom.v_mps[0].abs();
                n += 1;
                if n % 400 == 0 {
                    course.push(f.nom.v_mps[0]);
                }
            });
            (sum / n as f32, course, f.sigmas().vel_mps[0])
        };
        let (a, b) = (left(Tuning::DEFAULT.nav_noaid_sigma_dis_m), left(Tuning::DEFAULT.nav_noaid_sigma_m));
        println!("b6: mean |vN| over 4 s after a 5 m/s injection, vN every 0.5 s, vN sigma at the end: disarmed noise {a:?}; armed noise {b:?}");
        let overshoot = a.1.iter().fold(0.0f32, |m, v| m.min(*v));
        let (ea, eb) = (a.1.last().unwrap().abs(), b.1.last().unwrap().abs());
        println!("b6 (R2, judged at the end of the 4 s): |vN| {ea} m/s (0.5 m) against {eb} m/s (10 m); overshoot of the 0.5 m case {overshoot} m/s (reported)");
        assert!(ea < eb, "the injected velocity is not smaller at the end of the window with the disarmed noise");
    }

    #[test]
    fn b7_a_non_finite_state_reinitialises_and_the_flags_drop() {
        let t = Tuning::DEFAULT;
        let (mut f, mut w) = flying(&t, 10.0, [0.0; 3]);
        assert!(f.nav().valid.tilt && f.nav().valid.position_d && f.nav().valid.heading);
        f.nom.v_mps[1] = f32::NAN;
        let mut navs = Vec::new();
        run(&mut f, &mut w, 1.0, |_| true, |_, nav, _| navs.push(*nav));
        let n0 = navs[0];
        println!("b7: reinits {}, first step {:?}", f.stats().reinits, n0.valid);
        assert_eq!(f.stats().reinits, 1);
        assert_eq!(n0.valid, Valid { rates: true, ..Valid::NONE });
        for n in &navs {
            assert!(n.attitude_quat.iter().chain(&n.velocity_mps).chain(&n.position_m).chain(&n.rates_rads).all(|v| v.is_finite()));
        }
        assert!(navs.last().unwrap().valid.tilt, "realigned");
    }

    #[test]
    fn b8_after_a_reinitialisation_10_m_above_the_datum_the_vertical_flags_return() {
        let t = Tuning::DEFAULT;
        let mut f = Eskf::new(&t).unwrap();
        let mut w = World::new(&t);
        let (mut h0, mut first) = (None, None);
        run(&mut f, &mut w, 10.0, |_| false, |_, nav, _| {
            let h0 = *h0.get_or_insert(nav.t_us);
            if first.is_none() && nav.valid.position_d && nav.valid.velocity_d {
                first = Some(nav.t_us - h0);
            }
        });
        assert!(f.nav().valid.position_d);
        w.p[2] = -10.0;
        run(&mut f, &mut w, 1.0, |_| false, |_, _, _| {});
        f.reinitialise();
        let t0 = f.horizon();
        let mut back = None;
        run(&mut f, &mut w, 8.0, |_| false, |f, nav, _| {
            if back.is_none() && nav.valid.position_d && nav.valid.velocity_d {
                back = Some((nav.t_us - t0, nav.position_m[2], nav.sigma.unwrap().position_d_m, f.stats().height_resets));
            }
        });
        println!(
            "b8: vertical flags at the first start after {first:?} us; after the re-initialisation (us, D, sigma D, height \
             resets) {back:?}"
        );
        let (dt, d, sd, _) = back.expect("the vertical flags never returned");
        assert!(dt <= first.unwrap() + 1_000_000 / BARO_RATE_HZ, "returned after {dt} us");
        assert!((d + 10.0).abs() <= SIGMAS * sd, "D {d} m");
    }

    #[test]
    fn c13_compass_refusals_are_written_once_per_fusion_interval_and_all_counted() {
        let t = Tuning::DEFAULT;
        let mut f = Eskf::new(&t).unwrap();
        let mut w = World::new(&t);
        w.mag_field = (0.5, INC_DEG);
        let mut events = 0u32;
        run(&mut f, &mut w, 10.0, |_| false, |f, _, _| {
            events += f.events().filter(|e| e.src == code::MAG_YAW && e.ok == code::REFUSED).count() as u32;
        });
        let refused = f.stats().mag_refused;
        println!("c13: 10 s of unhealthy compass samples: {refused} refused, {events} refusal records");
        assert!(refused > 900, "every refusal counted: {refused}");
        assert!(u64::from(events) <= 10_000_000 / t.nav_mag_fuse_us + 1, "{events} records");
        assert!(events > 0);
    }

    #[test]
    fn c14_a_sample_older_than_the_ring_is_dropped_and_counted() {
        let t = Tuning::DEFAULT;
        let (mut f, mut w) = flying(&t, 10.0, [1.0, 0.0, 0.0]);
        let quiet = |w: &mut World| {
            let mut s = w.step();
            s.baro = None;
            s.mag = None;
            s.gnss = None;
            s
        };
        let old = |w: &World| w.t_us() + PERIOD_US - 600_000;
        let s0 = *f.stats();
        let mut s = quiet(&mut w);
        let t_b = w.t_us() - 600_000;
        s.baro = Some(BaroSample { reading: BaroReading { pressure_pa: pressure_at(50.0), temperature_c: 15.0 }, t_us: t_b, seq: 0 });
        f.update(&s);
        let after_baro = (f.stats().stale, f.baro_job.map(|j| j.h_b));
        let mut s = quiet(&mut w);
        let mut m = w.clone_mag();
        m.t_us = w.t_us() - 600_000;
        m.reading.field_ut = [0.0, 50.0, 0.0];
        s.mag = Some(m);
        f.update(&s);
        let after_mag = (f.stats().stale, f.mag_job, (0..f.mag_wait.len).any(|i| f.mag_wait.get(i).t_us == m.t_us));
        let t_g = old(&w);
        let mut s = quiet(&mut w);
        let mut r = w.last_fix.unwrap();
        r.lat_e7 = r.lat_e7.map(|l| l + 1_000);
        s.gnss = Some(GnssSample { reading: r, t_us: t_g, seq: 0 });
        f.update(&s);
        let s1 = *f.stats();
        println!("c14: stale after the barometer {after_baro:?}, the compass {after_mag:?}, GNSS {}; GNSS epochs {} -> {}", s1.stale, s0.gps_epochs, s1.gps_epochs);
        assert_eq!(after_baro.0, s0.stale + 1);
        assert!(after_baro.1.is_none_or(|h| h < 10.0), "the stale barometer sample was queued");
        assert_eq!(after_mag.0, s0.stale + 2);
        assert!(after_mag.1.is_none() && !after_mag.2, "the stale compass sample was kept");
        assert_eq!((s1.stale, s1.gps_epochs), (s0.stale + 3, s0.gps_epochs), "the stale GNSS sample was used");
    }

    #[test]
    fn n1_a_tiny_negative_variance_gives_finite_sigmas_and_stays_finite_through_a_propagation_and_a_fusion() {
        let t = Tuning::DEFAULT;
        let (mut f, _) = flying(&t, 10.0, [0.0; 3]);
        f.reset_state_var(VEL + 2, -1e-9);
        f.reset_state_var(POS + 2, -1e-9);
        let all = |f: &Eskf| {
            let s = f.nav().sigma.unwrap();
            [s.tilt_rad, s.heading_rad, s.velocity_ne_mps, s.velocity_d_mps, s.position_ne_m, s.position_d_m]
        };
        let before = all(&f);
        f.predict();
        let diag_min = (0..N).map(|i| f.p[i][i]).fold(f32::INFINITY, f32::min);
        let (ok, _) = f.fuse_unit(POS + 2, 0.1, t.nav_baro_sigma_m * t.nav_baro_sigma_m);
        let after = all(&f);
        println!("n1: sigmas with the negative entries {before:?}; smallest diagonal after the propagation {diag_min:e}; fused {ok}, sigmas {after:?}");
        assert!(before.iter().all(|v| v.is_finite()), "{before:?}");
        assert!(diag_min >= 0.0);
        assert!(f.finite() && after.iter().all(|v| v.is_finite()) && (0..N).all(|i| f.p[i][i] >= 0.0));
    }

    #[test]
    fn c15_no_speed_screen_record_for_an_epoch_without_velocity() {
        let t = Tuning::DEFAULT;
        let (mut f, mut w) = flying(&t, 10.0, [2.0, 0.0, 0.0]);
        let s0 = *f.stats();
        let mut screened = 0;
        for _ in 0..5_000_000 / PERIOD_US {
            let mut s = w.step();
            if let Some(g) = s.gnss.as_mut() {
                g.reading.speed_mm_s = None;
                g.reading.vel_ned_mm_s = None;
            }
            f.set_armed(true);
            f.update(&s);
            screened += f.events().filter(|e| e.src == code::VN && e.ok == code::SCREENED).count();
        }
        let s1 = *f.stats();
        println!("c15: 5 s of epochs without speed at 2 m/s: screen records {screened}, E3b {} -> {}, positions fused {} -> {}", s0.gps_e3b, s1.gps_e3b, s0.gps_pos_fused, s1.gps_pos_fused);
        assert_eq!((screened, s1.gps_e3b), (0, s0.gps_e3b));
        assert!(s1.gps_pos_fused > s0.gps_pos_fused + 40);
    }

    fn resting_armed() -> Eskf {
        let (mut f, _) = flying(&Tuning::DEFAULT, 10.0, [0.0; 3]);
        assert!(f.started && f.yaw_aligned && f.armed && f.fix_hist.len > 5);
        f.gps_job = None;
        f.events = [None; EVENTS];
        f
    }

    fn next_epoch(f: &Eskf, dlat_e7: i32, edit: impl FnOnce(&mut GnssReading)) -> GnssSample {
        let (t0, la, lo) = f.gps_prev.unwrap();
        let mut s = fix(t0 + 200_000, Some(300), 3);
        s.reading.lat_e7 = Some(la + dlat_e7);
        s.reading.lon_e7 = Some(lo);
        edit(&mut s.reading);
        s
    }

    #[test]
    fn a_speed_at_or_above_the_course_minimum_without_a_course_gives_no_velocity_and_the_speed_screen_does_not_fire() {
        let t = Tuning::DEFAULT;
        let min_mm = (t.nav_gps_course_min_mps * 1e3) as u32;
        let arrive = |course: Option<u16>, speed_mm: u32| {
            let mut f = resting_armed();
            let s = next_epoch(&f, 30_000, |r| {
                r.speed_mm_s = Some(speed_mm);
                r.course_cdeg = course;
            });
            f.gnss_arrival(&s);
            let screen_records = f.events().filter(|e| e.src == code::VN && e.ok == code::SCREENED).count();
            (f.gps_job.unwrap().vel.is_some(), f.stats.gps_e3b, screen_records)
        };
        let before = resting_armed().stats.gps_e3b;
        assert_eq!(arrive(Some(9_000), min_mm + 100), (false, before + 1, 1), "control: with the course the slow speed is screened");
        for speed_mm in [min_mm, min_mm + 100] {
            assert_eq!(arrive(None, speed_mm), (false, before, 0), "speed {speed_mm} mm/s without a course");
        }
        assert_eq!(arrive(None, min_mm - 100), (false, before + 1, 1), "below the minimum the zero velocity is used, and screened");
    }

    #[test]
    fn the_arming_reset_takes_the_receiver_velocity_unscreened_with_variance_sigma_squared_also_on_the_low_speed_path() {
        let t = Tuning::DEFAULT;
        let sv = t.nav_gps_vel_sigma_mps;
        let arrive = |started: bool, dlat: i32, speed_mm: Option<u32>, vel: Option<[i32; 3]>| {
            let mut f = resting_armed();
            f.started = started;
            let s = next_epoch(&f, dlat, |r| {
                r.speed_mm_s = speed_mm;
                r.course_cdeg = Some(9_000);
                r.vel_ned_mm_s = vel;
            });
            f.gnss_arrival(&s);
            let job = f.gps_job.unwrap();
            (f, job)
        };
        let (mut f, job) = arrive(false, 30_000, None, Some([100, 0, 0]));
        assert!(matches!(job.plan, GpsPlan::Reset));
        assert_eq!((job.vel, f.stats.gps_e3b), (Some(([0.1, 0.0], sv)), 0), "unscreened at the reset");
        f.gps_job(job);
        assert_eq!((f.nom.v_mps[0], f.nom.v_mps[1]), (0.1, 0.0));
        assert_eq!((f.p[VEL][VEL], f.p[VEL + 1][VEL + 1]), (sv * sv, sv * sv));
        let (f, job) = arrive(true, 30_000, None, Some([100, 0, 0]));
        assert!(matches!(job.plan, GpsPlan::Fuse { .. }));
        assert_eq!((job.vel, f.stats.gps_e3b), (None, 1), "control: the same epoch is screened on the scalar path");
        let low = 100;
        let s = low as f32 * 1e-3;
        assert!(s < t.nav_gps_course_min_mps);
        let (mut f, job) = arrive(false, 30_000, Some(low), None);
        assert!(matches!(job.plan, GpsPlan::Reset));
        assert_eq!(job.vel, Some(([0.0, 0.0], sqrtf(s * s + sv * sv))), "unscreened, its own sigma carried");
        f.gps_job(job);
        assert_eq!((f.nom.v_mps[0], f.nom.v_mps[1]), (0.0, 0.0));
        assert_eq!((f.p[VEL][VEL], f.p[VEL + 1][VEL + 1]), (sv * sv, sv * sv), "the reset variance is sigma squared, not s^2 + sigma^2");
        let (_, job) = arrive(true, 10, Some(low), None);
        assert!(matches!(job.plan, GpsPlan::Fuse { .. }));
        assert_eq!(job.vel, Some(([0.0, 0.0], sqrtf(s * s + sv * sv))), "on the scalar path the low-speed variance is s^2 + sigma^2");
    }

    #[test]
    fn the_first_epoch_after_arming_that_repeats_the_last_fix_is_screened_and_nothing_resets_or_fuses_until_the_fix_changes() {
        let t = Tuning::DEFAULT;
        let (mut f, mut w) = flying(&t, 10.0, [0.0; 3]);
        run(&mut f, &mut w, 3.0, |_| false, |_, _, _| {});
        assert!(f.yaw_aligned && !f.armed);
        f.gps_job = None;
        f.set_armed(true);
        assert_eq!(f.fix_hist.len, 0);
        let s0 = *f.stats();
        f.events = [None; EVENTS];
        let repeat = next_epoch(&f, 0, |_| {});
        f.gnss_arrival(&repeat);
        assert!(f.gps_job.is_none() && !f.started && f.fix_hist.len == 1);
        assert_eq!(f.stats.gps_e1s, s0.gps_e1s + 1);
        assert!(f.events().any(|e| e.src == code::GPS_N && e.ok == code::SCREENED));
        let changed = next_epoch(&f, 1, |_| {});
        f.gnss_arrival(&changed);
        assert!(matches!(f.gps_job.map(|j| j.plan), Some(GpsPlan::Reset)));
        assert_eq!(f.stats.gps_e1s, s0.gps_e1s + 1);
        f.gps_job(f.gps_job.unwrap());
        assert_eq!((f.stats.gps_resets, f.stats.gps_pos_fused), (s0.gps_resets + 1, s0.gps_pos_fused));
    }

    #[test]
    fn velocity_ne_and_position_ne_are_one_flag_that_needs_the_yaw_aligned_and_not_the_heading_flag() {
        let t = Tuning::DEFAULT;
        let mut f = Eskf::new(&t).unwrap();
        let mut w = World::new(&t);
        w.v = [1.0, 0.0, 0.0];
        w.fault = Fault::Gone(14_000_000, 22_000_000);
        let (mut differ, mut on, mut off, mut on_without_heading) = (0u32, 0u32, 0u32, 0u32);
        for _ in 0..36_000_000 / PERIOD_US {
            let mut s = w.step();
            if w.t_us() > 24_000_000 {
                s.mag = None;
            }
            f.set_armed(w.t_us() >= 4_000_000);
            let nav = f.update(&s);
            differ += u32::from(nav.valid.velocity_ne != nav.valid.position_ne);
            on += u32::from(nav.valid.position_ne);
            off += u32::from(!nav.valid.position_ne);
            on_without_heading += u32::from(nav.valid.position_ne && !nav.valid.heading && f.yaw_aligned);
        }
        println!("flag rows: differ {differ}, on {on}, off {off}, on without the heading flag {on_without_heading}");
        assert_eq!(differ, 0);
        assert!(on > 1_000 && off > 1_000 && on_without_heading > 1_000);
    }

    #[test]
    fn a_sample_is_stale_only_when_its_time_is_older_than_now_minus_the_buffer_and_the_edge_itself_is_kept() {
        let t = Tuning::DEFAULT;
        let (mut f, mut w) = flying(&t, 10.0, [1.0, 0.0, 0.0]);
        let buffer = t.nav_buffer_us;
        let stale_after = |f: &mut Eskf, w: &mut World, put: &dyn Fn(&mut Sensors, u64)| {
            let mut s = w.step();
            s.baro = None;
            s.mag = None;
            s.gnss = None;
            put(&mut s, w.t_us());
            let before = f.stats.stale;
            f.update(&s);
            f.stats.stale - before
        };
        let baro = |s: &mut Sensors, now: u64, shift: u64| {
            s.baro = Some(BaroSample { reading: BaroReading { pressure_pa: pressure_at(0.0), temperature_c: 15.0 }, t_us: now - buffer + t.nav_baro_delay_us - shift, seq: 0 });
        };
        assert_eq!(stale_after(&mut f, &mut w, &|s, now| baro(s, now, 0)), 0, "barometer: validity time exactly now - buffer");
        assert_eq!(stale_after(&mut f, &mut w, &|s, now| baro(s, now, 1)), 1, "barometer: one microsecond older");
        let m = w.clone_mag();
        let mag = |s: &mut Sensors, now: u64, shift: u64| {
            s.mag = Some(MagSample { t_us: now - buffer - shift, ..m });
        };
        assert_eq!(stale_after(&mut f, &mut w, &|s, now| mag(s, now, 0)), 0, "compass: sample time exactly now - buffer");
        assert_eq!(stale_after(&mut f, &mut w, &|s, now| mag(s, now, 1)), 1, "compass: one microsecond older");
        let mut r = w.last_fix.unwrap();
        r.lat_e7 = r.lat_e7.map(|l| l + 1_000);
        let gnss = |s: &mut Sensors, now: u64, shift: u64| {
            s.gnss = Some(GnssSample { reading: r, t_us: now - buffer + t.nav_gps_delay_us - shift, seq: 0 });
        };
        let epochs = f.stats.gps_epochs;
        assert_eq!(stale_after(&mut f, &mut w, &|s, now| gnss(s, now, 0)), 0, "GNSS: arrival time minus the delay exactly now - buffer");
        assert_eq!(f.stats.gps_epochs, epochs + 1);
        assert_eq!(stale_after(&mut f, &mut w, &|s, now| gnss(s, now, 1)), 1, "GNSS: one microsecond older");
        assert_eq!(f.stats.gps_epochs, epochs + 1);
    }

    #[test]
    fn the_one_heavy_job_of_a_step_is_propagation_then_gnss_then_barometer_then_compass() {
        let (mut f, w) = flying(&Tuning::DEFAULT, 10.0, [0.0; 3]);
        f.gps_job = Some(GpsJob { plan: GpsPlan::Reset, ne: [0.0; 2], sigma_ne: [1.0; 2], vel: None });
        f.baro_job = Some(BaroJob { h_b: 0.0, stage: 0 });
        f.mag_job = Some(w.clone_mag().reading.field_ut);
        f.predict_due = true;
        let queued = |f: &Eskf| (f.predict_due, f.gps_job.is_some(), f.baro_job.is_some(), f.mag_job.is_some());
        assert_eq!(f.one_job(), 1);
        assert_eq!(queued(&f), (false, true, true, true));
        assert_eq!(f.one_job(), 1);
        assert_eq!(queued(&f), (false, false, true, true));
        while f.baro_job.is_some() {
            assert_eq!(f.one_job(), 1);
            assert!(f.mag_job.is_some());
        }
        assert_eq!(f.one_job(), 1);
        assert_eq!(queued(&f), (false, false, false, false));
        assert_eq!(f.one_job(), 0);
    }

    #[test]
    fn the_veld_epoch_needs_a_velocity_and_takes_the_newest_s_entry_at_or_before_the_measurement_time_else_it_is_stale() {
        let t = Tuning::DEFAULT;
        let arrive = |t_m: u64, vel: Option<[i32; 3]>| {
            let mut f = Eskf::with_gps_vd(&t).unwrap();
            f.set_armed(true);
            f.tilt_aligned = true;
            for entry in [(1_000_000u64, 1.0f32), (1_010_000, 2.0), (1_020_000, 3.0)] {
                f.vd_ring.push(entry);
            }
            let t_us = t_m + t.nav_gps_delay_us;
            let mut first = fix(t_us - 200_000, Some(300), 3);
            first.reading.vel_ned_mm_s = vel;
            f.vd_arrival(&first);
            let mut second = fix(t_us, Some(300), 3);
            second.reading.lat_e7 = Some(ORIGIN.lat_e7 + 1);
            second.reading.vel_ned_mm_s = vel;
            f.vd_arrival(&second);
            (f.vd_job, f.stats.gps_vd_stale)
        };
        let z = 500_f32 * 1e-3;
        let vel = Some([0, 0, 500]);
        assert_eq!(arrive(1_010_000, vel), (Some((z, 2.0)), 0), "an entry at exactly t_m is taken");
        assert_eq!(arrive(1_009_999, vel), (Some((z, 1.0)), 0), "an entry after t_m is not");
        assert_eq!(arrive(1_500_000, vel), (Some((z, 3.0)), 0), "the newest entry at or before t_m");
        assert_eq!(arrive(999_999, vel), (None, 1), "no entry at or before t_m is stale");
        assert_eq!(arrive(1_010_000, None), (None, 0), "an epoch without a velocity queues nothing");
    }

    #[test]
    fn horizontal_aiding_and_the_ne_flags_hold_strictly_inside_the_aid_timeout_and_need_armed_and_started() {
        let t = Tuning::DEFAULT;
        let (mut f, _) = flying(&t, 10.0, [0.0; 3]);
        f.latest_ok = true;
        let h = f.horizon();
        let at = |f: &mut Eskf, age: u64| {
            f.last_pos_us = h - age;
            (f.horizontal_aiding(), f.nav().valid.position_ne)
        };
        assert_eq!(at(&mut f, t.nav_aid_timeout_us - 1), (true, true));
        assert_eq!(at(&mut f, t.nav_aid_timeout_us), (false, false));
        assert_eq!(at(&mut f, 0), (true, true));
        f.started = false;
        assert_eq!((f.horizontal_aiding(), f.nav().valid.position_ne), (false, false));
        f.started = true;
        f.armed = false;
        assert_eq!((f.horizontal_aiding(), f.nav().valid.position_ne), (false, false));
    }

    #[test]
    fn yaw_set_turns_the_attitude_about_down_by_dpsi_and_gives_the_yaw_row_and_column_the_compass_variance() {
        let t = Tuning::DEFAULT;
        let (mut f, _) = flying(&t, 10.0, [0.0; 3]);
        f.p[ATT + 2][ATT] = 0.01;
        f.p[ATT][ATT + 2] = 0.01;
        let (down_row, y0) = (rotation_norm(&f.nom.q_quat)[2], yaw_of(&f.nom.q_quat));
        f.yaw_set(0.4);
        let after = rotation_norm(&f.nom.q_quat)[2];
        assert!(down_row.iter().zip(after).all(|(a, b)| (a - b).abs() < 1e-6), "{down_row:?} {after:?}");
        assert!(wrap((yaw_of(&f.nom.q_quat) - y0) as f32 - 0.4).abs() < 1e-5);
        let sm = t.nav_mag_heading_sigma_rad;
        assert_eq!(f.p[ATT + 2][ATT + 2], sm * sm);
        assert!((0..N).filter(|&j| j != ATT + 2).all(|j| f.p[ATT + 2][j] == 0.0 && f.p[j][ATT + 2] == 0.0));
    }

    #[test]
    fn a_compass_sample_inside_the_fusion_period_is_skipped_once_aligned_and_one_at_its_end_queues_the_job() {
        let t = Tuning::DEFAULT;
        let (mut f, w) = flying(&t, 10.0, [0.0; 3]);
        f.mag_job = None;
        let field = w.clone_mag().reading.field_ut;
        let wait = |t_us| MagWait { t_us, field_ut: field, expected: true };
        f.next_mag_us = 5_000_000;
        f.mag_due(wait(4_999_999));
        assert!(f.mag_job.is_none() && f.next_mag_us == 5_000_000);
        f.mag_due(wait(5_000_000));
        assert!(f.mag_job.is_some());
        assert_eq!(f.next_mag_us, 5_000_000 + t.nav_mag_fuse_us);
        f.mag_job = None;
        f.yaw_aligned = false;
        f.mag_due(wait(1));
        assert!(f.mag_job.is_some(), "before the yaw is aligned the period does not skip");
    }

    #[test]
    fn the_no_aid_scalar_is_not_gated_where_the_gated_scalar_refuses_the_same_innovation() {
        let (mut f, _) = flying(&Tuning::DEFAULT, 10.0, [0.0; 3]);
        let (innov, var) = (1_000.0, 0.01);
        assert!(!f.clone().fuse_unit(POS, innov, var).0);
        let (noaid, p0) = (f.stats.noaid, f.nom.p_m[0]);
        f.fuse_noaid(0, innov, var);
        assert_eq!(f.stats.noaid, noaid + 1);
        assert!(f.nom.p_m[0] - p0 > 100.0);
    }

    #[test]
    fn reset_state_var_zeroes_the_row_and_the_column_of_one_state_and_sets_its_variance_and_touches_nothing_else() {
        let mut f = Eskf::new(&Tuning::DEFAULT).unwrap();
        f.p = [[1.0; N]; N];
        f.reset_state_var(VEL + 1, 0.25);
        for i in 0..N {
            for j in 0..N {
                let want = if i == VEL + 1 && j == VEL + 1 {
                    0.25
                } else if i == VEL + 1 || j == VEL + 1 {
                    0.0
                } else {
                    1.0
                };
                assert_eq!(f.p[i][j], want, "P[{i}][{j}]");
            }
        }
    }

    #[test]
    fn the_barometer_datum_is_the_isa_height_of_the_first_sample_after_the_tilt_alignment_and_is_set_once() {
        let t = Tuning::DEFAULT;
        let mut f = Eskf::new(&t).unwrap();
        let mut w = World::new(&t);
        w.v = [0.0, 0.0, -1.0];
        let mut baros: Vec<(u64, f32)> = Vec::new();
        let mut aligned_at = None;
        for _ in 0..8_000_000 / PERIOD_US {
            let s = w.step();
            if let Some(b) = s.baro {
                baros.push((b.t_us - t.nav_baro_delay_us, b.reading.pressure_pa));
            }
            f.update(&s);
            if aligned_at.is_none() && f.tilt_aligned {
                aligned_at = Some(f.horizon());
            }
        }
        let h = aligned_at.expect("tilt aligned");
        let first = baros.iter().position(|(tv, _)| *tv > h).unwrap();
        assert!(first > 0);
        assert_eq!(f.datum_m, Some(isa_height_m(baros[first].1)));
        assert_ne!(isa_height_m(baros[first - 1].1), isa_height_m(baros[first].1));
        assert!(isa_height_m(baros[baros.len() - 1].1) - isa_height_m(baros[first].1) > 1.0);
    }

    #[test]
    fn the_veld_s_ring_takes_its_first_entry_at_the_first_sample_and_then_one_every_nav_predict_us() {
        let t = Tuning::DEFAULT;
        let mut f = Eskf::with_gps_vd(&t).unwrap();
        let mut w = World::new(&t);
        let s = w.step();
        f.update(&s);
        assert_eq!((f.vd_ring.len, f.vd_ring.get(0).0), (1, s.imu1.t_us));
        run(&mut f, &mut w, 2.0, |_| false, |_, _, _| {});
        assert_eq!(f.vd_ring.len, VD_RING);
        for i in 1..f.vd_ring.len {
            let gap = f.vd_ring.get(i).0 - f.vd_ring.get(i - 1).0;
            assert!(gap >= t.nav_predict_us && gap < t.nav_predict_us + PERIOD_US, "gap {gap} us at {i}");
        }
    }

    #[test]
    fn p21_full_is_new_bit_for_bit() {
        let t = Tuning::DEFAULT;
        let (mut a, mut b) = (Eskf::new(&t).unwrap(), Eskf::with_aiding(&t, Aiding::Full).unwrap());
        assert_eq!((a.aiding(), b.aiding()), (Aiding::Full, Aiding::Full));
        let mut w = World::new(&t);
        w.v = [1.0, 0.5, 0.0];
        for _ in 0..30_000_000 / PERIOD_US {
            let s = w.step();
            let armed = w.t_us() >= 5_000_000;
            a.set_armed(armed);
            b.set_armed(armed);
            assert_eq!(a.update(&s), b.update(&s));
        }
        assert_eq!(a.stats(), b.stats());
        assert!(a.stats().gps_pos_fused > 0 && a.stats().mag_fused > 0 && a.stats().baro_fused > 0);
    }

    #[test]
    fn p21_imu_baro_ignores_gnss_and_compass_and_has_no_delay() {
        let t = Tuning::DEFAULT;
        let mut f = Eskf::with_aiding(&t, Aiding::ImuBaro).unwrap();
        assert_eq!(f.aiding(), Aiding::ImuBaro);
        let mut w = World::new(&t);
        let mut vert = false;
        for _ in 0..30_000_000 / PERIOD_US {
            let s = w.step();
            f.set_armed(true);
            let nav = f.update(&s);
            assert_eq!(nav.t_us, s.imu1.t_us);
            assert!(!nav.valid.heading && !nav.valid.velocity_ne && !nav.valid.position_ne);
            assert!(f.origin().is_none() && !f.yaw_aligned());
            assert_eq!(f.events().filter(|e| e.src != code::BARO && e.src != code::NOAID && e.src != code::HEIGHT_RESET).count(), 0);
            vert |= nav.valid.velocity_d && nav.valid.position_d;
        }
        let st = f.stats();
        println!("p21: imu_baro stats {st:?}");
        assert!(vert && f.tilt_aligned());
        assert_eq!(
            (st.gps_epochs, st.gps_unaccepted, st.gps_prealign, st.gps_disarmed, st.gps_e1s, st.gps_e3b, st.gps_pos_fused, st.gps_vel_fused, st.gps_resets),
            (0, 0, 0, 0, 0, 0, 0, 0, 0)
        );
        assert_eq!((st.mag_refused, st.mag_fused, st.mag_gated, st.yaw_aligns, st.yaw_resets, st.stale, st.dropped), (0, 0, 0, 0, 0, 0, 0));
        assert!(f.mag_expected.is_none());
        assert!(st.baro_fused > 0 && st.noaid > 0);
        assert_eq!(st.max_jobs_per_step, 1);
    }

    #[test]
    fn p21_imu_only_holds_three_axes_and_ignores_the_barometer() {
        let t = Tuning::DEFAULT;
        let mut f = Eskf::with_aiding(&t, Aiding::Imu).unwrap();
        assert_eq!(f.aiding(), Aiding::Imu);
        let mut w = World::new(&t);
        let mut worst = [0.0f32; 3];
        let mut tilt = false;
        for _ in 0..40_000_000 / PERIOD_US {
            let s = w.step();
            f.set_armed(w.t_us() >= 20_000_000);
            let nav = f.update(&s);
            assert_eq!(nav.t_us, s.imu1.t_us);
            assert!(!nav.valid.velocity_d && !nav.valid.position_d);
            assert!(!nav.valid.heading && !nav.valid.velocity_ne && !nav.valid.position_ne);
            assert!(nav.attitude_quat.iter().chain(&nav.velocity_mps).chain(&nav.position_m).all(|v| v.is_finite()));
            tilt |= nav.valid.tilt;
            if w.t_us() >= 10_000_000 && w.t_us() < 20_000_000 {
                let sg = f.sigmas();
                for i in 0..3 {
                    worst[i] = worst[i].max(sg.pos_m[i]);
                }
            }
        }
        let st = f.stats();
        println!("p21: imu worst position sigma N/E/D after 10 s disarmed {worst:?} (limit {}), stats {st:?}", t.nav_noaid_sigma_dis_m);
        assert!(tilt && f.origin().is_none() && !f.yaw_aligned() && f.datum_m.is_none());
        assert_eq!((st.baro_fused, st.baro_gated, st.height_resets, st.stale, st.dropped, st.gps_epochs, st.mag_fused), (0, 0, 0, 0, 0, 0, 0));
        assert!(st.noaid > 0);
        assert_eq!(st.max_jobs_per_step, 1);
        assert!(worst.iter().all(|&x| x <= t.nav_noaid_sigma_dis_m), "{worst:?}");
    }

    #[test]
    fn p21_imu_baro_and_imu_align_a_tilted_start() {
        let t = Tuning::DEFAULT;
        for aiding in [Aiding::ImuBaro, Aiding::Imu] {
            let mut f = Eskf::with_aiding(&t, aiding).unwrap();
            let mut w = World::new(&t);
            let roll = 20.0_f64.to_radians();
            let g = f64::from(GRAVITY_MPS2);
            let mut nav = None;
            for _ in 0..5_000_000 / PERIOD_US {
                let mut s = w.step();
                s.imu1.reading.accel_mps2 = [0.0, (-g * roll.sin()) as f32, (-g * roll.cos()) as f32];
                nav = Some(f.update(&s));
            }
            let nav = nav.unwrap();
            assert!(nav.valid.tilt);
            let r = rotation_norm(&nav.attitude_quat);
            let dot = f64::from(r[2][1]) * roll.sin() + f64::from(r[2][2]) * roll.cos();
            let err_deg = dot.clamp(-1.0, 1.0).acos().to_degrees();
            println!("p21: {aiding:?} tilted start, down-axis error {err_deg:e} deg");
            assert!(err_deg < 0.1, "{aiding:?}: {err_deg}");
        }
    }

    use crate::mahony::Mahony;

    fn tilt_err_deg(q: &[f32; 4]) -> f64 {
        f64::from(rotation_norm(q)[2][2]).clamp(-1.0, 1.0).acos().to_degrees()
    }

    fn roll_pitch(q: &[f32; 4]) -> (f64, f64) {
        let r = rotation_norm(q);
        (f64::from(r[2][1]).atan2(f64::from(r[2][2])), -f64::from(r[2][0]).asin())
    }

    fn bits(e: &Eskf) -> Vec<u32> {
        let n = &e.nom;
        let mut v: Vec<u32> = n.q_quat.iter().chain(&n.v_mps).chain(&n.p_m).chain(&n.bg_rads).chain(&n.ba_mps2).chain(&n.dvel_mps).chain(&e.hold_ne).map(|x| x.to_bits()).collect();
        v.extend(e.p.iter().flatten().map(|x| x.to_bits()));
        v.push(n.dt_sum_s.to_bits());
        v
    }

    fn rate_bits(n: &NavState) -> [u32; 3] {
        n.rates_rads.map(f32::to_bits)
    }

    fn heavy(e: &Eskf) -> u32 {
        let s = e.stats();
        s.predicts + s.baro_fused + s.baro_gated + s.noaid + s.height_resets
    }

    #[test]
    fn r1_zero_delay_rates_equal_mahonys_bit_for_bit_with_bias_learning_off() {
        let t = Tuning { nav_p0_bg_rads: 0.0, nav_bg_rw_rads_per_sqrt_s: 0.0, ..Tuning::DEFAULT };
        for aiding in [Aiding::ImuBaro, Aiding::Imu] {
            let mut f = Eskf::with_aiding(&t, aiding).unwrap();
            let mut m = Mahony::new(&t);
            let mut w = World::new(&t);
            let mut moved = 0.0f32;
            for k in 0..10_000_000 / PERIOD_US {
                let mut s = w.step();
                let ph = k as f32 * PERIOD_US as f32 * 1e-6;
                s.imu1.reading.gyro_rads = [0.3 * sinf(2.0 * PI * 1.7 * ph), 0.2 * cosf(2.0 * PI * 0.6 * ph), 0.1 * sinf(2.0 * PI * 3.1 * ph)];
                let armed = w.t_us() >= 4_000_000;
                f.set_armed(armed);
                m.set_armed(armed);
                let (nf, nm) = (f.update(&s), m.update(&s));
                assert_eq!(rate_bits(&nf), rate_bits(&nm), "{aiding:?} step {k}");
                assert_eq!(f.biases().bg_rads.map(f32::to_bits), [0; 3], "{aiding:?} step {k}: the gyro bias moved");
                moved = moved.max(nf.rates_rads.iter().fold(0.0, |a, v| fabsf(*v).max(a)));
            }
            assert!(moved > 0.1, "the gyro did not move: {moved}");
        }
    }

    #[test]
    fn r2_a_constant_gyro_offset_with_learning_on_differs_from_mahony_by_the_bias_estimate() {
        let t = Tuning::DEFAULT;
        let mut f = Eskf::with_aiding(&t, Aiding::ImuBaro).unwrap();
        let mut m = Mahony::new(&t);
        let mut w = World::new(&t);
        let off = [0.02f32, -0.015, 0.0];
        let (mut worst, mut bg) = (0.0f64, [0.0f32; 3]);
        for _ in 0..60_000_000 / PERIOD_US {
            let mut s = w.step();
            s.imu1.reading.gyro_rads = off;
            let (nf, nm) = (f.update(&s), m.update(&s));
            bg = f.biases().bg_rads;
            assert_eq!(nf.rates_rads[2].to_bits(), nm.rates_rads[2].to_bits(), "z rate differs from Mahony's");
            for i in 0..2 {
                let d = f64::from(nm.rates_rads[i]) - f64::from(nf.rates_rads[i]) - f64::from(bg[i]);
                let tol = f64::from(f32::EPSILON) * f64::from(nm.rates_rads[i].abs().max(bg[i].abs()));
                assert!(d.abs() <= tol, "axis {i}: difference minus bias {d:e}, tolerance {tol:e}");
                worst = worst.max(d.abs());
            }
        }
        println!("r2: gyro offset {off:?}, bias estimate after 60 s {bg:?}, worst |difference - bias| {worst:e}");
        assert!(bg[0] != 0.0 && bg[1] != 0.0, "the bias did not move: {bg:?}");
    }

    fn handled(t: &Tuning, aiding: Aiding, accelerate: bool) -> (Eskf, Vec<Sensors>, bool) {
        let mut f = Eskf::with_aiding(t, aiding).unwrap();
        let mut w = World::new(t);
        let (mut seen, mut ok) = (false, true);
        while w.t_us() < 4_000_000 {
            let mut s = w.step();
            if w.t_us() >= 1_000_000 && w.t_us() < 1_500_000 {
                s.imu1.reading.gyro_rads = [0.2, -0.1, 0.3];
            }
            f.set_armed(false);
            let nav = f.update(&s);
            ok &= nav.valid.tilt || !seen;
            seen |= nav.valid.tilt;
        }
        let g = GRAVITY_MPS2;
        let next = (0..80)
            .map(|_| {
                let mut s = w.step();
                if accelerate {
                    s.imu1.reading.accel_mps2 = [0.6 * g, 0.0, -g];
                }
                s
            })
            .collect();
        (f, next, ok && seen)
    }

    struct Edge {
        pre: Eskf,
        a: Eskf,
        b: Eskf,
        nav_pre: NavState,
        na: NavState,
        nb: NavState,
        jobs_b: u32,
        jobs_a: u32,
        tilt_true: bool,
    }

    fn edge_at(base: &Eskf, next: &[Sensors], j: usize) -> Edge {
        let (mut a, mut b) = (base.clone(), base.clone());
        b.arm_realign = false;
        let (mut nav_pre, mut tilt_true) = (a.nav(), true);
        for s in &next[..j] {
            a.set_armed(false);
            b.set_armed(false);
            nav_pre = a.update(s);
            assert_eq!(nav_pre, b.update(s));
        }
        let pre = a.clone();
        a.set_armed(true);
        b.set_armed(true);
        let (ha, hb) = (heavy(&a), heavy(&b));
        let na = a.update(&next[j]);
        let nb = b.update(&next[j]);
        let edge = Edge { pre, nav_pre, na, nb, jobs_a: heavy(&a) - ha, jobs_b: heavy(&b) - hb, tilt_true: true, a: a.clone(), b: b.clone() };
        tilt_true &= na.valid.tilt && nb.valid.tilt;
        for s in &next[j + 1..j + 41] {
            a.set_armed(true);
            b.set_armed(true);
            tilt_true &= a.update(s).valid.tilt && b.update(s).valid.tilt;
        }
        Edge { tilt_true, ..edge }
    }

    #[test]
    fn al1_handled_set_down_armed_realigns_the_tilt_and_nothing_else() {
        let t = Tuning::DEFAULT;
        for aiding in [Aiding::ImuBaro, Aiding::Imu] {
            let (base, next, tilt_ok) = handled(&t, aiding, false);
            assert!(tilt_ok);
            let (mut with_job, mut without_job) = (0, 0);
            let (mut before_min, mut after_max) = (f64::INFINITY, 0.0f64);
            let (mut yaw_worst, mut rp_worst) = (0.0f64, 0.0f64);
            for j in 0..16 {
                let e = edge_at(&base, &next, j);
                assert!(e.tilt_true, "{aiding:?} j {j}: the tilt flag dropped");
                let (before, after) = (tilt_err_deg(&e.nav_pre.attitude_quat), tilt_err_deg(&e.na.attitude_quat));
                assert!(after < before, "{aiding:?} j {j}: error {before} deg before, {after} deg after");
                before_min = before_min.min(before);
                after_max = after_max.max(after);
                let (y0, y1) = (yaw_of(&e.pre.nom.q_quat), yaw_of(&e.na.attitude_quat));
                assert!(y0.abs() > 0.05, "yaw {y0}");
                yaw_worst = yaw_worst.max((y1 - y0).abs());
                assert!((y1 - y0).abs() < 1e-6, "{aiding:?} j {j}: yaw {y0} -> {y1}");
                let f = e.pre.arm_f.expect("a stored interval").map(f64::from);
                let roll = (-f[1]).atan2(-f[2]);
                let pitch = f[0].atan2(f[1].hypot(f[2]));
                let (r1, p1) = roll_pitch(&e.na.attitude_quat);
                rp_worst = rp_worst.max((r1 - roll).abs()).max((p1 - pitch).abs());
                assert!((r1 - roll).abs() < 1e-6 && (p1 - pitch).abs() < 1e-6, "{aiding:?} j {j}: roll {r1} vs {roll}, pitch {p1} vs {pitch}");
                assert_eq!((e.na.velocity_mps[0], e.na.velocity_mps[1]), (0.0, 0.0));
                assert_eq!(e.a.hold_ne, [e.a.nom.p_m[0], e.a.nom.p_m[1]]);
                let diag = |f: &Eskf| (0..N).map(|i| f.p[i][i].to_bits()).collect::<Vec<_>>();
                assert_eq!((e.a.nom.bg_rads, e.a.nom.ba_mps2), (e.pre.nom.bg_rads, e.pre.nom.ba_mps2));
                assert_eq!(diag(&e.a), diag(&e.pre));
                for i in 0..N {
                    for k in 0..N {
                        let five = |x: usize| (ATT..ATT + 3).contains(&x) || x == VEL || x == VEL + 1;
                        if i != k && (five(i) || five(k)) {
                            assert_eq!(e.a.p[i][k], 0.0, "P[{i}][{k}]");
                        } else {
                            assert_eq!(e.a.p[i][k].to_bits(), e.pre.p[i][k].to_bits(), "P[{i}][{k}]");
                        }
                    }
                }
                assert_eq!(e.a.stats().max_jobs_per_step, 1);
                assert_eq!(e.jobs_a, 0, "the re-alignment replaced a counted job's slot, it ran one too");
                assert!(e.jobs_b <= 1);
                if e.jobs_b == 0 {
                    without_job += 1;
                    assert_eq!((e.a.nom.p_m[2].to_bits(), e.a.nom.v_mps[2].to_bits()), (e.b.nom.p_m[2].to_bits(), e.b.nom.v_mps[2].to_bits()));
                    assert_eq!((e.a.nom.bg_rads, e.a.nom.ba_mps2), (e.b.nom.bg_rads, e.b.nom.ba_mps2));
                    assert_eq!(diag(&e.a), diag(&e.b));
                } else {
                    with_job += 1;
                    assert!(e.a.predict_due || e.a.baro_job.is_some() || e.a.gps_job.is_some());
                }
            }
            println!(
                "al1 {aiding:?}: tilt error before the edge >= {before_min:.4} deg, after <= {after_max:.6} deg; worst yaw change {yaw_worst:e} rad, worst roll/pitch difference {rp_worst:e} rad; edges with a queued job {with_job}, without {without_job}"
            );
            assert!(with_job > 0 && without_job > 0, "{with_job} {without_job}");
        }
    }

    #[test]
    fn al2_negative_control_without_the_realignment_the_error_does_not_improve() {
        let t = Tuning::DEFAULT;
        for aiding in [Aiding::ImuBaro, Aiding::Imu] {
            let (base, next, _) = handled(&t, aiding, false);
            let (mut before_min, mut worst_change) = (f64::INFINITY, 0.0f64);
            for j in 0..16 {
                let e = edge_at(&base, &next, j);
                let (before, after) = (tilt_err_deg(&e.nav_pre.attitude_quat), tilt_err_deg(&e.nb.attitude_quat));
                let bg = e.b.nom.bg_rads.iter().fold(0.0f32, |m, v| m.max(fabsf(*v)));
                let bound = (f64::from(bg) * PERIOD_US as f64 * 1e-6 * 3.0_f64.sqrt()).to_degrees() + 1e-4;
                assert!((after - before).abs() <= bound, "{aiding:?} j {j}: {before} -> {after}, bound {bound:e}");
                assert!(before > 1.0, "the handling error is gone before the edge: {before}");
                before_min = before_min.min(before);
                worst_change = worst_change.max((after - before).abs());
            }
            println!("al2 {aiding:?}: error before the edge >= {before_min:.4} deg, largest change across the edge without the re-alignment {worst_change:e} deg");
        }
    }

    #[test]
    fn al3_a_stored_interval_outside_the_window_changes_nothing() {
        let t = Tuning::DEFAULT;
        for aiding in [Aiding::ImuBaro, Aiding::Imu] {
            let (base, next, _) = handled(&t, aiding, true);
            for j in 16..32 {
                let e = edge_at(&base, &next, j);
                let f = e.pre.arm_f.expect("a stored interval");
                let nf = sqrtf(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]);
                assert!(nf > ACCEL_MAX_G * GRAVITY_MPS2, "{aiding:?} j {j}: force {nf} is inside the window");
                assert_eq!(bits(&e.a), bits(&e.b), "{aiding:?} j {j}");
                assert_eq!(e.na, e.nb);
                assert!(e.tilt_true);
            }
        }
    }

    #[test]
    fn f1_full_never_realigns_at_the_arming_edge_and_keeps_raw_gyro_minus_bias() {
        let t = Tuning::DEFAULT;
        let (base, next, tilt_ok) = handled(&t, Aiding::Full, false);
        assert!(tilt_ok);
        for j in [0usize, 3, 8, 13] {
            let (mut a, mut b) = (base.clone(), base.clone());
            b.arm_realign = false;
            for (i, s) in next.iter().enumerate() {
                let armed = i >= j;
                a.set_armed(armed);
                b.set_armed(armed);
                let (na, nb) = (a.update(s), b.update(s));
                assert_eq!(na, nb, "j {j} step {i}");
                assert_eq!(bits(&a), bits(&b), "j {j} step {i}");
                assert!(a.arm_f.is_none() && na.valid.tilt);
                let (g, bg) = (a.horizon_gyro, a.biases().bg_rads);
                assert_eq!(rate_bits(&na), [g[0] - bg[0], g[1] - bg[1], g[2] - bg[2]].map(f32::to_bits));
            }
        }
    }

    #[test]
    fn z1_negative_control_full_lags_by_the_gps_delay_and_the_zero_delay_variants_do_not() {
        let t = Tuning::DEFAULT;
        assert_eq!(t.nav_gps_delay_us % PERIOD_US, 0);
        for (aiding, lag) in [(Aiding::Full, t.nav_gps_delay_us), (Aiding::ImuBaro, 0), (Aiding::Imu, 0)] {
            let mut f = Eskf::with_aiding(&t, aiding).unwrap();
            let mut w = World::new(&t);
            let mut checked = 0;
            for _ in 0..3_000_000 / PERIOD_US {
                let s = w.step();
                let nav = f.update(&s);
                if s.imu1.t_us >= t.nav_gps_delay_us {
                    assert_eq!(s.imu1.t_us - nav.t_us, lag, "{aiding:?} at {}", s.imu1.t_us);
                    checked += 1;
                }
            }
            assert!(checked > 1000);
        }
    }

    #[test]
    fn b1_barometer_lost_while_armed_vertical_flags_drop_at_the_timeout_and_the_tilt_stays() {
        let t = Tuning::DEFAULT;
        let mut f = Eskf::with_aiding(&t, Aiding::ImuBaro).unwrap();
        let mut w = World::new(&t);
        let stop_us = 10_000_000;
        let (mut last_aid, mut dropped, mut after) = (None, None, 0u64);
        let mut seen = false;
        for _ in 0..60_000_000 / PERIOD_US {
            let mut s = w.step();
            if w.t_us() > stop_us {
                s.baro = None;
            }
            f.set_armed(true);
            let nav = f.update(&s);
            if w.t_us() <= stop_us || dropped.is_none() {
                last_aid = f.last_baro_aid_us;
            }
            seen |= nav.valid.tilt;
            assert!(nav.valid.tilt == seen && !nav.valid.heading && !nav.valid.velocity_ne && !nav.valid.position_ne);
            let finite = nav.attitude_quat.iter().chain(&nav.rates_rads).chain(&nav.velocity_mps).chain(&nav.position_m).all(|v| v.is_finite());
            let sg = nav.sigma.unwrap();
            assert!(finite && (!nav.valid.tilt || [sg.tilt_rad, sg.heading_rad, sg.velocity_ne_mps, sg.velocity_d_mps, sg.position_ne_m, sg.position_d_m].iter().all(|v| v.is_finite())));
            let vert = nav.valid.velocity_d || nav.valid.position_d;
            assert_eq!(nav.valid.velocity_d, nav.valid.position_d);
            if dropped.is_none() && !vert && w.t_us() > stop_us {
                dropped = Some(nav.t_us);
            } else if dropped.is_some() {
                assert!(!vert, "the vertical flags came back");
                after += 1;
            }
        }
        let (last, drop) = (last_aid.unwrap(), dropped.expect("the flags never dropped"));
        let late = drop - (last + t.nav_aid_timeout_us);
        println!("b1: last barometer aid at {last} us, flags dropped at {drop} us: {late} us after the timeout ({} steps); {after} finite steps after", late / PERIOD_US);
        assert!(late < PERIOD_US, "{late}");
        assert!(after * PERIOD_US >= 30_000_000, "{after}");
    }

    fn disarmed_again(base: &Eskf, next: &[Sensors], first: usize, realign_first: bool, k: usize) -> (Eskf, usize) {
        let mut f = base.clone();
        f.arm_realign = realign_first;
        for (i, s) in next[..24 + k].iter().enumerate() {
            f.set_armed(i >= first && i < 24);
            f.update(s);
        }
        f.arm_realign = true;
        (f, 24 + k)
    }

    fn agree(a: &mut Eskf, c: &mut Eskf, samples: &[Sensors], armed: bool) -> bool {
        let mut same = true;
        for s in samples {
            a.set_armed(armed);
            c.set_armed(armed);
            let (na, nc) = (a.update(s), c.update(s));
            same &= na == nc && bits(a) == bits(c);
        }
        same
    }

    #[test]
    fn al4_a_rearm_before_a_complete_disarmed_interval_does_nothing() {
        let t = Tuning::DEFAULT;
        for aiding in [Aiding::ImuBaro, Aiding::Imu] {
            let (base, next, _) = handled(&t, aiding, false);
            for k in 1..=8 {
                let (mut a, idx) = disarmed_again(&base, &next, 4, true, k);
                assert!(a.arm_f.is_none(), "{aiding:?} k {k}: a force is stored");
                let mut c = a.clone();
                c.arm_realign = false;
                assert!(agree(&mut a, &mut c, &next[idx..idx + 20], true), "{aiding:?} k {k}: the second arming did something");
            }
        }
    }

    #[test]
    fn al5_the_disarm_edge_does_nothing() {
        let t = Tuning::DEFAULT;
        for aiding in [Aiding::ImuBaro, Aiding::Imu] {
            let (base, next, _) = handled(&t, aiding, false);
            let mut f = base.clone();
            f.arm_realign = false;
            let mut nav = f.nav();
            for (i, s) in next[..24].iter().enumerate() {
                f.set_armed(i >= 4);
                nav = f.update(s);
            }
            let (mut a, mut c) = (f.clone(), f.clone());
            a.arm_realign = true;
            c.arm_realign = false;
            let before = tilt_err_deg(&nav.attitude_quat);
            a.set_armed(false);
            c.set_armed(false);
            assert!(a.arm_f.is_none());
            let level = Some([0.0, 0.0, -GRAVITY_MPS2]);
            a.arm_f = level;
            c.arm_f = level;
            let (na, nc) = (a.update(&next[24]), c.update(&next[24]));
            assert_eq!(na, nc);
            assert_eq!(bits(&a), bits(&c));
            let after = tilt_err_deg(&na.attitude_quat);
            println!("al5 {aiding:?}: tilt error {before:.4} deg before the disarm step, {after:.4} deg after");
            assert!(before > 1.0 && (after - before).abs() < 0.01);
        }
    }

    #[test]
    fn al6_the_stored_force_is_used_once() {
        let t = Tuning::DEFAULT;
        for aiding in [Aiding::ImuBaro, Aiding::Imu] {
            for accelerate in [false, true] {
                let (base, next, _) = handled(&t, aiding, accelerate);
                let mut a = base.clone();
                let j = if accelerate { 20 } else { 4 };
                for s in &next[..j] {
                    a.set_armed(false);
                    a.update(s);
                }
                assert!(a.arm_f.is_some());
                a.set_armed(true);
                a.update(&next[j]);
                assert!(a.arm_f.is_none(), "{aiding:?} accelerate {accelerate}: the force was not consumed");
                let mut c = a.clone();
                c.arm_realign = false;
                assert!(agree(&mut a, &mut c, &next[j + 1..j + 41], true));
            }
            let (base, next, _) = handled(&t, aiding, false);
            for k in 1..=3 {
                let (mut a, idx) = disarmed_again(&base, &next, 4, true, k);
                assert!(a.arm_f.is_none());
                let mut c = a.clone();
                c.arm_realign = false;
                assert!(agree(&mut a, &mut c, &next[idx..idx + 5], true), "{aiding:?} k {k}");
            }
        }
    }

    fn down_err_rad(q: &[f32; 4], d: [f64; 3]) -> f64 {
        let r = rotation_norm(q);
        let e = [f64::from(r[2][0]), f64::from(r[2][1]), f64::from(r[2][2])];
        let c = [e[1] * d[2] - e[2] * d[1], e[2] * d[0] - e[0] * d[2], e[0] * d[1] - e[1] * d[0]];
        (c[0] * c[0] + c[1] * c[1] + c[2] * c[2]).sqrt().atan2(e[0] * d[0] + e[1] * d[1] + e[2] * d[2])
    }

    #[test]
    fn al7_large_tilt_and_large_yaw_are_realigned_with_the_yaw_kept() {
        let t = Tuning::DEFAULT;
        let (roll, pitch) = (35.0_f64.to_radians(), 20.0_f64.to_radians());
        let d = [-pitch.sin(), roll.sin() * pitch.cos(), roll.cos() * pitch.cos()];
        let g = f64::from(GRAVITY_MPS2);
        let force = d.map(|x| (-g * x) as f32);
        for rate in [1.0f64, -1.0] {
            for aiding in [Aiding::ImuBaro, Aiding::Imu] {
                let mut f = Eskf::with_aiding(&t, aiding).unwrap();
                let mut w = World::new(&t);
                let sample = |w: &mut World, gyro: [f64; 3]| {
                    let mut s = w.step();
                    s.imu1.reading.accel_mps2 = force;
                    s.imu1.reading.gyro_rads = gyro.map(|x| x as f32);
                    s
                };
                while w.t_us() < 5_000_000 {
                    let gyro = if w.t_us() < 3_050_000 {
                        d.map(|x| rate * x)
                    } else if w.t_us() >= 3_500_000 && w.t_us() < 4_000_000 {
                        [0.2, -0.1, 0.0]
                    } else {
                        [0.0; 3]
                    };
                    let s = sample(&mut w, gyro);
                    f.set_armed(false);
                    f.update(&s);
                }
                let next: Vec<Sensors> = (0..80).map(|_| sample(&mut w, [0.0; 3])).collect();
                let (mut yaw_worst, mut before_min, mut after_worst, mut ba_worst) = (0.0f64, f64::INFINITY, 0.0f64, 0.0f64);
                let yaw0 = yaw_of(&f.nom.q_quat);
                assert!(yaw0.abs() > 170.0_f64.to_radians() && yaw0.abs() < 178.0_f64.to_radians(), "yaw {yaw0}");
                for j in 0..16 {
                    let e = edge_at(&f, &next, j);
                    let (before, after) = (down_err_rad(&e.nav_pre.attitude_quat, d), down_err_rad(&e.na.attitude_quat, d));
                    let dy = yaw_of(&e.na.attitude_quat) - yaw_of(&e.pre.nom.q_quat);
                    assert!(e.tilt_true);
                    assert!(before > 1.0_f64.to_radians(), "j {j}: error before {before}");
                    let ba = e.pre.nom.ba_mps2.map(f64::from);
                    let bound = (ba[0] * ba[0] + ba[1] * ba[1] + ba[2] * ba[2]).sqrt() / g + 1e-6;
                    assert!(after <= bound, "{aiding:?} rate {rate} j {j}: down-axis error after {after} rad, bound {bound:e}");
                    let f = e.pre.arm_f.expect("a stored interval").map(f64::from);
                    let (roll_a, pitch_a) = ((-f[1]).atan2(-f[2]), f[0].atan2(f[1].hypot(f[2])));
                    let (r1, p1) = roll_pitch(&e.na.attitude_quat);
                    assert!((r1 - roll_a).abs() < 1e-6 && (p1 - pitch_a).abs() < 1e-6, "j {j}: roll {r1} vs {roll_a}, pitch {p1} vs {pitch_a}");
                    ba_worst = ba_worst.max(bound - 1e-6);
                    assert!(dy.abs() < 1e-6, "{aiding:?} rate {rate} j {j}: yaw change {dy}");
                    before_min = before_min.min(before);
                    after_worst = after_worst.max(after);
                    yaw_worst = yaw_worst.max(dy.abs());
                }
                println!(
                    "al7 {aiding:?} rate {rate}: yaw before the edge {:.2} deg; down-axis error before >= {:.3} deg, after <= {after_worst:e} rad (|ba|/g up to {ba_worst:e}); worst yaw change {yaw_worst:e} rad",
                    yaw0.to_degrees(),
                    before_min.to_degrees()
                );
            }
        }
    }

    fn rest_force(roll: f64, pitch: f64, off: [f32; 3]) -> [f32; 3] {
        let g = f64::from(GRAVITY_MPS2);
        let f = [g * pitch.sin(), -g * pitch.cos() * roll.sin(), -g * pitch.cos() * roll.cos()];
        core::array::from_fn(|i| f[i] as f32 + off[i])
    }

    fn held_tilted(t: &Tuning, tilt: (f64, f64), off: [f32; 3], secs: f64, arm_s: f64, masked: bool) -> (Eskf, [f32; 2], bool, f32) {
        let mut f = Eskf::with_aiding(t, Aiding::ImuBaro).unwrap();
        f.baro_full_gain = !masked;
        let mut w = World::new(t);
        let (mut worst, mut exact, mut vd) = ([0.0f32; 2], true, 0.0f32);
        for _ in 0..(secs * 1e6) as u64 / PERIOD_US {
            let mut s = w.step();
            s.imu1.reading.accel_mps2 = rest_force(tilt.0, tilt.1, off);
            f.set_armed(w.t_us() as f64 * 1e-6 >= arm_s);
            let nav = f.update(&s);
            let ba = f.biases().ba_mps2;
            exact &= ba[0].to_bits() == 0 && ba[1].to_bits() == 0;
            worst = [worst[0].max(fabsf(ba[0])), worst[1].max(fabsf(ba[1]))];
            if w.t_us() as f64 * 1e-6 >= 0.5 * secs {
                vd = vd.max(fabsf(nav.velocity_mps[2]));
            }
        }
        (f, worst, exact, vd)
    }

    #[test]
    fn e1_t1_imu_baro_tilted_with_a_horizontal_accelerometer_offset_keeps_b_a_x_and_y_at_exactly_zero() {
        let t = Tuning::DEFAULT;
        let tilt = (10.0_f64.to_radians(), 20.0_f64.to_radians());
        assert!(tilt.0.hypot(tilt.1) < f64::from(t.angle_max_rad));
        let off = [0.15f32, -0.1, 0.0];
        let (f, _, exact, _) = held_tilted(&t, tilt, off, 70.0, 25.0, true);
        assert!(exact, "b_a,x or b_a,y left 0.0");
        assert!(f.stats().baro_fused > 1000 && f.stats().predicts > 1000);
        let (c, worst, exact_c, _) = held_tilted(&t, tilt, off, 70.0, 25.0, false);
        println!("e1 t1: offset {off:?}; masked ba {:?} (bit-exact zero every step); mask off: ba {:?}, largest |ba_x| {:e}, |ba_y| {:e}", f.biases().ba_mps2, c.biases().ba_mps2, worst[0], worst[1]);
        assert!(!exact_c && worst[0] > 0.0 && worst[1] > 0.0, "the control did not move: {worst:?}");
    }

    #[test]
    fn e1_t2_imu_baro_level_with_a_vertical_offset_still_learns_b_a_z() {
        let t = Tuning::DEFAULT;
        let off = [0.0f32, 0.0, 0.2];
        let run = |z_masked: bool| {
            let mut f = Eskf::with_aiding(&t, Aiding::ImuBaro).unwrap();
            f.baro_abias_z_mask = z_masked;
            let mut w = World::new(&t);
            let (mut sq, mut n, mut vmax) = (0.0f64, 0u32, 0.0f64);
            for _ in 0..60_000_000 / PERIOD_US {
                let mut s = w.step();
                s.imu1.reading.accel_mps2 = rest_force(0.0, 0.0, off);
                f.set_armed(w.t_us() >= 20_000_000);
                let nav = f.update(&s);
                if w.t_us() >= 30_000_000 {
                    let e = f64::from(nav.velocity_mps[2]);
                    sq += e * e;
                    vmax = vmax.max(e.abs());
                    n += 1;
                }
            }
            (f.biases().ba_mps2, (sq / f64::from(n)).sqrt(), vmax)
        };
        let (ba, rms, vmax) = run(false);
        let (ba_m, rms_m, vmax_m) = run(true);
        println!("e1 t2: offset {off:?}; ba_z after 60 s {:e} (offset {}); v_D error over the last 30 s rms {rms:e} max {vmax:e}; z masked: ba_z {:e}, rms {rms_m:e} max {vmax_m:e}", ba[2], off[2], ba_m[2]);
        assert_eq!((ba[0].to_bits(), ba[1].to_bits()), (0, 0));
        assert!(ba[2] > 0.0 && fabsf(ba[2] - off[2]) < off[2], "ba_z {} does not move toward {}", ba[2], off[2]);
        assert_eq!((ba_m[0].to_bits(), ba_m[1].to_bits(), ba_m[2].to_bits()), (0, 0, 0));
        assert!(rms_m > rms, "z masked rms {rms_m} not larger than {rms}");
    }

    #[test]
    fn e1_t3_the_arming_edge_aligns_to_the_raw_horizontal_force_with_the_barometer_running() {
        let t = Tuning::DEFAULT;
        let off = [0.15f32, -0.1, 0.0];
        let g = f64::from(GRAVITY_MPS2);
        let tilt = (10.0_f64.to_radians(), 20.0_f64.to_radians());
        let fixture = |masked: bool| {
            let mut f = Eskf::with_aiding(&t, Aiding::ImuBaro).unwrap();
            f.baro_full_gain = !masked;
            let mut w = World::new(&t);
            while w.t_us() < 64_000_000 {
                let mut s = w.step();
                let held = w.t_us() < 60_000_000;
                s.imu1.reading.accel_mps2 = if held { rest_force(tilt.0, tilt.1, off) } else { rest_force(0.0, 0.0, off) };
                if (60_000_000..60_500_000).contains(&w.t_us()) {
                    s.imu1.reading.gyro_rads = [-2.0 * tilt.0 as f32, -2.0 * tilt.1 as f32, 0.0];
                }
                f.set_armed(false);
                f.update(&s);
            }
            let next: Vec<Sensors> = (0..80)
                .map(|_| {
                    let mut s = w.step();
                    s.imu1.reading.accel_mps2 = rest_force(0.0, 0.0, off);
                    s
                })
                .collect();
            (f, next)
        };
        let mut departures = [0.0f64; 2];
        for (k, masked) in [true, false].into_iter().enumerate() {
            let (base, next) = fixture(masked);
            let (mut worst, mut bound_max, mut ba_x) = (0.0f64, 0.0f64, 0.0f32);
            for j in 0..16 {
                let e = edge_at(&base, &next, j);
                let f = e.pre.arm_f.expect("a stored interval").map(f64::from);
                let raw = [f64::from(off[0]), f64::from(off[1]), -g];
                if masked {
                    assert!((f[0] - raw[0]).abs() <= 1e-6 * raw[0].abs() && (f[1] - raw[1]).abs() <= 1e-6 * raw[1].abs(), "j {j}: stored {f:?} raw {raw:?}");
                }
                let roll = (-raw[1]).atan2(-raw[2]);
                let pitch = raw[0].atan2(raw[1].hypot(raw[2]));
                let (r1, p1) = roll_pitch(&e.na.attitude_quat);
                let d = (r1 - roll).abs().max((p1 - pitch).abs());
                let dz = f64::from(e.pre.nom.ba_mps2[2]).abs();
                let bound = raw[0].abs().max(raw[1].abs()) * dz / ((g - dz) * (g - dz)) + 1e-6;
                if masked {
                    assert_eq!((e.pre.nom.ba_mps2[0].to_bits(), e.pre.nom.ba_mps2[1].to_bits()), (0, 0));
                    assert!(d <= bound, "j {j}: roll {r1} vs {roll}, pitch {p1} vs {pitch}, bound {bound:e}");
                    let y0 = yaw_of(&e.pre.nom.q_quat);
                    assert!((yaw_of(&e.na.attitude_quat) - y0).abs() < 1e-6);
                } else {
                    ba_x = ba_x.max(fabsf(e.pre.nom.ba_mps2[0]));
                    assert!(d > 100.0 * bound, "j {j}: the mask-off tilt differs by only {d:e}, bound {bound:e}");
                    let (ba, ratio) = (f64::from(e.pre.nom.ba_mps2[0]), (p1 - pitch).abs() * g);
                    assert!((ratio - ba.abs()).abs() <= 0.05 * ba.abs() + bound * g, "j {j}: pitch departure * g {ratio:e}, |b_a,x| {}", ba.abs());
                }
                worst = worst.max(d);
                bound_max = bound_max.max(bound);
            }
            departures[k] = worst;
            println!("e1 t3: mask {masked}: largest roll/pitch departure from the raw-force alignment {worst:e} rad (bound {bound_max:e}; offset/g = {:e}, ba_x before the edge {ba_x:e})", f64::from(off[0]) / g);
        }
        assert!(departures[1] > departures[0]);
    }

    #[test]
    fn e1_t4_a_rejected_barometer_changes_nothing_resets_the_height_in_time_and_p_stays_a_covariance() {
        let t = Tuning::DEFAULT;
        let (f, _, _, _) = held_tilted(&t, (0.2, 0.3), [0.15, -0.1, 0.1], 20.0, 5.0, true);
        let r = t.nav_baro_sigma_m * t.nav_baro_sigma_m;
        let s = f.p[POS + 2][POS + 2] + r;
        let innov = 1.001 * t.nav_gate_sigma_ratio * sqrtf(s);
        let (mut a, before) = (f.clone(), bits(&f));
        assert_eq!(a.fuse_baro_masked(innov, r), (false, s));
        assert_eq!(bits(&a), before);
        assert_eq!(a.fuse_baro_masked(-innov, r), (false, s));
        assert_eq!(bits(&a), before);
        assert!(a.fuse_baro_masked(0.999 * t.nav_gate_sigma_ratio * sqrtf(s), r).0, "just inside the gate was rejected");
        let mut u = f.clone();
        assert!(!u.fuse_unit(POS + 2, innov, r).0 && bits(&u) == before);
        let mut f = Eskf::with_aiding(&t, Aiding::ImuBaro).unwrap();
        let mut w = World::new(&t);
        let (mut last_aid, mut reset_at) = (0u64, None);
        for _ in 0..40_000_000 / PERIOD_US {
            let mut s = w.step();
            s.imu1.reading.accel_mps2 = rest_force(0.2, 0.3, [0.0; 3]);
            if w.t_us() >= 20_000_000 {
                if let Some(b) = s.baro.as_mut() {
                    b.reading.pressure_pa = pressure_at(100.0);
                }
            }
            f.set_armed(w.t_us() >= 5_000_000);
            let (aid, resets) = (f.last_baro_aid_us, f.stats().height_resets);
            f.update(&s);
            if reset_at.is_none() && w.t_us() >= 20_000_000 && f.stats().height_resets > resets {
                (last_aid, reset_at) = (aid.unwrap(), Some(f.horizon()));
            }
        }
        let gated = f.stats().baro_gated;
        let at = reset_at.expect("no height reset");
        println!("e1 t4: last accepted barometer aid at {last_aid} us, height reset at {at} us ({} us later, timeout {}), gated samples {gated}", at - last_aid, t.nav_aid_timeout_us);
        assert!(gated > 0 && at - last_aid >= t.nav_aid_timeout_us && at - last_aid < t.nav_aid_timeout_us + 100_000, "{}", at - last_aid);
        assert!(f.stats().baro_fused > 1000);
        let mut f = Eskf::with_aiding(&t, Aiding::ImuBaro).unwrap();
        let mut w = World::new(&t);
        let mut bad = 0u32;
        for k in 0..120_000_000 / PERIOD_US {
            let sec = w.t_us() as f64 * 1e-6;
            let phase = (sec / 7.0) as u32;
            w.a = [[0.0, 1.5, -1.0, 0.5][phase as usize % 4], [0.5, 0.0, 1.0, -2.0][phase as usize % 4], [0.3, -0.4, 0.0, 0.8][phase as usize % 4]];
            w.yaw_rate = 0.3 * ((phase % 3) as f64 - 1.0);
            let mut s = w.step();
            let tilt = (0.3 * (sec * 0.7).sin(), 0.4 * (sec * 0.45).cos());
            s.imu1.reading.accel_mps2 = {
                let a = rest_force(tilt.0, tilt.1, [0.15, -0.1, 0.1]);
                [a[0] + 0.2 * s.imu1.reading.accel_mps2[0], a[1] + 0.2 * s.imu1.reading.accel_mps2[1], a[2] + 0.2 * (s.imu1.reading.accel_mps2[2] + GRAVITY_MPS2)]
            };
            s.imu1.reading.gyro_rads = [(0.2 * (sec * 1.3).sin()) as f32, (0.15 * (sec * 0.9).cos()) as f32, s.imu1.reading.gyro_rads[2]];
            if (60.0..75.0).contains(&sec) {
                s.baro = None;
            } else if (90.0..100.0).contains(&sec) {
                if let Some(b) = s.baro.as_mut() {
                    b.reading.pressure_pa = pressure_at(60.0);
                }
            }
            f.set_armed(sec >= 10.0 && (sec < 50.0 || sec >= 80.0));
            f.update(&s);
            if k % 8 == 0 {
                let sym = (0..N).all(|i| (0..N).all(|j| f.p[i][j].to_bits() == f.p[j][i].to_bits()));
                let fin = f.finite() && (0..N).all(|i| f.p[i][i] >= 0.0);
                bad += u32::from(!(sym && fin));
            }
        }
        let st = f.stats();
        println!("e1 t4: 120 s mixed motion, steps with P not symmetric/finite/non-negative {bad}, stats baro fused {} gated {} resets {} reinits {}", st.baro_fused, st.baro_gated, st.height_resets, st.reinits);
        assert_eq!(bad, 0);
        assert!(st.baro_fused > 1000 && st.baro_gated > 0);
    }

    #[test]
    fn e1_t5_the_masked_update_equals_an_independent_f64_joseph_reference() {
        let t = Tuning::DEFAULT;
        let (f, _, _, _) = held_tilted(&t, (0.2, 0.3), [0.15, -0.1, 0.1], 20.0, 5.0, true);
        let r = f64::from(t.nav_baro_sigma_m * t.nav_baro_sigma_m);
        let innov = 0.3f32;
        let k = POS + 2;
        let p: Vec<Vec<f64>> = f.p.iter().map(|row| row.iter().map(|&x| f64::from(x)).collect()).collect();
        let s = p[k][k] + r;
        let mut kg: Vec<f64> = (0..N).map(|i| p[i][k] / s).collect();
        for (i, v) in kg.iter_mut().enumerate() {
            if i != POS + 2 && i != VEL + 2 && i != ACCEL_BIAS + 2 {
                *v = 0.0;
            }
        }
        let imkh = |i: usize, j: usize| f64::from(u8::from(i == j)) - kg[i] * f64::from(u8::from(j == k));
        let reference: Vec<Vec<f64>> = (0..N)
            .map(|i| {
                (0..N)
                    .map(|j| {
                        let mut v = kg[i] * r * kg[j];
                        for a in 0..N {
                            for b in 0..N {
                                v += imkh(i, a) * p[a][b] * imkh(j, b);
                            }
                        }
                        v
                    })
                    .collect()
            })
            .collect();
        let mut g = f.clone();
        assert!(g.fuse_baro_masked(innov, r as f32).0);
        let mut worst = 0.0f64;
        for i in 0..N {
            for j in 0..N {
                let scale = (p[i][i] * p[j][j]).sqrt().max(1e-30);
                worst = worst.max((f64::from(g.p[i][j]) - reference[i][j]).abs() / scale);
            }
        }
        let dz = kg[ACCEL_BIAS + 2] * f64::from(innov);
        let moved = f64::from(g.nom.ba_mps2[2] - f.nom.ba_mps2[2]);
        println!("e1 t5: worst |P - reference| / sqrt(P_ii P_jj) {worst:e}; b_a,z step {moved:e} vs reference {dz:e}; unmasked K of b_a,x {:e}", p[ACCEL_BIAS][k] / s);
        assert!(worst < 1e-5, "{worst:e}");
        assert!(p[ACCEL_BIAS][k].abs() > 0.0 && p[ACCEL_BIAS + 1][k].abs() > 0.0, "the masked entries were already 0");
        assert_eq!((g.nom.ba_mps2[0].to_bits(), g.nom.ba_mps2[1].to_bits()), (f.nom.ba_mps2[0].to_bits(), f.nom.ba_mps2[1].to_bits()));
        assert!((moved - dz).abs() <= 4.0 * f64::from(f32::EPSILON) * f64::from(g.nom.ba_mps2[2].abs()) + 1e-6 * dz.abs(), "{moved:e} vs {dz:e}");
    }

    #[test]
    fn e1_f_i_full_and_imu_are_bit_identical_with_the_mask_on_and_off() {
        let t = Tuning::DEFAULT;
        for aiding in [Aiding::Full, Aiding::Imu] {
            let (mut a, mut b) = (Eskf::with_aiding(&t, aiding).unwrap(), Eskf::with_aiding(&t, aiding).unwrap());
            b.baro_full_gain = true;
            let mut w = World::new(&t);
            w.v = [1.0, 0.5, 0.0];
            let mut ba_moved = false;
            for _ in 0..30_000_000 / PERIOD_US {
                let s = w.step();
                let armed = w.t_us() >= 5_000_000;
                a.set_armed(armed);
                b.set_armed(armed);
                assert_eq!(a.update(&s), b.update(&s));
                assert_eq!(a.biases(), b.biases());
                assert_eq!(bits(&a), bits(&b));
                ba_moved |= a.biases().ba_mps2 != [0.0; 3];
            }
            assert_eq!(a.stats(), b.stats());
            println!("e1 f/i {aiding:?}: stats {:?}, accelerometer bias ever non-zero {ba_moved}", a.stats());
            if aiding == Aiding::Full {
                assert!(a.stats().gps_pos_fused > 0 && a.stats().mag_fused > 0 && a.stats().baro_fused > 0);
            } else {
                assert!(a.stats().noaid > 0 && a.stats().baro_fused == 0);
            }
        }
    }

    fn moving_sample(w: &mut World, sec: f64) -> Sensors {
        let phase = (sec / 7.0) as u32;
        w.a = [[0.0, 1.5, -1.0, 0.5][phase as usize % 4], [0.5, 0.0, 1.0, -2.0][phase as usize % 4], [0.3, -0.4, 0.0, 0.8][phase as usize % 4]];
        w.yaw_rate = 0.3 * ((phase % 3) as f64 - 1.0);
        let mut s = w.step();
        let tilt = (0.3 * (sec * 0.7).sin(), 0.4 * (sec * 0.45).cos());
        s.imu1.reading.accel_mps2 = {
            let a = rest_force(tilt.0, tilt.1, [0.15, -0.1, 0.1]);
            [a[0] + 0.2 * s.imu1.reading.accel_mps2[0], a[1] + 0.2 * s.imu1.reading.accel_mps2[1], a[2] + 0.2 * (s.imu1.reading.accel_mps2[2] + GRAVITY_MPS2)]
        };
        s.imu1.reading.gyro_rads = [(0.2 * (sec * 1.3).sin()) as f32, (0.15 * (sec * 0.9).cos()) as f32, s.imu1.reading.gyro_rads[2]];
        s
    }

    fn warm_imu_baro(t: &Tuning, secs: u64) -> Eskf {
        let mut f = Eskf::with_aiding(t, Aiding::ImuBaro).unwrap();
        let mut w = World::new(t);
        for _ in 0..secs * 1_000_000 / PERIOD_US {
            let sec = w.t_us() as f64 * 1e-6;
            let s = moving_sample(&mut w, sec);
            f.set_armed(sec >= 10.0);
            f.update(&s);
        }
        f
    }

    #[test]
    fn h_t1_one_imu_baro_barometer_fusion_changes_only_d_vd_and_ba_z() {
        let t = Tuning { nav_baro_sigma_m: 0.5, ..Tuning::DEFAULT };
        let f = warm_imu_baro(&t, 40);
        let (d, vd, bz) = (POS + 2, VEL + 2, ACCEL_BIAS + 2);
        let outside = |i: usize| i != d && i != vd && i != bz;
        for k in [d, vd] {
            for j in (ATT..ATT + 3).chain(VEL..VEL + 2).chain(GYRO_BIAS..GYRO_BIAS + 3) {
                assert!(f.p[k][j] != 0.0 && f.p[k][j].is_finite(), "P[{k}][{j}] = {}", f.p[k][j]);
            }
        }
        let r = f.t.nav_baro_sigma_m * f.t.nav_baro_sigma_m;
        let innov = 0.3f32;
        assert!(innov * innov <= f.t.nav_gate_sigma_ratio * f.t.nav_gate_sigma_ratio * (f.p[d][d] + r), "the innovation is outside the gate");
        let mut a = f.clone();
        assert!(a.fuse_baro_masked(innov, r).0, "the fusion was not accepted");
        let q_bits = |e: &Eskf| e.nom.q_quat.map(f32::to_bits);
        assert_eq!(q_bits(&a), q_bits(&f), "attitude");
        assert_eq!(a.nom.bg_rads.map(f32::to_bits), f.nom.bg_rads.map(f32::to_bits), "gyro bias");
        assert_eq!([a.nom.v_mps[0].to_bits(), a.nom.v_mps[1].to_bits()], [f.nom.v_mps[0].to_bits(), f.nom.v_mps[1].to_bits()], "v_N, v_E");
        assert_eq!([a.nom.p_m[0].to_bits(), a.nom.p_m[1].to_bits()], [f.nom.p_m[0].to_bits(), f.nom.p_m[1].to_bits()], "p_N, p_E");
        assert_eq!([a.nom.ba_mps2[0].to_bits(), a.nom.ba_mps2[1].to_bits()], [f.nom.ba_mps2[0].to_bits(), f.nom.ba_mps2[1].to_bits()], "b_a,x, b_a,y");
        for i in (0..N).filter(|&i| outside(i)) {
            for j in (0..N).filter(|&j| outside(j)) {
                assert_eq!(a.p[i][j].to_bits(), f.p[i][j].to_bits(), "P[{i}][{j}]");
            }
        }
        let moved = [a.nom.p_m[2] != f.nom.p_m[2], a.nom.v_mps[2] != f.nom.v_mps[2], a.nom.ba_mps2[2] != f.nom.ba_mps2[2]];
        assert!(moved.iter().all(|m| *m), "D, v_D, b_a,z moved: {moved:?}");
        let inside_changed = (0..N).filter(|&i| !outside(i)).any(|i| (0..N).any(|j| a.p[i][j].to_bits() != f.p[i][j].to_bits()));
        assert!(inside_changed, "P did not change inside the vertical rows");
        let mut c = f.clone();
        c.baro_full_gain = true;
        assert!(c.fuse_baro_masked(innov, r).0);
        let dq = (0..4).fold(0.0f32, |m, i| m.max(fabsf(c.nom.q_quat[i] - f.nom.q_quat[i])));
        let tol_q = 100.0 * f32::EPSILON * f.nom.q_quat.iter().fold(0.0f32, |m, v| m.max(fabsf(*v)));
        let dbg = (0..3).fold(0.0f32, |m, i| m.max(fabsf(c.nom.bg_rads[i] - f.nom.bg_rads[i])));
        let tol_bg = 100.0 * f32::EPSILON * f.nom.bg_rads.iter().fold(0.0f32, |m, v| m.max(fabsf(*v)));
        println!(
            "h t1: masked: D {:e} -> {:e}, vD {:e} -> {:e}, ba_z {:e} -> {:e}, attitude/bg/vNE/pNE/ba_xy bit-identical; full gain: max |dq| {dq:e} (tolerance {tol_q:e}), max |dbg| {dbg:e} rad/s (tolerance {tol_bg:e}), dv_N {:e}",
            f.nom.p_m[2], a.nom.p_m[2], f.nom.v_mps[2], a.nom.v_mps[2], f.nom.ba_mps2[2], a.nom.ba_mps2[2], c.nom.v_mps[0] - f.nom.v_mps[0]
        );
        assert!(dq > tol_q && dbg > tol_bg, "the control did not move: {dq:e} vs {tol_q:e}, {dbg:e} vs {tol_bg:e}");
    }

    #[test]
    fn h_t2_a_long_gusty_run_keeps_p_a_covariance() {
        let t = Tuning { nav_baro_sigma_m: 0.5, ..Tuning::DEFAULT };
        let covariance = |f: &Eskf| (0..N).all(|i| (0..N).all(|j| f.p[i][j].to_bits() == f.p[j][i].to_bits())) && f.finite() && (0..N).all(|i| f.p[i][i] >= 0.0);
        let mut f = Eskf::with_aiding(&t, Aiding::ImuBaro).unwrap();
        let mut w = World::new(&t);
        let mut bad = 0u32;
        let mut baro_off = 0.0f64;
        for _ in 0..120_000_000 / PERIOD_US {
            let sec = w.t_us() as f64 * 1e-6;
            let mut s = moving_sample(&mut w, sec);
            baro_off = if (20.0..28.0).contains(&sec) {
                1.5
            } else if (40.0..46.0).contains(&sec) {
                -2.0
            } else if (60.0..64.0).contains(&sec) || (70.0..71.0).contains(&sec) {
                1.0
            } else if (85.0..95.0).contains(&sec) {
                -1.5
            } else if (100.0..101.0).contains(&sec) {
                2.0
            } else {
                0.0
            };
            if baro_off != 0.0 {
                if let Some(b) = s.baro.as_mut() {
                    b.reading.pressure_pa = pressure_at(-w.p[2] + baro_off);
                }
            }
            f.set_armed(sec >= 10.0 && (sec < 50.0 || (sec >= 55.0 && sec < 80.0) || sec >= 90.0));
            f.update(&s);
            bad += u32::from(!covariance(&f));
        }
        let st = f.stats();
        println!("h t2: 120 s gusty, steps with P not symmetric/finite/non-negative {bad}, baro fused {} gated {} resets {} reinits {} (last offset {baro_off})", st.baro_fused, st.baro_gated, st.height_resets, st.reinits);
        assert_eq!(bad, 0);
        assert!(st.baro_fused > 1000 && st.baro_gated + st.height_resets > 0, "the gusts did not reach the gate or the reset");
        let mut c = f.clone();
        c.p[3][7] = f32::from_bits(c.p[3][7].to_bits() ^ 1);
        assert!(!covariance(&c));
        let mut c = f.clone();
        c.p[4][4] = -1e-9;
        assert!(!covariance(&c));
        let mut c = f.clone();
        c.p[POS + 2][POS + 2] = f32::NAN;
        assert!(!covariance(&c));
    }

    #[test]
    fn h_t3_ba_z_still_converges_while_held_tilted_about_20_deg() {
        let t = Tuning::DEFAULT;
        let off = [0.0f32, 0.0, 0.2];
        let tilt = (0.0_f64, 20.0_f64.to_radians());
        let run = |z_masked: bool| {
            let mut f = Eskf::with_aiding(&t, Aiding::ImuBaro).unwrap();
            f.baro_abias_z_mask = z_masked;
            let mut w = World::new(&t);
            let (mut sq, mut n, mut vmax) = (0.0f64, 0u32, 0.0f64);
            for _ in 0..60_000_000 / PERIOD_US {
                let mut s = w.step();
                s.imu1.reading.accel_mps2 = rest_force(tilt.0, tilt.1, off);
                f.set_armed(w.t_us() >= 20_000_000);
                let nav = f.update(&s);
                if w.t_us() >= 30_000_000 {
                    let e = f64::from(nav.velocity_mps[2]);
                    sq += e * e;
                    vmax = vmax.max(e.abs());
                    n += 1;
                }
            }
            (f.biases().ba_mps2, (sq / f64::from(n)).sqrt(), vmax)
        };
        let (ba, rms, vmax) = run(false);
        let (ba_m, rms_m, vmax_m) = run(true);
        println!("h t3: tilt 20 deg, offset {off:?}; ba_z after 60 s {:e} (offset {}); v_D error over the last 30 s rms {rms:e} max {vmax:e}; z masked: ba_z {:e}, rms {rms_m:e} max {vmax_m:e}", ba[2], off[2], ba_m[2]);
        assert_eq!((ba[0].to_bits(), ba[1].to_bits()), (0, 0));
        assert!(ba[2] > 0.0 && fabsf(ba[2] - off[2]) < off[2], "ba_z {} does not move toward {}", ba[2], off[2]);
        assert_eq!((ba_m[0].to_bits(), ba_m[1].to_bits(), ba_m[2].to_bits()), (0, 0, 0));
        assert!(rms_m > rms, "z masked rms {rms_m} not larger than {rms}");
    }

    #[test]
    fn h_t5_imu_baro_and_imu_rates_z_is_mahonys_for_any_z_bias_and_full_is_unchanged() {
        let t = Tuning::DEFAULT;
        for aiding in [Aiding::ImuBaro, Aiding::Imu, Aiding::Full] {
            let mut f = Eskf::with_aiding(&t, aiding).unwrap();
            let mut m = Mahony::new(&t);
            let mut w = World::new(&t);
            let (mut worst_ctl, mut ctl_differs, mut bg_min, mut aligned, mut nonzero) = (0.0f64, 0u32, f32::INFINITY, false, 0u32);
            for k in 0..20_000_000 / PERIOD_US {
                let mut s = w.step();
                let ph = k as f32 * PERIOD_US as f32 * 1e-6;
                s.imu1.reading.gyro_rads = [0.3 * sinf(2.0 * PI * 1.7 * ph), 0.2 * cosf(2.0 * PI * 0.6 * ph), 0.1 * sinf(2.0 * PI * 3.1 * ph) + 0.03];
                let armed = w.t_us() >= 4_000_000;
                f.set_armed(armed);
                m.set_armed(armed);
                f.nom.bg_rads[2] = 0.05;
                let (nf, nm) = (f.update(&s), m.update(&s));
                let checked = aligned;
                aligned = nf.valid.tilt;
                if !checked {
                    continue;
                }
                let bg = f.biases().bg_rads;
                bg_min = bg_min.min(fabsf(bg[2]));
                if aiding == Aiding::Full {
                    nonzero += u32::from(bg[2] != 0.0);
                    for i in 0..3 {
                        assert_eq!(nf.rates_rads[i].to_bits(), (f.horizon_gyro[i] - bg[i]).to_bits(), "Full step {k} axis {i}");
                    }
                    continue;
                }
                assert!(bg[2] != 0.0, "{aiding:?} step {k}: the z bias is 0");
                assert_eq!(nf.rates_rads[2].to_bits(), nm.rates_rads[2].to_bits(), "{aiding:?} step {k}: z differs from Mahony's");
                for i in 0..2 {
                    assert_eq!(nf.rates_rads[i].to_bits(), (nm.rates_rads[i] - bg[i]).to_bits(), "{aiding:?} step {k} axis {i}");
                }
                let d1 = f64::from(nm.rates_rads[2]) - f64::from(bg[2]);
                let diff = f64::from(nf.rates_rads[2]) - d1;
                worst_ctl = worst_ctl.max((diff - f64::from(bg[2])).abs() / f64::from(bg[2]).abs());
                ctl_differs += u32::from((nm.rates_rads[2] - bg[2]).to_bits() != nf.rates_rads[2].to_bits());
                assert!((diff - f64::from(bg[2])).abs() <= 2.0 * f64::EPSILON * f64::from(bg[2]).abs(), "{aiding:?} step {k}: D1 form minus output {diff:e}, bg_z {}", bg[2]);
            }
            if aiding == Aiding::Full {
                println!("h t5 Full: rates = horizon gyro - full bias bit for bit on every step; b_g,z non-zero on {nonzero} steps");
                assert!(nonzero > 10_000);
            } else {
                println!("h t5 {aiding:?}: smallest |bg_z| over the run {bg_min:e}; D1 form differs from the output by bg_z (worst relative departure {worst_ctl:e}); f32 D1 form differs in bits on {ctl_differs} steps");
                assert!(ctl_differs > 0);
            }
        }
    }

    fn g1_stream(t: &Tuning, secs: u64) -> Vec<Sensors> {
        let mut w = World::new(t);
        w.yaw = 0.4;
        w.v = [2.0, 0.5, 0.0];
        w.gps_vel = true;
        let mut out: Vec<Sensors> = Vec::new();
        while w.t_us() < secs * 1_000_000 {
            let mut s = w.step();
            match out.len() {
                20_000 => s.imu1.reading.accel_mps2[1] = f32::NAN,
                24_000 => s.imu1.t_us = out.last().unwrap().imu1.t_us,
                30_000 => {
                    for _ in 0..15 {
                        w.step();
                    }
                    s = w.step();
                }
                _ => {}
            }
            out.push(s);
        }
        out
    }

    fn g1_finite(s: &Sensors) -> bool {
        let r = &s.imu1.reading;
        r.gyro_rads.iter().chain(&r.accel_mps2).all(|v| v.is_finite())
    }

    fn g1_nav_bits(n: &NavState) -> Vec<u32> {
        let mut v: Vec<u32> = n.attitude_quat.iter().chain(&n.rates_rads).chain(&n.velocity_mps).chain(&n.position_m).map(|x| x.to_bits()).collect();
        v.push(n.t_us as u32);
        v.push((n.t_us >> 32) as u32);
        let f = n.valid;
        v.extend([f.tilt, f.heading, f.rates, f.velocity_ne, f.velocity_d, f.position_ne, f.position_d].map(u32::from));
        match n.sigma {
            Some(s) => v.extend([s.tilt_rad, s.heading_rad, s.velocity_ne_mps, s.velocity_d_mps, s.position_ne_m, s.position_d_m].map(f32::to_bits)),
            None => v.push(u32::MAX),
        }
        v
    }

    fn g1_bits<const R: usize>(e: &EskfN<R>) -> Vec<u32> {
        let n = &e.nom;
        let Biases { bg_rads: bg, ba_mps2: ba } = e.biases();
        let mut v: Vec<u32> = n.q_quat.iter().chain(&n.v_mps).chain(&n.p_m).chain(&n.bg_rads).chain(&n.ba_mps2).chain(&n.dvel_mps).chain(&e.hold_ne).chain(&e.rates_lpf).chain(&bg).chain(&ba).map(|x| x.to_bits()).collect();
        v.extend(e.p.iter().flatten().map(|x| x.to_bits()));
        let sg = e.sigmas();
        v.extend(sg.att_rad.iter().chain(&sg.vel_mps).chain(&sg.pos_m).chain(&sg.gyro_bias_rads).chain(&sg.accel_bias_mps2).map(|x| x.to_bits()));
        v.push(n.dt_sum_s.to_bits());
        v
    }

    #[test]
    fn g1_a_a_ring_of_one_equals_the_full_ring_for_every_zero_delay_variant() {
        let zero = Tuning { nav_gps_delay_us: 0, ..Tuning::DEFAULT };
        for (aiding, t) in [(Aiding::ImuBaro, Tuning::DEFAULT), (Aiding::Imu, Tuning::DEFAULT), (Aiding::Full, zero)] {
            let stream = g1_stream(&t, 60);
            let mut a = EskfN::<1>::with_aiding(&t, aiding).unwrap();
            let mut b = EskfN::<RING>::with_aiding(&t, aiding).unwrap();
            for (k, s) in stream.iter().enumerate() {
                let armed = s.imu1.t_us >= 5_000_000;
                a.set_armed(armed);
                b.set_armed(armed);
                let (na, nb) = (a.update(s), b.update(s));
                assert_eq!(g1_nav_bits(&na), g1_nav_bits(&nb), "{aiding:?} step {k}: NavState");
                assert_eq!(g1_bits(&a), g1_bits(&b), "{aiding:?} step {k}: state");
                assert_eq!(a.stats(), b.stats(), "{aiding:?} step {k}: stats");
                assert!(a.events().eq(b.events()), "{aiding:?} step {k}: events");
                assert_eq!((a.ring.len, b.ring.len), (0, 0), "{aiding:?} step {k}: the ring is empty between steps");
            }
            let st = a.stats();
            println!("g1-a: {aiding:?}: predicts {} baro fused {} mag fused {} gps resets {} pos fused {}", st.predicts, st.baro_fused, st.mag_fused, st.gps_resets, st.gps_pos_fused);
            assert!(st.predicts > 1000);
            if aiding != Aiding::Imu {
                assert!(st.baro_fused > 100);
            }
            if aiding == Aiding::Full {
                assert!(st.mag_fused > 10 && st.gps_resets >= 1 && st.gps_pos_fused > 10, "{st:?}");
            }
        }
    }

    #[test]
    fn g1_b_the_constructor_refuses_a_short_ring_only_with_a_horizon_delay() {
        assert_eq!(EskfN::<1>::with_aiding(&Tuning::DEFAULT, Aiding::Full).err(), Some(EskfError::RingTooSmall));
        assert_eq!(EskfN::<1>::new(&Tuning::DEFAULT).err(), Some(EskfError::RingTooSmall));
        assert_eq!(EskfN::<{ RING - 1 }>::new(&Tuning::DEFAULT).err(), Some(EskfError::RingTooSmall));
        assert!(EskfN::<RING>::new(&Tuning::DEFAULT).is_ok());
        let zero = Tuning { nav_gps_delay_us: 0, ..Tuning::DEFAULT };
        assert!(EskfN::<1>::with_aiding(&zero, Aiding::Full).is_ok());
        assert!(EskfN::<7>::with_aiding(&zero, Aiding::Full).is_ok());
        assert!(EskfN::<1>::with_aiding(&Tuning::DEFAULT, Aiding::ImuBaro).is_ok());
        assert!(EskfN::<1>::with_aiding(&Tuning::DEFAULT, Aiding::Imu).is_ok());
        let far = Tuning { nav_gps_delay_us: Tuning::DEFAULT.nav_buffer_us + 1, ..Tuning::DEFAULT };
        assert_eq!(EskfN::<1>::new(&far).err(), Some(EskfError::DelayBeyondBuffer));
    }

    #[test]
    fn g1_f_a_ring_of_zero_is_refused_for_every_variant_and_delay() {
        let zero = Tuning { nav_gps_delay_us: 0, ..Tuning::DEFAULT };
        for aiding in [Aiding::Full, Aiding::ImuBaro, Aiding::Imu] {
            for t in [Tuning::DEFAULT, zero] {
                assert_eq!(EskfN::<0>::with_aiding(&t, aiding).err(), Some(EskfError::RingTooSmall), "{aiding:?}");
            }
        }
        assert_eq!(EskfN::<0>::new(&Tuning::DEFAULT).err(), Some(EskfError::RingTooSmall));
        let far = Tuning { nav_gps_delay_us: Tuning::DEFAULT.nav_buffer_us + 1, ..Tuning::DEFAULT };
        assert!(EskfN::<0>::new(&far).is_err());
    }

    #[test]
    fn g1_g_a_reset_and_a_reinitialisation_in_one_update_report_no_reset() {
        let t = Tuning::DEFAULT;
        let mut w = World::new(&t);
        w.v = [2.0, 0.5, 0.0];
        w.gps_vel = true;
        let stream: Vec<Sensors> = (0..8_000_000 / PERIOD_US).map(|_| w.step()).collect();
        let armed = |s: &Sensors| s.imu1.t_us >= 5_000_000;
        let mut dry = Eskf::new(&t).unwrap();
        let mut at = None;
        for (k, s) in stream.iter().enumerate() {
            dry.set_armed(armed(s));
            dry.update(s);
            if at.is_none() && dry.last_reset().is_some() && dry.stats().gps_resets == 1 {
                at = Some(k);
            }
        }
        let k0 = at.expect("a GNSS reset");
        let mut f = Eskf::new(&t).unwrap();
        for (k, s) in stream.iter().enumerate().take(k0 + 3) {
            f.set_armed(armed(s));
            if k == k0 {
                assert_eq!(f.stats().reinits, 0);
                f.nom.bg_rads[0] = f32::NAN;
            }
            let (resets, reinits) = (f.stats().gps_resets, f.stats().reinits);
            f.update(s);
            if k == k0 {
                assert_eq!(f.stats().gps_resets, resets + 1, "the step's job was the GNSS reset");
                assert_eq!(f.stats().reinits, reinits + 1, "and the state went non-finite");
                assert!(!f.tilt_aligned());
                assert_eq!(f.last_reset(), None, "a re-initialisation leaves no reset to apply");
            }
        }
    }

    #[test]
    fn g1_c_the_ring_is_the_whole_size_difference() {
        let (big, small, entry) = (core::mem::size_of::<Eskf>(), core::mem::size_of::<EskfZ>(), core::mem::size_of::<ImuEntry>());
        println!("g1-c: size_of Eskf {big} B, EskfZ {small} B, ImuEntry {entry} B, difference {} B, (RING - 1) * ImuEntry {} B", big - small, (RING - 1) * entry);
        assert_eq!(entry, 32);
        assert_eq!(big - small, (RING - 1) * entry);
    }

    #[allow(clippy::type_complexity, reason = "a test helper returning the three nominal-state tuples")]
    fn g1_after_integration<const R: usize>(pre: &EskfN<R>, s: &Sensors, req: Option<u64>) -> (([f32; 4], [f32; 3], [f32; 3]), Option<(u64, [f32; 4], [f32; 3], [f32; 3])>, usize) {
        let now = s.imu1.t_us;
        let r = &s.imu1.reading;
        let mut ring: VecDeque<ImuEntry> = (0..pre.ring.len).map(|i| pre.ring.get(i)).collect();
        let mut order = Vec::new();
        if g1_finite(s) {
            if ring.len() == R {
                order.push(ring.pop_front().unwrap());
            }
            ring.push_back(ImuEntry { t_us: now, gyro: r.gyro_rads, accel: r.accel_mps2 });
        }
        while let Some(e) = ring.front().copied() {
            if e.t_us.saturating_add(pre.delay_us()) > now {
                break;
            }
            ring.pop_front();
            order.push(e);
        }
        let (mut nom, mut h, mut snap) = (pre.nom, pre.horizon_us, None);
        for e in &order {
            let dt_us = match h {
                Some(hh) => e.t_us.saturating_sub(hh).min(DT_MAX_US),
                None => 0,
            };
            h = Some(e.t_us);
            if pre.tilt_aligned {
                n0::nominal_step(&mut nom, &e.gyro, &e.accel, dt_us as f32 * 1e-6);
                if Some(e.t_us) == req {
                    snap = Some((e.t_us, nom.q_quat, nom.v_mps, nom.p_m));
                }
            }
        }
        ((nom.q_quat, nom.v_mps, nom.p_m), snap, order.len())
    }

    fn g1_snap_bits(s: Option<(u64, [f32; 4], [f32; 3], [f32; 3])>) -> Option<(u64, Vec<u32>)> {
        s.map(|(t, q, v, p)| (t, q.iter().chain(&v).chain(&p).map(|x| x.to_bits()).collect()))
    }

    fn g1_check_snap(f: &Eskf, pre: &Eskf, s: &Sensors, req: Option<u64>, k: usize) -> bool {
        let (_, expected, integrated) = g1_after_integration(pre, s, req);
        let snap = f.snapshot().map(|s| (s.t_us, s.q_quat, s.v_mps, s.p_m));
        assert_eq!(g1_snap_bits(snap), g1_snap_bits(expected), "step {k}: request {req:?}, {integrated} integrated");
        if let Some((_, q, v, p)) = snap {
            if integrated == 1 && f.events().count() == 0 && f.last_reset().is_none() {
                assert_eq!(g1_snap_bits(Some((0, q, v, p))), g1_snap_bits(Some((0, f.nominal().q_quat, f.nominal().v_mps, f.nominal().p_m))), "step {k}");
            }
        }
        snap.is_some()
    }

    #[test]
    fn g1_d_the_snapshot_is_the_nominal_state_right_after_the_requested_sample_and_changes_no_output() {
        let t = Tuning::DEFAULT;
        let stream = g1_stream(&t, 60);
        let regular = |i: usize| i >= 1 && i + 1 < stream.len() && g1_finite(&stream[i]) && stream[i].imu1.t_us != stream[i - 1].imu1.t_us && stream[i].imu1.t_us != stream[i + 1].imu1.t_us;
        let (mut plain, mut sticky, mut front, mut never) = (Eskf::new(&t).unwrap(), Eskf::new(&t).unwrap(), Eskf::new(&t).unwrap(), Eskf::new(&t).unwrap());
        let mut req: Option<u64> = None;
        let (mut seen_sticky, mut seen_front, mut same_as_nominal) = (0, 0, 0);
        let nan_time = stream[20_000].imu1.t_us;
        assert!(!g1_finite(&stream[20_000]));
        for (k, s) in stream.iter().enumerate() {
            let armed = s.imu1.t_us >= 5_000_000;
            for f in [&mut plain, &mut sticky, &mut front, &mut never] {
                f.set_armed(armed);
            }
            let np = plain.update(s);
            if req.is_none() && k >= 10_000 && k % 503 == 0 && regular(k - 10) {
                req = Some(stream[k - 10].imu1.t_us);
                assert!(sticky.ring.len > 10);
            }
            let pre = sticky.clone();
            sticky.set_snap_request(req);
            let ns = sticky.update(s);
            if g1_check_snap(&sticky, &pre, s, req, k) {
                seen_sticky += 1;
                same_as_nominal += usize::from(sticky.events().count() == 0 && sticky.nominal().q_quat.map(f32::to_bits) == sticky.snapshot().unwrap().q_quat.map(f32::to_bits));
                req = None;
            }
            let req_f = front.ring.front().map(|e| e.t_us);
            let pre = front.clone();
            front.set_snap_request(req_f);
            let nf = front.update(s);
            seen_front += usize::from(g1_check_snap(&front, &pre, s, req_f, k));
            never.set_snap_request([Some(nan_time), Some(1), Some(u64::MAX)][k % 3]);
            let nn = never.update(s);
            assert!(never.snapshot().is_none(), "step {k}: a snapshot for a time never integrated");
            for (name, n, f) in [("sticky", ns, &sticky), ("front", nf, &front), ("never", nn, &never)] {
                assert_eq!(g1_nav_bits(&np), g1_nav_bits(&n), "{name} step {k}: NavState");
                assert_eq!(g1_bits(&plain), g1_bits(f), "{name} step {k}: state");
                assert_eq!(plain.stats(), f.stats(), "{name} step {k}: stats");
            }
            assert!(plain.snapshot().is_none());
        }
        println!("g1-d: sticky requests answered {seen_sticky} times ({same_as_nominal} equal to nominal() in the step), front-of-ring requests answered {seen_front} of {} steps", stream.len());
        assert!(seen_sticky >= 50 && same_as_nominal >= 1, "{seen_sticky} {same_as_nominal}");
        assert!(seen_front > 40_000);
    }

    fn g1_run_resets<const R: usize>(f: &mut EskfN<R>, stream: &[Sensors], armed: impl Fn(&Sensors) -> bool, mut each: impl FnMut(usize, &mut EskfN<R>)) -> ([Vec<usize>; 4], usize) {
        let (mut kinds, mut fusion_steps) = ([Vec::new(), Vec::new(), Vec::new(), Vec::new()], 0);
        for (k, s) in stream.iter().enumerate() {
            each(k, f);
            f.set_armed(armed(s));
            let pre = f.clone();
            let st0 = *f.stats();
            f.update(s);
            let st1 = *f.stats();
            let (before, _, _) = g1_after_integration(&pre, s, None);
            let after = f.nominal();
            let after = (after.q_quat, after.v_mps, after.p_m);
            let d = |a: u32, b: u32| a.wrapping_sub(b);
            let yaw = d(st1.yaw_aligns + st1.yaw_resets, st0.yaw_aligns + st0.yaw_resets);
            let (gps, height, reinit) = (d(st1.gps_resets, st0.gps_resets), d(st1.height_resets, st0.height_resets), d(st1.reinits, st0.reinits));
            let realign = pre.arm_edge && pre.arm_realign && pre.tilt_aligned && pre.aiding_set != Aiding::Full && pre.arm_f.is_some();
            assert!(yaw + gps + height <= 1, "step {k}: two resets in one step");
            let expect = (yaw + gps + height > 0 || realign) && reinit == 0;
            assert_eq!(f.last_reset().is_some(), expect, "step {k}: yaw {yaw} gps {gps} height {height} realign {realign} reinit {reinit}");
            let Some(r) = f.last_reset() else {
                let fused = d(st1.baro_fused + st1.gps_pos_fused + st1.gps_vel_fused + st1.mag_fused + st1.noaid, st0.baro_fused + st0.gps_pos_fused + st0.gps_vel_fused + st0.mag_fused + st0.noaid);
                fusion_steps += usize::from(fused > 0);
                continue;
            };
            let pred = normalized(qmul(&r.dq_quat, &before.0));
            for i in 0..4 {
                assert!(fabsf(pred[i] - after.0[i]) <= 2e-6, "step {k}: q {pred:?} against {:?}", after.0);
            }
            assert!(fabsf(r.dq_quat.iter().map(|x| x * x).sum::<f32>() - 1.0) <= 2e-6);
            for i in 0..3 {
                for (b, a, dx) in [(before.1[i], after.1[i], r.dv_mps[i]), (before.2[i], after.2[i], r.dp_m[i])] {
                    assert!(fabsf(a - (b + dx)) <= 8.0 * f32::EPSILON * fabsf(a).max(fabsf(b)).max(1.0), "step {k}: axis {i}: {b} + {dx} against {a}");
                }
            }
            let kind = if yaw > 0 {
                assert!(fabsf(r.dq_quat[1]) <= 1e-6 && fabsf(r.dq_quat[2]) <= 1e-6, "step {k}: yaw dq {:?}", r.dq_quat);
                assert!(r.dq_quat[3] != 0.0 && r.dv_mps == [0.0; 3] && r.dp_m == [0.0; 3], "step {k}: {r:?}");
                0
            } else if gps > 0 {
                assert!(fabsf(r.dq_quat[1]) + fabsf(r.dq_quat[2]) + fabsf(r.dq_quat[3]) <= 3e-6, "step {k}: GPS reset moved the attitude {:?}", r.dq_quat);
                assert!(r.dp_m[2] == 0.0 && r.dv_mps[2] == 0.0, "step {k}: {r:?}");
                1
            } else if height > 0 {
                assert!(fabsf(r.dq_quat[1]) + fabsf(r.dq_quat[2]) + fabsf(r.dq_quat[3]) <= 3e-6 && r.dp_m[0] == 0.0 && r.dp_m[1] == 0.0 && r.dv_mps[0] == 0.0 && r.dv_mps[1] == 0.0, "step {k}: {r:?}");
                assert!(r.dp_m[2] != 0.0, "step {k}: a height reset that moved nothing");
                if !pre.armed {
                    assert!(after.1[2] == 0.0, "step {k}: v_D {} after a disarmed height reset", after.1[2]);
                } else if pre.armed {
                    assert!(r.dv_mps[2] == 0.0, "step {k}: {r:?}");
                }
                2
            } else {
                assert!(r.dq_quat[0] < 0.9999 || r.dq_quat[0] > 1.0001 || fabsf(r.dq_quat[1]) + fabsf(r.dq_quat[2]) > 1e-4, "step {k}: the realignment moved no tilt {:?}", r.dq_quat);
                assert!(after.1[0] == 0.0 && after.1[1] == 0.0 && r.dv_mps[2] == 0.0 && r.dp_m == [0.0; 3], "step {k}: {r:?}");
                3
            };
            kinds[kind].push(k);
        }
        (kinds, fusion_steps)
    }

    fn g1_zero_delay_stream(t: &Tuning, secs: u64, baro_from_s: u64, baro_off_m: f64) -> Vec<Sensors> {
        let mut w = World::new(t);
        let mut out = Vec::new();
        while w.t_us() < secs * 1_000_000 {
            let mut s = w.step();
            if w.t_us() >= 1_000_000 && w.t_us() < 1_500_000 {
                s.imu1.reading.gyro_rads = [0.2, -0.1, 0.3];
            }
            if let Some(b) = s.baro.as_mut().filter(|_| w.t_us() >= baro_from_s * 1_000_000) {
                b.reading.pressure_pa = pressure_at(baro_off_m - w.p[2]);
            }
            out.push(s);
        }
        out
    }

    #[test]
    fn g1_e_resets_are_reported_exactly_and_ordinary_fusions_are_not() {
        let t = Tuning::DEFAULT;
        let mut w = World::new(&t);
        w.yaw = 0.4;
        w.v = [2.0, 0.5, 0.0];
        w.gps_vel = true;
        let sigma = (f64::from(w.std_mm) * 1e-3).max(f64::from(t.nav_gps_pos_sigma_min_m));
        let mut stream = Vec::new();
        while w.t_us() < 108_000_000 {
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
            stream.push(s);
        }
        let mut f = Eskf::new(&t).unwrap();
        let reinit_at = stream.iter().position(|s| s.imu1.t_us >= 100_000_000).unwrap();
        let (kinds, fused) = g1_run_resets(&mut f, &stream, |s| s.imu1.t_us >= 5_000_000 && !(61_000_000..70_000_000).contains(&s.imu1.t_us), |k, f| {
            if k == reinit_at {
                f.reinitialise();
            }
        });
        let st = f.stats();
        println!("g1-e Full: yaw resets at {:?}, GPS resets at {:?}, height resets at {:?}, realign at {:?}; {fused} non-reset steps with a fusion; {st:?}", kinds[0], kinds[1], kinds[2], kinds[3]);
        assert_eq!(st.yaw_aligns, 2, "the first alignment and the one after the re-initialisation");
        assert_eq!((kinds[0].len() as u32, kinds[1].len() as u32, kinds[2].len() as u32), (st.yaw_aligns + st.yaw_resets, st.gps_resets, st.height_resets));
        assert!(st.yaw_resets >= 1 && st.gps_resets >= 2 && st.height_resets >= 2 && kinds[3].is_empty());
        assert!(kinds[2].iter().any(|&k| k > reinit_at) && kinds[2].iter().any(|&k| k < reinit_at), "both height-reset branches");
        assert!(fused > 5_000, "{fused}");

        for aiding in [Aiding::ImuBaro, Aiding::Imu] {
            let stream = g1_zero_delay_stream(&t, 25, 12, 40.0);
            let mut f = EskfZ::with_aiding(&t, aiding).unwrap();
            let (kinds, fused) = g1_run_resets(&mut f, &stream, |s| s.imu1.t_us >= 4_000_000, |_, _| {});
            println!("g1-e {aiding:?}: realign at {:?}, height resets at {:?}; {fused} non-reset steps with a fusion", kinds[3], kinds[2]);
            assert!(kinds[0].is_empty() && kinds[1].is_empty());
            assert_eq!(kinds[3].len(), 1, "the arming-edge re-alignment, once");
            assert_eq!(stream[kinds[3][0]].imu1.t_us, 4_000_000, "at the first armed sample");
            assert_eq!(kinds[2].len() as u32, f.stats().height_resets);
            assert_eq!(kinds[2].is_empty(), aiding == Aiding::Imu);
            assert!(fused > 1_000);
        }
        let stream = g1_zero_delay_stream(&t, 25, 15, 40.0);
        let mut f = EskfZ::with_aiding(&t, Aiding::ImuBaro).unwrap();
        let poke = stream.iter().position(|s| s.imu1.t_us >= 14_900_000).unwrap();
        let (kinds, _) = g1_run_resets(&mut f, &stream, |_| false, |k, f| {
            if k == poke {
                f.nom.v_mps[2] = 1.5;
            }
        });
        println!("g1-e disarmed ImuBaro: height resets at {:?}", kinds[2]);
        assert!(kinds[2].len() == 1 && kinds[2][0] > poke);
        assert!(kinds[3].is_empty() && !kinds[2].is_empty());
    }

    fn vd_events(e: &Eskf) -> Vec<Nki> {
        e.events().filter(|n| n.src == code::GPS_VD).copied().collect()
    }

    fn vd_a(ts: f64) -> f64 {
        if (10.0..12.0).contains(&ts) || (30.0..32.0).contains(&ts) {
            -1.0
        } else if (20.0..24.0).contains(&ts) {
            1.0
        } else {
            0.0
        }
    }

    #[test]
    fn v1_one_veld_fusion_changes_only_d_vd_and_ba_z() {
        let t = Tuning::DEFAULT;
        let mut f = Eskf::with_gps_vd(&t).unwrap();
        assert!(f.gps_vd() && f.aiding() == Aiding::ImuBaro);
        let mut w = World::new(&t);
        for _ in 0..40_000_000 / PERIOD_US {
            let sec = w.t_us() as f64 * 1e-6;
            let s = moving_sample(&mut w, sec);
            f.set_armed(sec >= 10.0);
            f.update(&s);
        }
        let (d, vd, bz) = (POS + 2, VEL + 2, ACCEL_BIAS + 2);
        let outside = |i: usize| i != d && i != vd && i != bz;
        for j in (ATT..ATT + 3).chain(VEL..VEL + 2).chain(GYRO_BIAS..GYRO_BIAS + 3) {
            assert!(f.p[vd][j] != 0.0 && f.p[vd][j].is_finite(), "P[{vd}][{j}] = {}", f.p[vd][j]);
        }
        let r = t.nav_gps_vd_sigma_mps * t.nav_gps_vd_sigma_mps;
        let innov = 0.3f32;
        assert!(innov * innov <= t.nav_gate_sigma_ratio * t.nav_gate_sigma_ratio * (f.p[vd][vd] + r), "the innovation is outside the gate");
        let job = |e: &Eskf| (e.nom.v_mps[2] + innov, e.vd_s);
        let mut a = f.clone();
        a.events = [None; EVENTS];
        a.vd_job(job(&f));
        let ev = vd_events(&a);
        assert!(ev.len() == 1 && ev[0].ok == code::FUSED && fabsf(ev[0].inn_meas - innov) < 1e-5, "{ev:?}");
        assert_eq!(a.nom.q_quat.map(f32::to_bits), f.nom.q_quat.map(f32::to_bits), "attitude");
        assert_eq!(a.nom.bg_rads.map(f32::to_bits), f.nom.bg_rads.map(f32::to_bits), "gyro bias");
        assert_eq!([a.nom.v_mps[0].to_bits(), a.nom.v_mps[1].to_bits()], [f.nom.v_mps[0].to_bits(), f.nom.v_mps[1].to_bits()], "v_N, v_E");
        assert_eq!([a.nom.p_m[0].to_bits(), a.nom.p_m[1].to_bits()], [f.nom.p_m[0].to_bits(), f.nom.p_m[1].to_bits()], "p_N, p_E");
        assert_eq!([a.nom.ba_mps2[0].to_bits(), a.nom.ba_mps2[1].to_bits()], [f.nom.ba_mps2[0].to_bits(), f.nom.ba_mps2[1].to_bits()], "b_a,x, b_a,y");
        for i in (0..N).filter(|&i| outside(i)) {
            for j in (0..N).filter(|&j| outside(j)) {
                assert_eq!(a.p[i][j].to_bits(), f.p[i][j].to_bits(), "P[{i}][{j}]");
            }
        }
        let moved = [a.nom.p_m[2] != f.nom.p_m[2], a.nom.v_mps[2] != f.nom.v_mps[2], a.nom.ba_mps2[2] != f.nom.ba_mps2[2]];
        assert!(moved.iter().all(|m| *m), "D, v_D, b_a,z moved: {moved:?}");
        let sym = (0..N).all(|i| (0..N).all(|j| a.p[i][j].to_bits() == a.p[j][i].to_bits())) && (0..N).all(|i| a.p[i][i] >= 0.0);
        assert!(sym && a.finite());
        let mut c = f.clone();
        c.baro_full_gain = true;
        c.vd_job(job(&f));
        let dq = (0..4).fold(0.0f32, |m, i| m.max(fabsf(c.nom.q_quat[i] - f.nom.q_quat[i])));
        let tol_q = 100.0 * f32::EPSILON * f.nom.q_quat.iter().fold(0.0f32, |m, v| m.max(fabsf(*v)));
        let dbg = (0..3).fold(0.0f32, |m, i| m.max(fabsf(c.nom.bg_rads[i] - f.nom.bg_rads[i])));
        let tol_bg = 100.0 * f32::EPSILON * f.nom.bg_rads.iter().fold(0.0f32, |m, v| m.max(fabsf(*v)));
        println!(
            "v1: masked: D {:e} -> {:e}, vD {:e} -> {:e}, ba_z {:e} -> {:e}, the rest bit-identical; full gain (control): max |dq| {dq:e} (tolerance {tol_q:e}), max |dbg| {dbg:e} (tolerance {tol_bg:e})",
            f.nom.p_m[2], a.nom.p_m[2], f.nom.v_mps[2], a.nom.v_mps[2], f.nom.ba_mps2[2], a.nom.ba_mps2[2]
        );
        assert!(dq > tol_q && dbg > tol_bg, "the control did not move: {dq:e} vs {tol_q:e}, {dbg:e} vs {tol_bg:e}");
    }

    #[test]
    fn v2_the_option_off_ignores_gnss_bit_for_bit_and_the_option_on_does_not() {
        let t = Tuning::DEFAULT;
        assert!(!Eskf::with_aiding(&t, Aiding::ImuBaro).unwrap().gps_vd() && !Eskf::new(&t).unwrap().gps_vd());
        let run = |on: bool| {
            let mk = || if on { Eskf::with_gps_vd(&t).unwrap() } else { Eskf::with_aiding(&t, Aiding::ImuBaro).unwrap() };
            let (mut a, mut b) = (mk(), mk());
            let mut w = World::new(&t);
            w.gps_vel = true;
            w.v = [1.0, 0.5, 0.0];
            let mut differ = 0usize;
            for _ in 0..30_000_000 / PERIOD_US {
                w.a[2] = vd_a(w.t_us() as f64 * 1e-6);
                let s = w.step();
                let mut s0 = s;
                s0.gnss = None;
                let armed = w.t_us() >= 5_000_000;
                a.set_armed(armed);
                b.set_armed(armed);
                let (na, nb) = (a.update(&s), b.update(&s0));
                differ += usize::from(na != nb || core_bits_all(&a) != core_bits_all(&b));
            }
            (differ, *a.stats())
        };
        let (differ_off, st_off) = run(false);
        let (differ_on, st_on) = run(true);
        println!("v2: option off: steps differing with and without GNSS {differ_off}; option on (control): {differ_on}, VelD fused {} gated {}", st_on.gps_vd_fused, st_on.gps_vd_gated);
        assert_eq!(differ_off, 0);
        assert_eq!((st_off.gps_vd_fused, st_off.gps_vd_gated, st_off.gps_vd_screened, st_off.gps_vd_stale), (0, 0, 0, 0));
        assert!(differ_on > 1_000 && st_on.gps_vd_fused > 100, "the control: the option on must use the GNSS");
    }

    #[test]
    fn v3_no_accepted_veld_is_the_off_filter_bit_for_bit() {
        let t = Tuning::DEFAULT;
        let (mut on, mut off) = (Eskf::with_gps_vd(&t).unwrap(), Eskf::with_aiding(&t, Aiding::ImuBaro).unwrap());
        let mut w = World::new(&t);
        w.gps_vel = true;
        w.v = [1.0, 0.5, 0.0];
        w.fault = Fault::Freeze(30_000_000, 40_000_000);
        let (mut first_diff, mut stale_seen) = (None, 0u32);
        for _ in 0..80_000_000 / PERIOD_US {
            w.a[2] = vd_a((w.t_us() as f64 * 1e-6) % 40.0);
            let mut s = w.step();
            let ts = w.t_us() as f64 * 1e-6;
            if let Some(g) = s.gnss.as_mut() {
                let r = &mut g.reading;
                if (10.0..20.0).contains(&ts) {
                    r.fix_type = 2;
                } else if (20.0..30.0).contains(&ts) {
                    r.vel_ned_mm_s = None;
                } else if (50.0..60.0).contains(&ts) {
                    (r.lat_e7, r.lon_e7) = (None, None);
                } else if (60.0..70.0).contains(&ts) {
                    g.t_us -= 600_000;
                }
            }
            if (40.0..50.0).contains(&ts) && (ts < 41.0 || !w.t_us().is_multiple_of(1_000_000)) {
                s.gnss = None;
            }
            let armed = ts >= 10.0;
            on.set_armed(armed);
            off.set_armed(armed);
            let (a, b) = (on.update(&s), off.update(&s));
            let same = a == b && core_bits_all(&on) == core_bits_all(&off);
            if ts < 70.0 {
                assert!(same, "{ts} s: the option on moved without an accepted epoch, {:?}", on.stats());
                stale_seen = on.stats().gps_vd_stale;
            } else if !same && first_diff.is_none() {
                first_diff = Some(ts);
            }
        }
        let st = on.stats();
        println!("v3: no accepted VelD until 70 s: bit-identical; screened {}, stale {stale_seen}; clean from 70 s (control): first difference at {first_diff:?} s, fused {}", st.gps_vd_screened, st.gps_vd_fused);
        assert!(st.gps_vd_screened > 10 && stale_seen > 10, "{st:?}");
        assert!(first_diff.is_some_and(|x| x < 70.5) && st.gps_vd_fused > 10, "the control: clean epochs must change the filter");
    }

    #[test]
    fn v4_the_time_alignment_takes_out_the_gps_delay_and_without_it_the_innovation_follows_minus_t_times_a_d() {
        let t = Tuning::DEFAULT;
        let (amp, w0) = (2.0f64, 2.0 * core::f64::consts::PI * 0.3);
        let run = |aligned: bool| {
            let mut f = Eskf::with_gps_vd(&t).unwrap();
            f.vd_align_off = !aligned;
            let mut w = World::new(&t);
            w.gps_vel = true;
            w.v[2] = amp * w0;
            let (mut sxy, mut sxx, mut n) = (0.0f64, 0.0f64, 0u32);
            for _ in 0..60_000_000 / PERIOD_US {
                let ts = w.t_us() as f64 * 1e-6;
                w.a[2] = -amp * w0 * w0 * (w0 * (ts + 0.5 * PERIOD_US as f64 * 1e-6)).sin();
                let s = w.step();
                f.set_armed(w.t_us() >= 5_000_000);
                f.update(&s);
                for e in vd_events(&f).iter().filter(|e| e.ok == code::FUSED) {
                    if w.t_us() >= 15_000_000 {
                        let a = w.a[2];
                        sxy += a * f64::from(e.inn_meas);
                        sxx += a * a;
                        n += 1;
                    }
                }
            }
            (sxy / sxx, n, *f.stats())
        };
        let tt = t.nav_gps_delay_us as f64 * 1e-6;
        let (slope, n, st) = run(true);
        let (slope_c, n_c, st_c) = run(false);
        println!("v4: slope of the VelD innovation on a_D: aligned {slope:.5} s ({n} epochs, gated {}), control without alignment {slope_c:.5} s ({n_c} epochs, gated {}); -T = {:.3} s", st.gps_vd_gated, st_c.gps_vd_gated, -tt);
        assert!(n > 200 && n_c > 200);
        assert!(slope.abs() <= t.nav_predict_us as f64 * 1e-6, "{slope}");
        assert!(slope_c < -0.5 * tt && slope_c > -1.2 * tt, "{slope_c}");
    }

    #[test]
    fn v5_the_vertical_flags_stay_the_barometers_while_veld_fuses() {
        let t = Tuning::DEFAULT;
        let run = |on: bool| {
            let mut f = if on { Eskf::with_gps_vd(&t).unwrap() } else { Eskf::with_aiding(&t, Aiding::ImuBaro).unwrap() };
            let mut w = World::new(&t);
            w.gps_vel = true;
            w.v = [1.0, 0.5, 0.0];
            let (mut last_aid, mut drop, mut bad, mut fused_dropped) = (None, None, 0usize, 0u32);
            let mut vert = Vec::new();
            for _ in 0..50_000_000 / PERIOD_US {
                w.a[2] = vd_a(w.t_us() as f64 * 1e-6);
                let mut s = w.step();
                let ts = w.t_us() as f64 * 1e-6;
                let cut = (15.0..35.0).contains(&ts);
                if cut {
                    s.baro = None;
                }
                f.set_armed(ts >= 5.0);
                let (aid, fused) = (f.last_baro_aid_us, f.stats().gps_vd_fused);
                let nav = f.update(&s);
                let baro_aid = f.events().any(|e| (e.src == code::BARO || e.src == code::HEIGHT_RESET) && e.ok == code::FUSED);
                bad += usize::from(f.last_baro_aid_us != aid && !baro_aid);
                if cut && drop.is_none() {
                    last_aid = f.last_baro_aid_us;
                    if !nav.valid.velocity_d {
                        drop = Some(nav.t_us);
                    }
                } else if cut {
                    bad += usize::from(nav.valid.velocity_d || nav.valid.position_d);
                    fused_dropped += f.stats().gps_vd_fused - fused;
                }
                vert.push((nav.position_m[2], nav.velocity_mps[2]));
            }
            (last_aid.unwrap(), drop.expect("the flags never dropped"), bad, fused_dropped, vert)
        };
        let (last, drop, bad, fused, vert) = run(true);
        let (last_off, drop_off, bad_off, _, vert_off) = run(false);
        let differ = vert.iter().zip(&vert_off).filter(|(a, b)| a != b).count();
        println!("v5: option on: last barometer aid {last} us, flags dropped at {drop} us ({} us after the timeout), then false while VelD fused {fused} times; off: {last_off} / {drop_off}; aid moves without a barometer job {bad} / {bad_off}; D or vD differ in {differ} steps (control)", drop - (last + t.nav_aid_timeout_us));
        assert_eq!((bad, bad_off), (0, 0));
        assert!(drop - (last + t.nav_aid_timeout_us) < PERIOD_US && drop.abs_diff(drop_off) <= PERIOD_US, "{drop} {last} {drop_off}");
        assert!(fused > 50 && differ > 1_000, "the control: VelD must be fused after the drop and change the vertical state");
    }

    #[test]
    fn v6_gated_veld_is_counted_only_and_veld_never_resets_or_moves_a_flag() {
        let t = Tuning::DEFAULT;
        let mut f = Eskf::with_gps_vd(&t).unwrap();
        let mut w = World::new(&t);
        w.gps_vel = true;
        run(&mut f, &mut w, 20.0, |s| s >= 5.0, |_, _, _| {});
        let r = t.nav_gps_vd_sigma_mps * t.nav_gps_vd_sigma_mps;
        let s = f.p[VEL + 2][VEL + 2] + r;
        let edge = t.nav_gate_sigma_ratio * sqrtf(s);
        let (before, gated) = (bits(&f), f.stats().gps_vd_gated);
        for sign in [1.0f32, -1.0] {
            let mut a = f.clone();
            a.events = [None; EVENTS];
            a.vd_job((a.nom.v_mps[2] + sign * 1.001 * edge, a.vd_s));
            assert_eq!(bits(&a), before);
            assert_eq!((a.stats().gps_vd_gated, vd_events(&a)[0].ok), (gated + 1, code::GATED));
        }
        let mut a = f.clone();
        a.vd_job((a.nom.v_mps[2] + 0.999 * edge, a.vd_s));
        assert!(bits(&a) != before && a.stats().gps_vd_fused == f.stats().gps_vd_fused + 1, "just inside the gate was rejected");
        let run = |bias: f64| {
            let (mut on, mut off) = (Eskf::with_gps_vd(&t).unwrap(), Eskf::with_aiding(&t, Aiding::ImuBaro).unwrap());
            let mut w = World::new(&t);
            w.gps_vel = true;
            w.v = [1.0, 0.5, 0.0];
            let (mut worst, mut bad) = (0.0f32, 0usize);
            for _ in 0..40_000_000 / PERIOD_US {
                w.a[2] = vd_a(w.t_us() as f64 * 1e-6);
                let mut s = w.step();
                let ts = w.t_us() as f64 * 1e-6;
                if let Some(g) = s.gnss.as_mut() {
                    if (10.0..30.0).contains(&ts) {
                        g.reading.vel_ned_mm_s = g.reading.vel_ned_mm_s.map(|v| [v[0], v[1], v[2] + (bias * 1e3) as i32]);
                    } else {
                        g.reading.vel_ned_mm_s = None;
                    }
                }
                on.set_armed(ts >= 5.0);
                off.set_armed(ts >= 5.0);
                let (aid, reinit, resets) = (on.last_baro_aid_us, on.baro_reinit, on.stats().height_resets);
                let (a, b) = (on.update(&s), off.update(&s));
                worst = worst.max(fabsf(a.position_m[2] - b.position_m[2])).max(fabsf(a.velocity_mps[2] - b.velocity_mps[2]));
                bad += usize::from((a.valid.velocity_d, a.valid.position_d) != (b.valid.velocity_d, b.valid.position_d));
                if vd_events(&on).iter().any(|e| e.ok != code::SCREENED) {
                    bad += usize::from(on.last_reset().is_some() || on.last_baro_aid_us != aid || on.baro_reinit != reinit || on.stats().height_resets != resets);
                }
            }
            (worst, bad, *on.stats(), on.stats().height_resets == off.stats().height_resets)
        };
        let (worst, bad, st, resets_eq) = run(5.0);
        let (worst_c, bad_c, st_c, resets_eq_c) = run(0.3);
        println!("v6: (a) gate edge {edge:e} m/s: beyond it bit-identical; (b) VelD 5 m/s off: gated {} fused {}, largest |dD|, |dvD| from the off filter {worst:e} (the barometer job one step later); 0.3 m/s off (control): fused {} gated {}, largest {worst_c:e}; steps with a flag difference or a VelD step with a reset/aid {bad} / {bad_c}", st.gps_vd_gated, st.gps_vd_fused, st_c.gps_vd_fused, st_c.gps_vd_gated);
        assert!(st.gps_vd_gated > 90 && st.gps_vd_fused == 0, "{st:?}");
        assert!(resets_eq && resets_eq_c && bad == 0 && bad_c == 0);
        assert!(worst < 0.01 * worst_c, "a gated VelD moved the vertical state by {worst}");
        assert!(st_c.gps_vd_fused > 90 && worst_c > 0.1, "the control: an accepted VelD must change the filter: {worst_c}");
    }

    #[test]
    fn v7_one_heavy_job_per_step_in_the_order_propagation_gnss_barometer() {
        let t = Tuning::DEFAULT;
        let mut f = Eskf::with_gps_vd(&t).unwrap();
        let mut w = World::new(&t);
        w.gps_vel = true;
        w.v = [1.0, 0.5, 0.0];
        run(&mut f, &mut w, 10.0, |s| s >= 5.0, |_, _, _| {});
        assert!(f.stats().gps_vd_fused > 0 && f.stats().baro_fused > 0, "{:?}", f.stats());
        let (mut exercised, mut wrong) = (0usize, 0usize);
        let base = w.last_fix.unwrap();
        for i in 0..4_000_000 / PERIOD_US {
            let mut s = w.step();
            let k = w.k;
            let (p, v, _) = w.at(w.t_us() - t.nav_gps_delay_us);
            s.baro = Some(BaroSample { reading: BaroReading { pressure_pa: pressure_at(-p[2]), temperature_c: 15.0 }, t_us: w.t_us(), seq: k as u32 });
            s.gnss = (i % 3 != 2).then(|| {
                let mut r = base;
                r.lat_e7 = base.lat_e7.map(|x| x + i as i32);
                r.vel_ned_mm_s = Some(v.map(|x| (x * 1e3) as i32));
                GnssSample { reading: r, t_us: w.t_us(), seq: k as u32 }
            });
            let (pred, vd, baro) = (f.predict_due, f.vd_job.is_some(), f.baro_job.is_some());
            let before = *f.stats();
            f.set_armed(true);
            f.update(&s);
            let st = f.stats();
            let ran_pred = st.predicts > before.predicts;
            let ran_vd = st.gps_vd_fused + st.gps_vd_gated > before.gps_vd_fused + before.gps_vd_gated;
            let ran_baro = st.baro_fused + st.baro_gated + st.noaid + st.height_resets > before.baro_fused + before.baro_gated + before.noaid + before.height_resets;
            exercised += usize::from(vd && baro);
            wrong += usize::from((pred && !ran_pred) || (vd && ran_baro && !ran_vd));
        }
        let st = f.stats();
        println!("v7: burst: steps with VelD and barometer both queued {exercised}, out of order {wrong}; max jobs per step {}, replaced {}", st.max_jobs_per_step, st.replaced);
        assert_eq!(st.max_jobs_per_step, 1, "I2: more than one heavy job in a step");
        assert!(exercised > 100, "{exercised}");
        assert_eq!(wrong, 0);
    }

    #[test]
    fn v9_veld_acceptance_mirrors_full_on_every_epoch() {
        let t = Tuning::DEFAULT;
        let (mut full, mut on) = (Eskf::new(&t).unwrap(), Eskf::with_gps_vd(&t).unwrap());
        let mut w = World::new(&t);
        w.gps_vel = true;
        w.v = [1.0, 0.5, 0.0];
        let seg = |ts: f64| (ts / 5.0) as usize;
        let mut tally = [[0u32; 2]; 14];
        let mut mismatch = [0u32; 14];
        w.fault = Fault::Freeze(40_000_000, 45_000_000);
        for _ in 0..70_000_000 / PERIOD_US - 1 {
            let mut s = w.step();
            let ts = w.t_us() as f64 * 1e-6;
            let k = seg(ts);
            if let Some(g) = s.gnss.as_mut() {
                let r = &mut g.reading;
                match k {
                    2 => r.fix_type = 2,
                    4 => (r.lat_e7, r.lon_e7) = (None, None),
                    10 => r.lat_std_mm = None,
                    12 => r.vel_ned_mm_s = None,
                    _ => {}
                }
            }
            if k == 6 && (ts < 31.0 || !w.t_us().is_multiple_of(1_000_000)) {
                s.gnss = None;
            }
            let armed = ts >= 5.0;
            full.set_armed(armed);
            on.set_armed(armed);
            let (fb, ob) = (*full.stats(), *on.stats());
            full.update(&s);
            on.update(&s);
            if s.gnss.is_none() {
                continue;
            }
            let fs = full.stats();
            let full_acc = fs.gps_epochs > fb.gps_epochs
                && (fs.gps_unaccepted, fs.gps_prealign, fs.gps_disarmed, fs.gps_e1s) == (fb.gps_unaccepted, fb.gps_prealign, fb.gps_disarmed, fb.gps_e1s);
            let os = on.stats();
            let vd_acc = on.vd_job.is_some() || os.gps_vd_fused + os.gps_vd_gated > ob.gps_vd_fused + ob.gps_vd_gated;
            tally[k][usize::from(vd_acc)] += 1;
            mismatch[k] += u32::from(vd_acc != full_acc);
        }
        println!("v9: per segment [VelD refused, accepted] {tally:?}; epochs where VelD and Full disagree {mismatch:?}");
        for k in [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 11, 13] {
            assert_eq!(mismatch[k], 0, "segment {k}");
        }
        for k in [0, 2, 4, 6, 8] {
            assert!(tally[k][1] == 0 && tally[k][0] >= 4, "segment {k}: {:?}", tally[k]);
        }
        for k in [1, 3, 5, 7, 9, 11, 13] {
            assert!(tally[k][1] >= 23, "segment {k}: {:?}", tally[k]);
        }
        assert!(tally[10][1] >= 23 && mismatch[10] == tally[10][1], "{:?} {}", tally[10], mismatch[10]);
        assert!(tally[12][0] == 25 && mismatch[12] >= 23, "{:?} {}", tally[12], mismatch[12]);
    }

    fn vd_warm(t: &Tuning, secs: u64, keep: bool) -> (Eskf, World) {
        let mut f = Eskf::with_gps_vd(t).unwrap();
        f.vd_keep_on_reinit = keep;
        let mut w = World::new(t);
        w.gps_vel = true;
        w.v = [1.0, 0.5, 0.0];
        while w.t_us() < secs * 1_000_000 {
            let s = w.step();
            f.set_armed(w.t_us() >= 5_000_000);
            f.update(&s);
        }
        (f, w)
    }

    #[test]
    fn vr1_a_reinitialisation_empties_the_s_ring_so_an_epoch_measured_before_it_is_stale() {
        let t = Tuning::DEFAULT;
        let epoch_us = 20_000_000;
        let run = |keep: bool| {
            let (mut f, mut w) = vd_warm(&t, 0, keep);
            let mut out = None;
            while w.t_us() < epoch_us + 100_000 {
                let s = w.step();
                if w.t_us() == epoch_us - 40_000 {
                    poison(&mut f);
                }
                f.set_armed(w.t_us() >= 5_000_000);
                let before = *f.stats();
                f.update(&s);
                if w.t_us() == epoch_us - 40_000 {
                    assert_eq!(f.stats().reinits, before.reinits + 1);
                    if !keep {
                        assert_eq!((f.vd_s.to_bits(), f.vd_ring.len), (0, 0));
                    }
                }
                if w.t_us() == epoch_us {
                    assert!(s.gnss.is_some() && f.tilt_aligned());
                    let st = f.stats();
                    let paired = st.gps_vd_fused + st.gps_vd_gated - before.gps_vd_fused - before.gps_vd_gated + u32::from(f.vd_job.is_some());
                    out = Some((st.gps_vd_stale - before.gps_vd_stale, paired, (0..f.vd_ring.len).all(|i| f.vd_ring.get(i).0 > epoch_us - 40_000)));
                }
            }
            out.unwrap()
        };
        let (stale, paired, post) = run(false);
        let (stale_c, paired_c, post_c) = run(true);
        println!("vr1: epoch measured before the re-initialisation: stale {stale}, paired {paired}, ring entries all after it {post}; control (ring and S kept): stale {stale_c}, paired {paired_c}, {post_c}");
        assert_eq!((stale, paired, post), (1, 0, true));
        assert_eq!((stale_c, paired_c, post_c), (0, 1, false), "the control must pair the epoch with an S from before the re-initialisation");
    }

    #[test]
    fn vr2_a_non_finite_veld_or_s_never_reaches_the_state() {
        let t = Tuning::DEFAULT;
        let (f, _) = vd_warm(&t, 20, false);
        assert!(f.stats().gps_vd_fused > 0);
        let before = bits(&f);
        for (vd_s, z) in [(f32::NAN, 0.0f32), (f.vd_s, f32::NAN)] {
            let mut a = f.clone();
            a.vd_s = vd_s;
            a.events = [None; EVENTS];
            a.vd_job((z, f.vd_s));
            assert_eq!(bits(&a), before);
            assert_eq!((a.stats().gps_vd_screened, a.stats().gps_vd_fused, a.stats().gps_vd_gated), (f.stats().gps_vd_screened + 1, f.stats().gps_vd_fused, f.stats().gps_vd_gated));
            assert!(vd_events(&a).is_empty());
            let mut c = f.clone();
            c.vd_s = vd_s;
            c.vd_no_finite_check = true;
            c.vd_job((z, f.vd_s));
            assert!(!c.finite(), "the control must inject the non-finite value");
        }
        let run = |old: bool| {
            let (mut f, mut w) = vd_warm(&t, 20, old);
            f.vd_no_finite_check = old;
            f.nom.v_mps[2] = f32::NAN;
            let fused = f.stats().gps_vd_fused;
            while w.t_us() < 40_000_000 {
                let s = w.step();
                f.set_armed(true);
                f.update(&s);
            }
            (f.stats().reinits, f.stats().gps_vd_fused - fused, f.vd_s.is_finite())
        };
        let (reinits, fused, finite) = run(false);
        let (reinits_c, fused_c, finite_c) = run(true);
        println!("vr2: NaN v_D at 20 s: re-initialisations {reinits}, VelD fused after {fused}, S finite {finite}; control (the code before the fix): re-initialisations {reinits_c}, fused {fused_c}, S finite {finite_c}");
        assert_eq!((reinits, finite), (1, true));
        assert!(fused > 50, "{fused}");
        assert!(reinits_c > 50 && !finite_c, "the control must loop: {reinits_c}");
    }

    struct GapRun {
        reinits: Vec<u64>,
        height_resets: u32,
        diag_at_alignment: Option<Vec<f32>>,
        valid_d_after_next_baro: bool,
        bits: Vec<u32>,
        datum: Option<f32>,
    }

    fn gap_run(mut f: Eskf, baro_from_us: u64, gap: Option<(u64, u64)>, arm_at_us: Option<u64>, secs: u64) -> GapRun {
        let t = Tuning::DEFAULT;
        let mut w = World::new(&t);
        let mut out = GapRun { reinits: Vec::new(), height_resets: 0, diag_at_alignment: None, valid_d_after_next_baro: false, bits: Vec::new(), datum: None };
        let mut reinit_at: Option<u64> = None;
        let mut next_baro_seen = false;
        while w.t_us() < secs * 1_000_000 {
            let mut s = w.step();
            s.mag = None;
            s.gnss = None;
            let t_us = w.t_us();
            if t_us < baro_from_us || gap.is_some_and(|(a, b)| t_us >= a && t_us < b) {
                s.baro = None;
            }
            f.set_armed(arm_at_us.is_some_and(|a| t_us >= a));
            let before = (f.stats().reinits, f.tilt_aligned);
            let had_baro = s.baro.is_some();
            let nav = f.update(&s);
            if f.stats().reinits != before.0 {
                out.reinits.push(t_us);
                reinit_at = Some(t_us);
                next_baro_seen = false;
            }
            if reinit_at.is_some() && !before.1 && f.tilt_aligned && out.diag_at_alignment.is_none() {
                out.diag_at_alignment = Some((0..N).map(|i| f.p[i][i]).collect());
            }
            if let Some(r) = reinit_at {
                if had_baro && t_us > r {
                    next_baro_seen = true;
                }
                if next_baro_seen && f.tilt_aligned {
                    out.valid_d_after_next_baro = nav.valid.velocity_d && nav.valid.position_d;
                }
            }
        }
        out.height_resets = f.stats().height_resets;
        out.bits = bits(&f);
        out.datum = f.datum_m;
        out
    }

    fn alignment_diagonal(t: &Tuning) -> Vec<f32> {
        let s = [
            t.nav_p0_tilt_rad,
            t.nav_p0_tilt_rad,
            t.nav_p0_tilt_rad,
            t.nav_p0_vel_mps,
            t.nav_p0_vel_mps,
            t.nav_p0_vel_mps,
            t.nav_noaid_sigma_dis_m,
            t.nav_noaid_sigma_dis_m,
            t.nav_baro_sigma_m,
            t.nav_p0_bg_rads,
            t.nav_p0_bg_rads,
            t.nav_p0_bg_rads,
            t.nav_p0_ba_mps2,
            t.nav_p0_ba_mps2,
            t.nav_p0_ba_mps2,
        ];
        s.iter().map(|x| x * x).collect()
    }

    fn off(mut f: Eskf) -> Eskf {
        f.baro_gap_reinit_off = true;
        f
    }

    fn assert_one_reinit_at_the_first_baro_after_a_disarmed_imu_only_start(f: Eskf) {
        let t = Tuning::DEFAULT;
        let r = gap_run(f, 30_000_000, None, None, 32);
        assert_eq!(r.reinits.len(), 1, "{:?}", r.reinits);
        assert!(r.reinits[0] >= 30_000_000 && r.reinits[0] <= 30_000_000 + 16 * PERIOD_US, "{:?}", r.reinits);
        assert_eq!(r.diag_at_alignment.as_deref(), Some(alignment_diagonal(&t).as_slice()));
        assert!(r.datum.is_some());
        assert!(r.valid_d_after_next_baro);
    }

    #[test]
    fn with_gps_vd_disarmed_without_a_barometer_for_30_s_reinitialises_exactly_once_at_the_first_barometer_sample() {
        assert_one_reinit_at_the_first_baro_after_a_disarmed_imu_only_start(Eskf::with_gps_vd(&Tuning::DEFAULT).unwrap());
    }

    #[test]
    fn with_aiding_imu_baro_disarmed_without_a_barometer_for_30_s_reinitialises_exactly_once_at_the_first_barometer_sample() {
        assert_one_reinit_at_the_first_baro_after_a_disarmed_imu_only_start(Eskf::with_aiding(&Tuning::DEFAULT, Aiding::ImuBaro).unwrap());
    }

    #[test]
    fn the_barometer_gap_reinitialisation_keeps_the_datum_of_the_first_barometer_sample_after_a_gap_following_a_datum() {
        let t = Tuning::DEFAULT;
        let r = gap_run(Eskf::with_gps_vd(&t).unwrap(), 0, Some((10_000_000, 20_000_000)), None, 22);
        let c = gap_run(off(Eskf::with_gps_vd(&t).unwrap()), 0, Some((10_000_000, 20_000_000)), None, 22);
        assert_eq!(r.reinits.len(), 1);
        assert!(c.reinits.is_empty());
        assert!(r.datum.is_some() && r.datum == c.datum);
        assert!(r.valid_d_after_next_baro);
    }

    #[test]
    fn an_armed_filter_does_not_reinitialise_when_the_barometer_arrives_after_30_s() {
        for f in [Eskf::with_gps_vd(&Tuning::DEFAULT).unwrap(), Eskf::with_aiding(&Tuning::DEFAULT, Aiding::ImuBaro).unwrap()] {
            let r = gap_run(f, 30_000_000, None, Some(10_000_000), 32);
            assert!(r.reinits.is_empty(), "{:?}", r.reinits);
        }
    }

    #[test]
    fn imu_only_filters_are_bit_identical_with_and_without_the_barometer_gap_reinitialisation() {
        let t = Tuning::DEFAULT;
        let a = gap_run(Eskf::with_aiding(&t, Aiding::Imu).unwrap(), 30_000_000, None, None, 32);
        let b = gap_run(off(Eskf::with_aiding(&t, Aiding::Imu).unwrap()), 30_000_000, None, None, 32);
        assert!(a.reinits.is_empty());
        assert_eq!(a.bits, b.bits);
        assert_eq!(a.height_resets, b.height_resets);
        assert_eq!(a.datum, b.datum);
    }

    #[test]
    fn a_full_filter_disarmed_without_a_barometer_for_30_s_reinitialises_exactly_once_at_the_first_barometer_sample() {
        assert_one_reinit_at_the_first_baro_after_a_disarmed_imu_only_start(Eskf::new(&Tuning::DEFAULT).unwrap());
    }

    fn feed_all(mut f: Eskf, secs: u64, arm_at_us: u64, baro_from_us: u64) -> (Eskf, Vec<(u64, u32, Valid)>) {
        let t = Tuning::DEFAULT;
        let mut w = World::new(&t);
        let mut steps = Vec::new();
        while w.t_us() < secs * 1_000_000 {
            let mut s = w.step();
            let t_us = w.t_us();
            if t_us < baro_from_us {
                s.baro = None;
            }
            f.set_armed(t_us >= arm_at_us);
            let nav = f.update(&s);
            steps.push((t_us, f.stats().reinits, nav.valid));
        }
        (f, steps)
    }

    fn first_all_valid_after(steps: &[(u64, u32, Valid)], us: u64) -> Option<u64> {
        steps.iter().find(|x| x.0 >= us && x.2.tilt && x.2.heading && x.2.velocity_ne && x.2.position_ne).map(|x| x.0)
    }

    #[test]
    fn a_full_filter_with_gnss_and_mag_running_and_no_barometer_for_30_s_reinitialises_once_and_is_valid_again_after_arming_as_from_a_fresh_boot() {
        let t = Tuning::DEFAULT;
        let (f, steps) = feed_all(Eskf::new(&t).unwrap(), 70, 30_000_000 + PERIOD_US, 30_000_000);
        let reinits: Vec<u64> = steps.windows(2).filter(|p| p[1].1 != p[0].1).map(|p| p[1].0).collect();
        assert_eq!(reinits.len(), 1, "{reinits:?}");
        assert!(reinits[0] >= 30_000_000 && reinits[0] <= 30_000_000 + 16 * PERIOD_US);
        assert!(f.origin.is_some() && f.datum_m.is_some());
        let (fresh, fresh_steps) = feed_all(Eskf::new(&t).unwrap(), 70, 16 * PERIOD_US + PERIOD_US, 0);
        assert_eq!(fresh.stats().reinits, 0);
        let after_gap = first_all_valid_after(&steps, 30_000_000).unwrap() - 30_000_000;
        let after_boot = first_all_valid_after(&fresh_steps, 0).unwrap();
        println!("full gap: all valid {after_gap} us after the reinitialisation, fresh boot {after_boot} us after boot");
        assert!(after_gap <= after_boot + GNSS_EVERY * PERIOD_US, "{after_gap} {after_boot}");
        assert!(steps.iter().rev().take(1000).all(|x| x.2.tilt && x.2.heading && x.2.velocity_ne && x.2.position_ne && x.2.velocity_d && x.2.position_d));
    }

    #[test]
    fn a_full_filter_with_gnss_and_mag_and_a_barometer_from_the_start_is_bit_identical_with_and_without_the_gap_reinitialisation() {
        let t = Tuning::DEFAULT;
        let (a, sa) = feed_all(Eskf::new(&t).unwrap(), 40, 10_000_000, 0);
        let (b, _) = feed_all(off(Eskf::new(&t).unwrap()), 40, 10_000_000, 0);
        assert_eq!(a.stats().reinits, 0);
        assert!(sa.iter().all(|x| x.1 == 0));
        assert_eq!(bits(&a), bits(&b));
        assert_eq!(a.stats(), b.stats());
    }

    #[test]
    fn the_steer_output_drops_tilt_on_the_step_the_full_core_reinitialises_and_follows_the_restarted_core_with_no_old_state() {
        use crate::eskf_out::EskfSteer;
        let t = Tuning::DEFAULT;
        let mut core = Eskf::new(&t).unwrap();
        let mut steer = EskfSteer::new(&mut core, &t).unwrap();
        let mut w = World::new(&t);
        let (mut at, mut back) = (None, None);
        while w.t_us() < 40_000_000 {
            let mut s = w.step();
            if w.t_us() < 30_000_000 {
                s.baro = None;
            }
            let before = steer.core().stats().reinits;
            steer.set_armed(false);
            let nav = steer.update(&s);
            if steer.core().stats().reinits != before {
                assert!(!nav.valid.tilt && !nav.valid.velocity_d && !nav.valid.position_d);
                at = Some(w.t_us());
            }
            if at.is_some() && back.is_none() && nav.valid.tilt {
                let q = steer.core().nominal().q_quat;
                let q = if q[0] < 0.0 { q.map(|x| -x) } else { q };
                assert_eq!(nav.attitude_quat, q);
                assert_eq!(nav.velocity_mps, steer.core().nominal().v_mps);
                back = Some(w.t_us());
            }
        }
        assert!(at.is_some() && back.is_some_and(|b| b > at.unwrap()));
        assert_eq!(steer.core().stats().reinits, 1);
    }

    #[test]
    fn a_disarmed_barometer_gap_of_4_9_s_is_bit_identical_to_no_reinitialisation_and_one_of_5_1_s_reinitialises_once() {
        let t = Tuning::DEFAULT;
        for make in [|t: &Tuning| Eskf::with_gps_vd(t).unwrap(), |t: &Tuning| Eskf::with_aiding(t, Aiding::ImuBaro).unwrap()] {
            let short = (10_000_000, 10_000_000 + 4_900_000);
            let a = gap_run(make(&t), 0, Some(short), None, 20);
            let b = gap_run(off(make(&t)), 0, Some(short), None, 20);
            assert!(a.reinits.is_empty(), "{:?}", a.reinits);
            assert_eq!(a.bits, b.bits);
            let long = (10_000_000, 10_000_000 + 5_100_000);
            let c = gap_run(make(&t), 0, Some(long), None, 20);
            assert_eq!(c.reinits.len(), 1, "{:?}", c.reinits);
            assert!(c.reinits[0] >= long.1 && c.reinits[0] <= long.1 + 16 * PERIOD_US, "{:?}", c.reinits);
        }
    }

    #[test]
    fn a_disarmed_barometer_gap_of_5_1_s_without_the_change_does_not_reinitialise() {
        let t = Tuning::DEFAULT;
        let c = gap_run(off(Eskf::with_gps_vd(&t).unwrap()), 0, Some((10_000_000, 15_100_000)), None, 20);
        assert!(c.reinits.is_empty());
    }

    struct FeedStep {
        t_us: u64,
        reinits: u32,
        height_resets: u32,
        valid_d: bool,
    }

    fn feed(mut f: Eskf, secs: u64, arm_at_us: Option<u64>, tweak: impl Fn(u64, &mut Sensors)) -> (Eskf, Vec<FeedStep>) {
        let t = Tuning::DEFAULT;
        let mut w = World::new(&t);
        let mut steps = Vec::new();
        while w.t_us() < secs * 1_000_000 {
            let mut s = w.step();
            s.mag = None;
            s.gnss = None;
            let t_us = w.t_us();
            tweak(t_us, &mut s);
            f.set_armed(arm_at_us.is_some_and(|a| t_us >= a));
            let nav = f.update(&s);
            steps.push(FeedStep { t_us, reinits: f.stats().reinits, height_resets: f.stats().height_resets, valid_d: nav.valid.velocity_d && nav.valid.position_d });
        }
        (f, steps)
    }

    fn reinit_times(steps: &[FeedStep]) -> Vec<u64> {
        steps.windows(2).filter(|p| p[1].reinits != p[0].reinits).map(|p| p[1].t_us).collect()
    }

    fn no_accel_before(us: u64) -> impl Fn(u64, &mut Sensors) {
        move |t_us, s| {
            if t_us < us {
                s.imu1.reading.accel_mps2 = [0.0; 3];
            }
        }
    }

    #[test]
    fn a_barometer_present_from_the_start_with_tilt_alignment_later_than_5_s_does_not_reinitialise_and_is_bit_identical() {
        let t = Tuning::DEFAULT;
        let (a, sa) = feed(Eskf::with_gps_vd(&t).unwrap(), 12, None, no_accel_before(8_000_000));
        let (b, _) = feed(off(Eskf::with_gps_vd(&t).unwrap()), 12, None, no_accel_before(8_000_000));
        assert!(reinit_times(&sa).is_empty(), "{:?}", reinit_times(&sa));
        assert!(a.tilt_aligned && sa.iter().all(|x| x.t_us >= 8_000_000 || x.reinits == 0));
        assert_eq!(bits(&a), bits(&b));
    }

    #[test]
    fn disarmed_barometer_samples_gated_for_10_s_do_not_reinitialise_and_give_the_height_reset_of_the_code_without_the_change() {
        let t = Tuning::DEFAULT;
        let high = |t_us: u64, s: &mut Sensors| {
            if let (Some(b), true) = (s.baro.as_mut(), t_us >= 10_000_000) {
                b.reading.pressure_pa = pressure_at(50.0);
            }
        };
        let (a, sa) = feed(Eskf::with_gps_vd(&t).unwrap(), 20, None, high);
        let (b, sb) = feed(off(Eskf::with_gps_vd(&t).unwrap()), 20, None, high);
        assert!(reinit_times(&sa).is_empty(), "{:?}", reinit_times(&sa));
        let at = |s: &[FeedStep], us: u64| s.iter().find(|x| x.t_us >= us).unwrap().height_resets;
        assert!(at(&sa, 20_000_000 - PERIOD_US) > at(&sa, 10_000_000), "{} {}", at(&sa, 20_000_000 - PERIOD_US), at(&sa, 10_000_000));
        assert!(a.stats().baro_gated > 0);
        assert_eq!(bits(&a), bits(&b));
        assert_eq!(sa.iter().map(|x| x.height_resets).collect::<Vec<_>>(), sb.iter().map(|x| x.height_resets).collect::<Vec<_>>());
    }

    #[test]
    fn a_first_barometer_sample_after_8_s_that_arrives_before_tilt_alignment_does_not_reinitialise() {
        let t = Tuning::DEFAULT;
        let late_baro = |t_us: u64, s: &mut Sensors| {
            no_accel_before(9_000_000)(t_us, s);
            if t_us < 8_000_000 {
                s.baro = None;
            }
        };
        let (a, sa) = feed(Eskf::with_gps_vd(&t).unwrap(), 12, None, late_baro);
        let (b, _) = feed(off(Eskf::with_gps_vd(&t).unwrap()), 12, None, late_baro);
        assert!(reinit_times(&sa).is_empty(), "{:?}", reinit_times(&sa));
        assert!(a.tilt_aligned);
        assert_eq!(bits(&a), bits(&b));
    }

    #[test]
    fn arming_one_step_after_the_reinitialisation_keeps_velocity_d_and_position_d_invalid_until_the_first_height_reset_with_no_second_reinitialisation() {
        let t = Tuning::DEFAULT;
        let from = |t_us: u64, s: &mut Sensors| {
            if t_us < 30_000_000 {
                s.baro = None;
            }
        };
        let (f, steps) = feed(Eskf::with_gps_vd(&t).unwrap(), 40, Some(30_000_000 + PERIOD_US), from);
        assert_eq!(reinit_times(&steps), std::vec![30_000_000]);
        assert_eq!(f.stats().reinits, 1);
        let base = steps.iter().find(|x| x.t_us == 30_000_000).unwrap().height_resets;
        let first_reset = steps.iter().find(|x| x.t_us > 30_000_000 && x.height_resets > base).map(|x| x.t_us);
        assert!(first_reset.is_some());
        assert!(steps.iter().filter(|x| x.t_us >= 30_000_000 && x.height_resets == base).all(|x| !x.valid_d));
    }

    #[test]
    fn the_steer_mix_never_flags_the_vertical_channel_valid_on_the_step_the_vertical_filter_reinitialises() {
        use crate::eskf_out::{EskfSteer, SteerMix};
        let t = Tuning::DEFAULT;
        let (mut core, mut vz) = (Eskf::new(&t).unwrap(), EskfZ::with_aiding(&t, Aiding::ImuBaro).unwrap());
        let mut mix = SteerMix::new(EskfSteer::new(&mut core, &t).unwrap(), &mut vz);
        let mut w = World::new(&t);
        let (mut jumps, mut valid_after) = (0, false);
        while w.t_us() < 40_000_000 {
            let mut s = w.step();
            s.mag = None;
            s.gnss = None;
            if w.t_us() < 30_000_000 {
                s.baro = None;
            }
            let before = mix.vert().stats().reinits;
            mix.set_armed(false);
            let nav = mix.update(&s);
            if mix.vert().stats().reinits != before {
                jumps += 1;
                assert!(!nav.valid.velocity_d && !nav.valid.position_d);
            }
            valid_after |= jumps > 0 && nav.valid.velocity_d && nav.valid.position_d;
        }
        assert_eq!(jumps, 1);
        assert!(valid_after);
    }
}
