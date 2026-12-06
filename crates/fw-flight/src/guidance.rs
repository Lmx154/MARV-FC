
use crate::eskf::ned_from_geo;
use crate::gnc::GeoPoint;
use crate::tuning::Tuning;
use fw_core::mission::{GDN_TARGETS, GdnTargets};
use libm::{hypotf, sqrtf};

const LEG_MIN_M: f32 = 1e-3;

pub const LEG_CLIMB_MS: f32 = 3.0;
pub const LEG_DESCENT_MS: f32 = 1.5;
pub const LEG_ACC_Z_MSS: f32 = 1.0;
const _: () = assert!(LEG_ACC_Z_MSS == crate::step::LAND_RATE_ACC_MSS);
pub const LAG_E_MAX_M: f32 = 2.0;
pub const ARRIVAL_MARGIN_M: f32 = LAG_E_MAX_M + 1.0;
pub const LEG_SPEED_MAX_MS: f32 = 6.8;
const LEG_SNAP_M: f32 = 1e-3;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Home {
    pub ne: [f32; 2],
    pub d: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LegPhase {
    Idle,
    Leg,
    Done,
    Climb,
    HomeLeg,
    Home,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LegEvent {
    None,
    Arrived(u8),
    Done,
    Home,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LegOut {
    pub position_ne: [f32; 2],
    pub velocity_ne: [f32; 2],
    pub accel_ne: [f32; 2],
    pub down_m: f32,
    pub velocity_d_ms: f32,
    pub accel_d_mss: f32,
    pub e_m: f32,
    pub active: u8,
    pub phase: LegPhase,
    pub event: LegEvent,
    pub held: bool,
}

#[derive(Clone, Copy, Debug)]
struct Line {
    start: [f32; 2],
    end: [f32; 2],
    len: f32,
    dir: [f32; 2],
}

impl Line {
    fn new(start: [f32; 2], end: [f32; 2]) -> Line {
        let d = [end[0] - start[0], end[1] - start[1]];
        let len = hypotf(d[0], d[1]);
        if len > LEG_MIN_M { Line { start, end, len, dir: [d[0] / len, d[1] / len] } } else { Line { start, end, len: 0.0, dir: [0.0; 2] } }
    }

    fn project(&self, p: [f32; 2]) -> f32 {
        let s = (p[0] - self.start[0]) * self.dir[0] + (p[1] - self.start[1]) * self.dir[1];
        s.max(0.0).min(self.len)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct LegGuidance {
    wp_ned_m: [[f32; 3]; GDN_TARGETS],
    count: usize,
    radius_m: f32,
    cruise_ms: f32,
    idx: usize,
    phase: LegPhase,
    line: Line,
    home_ne: [f32; 2],
    s_m: f32,
    v_ms: f32,
    down_m: f32,
    down_goal_m: f32,
    velocity_d_ms: f32,
    e_m: f32,
    #[cfg(test)]
    lag_unsigned: bool,
    #[cfg(test)]
    arrive_at_radius: bool,
}

impl Default for LegGuidance {
    fn default() -> Self {
        Self::new()
    }
}

impl LegGuidance {
    pub const fn new() -> Self {
        LegGuidance {
            wp_ned_m: [[0.0; 3]; GDN_TARGETS],
            count: 0,
            radius_m: 0.0,
            cruise_ms: 0.0,
            idx: 0,
            phase: LegPhase::Idle,
            line: Line { start: [0.0; 2], end: [0.0; 2], len: 0.0, dir: [0.0; 2] },
            home_ne: [0.0; 2],
            s_m: 0.0,
            v_ms: 0.0,
            down_m: 0.0,
            down_goal_m: 0.0,
            velocity_d_ms: 0.0,
            e_m: 0.0,
            #[cfg(test)]
            lag_unsigned: false,
            #[cfg(test)]
            arrive_at_radius: false,
        }
    }

    pub fn enter(&mut self, position_m: [f32; 3], home: Home, origin: &GeoPoint, mission: &GdnTargets, start: u8, speed_ms: f32) -> bool {
        let [pn, pe, pd] = position_m;
        let count = usize::from(mission.count).min(GDN_TARGETS);
        let start = usize::from(start);
        let finite = [pn, pe, pd, home.ne[0], home.ne[1], home.d].iter().all(|x| x.is_finite());
        if !finite || start >= count {
            self.phase = LegPhase::Idle;
            return false;
        }
        let mut d_prev = pd;
        for (dst, (&(lat_e7, lon_e7), &z)) in self.wp_ned_m.iter_mut().zip(mission.targets.iter().zip(mission.alts_m.iter())).take(count) {
            let [n, e, _] = ned_from_geo(origin, &GeoPoint { lat_e7, lon_e7, alt_mm: origin.alt_mm });
            let d = home.d - z;
            let d = if d.is_finite() { d } else { d_prev };
            d_prev = d;
            *dst = [n, e, d];
        }
        self.count = count;
        self.radius_m = Self::radius(mission.radius_m, speed_ms);
        self.cruise_ms = Self::cruise(speed_ms);
        self.home_ne = home.ne;
        self.idx = start;
        let [n, e, d] = self.waypoint(start);
        self.line = Line::new([pn, pe], [n, e]);
        self.begin(pd, d);
        self.phase = LegPhase::Leg;
        true
    }

    pub fn enter_return(&mut self, position_m: [f32; 3], home: Home, return_m: f32, radius_m: f32, speed_ms: f32) -> bool {
        let [pn, pe, pd] = position_m;
        let finite = [pn, pe, pd, home.ne[0], home.ne[1], home.d].iter().all(|x| x.is_finite());
        if !finite {
            self.phase = LegPhase::Idle;
            return false;
        }
        let d_r = home.d - return_m;
        let d_r = if d_r.is_finite() { d_r.min(pd) } else { pd };
        self.radius_m = Self::radius(radius_m, speed_ms);
        self.cruise_ms = Self::cruise(speed_ms);
        self.home_ne = home.ne;
        self.line = Line::new([pn, pe], [pn, pe]);
        self.begin(pd, d_r);
        self.phase = LegPhase::Climb;
        true
    }

    pub fn stop(&mut self) {
        self.phase = LegPhase::Idle;
    }

    pub fn phase(&self) -> LegPhase {
        self.phase
    }

    pub fn active(&self) -> u8 {
        u8::try_from(self.idx).unwrap_or(u8::MAX)
    }

    pub fn down_m(&self) -> f32 {
        self.down_m
    }

    pub fn lead_ok(&self, d_m: f32, lead_s: f32) -> bool {
        let rate = if self.down_goal_m > self.down_m { LEG_DESCENT_MS } else { LEG_CLIMB_MS };
        libm::fabsf(d_m - self.down_m) < rate * lead_s
    }

    #[allow(clippy::manual_clamp, reason = "not `clamp`: flight-core code, no panic path")]
    pub fn step(&mut self, dt_s: f32, position_m: [f32; 3], valid: bool, lead_ok: bool) -> LegOut {
        let dt = if dt_s.is_finite() && dt_s > 0.0 { dt_s } else { 0.0 };
        let [pn, pe, pd] = position_m;
        if !valid || ![pn, pe, pd].iter().all(|x| x.is_finite()) {
            return self.out([0.0; 2], [0.0; 2], 0.0, 0.0, true, self.level_event());
        }
        let veh = [pn, pe];
        let mut event = LegEvent::None;
        let stopped = self.s_m >= self.line.len;
        #[cfg(test)]
        let stopped = stopped || self.arrive_at_radius;
        match self.phase {
            LegPhase::Leg => {
                if Self::dist(veh, self.line.end) <= self.radius_m && self.down_m == self.down_goal_m && stopped {
                    if self.idx + 1 >= self.count {
                        self.phase = LegPhase::Done;
                        self.s_m = self.line.len;
                        self.v_ms = 0.0;
                    } else {
                        event = LegEvent::Arrived(self.active());
                        self.idx += 1;
                        let [n, e, d] = self.waypoint(self.idx);
                        self.line = Line::new(self.line.end, [n, e]);
                        self.s_m = self.line.project(veh);
                        self.v_ms = 0.0;
                        self.down_goal_m = d;
                    }
                }
            }
            LegPhase::Climb => {
                if self.down_m == self.down_goal_m {
                    self.phase = LegPhase::HomeLeg;
                    self.line = Line::new(self.line.end, self.home_ne);
                    self.s_m = 0.0;
                    self.v_ms = 0.0;
                }
            }
            LegPhase::HomeLeg => {
                if Self::dist(veh, self.line.end) <= self.radius_m && stopped {
                    self.phase = LegPhase::Home;
                    self.s_m = self.line.len;
                    self.v_ms = 0.0;
                }
            }
            LegPhase::Idle | LegPhase::Done | LegPhase::Home => {}
        }
        if !matches!(self.phase, LegPhase::Leg | LegPhase::Climb | LegPhase::HomeLeg) {
            return self.out([0.0; 2], [0.0; 2], 0.0, 0.0, false, self.level_event());
        }
        let c = self.carrot_ne();
        let ahead = (pn - c[0]) * self.line.dir[0] + (pe - c[1]) * self.line.dir[1] > 0.0;
        #[cfg(test)]
        let ahead = ahead && !self.lag_unsigned;
        let k = if ahead { 1.0 } else { (1.0 - Self::dist(veh, c) / LAG_E_MAX_M).max(0.0).min(1.0) };
        let dte = k * dt;
        let mut accel = 0.0;
        if self.s_m < self.line.len {
            let (a, r) = (Tuning::GUIDANCE_ACC_MS2, self.line.len - self.s_m);
            let brake = 0.5 * (sqrtf((a * a * dte * dte + 8.0 * a * r - 4.0 * a * dte * self.v_ms).max(0.0)) - a * dte);
            let target_v = self.cruise_ms.min(brake.max(0.0));
            let max_dv = a * dte;
            let v_new = self.v_ms + (target_v - self.v_ms).max(-max_dv).min(max_dv);
            if dt > 0.0 {
                accel = (k * (v_new - self.v_ms) / dt).max(-a).min(a);
            }
            let s_new = self.s_m + 0.5 * (self.v_ms + v_new) * dte;
            (self.s_m, self.v_ms) = if s_new >= self.line.len - LEG_SNAP_M { (self.line.len, 0.0) } else { (s_new, v_new) };
        } else {
            self.v_ms = 0.0;
        }
        let vel = [self.line.dir[0] * self.v_ms * k, self.line.dir[1] * self.v_ms * k];
        let acc = [self.line.dir[0] * accel, self.line.dir[1] * accel];
        let mut accel_d = 0.0;
        if lead_ok {
            let gap = self.down_goal_m - self.down_m;
            let sign = libm::copysignf(1.0, gap);
            let (a, r, v) = (LEG_ACC_Z_MSS, libm::fabsf(gap), self.velocity_d_ms * sign);
            let cap = if gap > 0.0 { LEG_DESCENT_MS } else { LEG_CLIMB_MS };
            let brake = 0.5 * (sqrtf((a * a * dt * dt + 8.0 * a * r - 4.0 * a * dt * v).max(0.0)) - a * dt);
            let target_v = cap.min(brake.max(0.0));
            let max_dv = a * dt;
            let v_new = v + (target_v - v).max(-max_dv).min(max_dv);
            if dt > 0.0 {
                accel_d = (sign * (v_new - v) / dt).max(-LEG_ACC_Z_MSS).min(LEG_ACC_Z_MSS);
            }
            let r_new = r - 0.5 * (v + v_new) * dt;
            (self.down_m, self.velocity_d_ms) = if r_new <= LEG_SNAP_M { (self.down_goal_m, 0.0) } else { (self.down_goal_m - sign * r_new, sign * v_new) };
        } else {
            self.velocity_d_ms = 0.0;
        }
        self.e_m = Self::dist(veh, self.carrot_ne());
        self.out(vel, acc, self.velocity_d_ms, accel_d, false, event)
    }

    fn begin(&mut self, d: f32, d_goal: f32) {
        self.s_m = 0.0;
        self.v_ms = 0.0;
        self.down_m = d;
        self.down_goal_m = d_goal;
        self.velocity_d_ms = 0.0;
        self.e_m = 0.0;
    }

    fn waypoint(&self, k: usize) -> [f32; 3] {
        self.wp_ned_m.get(k).copied().unwrap_or([self.line.end[0], self.line.end[1], self.down_goal_m])
    }

    fn carrot_ne(&self) -> [f32; 2] {
        let l = &self.line;
        if self.s_m >= l.len { l.end } else { [l.start[0] + l.dir[0] * self.s_m, l.start[1] + l.dir[1] * self.s_m] }
    }

    fn level_event(&self) -> LegEvent {
        match self.phase {
            LegPhase::Done => LegEvent::Done,
            LegPhase::Home => LegEvent::Home,
            _ => LegEvent::None,
        }
    }

    fn out(&self, velocity_ne: [f32; 2], accel_ne: [f32; 2], velocity_d_ms: f32, accel_d_mss: f32, held: bool, event: LegEvent) -> LegOut {
        LegOut {
            position_ne: self.carrot_ne(),
            velocity_ne,
            accel_ne,
            down_m: self.down_m,
            velocity_d_ms,
            accel_d_mss,
            e_m: self.e_m,
            active: self.active(),
            phase: self.phase,
            event,
            held,
        }
    }

    fn radius(radius_m: f32, speed_ms: f32) -> f32 {
        let cap = crate::hands_off::track_fault_m(speed_ms) - ARRIVAL_MARGIN_M;
        if radius_m.is_finite() { radius_m.min(cap).max(0.0) } else { 0.0 }
    }

    #[allow(clippy::manual_clamp, reason = "not `clamp`: flight-core code, no panic path")]
    fn cruise(speed_ms: f32) -> f32 {
        if speed_ms.is_finite() { speed_ms.max(0.0).min(LEG_SPEED_MAX_MS) } else { 0.0 }
    }

    fn dist(a: [f32; 2], b: [f32; 2]) -> f32 {
        hypotf(a[0] - b[0], a[1] - b[1])
    }
}

#[cfg(test)]
mod leg_tests;
