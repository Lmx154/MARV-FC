use crate::gnc::ThrustTorque;
use crate::step::SURE_LIFTED_US;
use fw_core::rc::{RcSample, Sticks};

pub const AXIS_OFF: u8 = 0;
pub const AXIS_ROLL: u8 = 1;
pub const AXIS_PITCH: u8 = 2;
pub const AXIS_YAW: u8 = 3;
pub const AXIS_THRUST: u8 = 4;
pub const AXIS_NEXT: u8 = 5;
pub const WAVE_DOUBLET: u8 = 0;
pub const WAVE_CHIRP: u8 = 1;
pub const SCALE_MIN_FRAC: f32 = 0.25;
pub const SCALE_MAX_FRAC: f32 = 1.0;

pub const ST_RUNNING: u8 = 1;
pub const ST_COMPLETED: u8 = 2;
pub const ST_STICK: u8 = 3;
pub const ST_TILT: u8 = 4;
pub const ST_SATURATED: u8 = 5;
pub const ST_MODE: u8 = 6;
pub const ST_HANDS_OFF: u8 = 7;
pub const ST_BATTERY: u8 = 8;
pub const ST_NAV: u8 = 9;
pub const ST_DEMAND: u8 = 10;
pub const ST_SWITCH: u8 = 11;
pub const ST_LANDED: u8 = 12;
pub const ST_STALLED: u8 = 13;
pub const ST_REFUSED_OFF: u8 = 20;
pub const ST_REFUSED_AIRBORNE: u8 = 21;
pub const ST_REFUSED_MODE: u8 = 22;
pub const ST_REFUSED_HANDS_OFF: u8 = 23;
pub const ST_REFUSED_STICKS: u8 = 24;
pub const ST_REFUSED_LEVEL: u8 = 25;
pub const ST_REFUSED_NAV: u8 = 26;
pub const ST_REFUSED_SATURATED: u8 = 27;
pub const ST_REFUSED_BATTERY: u8 = 28;
pub const ST_REFUSED_LATCHED: u8 = 29;

pub const STICK_BAND_NORM: f32 = 0.10;
pub const COS_TILT_ABORT_RATIO: f32 = 0.984_807_8;
pub const DOUBLET_TORQUE_HALF_US: u64 = 100_000;
pub const DOUBLET_TORQUE_TAIL_US: u64 = 1_000_000;
pub const DOUBLET_THRUST_HALF_US: u64 = 500_000;
pub const CHIRP_US: u64 = 3_000_000;
pub const RUN_STEPS_MAX: u32 = 20_000;
pub const DELAY_STEPS_MAX: u32 = 4_000;
pub const CHIRP_TAPER_S: f32 = 0.25;
const CHIRP_T_S: f32 = 3.0;
const CHIRP_LN_RATIO: f32 = 2.708_050_2;
const CHIRP_CYCLES_PER_GROWTH: f32 = 2.215_616_2;
const TAU: f32 = core::f32::consts::TAU;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Settings {
    pub axis: u8,
    pub wave: u8,
    pub scale_frac: f32,
}

impl Settings {
    pub const OFF: Settings = Settings { axis: AXIS_OFF, wave: WAVE_DOUBLET, scale_frac: SCALE_MAX_FRAC };

    pub fn in_range(&self) -> bool {
        self.axis <= AXIS_NEXT && self.wave <= WAVE_CHIRP && (SCALE_MIN_FRAC..=SCALE_MAX_FRAC).contains(&self.scale_frac)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ExcLog {
    pub ax: u8,
    pub st: u8,
    pub val_any: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Facts<'a> {
    pub armed: bool,
    pub dt_us: u64,
    pub rc: Option<&'a RcSample>,
    pub sticks: Sticks,
    pub airborne: bool,
    pub angle: bool,
    pub pilot: bool,
    pub level: bool,
    pub attitude_quat: [f32; 4],
    pub nav_ok: bool,
    pub saturated: bool,
    pub battery_known: bool,
    pub battery_low: bool,
    pub demand_ok: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Phase {
    Idle,
    Delay { axis: u8, elapsed_us: u64, steps: u32 },
    Run { axis: u8, elapsed_us: u64, flip_us: u64, sticks: Sticks, steps: u32 },
}

#[derive(Clone, Copy, Debug)]
pub struct Excite {
    settings: Settings,
    seen_low: bool,
    latched: bool,
    next: u8,
    phase: Phase,
    out: Option<(u8, f32)>,
    log: Option<ExcLog>,
}

pub fn amplitude_any(axis: u8, wave: u8) -> f32 {
    match (axis, wave) {
        (AXIS_ROLL, WAVE_DOUBLET) => 0.16,
        (AXIS_ROLL, _) => 0.19,
        (AXIS_PITCH, WAVE_DOUBLET) => 0.14,
        (AXIS_PITCH, _) => 0.17,
        (AXIS_YAW, _) => 0.031,
        (AXIS_THRUST, _) => 0.56,
        _ => 0.0,
    }
}

pub fn tilted(attitude_quat: [f32; 4]) -> bool {
    let [w, x, y, z] = attitude_quat;
    let n = w * w + x * x + y * y + z * z;
    let up = w * w - x * x - y * y + z * z;
    !(n.is_finite() && up.is_finite() && n > 0.0 && up >= COS_TILT_ABORT_RATIO * n)
}

fn latches(st: u8) -> bool {
    !matches!(st, ST_STICK | ST_MODE | ST_SWITCH)
}

impl Excite {
    pub const fn new() -> Self {
        Excite {
            settings: Settings::OFF,
            seen_low: false,
            latched: false,
            next: 0,
            phase: Phase::Idle,
            out: None,
            log: None,
        }
    }

    pub fn latch(&mut self, settings: Settings) {
        self.settings = settings;
    }

    pub fn settings(&self) -> Settings {
        self.settings
    }

    pub fn log(&self) -> Option<ExcLog> {
        self.log
    }

    pub fn apply(&self, d: ThrustTorque) -> ThrustTorque {
        let mut e = d;
        match self.out {
            Some((AXIS_ROLL, v)) => e.torque_nm[0] += v,
            Some((AXIS_PITCH, v)) => e.torque_nm[1] += v,
            Some((AXIS_YAW, v)) => e.torque_nm[2] += v,
            Some((AXIS_THRUST, v)) => e.thrust_n += v,
            _ => {}
        }
        e
    }

    pub fn step(&mut self, f: &Facts<'_>) {
        self.out = None;
        self.log = None;
        if !f.armed {
            let log = match self.phase {
                Phase::Run { axis, .. } => Some(ExcLog { ax: axis, st: ST_HANDS_OFF, val_any: 0.0 }),
                _ => None,
            };
            *self = Excite { settings: self.settings, log, ..Excite::new() };
            return;
        }
        let sample = f.rc.map(|r| r.excite);
        let edge = sample == Some(true) && self.seen_low;
        if sample == Some(false) {
            self.seen_low = true;
        } else if edge {
            self.seen_low = false;
        }
        match self.phase {
            Phase::Idle if edge => {
                let axis = self.run_axis();
                match self.refusal(f) {
                    Some(st) => self.end(axis, st),
                    None => self.phase = Phase::Delay { axis, elapsed_us: 0, steps: 0 },
                }
            }
            Phase::Idle => {}
            Phase::Delay { axis, elapsed_us, steps } => {
                if sample == Some(false) {
                    self.end(axis, ST_SWITCH);
                } else if let Some(st) = self.refusal(f) {
                    self.end(axis, st);
                } else if steps >= DELAY_STEPS_MAX {
                    self.end(axis, ST_STALLED);
                } else {
                    let elapsed_us = elapsed_us.saturating_add(f.dt_us);
                    if elapsed_us >= SURE_LIFTED_US {
                        self.phase = Phase::Run { axis, elapsed_us: 0, flip_us: 0, sticks: f.sticks, steps: 0 };
                        self.run(f, sample);
                    } else {
                        self.phase = Phase::Delay { axis, elapsed_us, steps: steps + 1 };
                    }
                }
            }
            Phase::Run { .. } => self.run(f, sample),
        }
    }

    fn run_axis(&self) -> u8 {
        if self.settings.axis == AXIS_NEXT { self.next + 1 } else { self.settings.axis }
    }

    fn end(&mut self, axis: u8, st: u8) {
        self.phase = Phase::Idle;
        self.log = Some(ExcLog { ax: axis, st, val_any: 0.0 });
    }

    fn refusal(&self, f: &Facts<'_>) -> Option<u8> {
        let s = f.sticks;
        let off_centre = libm::fabsf(s.roll_norm) > STICK_BAND_NORM || libm::fabsf(s.pitch_norm) > STICK_BAND_NORM;
        if self.latched {
            Some(ST_REFUSED_LATCHED)
        } else if self.settings.axis == AXIS_OFF {
            Some(ST_REFUSED_OFF)
        } else if !f.airborne {
            Some(ST_REFUSED_AIRBORNE)
        } else if !f.angle {
            Some(ST_REFUSED_MODE)
        } else if !f.pilot {
            Some(ST_REFUSED_HANDS_OFF)
        } else if off_centre {
            Some(ST_REFUSED_STICKS)
        } else if !f.nav_ok {
            Some(ST_REFUSED_NAV)
        } else if !f.level || tilted(f.attitude_quat) {
            Some(ST_REFUSED_LEVEL)
        } else if f.saturated {
            Some(ST_REFUSED_SATURATED)
        } else if !f.battery_known || f.battery_low {
            Some(ST_REFUSED_BATTERY)
        } else {
            None
        }
    }

    fn abort(f: &Facts<'_>, start: Sticks, sample: Option<bool>) -> Option<u8> {
        let s = f.sticks;
        let moved = [
            (s.roll_norm, start.roll_norm),
            (s.pitch_norm, start.pitch_norm),
            (s.yaw_norm, start.yaw_norm),
            (s.throttle_norm, start.throttle_norm),
        ]
        .iter()
        .any(|&(now, then)| {
            let d = libm::fabsf(now - then);
            d.is_nan() || d > STICK_BAND_NORM
        });
        if !f.pilot {
            Some(ST_HANDS_OFF)
        } else if tilted(f.attitude_quat) {
            Some(ST_TILT)
        } else if !f.nav_ok {
            Some(ST_NAV)
        } else if f.saturated {
            Some(ST_SATURATED)
        } else if f.battery_low {
            Some(ST_BATTERY)
        } else if !f.demand_ok {
            Some(ST_DEMAND)
        } else if !f.airborne {
            Some(ST_LANDED)
        } else if !f.angle {
            Some(ST_MODE)
        } else if sample == Some(false) {
            Some(ST_SWITCH)
        } else if moved {
            Some(ST_STICK)
        } else {
            None
        }
    }

    fn run(&mut self, f: &Facts<'_>, sample: Option<bool>) {
        let Phase::Run { axis, elapsed_us, flip_us, sticks, steps } = self.phase else {
            return;
        };
        let stalled = (steps >= RUN_STEPS_MAX).then_some(ST_STALLED);
        if let Some(st) = Self::abort(f, sticks, sample).or(stalled) {
            self.latched = latches(st);
            self.end(axis, st);
            return;
        }
        let a = amplitude_any(axis, self.settings.wave) * self.settings.scale_frac;
        let (unit, flip_us) = if self.settings.wave == WAVE_CHIRP {
            (chirp(elapsed_us), flip_us)
        } else {
            doublet(axis, elapsed_us, flip_us)
        };
        match unit {
            Some(u) => {
                let v = a * u;
                self.out = Some((axis, v));
                self.log = Some(ExcLog { ax: axis, st: ST_RUNNING, val_any: v });
                let elapsed_us = elapsed_us.saturating_add(f.dt_us);
                self.phase = Phase::Run { axis, elapsed_us, flip_us, sticks, steps: steps + 1 };
            }
            None => {
                if self.settings.axis == AXIS_NEXT {
                    self.next = (self.next + 1) % AXIS_THRUST;
                }
                self.end(axis, ST_COMPLETED);
            }
        }
    }
}

impl Default for Excite {
    fn default() -> Self {
        Self::new()
    }
}

fn doublet(axis: u8, t_us: u64, flip_us: u64) -> (Option<f32>, u64) {
    let (half_us, tail_us) = if axis == AXIS_THRUST {
        (DOUBLET_THRUST_HALF_US, 0)
    } else {
        (DOUBLET_TORQUE_HALF_US, DOUBLET_TORQUE_TAIL_US)
    };
    if t_us < half_us {
        return (Some(1.0), 0);
    }
    let flip_us = if flip_us == 0 { t_us } else { flip_us };
    let end_us = flip_us.saturating_mul(2);
    if t_us < end_us {
        (Some(-1.0), flip_us)
    } else if t_us < end_us.saturating_add(tail_us) {
        (Some(0.0), flip_us)
    } else {
        (None, flip_us)
    }
}

fn chirp(t_us: u64) -> Option<f32> {
    if t_us >= CHIRP_US {
        return None;
    }
    let t_s = t_us as f32 * 1e-6;
    let taper = (t_s / CHIRP_TAPER_S).min((CHIRP_T_S - t_s) / CHIRP_TAPER_S).clamp(0.0, 1.0);
    let cycles = CHIRP_CYCLES_PER_GROWTH * (libm::expf(CHIRP_LN_RATIO * t_s / CHIRP_T_S) - 1.0);
    let turn = cycles - libm::floorf(cycles);
    Some(taper * libm::sinf(TAU * turn))
}

fn axis_word(ax: u8) -> &'static [u8] {
    match ax {
        AXIS_ROLL => b"roll",
        AXIS_PITCH => b"pitch",
        AXIS_YAW => b"yaw",
        AXIS_THRUST => b"thrust",
        AXIS_NEXT => b"each axis",
        _ => b"off",
    }
}

fn reason_word(st: u8) -> &'static [u8] {
    match st {
        ST_STICK => b"stick moved",
        ST_TILT => b"tilt over 10 deg",
        ST_SATURATED | ST_REFUSED_SATURATED => b"motor limit",
        ST_MODE | ST_REFUSED_MODE => b"not Angle mode",
        ST_HANDS_OFF | ST_REFUSED_HANDS_OFF => b"hands-off or RC",
        ST_BATTERY => b"battery low",
        ST_REFUSED_BATTERY => b"battery low or unknown",
        ST_NAV | ST_REFUSED_NAV => b"attitude invalid",
        ST_DEMAND => b"demand refused",
        ST_SWITCH => b"switch off",
        ST_LANDED | ST_REFUSED_AIRBORNE => b"not airborne",
        ST_STALLED => b"step time stuck",
        ST_REFUSED_OFF => b"EXC_AXIS 0",
        ST_REFUSED_STICKS => b"sticks off centre",
        ST_REFUSED_LEVEL => b"not level",
        ST_REFUSED_LATCHED => b"locked, land",
        _ => b"?",
    }
}

pub const TEXT_LEN: usize = 48;

struct Text {
    buf: [u8; TEXT_LEN],
    at: usize,
}

impl Text {
    fn put(mut self, s: &[u8]) -> Self {
        for &c in s {
            if let Some(b) = self.buf.get_mut(self.at) {
                *b = c;
                self.at += 1;
            }
        }
        self
    }
}

pub fn text(ax: u8, st: u8) -> [u8; TEXT_LEN] {
    let t = Text { buf: [0; TEXT_LEN], at: 0 };
    let t = match st {
        ST_RUNNING => t.put(b"EXC ").put(axis_word(ax)).put(b" started"),
        ST_COMPLETED => t.put(b"EXC ").put(axis_word(ax)).put(b" completed"),
        ST_STICK..=ST_STALLED => {
            let t = t.put(b"EXC ").put(axis_word(ax)).put(b" aborted: ").put(reason_word(st));
            if latches(st) { t.put(b", locked") } else { t }
        }
        _ => t.put(b"EXC refused: ").put(reason_word(st)),
    };
    t.buf
}

pub fn arming_text(s: Settings) -> [u8; TEXT_LEN] {
    let pct = libm::roundf(s.scale_frac * 100.0).clamp(0.0, 100.0) as u8;
    let digits = [b'0' + pct / 100, b'0' + pct / 10 % 10, b'0' + pct % 10];
    let skip = if pct >= 100 { 0 } else if pct >= 10 { 1 } else { 2 };
    let wave: &[u8] = if s.wave == WAVE_CHIRP { b" chirp " } else { b" doublet " };
    let t = Text { buf: [0; TEXT_LEN], at: 0 }
        .put(b"EXC on: ")
        .put(axis_word(s.axis))
        .put(wave)
        .put(digits.get(skip..).unwrap_or_default())
        .put(b"%, CH7 starts");
    t.buf
}
