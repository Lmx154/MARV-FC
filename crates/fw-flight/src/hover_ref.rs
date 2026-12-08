use crate::alloc::CardAllocator;
use crate::gnc::{Allocator, ThrustTorque};
use crate::step::{HOVER_STEP_MAX_RATIO, HOVER_STEP_MIN_RATIO};
use crate::tuning::{CARD_WEIGHT_N, Tuning};

pub const STEP_MIN_RATIO: f32 = HOVER_STEP_MIN_RATIO;
pub const STEP_MAX_RATIO: f32 = HOVER_STEP_MAX_RATIO;

pub const IGNORE_FRAC: f32 = 0.03;

pub const WINDOW_US: u64 = 30_000_000;

pub const MIN_LO_N: f32 = 2.7;
pub const MIN_HI_N: f32 = 9.0;
pub const MAX_LO_N: f32 = 9.0;
pub const MAX_HI_N: f32 = 27.0;
pub const LEARN_LO_S: f32 = 5.0;
pub const LEARN_HI_S: f32 = 30.0;
pub const LEARN_ALT_LO_M: f32 = 1.0;
pub const LEARN_ALT_HI_M: f32 = 50.0;
pub const THR_MAX_LO_G: f32 = 1.5;
pub const THR_MAX_HI_G: f32 = 4.0;

const _: () = assert!(LEARN_HI_S * 1e6 <= WINDOW_US as f32, "HOV_LRN_S at its maximum can still be reached in the window");

const _: () = assert!(
    MIN_LO_N >= 0.299 * CARD_WEIGHT_N
        && MIN_LO_N <= 0.31 * CARD_WEIGHT_N
        && MIN_HI_N >= CARD_WEIGHT_N
        && MIN_HI_N <= 1.01 * CARD_WEIGHT_N
        && MAX_LO_N == MIN_HI_N
        && MAX_HI_N >= 3.0 * CARD_WEIGHT_N
        && MAX_HI_N <= 3.03 * CARD_WEIGHT_N,
    "the hard ranges are 30 to 100 % and 100 to 300 % of the card weight, to 0.1 N"
);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    Default = 0,
    Learned = 1,
    Seed = 2,
}

impl Source {
    pub fn of(code: i32) -> Source {
        match code {
            1 => Source::Learned,
            2 => Source::Seed,
            _ => Source::Default,
        }
    }

    pub fn text(self) -> &'static str {
        match self {
            Source::Default => "default",
            Source::Learned => "learned",
            Source::Seed => "seed",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Settings {
    pub ref_n: f32,
    pub source: Source,
    pub learn: bool,
    pub min_n: f32,
    pub max_n: f32,
    pub learn_s: f32,
    pub learn_alt_m: f32,
    pub pilot_thrust_max_g: f32,
}

impl Settings {
    pub const DEFAULT: Settings = Settings {
        ref_n: CARD_WEIGHT_N,
        source: Source::Default,
        learn: false,
        min_n: 4.5,
        max_n: 22.4,
        learn_s: 10.0,
        learn_alt_m: 2.0,
        pilot_thrust_max_g: Tuning::DEFAULT.pilot_thrust_max_g,
    };

    pub fn accepted(&self) -> bool {
        let finite = [self.ref_n, self.min_n, self.max_n, self.learn_s, self.learn_alt_m, self.pilot_thrust_max_g]
            .iter()
            .all(|v| v.is_finite());
        finite
            && (MIN_LO_N..=MIN_HI_N).contains(&self.min_n)
            && (MAX_LO_N..=MAX_HI_N).contains(&self.max_n)
            && self.min_n <= self.max_n
            && (self.min_n..=self.max_n).contains(&self.ref_n)
            && (LEARN_LO_S..=LEARN_HI_S).contains(&self.learn_s)
            && (LEARN_ALT_LO_M..=LEARN_ALT_HI_M).contains(&self.learn_alt_m)
            && (THR_MAX_LO_G..=THR_MAX_HI_G).contains(&self.pilot_thrust_max_g)
    }

    pub fn weight_ref_n(&self) -> f32 {
        self.ref_n
    }
}

const _: () = assert!(
    Settings::DEFAULT.min_n <= Settings::DEFAULT.ref_n && Settings::DEFAULT.ref_n <= Settings::DEFAULT.max_n,
    "the default reference is inside the default bounds"
);

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Adoption {
    pub old_n: f32,
    pub new_n: f32,
    pub new_level: u16,
    pub accumulated_s: f32,
    pub mean_height_m: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    pub armed: bool,
    pub gate: bool,
    pub thrust_n: f32,
    pub down_m: f32,
    pub down_valid: bool,
    pub dt_us: u64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Sums {
    us: u64,
    thrust_n_s: f32,
    height_m_s: f32,
}

impl Sums {
    const ZERO: Sums = Sums { us: 0, thrust_n_s: 0.0, height_m_s: 0.0 };
}

#[derive(Clone, Copy, Debug)]
pub struct HoverRef {
    in_force: Settings,
    pending: Settings,
    armed: bool,
    arm_down_m: Option<f32>,
    sums: Sums,
    adoption: Option<Adoption>,
}

impl Default for HoverRef {
    fn default() -> Self {
        Self::new()
    }
}

pub fn adopt_n(old_n: f32, mean_n: f32, s: &Settings) -> Option<f32> {
    let stepped = mean_n.max(STEP_MIN_RATIO * old_n).min(STEP_MAX_RATIO * old_n);
    let bounded = stepped.max(s.min_n).min(s.max_n);
    let changed = libm::fabsf(bounded / old_n - 1.0) >= IGNORE_FRAC;
    (mean_n.is_finite() && bounded.is_finite() && old_n > 0.0 && changed).then_some(bounded)
}

pub fn hover_level(weight_ref_n: f32) -> u16 {
    let demand = ThrustTorque { thrust_n: weight_ref_n, torque_nm: [0.0; 3] };
    CardAllocator::new().allocate(&demand).levels.level.iter().copied().max().unwrap_or(0)
}

impl HoverRef {
    pub const fn new() -> Self {
        HoverRef {
            in_force: Settings::DEFAULT,
            pending: Settings::DEFAULT,
            armed: false,
            arm_down_m: None,
            sums: Sums::ZERO,
            adoption: None,
        }
    }

    pub fn request(&mut self, s: Settings) -> bool {
        let ok = s.accepted();
        if ok {
            self.pending = s;
        }
        ok
    }

    pub fn apply(&mut self) -> Option<Settings> {
        let changed = self.pending != self.in_force;
        self.in_force = self.pending;
        changed.then_some(self.in_force)
    }

    pub fn in_force(&self) -> Settings {
        self.in_force
    }

    pub fn take_adoption(&mut self) -> Option<Adoption> {
        self.adoption.take()
    }

    pub fn step(&mut self, s: &Sample) {
        if s.armed && !self.armed {
            self.sums = Sums::ZERO;
            self.arm_down_m = (s.down_valid && s.down_m.is_finite()).then_some(s.down_m);
        }
        if s.armed
            && self.in_force.learn
            && s.gate
            && s.down_valid
            && s.down_m.is_finite()
            && s.thrust_n.is_finite()
            && self.sums.us < WINDOW_US
            && let Some(d0) = self.arm_down_m
        {
            let height_m = d0 - s.down_m;
            if height_m >= self.in_force.learn_alt_m {
                let dt_s = s.dt_us as f32 * 1e-6;
                self.sums.us = self.sums.us.saturating_add(s.dt_us);
                self.sums.thrust_n_s += s.thrust_n * dt_s;
                self.sums.height_m_s += height_m * dt_s;
            }
        }
        if !s.armed && self.armed {
            self.finish();
        }
        self.armed = s.armed;
    }

    fn finish(&mut self) {
        let sums = core::mem::replace(&mut self.sums, Sums::ZERO);
        let s = self.in_force;
        let secs = sums.us as f32 * 1e-6;
        if !s.learn || secs < s.learn_s {
            return;
        }
        let old_n = s.ref_n;
        let Some(new_n) = adopt_n(old_n, sums.thrust_n_s / secs, &s) else {
            return;
        };
        let new_n = new_n.max(self.pending.min_n).min(self.pending.max_n);
        let next = Settings { ref_n: new_n, source: Source::Learned, ..self.pending };
        if !self.request(next) {
            return;
        }
        self.adoption = Some(Adoption {
            old_n,
            new_n,
            new_level: hover_level(new_n),
            accumulated_s: secs,
            mean_height_m: sums.height_m_s / secs,
        });
    }
}

struct Text {
    m: [u8; 40],
    at: usize,
}

impl Text {
    fn byte(&mut self, c: u8) {
        if let Some(slot) = self.m.get_mut(self.at) {
            *slot = c;
            self.at += 1;
        }
    }

    fn bytes(&mut self, t: &[u8]) {
        for &c in t {
            self.byte(c);
        }
    }

    fn dec(&mut self, v: u32) {
        let mut d = [0u8; 10];
        let mut n = 0;
        let mut x = v;
        for slot in d.iter_mut() {
            *slot = b'0' + (x % 10) as u8;
            n += 1;
            x /= 10;
            if x == 0 {
                break;
            }
        }
        for &c in d.iter().take(n).rev() {
            self.byte(c);
        }
    }
}

pub fn adopt_msg(new_n: f32, level: u16) -> [u8; 40] {
    let tenths = (new_n * 10.0 + 0.5) as u32;
    let mut t = Text { m: [0; 40], at: 0 };
    t.bytes(b"HOVREF ");
    t.dec(tenths / 10);
    t.byte(b'.');
    t.dec(tenths % 10);
    t.bytes(b" N (lvl ");
    t.dec(u32::from(level));
    t.bytes(b") learned");
    t.m
}

pub fn card_hash() -> i32 {
    use marv_card::{IDLE_LEVEL, K_F, LEVEL_MAX, LEVEL_MIN, MAX_ROTOR_SPEED, SPEED_AT_LEVEL_MIN};
    let mut h: u32 = 0x811C_9DC5;
    let mut feed = |bytes: &[u8]| {
        for &b in bytes {
            h ^= u32::from(b);
            h = h.wrapping_mul(0x0100_0193);
        }
    };
    feed(b"HOV2");
    for v in [LEVEL_MIN, LEVEL_MAX, IDLE_LEVEL] {
        feed(&v.to_le_bytes());
    }
    for v in [K_F, MAX_ROTOR_SPEED, SPEED_AT_LEVEL_MIN] {
        feed(&v.to_bits().to_le_bytes());
    }
    let folded = ((h >> 24) ^ h) & 0x00FF_FFFF;
    if folded == 0 { 1 } else { folded as i32 }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;

    const DT_US: u64 = 1_250;
    const W: f32 = CARD_WEIGHT_N;

    fn learning() -> Settings {
        Settings { learn: true, ..Settings::DEFAULT }
    }

    fn sample(armed: bool, gate: bool, thrust_n: f32, down_m: f32) -> Sample {
        Sample { armed, gate, thrust_n, down_m, down_valid: true, dt_us: DT_US }
    }

    fn fly(h: &mut HoverRef, steps: u64, thrust_n: f32, down_m: f32, gate: bool) {
        h.step(&sample(true, false, 0.0, 0.0));
        for _ in 0..steps {
            h.step(&sample(true, gate, thrust_n, down_m));
        }
        h.step(&sample(false, false, 0.0, 0.0));
    }

    fn steps_of(s: f32) -> u64 {
        (s * 1e6 / DT_US as f32) as u64
    }

    #[test]
    fn the_default_settings_are_accepted_and_give_the_card_weight_bit_for_bit() {
        assert!(Settings::DEFAULT.accepted());
        assert_eq!(Settings::DEFAULT.weight_ref_n().to_bits(), W.to_bits());
        assert!(!Settings::DEFAULT.learn, "a flight built without settings does not learn");
        assert!((Settings::DEFAULT.min_n / W - 0.5).abs() < 0.01 && (Settings::DEFAULT.max_n / W - 2.5).abs() < 0.01);
    }

    #[test]
    fn bad_settings_are_refused_and_the_old_ones_kept() {
        let d = Settings::DEFAULT;
        let bad = [
            Settings { ref_n: f32::NAN, ..d },
            Settings { ref_n: f32::INFINITY, ..d },
            Settings { min_n: f32::NAN, ..d },
            Settings { max_n: f32::INFINITY, ..d },
            Settings { learn_s: f32::NAN, ..d },
            Settings { pilot_thrust_max_g: f32::NAN, ..d },
            Settings { min_n: 9.1, ..d },
            Settings { max_n: 8.9, ..d },
            Settings { min_n: 2.6, ..d },
            Settings { max_n: 27.1, ..d },
            Settings { ref_n: 4.4, ..d },
            Settings { ref_n: 22.5, ..d },
            Settings { ref_n: -9.0, ..d },
            Settings { learn_s: 4.9, ..d },
            Settings { learn_alt_m: 0.9, ..d },
            Settings { pilot_thrust_max_g: 1.4, ..d },
            Settings { pilot_thrust_max_g: 4.1, ..d },
        ];
        let mut h = HoverRef::new();
        let good = Settings { ref_n: 10.5, source: Source::Seed, ..learning() };
        assert!(h.request(good));
        for s in bad {
            assert!(!s.accepted(), "{s:?}");
            assert!(!h.request(s), "{s:?}");
        }
        assert_eq!(h.apply(), Some(good));
        assert_eq!(h.in_force(), good);
        let edges = [
            Settings { min_n: 2.7, max_n: 27.0, ref_n: 2.7, ..d },
            Settings { min_n: 9.0, max_n: 9.0, ref_n: 9.0, ..d },
            Settings { ref_n: 27.0, max_n: 27.0, learn_s: 30.0, learn_alt_m: 50.0, pilot_thrust_max_g: 4.0, ..d },
            Settings { learn_s: 5.0, learn_alt_m: 1.0, pilot_thrust_max_g: 1.5, ..d },
        ];
        for s in edges {
            assert!(s.accepted(), "{s:?}");
        }
    }

    #[test]
    fn apply_reports_a_change_once() {
        let mut h = HoverRef::new();
        assert_eq!(h.apply(), None);
        let s = Settings { ref_n: 9.9, ..Settings::DEFAULT };
        assert!(h.request(s));
        assert_eq!(h.apply(), Some(s));
        assert_eq!(h.apply(), None);
    }

    #[test]
    fn ten_seconds_of_gated_hover_two_metres_up_adopt_the_mean_at_disarm() {
        let mut h = HoverRef::new();
        assert!(h.request(learning()));
        h.apply();
        let mean_n = 1.085 * W;
        fly(&mut h, steps_of(10.0) + 1, mean_n, -2.5, true);
        let a = h.take_adoption().expect("adopted");
        assert_eq!(a.old_n.to_bits(), W.to_bits());
        assert!((a.new_n / mean_n - 1.0).abs() < 1e-4, "{a:?}");
        assert_eq!(a.new_level, hover_level(a.new_n));
        assert!(a.new_level > hover_level(W), "{a:?}");
        assert!((a.accumulated_s - 10.0).abs() < 0.01, "{a:?}");
        assert!((a.mean_height_m - 2.5).abs() < 1e-3, "{a:?}");
        assert_eq!(h.in_force().ref_n, W, "in force only through apply");
        let s = h.apply().expect("pending");
        assert_eq!((s.ref_n, s.source), (a.new_n, Source::Learned));
        assert_eq!(h.take_adoption(), None, "one record per adoption");
    }

    #[test]
    fn less_than_hov_lrn_s_or_below_hov_lrn_alt_m_or_on_the_ground_adopts_nothing() {
        let mut h = HoverRef::new();
        assert!(h.request(learning()));
        h.apply();
        let mean_n = 1.2 * W;
        fly(&mut h, steps_of(9.9), mean_n, -2.5, true);
        assert_eq!(h.take_adoption(), None, "under 10 s");
        fly(&mut h, steps_of(30.0), mean_n, -1.99, true);
        assert_eq!(h.take_adoption(), None, "below 2 m");
        fly(&mut h, steps_of(30.0), mean_n, 0.0, true);
        assert_eq!(h.take_adoption(), None, "on the ground");
        fly(&mut h, steps_of(30.0), mean_n, -2.5, false);
        assert_eq!(h.take_adoption(), None, "gate closed");
        assert_eq!(h.apply(), None);
        let frozen = Settings { learn: false, ..h.in_force() };
        assert!(h.request(frozen));
        h.apply();
        fly(&mut h, steps_of(30.0), mean_n, -2.5, true);
        assert_eq!(h.take_adoption(), None, "HOV_LEARN 0");
        let mut lost = HoverRef::new();
        assert!(lost.request(learning()));
        lost.apply();
        lost.step(&Sample { down_valid: false, ..sample(true, false, 0.0, 0.0) });
        for _ in 0..steps_of(30.0) {
            lost.step(&sample(true, true, mean_n, -2.5));
        }
        lost.step(&sample(false, false, 0.0, 0.0));
        assert_eq!(lost.take_adoption(), None, "no height at arming");
    }

    #[test]
    fn only_the_first_30_s_of_gated_samples_count() {
        let mut h = HoverRef::new();
        assert!(h.request(learning()));
        h.apply();
        h.step(&sample(true, false, 0.0, 0.0));
        for _ in 0..steps_of(30.0) {
            h.step(&sample(true, true, 1.1 * W, -3.0));
        }
        for _ in 0..steps_of(30.0) {
            h.step(&sample(true, true, 1.4 * W, -3.0));
        }
        h.step(&sample(false, false, 0.0, 0.0));
        let a = h.take_adoption().unwrap();
        assert!((a.new_n / W - 1.1).abs() < 5e-4, "{a:?}");
        assert!(a.accumulated_s <= 30.0 + 2e-3, "{a:?}");
    }

    #[test]
    fn the_step_is_clamped_to_the_gain_band_then_to_the_bounds_and_small_changes_are_ignored() {
        let d = Settings { learn: true, ..Settings::DEFAULT };
        let n = |old: f32, mean: f32, s: &Settings| adopt_n(old, mean, s);
        assert!((n(W, 3.0 * W, &d).unwrap() - STEP_MAX_RATIO * W).abs() < 1e-3);
        assert!((n(W, 0.2 * W, &d).unwrap() - STEP_MIN_RATIO * W).abs() < 1e-3);
        let tight = Settings { min_n: 8.0, max_n: 10.0, ..d };
        assert_eq!(n(W, 1.5 * W, &tight), Some(10.0));
        assert_eq!(n(W, 0.5 * W, &tight), Some(8.0));
        assert_eq!(n(W, 1.029 * W, &d), None);
        assert_eq!(n(W, 0.971 * W, &d), None);
        assert!(n(W, 1.031 * W, &d).is_some());
        assert_eq!(n(22.4, 30.0, &d), None, "already at the bound");
        assert_eq!(n(W, f32::NAN, &d), None);
        assert_eq!(n(W, f32::INFINITY, &d), None);
        assert_eq!(n(f32::NAN, W, &d), None);
        assert!((STEP_MIN_RATIO - 0.685).abs() < 0.005 && (STEP_MAX_RATIO - 1.61).abs() < 0.005);
    }

    #[test]
    fn an_adoption_stays_inside_the_pending_bounds() {
        let mut h = HoverRef::new();
        assert!(h.request(learning()));
        h.apply();
        h.step(&sample(true, false, 0.0, 0.0));
        for _ in 0..steps_of(12.0) {
            h.step(&sample(true, true, 1.5 * W, -3.0));
        }
        assert!(h.request(Settings { max_n: 10.0, ..learning() }));
        h.step(&sample(false, false, 0.0, 0.0));
        let a = h.take_adoption().unwrap();
        assert_eq!(a.new_n, 10.0);
        let s = h.apply().unwrap();
        assert!(s.accepted() && s.ref_n == 10.0 && s.max_n == 10.0);
    }

    #[test]
    fn the_hover_level_is_the_allocator_level_of_a_quarter_each() {
        let levels = CardAllocator::new().allocate(&ThrustTorque { thrust_n: W, torque_nm: [0.0; 3] }).levels.level;
        assert!(levels.iter().all(|&l| l == levels[0]), "{levels:?}");
        assert_eq!(hover_level(W), levels[0]);
        assert!(hover_level(1.1 * W) > hover_level(W) && hover_level(W) > hover_level(0.9 * W));
    }

    #[test]
    fn the_card_hash_is_24_bits_nonzero_and_not_the_learner_hash() {
        let h = card_hash();
        assert!(h > 0 && h <= 0x00FF_FFFF);
        assert_eq!(h, card_hash());
        assert_ne!(h, crate::learn_store::card_hash());
    }

    #[test]
    fn the_adoption_text_names_newtons_and_the_level() {
        let text = |n: f32, l: u16| {
            let m = adopt_msg(n, l);
            let k = m.iter().position(|&c| c == 0).unwrap_or(m.len());
            std::string::String::from_utf8(m[..k].to_vec()).unwrap()
        };
        assert_eq!(text(9.72, 642), "HOVREF 9.7 N (lvl 642) learned");
        assert_eq!(text(9.96, 2047), "HOVREF 10.0 N (lvl 2047) learned");
        assert_eq!(text(26.95, 48), "HOVREF 27.0 N (lvl 48) learned");
        assert_eq!(text(f32::NAN, 0), "HOVREF 0.0 N (lvl 0) learned");
    }

    #[test]
    fn source_codes_round_trip() {
        for s in [Source::Default, Source::Learned, Source::Seed] {
            assert_eq!(Source::of(s as i32), s);
        }
        assert_eq!(Source::of(7), Source::Default);
        assert_eq!(Source::Learned.text(), "learned");
    }
}
