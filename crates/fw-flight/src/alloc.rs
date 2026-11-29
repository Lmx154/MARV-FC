//! The allocator from the vehicle card: thrust and torques to four DShot levels. Rotor thrusts T = MIX * [thrust, t_x,
//! t_y, t_z] (card constants, rows = DShot lines), each kept in [T_lo, T_hi]; yaw is given up first, then roll and
//! pitch; the collective is only ever lowered, at the top (no airmode). Units: N, N.m, rad/s.

use crate::gnc::{Allocation, Allocator, MotorLevels, MotorObs, Saturation, ThrustTorque};
use crate::learn_store::Start;
use crate::motor_learn::{hat, Learner, Prior, CARD_LINE_V, KNOTS, KNOT_STEP};
use marv_card::{IDLE_LEVEL, K_F, LEVEL_MAX, LEVEL_MIN, MAX_ROTOR_SPEED, MIX, SPEED_AT_LEVEL_MIN};

/// The allocator built from the card's `const` data.
#[derive(Clone, Copy, Debug)]
pub struct CardAllocator {
    /// Lowest rotor thrust, N: the thrust at `IDLE_LEVEL`.
    t_lo: f32,
    /// Highest rotor thrust, N: the thrust at `MAX_ROTOR_SPEED`.
    t_hi: f32,
}

impl CardAllocator {
    /// The per-rotor thrust bounds from the card: T_lo = K_F w(IDLE_LEVEL)^2, T_hi = K_F w_max^2, N.
    pub fn new() -> Self {
        let idle = speed(IDLE_LEVEL);
        CardAllocator {
            t_lo: K_F * idle * idle,
            t_hi: K_F * MAX_ROTOR_SPEED * MAX_ROTOR_SPEED,
        }
    }

    /// The collective's physical range, N: the idle floor 4 T_lo (below it `thrust_low`) and full thrust 4 T_hi (above it
    /// `thrust_high`).
    pub fn collective_range(&self) -> (f32, f32) {
        (4.0 * self.t_lo, 4.0 * self.t_hi)
    }

    /// Rotor thrusts by DShot line, N, each in [T_lo, T_hi], and what could not be met.
    fn thrusts(&self, demand: &ThrustTorque) -> ([f32; 4], Saturation) {
        mix(self.t_lo, self.t_hi, demand)
    }
}

/// Rotor thrusts by DShot line, N, each in [lo, hi], and what could not be met: the collective inside four rotors, then
/// roll and pitch, then yaw (given up first); the collective is only lowered, at the top.
fn mix(lo: f32, hi: f32, demand: &ThrustTorque) -> ([f32; 4], Saturation) {
    let [tx, ty, tz] = demand.torque_nm;

    // 1. Collective inside what four rotors can give.
    let c = demand.thrust_n.max(4.0 * lo).min(4.0 * hi);
    let thrust_low = c > demand.thrust_n;
    let mut thrust_high = c < demand.thrust_n;
    if thrust_low {
        let all = Saturation {
            roll: true,
            pitch: true,
            yaw: true,
            thrust_low,
            thrust_high,
        };
        return ([lo; 4], all);
    }

    let base = MIX.map(|[m_t, ..]| m_t * c);
    let roll_pitch = MIX.map(|[_, m_x, m_y, _]| m_x * tx + m_y * ty);
    let spread = largest(&roll_pitch) - smallest(&roll_pitch);
    let a = largest_fit(
        &base,
        &roll_pitch,
        lo,
        f32::INFINITY,
        ((hi - lo) / spread).min(1.0),
    );
    let mut u = base;
    for (ui, ri) in u.iter_mut().zip(roll_pitch) {
        *ui += a * ri;
    }
    let d = (hi - largest(&u)).min(0.0);
    thrust_high |= d < 0.0;
    for ui in u.iter_mut() {
        *ui += d;
    }

    // 3. Yaw: the largest share e that keeps every rotor inside [T_lo, T_hi].
    let yaw = MIX.map(|[.., m_z]| m_z * tz);
    let e = largest_fit(&u, &yaw, lo, hi, 1.0);

    // 4. Clamp (float rounding only).
    for (ui, yi) in u.iter_mut().zip(yaw) {
        *ui = (*ui + e * yi).max(lo).min(hi);
    }
    let saturation = Saturation {
        roll: a < 1.0,
        pitch: a < 1.0,
        yaw: e < 1.0,
        thrust_low,
        thrust_high,
    };
    (u, saturation)
}

impl Default for CardAllocator {
    fn default() -> Self {
        Self::new()
    }
}

impl Allocator for CardAllocator {
    fn allocate(&mut self, demand: &ThrustTorque) -> Allocation {
        let (thrusts, saturation) = self.thrusts(demand);
        Allocation {
            levels: MotorLevels {
                level: thrusts.map(level),
            },
            saturation,
        }
    }
}

/// The pack voltage before the first sample, V (the card line's voltage).
pub const V_DEFAULT: f32 = CARD_LINE_V;
/// V̄'s low-pass time constant, s.
pub const V_TAU_S: f32 = 1.0;
/// T_hi rises by at most this fraction per second (it falls at once).
pub const T_HI_RISE_PER_S: f32 = 0.02;
/// How far above the highest covered knot the learned map is flown, levels.
pub const EXTEND_LEVELS: u16 = 150;

/// Where [`MapAllocator`]'s map came from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MapSource {
    /// The saved learned map, frozen at boot (`MOT_MAP` 0).
    Learned,
    /// The card's line (`MOT_MAP` 1, or a learned map that was not usable): no voltage compensation, as
    /// [`CardAllocator`].
    Card,
}

/// The allocator on a per-motor map theta (rad/s per volt at the learner's knots), frozen at construction (it has no
/// setter): thrust K_F (V̄ theta_m(level))^2 with the card's K_F, levels in [IDLE_LEVEL, L_top,m], T_hi(V̄); a plateau
/// never changes T_hi or T_lo, it only raises the anti-windup flags while flagged (decision-m4-allocator-20261129,
/// amendment 2026-11-29).
#[derive(Clone, Copy, Debug)]
pub struct MapAllocator {
    theta: [[f32; KNOTS]; 4],
    /// Highest covered level by line.
    l_cov: [u16; 4],
    /// Highest level flown by line.
    l_top: [u16; 4],
    source: MapSource,
    t_lo: f32,
    /// V̄, V.
    vbar: f32,
    last_t_us: Option<u64>,
    /// T_hi(V̄) after its rise limit, N.
    t_hi: f32,
    /// Lines flagged (bit m) at some time since arming, for the log only; cleared at disarm.
    flagged: u8,
    /// Lines whose plateau the learner flags now.
    plateau: u8,
}

/// theta of the card's line at each knot, rad/s per volt at [`V_DEFAULT`] (the line `CardAllocator` reads).
pub fn card_theta() -> [f32; KNOTS] {
    core::array::from_fn(|k| speed_f(k as f32 * f32::from(KNOT_STEP)) / V_DEFAULT)
}

impl MapAllocator {
    /// From a learned map: per line theta, the covered knots and the fault flag; the prior gives the uncovered knots by
    /// ratio continuation (r = theta / prior at covered knots, linear between them, held outside). `Err` (then the
    /// card on all four) unless every line has a covered knot, no fault, finite positive theta strictly rising up to
    /// its highest covered knot, and L_top above IDLE_LEVEL.
    pub fn learned(
        theta: &[[f32; KNOTS]; 4],
        covered: &[[bool; KNOTS]; 4],
        fault: &[bool; 4],
        prior: &Prior,
    ) -> Result<MapAllocator, &'static str> {
        let mut map = [[0.0f32; KNOTS]; 4];
        let mut l_cov = [0u16; 4];
        let mut l_top = [0u16; 4];
        for m in 0..4 {
            if fault[m] {
                return Err("motor fault");
            }
            let cov = &covered[m];
            let Some(k_hi) = (0..KNOTS).rev().find(|&k| cov[k]) else {
                return Err("no coverage");
            };
            let k_lo = (0..KNOTS).find(|&k| cov[k]).unwrap_or(k_hi);
            let mut r = [0.0f32; KNOTS];
            for k in 0..KNOTS {
                if cov[k] {
                    if !(theta[m][k].is_finite() && theta[m][k] > 0.0 && prior.0[k] > 0.0) {
                        return Err("knot out of range");
                    }
                    r[k] = theta[m][k] / prior.0[k];
                }
            }
            for k in 0..KNOTS {
                if cov[k] {
                    continue;
                }
                r[k] = if k < k_lo {
                    r[k_lo]
                } else if k > k_hi {
                    r[k_hi]
                } else {
                    let a = (0..k).rev().find(|&j| cov[j]).unwrap_or(k_lo);
                    let b = (k + 1..KNOTS).find(|&j| cov[j]).unwrap_or(k_hi);
                    r[a] + (r[b] - r[a]) * (k - a) as f32 / (b - a) as f32
                };
            }
            for k in 0..KNOTS {
                map[m][k] = r[k] * prior.0[k];
            }
            if (1..=k_hi).any(|k| !(map[m][k] > map[m][k - 1])) {
                return Err("map not rising");
            }
            let cov_level = (k_hi as u16 * KNOT_STEP).min(LEVEL_MAX);
            let stop = (k_hi + 1..KNOTS).find(|&k| !(map[m][k] > map[m][k - 1])).map_or(LEVEL_MAX, |k| (k as u16 - 1) * KNOT_STEP);
            let top = (cov_level + EXTEND_LEVELS).min(stop).min(LEVEL_MAX);
            if top <= IDLE_LEVEL {
                return Err("top below idle");
            }
            l_cov[m] = cov_level;
            l_top[m] = top;
        }
        Ok(Self::build(map, l_cov, l_top, MapSource::Learned))
    }

    /// The card's line on all four (as [`CardAllocator`], V̄ held at [`V_DEFAULT`]).
    pub fn card() -> MapAllocator {
        Self::build([card_theta(); 4], [LEVEL_MAX; 4], [LEVEL_MAX; 4], MapSource::Card)
    }

    fn build(theta: [[f32; KNOTS]; 4], l_cov: [u16; 4], l_top: [u16; 4], source: MapSource) -> MapAllocator {
        let idle = speed(IDLE_LEVEL);
        let mut a = MapAllocator {
            theta,
            l_cov,
            l_top,
            source,
            t_lo: K_F * idle * idle,
            vbar: V_DEFAULT,
            last_t_us: None,
            t_hi: 0.0,
            flagged: 0,
            plateau: 0,
        };
        a.t_hi = a.t_hi_target();
        a
    }

    /// The source of the map.
    pub fn source(&self) -> MapSource {
        self.source
    }

    /// The frozen map of line `m`, rad/s per volt by knot.
    pub fn theta(&self, m: usize) -> &[f32; KNOTS] {
        &self.theta[m]
    }

    /// Highest covered and highest flown level of each line.
    pub fn levels(&self) -> ([u16; 4], [u16; 4]) {
        (self.l_cov, self.l_top)
    }

    /// V̄, V.
    pub fn vbar(&self) -> f32 {
        self.vbar
    }

    /// The T_hi in force, N: T_hi(V̄) after its rise limit; the plateau never changes it (invariant I-a).
    pub fn t_hi(&self) -> f32 {
        self.t_hi.max(self.t_lo)
    }

    /// Lines flagged (bit m) at some time since arming (the log's field; no effect on the allocation).
    pub fn latched(&self) -> u8 {
        self.flagged
    }

    /// Lines whose plateau is flagged now (bit m).
    pub fn plateau(&self) -> u8 {
        self.plateau
    }

    fn v(&self) -> f32 {
        match self.source {
            MapSource::Learned => self.vbar,
            MapSource::Card => V_DEFAULT,
        }
    }

    fn theta_at(&self, m: usize, level: u16) -> f32 {
        let (k, a) = hat(level);
        (1.0 - a) * self.theta[m][k] + a * self.theta[m][k + 1]
    }

    fn t_hi_target(&self) -> f32 {
        let v = self.v();
        (0..4).fold(f32::INFINITY, |h, m| {
            let w = v * self.theta_at(m, self.l_top[m]);
            h.min(K_F * w * w)
        })
    }

    /// Level for `thrust_n` on line `m`: the inverse of theta_m, in [IDLE_LEVEL, L_top,m]; NaN gives IDLE_LEVEL.
    fn level(&self, m: usize, thrust_n: f32) -> u16 {
        let t = libm::sqrtf(thrust_n / K_F) / self.v();
        if !(t >= 0.0) {
            return IDLE_LEVEL;
        }
        let th = &self.theta[m];
        let top = self.l_top[m];
        let k_end = usize::from(top.div_ceil(KNOT_STEP)).min(KNOTS - 1);
        let mut l = f32::from(top);
        if t < th[0] {
            l = 0.0;
        } else {
            for k in 0..k_end {
                if t <= th[k + 1] {
                    l = (k as f32 + (t - th[k]) / (th[k + 1] - th[k])) * f32::from(KNOT_STEP);
                    break;
                }
            }
        }
        let l = libm::roundf(l);
        if !(l >= 0.0) {
            return IDLE_LEVEL;
        }
        (l.min(f32::from(top)) as u16).clamp(IDLE_LEVEL, top)
    }
}

impl Allocator for MapAllocator {
    fn allocate(&mut self, demand: &ThrustTorque) -> Allocation {
        let (thrusts, mut saturation) = mix(self.t_lo, self.t_hi(), demand);
        let mut level = [IDLE_LEVEL; 4];
        for m in 0..4 {
            level[m] = self.level(m, thrusts[m]);
            saturation.thrust_high |= level[m] > self.l_cov[m];
        }
        if self.plateau != 0 {
            saturation.thrust_high = true;
            saturation.roll = true;
            saturation.pitch = true;
        }
        Allocation {
            levels: MotorLevels { level },
            saturation,
        }
    }

    fn observe(&mut self, obs: &MotorObs) {
        let dt_s = self.last_t_us.map_or(0.0, |t| obs.t_us.saturating_sub(t) as f32 * 1e-6);
        self.last_t_us = Some(obs.t_us);
        if let Some(v) = obs.pack_v
            && v.is_finite()
        {
            self.vbar += dt_s / (dt_s + V_TAU_S) * (v - self.vbar);
        }
        let target = self.t_hi_target();
        self.t_hi = if target <= self.t_hi { target } else { target.min(self.t_hi * (1.0 + T_HI_RISE_PER_S * dt_s)) };
        if !obs.armed {
            self.flagged = 0;
            self.plateau = 0;
            return;
        }
        self.plateau = 0;
        for m in 0..4 {
            if let Some(w) = obs.plateau[m]
                && w.is_finite()
                && w > 0.0
            {
                self.plateau |= 1 << m;
            }
        }
        self.flagged |= self.plateau;
    }
}

/// The allocator at boot: `MOT_MAP` (0 learned, 1 card), how the learner started from the saved map, and the learner
/// (before any update). The text says what was chosen; `true` when it is a warning (a learned map wanted and not used).
pub fn select(mot_map: i32, start: Start, l: &Learner) -> (MapAllocator, &'static str, bool) {
    if mot_map == 1 {
        return (MapAllocator::card(), "ALC card map (MOT_MAP 1)", false);
    }
    match start {
        Start::Prior => (MapAllocator::card(), "ALC no saved map: card map", true),
        Start::Ignored(_) => (MapAllocator::card(), "ALC saved map unusable: card map", true),
        Start::Saved(_) => {
            let theta = core::array::from_fn(|m| *l.theta(m));
            let covered = core::array::from_fn(|m| core::array::from_fn(|k| l.covered(m, k)));
            let fault = core::array::from_fn(|m| l.fault(m));
            match MapAllocator::learned(&theta, &covered, &fault, l.prior()) {
                Ok(a) => (a, "ALC learned map", false),
                Err("motor fault") => (MapAllocator::card(), "ALC learned map: motor fault, card map", true),
                Err("no coverage") => (MapAllocator::card(), "ALC learned map: no coverage, card map", true),
                Err(_) => (MapAllocator::card(), "ALC learned map not usable: card map", true),
            }
        }
    }
}

/// The plant's level-to-speed map, rad/s: linear from (LEVEL_MIN, SPEED_AT_LEVEL_MIN) to (LEVEL_MAX,
/// MAX_ROTOR_SPEED).
fn speed(level: u16) -> f32 {
    speed_f(f32::from(level))
}

fn speed_f(level: f32) -> f32 {
    let span = (level - f32::from(LEVEL_MIN)) / (f32::from(LEVEL_MAX) - f32::from(LEVEL_MIN));
    SPEED_AT_LEVEL_MIN + span * (MAX_ROTOR_SPEED - SPEED_AT_LEVEL_MIN)
}

/// [IDLE_LEVEL, LEVEL_MAX]. A NaN thrust gives IDLE_LEVEL.
fn level(thrust_n: f32) -> u16 {
    let w = libm::sqrtf(thrust_n / K_F);
    let span = (w - SPEED_AT_LEVEL_MIN) / (MAX_ROTOR_SPEED - SPEED_AT_LEVEL_MIN);
    let l =
        libm::roundf(f32::from(LEVEL_MIN) + span * (f32::from(LEVEL_MAX) - f32::from(LEVEL_MIN)));
    // The card's build.rs fails unless IDLE_LEVEL <= LEVEL_MAX, so clamp cannot panic.
    (l as u16).clamp(IDLE_LEVEL, LEVEL_MAX)
}

/// The largest s in [0, cap] with lo <= base_i + s * delta_i <= hi on every line; 0 when no s fits (then nothing of
/// delta is applied).
fn largest_fit(base: &[f32; 4], delta: &[f32; 4], lo: f32, hi: f32, cap: f32) -> f32 {
    let (mut s_min, mut s_max) = (0.0f32, cap);
    for (&b, &dl) in base.iter().zip(delta) {
        if dl > 0.0 {
            s_min = s_min.max((lo - b) / dl);
            s_max = s_max.min((hi - b) / dl);
        } else if dl < 0.0 {
            s_min = s_min.max((hi - b) / dl);
            s_max = s_max.min((lo - b) / dl);
        } else if b < lo || b > hi {
            return 0.0;
        }
    }
    if s_min <= s_max { s_max } else { 0.0 }
}

fn largest(v: &[f32; 4]) -> f32 {
    v.iter().fold(f32::NEG_INFINITY, |m, &x| m.max(x))
}

fn smallest(v: &[f32; 4]) -> f32 {
    v.iter().fold(f32::INFINITY, |m, &x| m.min(x))
}

#[cfg(test)]
mod tests {
    use super::*;
    use fw_core::calib::GRAVITY_MSS;
    use marv_card::{MASS, ROTORS};

    const NO_FLAGS: Saturation = Saturation {
        roll: false,
        pitch: false,
        yaw: false,
        thrust_low: false,
        thrust_high: false,
    };

    fn demand(thrust_n: f32, torque_nm: [f32; 3]) -> ThrustTorque {
        ThrustTorque {
            thrust_n,
            torque_nm,
        }
    }

    #[test]
    fn allocator_zero_throttle_is_idle_on_all_four() {
        let out = CardAllocator::new().allocate(&demand(0.0, [0.0; 3]));
        assert_eq!(out.levels.level, [IDLE_LEVEL; 4]);
        let want = Saturation {
            roll: true,
            pitch: true,
            yaw: true,
            thrust_low: true,
            thrust_high: false,
        };
        assert_eq!(out.saturation, want);
        let out = CardAllocator::new().allocate(&demand(0.0, [5.0, -5.0, 5.0]));
        assert_eq!(out.levels.level, [IDLE_LEVEL; 4]);
        assert_eq!(out.saturation, want);
    }

    #[test]
    fn allocator_signs_follow_the_conventions() {
        let mut alloc = CardAllocator::new();
        let hover = MASS * GRAVITY_MSS;
        let base = alloc.allocate(&demand(hover, [0.0; 3]));
        assert_eq!(base.saturation, NO_FLAGS);
        let w = libm::sqrtf(hover / (4.0 * K_F));
        let want = f32::from(LEVEL_MIN)
            + (w - SPEED_AT_LEVEL_MIN) / (MAX_ROTOR_SPEED - SPEED_AT_LEVEL_MIN)
                * (f32::from(LEVEL_MAX) - f32::from(LEVEL_MIN));
        for l in base.levels.level {
            assert!((f32::from(l) - want).abs() <= 1.0, "{l} vs {want}");
        }
        let lv = base.levels.level;
        assert!(
            lv.iter().max().unwrap() - lv.iter().min().unwrap() <= 1,
            "{lv:?}"
        );

        let small = 0.01;
        for (axis, up) in [(0, [2, 3]), (1, [0, 2]), (2, [0, 3])] {
            for sign in [1.0f32, -1.0] {
                let mut t = [0.0; 3];
                t[axis] = sign * small;
                let out = alloc.allocate(&demand(hover, t));
                assert_eq!(out.saturation, NO_FLAGS, "axis {axis} sign {sign}");
                for line in 0..4 {
                    let rises = up.contains(&line) == (sign > 0.0);
                    let (now, was) = (out.levels.level[line], base.levels.level[line]);
                    assert!(
                        if rises { now > was } else { now < was },
                        "axis {axis} sign {sign} line {line}: {now} vs {was}"
                    );
                }
            }
        }
    }

    #[test]
    fn allocator_gives_up_yaw_first() {
        let mut alloc = CardAllocator::new();
        let hover = MASS * GRAVITY_MSS;
        let (tx, tz) = (0.1, 10.0);
        let d = demand(hover, [tx, 0.0, tz]);
        let (u, sat) = alloc.thrusts(&d);
        assert!(sat.yaw && !sat.roll && !sat.pitch, "{sat:?}");
        let roll: f32 = ROTORS
            .iter()
            .zip(u)
            .map(|(r, t)| -r.position_m[1] * t)
            .sum();
        let pitch: f32 = ROTORS.iter().zip(u).map(|(r, t)| r.position_m[0] * t).sum();
        assert!((roll - tx).abs() < 1e-4, "roll {roll}");
        assert!(pitch.abs() < 1e-4, "pitch {pitch}");
        for t in u {
            assert!(t >= alloc.t_lo && t <= alloc.t_hi, "{u:?}");
        }
        for l in alloc.allocate(&d).levels.level {
            assert!((IDLE_LEVEL..=LEVEL_MAX).contains(&l));
        }
        let out = alloc.allocate(&demand(8.0 * alloc.t_hi, [0.0; 3]));
        assert!(out.saturation.thrust_high, "{:?}", out.saturation);
        assert_eq!(out.levels.level, [LEVEL_MAX; 4]);
    }

    fn obs(t_us: u64, armed: bool, pack_v: Option<f32>, plateau: [Option<f32>; 4]) -> MotorObs {
        MotorObs { t_us, armed, pack_v, plateau }
    }

    /// A learned map: the prior times 0.95, knots 1..=7 covered on every line.
    fn learned_map() -> ([[f32; KNOTS]; 4], [[bool; KNOTS]; 4]) {
        let p = Prior::card();
        let theta = [p.0.map(|t| 0.95 * t); 4];
        let covered = [core::array::from_fn(|k| (1..=7).contains(&k)); 4];
        (theta, covered)
    }

    fn sweep() -> impl Iterator<Item = ThrustTorque> {
        let hover = MASS * GRAVITY_MSS;
        (0..=60).flat_map(move |i| {
            let c = hover * i as f32 / 15.0;
            [[0.0, 0.0, 0.0], [0.3, -0.2, 0.05], [-1.0, 0.5, -0.2], [0.05, 0.05, 2.0]].map(|t| demand(c, t))
        })
    }

    #[test]
    fn map_allocator_on_the_card_line_matches_card_allocator() {
        let p = Prior(card_theta());
        let all = [[true; KNOTS]; 4];
        let mut learned = MapAllocator::learned(&[card_theta(); 4], &all, &[false; 4], &p).unwrap();
        let mut card_map = MapAllocator::card();
        let mut card = CardAllocator::new();
        for (i, d) in sweep().enumerate() {
            let want = card.allocate(&d);
            for a in [&mut learned, &mut card_map] {
                a.observe(&obs(i as u64 * 1250, true, None, [None; 4]));
                let got = a.allocate(&d);
                assert_eq!(got.saturation, want.saturation, "{d:?}");
                for (g, w) in got.levels.level.iter().zip(want.levels.level) {
                    assert!(g.abs_diff(w) <= 1, "{d:?}: {:?} vs {:?}", got.levels, want.levels);
                }
            }
        }
    }

    #[test]
    fn invariant_1_levels_stay_in_idle_to_l_top_and_nan_gives_idle() {
        let (theta, covered) = learned_map();
        let mut a = MapAllocator::learned(&theta, &covered, &[false; 4], &Prior::card()).unwrap();
        let (cov, top) = a.levels();
        assert_eq!(cov, [875; 4]);
        assert_eq!(top, [1025; 4]);
        let mut seed = 0x1234_5678u32;
        let mut rnd = || {
            seed ^= seed << 13;
            seed ^= seed >> 17;
            seed ^= seed << 5;
            seed as f32 / u32::MAX as f32
        };
        for i in 0..20_000u64 {
            let v = 12.0 + 6.0 * rnd();
            a.observe(&obs(i * 1250, true, Some(v), [None; 4]));
            let d = demand(80.0 * rnd() - 10.0, [4.0 * rnd() - 2.0, 4.0 * rnd() - 2.0, 4.0 * rnd() - 2.0]);
            for (m, l) in a.allocate(&d).levels.level.into_iter().enumerate() {
                assert!((IDLE_LEVEL..=top[m]).contains(&l) && top[m] <= LEVEL_MAX, "{d:?} {l}");
            }
        }
        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            let out = a.allocate(&demand(bad, [bad; 3]));
            for (m, l) in out.levels.level.into_iter().enumerate() {
                assert!((IDLE_LEVEL..=top[m]).contains(&l), "{bad} {l}");
            }
            assert_eq!(a.level(0, f32::NAN), IDLE_LEVEL);
        }
        for m in 0..4 {
            assert_eq!(a.level(m, f32::NAN), IDLE_LEVEL);
        }
    }

    #[test]
    fn invariant_2_the_inversion_is_monotone_and_a_bad_map_is_refused() {
        let (theta, covered) = learned_map();
        let a = MapAllocator::learned(&theta, &covered, &[false; 4], &Prior::card()).unwrap();
        let mut last = 0;
        for i in 0..=4000 {
            let l = a.level(1, i as f32 * 0.002);
            assert!(l >= last, "{i}: {l} < {last}");
            last = l;
        }
        assert_eq!(last, 1025);
        // Ratio continuation: uncovered knots follow r = 0.95 (held outside the covered range).
        for k in 0..KNOTS {
            assert!((a.theta(2)[k] - 0.95 * Prior::card().0[k]).abs() < 1e-4, "knot {k}");
        }
        // Negatives: a covered dip, a NaN knot, a fault, no coverage.
        let mut dip = theta;
        dip[2][5] = dip[2][4];
        assert_eq!(MapAllocator::learned(&dip, &covered, &[false; 4], &Prior::card()).err(), Some("map not rising"));
        let mut nan = theta;
        nan[3][3] = f32::NAN;
        assert_eq!(MapAllocator::learned(&nan, &covered, &[false; 4], &Prior::card()).err(), Some("knot out of range"));
        assert_eq!(
            MapAllocator::learned(&theta, &covered, &[false, true, false, false], &Prior::card()).err(),
            Some("motor fault")
        );
        let mut none = covered;
        none[0] = [false; KNOTS];
        assert_eq!(MapAllocator::learned(&theta, &none, &[false; 4], &Prior::card()).err(), Some("no coverage"));
        // Above the covered range the top stops at the first knot that does not rise.
        let mut flat = Prior::card();
        flat.0[8] = flat.0[7];
        let b = MapAllocator::learned(&theta, &covered, &[false; 4], &flat).unwrap();
        assert_eq!(b.levels().1, [875; 4]);
    }

    #[test]
    fn invariant_3_the_map_does_not_change_across_arms_or_plateaus() {
        let (theta, covered) = learned_map();
        let mut a = MapAllocator::learned(&theta, &covered, &[false; 4], &Prior::card()).unwrap();
        let frozen = a.theta;
        let hover = MASS * GRAVITY_MSS;
        for arm in 0..2u64 {
            for i in 0..2000u64 {
                let t = (arm * 10_000 + i) * 1250;
                let p = if i > 1000 { [Some(900.0), None, None, None] } else { [None; 4] };
                a.observe(&obs(t, i < 1900, Some(16.0), p));
                a.allocate(&demand(2.0 * hover, [0.1, 0.0, 0.0]));
            }
        }
        assert_eq!(a.theta, frozen);
        assert_eq!(a.levels(), ([875; 4], [1025; 4]));
    }

    #[test]
    fn t_hi_follows_vbar_falling_at_once_and_rising_at_most_2_percent_per_s() {
        let (theta, covered) = learned_map();
        let mut a = MapAllocator::learned(&theta, &covered, &[false; 4], &Prior::card()).unwrap();
        let t0 = a.t_hi();
        let w = V_DEFAULT * 0.95 * (Prior::card().0[8] * 0.8 + Prior::card().0[9] * 0.2);
        assert!((t0 - K_F * w * w).abs() < 1e-3 * t0, "{t0}");
        let mut prev = t0;
        for i in 0..4000u64 {
            a.observe(&obs(i * 1250, true, Some(16.6), [None; 4]));
            let h = a.t_hi();
            assert!(h <= prev * (1.0 + T_HI_RISE_PER_S * 1250e-6) + 1e-6, "{i}: {h} {prev}");
            prev = h;
        }
        assert!(prev > t0 * 1.09 && prev < t0 * 1.11, "5 s at 2 %/s: {prev} vs {t0}");
        for i in 4000..12_000u64 {
            a.observe(&obs(i * 1250, true, Some(14.0), [None; 4]));
            let h = a.t_hi();
            assert!(h <= prev * (1.0 + T_HI_RISE_PER_S * 1250e-6) + 1e-6 && h <= a.t_hi_target() + 1e-6, "{i}");
            prev = h;
        }
        let w = 14.0 * 0.95 * (Prior::card().0[8] * 0.8 + Prior::card().0[9] * 0.2);
        assert!((prev - K_F * w * w).abs() < 0.01 * prev, "{prev}");
        // A stale voltage holds V̄.
        let v = a.vbar();
        a.observe(&obs(20_000_000, true, None, [None; 4]));
        assert_eq!(a.vbar(), v);
    }

    #[test]
    fn invariant_8_the_plateau_flags_follow_the_learner_and_clear_at_disarm() {
        let (theta, covered) = learned_map();
        let mut a = MapAllocator::learned(&theta, &covered, &[false; 4], &Prior::card()).unwrap();
        let hover = MASS * GRAVITY_MSS;
        a.observe(&obs(0, true, None, [None; 4]));
        let free = a.t_hi();
        assert_eq!(a.allocate(&demand(hover, [0.0; 3])).saturation, NO_FLAGS);
        a.observe(&obs(1250, true, None, [None, Some(1000.0), None, None]));
        assert_eq!(a.t_hi(), free, "no cut of T_hi");
        let s = a.allocate(&demand(hover, [0.0; 3])).saturation;
        assert!(s.thrust_high && s.roll && s.pitch && !s.yaw, "{s:?}");
        assert_eq!(a.plateau(), 0b0010);
        // No latch: the flags drop with the learner's flag, the log field remembers the lines until disarm.
        a.observe(&obs(2500, true, None, [None, None, Some(990.0), None]));
        assert_eq!(a.plateau(), 0b0100);
        a.observe(&obs(3750, true, None, [None; 4]));
        assert_eq!(a.plateau(), 0);
        assert_eq!(a.allocate(&demand(hover, [0.0; 3])).saturation, NO_FLAGS);
        assert_eq!(a.latched(), 0b0110);
        assert_eq!(a.t_hi(), free);
        // Disarm clears both, even with a plateau input present.
        a.observe(&obs(5000, true, None, [None, Some(500.0), None, None]));
        a.observe(&obs(6250, false, None, [None, Some(500.0), None, None]));
        assert_eq!((a.plateau(), a.latched()), (0, 0));
        assert_eq!(a.allocate(&demand(hover, [0.0; 3])).saturation, NO_FLAGS);
        // Negative: eRPM None (no plateau input) never raises a flag.
        let mut b = MapAllocator::learned(&theta, &covered, &[false; 4], &Prior::card()).unwrap();
        for i in 0..100 {
            b.observe(&obs(i * 1250, true, None, [None; 4]));
            assert_eq!(b.allocate(&demand(hover, [0.0; 3])).saturation, NO_FLAGS);
        }
        assert_eq!(b.t_hi(), free);
    }

    /// Invariant I-a (amendment 2026-11-29): over random sequences of pack volts, arming and plateau inputs, T_hi and
    /// the levels with the plateau inputs are bit-identical to the same sequence without them; the flags only add.
    #[test]
    fn invariant_i_a_plateau_inputs_never_change_t_hi_or_levels() {
        let (theta, covered) = learned_map();
        let mut x = 0x9E37_79B9_7F4A_7C15u64;
        let mut rnd = move || {
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            (x >> 40) as f32 / (1u64 << 24) as f32
        };
        let hover = MASS * GRAVITY_MSS;
        let mut plateaus = 0;
        for _ in 0..20 {
            let mut with = MapAllocator::learned(&theta, &covered, &[false; 4], &Prior::card()).unwrap();
            let mut without = with;
            for i in 0..2000u64 {
                let v = if rnd() < 0.1 { None } else { Some(13.0 + 4.0 * rnd()) };
                let armed = rnd() < 0.97;
                let p: [Option<f32>; 4] = core::array::from_fn(|_| (rnd() < 0.2).then(|| 200.0 + 1500.0 * rnd()));
                plateaus += p.iter().flatten().count();
                with.observe(&obs(i * 1250, armed, v, p));
                without.observe(&obs(i * 1250, armed, v, [None; 4]));
                assert_eq!(with.t_hi().to_bits(), without.t_hi().to_bits(), "step {i}");
                let d = demand(hover * (0.2 + 2.0 * rnd()), [0.3 * (rnd() - 0.5), 0.3 * (rnd() - 0.5), 0.05 * (rnd() - 0.5)]);
                let (yw, yo) = (with.allocate(&d), without.allocate(&d));
                assert_eq!(yw.levels.level, yo.levels.level, "step {i}");
                let (sw, so) = (yw.saturation, yo.saturation);
                assert!(sw.thrust_high >= so.thrust_high && sw.roll >= so.roll && sw.pitch >= so.pitch, "step {i}");
                assert_eq!((sw.thrust_low, sw.yaw), (so.thrust_low, so.yaw), "step {i}");
            }
        }
        assert!(plateaus > 1000, "the fixture feeds plateau inputs ({plateaus})");
    }

    #[test]
    fn the_extension_band_sets_thrust_high_only() {
        let (theta, covered) = learned_map();
        let mut a = MapAllocator::learned(&theta, &covered, &[false; 4], &Prior::card()).unwrap();
        let w = V_DEFAULT * 0.95 * (Prior::card().0[7] * 0.6 + Prior::card().0[8] * 0.4);
        let s = a.allocate(&demand(4.0 * K_F * w * w, [0.0; 3]));
        assert!(s.levels.level.iter().all(|&l| l > 875 && l <= 1025), "{:?}", s.levels);
        assert!(s.saturation.thrust_high && !s.saturation.roll && !s.saturation.pitch, "{:?}", s.saturation);
    }

    #[test]
    fn invariant_5_a_bad_map_gives_the_card_on_all_four_with_a_text() {
        use crate::learn_store::{self, half, Saved, VERSION};
        let prior = Prior::card();
        let good = || {
            let mut s = Saved { version: VERSION, card: learn_store::card_hash(), kf: K_F, ..Saved::NONE };
            for m in 0..4 {
                for k in 1..=7 {
                    s.set_knot(m, k, half(0.95 * prior.0[k], 400.0, prior.0[k]));
                }
            }
            s
        };
        let pick = |s: &Saved, mot_map: i32| {
            let mut l = Learner::new(prior, K_F, MASS * GRAVITY_MSS);
            let start = learn_store::start(&mut l, s);
            select(mot_map, start, &l)
        };
        let (a, text, warn) = pick(&good(), 0);
        assert_eq!((a.source(), warn), (MapSource::Learned, false), "{text}");
        assert_eq!(a.levels().0, [875; 4]);
        let (a, _, warn) = pick(&good(), 1);
        assert_eq!((a.source(), warn), (MapSource::Card, false));
        let (a, _, warn) = pick(&Saved::NONE, 0);
        assert_eq!((a.source(), warn), (MapSource::Card, true));
        let mut form = good();
        form.set_knot(0, 3, 0x1000);
        let mut fault = good();
        for k in 1..=7 {
            fault.set_knot(2, k, half(0.7 * prior.0[k], 400.0, prior.0[k]));
        }
        let mut thin = good();
        for k in 1..=7 {
            thin.set_knot(1, k, half(0.95 * prior.0[k], 100.0, prior.0[k]));
        }
        let bad = [
            Saved { version: VERSION + 1, ..good() },
            Saved { card: learn_store::card_hash() ^ 1, ..good() },
            form,
            Saved { kf: 2.0 * K_F, ..good() },
            fault,
            thin,
        ];
        for (i, s) in bad.iter().enumerate() {
            let (a, text, warn) = pick(s, 0);
            assert_eq!((a.source(), warn), (MapSource::Card, true), "case {i}: {text}");
            assert!(text.starts_with("ALC") && text.ends_with("card map"), "{text}");
            assert_eq!(a.levels(), ([LEVEL_MAX; 4], [LEVEL_MAX; 4]));
        }
    }
}
