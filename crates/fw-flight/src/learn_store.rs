//! The learned motor map's saved form (design `perf-learn-20261127` M5; the format is decided in `docs/motor-learn.md`).
//!
//! The owner saves the map on landing; at boot the saved map is the shadow learner's starting point and nothing else
//! (the allocator does not read it). Per motor 17 knots, two per `I32` parameter `LRN_Mm_Pj` (knot 2j in bits 0-15,
//! knot 2j+1 in bits 16-31; the high half of `P8` is unused, 0): the table holds at most 169 parameters, one per knot
//! does not fit. A knot's half-word ([`half`]): bits 0-11 theta as a fraction of the learner's band
//! [`CLAMP_LO`, `CLAMP_HI`] x the card prior (1..=4095; 0 = nothing saved: the prior), bits 12-15 the coverage count
//! floor(weight / `W_COVERED`), at most 15 (at least 1 = covered). Plus `LRN_KF` (0 = the card's K_F), the schema
//! version `LRN_VER` (0 = no map) and `LRN_CARD`, a 24-bit hash of the card and learner constants the prior and its band
//! are built from.
//!
//! Pure; core 0 only (in flash: core 1 calls only `motor_learn`).

use crate::motor_learn::{
    CARD_LINE_V, CLAMP_HI, CLAMP_LO, KF_BOUND, KNOT_STEP, KNOTS, Learner, LiveMap, PRIOR_KNEE_LEVEL, Prior, VENDOR_SPEED,
    VENDOR_V, W_COVERED,
};

/// The schema version this firmware writes and accepts.
pub const VERSION: i32 = 1;

/// The station's readout form ([`pack`]): one coverage count is this many samples of weight.
pub const COUNT_UNIT: f32 = 25.0;
/// The largest readout count (8 bits): 255 x 25 = 6375 samples, above `W_CAP`.
const COUNT_MAX: f32 = 255.0;

/// A readout knot ([`pack`]) at this count or more is covered (`W_COVERED` / `COUNT_UNIT` = 8).
pub const COVERED_COUNT: i32 = 8;

/// A knot in the station's readout form (`COMMAND_ACK.result_param2` of `learn` read, `docs/motor-learn.md`): theta in
/// units of 0.01 rad/s per volt, rounded, at least 1, in bits 0-15, the coverage count floor(weight / `COUNT_UNIT`), at
/// most 255, in bits 16-23. Never 0, the "nothing" value.
pub fn pack(theta: f32, w: f32) -> i32 {
    let centi = (theta * 100.0 + 0.5).max(1.0).min(65_535.0) as u32;
    let count = (w / COUNT_UNIT).max(0.0).min(COUNT_MAX) as u32;
    (centi | count << 16) as i32
}

const _: () = assert!(W_COVERED == COVERED_COUNT as f32 * COUNT_UNIT, "covered must be a whole count");

/// Parameters per motor: two knots each.
pub const PAIRS: usize = KNOTS.div_ceil(2);

/// The largest theta code of a half-word (12 bits); 0 is "nothing saved".
const CODE_MAX: f32 = 4095.0;
/// The largest coverage count of a half-word (4 bits), in units of `W_COVERED`: 15 x 200 = 3000 samples restored.
const HALF_COUNT_MAX: f32 = 15.0;

/// Knot `theta` (rad/s per volt) of weight `w` against its card prior `prior` as a saved half-word (never 0).
pub fn half(theta: f32, w: f32, prior: f32) -> u16 {
    let f = (theta / prior - CLAMP_LO) / (CLAMP_HI - CLAMP_LO);
    let code = (f * (CODE_MAX - 1.0) + 1.5).max(1.0).min(CODE_MAX) as u16;
    let count = (w / W_COVERED).max(0.0).min(HALF_COUNT_MAX) as u16;
    code | count << 12
}

/// A saved half-word: (theta, weight); `None` for nothing saved (code 0).
pub fn unhalf(h: u16, prior: f32) -> Option<(f32, f32)> {
    let code = h & 0x0FFF;
    if code == 0 {
        return None;
    }
    let f = f32::from(code - 1) / (CODE_MAX - 1.0);
    Some((prior * (CLAMP_LO + f * (CLAMP_HI - CLAMP_LO)), f32::from(h >> 12) * W_COVERED))
}

/// A saved half-word is covered (a code and a count of at least 1).
pub fn half_covered(h: u16) -> bool {
    h & 0x0FFF != 0 && h >> 12 >= 1
}

/// The saved map as the parameters hold it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Saved {
    /// `LRN_VER`: 0 none, else the schema version.
    pub version: i32,
    /// `LRN_CARD`: [`card_hash`] of the firmware that saved it.
    pub card: i32,
    /// `LRN_KF`, N/(rad/s)^2; 0 = the card's.
    pub kf: f32,
    /// `LRN_Mm_Pj` by motor (DShot line) and pair; 0 = nothing saved.
    pub pairs: [[i32; PAIRS]; 4],
}

impl Saved {
    /// Nothing saved: every parameter at its default.
    pub const NONE: Saved = Saved { version: 0, card: 0, kf: 0.0, pairs: [[0; PAIRS]; 4] };

    /// Knot `k` of motor `m` as its half-word (0 outside the map).
    pub fn knot(&self, m: usize, k: usize) -> u16 {
        let word = self.pairs.get(m).and_then(|r| r.get(k / 2)).map_or(0, |&v| v as u32);
        if k >= KNOTS { 0 } else { (word >> (16 * (k % 2))) as u16 }
    }

    /// Sets knot `k` of motor `m` to the half-word `h` (ignored outside the map).
    pub fn set_knot(&mut self, m: usize, k: usize, h: u16) {
        if k >= KNOTS {
            return;
        }
        if let Some(v) = self.pairs.get_mut(m).and_then(|r| r.get_mut(k / 2)) {
            let shift = 16 * (k % 2);
            *v = ((*v as u32 & !(0xFFFF << shift)) | u32::from(h) << shift) as i32;
        }
    }
}

/// How the learner started.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Start {
    /// No saved map: the card prior.
    Prior,
    /// From the saved map, with this many saved knots.
    Saved(usize),
    /// The saved map was not used (the card prior instead), for this reason.
    Ignored(&'static str),
}

/// The card's K_F, N/(rad/s)^2 (the K_F shadow's bound is around it).
pub fn card_kf() -> f32 {
    marv_card::K_F
}

/// FNV-1a, 32 bits, then folded to 24 bits (exact as the f32 of a PARM record); never 0.
pub fn card_hash() -> i32 {
    use marv_card::{K_F, LEVEL_MAX, LEVEL_MIN, MASS, MAX_ROTOR_SPEED, SPEED_AT_LEVEL_MIN};
    let mut h: u32 = 0x811C_9DC5;
    let mut feed = |bytes: &[u8]| {
        for &b in bytes {
            h ^= u32::from(b);
            h = h.wrapping_mul(0x0100_0193);
        }
    };
    for v in [LEVEL_MIN, LEVEL_MAX, PRIOR_KNEE_LEVEL, KNOT_STEP, KNOTS as u16] {
        feed(&v.to_le_bytes());
    }
    for v in [MAX_ROTOR_SPEED, SPEED_AT_LEVEL_MIN, K_F, MASS, CARD_LINE_V, VENDOR_SPEED, VENDOR_V, CLAMP_LO, CLAMP_HI, KF_BOUND]
    {
        feed(&v.to_bits().to_le_bytes());
    }
    let folded = ((h >> 24) ^ h) & 0x00FF_FFFF;
    if folded == 0 { 1 } else { folded as i32 }
}

/// A saved knot: (theta rad/s per volt, weight in samples); `None` for 0 (nothing saved) and for a value outside the
/// form (bits above 23, or theta 0).
pub fn unpack(v: i32) -> Option<(f32, f32)> {
    let u = v as u32;
    let centi = u & 0xFFFF;
    if u >> 24 != 0 || centi == 0 {
        return None;
    }
    Some((centi as f32 * 0.01, ((u >> 16) & 0xFF) as f32 * COUNT_UNIT))
}

/// The knot is covered (count at least [`COVERED_COUNT`]).
pub fn covered(v: i32) -> bool {
    unpack(v).is_some() && (v >> 16) & 0xFF >= COVERED_COUNT
}

/// Checks `s` against this firmware: `Ok(false)` nothing saved, `Ok(true)` a usable map, `Err` why it is not.
pub fn check(s: &Saved, prior: &Prior, kf_card: f32) -> Result<bool, &'static str> {
    if *s == Saved::NONE {
        return Ok(false);
    }
    if s.version != VERSION {
        return Err("schema version");
    }
    if s.card != card_hash() {
        return Err("card changed");
    }
    // A code inside the band by construction; a count without a code, or anything in the unused half, is not the form.
    let _ = prior;
    for (m, row) in s.pairs.iter().enumerate() {
        for k in 0..KNOTS {
            let h = s.knot(m, k);
            if h & 0x0FFF == 0 && h != 0 {
                return Err("knot out of range");
            }
        }
        if row.last().is_some_and(|&v| KNOTS % 2 == 1 && (v as u32) >> 16 != 0) {
            return Err("knot out of range");
        }
    }
    let (lo, hi) = (kf_card * (1.0 - KF_BOUND), kf_card * (1.0 + KF_BOUND));
    if s.kf != 0.0 && !(s.kf >= lo && s.kf <= hi) {
        return Err("KF out of range");
    }
    Ok(true)
}

/// Starts `l` (just built on the card prior) from the saved map `s`: each saved knot's theta and weight (coverage from
/// the saved count), the saved K_F; nothing changes when there is no usable map.
pub fn start(l: &mut Learner, s: &Saved) -> Start {
    match check(s, l.prior(), l.kf_card()) {
        Ok(false) => Start::Prior,
        Err(why) => Start::Ignored(why),
        Ok(true) => {
            let prior = *l.prior();
            let mut n = 0;
            for m in 0..4 {
                for (k, &p) in prior.0.iter().enumerate() {
                    if let Some((theta, w)) = unhalf(s.knot(m, k), p) {
                        l.start_knot(m, k, theta, w);
                        n += 1;
                    }
                }
            }
            if s.kf != 0.0 {
                l.start_kf(s.kf);
            }
            Start::Saved(n)
        }
    }
}

/// What a save writes: the stored map (only when it is usable, else nothing) with every knot the live map covers
/// replaced by the live one (an uncovered live knot keeps the saved value or the prior), the live K_F, this version and
/// card hash. Returns it and the number of knots replaced.
pub fn merge(stored: &Saved, live: &LiveMap, prior: &Prior, kf_card: f32) -> (Saved, usize) {
    let base = if check(stored, prior, kf_card) == Ok(true) { stored.pairs } else { Saved::NONE.pairs };
    let mut out = Saved { version: VERSION, card: card_hash(), kf: live.kf, pairs: base };
    let mut n = 0;
    for (m, (thetas, ws)) in live.theta.iter().zip(live.w.iter()).enumerate() {
        for (k, ((&theta, &w), &p)) in thetas.iter().zip(ws.iter()).zip(prior.0.iter()).enumerate() {
            if w >= W_COVERED {
                out.set_knot(m, k, half(theta, w, p));
                n += 1;
            }
        }
    }
    (out, n)
}

/// Knot `k` of motor `m` of a saved map in the readout form ([`pack`]); 0 when nothing is saved there.
pub fn saved_knot(s: &Saved, prior: &Prior, m: usize, k: usize) -> i32 {
    prior.0.get(k).and_then(|&p| unhalf(s.knot(m, k), p)).map_or(0, |(theta, w)| pack(theta, w))
}

/// Knot `k` of motor `m` of the live map in the readout form ([`pack`]); 0 outside the map.
pub fn live_knot(live: &LiveMap, m: usize, k: usize) -> i32 {
    match (live.theta.get(m).and_then(|r| r.get(k)), live.w.get(m).and_then(|r| r.get(k))) {
        (Some(&theta), Some(&w)) => pack(theta, w),
        _ => 0,
    }
}

/// The card prior's knot `k` in the readout form (count 0), for the station's comparison; 0 outside the map.
pub fn prior_knot(prior: &Prior, k: usize) -> i32 {
    prior.0.get(k).map_or(0, |&p| pack(p, 0.0))
}

/// Why a station `learn` command is refused (the board's `result_param2` codes 1-4, `docs/motor-learn.md`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refusal {
    /// Armed, flight throttles sent or a motor-test spin: code 1.
    Armed,
    /// No live map from the flight core yet: code 2.
    NoMap,
    /// Unknown operation or index: code 3.
    Bad,
    /// An action (a calibration, a save) is running: code 4.
    Busy,
}

/// What a save (`save`) or a clear writes, before the flash save: refused while `armed`, then while `busy`, a save
/// without a live map; else the map to put in the parameters and the knots replaced.
pub fn plan_write(save: bool, armed: bool, busy: bool, stored: &Saved, live: Option<&LiveMap>) -> Result<(Saved, usize), Refusal> {
    if armed {
        return Err(Refusal::Armed);
    }
    if busy {
        return Err(Refusal::Busy);
    }
    if !save {
        return Ok((Saved::NONE, 0));
    }
    let live = live.ok_or(Refusal::NoMap)?;
    Ok(merge(stored, live, &Prior::card(), card_kf()))
}

/// The stored map's state for the station: 0 nothing saved, 1 usable, 2 schema version, 3 card changed, 4 a knot out of
/// the form, 5 K_F out of range.
pub fn status(s: &Saved, prior: &Prior) -> i32 {
    match check(s, prior, card_kf()) {
        Ok(false) => 0,
        Ok(true) => 1,
        Err("schema version") => 2,
        Err("card changed") => 3,
        Err("knot out of range") => 4,
        Err(_) => 5,
    }
}

/// One station read (refused while `armed`): 0..=67 live knot m*17+k, 68 live K_F (f32 bits), 100..=167 saved knot (0:
/// nothing saved there, or the stored map not usable), 168 saved `LRN_KF` (f32 bits; 0 the card's), 169 the stored map's
/// [`status`], 200..=216 the card prior's knot k (count 0), 217 the card's K_F (f32 bits), 218 [`card_hash`]. Knots in
/// the readout form ([`pack`]).
pub fn read(index: usize, armed: bool, stored: &Saved, live: Option<&LiveMap>) -> Result<i32, Refusal> {
    if armed {
        return Err(Refusal::Armed);
    }
    let prior = Prior::card();
    let n = 4 * KNOTS;
    let usable = || status(stored, &prior) == 1;
    match index {
        i if i < n => live.map(|l| live_knot(l, i / KNOTS, i % KNOTS)).ok_or(Refusal::NoMap),
        68 => live.map(|l| l.kf.to_bits() as i32).ok_or(Refusal::NoMap),
        i if (100..100 + n).contains(&i) => {
            Ok(if usable() { saved_knot(stored, &prior, (i - 100) / KNOTS, (i - 100) % KNOTS) } else { 0 })
        }
        168 => Ok(stored.kf.to_bits() as i32),
        169 => Ok(status(stored, &prior)),
        i if (200..200 + KNOTS).contains(&i) => Ok(prior_knot(&prior, i - 200)),
        217 => Ok(card_kf().to_bits() as i32),
        218 => Ok(card_hash()),
        _ => Err(Refusal::Bad),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motor_learn::Inputs;

    const KF: f32 = 4.04e-6;

    fn learner() -> Learner {
        Learner::new(Prior::card(), KF, 8.966)
    }

    /// Learns all four lines at `level` with eRPM `ratio` x the prior for `n` 5 ms calls from `t0`; returns the next time.
    fn fly(l: &mut Learner, t0: u64, level: u16, ratio: f32, n: u32) -> u64 {
        let p = Learner::new(Prior::card(), 1.0, 1.0);
        let mut t = t0;
        for _ in 0..n {
            t += 5_000;
            let w = ratio * p.predict(0, level, 15.0);
            l.update(&Inputs {
                t_us: t,
                cmd: [level; 4],
                omega: [w; 4],
                omega_t_us: [t; 4],
                new_omega: [true; 4],
                volts: 15.0,
                volts_valid: true,
                lifted: true,
                blind: false,
                touchdown: false,
                hover_ok: true,
            });
        }
        t
    }

    #[test]
    fn pack_round_trips_theta_and_coverage() {
        let v = pack(62.525, 4421.3);
        assert_eq!(v, 6253 | 176 << 16);
        assert!(v < 1 << 24);
        let (theta, w) = unpack(v).unwrap();
        assert!((theta - 62.53).abs() < 1e-4);
        assert_eq!(w, 4400.0);
        // Coverage survives exactly: 200 samples is 8 counts, 199.9 is 7.
        assert!(covered(pack(50.0, 200.0)));
        assert!(!covered(pack(50.0, 199.9)));
        assert!(!covered(0));
        // Saturated count, never 0, malformed values refused.
        assert_eq!(pack(50.0, 1e9) >> 16, 255);
        assert_ne!(pack(0.0, 0.0), 0);
        assert_eq!(unpack(0), None);
        assert_eq!(unpack(1 << 24 | 5000), None);
        assert_eq!(unpack(-1), None);
        assert_eq!(unpack(8 << 16), None, "theta 0");
    }

    #[test]
    fn half_words_round_trip_and_pair_up() {
        let p = 60.0;
        for r in [0.7f32, 0.85, 1.0, 1.0421, 1.15] {
            let (theta, w) = unhalf(half(r * p, 4421.0, p), p).unwrap();
            assert!((theta / (r * p) - 1.0).abs() < 6e-5, "{r}: {theta}");
            assert_eq!(w, 3000.0, "count saturates at 15 x 200");
        }
        // Coverage survives: 200 samples is count 1 (covered), 199 is 0 (a value, not covered).
        assert!(half_covered(half(p, 200.0, p)));
        assert!(!half_covered(half(p, 199.0, p)));
        assert_eq!(unhalf(half(p, 199.0, p), p).unwrap().1, 0.0);
        assert_ne!(half(0.0, 0.0, p), 0, "never the nothing-saved value");
        assert_eq!(unhalf(0, p), None);
        assert_eq!(unhalf(0x5000, p), None, "a count without a code");
        // Two knots per parameter; the sign bit is used.
        let mut s = Saved::NONE;
        s.set_knot(1, 4, 0xF123);
        s.set_knot(1, 5, 0xFABC);
        s.set_knot(1, 16, 0x1001);
        s.set_knot(1, 17, 0xFFFF);
        assert_eq!(s.pairs[1][2], 0xFABC_F123_u32 as i32);
        assert_eq!(s.pairs[1][8], 0x1001);
        assert_eq!((s.knot(1, 4), s.knot(1, 5), s.knot(1, 16), s.knot(1, 17)), (0xF123, 0xFABC, 0x1001, 0));
        s.set_knot(1, 4, 0);
        assert_eq!(s.pairs[1][2], 0xFABC_0000_u32 as i32);
    }

    #[test]
    fn card_hash_is_stable_nonzero_and_24_bits() {
        let h = card_hash();
        assert_eq!(h, card_hash());
        assert!(h > 0 && h < 1 << 24);
    }

    fn saved_of(l: &Learner) -> Saved {
        merge(&Saved::NONE, &l.live_map(), l.prior(), KF).0
    }

    #[test]
    fn boot_from_a_saved_map_restores_knots_coverage_and_kf() {
        let mut a = learner();
        fly(&mut a, 0, 750, 1.05, 600);
        let s = saved_of(&a);
        assert_eq!(s.version, VERSION);
        assert_eq!(s.card, card_hash());
        let mut b = learner();
        assert_eq!(start(&mut b, &s), Start::Saved(4), "level 750 is knot 6: one covered knot per motor");
        for m in 0..4 {
            assert!(b.covered(m, 6), "coverage from the saved count");
            assert!((b.theta(m)[6] / a.theta(m)[6] - 1.0).abs() < 1e-4);
            assert_eq!(b.weights(m)[6], (a.weights(m)[6] / 200.0).floor() * 200.0, "count of 200 samples");
            assert_eq!(b.theta(m)[3], b.prior().0[3], "unsaved knots stay at the prior");
            assert!(!b.covered(m, 3));
        }
        assert_eq!(b.kf_hat(), a.kf_hat());
    }

    #[test]
    fn boot_without_a_saved_map_is_the_card_prior() {
        let mut l = learner();
        assert_eq!(start(&mut l, &Saved::NONE), Start::Prior);
        assert_eq!(l.live_map(), learner().live_map());
    }

    #[test]
    fn boot_with_a_mismatched_map_ignores_it() {
        let mut a = learner();
        fly(&mut a, 0, 750, 1.05, 600);
        let good = saved_of(&a);
        let cases: [(Saved, &str); 5] = [
            (Saved { version: 2, ..good }, "schema version"),
            (Saved { version: 0, ..good }, "schema version"),
            (Saved { card: good.card ^ 1, ..good }, "card changed"),
            (Saved { kf: KF * 1.2, ..good }, "KF out of range"),
            (
                {
                    let mut s = good;
                    s.set_knot(2, 6, 0x3000);
                    s
                },
                "knot out of range",
            ),
        ];
        for (s, why) in cases {
            let mut l = learner();
            assert_eq!(start(&mut l, &s), Start::Ignored(why));
            assert_eq!(l.live_map(), learner().live_map(), "{why}: the card prior");
        }
    }

    #[test]
    fn a_save_merges_only_covered_knots() {
        // Saved: knot 6 covered at 1.05 x prior.
        let mut a = learner();
        fly(&mut a, 0, 750, 1.05, 600);
        let stored = saved_of(&a);
        // Next flight, started from it: knot 4 (level 500) covered at 0.95 x, knot 8 (level 1000) touched but not
        // covered (40 samples), knot 6 not flown.
        let mut b = learner();
        start(&mut b, &stored);
        let t = fly(&mut b, 0, 500, 0.95, 600);
        fly(&mut b, t, 1000, 1.1, 52);
        let live = b.live_map();
        let prior = *b.prior();
        assert!(live.w[0][8] > 0.0 && live.w[0][8] < W_COVERED && live.theta[0][8] != prior.0[8]);
        let (new, n) = merge(&stored, &live, &prior, KF);
        assert_eq!(n, 8, "knots 4 and 6 of four motors");
        for m in 0..4 {
            let (t4, w4) = unhalf(new.knot(m, 4), prior.0[4]).unwrap();
            assert!((t4 / b.theta(m)[4] - 1.0).abs() < 1e-4, "newly covered: replaced");
            assert_eq!(w4, (b.weights(m)[4] / 200.0).floor() * 200.0);
            assert_eq!(new.knot(m, 6), stored.knot(m, 6), "kept: covered from the saved count, re-encoded exactly");
            assert_eq!(new.knot(m, 8), 0, "touched but not covered: stays unsaved (the prior)");
            assert_eq!(new.knot(m, 0), 0);
            assert_eq!(saved_knot(&new, &prior, m, 8), 0);
            assert!(covered(saved_knot(&new, &prior, m, 4)));
        }
        assert_eq!(new.kf, live.kf);
        // An unusable stored map is not carried into a save.
        let stale = Saved { card: stored.card ^ 1, ..stored };
        let mut fresh = learner();
        fly(&mut fresh, 0, 500, 0.95, 600);
        let (only_new, _) = merge(&stale, &fresh.live_map(), &prior, KF);
        assert_eq!(only_new.knot(0, 6), 0, "stale knot dropped");
        assert_ne!(only_new.knot(0, 4), 0);
        assert_eq!(only_new.card, card_hash());
    }

    #[test]
    fn save_and_clear_are_refused_while_armed_or_busy_and_save_needs_a_live_map() {
        let mut l = learner();
        fly(&mut l, 0, 750, 1.05, 600);
        let live = l.live_map();
        let stored = merge(&Saved::NONE, &live, l.prior(), KF).0;
        for save in [true, false] {
            assert_eq!(plan_write(save, true, false, &stored, Some(&live)), Err(Refusal::Armed));
            assert_eq!(plan_write(save, true, true, &stored, None), Err(Refusal::Armed), "armed first");
            assert_eq!(plan_write(save, false, true, &stored, Some(&live)), Err(Refusal::Busy));
        }
        assert_eq!(plan_write(true, false, false, &stored, None), Err(Refusal::NoMap));
        // Clear: every parameter to its default (nothing saved), also without a live map.
        assert_eq!(plan_write(false, false, false, &stored, None), Ok((Saved::NONE, 0)));
        // Save: the merge.
        assert_eq!(plan_write(true, false, false, &Saved::NONE, Some(&live)), Ok(merge(&Saved::NONE, &live, l.prior(), KF)));
    }

    #[test]
    fn reads_give_live_saved_prior_and_status_and_are_refused_while_armed() {
        let mut l = learner();
        fly(&mut l, 0, 750, 1.05, 600);
        let live = l.live_map();
        let (stored, _) = merge(&Saved::NONE, &live, l.prior(), KF);
        let r = |i, armed, s: &Saved, live: Option<&LiveMap>| read(i, armed, s, live);
        assert_eq!(r(6, true, &stored, Some(&live)), Err(Refusal::Armed));
        assert_eq!(r(6, false, &stored, None), Err(Refusal::NoMap));
        assert_eq!(r(6, false, &stored, Some(&live)), Ok(pack(live.theta[0][6], live.w[0][6])));
        assert_eq!(r(68, false, &stored, Some(&live)), Ok(live.kf.to_bits() as i32));
        let saved6 = r(100 + 6, false, &stored, None).unwrap();
        assert!(covered(saved6));
        assert!((unpack(saved6).unwrap().0 / live.theta[0][6] - 1.0).abs() < 2e-4);
        assert_eq!(r(100 + 3, false, &stored, None), Ok(0), "nothing saved there");
        assert_eq!(r(169, false, &stored, None), Ok(1));
        assert_eq!(r(169, false, &Saved::NONE, None), Ok(0));
        let stale = Saved { card: stored.card ^ 1, ..stored };
        assert_eq!(r(169, false, &stale, None), Ok(3));
        assert_eq!(r(100 + 6, false, &stale, None), Ok(0), "an unusable map reads as nothing saved");
        assert_eq!(r(204, false, &stored, None), Ok(prior_knot(l.prior(), 4)));
        assert_eq!(r(218, false, &stored, None), Ok(card_hash()));
        assert_eq!(r(219, false, &stored, None), Err(Refusal::Bad));
        assert_eq!(r(80, false, &stored, Some(&live)), Err(Refusal::Bad));
    }

    #[test]
    fn prior_knot_is_the_prior_with_count_0() {
        let p = Prior::card();
        let v = prior_knot(&p, 4);
        assert_eq!(v >> 16, 0);
        assert!((unpack(v).unwrap().0 - p.0[4]).abs() <= 0.005 + 1e-4);
        assert_eq!(prior_knot(&p, KNOTS), 0);
    }
}
