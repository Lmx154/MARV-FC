use crate::motor_learn::{
    CARD_LINE_V, CLAMP_HI_RATIO, CLAMP_LO_RATIO, KF_BOUND_FRAC, KNOT_STEP, KNOTS, Learner, LiveMap, PRIOR_KNEE_LEVEL, Prior, VENDOR_SPEED_RADS,
    VENDOR_V, W_COVERED_COUNT,
};

pub const VERSION: i32 = 1;

pub const COVERAGE_UNIT_COUNT: f32 = 25.0;
const COUNT_MAX: f32 = 255.0;

pub const COVERED_COUNT: i32 = 8;

pub fn pack(theta_rads_per_v: f32, w_count: f32) -> i32 {
    let centi = (theta_rads_per_v * 100.0 + 0.5).clamp(1.0, 65_535.0) as u32;
    let count = (w_count / COVERAGE_UNIT_COUNT).clamp(0.0, COUNT_MAX) as u32;
    (centi | count << 16) as i32
}

const _: () = assert!(W_COVERED_COUNT == COVERED_COUNT as f32 * COVERAGE_UNIT_COUNT, "covered must be a whole count");
const _: () = assert!(COUNT_MAX * COVERAGE_UNIT_COUNT > crate::motor_learn::W_CAP_COUNT, "the readout count range must cover W_CAP");

pub const PAIRS: usize = KNOTS.div_ceil(2);

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Knot {
    pub theta_rads_per_v: f32,
    pub w_count: f32,
}

const CODE_MAX: f32 = 4095.0;
const HALF_COUNT_MAX: f32 = 15.0;

pub fn half(theta_rads_per_v: f32, w_count: f32, prior_rads_per_v: f32) -> u16 {
    let f = (theta_rads_per_v / prior_rads_per_v - CLAMP_LO_RATIO) / (CLAMP_HI_RATIO - CLAMP_LO_RATIO);
    let code = (f * (CODE_MAX - 1.0) + 1.5).clamp(1.0, CODE_MAX) as u16;
    let count = (w_count / W_COVERED_COUNT).clamp(0.0, HALF_COUNT_MAX) as u16;
    code | count << 12
}

pub fn unhalf(h: u16, prior_rads_per_v: f32) -> Option<Knot> {
    let code = h & 0x0FFF;
    if code == 0 {
        return None;
    }
    let f = f32::from(code - 1) / (CODE_MAX - 1.0);
    Some(Knot { theta_rads_per_v: prior_rads_per_v * (CLAMP_LO_RATIO + f * (CLAMP_HI_RATIO - CLAMP_LO_RATIO)), w_count: f32::from(h >> 12) * W_COVERED_COUNT })
}

pub fn half_covered(h: u16) -> bool {
    h & 0x0FFF != 0 && h >> 12 >= 1
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Saved {
    pub version: i32,
    pub card: i32,
    pub kf_n_per_rads2: f32,
    pub pairs: [[i32; PAIRS]; 4],
}

impl Saved {
    pub const NONE: Saved = Saved { version: 0, card: 0, kf_n_per_rads2: 0.0, pairs: [[0; PAIRS]; 4] };

    pub fn knot(&self, m: usize, k: usize) -> u16 {
        let word = self.pairs.get(m).and_then(|r| r.get(k / 2)).map_or(0, |&v| v as u32);
        if k >= KNOTS { 0 } else { (word >> (16 * (k % 2))) as u16 }
    }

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

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Start {
    Prior,
    Saved(usize),
    Ignored(&'static str),
}

pub fn card_kf_n_per_rads2() -> f32 {
    marv_card::K_F
}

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
    for v in [MAX_ROTOR_SPEED, SPEED_AT_LEVEL_MIN, K_F, MASS, CARD_LINE_V, VENDOR_SPEED_RADS, VENDOR_V, CLAMP_LO_RATIO, CLAMP_HI_RATIO, KF_BOUND_FRAC]
    {
        feed(&v.to_bits().to_le_bytes());
    }
    let folded = ((h >> 24) ^ h) & 0x00FF_FFFF;
    if folded == 0 { 1 } else { folded as i32 }
}

pub fn unpack(v: i32) -> Option<Knot> {
    let u = v as u32;
    let centi = u & 0xFFFF;
    if u >> 24 != 0 || centi == 0 {
        return None;
    }
    Some(Knot { theta_rads_per_v: centi as f32 * 0.01, w_count: ((u >> 16) & 0xFF) as f32 * COVERAGE_UNIT_COUNT })
}

pub fn covered(v: i32) -> bool {
    unpack(v).is_some() && (v >> 16) & 0xFF >= COVERED_COUNT
}

pub fn check(s: &Saved, prior: &Prior, kf_card_n_per_rads2: f32) -> Result<bool, &'static str> {
    if *s == Saved::NONE {
        return Ok(false);
    }
    if s.version != VERSION {
        return Err("schema version");
    }
    if s.card != card_hash() {
        return Err("card changed");
    }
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
    let (lo, hi) = (kf_card_n_per_rads2 * (1.0 - KF_BOUND_FRAC), kf_card_n_per_rads2 * (1.0 + KF_BOUND_FRAC));
    if s.kf_n_per_rads2 != 0.0 && !(s.kf_n_per_rads2 >= lo && s.kf_n_per_rads2 <= hi) {
        return Err("KF out of range");
    }
    Ok(true)
}

pub fn start(l: &mut Learner, s: &Saved) -> Start {
    match check(s, l.prior(), l.kf_card_n_per_rads2()) {
        Ok(false) => Start::Prior,
        Err(why) => Start::Ignored(why),
        Ok(true) => {
            let prior = *l.prior();
            let mut n = 0;
            for m in 0..4 {
                for (k, &p) in prior.theta_rads_per_v.iter().enumerate() {
                    if let Some(Knot { theta_rads_per_v: theta, w_count: w }) = unhalf(s.knot(m, k), p) {
                        l.start_knot(m, k, theta, w);
                        n += 1;
                    }
                }
            }
            if s.kf_n_per_rads2 != 0.0 {
                l.start_kf(s.kf_n_per_rads2);
            }
            Start::Saved(n)
        }
    }
}

pub fn merge(stored: &Saved, live: &LiveMap, prior: &Prior, kf_card_n_per_rads2: f32) -> (Saved, usize) {
    let base = if check(stored, prior, kf_card_n_per_rads2) == Ok(true) { stored.pairs } else { Saved::NONE.pairs };
    let mut out = Saved { version: VERSION, card: card_hash(), kf_n_per_rads2: live.kf_n_per_rads2, pairs: base };
    let mut n = 0;
    for (m, (thetas, ws)) in live.theta_rads_per_v.iter().zip(live.w_count.iter()).enumerate() {
        for (k, ((&theta, &w), &p)) in thetas.iter().zip(ws.iter()).zip(prior.theta_rads_per_v.iter()).enumerate() {
            if w >= W_COVERED_COUNT {
                out.set_knot(m, k, half(theta, w, p));
                n += 1;
            }
        }
    }
    (out, n)
}

pub fn saved_knot(s: &Saved, prior: &Prior, m: usize, k: usize) -> i32 {
    prior.theta_rads_per_v.get(k).and_then(|&p| unhalf(s.knot(m, k), p)).map_or(0, |Knot { theta_rads_per_v: theta, w_count: w }| pack(theta, w))
}

pub fn live_knot(live: &LiveMap, m: usize, k: usize) -> i32 {
    match (live.theta_rads_per_v.get(m).and_then(|r| r.get(k)), live.w_count.get(m).and_then(|r| r.get(k))) {
        (Some(&theta), Some(&w)) => pack(theta, w),
        _ => 0,
    }
}

pub fn prior_knot(prior: &Prior, k: usize) -> i32 {
    prior.theta_rads_per_v.get(k).map_or(0, |&p| pack(p, 0.0))
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refusal {
    Armed,
    NoMap,
    Bad,
    Busy,
}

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
    Ok(merge(stored, live, &Prior::card(), card_kf_n_per_rads2()))
}

pub fn status(s: &Saved, prior: &Prior) -> i32 {
    match check(s, prior, card_kf_n_per_rads2()) {
        Ok(false) => 0,
        Ok(true) => 1,
        Err("schema version") => 2,
        Err("card changed") => 3,
        Err("knot out of range") => 4,
        Err(_) => 5,
    }
}

pub fn read(index: usize, armed: bool, stored: &Saved, live: Option<&LiveMap>) -> Result<i32, Refusal> {
    if armed {
        return Err(Refusal::Armed);
    }
    let prior = Prior::card();
    let n = 4 * KNOTS;
    let usable = || status(stored, &prior) == 1;
    match index {
        i if i < n => live.map(|l| live_knot(l, i / KNOTS, i % KNOTS)).ok_or(Refusal::NoMap),
        68 => live.map(|l| l.kf_n_per_rads2.to_bits() as i32).ok_or(Refusal::NoMap),
        i if (100..100 + n).contains(&i) => {
            Ok(if usable() { saved_knot(stored, &prior, (i - 100) / KNOTS, (i - 100) % KNOTS) } else { 0 })
        }
        168 => Ok(stored.kf_n_per_rads2.to_bits() as i32),
        169 => Ok(status(stored, &prior)),
        i if (200..200 + KNOTS).contains(&i) => Ok(prior_knot(&prior, i - 200)),
        217 => Ok(card_kf_n_per_rads2().to_bits() as i32),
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

    fn fly(l: &mut Learner, t0: u64, level: u16, ratio: f32, n: u32) -> u64 {
        let p = Learner::new(Prior::card(), 1.0, 1.0);
        let mut t = t0;
        for _ in 0..n {
            t += 5_000;
            let w = ratio * p.predict_rads(0, level, 15.0);
            l.update(&Inputs {
                t_us: t,
                cmd: [level; 4],
                omega_rads: [w; 4],
                omega_t_us: [t; 4],
                new_omega: [true; 4],
                pack_v: 15.0,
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
        let Knot { theta_rads_per_v: theta, w_count: w } = unpack(v).unwrap();
        assert!((theta - 62.53).abs() < 1e-4);
        assert_eq!(w, 4400.0);
        assert!(covered(pack(50.0, 200.0)));
        assert!(!covered(pack(50.0, 199.9)));
        assert!(!covered(0));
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
            let Knot { theta_rads_per_v: theta, w_count: w } = unhalf(half(r * p, 4421.0, p), p).unwrap();
            assert!((theta / (r * p) - 1.0).abs() < 6e-5, "{r}: {theta}");
            assert_eq!(w, 3000.0, "count saturates at 15 x 200");
        }
        assert!(half_covered(half(p, 200.0, p)));
        assert!(!half_covered(half(p, 199.0, p)));
        assert_eq!(unhalf(half(p, 199.0, p), p).unwrap().w_count, 0.0);
        assert_ne!(half(0.0, 0.0, p), 0, "never the nothing-saved value");
        assert_eq!(unhalf(0, p), None);
        assert_eq!(unhalf(0x5000, p), None, "a count without a code");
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
            assert!((b.theta_rads_per_v(m)[6] / a.theta_rads_per_v(m)[6] - 1.0).abs() < 1e-4);
            assert_eq!(b.weights_count(m)[6], (a.weights_count(m)[6] / 200.0).floor() * 200.0, "count of 200 samples");
            assert_eq!(b.theta_rads_per_v(m)[3], b.prior().theta_rads_per_v[3], "unsaved knots stay at the prior");
            assert!(!b.covered(m, 3));
        }
        assert_eq!(b.kf_hat_n_per_rads2(), a.kf_hat_n_per_rads2());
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
            (Saved { kf_n_per_rads2: KF * 1.2, ..good }, "KF out of range"),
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
        let mut a = learner();
        fly(&mut a, 0, 750, 1.05, 600);
        let stored = saved_of(&a);
        let mut b = learner();
        start(&mut b, &stored);
        let t = fly(&mut b, 0, 500, 0.95, 600);
        fly(&mut b, t, 1000, 1.1, 52);
        let live = b.live_map();
        let prior = *b.prior();
        assert!(live.w_count[0][8] > 0.0 && live.w_count[0][8] < W_COVERED_COUNT && live.theta_rads_per_v[0][8] != prior.theta_rads_per_v[8]);
        let (new, n) = merge(&stored, &live, &prior, KF);
        assert_eq!(n, 8, "knots 4 and 6 of four motors");
        for m in 0..4 {
            let Knot { theta_rads_per_v: t4, w_count: w4 } = unhalf(new.knot(m, 4), prior.theta_rads_per_v[4]).unwrap();
            assert!((t4 / b.theta_rads_per_v(m)[4] - 1.0).abs() < 1e-4, "newly covered: replaced");
            assert_eq!(w4, (b.weights_count(m)[4] / 200.0).floor() * 200.0);
            assert_eq!(new.knot(m, 6), stored.knot(m, 6), "kept: covered from the saved count, re-encoded exactly");
            assert_eq!(new.knot(m, 8), 0, "touched but not covered: stays unsaved (the prior)");
            assert_eq!(new.knot(m, 0), 0);
            assert_eq!(saved_knot(&new, &prior, m, 8), 0);
            assert!(covered(saved_knot(&new, &prior, m, 4)));
        }
        assert_eq!(new.kf_n_per_rads2, live.kf_n_per_rads2);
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
        assert_eq!(plan_write(false, false, false, &stored, None), Ok((Saved::NONE, 0)));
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
        assert_eq!(r(6, false, &stored, Some(&live)), Ok(pack(live.theta_rads_per_v[0][6], live.w_count[0][6])));
        assert_eq!(r(68, false, &stored, Some(&live)), Ok(live.kf_n_per_rads2.to_bits() as i32));
        let saved6 = r(100 + 6, false, &stored, None).unwrap();
        assert!(covered(saved6));
        assert!((unpack(saved6).unwrap().theta_rads_per_v / live.theta_rads_per_v[0][6] - 1.0).abs() < 2e-4);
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
        assert!((unpack(v).unwrap().theta_rads_per_v - p.theta_rads_per_v[4]).abs() <= 0.005 + 1e-4);
        assert_eq!(prior_knot(&p, KNOTS), 0);
    }

    #[test]
    fn half_word_code_spans_the_band_and_saturates() {
        let p = 60.0;
        assert_eq!(half(CLAMP_LO_RATIO * p, 0.0, p), 1, "band floor is code 1");
        assert_eq!(half(CLAMP_HI_RATIO * p, 0.0, p), 4095, "band ceiling is code 4095");
        assert_eq!(half(0.0, 0.0, p), 1, "below the band: code 1, never 0");
        assert_eq!(half(1e9, 1e9, p), 0xFFFF, "above the band and over count: 4095 and 15");
        assert_eq!(half(p, 1e9, p) >> 12, 15);
        assert_eq!(half(p, 0.0, p) >> 12, 0);
        let Knot { theta_rads_per_v: lo, .. } = unhalf(1, p).unwrap();
        let Knot { theta_rads_per_v: hi, .. } = unhalf(4095, p).unwrap();
        assert!((lo / (CLAMP_LO_RATIO * p) - 1.0).abs() < 1e-6 && (hi / (CLAMP_HI_RATIO * p) - 1.0).abs() < 1e-6);
    }

    #[test]
    fn knots_outside_the_map_read_zero_and_set_nothing() {
        let mut s = Saved::NONE;
        s.set_knot(4, 0, 0xFFFF);
        s.set_knot(0, KNOTS, 0xFFFF);
        assert_eq!(s, Saved::NONE);
        assert_eq!((s.knot(4, 0), s.knot(0, KNOTS)), (0, 0));
    }

    #[test]
    fn the_unused_high_half_of_the_last_pair_makes_the_map_unusable() {
        let mut a = learner();
        fly(&mut a, 0, 750, 1.05, 600);
        let good = saved_of(&a);
        assert_eq!(check(&good, a.prior(), KF), Ok(true));
        let mut bad = good;
        bad.pairs[0][PAIRS - 1] |= 1 << 16;
        assert_eq!(check(&bad, a.prior(), KF), Err("knot out of range"));
        let mut bad = good;
        bad.pairs[3][PAIRS - 1] |= i32::MIN;
        assert_eq!(check(&bad, a.prior(), KF), Err("knot out of range"));
    }

    #[test]
    fn a_saved_kf_of_zero_keeps_the_cards() {
        let mut a = learner();
        fly(&mut a, 0, 750, 1.05, 600);
        let s = Saved { kf_n_per_rads2: 0.0, ..saved_of(&a) };
        let mut b = learner();
        assert_eq!(start(&mut b, &s), Start::Saved(4));
        assert_eq!(b.kf_hat_n_per_rads2(), learner().kf_hat_n_per_rads2());
    }

    #[test]
    fn status_codes_follow_the_check() {
        let mut a = learner();
        fly(&mut a, 0, 750, 1.05, 600);
        let good = saved_of(&a);
        let p = Prior::card();
        assert_eq!(status(&Saved::NONE, &p), 0);
        assert_eq!(status(&good, &p), 1);
        assert_eq!(status(&Saved { version: 2, ..good }, &p), 2);
        assert_eq!(status(&Saved { card: good.card ^ 1, ..good }, &p), 3);
        let mut s = good;
        s.set_knot(2, 6, 0x3000);
        assert_eq!(status(&s, &p), 4);
        assert_eq!(status(&Saved { kf_n_per_rads2: card_kf_n_per_rads2() * 1.2, ..good }, &p), 5);
    }

    #[test]
    fn read_indices_end_where_the_station_map_says() {
        let mut l = learner();
        fly(&mut l, 0, 750, 1.05, 600);
        let live = l.live_map();
        let (stored, _) = merge(&Saved::NONE, &live, l.prior(), KF);
        let r = |i| read(i, false, &stored, Some(&live));
        assert_eq!(r(0), Ok(pack(live.theta_rads_per_v[0][0], live.w_count[0][0])));
        assert_eq!(r(67), Ok(pack(live.theta_rads_per_v[3][16], live.w_count[3][16])));
        assert_eq!(r(68), Ok(live.kf_n_per_rads2.to_bits() as i32));
        assert_eq!(r(69), Err(Refusal::Bad));
        assert_eq!(r(99), Err(Refusal::Bad));
        assert_eq!(r(100), Ok(saved_knot(&stored, l.prior(), 0, 0)));
        assert_eq!(r(100 + 3 * 17 + 6), Ok(saved_knot(&stored, l.prior(), 3, 6)));
        assert_ne!(r(100 + 3 * 17 + 6), Ok(0));
        assert_eq!(r(167), Ok(saved_knot(&stored, l.prior(), 3, 16)));
        assert_eq!(r(168), Ok(stored.kf_n_per_rads2.to_bits() as i32));
        assert_eq!(r(170), Err(Refusal::Bad));
        assert_eq!(r(199), Err(Refusal::Bad));
        assert_eq!(r(200), Ok(prior_knot(l.prior(), 0)));
        assert_eq!(r(216), Ok(prior_knot(l.prior(), 16)));
        assert_eq!(r(217), Ok(card_kf_n_per_rads2().to_bits() as i32));
    }

    #[test]
    fn an_uncovered_live_knot_keeps_the_saved_value() {
        let mut a = learner();
        fly(&mut a, 0, 750, 1.05, 600);
        let stored = saved_of(&a);
        let mut fresh = learner();
        fly(&mut fresh, 0, 500, 0.95, 600);
        let live = fresh.live_map();
        assert!(live.w_count[0][6] < W_COVERED_COUNT);
        let (new, n) = merge(&stored, &live, fresh.prior(), KF);
        assert_eq!(n, 4);
        for m in 0..4 {
            assert_eq!(new.knot(m, 6), stored.knot(m, 6));
            assert_ne!(new.knot(m, 4), 0);
        }
    }
}
