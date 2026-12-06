#![allow(clippy::indexing_slicing, reason = "fixed-size arrays; every index is bounded by KNOTS, 4 or HIST")]

pub const KNOTS: usize = 17;
pub const KNOT_STEP: u16 = 125;
pub const LEVEL_TOP: u16 = 2000;
pub const CARD_LINE_V: f32 = 15.4;
pub const VENDOR_SPEED_RADS: f32 = 2126.0;
pub const VENDOR_V: f32 = 16.8;
pub const PRIOR_KNEE_LEVEL: u16 = 615;
pub const ESC_HZ: f32 = 201.0;
pub const W_CAP_COUNT: f32 = 30.0 * ESC_HZ;
pub const W_COVERED_COUNT: f32 = 200.0;
pub const ERPM_FRESH_US: u64 = 10_000;
pub const STEADY_BAND: u16 = 20;
pub const STEADY_US: u64 = 60_000;
pub const MIN_RATIO: f32 = 0.5;
pub const MAX_RATIO: f32 = 1.5;
pub const CLAMP_LO_RATIO: f32 = 0.7;
pub const CLAMP_HI_RATIO: f32 = 1.15;
pub const FAULT_FRAC: f32 = 0.15;
pub const PLATEAU_SHORT_FRAC: f32 = 0.08;
pub const PLATEAU_US: u64 = 100_000;
pub const KF_TAU_S: f32 = 10.0;
pub const KF_BOUND_FRAC: f32 = 0.12;

const HIST: usize = 128;

const _: () = assert!((KNOTS as u16 - 1) * KNOT_STEP == LEVEL_TOP, "the knots span the command levels 0 to LEVEL_TOP");
const _: () = assert!(W_COVERED_COUNT >= 0.99 * ESC_HZ && W_COVERED_COUNT <= 1.01 * ESC_HZ, "a covered knot is one second of ESC samples");

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LiveMap {
    pub theta_rads_per_v: [[f32; KNOTS]; 4],
    pub w_count: [[f32; KNOTS]; 4],
    pub kf_n_per_rads2: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Prior {
    pub theta_rads_per_v: [f32; KNOTS],
}

impl Prior {
    pub fn from_line(a_rads: f32, b_rads: f32) -> Prior {
        let mut k = [0.0; KNOTS];
        for (i, v) in k.iter_mut().enumerate() {
            let level = (i as u16 * KNOT_STEP) as f32;
            let line = (a_rads + b_rads * level) / CARD_LINE_V;
            *v = if (i as u16 * KNOT_STEP) <= PRIOR_KNEE_LEVEL {
                line
            } else {
                line.min(VENDOR_SPEED_RADS / VENDOR_V)
            };
        }
        Prior { theta_rads_per_v: k }
    }

    pub fn card() -> Prior {
        use marv_card::{LEVEL_MAX, LEVEL_MIN, MAX_ROTOR_SPEED, SPEED_AT_LEVEL_MIN};
        let (l0, l1) = (f32::from(LEVEL_MIN), f32::from(LEVEL_MAX));
        let b = (MAX_ROTOR_SPEED - SPEED_AT_LEVEL_MIN) / (l1 - l0);
        Prior::from_line(SPEED_AT_LEVEL_MIN - b * l0, b)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HatWeight {
    pub knot: usize,
    pub weight_frac: f32,
}

pub fn hat(level: u16) -> HatWeight {
    let l = level.min(LEVEL_TOP);
    let k = usize::from(l / KNOT_STEP).min(KNOTS - 2);
    HatWeight { knot: k, weight_frac: (f32::from(l) - (k as u16 * KNOT_STEP) as f32) / f32::from(KNOT_STEP) }
}

#[derive(Clone, Copy, Debug)]
pub struct Inputs {
    pub t_us: u64,
    pub cmd: [u16; 4],
    pub omega_rads: [f32; 4],
    pub omega_t_us: [u64; 4],
    pub new_omega: [bool; 4],
    pub pack_v: f32,
    pub volts_valid: bool,
    pub lifted: bool,
    pub blind: bool,
    pub touchdown: bool,
    pub hover_ok: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlateauEvent {
    pub motor: usize,
    pub t_us: u64,
    pub level: u16,
    pub omega_rads: f32,
    pub predicted_rads: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LearnSample {
    pub predicted_rads: f32,
    pub measured_rads: f32,
}

#[derive(Clone, Copy, Debug)]
struct Motor {
    theta: [f32; KNOTS],
    w: [f32; KNOTS],
    short_since: Option<u64>,
    plateau: bool,
    last_predicted_measured_rads: LearnSample,
}

#[derive(Clone, Debug)]
pub struct Learner {
    prior: Prior,
    m: [Motor; 4],
    hist_t: [u64; HIST],
    hist_c: [[u16; 4]; HIST],
    hist_n: usize,
    hist_head: usize,
    kf_card: f32,
    mg_n: f32,
    kf_hat: f32,
    last_t_us: Option<u64>,
    pub learned: [u32; 4],
}

impl Learner {
    pub fn new(prior: Prior, kf_card_n_per_rads2: f32, mg_n: f32) -> Learner {
        let m = Motor {
            theta: prior.theta_rads_per_v,
            w: [0.0; KNOTS],
            short_since: None,
            plateau: false,
            last_predicted_measured_rads: LearnSample { predicted_rads: 0.0, measured_rads: 0.0 },
        };
        Learner {
            prior,
            m: [m; 4],
            hist_t: [0; HIST],
            hist_c: [[0; 4]; HIST],
            hist_n: 0,
            hist_head: 0,
            kf_card: kf_card_n_per_rads2,
            mg_n,
            kf_hat: kf_card_n_per_rads2,
            last_t_us: None,
            learned: [0; 4],
        }
    }

    pub fn prior(&self) -> &Prior {
        &self.prior
    }

    pub fn theta_rads_per_v(&self, m: usize) -> &[f32; KNOTS] {
        &self.m[m].theta
    }

    pub fn weights_count(&self, m: usize) -> &[f32; KNOTS] {
        &self.m[m].w
    }

    pub fn theta_at_rads_per_v(&self, m: usize, level: u16) -> f32 {
        let HatWeight { knot: k, weight_frac: a } = hat(level);
        let t = &self.m[m].theta;
        (1.0 - a) * t[k] + a * t[k + 1]
    }

    pub fn predict_rads(&self, m: usize, level: u16, volts_v: f32) -> f32 {
        volts_v * self.theta_at_rads_per_v(m, level)
    }

    pub fn covered(&self, m: usize, k: usize) -> bool {
        self.m[m].w[k] >= W_COVERED_COUNT
    }

    pub fn level_covered(&self, m: usize, level: u16) -> bool {
        let HatWeight { knot: k, weight_frac: a } = hat(level);
        self.covered(m, k) && (a <= 0.0 || self.covered(m, k + 1))
    }

    pub fn plateau(&self, m: usize) -> bool {
        self.m[m].plateau
    }

    pub fn last_sample(&self, m: usize) -> LearnSample {
        self.m[m].last_predicted_measured_rads
    }

    pub fn highest_covered_level(&self, m: usize) -> Option<u16> {
        (0..KNOTS).rev().find(|&k| self.covered(m, k)).map(|k| k as u16 * KNOT_STEP)
    }

    pub fn kf_hat_n_per_rads2(&self) -> f32 {
        self.kf_hat
    }

    pub fn live_map(&self) -> LiveMap {
        LiveMap { theta_rads_per_v: self.m.map(|mo| mo.theta), w_count: self.m.map(|mo| mo.w), kf_n_per_rads2: self.kf_hat }
    }

    pub fn start_knot(&mut self, m: usize, k: usize, theta_rads_per_v: f32, w_count: f32) {
        self.m[m].theta[k] = theta_rads_per_v;
        self.m[m].w[k] = w_count;
    }

    pub fn start_kf(&mut self, kf_n_per_rads2: f32) {
        self.kf_hat = kf_n_per_rads2;
    }

    pub fn kf_card_n_per_rads2(&self) -> f32 {
        self.kf_card
    }

    pub fn fault(&self, m: usize) -> bool {
        let (mut sum, mut n) = (0.0f32, 0u32);
        for k in 0..KNOTS {
            if !self.covered(m, k) {
                continue;
            }
            let (mut s, mut c) = (0.0f32, 0u32);
            for o in (0..4).filter(|&o| o != m) {
                if self.covered(o, k) {
                    s += self.m[o].theta[k];
                    c += 1;
                }
            }
            if c > 0 {
                let mean = s / c as f32;
                sum += (self.m[m].theta[k] - mean).abs() / mean;
                n += 1;
            }
        }
        n > 0 && sum / n as f32 > FAULT_FRAC
    }

    pub fn adopted_rads_per_v(&self, m: usize) -> [f32; KNOTS] {
        if self.fault(m) { self.prior.theta_rads_per_v } else { self.m[m].theta }
    }

    fn steady(&self, m: usize, now: u64) -> bool {
        let (mut lo, mut hi, mut spans) = (u16::MAX, 0u16, false);
        for j in 0..self.hist_n {
            let i = (self.hist_head + HIST - 1 - j) % HIST;
            let age = now.saturating_sub(self.hist_t[i]);
            if age > STEADY_US {
                spans = true;
                break;
            }
            let c = self.hist_c[i][m];
            lo = lo.min(c);
            hi = hi.max(c);
            if age == STEADY_US {
                spans = true;
            }
        }
        spans && hi >= lo && hi - lo <= STEADY_BAND
    }

    pub fn update(&mut self, inp: &Inputs) -> [Option<PlateauEvent>; 4] {
        let now = inp.t_us;
        let mut events = [None; 4];
        self.hist_t[self.hist_head] = now;
        self.hist_c[self.hist_head] = inp.cmd;
        self.hist_head = (self.hist_head + 1) % HIST;
        self.hist_n = (self.hist_n + 1).min(HIST);
        let fresh = |m: usize| now.saturating_sub(inp.omega_t_us[m]) < ERPM_FRESH_US && inp.omega_rads[m] > 0.0;
        #[expect(clippy::needless_range_loop, reason = "the index also selects the sibling arrays `omega_t_us`, `omega` and `cmd`")]
        for m in 0..4 {
            let c = inp.cmd[m];
            if c == 0 || !inp.volts_valid || !fresh(m) {
                self.m[m].short_since = None;
                continue;
            }
            let pred = self.predict_rads(m, c, inp.pack_v);
            let ratio = inp.omega_rads[m] / pred;
            if !(MIN_RATIO..=MAX_RATIO).contains(&ratio) {
                self.m[m].short_since = None;
                continue;
            }
            let covered = self.level_covered(m, c);
            let short = ratio < 1.0 - PLATEAU_SHORT_FRAC;
            let steady = covered && short && self.steady(m, now);
            let mo = &mut self.m[m];
            if !covered {
                mo.short_since = None;
                mo.plateau = false;
            } else if short && !steady {
                mo.short_since = None;
            } else if short {
                let since = *mo.short_since.get_or_insert(now);
                if now - since > PLATEAU_US && !mo.plateau {
                    mo.plateau = true;
                    events[m] = Some(PlateauEvent { motor: m, t_us: now, level: c, omega_rads: inp.omega_rads[m], predicted_rads: pred });
                }
            } else {
                mo.short_since = None;
                mo.plateau = false;
            }
            if inp.new_omega[m] && inp.lifted && !inp.blind && !inp.touchdown && self.steady(m, now) {
                self.m[m].last_predicted_measured_rads = LearnSample { predicted_rads: pred, measured_rads: inp.omega_rads[m] };
                self.learn(m, c, inp.omega_rads[m] / inp.pack_v);
            }
        }
        self.kf_step(inp, now);
        events
    }

    fn learn(&mut self, m: usize, level: u16, y: f32) {
        let HatWeight { knot: k, weight_frac: a } = hat(level);
        let phi = [1.0 - a, a];
        let mo = &mut self.m[m];
        let lambda = 1.0 - 1.0 / W_CAP_COUNT;
        let err = y - (phi[0] * mo.theta[k] + phi[1] * mo.theta[k + 1]);
        for (j, &p) in phi.iter().enumerate() {
            if p <= 0.0 {
                continue;
            }
            let i = k + j;
            mo.w[i] = lambda * mo.w[i] + p;
            mo.theta[i] += p / mo.w[i] * err;
        }
        for (j, &p) in phi.iter().enumerate() {
            if p <= 0.0 {
                continue;
            }
            let i = k + j;
            let mut v = mo.theta[i].max(CLAMP_LO_RATIO * self.prior.theta_rads_per_v[i]).min(CLAMP_HI_RATIO * self.prior.theta_rads_per_v[i]);
            if i > 0 {
                v = v.max(mo.theta[i - 1]);
            }
            if i + 1 < KNOTS {
                v = v.min(mo.theta[i + 1]);
            }
            mo.theta[i] = v;
        }
        self.learned[m] += 1;
    }

    fn kf_step(&mut self, inp: &Inputs, now: u64) {
        let dt = self.last_t_us.map_or(0.0, |t| now.saturating_sub(t) as f32 * 1e-6);
        self.last_t_us = Some(now);
        let all = (0..4).all(|m| now.saturating_sub(inp.omega_t_us[m]) < ERPM_FRESH_US && inp.omega_rads[m] > 0.0);
        if !(all && inp.lifted && !inp.blind && !inp.touchdown && inp.hover_ok && dt > 0.0 && dt < 0.1) {
            return;
        }
        let s: f32 = inp.omega_rads.iter().map(|w| w * w).sum();
        let raw = self.mg_n / s;
        let (lo, hi) = (self.kf_card * (1.0 - KF_BOUND_FRAC), self.kf_card * (1.0 + KF_BOUND_FRAC));
        let alpha = dt / (KF_TAU_S + dt);
        self.kf_hat = (self.kf_hat + alpha * (raw - self.kf_hat)).max(lo).min(hi);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const A: f32 = 93.6;
    const B: f32 = 1.2064;

    fn prior() -> Prior {
        Prior::from_line(A, B)
    }

    fn learner() -> Learner {
        Learner::new(prior(), 4.04e-6, 8.966)
    }

    fn inp(t_us: u64, level: u16, ratio: f32, volts: f32) -> Inputs {
        let w = ratio * volts * Learner::new(prior(), 1.0, 1.0).theta_at_rads_per_v(0, level);
        Inputs {
            t_us,
            cmd: [level; 4],
            omega_rads: [w; 4],
            omega_t_us: [t_us; 4],
            new_omega: [true; 4],
            pack_v: volts,
            volts_valid: true,
            lifted: true,
            blind: false,
            touchdown: false,
            hover_ok: true,
        }
    }

    fn run(l: &mut Learner, t0: u64, n: u32, f: impl Fn(u64) -> Inputs) -> u64 {
        let mut t = t0;
        for _ in 0..n {
            l.update(&f(t));
            t += 5_000;
        }
        t
    }

    #[test]
    fn prior_shape() {
        let p = prior().theta_rads_per_v;
        assert!((p[4] - (A + B * 500.0) / 15.4).abs() < 1e-4);
        assert!((p[16] - 2126.0 / 16.8).abs() < 1e-3);
        assert!((p[5] - (A + B * 625.0) / 15.4).abs() < 1e-4);
        assert!(p.windows(2).all(|w| w[1] >= w[0]), "monotone");
    }

    #[test]
    fn prior_above_615_is_the_line_capped_by_the_vendor_figure_without_derate() {
        let p = prior().theta_rads_per_v;
        let cap = 2126.0 / 16.8;
        for (i, &v) in p.iter().enumerate() {
            let level = i as f32 * 125.0;
            let line = (A + B * level) / 15.4;
            let want = if level <= 615.0 { line } else { line.min(cap) };
            assert!((v - want).abs() < 1e-4, "knot {i}: {v} vs {want}");
        }
        assert!((p[12] - (A + B * 1500.0) / 15.4).abs() < 1e-4);
        assert!((p[13] - cap).abs() < 1e-4);
    }

    #[test]
    fn hat_weights() {
        assert_eq!(hat(0), HatWeight { knot: 0, weight_frac: 0.0 });
        assert_eq!(hat(125), HatWeight { knot: 1, weight_frac: 0.0 });
        let HatWeight { knot: k, weight_frac: a } = hat(300);
        assert_eq!(k, 2);
        assert!((a - 0.4).abs() < 1e-6);
        assert_eq!(hat(2000), HatWeight { knot: 15, weight_frac: 1.0 });
        assert_eq!(hat(5000), HatWeight { knot: 15, weight_frac: 1.0 });
    }

    #[test]
    fn learns_the_voltage_normalised_speed() {
        let mut l = learner();
        let t = run(&mut l, 0, 100, |t| inp(t, 500, 1.1, 15.0));
        run(&mut l, t, 400, |t| inp(t, 500, 1.1, 16.0));
        let want = 1.1 * prior().theta_rads_per_v[4];
        assert!((l.theta_rads_per_v(0)[4] - want).abs() < 0.01 * want, "{} vs {want}", l.theta_rads_per_v(0)[4]);
        assert!(l.covered(0, 4));
        assert_eq!(l.highest_covered_level(0), Some(500));
        assert!(!l.covered(0, 5));
    }

    #[test]
    fn untouched_knots_keep_what_they_learned() {
        let mut l = learner();
        let t = run(&mut l, 0, 300, |t| inp(t, 500, 1.1, 15.0));
        let before = l.theta_rads_per_v(0)[4];
        let w = l.weights_count(0)[4];
        run(&mut l, t, 8000, |t| inp(t, 250, 1.0, 15.0));
        assert_eq!(l.theta_rads_per_v(0)[4], before);
        assert_eq!(l.weights_count(0)[4], w);
    }

    #[test]
    fn weight_is_capped_and_the_map_can_adapt() {
        let mut l = learner();
        let t = run(&mut l, 0, 20000, |t| inp(t, 500, 1.1, 15.0));
        let w = l.weights_count(0)[4];
        assert!(w <= W_CAP_COUNT + 1.0 && w > 0.95 * W_CAP_COUNT, "{w}");
        run(&mut l, t, 20000, |t| inp(t, 500, 1.0, 15.0));
        let want = prior().theta_rads_per_v[4];
        assert!((l.theta_rads_per_v(0)[4] - want).abs() < 0.02 * want, "{} vs {want}", l.theta_rads_per_v(0)[4]);
    }

    #[test]
    fn coverage_needs_200_samples() {
        let mut l = learner();
        run(&mut l, 0, 100, |t| inp(t, 500, 1.0, 15.0));
        assert!(!l.covered(0, 4));
        run(&mut l, 500_000, 120, |t| inp(t, 500, 1.0, 15.0));
        assert!(l.covered(0, 4));
    }

    fn learned_after(f: impl Fn(u64) -> Inputs, n: u32) -> u32 {
        let mut l = learner();
        run(&mut l, 0, n, f);
        l.learned[0]
    }

    #[test]
    fn gate_requires_the_flight_state() {
        assert!(learned_after(|t| inp(t, 500, 1.0, 15.0), 100) > 50);
        assert_eq!(learned_after(|t| Inputs { lifted: false, ..inp(t, 500, 1.0, 15.0) }, 100), 0);
        assert_eq!(learned_after(|t| Inputs { blind: true, ..inp(t, 500, 1.0, 15.0) }, 100), 0);
        assert_eq!(learned_after(|t| Inputs { touchdown: true, ..inp(t, 500, 1.0, 15.0) }, 100), 0);
        assert_eq!(learned_after(|t| Inputs { volts_valid: false, ..inp(t, 500, 1.0, 15.0) }, 100), 0);
        assert_eq!(learned_after(|t| Inputs { new_omega: [false; 4], ..inp(t, 500, 1.0, 15.0) }, 100), 0);
    }

    #[test]
    fn gate_requires_fresh_erpm() {
        let n = learned_after(|t| Inputs { omega_t_us: [t.saturating_sub(12_000); 4], ..inp(t, 500, 1.0, 15.0) }, 100);
        assert_eq!(n, 0);
        let n = learned_after(|t| Inputs { omega_t_us: [t.saturating_sub(9_000); 4], ..inp(t, 500, 1.0, 15.0) }, 100);
        assert!(n > 50);
    }

    #[test]
    fn gate_requires_a_steady_command() {
        let mut l = learner();
        let mut t = 0;
        for i in 0..200u32 {
            let lvl = 400 + (i % 2) as u16 * 40;
            l.update(&inp(t, lvl, 1.0, 15.0));
            t += 5_000;
        }
        assert_eq!(l.learned[0], 0);
        let mut l = learner();
        let mut t = 0;
        for i in 0..200u32 {
            l.update(&inp(t, 500 + (i % 2) as u16 * 15, 1.0, 15.0));
            t += 5_000;
        }
        assert!(l.learned[0] > 150, "{}", l.learned[0]);
        let mut l = learner();
        run(&mut l, 0, 12, |t| inp(t, 500, 1.0, 15.0));
        assert_eq!(l.learned[0], 0);
    }

    #[test]
    fn gate_rejects_glitch_erpm() {
        assert_eq!(learned_after(|t| inp(t, 500, 3.0, 15.0), 100), 0);
        assert_eq!(learned_after(|t| inp(t, 500, 0.4, 15.0), 100), 0);
        assert!(learned_after(|t| inp(t, 500, 1.4, 15.0), 100) > 50);
        assert!(learned_after(|t| inp(t, 500, 0.6, 15.0), 100) > 50);
    }

    #[test]
    fn theta_is_clamped_to_the_prior_band() {
        let mut l = learner();
        run(&mut l, 0, 2000, |t| inp(t, 250, 1.4, 15.0));
        assert!((l.theta_rads_per_v(0)[2] - 1.15 * prior().theta_rads_per_v[2]).abs() < 1e-3);
        let mut l = learner();
        run(&mut l, 0, 2000, |t| inp(t, 250, 0.6, 15.0));
        assert!((l.theta_rads_per_v(0)[2] - 0.7 * prior().theta_rads_per_v[2]).abs() < 1e-3);
    }

    #[test]
    fn theta_stays_monotone() {
        let mut l = learner();
        let t = run(&mut l, 0, 3000, |t| inp(t, 375, 0.75, 15.0));
        let t = run(&mut l, t, 3000, |t| inp(t, 375, 1.4, 15.0));
        let _ = t;
        let th = l.theta_rads_per_v(0);
        assert!(th.windows(2).all(|w| w[1] >= w[0] - 1e-6), "{th:?}");
        assert!(th[3] <= th[4] + 1e-6);
    }

    #[test]
    fn deviant_motor_is_faulted_and_not_adopted() {
        let mut l = learner();
        let mut t = 0;
        for _ in 0..1000 {
            let mut i = inp(t, 500, 1.0, 15.0);
            let w0 = i.omega_rads[0];
            i.omega_rads = [0.8 * w0, 0.8 * w0, 0.8 * w0, 1.15 * w0];
            l.update(&i);
            t += 5_000;
        }
        assert!(l.fault(3));
        assert!(!l.fault(0));
        assert_eq!(l.adopted_rads_per_v(3), l.prior().theta_rads_per_v);
        assert_eq!(l.adopted_rads_per_v(0), *l.theta_rads_per_v(0));
        let mut l = learner();
        run(&mut l, 0, 1000, |t| inp(t, 500, 1.05, 15.0));
        assert!((0..4).all(|m| !l.fault(m)));
    }

    fn covered_at_800() -> (Learner, u64) {
        let mut l = learner();
        let t = run(&mut l, 0, 600, |t| inp(t, 800, 1.0, 15.0));
        assert!((0..4).all(|m| l.level_covered(m, 800)));
        (l, t)
    }

    fn plateau_run(short: f32, ms: u64, fresh: bool) -> ([Option<PlateauEvent>; 8], usize) {
        let (mut l, t0) = covered_at_800();
        let mut ev = [None; 8];
        let mut n = 0;
        let mut t = t0;
        while t <= t0 + ms * 1000 {
            let mut i = inp(t, 800, 1.0 - short, 15.0);
            i.lifted = false;
            if !fresh {
                i.omega_t_us = [t0; 4];
            }
            for e in l.update(&i).into_iter().flatten() {
                ev[n] = Some(e);
                n += 1;
            }
            t += 5_000;
        }
        (ev, n)
    }

    #[test]
    fn plateau_needs_a_short_speed_for_over_100_ms() {
        assert_eq!(plateau_run(0.10, 90, true).1, 0);
        let (ev, n) = plateau_run(0.10, 150, true);
        assert_eq!(n, 4, "one event per motor, once");
        let e0 = ev[0].unwrap();
        assert_eq!(e0.level, 800);
        assert!(e0.omega_rads < 0.91 * e0.predicted_rads);
        assert_eq!(plateau_run(0.05, 400, true).1, 0);
    }

    #[test]
    fn plateau_is_not_the_command_above_the_covered_range() {
        let mut l = learner();
        let mut t = 0;
        let mut n = 0;
        while t < 1_000_000 {
            n += l.update(&inp(t, 1800, 1.0, 15.0)).iter().flatten().count();
            t += 5_000;
        }
        assert_eq!(n, 0);
        assert!(l.highest_covered_level(0).is_none() || l.highest_covered_level(0) < Some(1800));
    }

    #[test]
    fn plateau_stops_with_stale_erpm_and_recovers() {
        assert_eq!(plateau_run(0.10, 400, false).1, 0);
        let (mut l, t0) = covered_at_800();
        let mut n = 0;
        let mut t = t0;
        for phase in [0.10, 0.0, 0.10] {
            for _ in 0..60 {
                let mut i = inp(t, 800, 1.0 - phase, 15.0);
                i.lifted = false;
                n += l.update(&i).iter().flatten().count();
                t += 5_000;
            }
        }
        assert_eq!(n, 8);
    }

    #[test]
    fn plateau_never_fires_on_uncovered_knots() {
        for level in [111u16, 800] {
            let mut l = learner();
            let mut n = 0;
            let mut t = 0;
            while t < 1_000_000 {
                let mut i = inp(t, level, 0.85, 15.0);
                i.lifted = false;
                n += l.update(&i).iter().flatten().count();
                t += 5_000;
            }
            assert_eq!(n, 0, "level {level}");
            assert!(!(0..4).any(|m| l.plateau(m)));
        }
        let mut l = learner();
        let t = run(&mut l, 0, 600, |t| inp(t, 750, 1.0, 15.0));
        assert!(l.covered(0, 6) && !l.covered(0, 7));
        let mut n = 0;
        let mut t = t;
        for _ in 0..200 {
            let mut i = inp(t, 800, 0.85, 15.0);
            i.lifted = false;
            n += l.update(&i).iter().flatten().count();
            t += 5_000;
        }
        assert_eq!(n, 0);
        assert_eq!(plateau_run(0.15, 200, true).1, 4);
    }

    #[test]
    fn last_sample_is_the_latest_learned_prediction_and_measurement() {
        let mut l = learner();
        assert_eq!(l.last_sample(0), LearnSample { predicted_rads: 0.0, measured_rads: 0.0 });
        run(&mut l, 0, 40, |t| inp(t, 500, 1.1, 15.0));
        let LearnSample { predicted_rads: pred, measured_rads: meas } = l.last_sample(0);
        let w = 1.1 * 15.0 * prior().theta_rads_per_v[4];
        assert!((meas - w).abs() < 1e-3, "{meas} vs {w}");
        assert!((pred - w).abs() < 1e-2, "{pred}");
        let mut l = learner();
        let mut t = 0;
        while l.learned[0] == 0 {
            l.update(&inp(t, 500, 1.1, 15.0));
            t += 5_000;
        }
        assert!((l.last_sample(0).predicted_rads - 15.0 * prior().theta_rads_per_v[4]).abs() < 1e-3, "{:?}", l.last_sample(0));
    }

    #[test]
    fn plateau_ignores_glitch_samples() {
        assert_eq!(plateau_run(0.6, 400, true).1, 0);
    }

    fn spin_up(hold_ratio: f32) -> (usize, u64) {
        let (mut l, t0) = covered_at_800();
        let (mut n, mut run_ms, mut longest) = (0, 0u64, 0u64);
        let mut t = t0;
        let mut step = |l: &mut Learner, t: u64, level: u16, ratio: f32| {
            let mut i = inp(t, level, ratio, 15.0);
            i.lifted = false;
            n += l.update(&i).iter().flatten().count();
            run_ms = if ratio < 1.0 - PLATEAU_SHORT_FRAC { run_ms + 5 } else { 0 };
            longest = longest.max(run_ms);
        };
        for j in 0..=20u16 {
            step(&mut l, t, 600 + 10 * j, 0.85);
            t += 5_000;
        }
        for j in 1..=60u64 {
            let s = j as f32 * 0.005;
            let ratio = if s <= 0.1 { 0.85 + 0.11 * s / 0.1 } else { (0.96 + 0.04 * (s - 0.1) / 0.2).min(1.0) };
            step(&mut l, t, 800, ratio);
            t += 5_000;
        }
        for _ in 0..80 {
            step(&mut l, t, 800, hold_ratio);
            t += 5_000;
        }
        (n, longest)
    }

    #[test]
    fn plateau_is_not_the_rotor_lag_of_a_spin_up() {
        let (n, longest) = spin_up(1.0);
        assert!(longest > PLATEAU_US / 1000, "the fixture is short for {longest} ms");
        assert_eq!(n, 0, "rotor lag at a slew is not a plateau");
        assert_eq!(spin_up(0.90).0, 4);
        let (mut l, t0) = covered_at_800();
        let mut n = 0;
        let mut t = t0;
        for j in 0..200u16 {
            let mut i = inp(t, 790 + (j % 2) * 30, 0.90, 15.0);
            i.lifted = false;
            n += l.update(&i).iter().flatten().count();
            t += 5_000;
        }
        assert_eq!(n, 0);
    }

    #[test]
    fn kf_shadow_follows_hover_and_is_bounded() {
        let kf = 4.04e-6_f32;
        let mut l = Learner::new(prior(), kf, 8.966);
        let w = libm::sqrtf(8.966 / (1.05 * kf) / 4.0);
        let mut t = 0;
        for _ in 0..8000 {
            let mut i = inp(t, 500, 1.0, 15.0);
            i.omega_rads = [w; 4];
            l.update(&i);
            t += 5_000;
        }
        assert!((l.kf_hat_n_per_rads2() - 1.05 * kf).abs() < 0.01 * kf, "{}", l.kf_hat_n_per_rads2());
        let mut l = Learner::new(prior(), kf, 8.966);
        let w = libm::sqrtf(8.966 / (1.3 * kf) / 4.0);
        let mut t = 0;
        for _ in 0..20000 {
            let mut i = inp(t, 500, 1.0, 15.0);
            i.omega_rads = [w; 4];
            l.update(&i);
            t += 5_000;
        }
        assert!((l.kf_hat_n_per_rads2() - 1.12 * kf).abs() < 1e-3 * kf);
        let mut l = Learner::new(prior(), kf, 8.966);
        let mut t = 0;
        for _ in 0..2000 {
            let mut i = inp(t, 500, 1.0, 15.0);
            i.omega_rads = [w; 4];
            i.hover_ok = false;
            l.update(&i);
            t += 5_000;
        }
        assert_eq!(l.kf_hat_n_per_rads2(), kf);
    }

    #[test]
    fn card_prior_matches_the_line() {
        let p = Prior::card().theta_rads_per_v;
        assert!((p[4] - (93.6 + 1.2064 * 500.0) / 15.4).abs() < 0.05, "{}", p[4]);
    }

    #[test]
    fn command_zero_is_stop_and_never_learns() {
        assert_eq!(learned_after(|t| inp(t, 0, 1.0, 15.0), 100), 0);
        assert!(learned_after(|t| inp(t, 1, 1.0, 15.0), 100) > 50);
    }

    #[test]
    fn hover_ok_gates_only_the_kf_shadow() {
        assert!(learned_after(|t| Inputs { hover_ok: false, ..inp(t, 500, 1.0, 15.0) }, 100) > 50);
    }

    #[test]
    fn the_card_prior_is_the_allocators_speed_line_over_the_line_voltage_capped_above_the_knee() {
        use marv_card::{LEVEL_MAX, LEVEL_MIN, MAX_ROTOR_SPEED, SPEED_AT_LEVEL_MIN};
        let p = Prior::card().theta_rads_per_v;
        for (k, &v) in p.iter().enumerate() {
            let level = k as u16 * KNOT_STEP;
            let span = (f32::from(level) - f32::from(LEVEL_MIN)) / (f32::from(LEVEL_MAX) - f32::from(LEVEL_MIN));
            let line = (SPEED_AT_LEVEL_MIN + span * (MAX_ROTOR_SPEED - SPEED_AT_LEVEL_MIN)) / CARD_LINE_V;
            let want = if level <= PRIOR_KNEE_LEVEL { line } else { line.min(VENDOR_SPEED_RADS / VENDOR_V) };
            assert!((v / want - 1.0).abs() < 1e-4, "knot {k}: {v} vs {want}");
        }
    }
}
