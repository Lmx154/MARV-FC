//! Offline motor-map learner (design `perf-learn-20261127` section 1, milestone M1): per motor m the voltage-normalised
//! speed map theta_m(L) = omega / V_pack (rad/s per volt) on 17 knots every 125 command levels over 0..=2000, learned
//! from the ESC eRPM stream, plus a shadow estimate of K_F and the plateau detector.
//!
//! Pure and `no_std`. M3 runs it in shadow in `step.rs` (it learns and logs; nothing it computes reaches the allocator,
//! the stick mapping, the controllers, the hands-off state machine or a failsafe); M4 lets the allocator use it.
//! The caller supplies time, the gate's command levels, the eRPM already converted to rad/s with its time stamp, the pack
//! voltage and the flight-state flags. Units: rad/s, V, us, N.

#![allow(missing_docs, clippy::indexing_slicing)] // fixed-size arrays; every index is bounded by KNOTS, 4 or HIST

/// Knots over command levels 0..=2000.
pub const KNOTS: usize = 17;
/// Level spacing of the knots.
pub const KNOT_STEP: u16 = 125;
/// Highest level the map covers.
pub const LEVEL_TOP: u16 = 2000;
/// Voltage of the card's measured line (15.2-15.6 V), V.
pub const CARD_LINE_V: f32 = 15.4;
/// The vendor's full-throttle speed and its pack voltage (`marv.toml`): 2126 rad/s at 16.8 V.
pub const VENDOR_SPEED: f32 = 2126.0;
/// See `VENDOR_SPEED`.
pub const VENDOR_V: f32 = 16.8;
/// Up to this level the prior is the card line unchanged; above it the lower of line and vendor figure (no derate:
/// the 10 % derate of the design read 8-13 % low against the logs, M1 and log 355).
pub const PRIOR_KNEE_LEVEL: u16 = 615;
/// ESC samples per second the weights are counted in (every 4th step at 803 Hz).
pub const ESC_HZ: f32 = 201.0;
/// Weight cap, about 30 s of ESC samples: forgetting factor lambda = 1 - 1/W_CAP on an excited knot.
pub const W_CAP: f32 = 30.0 * ESC_HZ;
/// A knot is covered at this weight (1 s of ESC samples).
pub const W_COVERED: f32 = 200.0;
/// eRPM older than this does not learn and does not feed the plateau check, us.
pub const ERPM_FRESH_US: u64 = 10_000;
/// The command must stay within `STEADY_BAND` levels over `STEADY_US`.
pub const STEADY_BAND: u16 = 20;
/// See `STEADY_BAND`, us.
pub const STEADY_US: u64 = 60_000;
/// Measured / predicted speed accepted for learning (rejects the glitch eRPMs).
pub const RATIO_MIN: f32 = 0.5;
/// See `RATIO_MIN`.
pub const RATIO_MAX: f32 = 1.5;
/// Each knot stays inside [CLAMP_LO, CLAMP_HI] x its prior.
pub const CLAMP_LO: f32 = 0.7;
/// See `CLAMP_LO`.
pub const CLAMP_HI: f32 = 1.15;
/// A motor whose map differs from the mean of the others by more than this fraction is faulted.
pub const FAULT_FRAC: f32 = 0.15;
/// Plateau: speed this fraction below prediction ...
pub const PLATEAU_SHORT: f32 = 0.08;
/// ... for longer than this, us, with fresh eRPM.
pub const PLATEAU_US: u64 = 100_000;
/// K_F shadow low-pass time constant, s.
pub const KF_TAU_S: f32 = 10.0;
/// K_F shadow bound around the card value (the measured spread, `marv.toml`).
pub const KF_BOUND: f32 = 0.12;

const HIST: usize = 128;

/// The learner's map, its knot weights and its K_F, as core 1 hands them to core 0 for the station (M5, `learn_store`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LiveMap {
    pub theta: [[f32; KNOTS]; 4],
    pub w: [[f32; KNOTS]; 4],
    pub kf: f32,
}

/// The card's prior map, rad/s per volt at each knot.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Prior(pub [f32; KNOTS]);

impl Prior {
    /// From the card's line `w = a + b * level` (measured at `CARD_LINE_V`): the line / 15.4 V up to level 615; above,
    /// min(line / 15.4 V, 2126 / 16.8 V), not derated.
    pub fn from_line(a: f32, b: f32) -> Prior {
        let mut k = [0.0; KNOTS];
        for (i, v) in k.iter_mut().enumerate() {
            let level = (i as u16 * KNOT_STEP) as f32;
            let line = (a + b * level) / CARD_LINE_V;
            *v = if (i as u16 * KNOT_STEP) <= PRIOR_KNEE_LEVEL {
                line
            } else {
                line.min(VENDOR_SPEED / VENDOR_V)
            };
        }
        Prior(k)
    }

    /// From the vehicle card's own constants (the line through (LEVEL_MIN, SPEED_AT_LEVEL_MIN) and (LEVEL_MAX,
    /// MAX_ROTOR_SPEED), as `alloc.rs` reads it).
    pub fn card() -> Prior {
        use marv_card::{LEVEL_MAX, LEVEL_MIN, MAX_ROTOR_SPEED, SPEED_AT_LEVEL_MIN};
        let (l0, l1) = (f32::from(LEVEL_MIN), f32::from(LEVEL_MAX));
        let b = (MAX_ROTOR_SPEED - SPEED_AT_LEVEL_MIN) / (l1 - l0);
        Prior::from_line(SPEED_AT_LEVEL_MIN - b * l0, b)
    }
}

/// Knot index and weight of the upper knot for `level`: phi = [1 - a, a] on knots k, k + 1.
pub fn hat(level: u16) -> (usize, f32) {
    let l = level.min(LEVEL_TOP);
    let k = usize::from(l / KNOT_STEP).min(KNOTS - 2);
    (k, (f32::from(l) - (k as u16 * KNOT_STEP) as f32) / f32::from(KNOT_STEP))
}

/// One call's inputs. The command is the gate's `MOT.C`, not the allocator's `A`.
#[derive(Clone, Copy, Debug)]
pub struct Inputs {
    /// Time of this call, us.
    pub t_us: u64,
    /// Gate command level by DShot line (0 = Stop).
    pub cmd: [u16; 4],
    /// Rotor speed from the latest eRPM by line, rad/s.
    pub omega: [f32; 4],
    /// Time stamp of that eRPM, us.
    pub omega_t_us: [u64; 4],
    /// True once per new eRPM sample of the line (each counts as one sample of weight).
    pub new_omega: [bool; 4],
    /// Pack voltage, V, and whether the reading is valid.
    pub volts: f32,
    pub volts_valid: bool,
    /// Armed and sure-lifted (`step::SureLifted`: the low mark and the collective held up 0.5 s; not the low mark alone).
    pub lifted: bool,
    pub blind: bool,
    pub touchdown: bool,
    /// The hover learner's condition (step.rs 1449-1465: not saturated, vertical speed < 0.6 m/s, roll and pitch within
    /// 5 deg); used only for the K_F shadow.
    pub hover_ok: bool,
}

/// A plateau: the motor ran more than 8 % below prediction for more than 100 ms with fresh eRPM, at a command whose
/// knots are all covered (the check never runs on the prior alone: it false-fired at idle in logs 346 and 355) and that
/// was steady (within `STEADY_BAND` over `STEADY_US`) at every sample counted (it false-fired at spin-ups in log 358).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlateauEvent {
    pub motor: usize,
    pub t_us: u64,
    pub level: u16,
    pub omega: f32,
    pub predicted: f32,
}

#[derive(Clone, Copy, Debug)]
struct Motor {
    theta: [f32; KNOTS],
    w: [f32; KNOTS],
    short_since: Option<u64>,
    plateau: bool,
    /// The latest learned sample: predicted (before the update) and measured speed, rad/s.
    last: (f32, f32),
}

/// The learner.
#[derive(Clone, Debug)]
pub struct Learner {
    prior: Prior,
    m: [Motor; 4],
    /// The command history of the steady gate, one row per call for all four lines (time, command by line).
    hist_t: [u64; HIST],
    hist_c: [[u16; 4]; HIST],
    hist_n: usize,
    hist_head: usize,
    kf_card: f32,
    mg_n: f32,
    kf_hat: f32,
    last_t_us: Option<u64>,
    /// Samples learned per motor (for reports).
    pub learned: [u32; 4],
}

impl Learner {
    /// `kf_card` N/(rad/s)^2 and `mg_n` N for the K_F shadow.
    pub fn new(prior: Prior, kf_card: f32, mg_n: f32) -> Learner {
        let m = Motor {
            theta: prior.0,
            w: [0.0; KNOTS],
            short_since: None,
            plateau: false,
            last: (0.0, 0.0),
        };
        Learner {
            prior,
            m: [m; 4],
            hist_t: [0; HIST],
            hist_c: [[0; 4]; HIST],
            hist_n: 0,
            hist_head: 0,
            kf_card,
            mg_n,
            kf_hat: kf_card,
            last_t_us: None,
            learned: [0; 4],
        }
    }

    pub fn prior(&self) -> &Prior {
        &self.prior
    }

    /// Motor `m`'s knots, rad/s per volt.
    pub fn theta(&self, m: usize) -> &[f32; KNOTS] {
        &self.m[m].theta
    }

    /// Motor `m`'s knot weights (samples).
    pub fn weights(&self, m: usize) -> &[f32; KNOTS] {
        &self.m[m].w
    }

    /// theta_m(level), rad/s per volt (piecewise linear).
    pub fn theta_at(&self, m: usize, level: u16) -> f32 {
        let (k, a) = hat(level);
        let t = &self.m[m].theta;
        (1.0 - a) * t[k] + a * t[k + 1]
    }

    /// Predicted speed at `level` and pack voltage `volts`, rad/s.
    pub fn predict(&self, m: usize, level: u16, volts: f32) -> f32 {
        volts * self.theta_at(m, level)
    }

    /// Knot `k` of motor `m` is covered (weight at least 200 samples).
    pub fn covered(&self, m: usize, k: usize) -> bool {
        self.m[m].w[k] >= W_COVERED
    }

    /// Every knot `level` interpolates between (hat weight above 0) is covered for motor `m`.
    pub fn level_covered(&self, m: usize, level: u16) -> bool {
        let (k, a) = hat(level);
        self.covered(m, k) && (a <= 0.0 || self.covered(m, k + 1))
    }

    /// Motor `m`'s plateau flag (set at its event, cleared when the speed is back within 8 % of prediction).
    pub fn plateau(&self, m: usize) -> bool {
        self.m[m].plateau
    }

    /// Motor `m`'s latest learned sample: (predicted before the update, measured), rad/s; zeros before the first.
    pub fn last_sample(&self, m: usize) -> (f32, f32) {
        self.m[m].last
    }

    /// The level of the highest covered knot of motor `m`, if any.
    pub fn highest_covered_level(&self, m: usize) -> Option<u16> {
        (0..KNOTS).rev().find(|&k| self.covered(m, k)).map(|k| k as u16 * KNOT_STEP)
    }

    /// Shadow K_F, N/(rad/s)^2.
    pub fn kf_hat(&self) -> f32 {
        self.kf_hat
    }

    /// The map, its weights and the shadow K_F (M5).
    pub fn live_map(&self) -> LiveMap {
        LiveMap { theta: self.m.map(|mo| mo.theta), w: self.m.map(|mo| mo.w), kf: self.kf_hat }
    }

    /// The start value of knot `k` of motor `m` (a saved knot, M5): theta and weight, before the first update.
    pub fn start_knot(&mut self, m: usize, k: usize, theta: f32, w: f32) {
        self.m[m].theta[k] = theta;
        self.m[m].w[k] = w;
    }

    /// The start value of the shadow K_F (a saved one, M5), before the first update.
    pub fn start_kf(&mut self, kf: f32) {
        self.kf_hat = kf;
    }

    /// The K_F of the card the learner was built with, N/(rad/s)^2.
    pub fn kf_card(&self) -> f32 {
        self.kf_card
    }

    /// The per-motor fault: the mean over knots covered by motor `m` and at least one other motor of
    /// |theta_m - mean of the covered others| / mean, above 15 %. A faulted motor's map is not adopted.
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

    /// The map of motor `m` to adopt: its learned knots, or the prior when it is faulted.
    pub fn adopted(&self, m: usize) -> [f32; KNOTS] {
        if self.fault(m) { self.prior.0 } else { self.m[m].theta }
    }

    /// The command of line `m` stayed within `STEADY_BAND` over the last `STEADY_US`, and the history reaches back that
    /// far. Scans newest to oldest and stops at the first row older than `STEADY_US` (the rows are in time order, so
    /// every older row is older still): about `STEADY_US` of rows, not the whole history.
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

    /// One call. Learns from each line's new eRPM sample that passes the gates, runs the plateau check, updates the K_F
    /// shadow. Returns the plateau events that began at this call.
    pub fn update(&mut self, inp: &Inputs) -> [Option<PlateauEvent>; 4] {
        let now = inp.t_us;
        let mut events = [None; 4];
        self.hist_t[self.hist_head] = now;
        self.hist_c[self.hist_head] = inp.cmd;
        self.hist_head = (self.hist_head + 1) % HIST;
        self.hist_n = (self.hist_n + 1).min(HIST);
        let fresh = |m: usize| now.saturating_sub(inp.omega_t_us[m]) < ERPM_FRESH_US && inp.omega[m] > 0.0;
        for m in 0..4 {
            let c = inp.cmd[m];
            if c == 0 || !inp.volts_valid || !fresh(m) {
                self.m[m].short_since = None;
                continue;
            }
            let pred = self.predict(m, c, inp.volts);
            let ratio = inp.omega[m] / pred;
            if !(RATIO_MIN..=RATIO_MAX).contains(&ratio) {
                self.m[m].short_since = None;
                continue;
            }
            // Plateau: more than 8 % short of the prediction for more than 100 ms, only where the map is covered, sure
            // lifted outside BLIND and TD, and at a steady command (learning's gates): a spin-up or a slew is the rotor
            // lag, not a plateau (log 358); on the ground or in TD/BLIND nothing counts (amendment 2026-11-29, I-c).
            let flying = inp.lifted && !inp.blind && !inp.touchdown;
            let covered = self.level_covered(m, c);
            let short = ratio < 1.0 - PLATEAU_SHORT;
            let steady = covered && short && self.steady(m, now);
            let mo = &mut self.m[m];
            if !covered || !flying {
                mo.short_since = None;
                mo.plateau = false;
            } else if short && !steady {
                mo.short_since = None;
            } else if short {
                let since = *mo.short_since.get_or_insert(now);
                if now - since > PLATEAU_US && !mo.plateau {
                    mo.plateau = true;
                    events[m] = Some(PlateauEvent { motor: m, t_us: now, level: c, omega: inp.omega[m], predicted: pred });
                }
            } else {
                mo.short_since = None;
                mo.plateau = false;
            }
            // Learning gates.
            if inp.new_omega[m] && inp.lifted && !inp.blind && !inp.touchdown && self.steady(m, now) {
                self.m[m].last = (pred, inp.omega[m]);
                self.learn(m, c, inp.omega[m] / inp.volts);
            }
        }
        self.kf_step(inp, now);
        events
    }

    fn learn(&mut self, m: usize, level: u16, y: f32) {
        let (k, a) = hat(level);
        let phi = [1.0 - a, a];
        let mo = &mut self.m[m];
        let lambda = 1.0 - 1.0 / W_CAP;
        let err = y - (phi[0] * mo.theta[k] + phi[1] * mo.theta[k + 1]);
        for (j, &p) in phi.iter().enumerate() {
            if p <= 0.0 {
                continue;
            }
            let i = k + j;
            mo.w[i] = lambda * mo.w[i] + p;
            mo.theta[i] += p / mo.w[i] * err;
        }
        // Clamp each touched knot to [0.7, 1.15] x prior and keep theta non-decreasing against its neighbours.
        for (j, &p) in phi.iter().enumerate() {
            if p <= 0.0 {
                continue;
            }
            let i = k + j;
            // max/min, not clamp: clamp's panic on runtime bounds formats floats (core 1 runs this from SRAM).
            let mut v = mo.theta[i].max(CLAMP_LO * self.prior.0[i]).min(CLAMP_HI * self.prior.0[i]);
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
        let all = (0..4).all(|m| now.saturating_sub(inp.omega_t_us[m]) < ERPM_FRESH_US && inp.omega[m] > 0.0);
        if !(all && inp.lifted && !inp.blind && !inp.touchdown && inp.hover_ok && dt > 0.0 && dt < 0.1) {
            return;
        }
        let s: f32 = inp.omega.iter().map(|w| w * w).sum();
        let raw = self.mg_n / s;
        let (lo, hi) = (self.kf_card * (1.0 - KF_BOUND), self.kf_card * (1.0 + KF_BOUND));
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

    /// A steady input: all four lines at `level`, eRPM `ratio` x the prior prediction at `volts`, new each call.
    fn inp(t_us: u64, level: u16, ratio: f32, volts: f32) -> Inputs {
        let w = ratio * volts * Learner::new(prior(), 1.0, 1.0).theta_at(0, level);
        Inputs {
            t_us,
            cmd: [level; 4],
            omega: [w; 4],
            omega_t_us: [t_us; 4],
            new_omega: [true; 4],
            volts,
            volts_valid: true,
            lifted: true,
            blind: false,
            touchdown: false,
            hover_ok: true,
        }
    }

    /// Runs `n` calls 5 ms apart from `t0`; returns the next time.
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
        let p = prior().0;
        // line / 15.4 V up to the knee.
        assert!((p[4] - (A + B * 500.0) / 15.4).abs() < 1e-4);
        // above it: the card line, capped by the vendor figure (line at 2000 = 2506 > 2126 at 16.8 V), not derated.
        assert!((p[16] - 2126.0 / 16.8).abs() < 1e-3);
        assert!((p[5] - (A + B * 625.0) / 15.4).abs() < 1e-4);
        assert!(p.windows(2).all(|w| w[1] >= w[0]), "monotone");
    }

    #[test]
    fn prior_above_615_is_the_line_capped_by_the_vendor_figure_without_derate() {
        let p = prior().0;
        let cap = 2126.0 / 16.8;
        for (i, &v) in p.iter().enumerate() {
            let level = i as f32 * 125.0;
            let line = (A + B * level) / 15.4;
            let want = if level <= 615.0 { line } else { line.min(cap) };
            assert!((v - want).abs() < 1e-4, "knot {i}: {v} vs {want}");
        }
        // The line crosses the vendor cap between levels 1500 and 1625: below the line there, the cap above.
        assert!((p[12] - (A + B * 1500.0) / 15.4).abs() < 1e-4);
        assert!((p[13] - cap).abs() < 1e-4);
    }

    #[test]
    fn hat_weights() {
        assert_eq!(hat(0), (0, 0.0));
        assert_eq!(hat(125), (1, 0.0));
        let (k, a) = hat(300);
        assert_eq!(k, 2);
        assert!((a - 0.4).abs() < 1e-6);
        assert_eq!(hat(2000), (15, 1.0));
        assert_eq!(hat(5000), (15, 1.0));
    }

    #[test]
    fn learns_the_voltage_normalised_speed() {
        // True theta is 1.1 x prior at level 500 (a knot), at 15 V and again at 16 V: both give the same theta.
        let mut l = learner();
        let t = run(&mut l, 0, 100, |t| inp(t, 500, 1.1, 15.0));
        run(&mut l, t, 400, |t| inp(t, 500, 1.1, 16.0));
        let want = 1.1 * prior().0[4];
        assert!((l.theta(0)[4] - want).abs() < 0.01 * want, "{} vs {want}", l.theta(0)[4]);
        assert!(l.covered(0, 4));
        assert_eq!(l.highest_covered_level(0), Some(500));
        assert!(!l.covered(0, 5));
    }

    #[test]
    fn untouched_knots_keep_what_they_learned() {
        let mut l = learner();
        let t = run(&mut l, 0, 300, |t| inp(t, 500, 1.1, 15.0));
        let before = l.theta(0)[4];
        let w = l.weights(0)[4];
        // 40 s at a different level: knot 4 is not excited, so neither weight nor value moves.
        run(&mut l, t, 8000, |t| inp(t, 250, 1.0, 15.0));
        assert_eq!(l.theta(0)[4], before);
        assert_eq!(l.weights(0)[4], w);
    }

    #[test]
    fn weight_is_capped_and_the_map_can_adapt() {
        let mut l = learner();
        let t = run(&mut l, 0, 20000, |t| inp(t, 500, 1.1, 15.0));
        let w = l.weights(0)[4];
        assert!(w <= W_CAP + 1.0 && w > 0.95 * W_CAP, "{w}");
        run(&mut l, t, 20000, |t| inp(t, 500, 1.0, 15.0));
        let want = prior().0[4];
        assert!((l.theta(0)[4] - want).abs() < 0.02 * want, "{} vs {want}", l.theta(0)[4]);
    }

    #[test]
    fn coverage_needs_200_samples() {
        let mut l = learner();
        run(&mut l, 0, 100, |t| inp(t, 500, 1.0, 15.0));
        // The first 12 calls fill the 60 ms steady window; the knot is not covered at 99 samples.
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
        // The eRPM stamp is 12 ms behind the call.
        let n = learned_after(|t| Inputs { omega_t_us: [t.saturating_sub(12_000); 4], ..inp(t, 500, 1.0, 15.0) }, 100);
        assert_eq!(n, 0);
        let n = learned_after(|t| Inputs { omega_t_us: [t.saturating_sub(9_000); 4], ..inp(t, 500, 1.0, 15.0) }, 100);
        assert!(n > 50);
    }

    #[test]
    fn gate_requires_a_steady_command() {
        // A command moving 30 levels per 5 ms never stays within 20 over 60 ms.
        let mut l = learner();
        let mut t = 0;
        for i in 0..200u32 {
            let lvl = 400 + (i % 2) as u16 * 40;
            l.update(&inp(t, lvl, 1.0, 15.0));
            t += 5_000;
        }
        assert_eq!(l.learned[0], 0);
        // Steady within the band: learns, but only once 60 ms of history exist.
        let mut l = learner();
        let mut t = 0;
        for i in 0..200u32 {
            l.update(&inp(t, 500 + (i % 2) as u16 * 15, 1.0, 15.0));
            t += 5_000;
        }
        assert!(l.learned[0] > 150, "{}", l.learned[0]);
        // The first 60 ms are not learned.
        let mut l = learner();
        run(&mut l, 0, 12, |t| inp(t, 500, 1.0, 15.0));
        assert_eq!(l.learned[0], 0);
    }

    #[test]
    fn gate_rejects_glitch_erpm() {
        // 689655 eRPM = 9850 rad/s; here a 3x and a 0.4x sample.
        assert_eq!(learned_after(|t| inp(t, 500, 3.0, 15.0), 100), 0);
        assert_eq!(learned_after(|t| inp(t, 500, 0.4, 15.0), 100), 0);
        assert!(learned_after(|t| inp(t, 500, 1.4, 15.0), 100) > 50);
        assert!(learned_after(|t| inp(t, 500, 0.6, 15.0), 100) > 50);
    }

    #[test]
    fn theta_is_clamped_to_the_prior_band() {
        let mut l = learner();
        run(&mut l, 0, 2000, |t| inp(t, 250, 1.4, 15.0));
        assert!((l.theta(0)[2] - 1.15 * prior().0[2]).abs() < 1e-3);
        let mut l = learner();
        run(&mut l, 0, 2000, |t| inp(t, 250, 0.6, 15.0));
        assert!((l.theta(0)[2] - 0.7 * prior().0[2]).abs() < 1e-3);
    }

    #[test]
    fn theta_stays_monotone() {
        // Learn a high knot at level 500 (+14 %), then the knot below at level 375 pushed up by data above its neighbour.
        let mut l = learner();
        let t = run(&mut l, 0, 3000, |t| inp(t, 375, 0.75, 15.0));
        // The knot above (500) is at its prior; knot 3 may not exceed it.
        let t = run(&mut l, t, 3000, |t| inp(t, 375, 1.4, 15.0));
        let _ = t;
        let th = l.theta(0);
        assert!(th.windows(2).all(|w| w[1] >= w[0] - 1e-6), "{th:?}");
        assert!(th[3] <= th[4] + 1e-6);
    }

    #[test]
    fn deviant_motor_is_faulted_and_not_adopted() {
        let mut l = learner();
        let mut t = 0;
        // Motors 0-2 at the prior, motor 3 at 1.14 x: 0.14 against the mean of the others, but with three others it is
        // below 15 %. Use 1.15 (the clamp) against others at 0.8 x: deviation 0.44.
        for _ in 0..1000 {
            let mut i = inp(t, 500, 1.0, 15.0);
            let w0 = i.omega[0];
            i.omega = [0.8 * w0, 0.8 * w0, 0.8 * w0, 1.15 * w0];
            l.update(&i);
            t += 5_000;
        }
        assert!(l.fault(3));
        assert!(!l.fault(0));
        assert_eq!(l.adopted(3), l.prior().0);
        assert_eq!(l.adopted(0), *l.theta(0));
        // All alike: no fault.
        let mut l = learner();
        run(&mut l, 0, 1000, |t| inp(t, 500, 1.05, 15.0));
        assert!((0..4).all(|m| !l.fault(m)));
    }

    /// A learner whose knots around level 800 (6 and 7) are covered at the prior; returns the next time.
    fn covered_at_800() -> (Learner, u64) {
        let mut l = learner();
        let t = run(&mut l, 0, 600, |t| inp(t, 800, 1.0, 15.0));
        assert!((0..4).all(|m| l.level_covered(m, 800)));
        (l, t)
    }

    /// Runs the plateau input on a map covered at level 800: 8 % or more short of prediction for `ms`.
    fn plateau_run(short: f32, ms: u64, fresh: bool, lifted: bool) -> ([Option<PlateauEvent>; 8], usize) {
        let (mut l, t0) = covered_at_800();
        let mut ev = [None; 8];
        let mut n = 0;
        let mut t = t0;
        while t <= t0 + ms * 1000 {
            let mut i = inp(t, 800, 1.0 - short, 15.0);
            i.lifted = lifted;
            i.new_omega = [false; 4]; // learning off: the plateau check alone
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
        assert_eq!(plateau_run(0.10, 90, true, true).1, 0);
        let (ev, n) = plateau_run(0.10, 150, true, true);
        assert_eq!(n, 4, "one event per motor, once");
        let e0 = ev[0].unwrap();
        assert_eq!(e0.level, 800);
        assert!(e0.omega < 0.91 * e0.predicted);
        // 5 % short is not a plateau.
        assert_eq!(plateau_run(0.05, 400, true, true).1, 0);
    }

    /// Invariant I-c (amendment 2026-11-29): no plateau on the ground (not sure-lifted) or in BLIND or TD.
    #[test]
    fn plateau_counts_only_sure_lifted_outside_blind_and_td() {
        assert_eq!(plateau_run(0.10, 400, true, false).1, 0, "on the ground");
        // The negative control: the same run sure-lifted fires once per motor.
        assert_eq!(plateau_run(0.10, 400, true, true).1, 4);
        for (blind, touchdown) in [(true, false), (false, true)] {
            let (mut l, t0) = covered_at_800();
            let mut n = 0;
            let mut t = t0;
            while t <= t0 + 400_000 {
                let mut i = inp(t, 800, 0.90, 15.0);
                (i.blind, i.touchdown, i.new_omega) = (blind, touchdown, [false; 4]);
                n += l.update(&i).iter().flatten().count();
                t += 5_000;
            }
            assert_eq!(n, 0, "blind {blind} touchdown {touchdown}");
            assert!(!(0..4).any(|m| l.plateau(m)));
        }
        // A flagged plateau drops when the quad is no longer sure-lifted.
        let (mut l, t0) = covered_at_800();
        let mut t = t0;
        for lifted in [true, false] {
            for _ in 0..40 {
                let mut i = inp(t, 800, 0.90, 15.0);
                (i.lifted, i.new_omega) = (lifted, [false; 4]);
                l.update(&i);
                t += 5_000;
            }
            assert_eq!((0..4).all(|m| l.plateau(m)), lifted);
        }
    }

    #[test]
    fn plateau_is_not_the_command_above_the_covered_range() {
        // Command at level 1800, never learned, speed exactly as predicted: no plateau.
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
        assert_eq!(plateau_run(0.10, 400, false, true).1, 0);
        // Short, then recovered, then short again: a second event.
        let (mut l, t0) = covered_at_800();
        let mut n = 0;
        let mut t = t0;
        for phase in [0.10, 0.0, 0.10] {
            for _ in 0..60 {
                let mut i = inp(t, 800, 1.0 - phase, 15.0);
                i.new_omega = [false; 4]; // learning off: the plateau check alone
                n += l.update(&i).iter().flatten().count();
                t += 5_000;
            }
        }
        assert_eq!(n, 8);
    }

    #[test]
    fn plateau_never_fires_on_uncovered_knots() {
        // Idle-like level 111 and level 800, never learned, 15 % short for 1 s: the prior alone never fires (logs 346
        // and 355 false-fired at idle).
        for level in [111u16, 800] {
            let mut l = learner();
            let mut n = 0;
            let mut t = 0;
            while t < 1_000_000 {
                let mut i = inp(t, level, 0.85, 15.0);
                i.new_omega = [false; 4]; // learning off: the plateau check alone
                n += l.update(&i).iter().flatten().count();
                t += 5_000;
            }
            assert_eq!(n, 0, "level {level}");
            assert!(!(0..4).any(|m| l.plateau(m)));
        }
        // Covered at the lower knot only (level 750 = knot 6 exactly) and short at 800 (knots 6 and 7): still none.
        let mut l = learner();
        let t = run(&mut l, 0, 600, |t| inp(t, 750, 1.0, 15.0));
        assert!(l.covered(0, 6) && !l.covered(0, 7));
        let mut n = 0;
        let mut t = t;
        for _ in 0..200 {
            let mut i = inp(t, 800, 0.85, 15.0);
            i.new_omega = [false; 4]; // learning off: the plateau check alone
            n += l.update(&i).iter().flatten().count();
            t += 5_000;
        }
        assert_eq!(n, 0);
        // The same once both knots are covered: it fires (the control).
        assert_eq!(plateau_run(0.15, 200, true, true).1, 4);
    }

    #[test]
    fn last_sample_is_the_latest_learned_prediction_and_measurement() {
        let mut l = learner();
        assert_eq!(l.last_sample(0), (0.0, 0.0));
        run(&mut l, 0, 40, |t| inp(t, 500, 1.1, 15.0));
        let (pred, meas) = l.last_sample(0);
        let w = 1.1 * 15.0 * prior().0[4];
        assert!((meas - w).abs() < 1e-3, "{meas} vs {w}");
        // The first learned sample sets an empty knot to it, so later predictions equal the measurement.
        assert!((pred - w).abs() < 1e-2, "{pred}");
        // The first learned sample's prediction is the prior's.
        let mut l = learner();
        let mut t = 0;
        while l.learned[0] == 0 {
            l.update(&inp(t, 500, 1.1, 15.0));
            t += 5_000;
        }
        assert!((l.last_sample(0).0 - 15.0 * prior().0[4]).abs() < 1e-3, "{:?}", l.last_sample(0));
    }

    #[test]
    fn plateau_ignores_glitch_samples() {
        // 0.4 x prediction is a dropout/glitch, not a plateau.
        assert_eq!(plateau_run(0.6, 400, true, true).1, 0);
    }

    /// The spin-up of log 358 on a map covered at 800: the command ramps 600 -> 800 over 100 ms (5 ms calls) and holds; the
    /// rotor lags at 85 % of prediction through the ramp, reaches 96 % 0.1 s after the ramp and 100 % at 0.3 s; then
    /// `hold_ratio` for 400 ms. Returns the plateau events and the longest run of samples short by more than 8 %, ms.
    fn spin_up(hold_ratio: f32) -> (usize, u64) {
        let (mut l, t0) = covered_at_800();
        let (mut n, mut run_ms, mut longest) = (0, 0u64, 0u64);
        let mut t = t0;
        let mut step = |l: &mut Learner, t: u64, level: u16, ratio: f32| {
            let mut i = inp(t, level, ratio, 15.0);
            i.new_omega = [false; 4]; // learning off: the plateau check alone
            n += l.update(&i).iter().flatten().count();
            run_ms = if ratio < 1.0 - PLATEAU_SHORT { run_ms + 5 } else { 0 };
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
        // The spin-up alone: short for well over 100 ms (it fired before the steady gate), no event.
        let (n, longest) = spin_up(1.0);
        assert!(longest > PLATEAU_US / 1000, "the fixture is short for {longest} ms");
        assert_eq!(n, 0, "rotor lag at a slew is not a plateau");
        // The control: the same spin-up, then a sustained 10 % shortfall at the steady command fires once per motor.
        assert_eq!(spin_up(0.90).0, 4);
        // A command jittering by more than 20 levels at 10 % short never counts.
        let (mut l, t0) = covered_at_800();
        let mut n = 0;
        let mut t = t0;
        for j in 0..200u16 {
            let mut i = inp(t, 790 + (j % 2) * 30, 0.90, 15.0);
            i.new_omega = [false; 4]; // learning off: the plateau check alone
            n += l.update(&i).iter().flatten().count();
            t += 5_000;
        }
        assert_eq!(n, 0);
    }

    #[test]
    fn kf_shadow_follows_hover_and_is_bounded() {
        let kf = 4.04e-6_f32;
        let mut l = Learner::new(prior(), kf, 8.966);
        // True K_F 5 % high: sum w^2 = mg / (1.05 kf), four equal rotors.
        let w = libm::sqrtf(8.966 / (1.05 * kf) / 4.0);
        let mut t = 0;
        for _ in 0..8000 {
            let mut i = inp(t, 500, 1.0, 15.0);
            i.omega = [w; 4];
            l.update(&i);
            t += 5_000;
        }
        assert!((l.kf_hat() - 1.05 * kf).abs() < 0.01 * kf, "{}", l.kf_hat());
        // 30 % high is held at +12 %.
        let mut l = Learner::new(prior(), kf, 8.966);
        let w = libm::sqrtf(8.966 / (1.3 * kf) / 4.0);
        let mut t = 0;
        for _ in 0..20000 {
            let mut i = inp(t, 500, 1.0, 15.0);
            i.omega = [w; 4];
            l.update(&i);
            t += 5_000;
        }
        assert!((l.kf_hat() - 1.12 * kf).abs() < 1e-3 * kf);
        // Not in the hover condition: unchanged.
        let mut l = Learner::new(prior(), kf, 8.966);
        let mut t = 0;
        for _ in 0..2000 {
            let mut i = inp(t, 500, 1.0, 15.0);
            i.omega = [w; 4];
            i.hover_ok = false;
            l.update(&i);
            t += 5_000;
        }
        assert_eq!(l.kf_hat(), kf);
    }

    #[test]
    fn card_prior_matches_the_line() {
        let p = Prior::card().0;
        assert!((p[4] - (93.6 + 1.2064 * 500.0) / 15.4).abs() < 0.05, "{}", p[4]);
    }
}
