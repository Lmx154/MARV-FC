
use crate::tuning::Tuning;
use fw_core::esc::LINES;

pub const HARMONICS: usize = 3;
const _: () = assert!(HARMONICS >= 1);
const _: () = assert!(HARMONICS <= 3);

pub fn usable_hz(f1_hz: Option<f32>) -> Option<f32> {
    f1_hz.filter(|f| f.is_finite() && *f > 0.0)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Coef {
    pub(crate) b0_norm: f32,
    pub(crate) b1_norm: f32,
    pub(crate) a2_norm: f32,
    pub(crate) w_frac: f32,
}

pub(crate) fn coef(sin_w_norm: f32, cos_w_norm: f32, q_ratio: f32, w_frac: f32) -> Coef {
    let alpha = sin_w_norm / (2.0 * q_ratio);
    let inv = 1.0 / (1.0 + alpha);
    Coef {
        b0_norm: inv,
        b1_norm: -2.0 * cos_w_norm * inv,
        a2_norm: (1.0 - alpha) * inv,
        w_frac,
    }
}

fn multiple(s: f32, c: f32, h: usize) -> (f32, f32) {
    match h {
        1 => (s, c),
        2 => (2.0 * s * c, 2.0 * c * c - 1.0),
        _ => (s * (3.0 - 4.0 * s * s), c * (4.0 * c * c - 3.0)),
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Delay {
    x1: f32,
    x2: f32,
    y1: f32,
    y2: f32,
}

impl Delay {
    const ZERO: Delay = Delay {
        x1: 0.0,
        x2: 0.0,
        y1: 0.0,
        y2: 0.0,
    };
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Bank {
    delay: [[Delay; LINES]; HARMONICS],
}

impl Bank {
    const ZERO: Bank = Bank {
        delay: [[Delay::ZERO; LINES]; HARMONICS],
    };

    fn apply(
        &mut self,
        x: f32,
        coefs: &[[Coef; LINES]; HARMONICS],
        harmonics: usize,
        seed: bool,
    ) -> f32 {
        let mut v = x;
        for (d_row, c_row) in self.delay.iter_mut().zip(coefs.iter()).take(harmonics) {
            for (d, c) in d_row.iter_mut().zip(c_row.iter()) {
                if seed {
                    *d = Delay {
                        x1: v,
                        x2: v,
                        y1: v,
                        y2: v,
                    };
                }
                let y = c.b0_norm * v + c.b1_norm * d.x1 + c.b0_norm * d.x2 - c.b1_norm * d.y1 - c.a2_norm * d.y2;
                d.x2 = d.x1;
                d.x1 = v;
                d.y2 = d.y1;
                d.y1 = y;
                if c.w_frac > 0.0 {
                    v += c.w_frac * (y - v);
                }
            }
        }
        v
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Notch {
    harmonics: usize,
    q: f32,
    min_hz: f32,
    fade_hz: f32,
    max_hz: f32,
    rad_per_hz: f32,
    lo_trig: (f32, f32),
    hi_trig: (f32, f32),
    coefs: [[Coef; LINES]; HARMONICS],
    banks: [Bank; 3],
    seeded: bool,
}

impl Notch {
    pub fn new(tuning: &Tuning, fs_hz: f32) -> Self {
        let rad_per_hz = core::f32::consts::TAU / fs_hz;
        let max_hz = tuning.notch_max_fs_frac * fs_hz;
        let trig = |hz: f32| (libm::sinf(rad_per_hz * hz), libm::cosf(rad_per_hz * hz));
        let lo_trig = trig(tuning.notch_min_hz);
        let mut n = Notch {
            harmonics: tuning.notch_harmonics.clamp(1, HARMONICS),
            q: tuning.notch_q_ratio,
            min_hz: tuning.notch_min_hz,
            fade_hz: tuning.notch_fade_hz,
            max_hz,
            rad_per_hz,
            lo_trig,
            hi_trig: trig(max_hz),
            coefs: [[coef(0.0, 1.0, 1.0, 0.0); LINES]; HARMONICS],
            banks: [Bank::ZERO; 3],
            seeded: false,
        };
        n.reset();
        n
    }

    pub fn reset(&mut self) {
        let (s, c) = self.lo_trig;
        self.coefs = [[coef(s, c, self.q, 0.0); LINES]; HARMONICS];
        self.banks = [Bank::ZERO; 3];
        self.seeded = false;
    }

    pub fn set_rotor_hz(&mut self, f1_hz: [Option<f32>; LINES]) {
        let mut line = [(None, (0.0, 0.0)); LINES];
        for (l, f) in line.iter_mut().zip(f1_hz) {
            if let Some(f) = usable_hz(f) {
                let angle = if f < self.max_hz {
                    (libm::sinf(self.rad_per_hz * f), libm::cosf(self.rad_per_hz * f))
                } else {
                    (0.0, 0.0)
                };
                *l = (Some(f), angle);
            }
        }
        for (row, h) in self.coefs.iter_mut().zip(1usize..).take(self.harmonics) {
            for (c, (f, (s1, c1))) in row.iter_mut().zip(line) {
                let Some(f) = f else {
                    c.w_frac = 0.0;
                    continue;
                };
                let fc = h as f32 * f;
                #[expect(clippy::manual_clamp, reason = "`f32::clamp` with bounds that are not constants keeps its panic (tools/check-ram-code.py)")]
                let w = ((fc - self.min_hz) / self.fade_hz).max(0.0).min(1.0);
                let (s, co) = if fc >= self.max_hz {
                    self.hi_trig
                } else if fc <= self.min_hz {
                    self.lo_trig
                } else {
                    multiple(s1, c1, h)
                };
                *c = coef(s, co, self.q, w);
            }
        }
    }

    pub fn apply_rads(&mut self, rates_rads: [f32; 3]) -> [f32; 3] {
        let seed = !self.seeded;
        self.seeded = true;
        let mut out = rates_rads;
        for (o, bank) in out.iter_mut().zip(self.banks.iter_mut()) {
            *o = bank.apply(*o, &self.coefs, self.harmonics, seed);
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FS: f32 = 800.0;

    fn notch() -> Notch {
        Notch::new(&Tuning::DEFAULT, FS)
    }

    fn rbj_magnitude(f_hz: f64, centre_hz: f64, q: f64) -> f64 {
        let (w, w0) = (
            core::f64::consts::TAU * f_hz / f64::from(FS),
            core::f64::consts::TAU * centre_hz / f64::from(FS),
        );
        let alpha = w0.sin() / (2.0 * q);
        let c = w.cos() - w0.cos();
        c.abs() / (c * c + (alpha * w.sin()).powi(2)).sqrt()
    }

    fn coef_magnitude(c: &Coef, f_hz: f64) -> f64 {
        let w = core::f64::consts::TAU * f_hz / f64::from(FS);
        let z = |k: f64| (libm::cos(k * w), -libm::sin(k * w));
        let (b0, b1, a2) = (f64::from(c.b0_norm), f64::from(c.b1_norm), f64::from(c.a2_norm));
        let (z1, z2) = (z(1.0), z(2.0));
        let num = (b0 + b1 * z1.0 + b0 * z2.0, b1 * z1.1 + b0 * z2.1);
        let den = (1.0 + b1 * z1.0 + a2 * z2.0, b1 * z1.1 + a2 * z2.1);
        (num.0.hypot(num.1)) / (den.0.hypot(den.1))
    }

    #[test]
    fn the_biquad_matches_the_rbj_notch_formula_at_five_frequencies() {
        let centre = 120.0_f32;
        let w0 = core::f32::consts::TAU * centre / FS;
        let c = coef(libm::sinf(w0), libm::cosf(w0), 5.0, 1.0);
        for f in [30.0_f64, 100.0, 115.0, 120.0, 250.0] {
            let want = rbj_magnitude(f, f64::from(centre), 5.0);
            let got = coef_magnitude(&c, f);
            assert!((got - want).abs() <= 1e-4 * want + 1e-6, "{f} Hz: {got} vs {want}");
        }
        assert!(coef_magnitude(&c, 120.0) < 1e-4);
        assert!((coef_magnitude(&c, 0.0) - 1.0).abs() < 1e-6);
    }

    fn gain(n: &mut Notch, f_hz: f32) -> f32 {
        assert_eq!((f_hz * 2.0).fract(), 0.0, "the last 1600 samples are a whole number of cycles");
        let mut sum = 0.0_f64;
        for i in 0..3200 {
            let x = libm::sinf(core::f32::consts::TAU * f_hz * i as f32 / FS);
            let y = n.apply_rads([x, 0.0, 0.0])[0];
            if i >= 1600 {
                sum += f64::from(y) * f64::from(y);
            }
        }
        ((sum / 1600.0).sqrt() * core::f64::consts::SQRT_2) as f32
    }

    #[test]
    fn the_bank_filters_a_sine_by_the_product_of_its_stages_magnitudes() {
        let mut want_f = [(20.0_f32, 0.0), (100.0, 0.0), (150.0, 0.0), (200.0, 0.0), (300.0, 0.0), (350.0, 0.0)];
        for (f, want) in want_f.iter_mut() {
            *want = [100.0_f64, 200.0, 300.0]
                .iter()
                .map(|c| rbj_magnitude(f64::from(*f), *c, 5.0))
                .product::<f64>() as f32;
        }
        for (f, want) in want_f {
            let mut n = notch();
            n.set_rotor_hz([Some(100.0), None, None, None]);
            let got = gain(&mut n, f);
            assert!((got - want).abs() <= 2e-3, "{f} Hz: {got} vs {want}");
        }
    }

    #[test]
    fn the_second_and_third_harmonic_coefficients_equal_the_direct_ones() {
        let mut n = notch();
        for f1 in [20.0_f32, 31.0, 55.0, 80.0, 97.5, 120.0, 127.0, 130.0, 300.0, 383.0, 500.0] {
            n.set_rotor_hz([Some(f1), Some(f1), Some(f1), Some(f1)]);
            for (row, h) in n.coefs.iter().zip(1..=3) {
                let fc = (h as f64 * f64::from(f1)).clamp(50.0, 0.48 * f64::from(FS));
                let w = (fc * core::f64::consts::TAU / f64::from(FS)) as f64;
                let alpha = w.sin() / 10.0;
                let want = (1.0 / (1.0 + alpha), -2.0 * w.cos() / (1.0 + alpha), (1.0 - alpha) / (1.0 + alpha));
                let got = (f64::from(row[0].b0_norm), f64::from(row[0].b1_norm), f64::from(row[0].a2_norm));
                for (g, w) in [(got.0, want.0), (got.1, want.1), (got.2, want.2)] {
                    assert!((g - w).abs() <= 1e-4 * w.abs().max(1e-2), "f1 {f1} h {h}: {g} vs {w}");
                }
            }
        }
    }

    #[test]
    fn the_weight_of_each_harmonic_rises_over_ten_hertz_from_fifty() {
        let mut n = notch();
        n.set_rotor_hz([Some(16.0), Some(20.0), Some(27.5), None]);
        let w = |n: &Notch, h: usize| n.coefs[h].map(|c| c.w_frac);
        assert_eq!(w(&n, 0), [0.0, 0.0, 0.0, 0.0]);
        assert_eq!(w(&n, 1), [0.0, 0.0, 0.5, 0.0]);
        assert_eq!(w(&n, 2), [0.0, 1.0, 1.0, 0.0]);
        n.set_rotor_hz([Some(50.0), Some(55.0), Some(60.0), Some(0.0)]);
        assert_eq!(w(&n, 0), [0.0, 0.5, 1.0, 0.0]);
    }

    #[test]
    fn a_line_without_a_usable_value_keeps_its_centre_and_the_others_are_unaffected() {
        let mut n = notch();
        n.set_rotor_hz([Some(100.0), Some(110.0), Some(120.0), Some(130.0)]);
        let before = n.coefs;
        n.set_rotor_hz([Some(100.0), None, Some(f32::NAN), Some(-5.0)]);
        for (row, old) in n.coefs.iter().zip(before.iter()) {
            assert_eq!(row[0], old[0], "line 0 is as before");
            for l in 1..LINES {
                assert_eq!((row[l].b0_norm, row[l].b1_norm, row[l].a2_norm), (old[l].b0_norm, old[l].b1_norm, old[l].a2_norm), "line {l} centre");
                assert_eq!(row[l].w_frac, 0.0, "line {l} weight");
            }
        }
    }

    #[test]
    fn with_no_weight_the_input_comes_out_bit_for_bit() {
        let mut n = notch();
        n.set_rotor_hz([None; LINES]);
        for x in [[-0.0_f32, 0.0, 1.5], [f32::NAN, f32::INFINITY, -2.0e-30], [0.3, -0.7, 1e20]] {
            let y = n.apply_rads(x);
            for (a, b) in x.iter().zip(y.iter()) {
                assert_eq!(a.to_bits(), b.to_bits());
            }
        }
    }

    #[test]
    fn reset_returns_the_notch_to_its_new_state() {
        let mut a = notch();
        let b = notch();
        a.set_rotor_hz([Some(100.0); LINES]);
        a.apply_rads([1.0, 2.0, 3.0]);
        a.apply_rads([0.5, 0.1, 0.0]);
        a.reset();
        assert_eq!((a.coefs, a.banks, a.seeded), (b.coefs, b.banks, b.seeded));
    }

    #[test]
    fn a_frequency_is_usable_when_finite_and_above_zero() {
        assert_eq!(usable_hz(Some(120.0)), Some(120.0));
        assert_eq!(usable_hz(Some(f32::MIN_POSITIVE)), Some(f32::MIN_POSITIVE));
        for f in [0.0, -0.0, -5.0, f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            assert_eq!(usable_hz(Some(f)), None, "{f}");
        }
        assert_eq!(usable_hz(None), None);
    }

    #[test]
    fn the_harmonics_in_use_are_the_tuned_count_clamped_to_one_through_the_most() {
        for (tuned, want) in [(0, 1), (1, 1), (2, 2), (HARMONICS, HARMONICS), (HARMONICS + 5, HARMONICS)] {
            let n = Notch::new(&Tuning { notch_harmonics: tuned, ..Tuning::DEFAULT }, FS);
            assert_eq!(n.harmonics, want, "tuned {tuned}");
        }
    }

    #[test]
    fn a_new_notch_has_every_weight_zero_and_every_centre_the_lowest() {
        let n = notch();
        let w0 = core::f32::consts::TAU * Tuning::DEFAULT.notch_min_hz / FS;
        let lowest = coef(libm::sinf(w0), libm::cosf(w0), Tuning::DEFAULT.notch_q_ratio, 0.0);
        for row in &n.coefs {
            for c in row {
                assert_eq!(*c, lowest);
            }
        }
    }

    #[test]
    fn the_three_axes_share_one_set_of_coefficients() {
        let mut n = notch();
        n.set_rotor_hz([Some(100.0), Some(130.0), None, Some(90.0)]);
        for k in 0..400 {
            let x = libm::sinf(0.37 * k as f32);
            let y = n.apply_rads([x, x, x]);
            assert_eq!(y[0].to_bits(), y[1].to_bits(), "step {k}");
            assert_eq!(y[0].to_bits(), y[2].to_bits(), "step {k}");
        }
    }

    #[test]
    fn a_stage_of_weight_zero_still_runs_so_its_memory_is_current() {
        let mut n = notch();
        n.set_rotor_hz([None; LINES]);
        n.apply_rads([1.0, 2.0, 3.0]);
        n.apply_rads([4.0, 5.0, 6.0]);
        for (bank, x) in n.banks.iter().zip([4.0_f32, 5.0, 6.0]) {
            for d in bank.delay.iter().flatten() {
                assert_eq!(d.x1, x);
            }
        }
    }

    #[test]
    fn the_first_sample_starts_each_stages_memory_at_its_own_input() {
        let mut n = notch();
        n.set_rotor_hz([Some(100.0), None, None, None]);
        for k in 0..5 {
            let y = n.apply_rads([1.5, -2.5, 0.25]);
            for (got, want) in y.iter().zip([1.5_f32, -2.5, 0.25]) {
                assert!((got - want).abs() <= 1e-5, "step {k}: {got} vs {want}");
            }
        }
    }

    #[test]
    fn a_stage_mixes_its_notched_output_with_its_input_by_its_weight() {
        let mut n = Notch::new(&Tuning { notch_harmonics: 1, ..Tuning::DEFAULT }, FS);
        n.set_rotor_hz([Some(55.0), None, None, None]);
        assert_eq!(n.coefs[0][0].w_frac, 0.5);
        let got = gain(&mut n, 55.0);
        assert!((got - 0.5).abs() <= 2e-3, "{got}");
    }
}
