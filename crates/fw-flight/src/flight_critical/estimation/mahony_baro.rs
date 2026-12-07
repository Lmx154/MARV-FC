use crate::gnc::{Estimator, NavSigma, NavState, Sensors};
use crate::mahony::{DT_MAX_US, Mahony};
use crate::quat::down_in_body_norm;
use crate::tuning::Tuning;
use fw_core::calib::GRAVITY_MPS2;
use fw_core::sample::BaroSample;

pub const ISA_P0_PA: f32 = 101_325.0;
pub const ISA_T0_K: f32 = 288.15;
pub const ISA_LAPSE_K_M: f32 = 0.0065;
pub const ISA_GAS_CONSTANT_J_PER_KG_K: f32 = 287.052_87;

pub fn isa_height_m(pressure_pa: f32) -> f32 {
    let exponent = ISA_LAPSE_K_M * ISA_GAS_CONSTANT_J_PER_KG_K / GRAVITY_MPS2;
    ISA_T0_K / ISA_LAPSE_K_M * (1.0 - libm::powf(pressure_pa / ISA_P0_PA, exponent))
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BaroInnovation {
    pub inn_meas: f32,
    pub var_meas2: f32,
}

#[derive(Clone, Copy, Debug)]
pub struct VertKf {
    x_d_vd_bd: [f32; 3],
    p: [[f32; 3]; 3],
    init: bool,
    datum_m: Option<f32>,
    t_prev_us: u64,
    since_predict_us: u64,
    last_aid_us: u64,
    fused: u32,
    rejected: u32,
    resets: u32,
    predicts: u32,
    last_baro: BaroInnovation,
    predict_us: u64,
    baro_delay_us: u64,
    baro_sigma_m: f32,
    gate_sigma: f32,
    aid_timeout_us: u64,
    vrw: f32,
    ba_rw: f32,
    p0_vel_mps: f32,
    p0_ba_mps2: f32,
}

impl VertKf {
    pub fn new(tuning: &Tuning) -> Self {
        VertKf {
            x_d_vd_bd: [0.0; 3],
            p: [[0.0; 3]; 3],
            init: false,
            datum_m: None,
            t_prev_us: 0,
            since_predict_us: 0,
            last_aid_us: 0,
            fused: 0,
            rejected: 0,
            resets: 0,
            predicts: 0,
            last_baro: BaroInnovation { inn_meas: 0.0, var_meas2: 0.0 },
            predict_us: tuning.nav_predict_us,
            baro_delay_us: tuning.nav_baro_delay_us,
            baro_sigma_m: tuning.nav_baro_sigma_m,
            gate_sigma: tuning.nav_gate_sigma_ratio,
            aid_timeout_us: tuning.nav_aid_timeout_us,
            vrw: tuning.nav_vrw_mps_per_sqrt_s,
            ba_rw: tuning.nav_ba_rw_mps2_per_sqrt_s,
            p0_vel_mps: tuning.nav_p0_vel_mps,
            p0_ba_mps2: tuning.nav_p0_ba_mps2,
        }
    }

    pub fn bias_d_mps2(&self) -> f32 {
        self.x_d_vd_bd[2]
    }

    pub fn bias_d_sigma_mps2(&self) -> f32 {
        libm::sqrtf(self.p[2][2])
    }

    pub fn fused(&self) -> u32 {
        self.fused
    }

    pub fn rejected(&self) -> u32 {
        self.rejected
    }

    pub fn resets(&self) -> u32 {
        self.resets
    }

    pub fn predicts(&self) -> u32 {
        self.predicts
    }

    pub fn last_baro(&self) -> BaroInnovation {
        self.last_baro
    }

    pub fn initialised(&self) -> bool {
        self.init
    }

    fn step(
        &mut self,
        t_us: u64,
        q: [f32; 4],
        tilt: bool,
        f: [f32; 3],
        baro: Option<&BaroSample>,
        armed: bool,
    ) {
        if !tilt {
            return;
        }
        if self.init {
            self.propagate(t_us, q, f);
        }
        let baro =
            baro.filter(|b| b.reading.pressure_pa.is_finite() && b.reading.pressure_pa > 0.0);
        if let Some(b) = baro {
            let h_abs = isa_height_m(b.reading.pressure_pa);
            let datum = *self.datum_m.get_or_insert(h_abs);
            let h_b = h_abs - datum;
            if self.init {
                self.fuse(t_us, b.t_us, h_b, armed);
            } else {
                self.initialise(t_us, h_b);
            }
        }
        let finite = self
            .x_d_vd_bd
            .iter()
            .chain(self.p.iter().flatten())
            .all(|v| v.is_finite());
        if !finite {
            self.init = false;
        }
    }

    fn initialise(&mut self, t_us: u64, h_b: f32) {
        let sb = self.baro_sigma_m;
        self.x_d_vd_bd = [-h_b, 0.0, 0.0];
        self.p = [[0.0; 3]; 3];
        self.p[0][0] = sb * sb;
        self.p[1][1] = self.p0_vel_mps * self.p0_vel_mps;
        self.p[2][2] = self.p0_ba_mps2 * self.p0_ba_mps2;
        self.init = true;
        self.t_prev_us = t_us;
        self.since_predict_us = 0;
        self.last_aid_us = t_us;
        self.fused = self.fused.wrapping_add(1);
        self.last_baro = BaroInnovation { inn_meas: 0.0, var_meas2: sb * sb };
    }

    fn propagate(&mut self, t_us: u64, q: [f32; 4], f: [f32; 3]) {
        let dt_us = t_us.saturating_sub(self.t_prev_us).min(DT_MAX_US);
        self.t_prev_us = t_us;
        let dt = dt_us as f32 * 1e-6;
        let down = down_in_body_norm(q);
        let f_d: f32 = down.iter().zip(f).map(|(d, v)| d * v).sum();
        let [d, vd, bd] = self.x_d_vd_bd;
        let a_d = f_d + GRAVITY_MPS2 - bd;
        self.x_d_vd_bd = [d + vd * dt + 0.5 * a_d * dt * dt, vd + a_d * dt, bd];

        self.since_predict_us += dt_us;
        if self.since_predict_us < self.predict_us {
            return;
        }
        let t = self.since_predict_us as f32 * 1e-6;
        self.since_predict_us = 0;
        self.predicts = self.predicts.wrapping_add(1);
        let h = 0.5 * t * t;
        let [[a, b, c], [_, dd, e], [_, _, ff]] = self.p;
        let fp0 = [a + t * b - h * c, b + t * dd - h * e, c + t * e - h * ff];
        let fp1 = [b - t * c, dd - t * e, e - t * ff];
        let [f00, f01, f02] = fp0;
        let [_, f11, f12] = fp1;
        let vrw2 = self.vrw * self.vrw;
        let p00 = f00 + t * f01 - h * f02 + vrw2 * t * t * t / 3.0;
        let p01 = f01 - t * f02;
        let p02 = f02;
        let p11 = f11 - t * f12 + vrw2 * t;
        let p12 = f12;
        let p22 = ff + self.ba_rw * self.ba_rw * t;
        self.p = [[p00, p01, p02], [p01, p11, p12], [p02, p12, p22]];
        self.floor();
    }

    fn fuse(&mut self, t_us: u64, baro_t_us: u64, h_b: f32, armed: bool) {
        let tau = (t_us.saturating_sub(baro_t_us) + self.baro_delay_us) as f32 * 1e-6;
        let r = self.baro_sigma_m * self.baro_sigma_m;
        let p = self.p;
        let ph = p.map(|row| -row[0] + tau * row[1]);
        let [ph0, ph1, _] = ph;
        let s = -ph0 + tau * ph1 + r;
        let [d, vd, _] = self.x_d_vd_bd;
        let innov = h_b - (-d + vd * tau);
        let g = self.gate_sigma;
        self.last_baro = BaroInnovation { inn_meas: innov, var_meas2: s };
        if innov * innov <= g * g * s {
            for (xi, phi) in self.x_d_vd_bd.iter_mut().zip(ph) {
                *xi += phi / s * innov;
            }
            for (row, phi) in self.p.iter_mut().zip(ph) {
                for (pij, phj) in row.iter_mut().zip(ph) {
                    *pij -= phi * phj / s;
                }
            }
            self.symmetrise();
            self.floor();
            self.last_aid_us = t_us;
            self.fused = self.fused.wrapping_add(1);
            return;
        }
        self.rejected = self.rejected.wrapping_add(1);
        if t_us.saturating_sub(self.last_aid_us) >= self.aid_timeout_us {
            self.last_baro = BaroInnovation { inn_meas: -h_b - self.x_d_vd_bd[0], var_meas2: r };
            self.x_d_vd_bd[0] = -h_b;
            if !armed {
                self.x_d_vd_bd[1] = 0.0;
            }
            for row in self.p.iter_mut() {
                row[0] = 0.0;
            }
            self.p[0] = [r, 0.0, 0.0];
            self.last_aid_us = t_us;
            self.resets = self.resets.wrapping_add(1);
        }
    }

    fn symmetrise(&mut self) {
        let [[_, b, c], [b2, _, e], [c2, e2, _]] = self.p;
        let (b, c, e) = (0.5 * (b + b2), 0.5 * (c + c2), 0.5 * (e + e2));
        self.p[0][1] = b;
        self.p[1][0] = b;
        self.p[0][2] = c;
        self.p[2][0] = c;
        self.p[1][2] = e;
        self.p[2][1] = e;
    }

    fn floor(&mut self) {
        self.p[0][0] = self.p[0][0].max(0.0);
        self.p[1][1] = self.p[1][1].max(0.0);
        self.p[2][2] = self.p[2][2].max(0.0);
    }

    fn aided(&self, t_us: u64) -> bool {
        self.init && t_us.saturating_sub(self.last_aid_us) < self.aid_timeout_us
    }
}

#[derive(Clone, Copy, Debug)]
pub struct MahonyBaro {
    mahony: Mahony,
    vert: VertKf,
    armed: bool,
}

impl MahonyBaro {
    pub fn new(tuning: &Tuning) -> Self {
        MahonyBaro {
            mahony: Mahony::new(tuning),
            vert: VertKf::new(tuning),
            armed: false,
        }
    }

    pub fn vert(&self) -> &VertKf {
        &self.vert
    }
}

impl Estimator for MahonyBaro {
    fn update(&mut self, sensors: &Sensors) -> NavState {
        let mut nav = self.mahony.update(sensors);
        let v = &mut self.vert;
        v.step(
            nav.t_us,
            nav.attitude_quat,
            nav.valid.tilt,
            sensors.imu1.reading.accel_mps2,
            sensors.baro.as_ref(),
            self.armed,
        );
        let aided = nav.valid.tilt && v.aided(nav.t_us);
        if v.init {
            nav.position_m[2] = v.x_d_vd_bd[0];
            nav.velocity_mps[2] = v.x_d_vd_bd[1];
        }
        nav.valid.velocity_d = aided;
        nav.valid.position_d = aided;
        let (sigma_v, sigma_d) = if v.init {
            (libm::sqrtf(v.p[1][1]), libm::sqrtf(v.p[0][0]))
        } else {
            (f32::INFINITY, f32::INFINITY)
        };
        nav.sigma = Some(NavSigma {
            tilt_rad: f32::INFINITY,
            heading_rad: f32::INFINITY,
            velocity_ne_mps: f32::INFINITY,
            velocity_d_mps: sigma_v,
            position_ne_m: f32::INFINITY,
            position_d_m: sigma_d,
        });
        nav
    }

    fn set_armed(&mut self, armed: bool) {
        self.mahony.set_armed(armed);
        self.armed = armed;
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use crate::imu::{ImuReading, ImuSample};
    use fw_core::sample::BaroReading;
    use std::vec::Vec;

    const PERIOD_US: u64 = 1_250;
    const BARO_EVERY: u64 = 16;
    const LEVEL: [f32; 3] = [0.0, 0.0, -GRAVITY_MPS2];

    fn pressure_at(height_m: f64) -> f32 {
        let e = f64::from(GRAVITY_MPS2) / (f64::from(ISA_LAPSE_K_M) * f64::from(ISA_GAS_CONSTANT_J_PER_KG_K));
        let t0 = f64::from(ISA_T0_K);
        let t = t0 - f64::from(ISA_LAPSE_K_M) * height_m;
        (f64::from(ISA_P0_PA) * (t / t0).powf(e)) as f32
    }

    fn sensors(
        t_us: u64,
        gyro_rads: [f32; 3],
        accel_ms2: [f32; 3],
        pressure: Option<f32>,
    ) -> Sensors {
        let seq = (t_us / PERIOD_US) as u32;
        Sensors {
            imu1: ImuSample {
                reading: ImuReading {
                    gyro_rads,
                    accel_mps2: accel_ms2,
                    temperature_c: 0.0,
                },
                t_us,
                seq,
            },
            imu2: None,
            baro: pressure.map(|pressure_pa| BaroSample {
                reading: BaroReading {
                    pressure_pa,
                    temperature_c: 15.0,
                },
                t_us,
                seq,
            }),
            mag: None,
            gnss: None,
            external: None,
        }
    }

    fn drive(
        e: &mut MahonyBaro,
        k0: u64,
        steps: u64,
        baro: impl Fn(f64) -> Option<f32>,
    ) -> Vec<NavState> {
        (k0..k0 + steps)
            .map(|k| {
                let t = k * PERIOD_US;
                let p = if k % BARO_EVERY == 0 {
                    baro(t as f64 * 1e-6)
                } else {
                    None
                };
                e.update(&sensors(t, [0.0; 3], LEVEL, p))
            })
            .collect()
    }

    fn check_finite(nav: &NavState) {
        let values = nav
            .attitude_quat
            .iter()
            .chain(&nav.rates_rads)
            .chain(&nav.velocity_mps)
            .chain(&nav.position_m);
        assert!(values.into_iter().all(|v| v.is_finite()), "{nav:?}");
        let s = nav.sigma.expect("MahonyBaro always gives sigmas");
        assert!(
            !nav.valid.velocity_d || s.velocity_d_mps.is_finite(),
            "{nav:?}"
        );
        assert!(
            !nav.valid.position_d || s.position_d_m.is_finite(),
            "{nav:?}"
        );
        assert!(!nav.valid.heading && !nav.valid.velocity_ne && !nav.valid.position_ne);
        assert_eq!((s.tilt_rad, s.heading_rad), (f32::INFINITY, f32::INFINITY));
        assert_eq!(
            (s.velocity_ne_mps, s.position_ne_m),
            (f32::INFINITY, f32::INFINITY)
        );
    }

    const RECORD_BYTES: usize = 33;
    const GROUND_RUN: &[u8] = include_bytes!("../../../testdata/ground-run-20261120.bin");

    #[test]
    fn a1_attitude_rates_and_flags_are_mahonys_bit_for_bit() {
        let f32_at = |r: &[u8], o: usize| f32::from_le_bytes(r[o..o + 4].try_into().unwrap());
        let rows: Vec<(u64, [f32; 3], [f32; 3], bool)> = GROUND_RUN
            .chunks_exact(RECORD_BYTES)
            .map(|r| {
                let t_us = u64::from_le_bytes(r[0..8].try_into().unwrap());
                (
                    t_us,
                    [f32_at(r, 8), f32_at(r, 12), f32_at(r, 16)],
                    [f32_at(r, 20), f32_at(r, 24), f32_at(r, 28)],
                    r[32] != 0,
                )
            })
            .collect();
        assert_eq!(rows.len(), 12_075);
        let tuning = Tuning::DEFAULT;
        let (mut m, mut mb, mut perturbed) = (
            Mahony::new(&tuning),
            MahonyBaro::new(&tuning),
            Mahony::new(&tuning),
        );
        let same = |a: &NavState, b: &NavState| {
            a.attitude_quat.map(f32::to_bits) == b.attitude_quat.map(f32::to_bits)
                && a.rates_rads.map(f32::to_bits) == b.rates_rads.map(f32::to_bits)
                && a.valid.tilt == b.valid.tilt
                && a.valid.rates == b.valid.rates
        };
        let (mut differ, mut aided) = (0, 0);
        for (i, &(t_us, gyro, accel, armed)) in rows.iter().enumerate() {
            let p = (i as u64 % BARO_EVERY == 0).then_some(ISA_P0_PA);
            let s = sensors(t_us, gyro, accel, p);
            m.set_armed(armed);
            mb.set_armed(armed);
            perturbed.set_armed(armed);
            let (a, b) = (m.update(&s), mb.update(&s));
            assert!(same(&a, &b), "record {i}: Mahony {a:?} MahonyBaro {b:?}");
            aided += usize::from(b.valid.position_d);
            let mut sp = s;
            if i == 1000 {
                sp.imu1.reading.gyro_rads[0] = f32::from_bits(gyro[0].to_bits() + 1);
            }
            differ += usize::from(!same(&perturbed.update(&sp), &b));
        }
        std::println!(
            "a1: {} records identical; VertKf aided on {aided}; negative control differs on {differ}",
            rows.len()
        );
        assert!(aided > 10_000, "VertKf was not exercised: {aided}");
        assert!(
            differ > 0,
            "negative control: a perturbed input must change Mahony's output"
        );
    }

    #[test]
    fn a5_flags_drop_at_the_timeout_and_return_at_the_first_fusion() {
        let t = Tuning::DEFAULT;
        let mut e = MahonyBaro::new(&t);
        let still = |_| Some(pressure_at(0.0));
        let k_baro = 2_000_000 / PERIOD_US;
        let navs = drive(&mut e, 0, k_baro, still);
        assert!(navs.last().unwrap().valid.position_d && navs.last().unwrap().valid.velocity_d);
        let last_fusion_us = (k_baro - 1) / BARO_EVERY * BARO_EVERY * PERIOD_US;
        let k_none = (t.nav_aid_timeout_us + 1_000_000) / PERIOD_US;
        let quiet = drive(&mut e, k_baro, k_none, |_| None);
        let drop = quiet
            .iter()
            .find(|n| !n.valid.position_d)
            .expect("flags drop")
            .t_us;
        assert!(
            quiet
                .iter()
                .all(|n| n.valid.position_d == n.valid.velocity_d && n.valid.tilt)
        );
        assert!(
            quiet
                .iter()
                .skip_while(|n| n.t_us < drop)
                .all(|n| !n.valid.position_d)
        );
        let late = drop - last_fusion_us;
        std::println!(
            "a5: flags dropped {late} us after the last fusion (timeout {} us)",
            t.nav_aid_timeout_us
        );
        assert!(
            late >= t.nav_aid_timeout_us && late < t.nav_aid_timeout_us + PERIOD_US,
            "dropped after {late} us"
        );
        let (fused, resets) = (e.vert().fused(), e.vert().resets());
        let k_back = k_baro + k_none;
        let back = drive(&mut e, k_back, 2 * BARO_EVERY, still);
        let first = back
            .iter()
            .position(|n| n.valid.position_d)
            .expect("flags return");
        assert_eq!(
            (k_back + first as u64) % BARO_EVERY,
            0,
            "not at a barometer sample"
        );
        assert!(back[..first].iter().all(|n| !n.valid.position_d));
        assert_eq!(
            e.vert().resets(),
            resets,
            "returned by a reset, not a fusion"
        );
        assert!(e.vert().fused() > fused);
    }

    fn step_fault(armed: bool, climb_ms: f64) -> (MahonyBaro, Vec<NavState>, u64, f32) {
        step_fault_with(&Tuning { nav_baro_sigma_m: 0.5, ..Tuning::DEFAULT }, armed, climb_ms)
    }

    fn step_fault_with(t: &Tuning, armed: bool, climb_ms: f64) -> (MahonyBaro, Vec<NavState>, u64, f32) {
        let step_m = f64::from(4.0 * t.nav_gate_sigma_ratio * t.nav_baro_sigma_m);
        let mut e = MahonyBaro::new(t);
        e.set_armed(armed);
        let k0 = 10_000_000 / PERIOD_US;
        let ok = drive(&mut e, 0, k0, |s| Some(pressure_at(climb_ms * s)));
        assert!(ok.last().unwrap().valid.position_d);
        let navs = drive(
            &mut e,
            k0,
            (t.nav_aid_timeout_us + 1_000_000) / PERIOD_US,
            |s| Some(pressure_at(climb_ms * s + step_m)),
        );
        let datum = isa_height_m(pressure_at(0.0));
        (e, navs, k0, isa_height_m(pressure_at(step_m)) - datum)
    }

    #[test]
    fn a6_a_held_step_fault_is_rejected_then_reset_at_the_timeout() {
        let t = Tuning::DEFAULT;
        let (e, navs, k0, h_b) = step_fault(false, 0.0);
        assert_eq!(e.vert().resets(), 1, "Src 6: one height reset");
        assert!(e.vert().rejected() as u64 >= t.nav_aid_timeout_us / PERIOD_US / BARO_EVERY);
        let reset = navs
            .iter()
            .position(|n| n.position_m[2] == -h_b)
            .expect("D set to the barometer");
        let after_us = navs[reset].t_us - (k0 - BARO_EVERY) * PERIOD_US;
        std::println!(
            "a6: reset {after_us} us after the last accepted sample; h_b {h_b} m; rejected {}",
            e.vert().rejected()
        );
        assert!(
            after_us >= t.nav_aid_timeout_us
                && after_us < t.nav_aid_timeout_us + BARO_EVERY * PERIOD_US
        );
        for n in &navs[reset..] {
            assert!((n.position_m[2] + h_b).abs() < 1e-3, "{n:?}");
            assert!(n.valid.position_d && n.valid.velocity_d);
            check_finite(n);
        }
    }

    #[test]
    fn a6_b_held_step_fault_at_the_default_tuning_is_rejected_then_reset() {
        let t = Tuning::DEFAULT;
        let (e, navs, _, h_b) = step_fault_with(&t, false, 0.0);
        assert_eq!(e.vert().resets(), 1, "Src 6: one height reset");
        assert!(e.vert().rejected() as u64 >= t.nav_aid_timeout_us / PERIOD_US / BARO_EVERY);
        let reset = navs.iter().position(|n| n.position_m[2] == -h_b).expect("D set to the barometer");
        for n in &navs[reset..] {
            assert!((n.position_m[2] + h_b).abs() < 1e-3, "{n:?}");
            check_finite(n);
        }
    }

    #[test]
    fn a8_a_reset_disarmed_zeroes_vd_and_armed_keeps_it() {
        for armed in [false, true] {
            let (e, navs, _, _) = step_fault(armed, 1.0);
            assert_eq!(e.vert().resets(), 1);
            let i = navs
                .windows(2)
                .position(|w| (w[1].position_m[2] - w[0].position_m[2]).abs() > 1.0)
                .unwrap()
                + 1;
            let (before, at) = (navs[i - 1].velocity_mps[2], navs[i].velocity_mps[2]);
            std::println!("a8: armed {armed}: vD {before} m/s before the reset, {at} m/s after");
            assert!((before + 1.0).abs() < 0.1, "vD before {before}");
            if armed {
                assert!((at - before).abs() < 1e-3, "vD {before} -> {at}");
            } else {
                assert_eq!(at, 0.0);
            }
        }
    }

    #[test]
    fn a7_bad_pressures_are_ignored_and_every_field_stays_finite() {
        let t = Tuning::DEFAULT;
        let bad = [f32::NAN, 0.0, -1.0, f32::INFINITY, f32::NEG_INFINITY];
        let (mut a, mut b) = (MahonyBaro::new(&t), MahonyBaro::new(&t));
        let n = 4_000_000 / PERIOD_US;
        for k in 0..n {
            let tk = k * PERIOD_US;
            let j = k / BARO_EVERY;
            let p = (k % BARO_EVERY == 0).then(|| {
                if j % 3 == 0 {
                    bad[(j / 3) as usize % bad.len()]
                } else {
                    pressure_at(0.0)
                }
            });
            let missing = p.filter(|x| x.is_finite() && *x > 0.0);
            let na = a.update(&sensors(tk, [0.0; 3], LEVEL, p));
            let nb = b.update(&sensors(tk, [0.0; 3], LEVEL, missing));
            assert_eq!(na, nb, "step {k}");
            check_finite(&na);
        }
        assert_eq!(
            (a.vert().fused(), a.vert().rejected()),
            (b.vert().fused(), b.vert().rejected())
        );
        assert!(a.vert().initialised() && a.vert().rejected() == 0);
    }

    #[test]
    fn a_non_finite_state_reinitialises_the_vertical_filter_only() {
        let t = Tuning::DEFAULT;
        let mut e = MahonyBaro::new(&t);
        let mut m = Mahony::new(&t);
        let k0 = 1_000_000 / PERIOD_US;
        drive(&mut e, 0, k0, |_| Some(pressure_at(0.0)));
        e.vert.x_d_vd_bd[1] = f32::NAN;
        let navs = drive(&mut e, k0, BARO_EVERY, |_| Some(pressure_at(1.0)));
        assert!(!navs[0].valid.position_d && !navs[0].valid.velocity_d && navs[0].valid.tilt);
        assert!(navs[1..].iter().all(|n| !n.valid.position_d));
        navs.iter().for_each(check_finite);
        let n = drive(&mut e, k0 + BARO_EVERY, 1, |_| Some(pressure_at(1.0)))[0];
        let h_b = isa_height_m(pressure_at(1.0)) - isa_height_m(pressure_at(0.0));
        assert!(
            n.valid.position_d && n.position_m[2] == -h_b && n.velocity_mps[2] == 0.0,
            "{n:?}"
        );
        let mut last = None;
        for k in 0..=k0 + BARO_EVERY {
            last = Some(m.update(&sensors(k * PERIOD_US, [0.0; 3], LEVEL, None)));
        }
        assert_eq!(last.unwrap().attitude_quat, n.attitude_quat);
    }

    #[test]
    fn isa_height_m_inverts_the_pressure_law() {
        for h in [0.0, 10.0, 100.0, 1_000.0, 3_000.0] {
            let got = isa_height_m(pressure_at(h));
            assert!((f64::from(got) - h).abs() < 0.1, "{h} m: {got}");
        }
    }

    #[test]
    fn the_vertical_filter_holds_nothing_before_tilt_and_initialises_at_the_first_sample_after_it() {
        let t = Tuning::DEFAULT;
        let sigma2 = t.nav_baro_sigma_m * t.nav_baro_sigma_m;
        let mut e = MahonyBaro::new(&t);
        for k in 0..64 {
            let p = (k % BARO_EVERY == 0).then(|| pressure_at(0.0));
            e.update(&sensors(k * PERIOD_US, [0.0; 3], LEVEL.map(|v| 2.0 * v), p));
        }
        let v = e.vert();
        assert_eq!((v.initialised(), v.fused(), v.predicts()), (false, 0, 0));
        assert_eq!(v.x_d_vd_bd, [0.0; 3]);
        let mut e = MahonyBaro::new(&t);
        drive(&mut e, 0, 112, |_| None);
        let v = e.vert();
        assert_eq!((v.initialised(), v.fused(), v.predicts()), (false, 0, 0));
        drive(&mut e, 112, 1, |_| Some(pressure_at(100.0)));
        let v = e.vert();
        assert_eq!((v.initialised(), v.fused(), v.predicts()), (true, 1, 0));
        assert_eq!(v.x_d_vd_bd, [0.0; 3]);
        assert_eq!(v.last_baro(), BaroInnovation { inn_meas: 0.0, var_meas2: sigma2 });
        assert_eq!(v.p[0][0], sigma2);
        assert_eq!(v.p[1][1], t.nav_p0_vel_mps * t.nav_p0_vel_mps);
        assert_eq!(v.p[2][2], t.nav_p0_ba_mps2 * t.nav_p0_ba_mps2);
        assert_eq!(v.bias_d_mps2(), 0.0);
        assert!((v.bias_d_sigma_mps2() - t.nav_p0_ba_mps2).abs() < 1e-6);
    }

    #[test]
    fn the_covariance_is_propagated_once_per_nav_predict_us_of_imu_time() {
        let t = Tuning::DEFAULT;
        let mut e = MahonyBaro::new(&t);
        drive(&mut e, 0, 112, |_| None);
        drive(&mut e, 112, 1, |_| Some(pressure_at(0.0)));
        let per = t.nav_predict_us.div_ceil(PERIOD_US);
        assert_eq!(per * PERIOD_US, t.nav_predict_us);
        drive(&mut e, 113, 100 * per, |_| None);
        assert_eq!(e.vert().predicts(), 100);
    }

    #[test]
    fn a_height_reset_zeroes_the_d_row_and_column_and_reports_its_change_and_variance() {
        let t = Tuning::DEFAULT;
        let step_m = f64::from(4.0 * t.nav_gate_sigma_ratio * t.nav_baro_sigma_m);
        let r = t.nav_baro_sigma_m * t.nav_baro_sigma_m;
        let mut e = MahonyBaro::new(&t);
        let (mut k, mut d_before) = (0, 0.0);
        while e.vert().resets() == 0 {
            assert!(k * PERIOD_US < 30_000_000, "no reset");
            let h = match k * PERIOD_US {
                0..2_000_000 => 0.0,
                2_000_000..4_000_000 => 1.0,
                _ => 1.0 + step_m,
            };
            let p = (k % BARO_EVERY == 0).then(|| pressure_at(h));
            d_before = e.vert.x_d_vd_bd[0];
            e.update(&sensors(k * PERIOD_US, [0.0; 3], LEVEL, p));
            let m = e.vert.p;
            for i in 0..3 {
                assert!(m[i][i] >= 0.0, "step {k}: {m:?}");
                for j in 0..3 {
                    assert_eq!(m[i][j], m[j][i], "step {k}");
                }
            }
            k += 1;
        }
        assert_eq!(e.vert.p[0], [r, 0.0, 0.0]);
        assert_eq!((e.vert.p[1][0], e.vert.p[2][0]), (0.0, 0.0));
        let BaroInnovation { inn_meas: change, var_meas2: variance } = e.vert().last_baro();
        assert_eq!(variance, r);
        assert!(d_before < -0.9, "D before the reset {d_before}");
        assert!((e.vert.x_d_vd_bd[0] - d_before - change).abs() < 1e-3, "{change}");
    }
}
