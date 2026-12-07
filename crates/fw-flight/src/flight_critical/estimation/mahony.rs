use crate::gnc::{Estimator, NavState, Sensors, Valid};
use crate::quat::{cross_any, down_in_body_norm, mul_quat, normalise_quat, pt1_any};
use crate::tuning::Tuning;
use fw_core::calib::GRAVITY_MPS2;

pub const KP_ARMED_PER_S: f32 = 0.25;
pub const KP_DISARMED_PER_S: f32 = 2.5;
pub const ACCEL_MIN_G: f32 = 0.9;
pub const ACCEL_MAX_G: f32 = 1.1;
pub const DT_MAX_US: u64 = 5_000;

const _: () = assert!(KP_DISARMED_PER_S == 10.0 * KP_ARMED_PER_S);
const _: () = assert!(ACCEL_MIN_G < ACCEL_MAX_G);

#[derive(Clone, Copy, Debug)]
pub struct Mahony {
    q: [f32; 4],
    rates_rads: [f32; 3],
    t_prev_us: Option<u64>,
    tilt: bool,
    armed: bool,
    accel_lpf_mps2: [f32; 3],
    gyro_lpf_hz: f32,
    accel_lpf_hz: f32,
}

impl Mahony {
    pub fn new(tuning: &Tuning) -> Self {
        Mahony {
            q: [1.0, 0.0, 0.0, 0.0],
            rates_rads: [0.0; 3],
            t_prev_us: None,
            tilt: false,
            armed: false,
            accel_lpf_mps2: [0.0; 3],
            gyro_lpf_hz: tuning.ins_gyro_lpf_hz,
            accel_lpf_hz: tuning.ins_accel_lpf_hz,
        }
    }
}

impl Estimator for Mahony {
    fn update(&mut self, sensors: &Sensors) -> NavState {
        let imu = &sensors.imu1;
        let t_us = imu.t_us;
        let omega = imu.reading.gyro_rads;
        let f = imu.reading.accel_mps2;
        let dt = match self.t_prev_us {
            Some(prev) => t_us.saturating_sub(prev).min(DT_MAX_US) as f32 * 1e-6,
            None => 0.0,
        };

        match self.t_prev_us {
            Some(_) => {
                let [r0, r1, r2] = self.rates_rads;
                let [w0, w1, w2] = omega;
                let hz = self.gyro_lpf_hz;
                self.rates_rads = [
                    pt1_any(r0, w0, dt, hz),
                    pt1_any(r1, w1, dt, hz),
                    pt1_any(r2, w2, dt, hz),
                ];
                let hz = self.accel_lpf_hz;
                for (a, x) in self.accel_lpf_mps2.iter_mut().zip(f) {
                    *a = pt1_any(*a, x, dt, hz);
                }
            }
            None => {
                self.rates_rads = omega;
                self.accel_lpf_mps2 = f;
            }
        }
        self.t_prev_us = Some(t_us);

        let fl = self.accel_lpf_mps2;
        let norm = libm::sqrtf(fl.iter().map(|v| v * v).sum());
        let accepted = (ACCEL_MIN_G * GRAVITY_MPS2..=ACCEL_MAX_G * GRAVITY_MPS2).contains(&norm);
        let d_meas = fl.map(|v| -v / norm);

        if !self.tilt {
            let [dx, dy, dz] = d_meas;
            if accepted && dz > 0.0 {
                self.q = normalise_quat([1.0 + dz, dy, -dx, 0.0]);
                self.tilt = true;
            }
        } else {
            let e = if accepted {
                cross_any(d_meas, down_in_body_norm(self.q))
            } else {
                [0.0; 3]
            };
            let kp = if self.armed { KP_ARMED_PER_S } else { KP_DISARMED_PER_S };
            let [wx, wy, wz] = omega;
            let [ex, ey, ez] = e;
            let q_dot = mul_quat(self.q, [0.0, wx + kp * ex, wy + kp * ey, wz + kp * ez]);
            let mut q = self.q;
            for (qi, di) in q.iter_mut().zip(q_dot) {
                *qi += 0.5 * dt * di;
            }
            q = normalise_quat(q);
            if q[0] < 0.0 {
                q = q.map(|v| -v);
            }
            self.q = q;
        }

        NavState {
            t_us,
            attitude_quat: self.q,
            rates_rads: self.rates_rads,
            velocity_mps: [0.0; 3],
            position_m: [0.0; 3],
            valid: Valid {
                tilt: self.tilt,
                rates: true,
                ..Valid::NONE
            },
            sigma: None,
        }
    }

    fn set_armed(&mut self, armed: bool) {
        self.armed = armed;
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use crate::imu::{ImuReading, ImuSample};

    const PERIOD_US: u64 = 1_250;

    fn sensors(t_us: u64, gyro_rads: [f32; 3], accel_ms2: [f32; 3]) -> Sensors {
        Sensors {
            imu1: ImuSample {
                reading: ImuReading {
                    gyro_rads,
                    accel_mps2: accel_ms2,
                    temperature_c: 0.0,
                },
                t_us,
                seq: (t_us / PERIOD_US) as u32,
            },
            imu2: None,
            baro: None,
            mag: None,
            gnss: None,
            external: None,
        }
    }

    fn roll(q: [f32; 4]) -> f32 {
        let [w, x, y, z] = q;
        (2.0 * (w * x + y * z)).atan2(1.0 - 2.0 * (x * x + y * y))
    }

    fn angle(a: [f32; 4], b: [f32; 4]) -> f32 {
        2.0 * a
            .iter()
            .zip(b)
            .map(|(x, y)| (x - y) * (x - y))
            .sum::<f32>()
            .sqrt()
    }

    fn check(nav: &NavState, t_us: u64) {
        let q = nav.attitude_quat;
        let n: f32 = q.iter().map(|v| v * v).sum::<f32>().sqrt();
        assert!((n - 1.0).abs() < 1e-6, "|q| = {n} at {t_us}");
        assert!(q[0] >= 0.0, "w < 0 at {t_us}");
        assert!(
            nav.valid.tilt && nav.valid.rates && !nav.valid.heading,
            "{:?}",
            nav.valid
        );
        assert!(!nav.valid.velocity_ne && !nav.valid.velocity_d);
        assert!(!nav.valid.position_ne && !nav.valid.position_d);
        assert_eq!(nav.sigma, None);
        assert_eq!(nav.t_us, t_us);
    }

    #[test]
    fn mahony_converges_to_gravity_with_a_unit_quaternion() {
        let phi = 20.0f32.to_radians();
        let f = [0.0, -GRAVITY_MPS2 * phi.sin(), -GRAVITY_MPS2 * phi.cos()];
        let mut m = Mahony::new(&Tuning::DEFAULT);
        let mut t = 0;
        for _ in 0..1600 {
            let nav = m.update(&sensors(t, [0.0; 3], f));
            check(&nav, t);
            let r = roll(nav.attitude_quat);
            assert!(
                (r - phi).abs() < 0.1f32.to_radians(),
                "roll {} deg at {t}",
                r.to_degrees()
            );
            t += PERIOD_US;
        }
        let held = m.update(&sensors(t, [0.0; 3], f)).attitude_quat;
        t += PERIOD_US;
        let f2 = [f[0], -f[1], f[2]];
        let tol_rad = 0.1f32.to_radians();
        for (name, scale, dir) in [("2 g", 2.0, f2), ("0.5 g", 0.5, f2), ("0 g", 0.0, f)] {
            let mut e = Mahony::new(&Tuning::DEFAULT);
            let mut te = 0;
            let mut before = [0.0; 4];
            for _ in 0..1600 {
                before = e.update(&sensors(te, [0.0; 3], f)).attitude_quat;
                te += PERIOD_US;
            }
            let mut worst = 0.0f32;
            let mut end = before;
            for _ in 0..200 {
                let nav = e.update(&sensors(te, [0.0; 3], dir.map(|v| scale * v)));
                check(&nav, te);
                assert!(
                    nav.attitude_quat.iter().all(|v| v.is_finite()),
                    "{name}: {:?}",
                    nav.attitude_quat
                );
                end = nav.attitude_quat;
                worst = worst.max(angle(end, before));
                te += PERIOD_US;
            }
            std::println!(
                "hold {name}: attitude change at the end {:.5} deg, largest during {:.5} deg",
                angle(end, before).to_degrees(),
                worst.to_degrees()
            );
            assert!(
                angle(end, before) <= tol_rad,
                "hold {name}: moved {} deg",
                angle(end, before).to_degrees()
            );
        }
        let before = roll(held);
        let mut nav = m.update(&sensors(t, [0.0; 3], [0.0; 3]));
        for _ in 0..80 {
            t += PERIOD_US;
            nav = m.update(&sensors(t, [1.0, 0.0, 0.0], [0.0; 3]));
            check(&nav, t);
        }
        let gained = roll(nav.attitude_quat) - before;
        assert!((gained - 0.1).abs() < 0.001, "gained {gained} rad");
        for _ in 0..2400 {
            t += PERIOD_US;
            nav = m.update(&sensors(t, [0.0; 3], f));
            check(&nav, t);
        }
        let r = roll(nav.attitude_quat);
        assert!(
            (r - phi).abs() < 0.1f32.to_radians(),
            "roll {} deg",
            r.to_degrees()
        );
    }

    fn pitch(q: [f32; 4]) -> f32 {
        let [w, x, y, z] = q;
        (2.0 * (w * y - z * x)).asin()
    }

    const RECORD_BYTES: usize = 33;
    const GROUND_RUN: &[u8] = include_bytes!("../../../testdata/ground-run-20261120.bin");

    #[test]
    fn tilt_holds_on_the_ground_with_the_motors_running() {
        assert_eq!(GROUND_RUN.len() % RECORD_BYTES, 0);
        let records = GROUND_RUN.len() / RECORD_BYTES;
        assert_eq!(records, 12_075);
        let f32_at = |r: &[u8], o: usize| f32::from_le_bytes(r[o..o + 4].try_into().unwrap());
        let rows: std::vec::Vec<(u64, [f32; 3], [f32; 3], bool)> = GROUND_RUN
            .chunks_exact(RECORD_BYTES)
            .map(|r| {
                let t_us = u64::from_le_bytes(r[0..8].try_into().unwrap());
                let gyro = [f32_at(r, 8), f32_at(r, 12), f32_at(r, 16)];
                let accel = [f32_at(r, 20), f32_at(r, 24), f32_at(r, 28)];
                (t_us, gyro, accel, r[32] != 0)
            })
            .collect();

        let mut mean = [0.0f64; 3];
        for (_, _, a, _) in &rows {
            for (m, v) in mean.iter_mut().zip(a) {
                *m += f64::from(*v) / records as f64;
            }
        }
        let [dx, dy, dz] = mean.map(|v| -v);
        let ref_roll = dy.atan2(dz).to_degrees();
        let ref_pitch = (-dx).atan2(dy.hypot(dz)).to_degrees();

        let mut m = Mahony::new(&Tuning::DEFAULT);
        let (mut worst_roll, mut worst_pitch) = (0.0f64, 0.0f64);
        let mut seen_armed = false;
        for (t_us, gyro, accel, armed) in rows {
            m.set_armed(armed);
            let nav = m.update(&sensors(t_us, gyro, accel));
            seen_armed |= armed;
            if seen_armed {
                let r = f64::from(roll(nav.attitude_quat).to_degrees());
                let p = f64::from(pitch(nav.attitude_quat).to_degrees());
                worst_roll = worst_roll.max((r - ref_roll).abs());
                worst_pitch = worst_pitch.max((p - ref_pitch).abs());
            }
        }
        std::println!(
            "reference roll {ref_roll:.3} pitch {ref_pitch:.3} deg; largest error roll {worst_roll:.3} pitch {worst_pitch:.3} deg"
        );
        assert!(seen_armed);
        assert!(worst_roll <= 0.5, "roll error {worst_roll} deg");
        assert!(worst_pitch <= 0.5, "pitch error {worst_pitch} deg");
    }

    fn settled_at(m: &mut Mahony, f: [f32; 3], steps: usize) -> ([f32; 4], u64) {
        let mut t = 0;
        let mut q = [1.0, 0.0, 0.0, 0.0];
        for _ in 0..steps {
            q = m.update(&sensors(t, [0.0; 3], f)).attitude_quat;
            t += PERIOD_US;
        }
        (q, t)
    }

    fn tilted(deg: f32) -> [f32; 3] {
        let phi = deg.to_radians();
        [0.0, -GRAVITY_MPS2 * phi.sin(), -GRAVITY_MPS2 * phi.cos()]
    }

    #[test]
    fn a_disarmed_filter_corrects_several_times_faster_than_an_armed_one() {
        let moved = |armed: bool| {
            let mut m = Mahony::new(&Tuning::DEFAULT);
            m.set_armed(armed);
            let (before, mut t) = settled_at(&mut m, tilted(20.0), 100);
            let mut after = before;
            for _ in 0..100 {
                after = m.update(&sensors(t, [0.0; 3], tilted(25.0))).attitude_quat;
                t += PERIOD_US;
            }
            angle(after, before)
        };
        let ratio = moved(false) / moved(true);
        assert!(ratio > 5.0 && ratio < 10.0, "disarmed/armed {ratio}");
    }

    #[test]
    fn the_tilt_starts_at_the_first_accepted_downward_sample_and_is_never_cleared() {
        let level = |scale: f32| [0.0, 0.0, -scale * GRAVITY_MPS2];
        for (f, starts, name) in [
            (level(0.85), false, "0.85 g"),
            (level(0.95), true, "0.95 g"),
            (level(1.05), true, "1.05 g"),
            (level(1.15), false, "1.15 g"),
            (level(-1.0), false, "up"),
            (level(ACCEL_MIN_G), true, "the lower edge"),
            (level(ACCEL_MAX_G), true, "the upper edge"),
        ] {
            let nav = Mahony::new(&Tuning::DEFAULT).update(&sensors(0, [0.0; 3], f));
            assert_eq!(nav.valid.tilt, starts, "{name}");
            if !starts {
                assert_eq!(nav.attitude_quat, [1.0, 0.0, 0.0, 0.0], "{name}");
            }
        }
        let mut m = Mahony::new(&Tuning::DEFAULT);
        let (_, mut t) = settled_at(&mut m, level(1.0), 10);
        for _ in 0..200 {
            assert!(m.update(&sensors(t, [0.0; 3], level(3.0))).valid.tilt);
            t += PERIOD_US;
        }
    }

    #[test]
    fn the_first_accepted_sample_is_the_shortest_rotation_to_down_with_no_yaw() {
        let n = 0.94f32.sqrt();
        let d = [0.3 / n, -0.2 / n, 0.9 / n];
        let f = d.map(|v| -GRAVITY_MPS2 * v);
        let q = Mahony::new(&Tuning::DEFAULT).update(&sensors(0, [0.0; 3], f)).attitude_quat;
        assert_eq!(q[3], 0.0);
        assert!(q[0] > 0.0);
        let down = down_in_body_norm(q);
        for (a, b) in down.iter().zip(d) {
            assert!((a - b).abs() < 1e-5, "{down:?} vs {d:?}");
        }
    }

    #[test]
    fn the_window_gates_the_filtered_accelerometer_not_the_raw_sample() {
        let f = tilted(20.0);
        let mut m = Mahony::new(&Tuning::DEFAULT);
        let (before, t) = settled_at(&mut m, f, 1600);
        let spike = [0.0, -2.0 * f[1], 2.0 * f[2]];
        let after = m.update(&sensors(t, [0.0; 3], spike)).attitude_quat;
        assert!(angle(after, before) > 1e-5, "{}", angle(after, before));
    }

    #[test]
    fn a_gap_longer_than_dt_max_integrates_only_dt_max() {
        let f = tilted(20.0);
        let mut m = Mahony::new(&Tuning::DEFAULT);
        let (before, t) = settled_at(&mut m, f, 1600);
        let nav = m.update(&sensors(t + 10 * DT_MAX_US, [1.0, 0.0, 0.0], f));
        let gained = roll(nav.attitude_quat) - roll(before);
        let capped = DT_MAX_US as f32 * 1e-6;
        assert!((gained - capped).abs() < 1e-4, "gained {gained} rad, capped {capped}");
    }

    #[test]
    fn rates_start_at_the_gyro_and_follow_it_as_a_pt1() {
        let f = [0.0, 0.0, -GRAVITY_MPS2];
        let gyro = [1.0, 2.0, 3.0];
        let mut m = Mahony::new(&Tuning::DEFAULT);
        assert_eq!(m.update(&sensors(0, gyro, f)).rates_rads, gyro);
        let next = m.update(&sensors(PERIOD_US, [0.0; 3], f)).rates_rads;
        let rc = 1.0 / (2.0 * std::f32::consts::PI * Tuning::DEFAULT.ins_gyro_lpf_hz);
        let dt = PERIOD_US as f32 * 1e-6;
        for (r, w) in next.iter().zip(gyro) {
            assert!((r - w * (1.0 - dt / (dt + rc))).abs() < 1e-5, "{next:?}");
        }
    }

    #[test]
    fn the_quaternion_helpers_follow_their_stated_conventions() {
        use crate::quat::conj_quat;
        let (i, j, k) = ([0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]);
        let neg = |q: [f32; 4]| q.map(|v| -v);
        assert_eq!(mul_quat(i, j), k);
        assert_eq!(mul_quat(j, k), i);
        assert_eq!(mul_quat(k, i), j);
        assert_eq!(mul_quat(j, i), neg(k));
        assert_eq!(mul_quat(k, j), neg(i));
        assert_eq!(mul_quat(i, k), neg(j));
        assert_eq!(conj_quat([1.0, 2.0, 3.0, 4.0]), [1.0, -2.0, -3.0, -4.0]);
        assert_eq!(normalise_quat([0.0; 4]), [1.0, 0.0, 0.0, 0.0]);
        assert_eq!(normalise_quat([f32::NAN, 0.0, 0.0, 0.0]), [1.0, 0.0, 0.0, 0.0]);
        assert_eq!(normalise_quat([0.0, 0.0, 4.0, 0.0]), [0.0, 0.0, 1.0, 0.0]);
        assert_eq!(cross_any([1.0, 0.0, 0.0], [0.0, 1.0, 0.0]), [0.0, 0.0, 1.0]);
        assert_eq!(cross_any([1.0, 2.0, 3.0], [4.0, 5.0, 6.0]), [-3.0, 6.0, -3.0]);
        let half = 0.5f32.sqrt();
        let down = down_in_body_norm([half, half, 0.0, 0.0]);
        for (a, b) in down.iter().zip([0.0, 1.0, 0.0]) {
            assert!((a - b).abs() < 1e-6, "{down:?}");
        }
        let pitched = down_in_body_norm([half, 0.0, half, 0.0]);
        for (a, b) in pitched.iter().zip([-1.0, 0.0, 0.0]) {
            assert!((a - b).abs() < 1e-6, "{pitched:?}");
        }
        let hz = 10.0;
        let rc = 1.0 / (2.0 * std::f32::consts::PI * hz);
        assert!((pt1_any(0.0, 1.0, rc, hz) - 0.5).abs() < 1e-6);
    }
}
