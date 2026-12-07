#![allow(clippy::indexing_slicing, clippy::needless_range_loop, reason = "fixed-size filter arrays indexed by constants and bounded loops")]

use fw_core::calib::GRAVITY_MPS2;
use libm::{cosf, sinf, sqrtf};

pub const N: usize = 15;
pub const ATT: usize = 0;
pub const VEL: usize = 3;
pub const POS: usize = 6;
pub const GYRO_BIAS: usize = 9;
pub const ACCEL_BIAS: usize = 12;
const _: () = assert!(VEL == ATT + 3 && POS == VEL + 3 && GYRO_BIAS == POS + 3 && ACCEL_BIAS == GYRO_BIAS + 3 && N == ACCEL_BIAS + 3);

pub type Cov = [[f32; N]; N];

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Nominal {
    pub q_quat: [f32; 4],
    pub v_mps: [f32; 3],
    pub p_m: [f32; 3],
    pub bg_rads: [f32; 3],
    pub ba_mps2: [f32; 3],
    pub dvel_mps: [f32; 3],
    pub dt_sum_s: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Noise {
    pub gyro_rad2_per_s: f32,
    pub accel_m2_per_s3: f32,
    pub gyro_bias_rad2_per_s3: f32,
    pub accel_bias_m2_per_s5: f32,
}

#[inline(always)]
fn qmul(a: &[f32; 4], b: &[f32; 4]) -> [f32; 4] {
    [
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    ]
}

#[inline(always)]
fn normalized(q: [f32; 4]) -> [f32; 4] {
    let inv = 1.0 / sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    [q[0] * inv, q[1] * inv, q[2] * inv, q[3] * inv]
}

#[inline(always)]
pub fn rotation_norm(q_quat: &[f32; 4]) -> [[f32; 3]; 3] {
    let [w, x, y, z] = *q_quat;
    [
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
        [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
        [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
    ]
}

#[inline(always)]
fn dot3(a: &[f32; 3], b: &[f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline(never)]
pub fn nominal_step(n: &mut Nominal, gyro_rads: &[f32; 3], accel_mps2: &[f32; 3], dt_s: f32) {
    let da = [
        (gyro_rads[0] - n.bg_rads[0]) * dt_s,
        (gyro_rads[1] - n.bg_rads[1]) * dt_s,
        (gyro_rads[2] - n.bg_rads[2]) * dt_s,
    ];
    let angle = sqrtf(dot3(&da, &da));
    let (s, c) = if angle > 1e-6 {
        let half = 0.5 * angle;
        (sinf(half) / angle, cosf(half))
    } else {
        (0.5, 1.0)
    };
    n.q_quat = normalized(qmul(&n.q_quat, &[c, da[0] * s, da[1] * s, da[2] * s]));
    let f = [accel_mps2[0] - n.ba_mps2[0], accel_mps2[1] - n.ba_mps2[1], accel_mps2[2] - n.ba_mps2[2]];
    let r = rotation_norm(&n.q_quat);
    let a = [dot3(&r[0], &f), dot3(&r[1], &f), dot3(&r[2], &f) + GRAVITY_MPS2];
    for i in 0..3 {
        let v0 = n.v_mps[i];
        n.v_mps[i] = v0 + a[i] * dt_s;
        n.p_m[i] += 0.5 * (v0 + n.v_mps[i]) * dt_s;
        n.dvel_mps[i] += f[i] * dt_s;
    }
    n.dt_sum_s += dt_s;
}

#[inline(always)]
fn blocks(q: &[f32; 4], dvel: &[f32; 3], dt: f32) -> ([[f32; 3]; 3], [[f32; 3]; 3]) {
    let r = rotation_norm(q);
    let a = [dot3(&r[0], dvel), dot3(&r[1], dvel), dot3(&r[2], dvel)];
    let mut rdt = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            rdt[i][j] = -r[i][j] * dt;
        }
    }
    let skew = [[0.0, a[2], -a[1]], [-a[2], 0.0, a[0]], [a[1], -a[0], 0.0]];
    (rdt, skew)
}

#[inline(always)]
fn add_q(p: &mut Cov, dt: f32, noise: &Noise) {
    for i in 0..3 {
        p[ATT + i][ATT + i] += noise.gyro_rad2_per_s * dt;
        p[VEL + i][VEL + i] += noise.accel_m2_per_s3 * dt;
        p[GYRO_BIAS + i][GYRO_BIAS + i] += noise.gyro_bias_rad2_per_s3 * dt;
        p[ACCEL_BIAS + i][ACCEL_BIAS + i] += noise.accel_bias_m2_per_s5 * dt;
    }
}

#[inline(never)]
pub fn covariance_predict(p_cov: &mut Cov, q_quat: &[f32; 4], dvel_mps: &[f32; 3], dt_s: f32, noise: &Noise) {
    let (rdt, skew) = blocks(q_quat, dvel_mps, dt_s);
    for c in 0..N {
        for i in 0..3 {
            p_cov[POS + i][c] += dt_s * p_cov[VEL + i][c];
        }
        let th = [p_cov[ATT][c], p_cov[ATT + 1][c], p_cov[ATT + 2][c]];
        let bg = [p_cov[GYRO_BIAS][c], p_cov[GYRO_BIAS + 1][c], p_cov[GYRO_BIAS + 2][c]];
        let ba = [p_cov[ACCEL_BIAS][c], p_cov[ACCEL_BIAS + 1][c], p_cov[ACCEL_BIAS + 2][c]];
        for i in 0..3 {
            p_cov[VEL + i][c] += dot3(&skew[i], &th) + dot3(&rdt[i], &ba);
        }
        for i in 0..3 {
            p_cov[ATT + i][c] += dot3(&rdt[i], &bg);
        }
    }
    for row in p_cov.iter_mut().take(GYRO_BIAS) {
        for i in 0..3 {
            row[POS + i] += dt_s * row[VEL + i];
        }
        let th = [row[ATT], row[ATT + 1], row[ATT + 2]];
        let bg = [row[GYRO_BIAS], row[GYRO_BIAS + 1], row[GYRO_BIAS + 2]];
        let ba = [row[ACCEL_BIAS], row[ACCEL_BIAS + 1], row[ACCEL_BIAS + 2]];
        for i in 0..3 {
            row[VEL + i] += dot3(&skew[i], &th) + dot3(&rdt[i], &ba);
        }
        for i in 0..3 {
            row[ATT + i] += dot3(&rdt[i], &bg);
        }
    }
    for i in 0..N {
        for j in i + 1..N {
            p_cov[j][i] = p_cov[i][j];
        }
    }
    add_q(p_cov, dt_s, noise);
}

#[inline(never)]
pub fn covariance_predict_dense(p_cov: &mut Cov, q_quat: &[f32; 4], dvel_mps: &[f32; 3], dt_s: f32, noise: &Noise) {
    let (rdt, skew) = blocks(q_quat, dvel_mps, dt_s);
    let mut f = [[0.0f32; N]; N];
    for (i, row) in f.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    for i in 0..3 {
        for j in 0..3 {
            f[ATT + i][GYRO_BIAS + j] = rdt[i][j];
            f[VEL + i][ATT + j] = skew[i][j];
            f[VEL + i][ACCEL_BIAS + j] = rdt[i][j];
        }
        f[POS + i][VEL + i] = dt_s;
    }
    let mut t = [[0.0f32; N]; N];
    for i in 0..N {
        for j in 0..N {
            let mut s = 0.0;
            for k in 0..N {
                s += f[i][k] * p_cov[k][j];
            }
            t[i][j] = s;
        }
    }
    for i in 0..N {
        for j in 0..N {
            let mut s = 0.0;
            for k in 0..N {
                s += t[i][k] * f[j][k];
            }
            p_cov[i][j] = s;
        }
    }
    add_q(p_cov, dt_s, noise);
}

#[inline(always)]
fn inject(n: &mut Nominal, dx: &[f32; N]) {
    let dq = [1.0, 0.5 * dx[ATT], 0.5 * dx[ATT + 1], 0.5 * dx[ATT + 2]];
    n.q_quat = normalized(qmul(&dq, &n.q_quat));
    for i in 0..3 {
        n.v_mps[i] += dx[VEL + i];
        n.p_m[i] += dx[POS + i];
        n.bg_rads[i] += dx[GYRO_BIAS + i];
        n.ba_mps2[i] += dx[ACCEL_BIAS + i];
    }
}

#[inline(always)]
fn finish(n: &mut Nominal, p: &mut Cov, ph: &[f32; N], s: f32, innov: f32, gate: f32) -> bool {
    if s.is_nan() || s <= 0.0 || innov * innov > gate * gate * s {
        return false;
    }
    let inv = 1.0 / s;
    let mut k = [0.0f32; N];
    let mut dx = [0.0f32; N];
    for i in 0..N {
        k[i] = ph[i] * inv;
        dx[i] = k[i] * innov;
    }
    for i in 0..N {
        for j in i..N {
            let v = p[i][j] - k[i] * ph[j];
            p[i][j] = v;
            p[j][i] = v;
        }
        if p[i][i] < 0.0 {
            p[i][i] = 0.0;
        }
    }
    inject(n, &dx);
    true
}

#[inline(never)]
pub fn fuse(n: &mut Nominal, p_cov: &mut Cov, h_any: &[f32; N], innov_meas: f32, var_meas2: f32, gate_ratio: f32) -> bool {
    let mut ph = [0.0f32; N];
    for i in 0..N {
        let mut s = 0.0;
        for j in 0..N {
            s += p_cov[i][j] * h_any[j];
        }
        ph[i] = s;
    }
    let mut s = var_meas2;
    for i in 0..N {
        s += h_any[i] * ph[i];
    }
    finish(n, p_cov, &ph, s, innov_meas, gate_ratio)
}

#[inline(never)]
pub fn fuse_position(n: &mut Nominal, p_cov: &mut Cov, axis: usize, innov_meas: f32, var_meas2: f32, gate_ratio: f32) -> bool {
    let k = POS + (axis % 3);
    let ph = p_cov[k];
    let s = ph[k] + var_meas2;
    finish(n, p_cov, &ph, s, innov_meas, gate_ratio)
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;

    struct Rng(u32);
    impl Rng {
        fn next(&mut self) -> f32 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 17;
            self.0 ^= self.0 << 5;
            (self.0 as f32 / u32::MAX as f32) * 2.0 - 1.0
        }
    }

    const NOISE: Noise = Noise { gyro_rad2_per_s: 1e-6, accel_m2_per_s3: 2.5e-3, gyro_bias_rad2_per_s3: 1e-8, accel_bias_m2_per_s5: 9e-6 };

    fn random_p(rng: &mut Rng) -> Cov {
        let scale = [0.05f32, 0.05, 0.1, 0.3, 0.3, 0.3, 3.0, 3.0, 5.0, 1e-3, 1e-3, 1e-3, 0.03, 0.03, 0.03];
        let mut l = [[0.0f32; N]; N];
        for i in 0..N {
            for j in 0..=i {
                l[i][j] = rng.next() * if i == j { 1.0 } else { 0.4 };
            }
        }
        let mut p = [[0.0f32; N]; N];
        for i in 0..N {
            for j in 0..=i {
                let mut s = if i == j { 0.2 } else { 0.0 };
                for k in 0..N {
                    s += l[i][k] * l[j][k];
                }
                p[i][j] = s * scale[i] * scale[j];
                p[j][i] = p[i][j];
            }
        }
        p
    }

    fn random_nominal(rng: &mut Rng) -> Nominal {
        let q = normalized([1.0 + rng.next(), rng.next(), rng.next(), rng.next()]);
        Nominal {
            q_quat: q,
            v_mps: [rng.next() * 5.0, rng.next() * 5.0, rng.next()],
            p_m: [rng.next() * 50.0, rng.next() * 50.0, rng.next() * 10.0],
            bg_rads: [rng.next() * 0.01, rng.next() * 0.01, rng.next() * 0.01],
            ba_mps2: [rng.next() * 0.2, rng.next() * 0.2, rng.next() * 0.2],
            dvel_mps: [rng.next() * 0.03, rng.next() * 0.03, -0.098 + rng.next() * 0.03],
            dt_sum_s: 0.01,
        }
    }

    fn assert_close(a: &[f32], b: &[f32], tol: f32, what: &str) -> f32 {
        let max = b.iter().fold(0.0f32, |m, x| m.max(x.abs()));
        let mut worst = 0.0f32;
        for (i, (x, y)) in a.iter().zip(b).enumerate() {
            let rel = (x - y).abs() / (y.abs() + 1e-3 * max);
            worst = worst.max(rel);
            assert!(rel <= tol, "{what}[{i}]: {x} vs {y}, relative {rel}");
        }
        worst
    }

    fn flat(p: &Cov) -> &[f32] {
        p.as_flattened()
    }

    #[test]
    fn structured_propagation_matches_dense() {
        let mut rng = Rng(0x1234_5678);
        let mut worst = 0.0f32;
        for _ in 0..500 {
            let n = random_nominal(&mut rng);
            let p0 = random_p(&mut rng);
            let dt = 0.01 * (1.0 + 0.1 * rng.next());
            let (mut a, mut b) = (p0, p0);
            covariance_predict(&mut a, &n.q_quat, &n.dvel_mps, dt, &NOISE);
            covariance_predict_dense(&mut b, &n.q_quat, &n.dvel_mps, dt, &NOISE);
            worst = worst.max(assert_close(flat(&a), flat(&b), 1e-4, "P"));
            for i in 0..N {
                for j in 0..N {
                    assert_eq!(a[i][j], a[j][i], "structured P not symmetric");
                }
            }
        }
        std::println!("structured vs dense: worst relative difference {worst:e}");
    }

    fn textbook(p: &Cov, h: &[f32; N], innov: f32, var: f32) -> (Cov, [f32; N]) {
        let mut ph = [0.0f32; N];
        for i in 0..N {
            for j in 0..N {
                ph[i] += p[i][j] * h[j];
            }
        }
        let s: f32 = (0..N).map(|i| h[i] * ph[i]).sum::<f32>() + var;
        let k: [f32; N] = core::array::from_fn(|i| ph[i] / s);
        let mut ikh = [[0.0f32; N]; N];
        for i in 0..N {
            for j in 0..N {
                ikh[i][j] = f32::from(u8::from(i == j)) - k[i] * h[j];
            }
        }
        let mut out = [[0.0f32; N]; N];
        for i in 0..N {
            for j in 0..N {
                for m in 0..N {
                    out[i][j] += ikh[i][m] * p[m][j];
                }
            }
        }
        let mut sym = out;
        for i in 0..N {
            for j in 0..N {
                sym[i][j] = 0.5 * (out[i][j] + out[j][i]);
            }
            sym[i][i] = sym[i][i].max(0.0);
        }
        (sym, core::array::from_fn(|i| k[i] * innov))
    }

    fn check_fusion(n0: &Nominal, p0: &Cov, h: &[f32; N], n: &Nominal, p: &Cov, innov: f32, var: f32) {
        let (pt, dx) = textbook(p0, h, innov, var);
        assert_close(flat(p), flat(&pt), 1e-4, "P");
        let mut nt = *n0;
        inject(&mut nt, &dx);
        assert_close(&n.q_quat, &nt.q_quat, 1e-5, "q");
        let got: [f32; 12] = core::array::from_fn(|i| [n.v_mps, n.p_m, n.bg_rads, n.ba_mps2][i / 3][i % 3]);
        let want: [f32; 12] = core::array::from_fn(|i| [nt.v_mps, nt.p_m, nt.bg_rads, nt.ba_mps2][i / 3][i % 3]);
        assert_close(&got, &want, 1e-5, "state");
    }

    #[test]
    fn scalar_fusion_matches_textbook() {
        let mut rng = Rng(0x9e37_79b9);
        for round in 0..500 {
            let n0 = random_nominal(&mut rng);
            let p0 = random_p(&mut rng);
            let innov = rng.next() * 0.5;
            let h: [f32; N] = core::array::from_fn(|_| rng.next());
            let (mut n, mut p) = (n0, p0);
            assert!(fuse(&mut n, &mut p, &h, innov, 0.25, 1e3));
            check_fusion(&n0, &p0, &h, &n, &p, innov, 0.25);
            let axis = round % 3;
            let mut e = [0.0f32; N];
            e[POS + axis] = 1.0;
            let (mut n, mut p) = (n0, p0);
            assert!(fuse_position(&mut n, &mut p, axis, innov, 0.09, 1e3));
            check_fusion(&n0, &p0, &e, &n, &p, innov, 0.09);
            let (mut n2, mut p2) = (n0, p0);
            assert!(fuse(&mut n2, &mut p2, &e, innov, 0.09, 1e3));
            assert_eq!((n, p), (n2, p2));
        }
    }

    #[test]
    fn gate_refuses_and_leaves_state() {
        let mut rng = Rng(7);
        let (n0, p0) = (random_nominal(&mut rng), random_p(&mut rng));
        let (mut n, mut p) = (n0, p0);
        let innov = 6.0 * sqrtf(p0[POS][POS] + 0.09);
        assert!(!fuse_position(&mut n, &mut p, 0, innov, 0.09, 5.0));
        assert_eq!((n, p), (n0, p0));
    }

    fn nominal_at_rest() -> Nominal {
        Nominal { q_quat: [1.0, 0.0, 0.0, 0.0], v_mps: [0.0; 3], p_m: [0.0; 3], bg_rads: [0.0; 3], ba_mps2: [0.0; 3], dvel_mps: [0.0; 3], dt_sum_s: 0.0 }
    }

    #[test]
    fn dense_fuse_refuses_a_gated_innovation_and_leaves_state() {
        let mut rng = Rng(11);
        let (n0, p0) = (random_nominal(&mut rng), random_p(&mut rng));
        let h: [f32; N] = core::array::from_fn(|_| rng.next());
        let mut s = 0.25;
        for i in 0..N {
            for j in 0..N {
                s += h[i] * p0[i][j] * h[j];
            }
        }
        let (mut n, mut p) = (n0, p0);
        assert!(!fuse(&mut n, &mut p, &h, 6.0 * sqrtf(s), 0.25, 5.0));
        assert_eq!((n, p), (n0, p0));
    }

    #[test]
    fn fusion_with_a_non_positive_or_nan_innovation_variance_is_refused_and_leaves_state() {
        let n0 = nominal_at_rest();
        let zero = [[0.0f32; N]; N];
        let mut h = [0.0f32; N];
        h[POS] = 1.0;
        let (mut n, mut p) = (n0, zero);
        assert!(!fuse(&mut n, &mut p, &h, 0.0, 0.0, 1e3));
        assert!(!fuse_position(&mut n, &mut p, 0, 0.1, -1.0, 1e3));
        assert!(!fuse_position(&mut n, &mut p, 0, 0.1, f32::NAN, 1e3));
        assert_eq!((n, p), (n0, zero));
    }

    #[test]
    fn fusion_holds_the_covariance_diagonal_at_or_above_zero() {
        let mut rng = Rng(5);
        let mut raw_negative = 0;
        for _ in 0..2000 {
            let a: [f32; N] = core::array::from_fn(|_| rng.next());
            let h: [f32; N] = core::array::from_fn(|_| rng.next());
            let mut p0 = [[0.0f32; N]; N];
            for i in 0..N {
                for j in 0..N {
                    p0[i][j] = a[i] * a[j];
                }
            }
            let ph: [f32; N] = core::array::from_fn(|i| (0..N).map(|j| p0[i][j] * h[j]).sum());
            let s: f32 = (0..N).map(|i| h[i] * ph[i]).sum();
            let inv = 1.0 / s;
            raw_negative += (0..N).filter(|&i| p0[i][i] - ph[i] * inv * ph[i] < 0.0).count();
            let (mut n, mut p) = (nominal_at_rest(), p0);
            assert!(fuse(&mut n, &mut p, &h, 0.0, 0.0, 1e3));
            assert!((0..N).all(|i| p[i][i] >= 0.0), "{:?}", core::array::from_fn::<f32, N, _>(|i| p[i][i]));
        }
        assert!(raw_negative > 0, "no case reached a negative raw diagonal");
    }

    #[test]
    fn process_noise_is_added_to_attitude_velocity_and_both_biases_and_not_to_position() {
        let mut p = [[0.0f32; N]; N];
        covariance_predict(&mut p, &[1.0, 0.0, 0.0, 0.0], &[0.0; 3], 0.01, &NOISE);
        for i in 0..3 {
            assert_eq!(p[ATT + i][ATT + i], NOISE.gyro_rad2_per_s * 0.01);
            assert_eq!(p[VEL + i][VEL + i], NOISE.accel_m2_per_s3 * 0.01);
            assert_eq!(p[GYRO_BIAS + i][GYRO_BIAS + i], NOISE.gyro_bias_rad2_per_s3 * 0.01);
            assert_eq!(p[ACCEL_BIAS + i][ACCEL_BIAS + i], NOISE.accel_bias_m2_per_s5 * 0.01);
            assert_eq!(p[POS + i][POS + i], 0.0);
        }
    }

    #[test]
    fn nominal_step_integrates_rate_and_gravity() {
        let mut n = Nominal {
            q_quat: [1.0, 0.0, 0.0, 0.0],
            v_mps: [0.0; 3],
            p_m: [0.0; 3],
            bg_rads: [0.0; 3],
            ba_mps2: [0.0; 3],
            dvel_mps: [0.0; 3],
            dt_sum_s: 0.0,
        };
        let dt = 1.0 / 803.5;
        for _ in 0..803 {
            nominal_step(&mut n, &[0.0, 0.0, 1.0], &[0.0, 0.0, -GRAVITY_MPS2], dt);
        }
        nominal_step(&mut n, &[0.0, 0.0, 1.0], &[0.0, 0.0, -GRAVITY_MPS2], 0.5 * dt);
        let yaw = 2.0 * libm::atan2f(n.q_quat[3], n.q_quat[0]);
        assert!((yaw - 1.0).abs() < 1e-4, "yaw {yaw}");
        assert!(n.v_mps.iter().chain(&n.p_m).all(|x| x.abs() < 1e-4), "{:?} {:?}", n.v_mps, n.p_m);
        assert!((n.dt_sum_s - 1.0).abs() < 1e-4);
    }
}
