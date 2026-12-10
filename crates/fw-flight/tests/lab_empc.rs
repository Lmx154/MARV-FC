#![cfg(feature = "lab")]

use fw_core::calib::GRAVITY_MPS2;
use fw_flight::gnc::{Controller, NavState, Saturation, Setpoint, Valid};
use fw_flight::hover_ref::Settings;
use fw_flight::lab::ctl::{CtlContract, LawInput, TORQUE_ENVELOPE_NM, TorqueLaw, admissible_torque};
use fw_flight::lab::empc::{AxisTable, Empc, LEAF, clip_to_box_any, first_move_nm, locate};
use fw_flight::lab::empc_table::{BLOCKS, BST_DEPTH_MAX, TABLE_BYTES, TABLES};
use fw_flight::lab::lqi::{self, ANGLE_TO_RATE_PER_S, BRYSON_INTEGRAL_RAD, INTEGRAL_LIMIT_RAD, Lqi};
use fw_flight::lab::lqr::{
    self, BRYSON_ANGLE_RAD, BRYSON_RATE_RADS, BRYSON_TORQUE_NM, DESIGN_PERIOD_S, INERTIA_MARV_TOML_CAD_NM_PER_RADS2,
    LAG_DESIGN_S, LAG_DOWN_MARV_TOML_S, LAG_UP_MARV_TOML_S, attitude_error_rad,
};
use fw_flight::pid::CascadedPid;
use fw_flight::tuning::Tuning;

fn mat_mul<const N: usize>(a: &[[f64; N]; N], b: &[[f64; N]; N]) -> [[f64; N]; N] {
    core::array::from_fn(|i| core::array::from_fn(|j| (0..N).map(|k| a[i][k] * b[k][j]).sum()))
}

fn expm<const N: usize>(m: &[[f64; N]; N]) -> [[f64; N]; N] {
    let eye: [[f64; N]; N] = core::array::from_fn(|i| core::array::from_fn(|j| f64::from(u8::from(i == j))));
    let (mut e, mut term) = (eye, eye);
    for k in 1..40 {
        term = mat_mul(&term, m).map(|row| row.map(|v| v / f64::from(k)));
        for i in 0..N {
            for j in 0..N {
                e[i][j] += term[i][j];
            }
        }
    }
    e
}

fn augmented(inertia: f64, lag_s: f64, angle_to_rate_per_s: f64, h_s: f64) -> ([[f64; 4]; 4], [f64; 4]) {
    let mut m = [[0.0; 5]; 5];
    m[0][1] = angle_to_rate_per_s * h_s;
    m[0][2] = h_s;
    m[1][2] = h_s;
    m[2][3] = h_s / inertia;
    m[3][3] = -h_s / lag_s;
    m[3][4] = h_s / lag_s;
    let e = expm(&m);
    (core::array::from_fn(|i| core::array::from_fn(|j| e[i][j])), core::array::from_fn(|i| e[i][4]))
}

fn dare(ad: &[[f64; 4]; 4], bd: &[f64; 4], q: [f64; 4], r: f64) -> ([[f64; 4]; 4], [f64; 4]) {
    let mut p: [[f64; 4]; 4] = core::array::from_fn(|i| core::array::from_fn(|j| if i == j { q[i] } else { 0.0 }));
    for _ in 0..1_000_000 {
        let pa = mat_mul(&p, ad);
        let pb: [f64; 4] = core::array::from_fn(|i| (0..4).map(|k| p[i][k] * bd[k]).sum());
        let s = r + (0..4).map(|i| bd[i] * pb[i]).sum::<f64>();
        let bpa: [f64; 4] = core::array::from_fn(|j| (0..4).map(|i| bd[i] * pa[i][j]).sum());
        let next: [[f64; 4]; 4] = core::array::from_fn(|i| {
            core::array::from_fn(|j| {
                let apa: f64 = (0..4).map(|k| ad[k][i] * pa[k][j]).sum();
                (if i == j { q[i] } else { 0.0 }) + apa - bpa[i] * bpa[j] / s
            })
        });
        let change = (0..16).map(|n| (next[n / 4][n % 4] - p[n / 4][n % 4]).abs()).fold(0.0, f64::max);
        let size = (0..16).map(|n| next[n / 4][n % 4].abs()).fold(0.0, f64::max);
        p = next;
        if change <= 1e-15 * size {
            return (p, bpa.map(|v| v / s));
        }
    }
    panic!("the Riccati iteration did not converge");
}

const SIGN: [f64; 4] = [-1.0, -1.0, -1.0, 1.0];

struct Qp {
    h: Vec<Vec<f64>>,
    f: Vec<[f64; 4]>,
    terminal: [[f64; 4]; 4],
    k_lqr: [f64; 4],
}

fn f(v: f32) -> f64 {
    f64::from(v)
}

fn qp(axis: usize, blocks: &[usize]) -> Qp {
    let (ad, bd) = augmented(
        f(INERTIA_MARV_TOML_CAD_NM_PER_RADS2[axis]),
        f(LAG_DESIGN_S),
        f(ANGLE_TO_RATE_PER_S[axis]),
        f(DESIGN_PERIOD_S),
    );
    let q = [
        1.0 / f(BRYSON_INTEGRAL_RAD[axis]).powi(2),
        1.0 / f(BRYSON_ANGLE_RAD[axis]).powi(2),
        1.0 / f(BRYSON_RATE_RADS[axis]).powi(2),
        0.0,
    ];
    let r = 1.0 / f(BRYSON_TORQUE_NM[axis]).powi(2);
    let (p, k_lqr) = dare(&ad, &bd, q, r);
    let nv = blocks.len();
    let owner: Vec<usize> = blocks.iter().enumerate().flat_map(|(j, &n)| std::iter::repeat_n(j, n)).collect();
    let mut cols = vec![[0.0f64; 4]; nv];
    let mut phi: [[f64; 4]; 4] = core::array::from_fn(|i| core::array::from_fn(|j| f64::from(u8::from(i == j))));
    let mut h: Vec<Vec<f64>> = (0..nv).map(|i| (0..nv).map(|j| if i == j { r * blocks[i] as f64 } else { 0.0 }).collect()).collect();
    let mut fx = vec![[0.0f64; 4]; nv];
    for (k, &j) in owner.iter().enumerate() {
        for col in cols.iter_mut() {
            *col = core::array::from_fn(|i| (0..4).map(|m| ad[i][m] * col[m]).sum());
        }
        for i in 0..4 {
            cols[j][i] += bd[i];
        }
        phi = mat_mul(&ad, &phi);
        let weight: [[f64; 4]; 4] = if k + 1 < owner.len() {
            core::array::from_fn(|i| core::array::from_fn(|m| if i == m { q[i] } else { 0.0 }))
        } else {
            p
        };
        let wcols: Vec<[f64; 4]> = cols.iter().map(|c| core::array::from_fn(|i| (0..4).map(|m| weight[i][m] * c[m]).sum())).collect();
        for a in 0..nv {
            for b in 0..nv {
                h[a][b] += (0..4).map(|i| cols[a][i] * wcols[b][i]).sum::<f64>();
            }
            for c in 0..4 {
                fx[a][c] += (0..4).map(|i| wcols[a][i] * phi[i][c]).sum::<f64>();
            }
        }
    }
    Qp {
        h,
        f: fx.iter().map(|row| core::array::from_fn(|c| row[c] * SIGN[c])).collect(),
        terminal: core::array::from_fn(|i| core::array::from_fn(|j| p[i][j] * SIGN[i] * SIGN[j])),
        k_lqr,
    }
}

fn solve(mut a: Vec<Vec<f64>>, mut b: Vec<f64>) -> Vec<f64> {
    let n = b.len();
    for c in 0..n {
        let piv = (c..n).max_by(|&i, &j| a[i][c].abs().total_cmp(&a[j][c].abs())).unwrap();
        a.swap(c, piv);
        b.swap(c, piv);
        for r in 0..n {
            if r != c {
                let m = a[r][c] / a[c][c];
                let pivot_row = a[c].clone();
                for (x, y) in a[r].iter_mut().zip(&pivot_row).skip(c) {
                    *x -= m * y;
                }
                b[r] -= m * b[c];
            }
        }
    }
    (0..n).map(|i| b[i] / a[i][i]).collect()
}

fn linear_term(qp: &Qp, p: [f64; 4]) -> Vec<f64> {
    qp.f.iter().map(|row| (0..4).map(|c| row[c] * p[c]).sum()).collect()
}

fn region_solution(qp: &Qp, e: f64, p: [f64; 4], active: [u8; 3]) -> [f64; 3] {
    let lin = linear_term(qp, p);
    let mut v = [0.0; 3];
    for i in 0..3 {
        v[i] = match active[i] {
            1 => e,
            2 => -e,
            _ => 0.0,
        };
    }
    let free: Vec<usize> = (0..3).filter(|&i| active[i] == 0).collect();
    if !free.is_empty() {
        let a = free.iter().map(|&i| free.iter().map(|&j| qp.h[i][j]).collect()).collect();
        let b = free.iter().map(|&i| -lin[i] - (0..3).filter(|j| active[*j] != 0).map(|j| qp.h[i][j] * v[j]).sum::<f64>()).collect();
        for (&i, x) in free.iter().zip(solve(a, b)) {
            v[i] = x;
        }
    }
    v
}

fn cost(qp: &Qp, p: [f64; 4], v: [f64; 3]) -> f64 {
    let lin = linear_term(qp, p);
    (0..3).map(|i| v[i] * ((0..3).map(|j| qp.h[i][j] * v[j]).sum::<f64>() + 2.0 * lin[i])).sum()
}

fn reference(qp: &Qp, e: f64, p: [f64; 4]) -> [f64; 3] {
    let mut best: Option<(f64, [f64; 3])> = None;
    for code in 0..27u8 {
        let active = [code % 3, (code / 3) % 3, code / 9];
        let v = region_solution(qp, e, p, active);
        if v.iter().any(|x| x.abs() > e * (1.0 + 1e-12)) {
            continue;
        }
        let c = cost(qp, p, v);
        if best.is_none_or(|(b, _)| c < b) {
            best = Some((c, v));
        }
    }
    best.unwrap().1
}

fn kkt_violation_nm(qp: &Qp, e: f64, p: [f64; 4], v: [f64; 3]) -> f64 {
    let lin = linear_term(qp, p);
    let mut worst: f64 = 0.0;
    for i in 0..3 {
        let g = (0..3).map(|j| qp.h[i][j] * v[j]).sum::<f64>() + lin[i];
        let mu_upper = (-g).max(0.0) / qp.h[i][i];
        let mu_lower = g.max(0.0) / qp.h[i][i];
        worst = worst.max(v[i].abs() - e);
        worst = worst.max(mu_upper.min(e - v[i]));
        worst = worst.max(mu_lower.min(e + v[i]));
    }
    worst
}

const TOL_OF_ENVELOPE_FRAC: f64 = 1e-4;

#[derive(Default)]
struct Audit {
    failures: usize,
    worst_kkt_frac: f64,
    worst_agree_frac: f64,
    worst_depth: usize,
    hits: Vec<Vec<usize>>,
}

struct Rng(u32);

impl Rng {
    fn unit(&mut self) -> f32 {
        self.0 = self.0.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        (self.0 >> 8) as f32 / (1u32 << 24) as f32 * 2.0 - 1.0
    }

    fn bit(&mut self, one_in: u32) -> bool {
        self.0 = self.0.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        (self.0 >> 16).is_multiple_of(one_in)
    }

    fn quat(&mut self, tilt: f32) -> [f32; 4] {
        let v = [tilt * self.unit(), tilt * self.unit(), 3.0 * self.unit()];
        let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        let half = n / 2.0;
        let s = if n > 0.0 { half.sin() / n } else { 0.0 };
        [half.cos(), s * v[0], s * v[1], s * v[2]]
    }
}

const SAMPLE_SCALES: [f32; 4] = [1.0, 0.3, 0.1, 0.03];

fn sample(r: &mut Rng, half: [f32; 4], k: usize) -> [f32; 4] {
    let scale = SAMPLE_SCALES[k % SAMPLE_SCALES.len()];
    core::array::from_fn(|j| half[j] * scale * r.unit())
}

fn audit(tables: &[AxisTable; 3], samples: usize, seed: u32) -> Audit {
    let mut out = Audit::default();
    let mut r = Rng(seed);
    for (axis, t) in tables.iter().enumerate() {
        let qp = qp(axis, &BLOCKS);
        let e = f(TORQUE_ENVELOPE_NM[axis]);
        let mut hits = vec![0usize; t.gain_any.len()];
        for k in 0..samples {
            let p = sample(&mut r, t.box_any, k);
            let xp = p.map(f64::from);
            let Some((region, depth)) = locate(t, p) else {
                out.failures += 1;
                continue;
            };
            out.worst_depth = out.worst_depth.max(depth);
            let Some(&active) = t.active.get(region) else {
                out.failures += 1;
                continue;
            };
            hits[region] += 1;
            let v = region_solution(&qp, e, xp, active);
            let kkt = kkt_violation_nm(&qp, e, xp, v) / e;
            let vref = reference(&qp, e, xp);
            let u0 = f(first_move_nm(t, p));
            let agree = (0..3).map(|i| (v[i] - vref[i]).abs()).fold((u0 - vref[0]).abs(), f64::max) / e;
            out.worst_kkt_frac = out.worst_kkt_frac.max(kkt);
            out.worst_agree_frac = out.worst_agree_frac.max(agree);
            if depth > BST_DEPTH_MAX || kkt > TOL_OF_ENVELOPE_FRAC || agree > TOL_OF_ENVELOPE_FRAC || agree.is_nan() {
                out.failures += 1;
            }
        }
        out.hits.push(hits);
    }
    out
}

#[test]
fn the_table_holds_the_condensed_blocked_lqi_qp_rebuilt_from_the_lqr_and_lqi_constants() {
    assert_eq!(BLOCKS, [1, 7, 34]);
    let horizon_s = BLOCKS.iter().sum::<usize>() as f64 * f(DESIGN_PERIOD_S);
    assert!((horizon_s - 0.0525).abs() < 1e-8, "{horizon_s}");
    for (axis, t) in TABLES.iter().enumerate() {
        assert_eq!(t.envelope_nm.to_bits(), TORQUE_ENVELOPE_NM[axis].to_bits(), "axis {axis}");
        assert_eq!(t.box_any[0].to_bits(), INTEGRAL_LIMIT_RAD[axis].to_bits(), "axis {axis}");
        assert_eq!(t.box_any[1], 2.0, "axis {axis}");
        assert_eq!(t.box_any[3].to_bits(), TORQUE_ENVELOPE_NM[axis].to_bits(), "axis {axis}");
        let qp = qp(axis, &BLOCKS);
        let close = |got: f32, want: f64, scale: f64| (f(got) - want).abs() <= 1e-6 * want.abs() + 1e-9 * scale;
        let hs = qp.h.iter().flatten().fold(0.0f64, |m, v| m.max(v.abs()));
        let fs = qp.f.iter().flatten().fold(0.0f64, |m, v| m.max(v.abs()));
        let ps = qp.terminal.iter().flatten().fold(0.0f64, |m, v| m.max(v.abs()));
        for i in 0..3 {
            for j in 0..3 {
                assert!(close(t.hessian_any[i][j], qp.h[i][j], hs), "axis {axis} H[{i}][{j}] {} vs {}", t.hessian_any[i][j], qp.h[i][j]);
            }
            for j in 0..4 {
                assert!(close(t.linear_any[i][j], qp.f[i][j], fs), "axis {axis} F[{i}][{j}] {} vs {}", t.linear_any[i][j], qp.f[i][j]);
            }
        }
        for i in 0..4 {
            for j in 0..4 {
                assert!(close(t.terminal_any[i][j], qp.terminal[i][j], ps), "axis {axis} P[{i}][{j}] {} vs {}", t.terminal_any[i][j], qp.terminal[i][j]);
            }
        }
        let lqi_k = [lqi::K_INTEGRAL_NM_PER_RAD[axis], lqi::K_ANGLE_NM_PER_RAD[axis], lqi::K_RATE_NM_PER_RADS[axis], lqi::K_LAG_RATIO[axis]];
        assert_eq!(qp.k_lqr.map(|v| v as f32), lqi_k, "axis {axis}: the DARE gain is LQI's");
        let interior = t.active.iter().position(|a| *a == [0, 0, 0]).expect("an unconstrained region");
        let k_mpc: Vec<f64> = (0..4)
            .map(|c| -solve(qp.h.clone(), qp.f.iter().map(|row| row[c]).collect())[0])
            .collect();
        for (c, want) in k_mpc.iter().enumerate() {
            let g = t.gain_any[interior][c];
            assert!((f(g) - want).abs() <= 1e-5 * want.abs(), "axis {axis} gain[{c}] {g} vs {want}");
        }
        assert_eq!(t.gain_any[interior][4], 0.0);
    }
}

#[test]
fn with_one_block_of_one_sample_the_interior_gain_is_the_lqi_gain() {
    for axis in 0..3 {
        let qp = qp(axis, &[1]);
        let k_one = qp.f[0].map(|v| v / qp.h[0][0]);
        let lqi_law = [
            lqi::K_INTEGRAL_NM_PER_RAD[axis],
            lqi::K_ANGLE_NM_PER_RAD[axis],
            lqi::K_RATE_NM_PER_RADS[axis],
            -lqi::K_LAG_RATIO[axis],
        ];
        for c in 0..4 {
            let want = f(lqi_law[c]);
            let got = -k_one[c];
            assert!((got - want).abs() <= 2e-7 * want.abs(), "axis {axis} gain[{c}] {got} vs LQI {want}");
            assert!((k_one[c] * SIGN[c] - qp.k_lqr[c]).abs() <= 1e-9 * qp.k_lqr[c].abs(), "axis {axis} gain[{c}]");
        }
    }
}

#[test]
fn ten_thousand_random_parameters_per_axis_meet_the_kkt_conditions_and_the_exact_box_qp() {
    let a = audit(&TABLES, 10_000, 0x5eed_0001);
    println!(
        "failures {} worst KKT {:.2e} E, worst agreement {:.2e} E, worst depth {}, region hits {:?}",
        a.failures, a.worst_kkt_frac, a.worst_agree_frac, a.worst_depth, a.hits
    );
    assert_eq!(a.failures, 0);
    assert!(a.worst_kkt_frac <= TOL_OF_ENVELOPE_FRAC && a.worst_agree_frac <= TOL_OF_ENVELOPE_FRAC);
    for (axis, hits) in a.hits.iter().enumerate() {
        assert!(hits.iter().all(|h| *h >= 50), "axis {axis}: every region sampled: {hits:?}");
    }
}

fn leaves(t: &AxisTable) -> Vec<(usize, usize)> {
    let mut out = Vec::new();
    let mut stack = vec![(t.root, 0usize)];
    while let Some((at, depth)) = stack.pop() {
        if at & LEAF != 0 {
            out.push((usize::from(at & !LEAF), depth));
        } else {
            let [l, r] = t.next[usize::from(at)];
            stack.push((l, depth + 1));
            stack.push((r, depth + 1));
        }
    }
    out
}

fn region_holds(t: &AxisTable, qp: &Qp, axis: usize, p: [f32; 4]) -> bool {
    let e = f(TORQUE_ENVELOPE_NM[axis]);
    let xp = p.map(f64::from);
    locate(t, p).is_some_and(|(region, depth)| {
        depth <= BST_DEPTH_MAX && kkt_violation_nm(qp, e, xp, region_solution(qp, e, xp, t.active[region])) <= TOL_OF_ENVELOPE_FRAC * e
    })
}

#[test]
fn every_sampled_parameter_lands_on_a_leaf_whose_region_contains_it_within_the_depth_bound() {
    let mut seen = Vec::new();
    for (axis, t) in TABLES.iter().enumerate() {
        let qp = qp(axis, &BLOCKS);
        let all = leaves(t);
        let deepest = all.iter().map(|(_, d)| *d).max().unwrap();
        assert!(deepest <= BST_DEPTH_MAX, "axis {axis}: depth {deepest}");
        for region in 0..t.gain_any.len() {
            assert!(all.iter().any(|(r, _)| *r == region), "axis {axis}: region {region} on no leaf");
        }
        assert_eq!(all.len(), t.plane_any.len() + 1, "axis {axis}: every node reached once");
        let mut points = Vec::new();
        for corner in 0..16u32 {
            points.push(core::array::from_fn(|j| if corner >> j & 1 == 1 { t.box_any[j] } else { -t.box_any[j] }));
        }
        for j in 0..4 {
            for s in [-1.0, 1.0] {
                let mut p = [0.0; 4];
                p[j] = s * t.box_any[j];
                points.push(p);
            }
        }
        points.push([0.0; 4]);
        let mut r = Rng(0xc0de_0000 + axis as u32);
        for k in 0..10_000 {
            points.push(sample(&mut r, t.box_any, k));
        }
        for p in &points {
            assert!(region_holds(t, &qp, axis, *p), "axis {axis}: {p:?}");
        }
        seen.push(format!("axis {axis}: {} regions, {} nodes, depth {deepest}, {} points", t.gain_any.len(), t.plane_any.len(), points.len()));
    }
    println!("{}", seen.join("\n"));
}

#[test]
fn the_parameter_box_holds_every_state_the_law_reaches_and_u0_is_saturated_beyond_the_rate_face() {
    let mut r = Rng(0xb0c5);
    for _ in 0..20_000 {
        let q = r.quat(4.0);
        let sp = if r.bit(4) { q.map(|v| -v) } else { r.quat(4.0) };
        assert!(attitude_error_rad(q, sp).iter().all(|a| a.abs() <= 2.0 + 1e-6));
    }
    assert!(attitude_error_rad([1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]).iter().zip([2.0, 0.0, 0.0]).all(|(a, w)| (a - w).abs() < 1e-6));
    let mut worst_off: f64 = 0.0;
    for (axis, t) in TABLES.iter().enumerate() {
        let qp = qp(axis, &BLOCKS);
        let e = f(TORQUE_ENVELOPE_NM[axis]);
        let face = t.box_any[2];
        for k in 0..2_000 {
            let mut p = sample(&mut r, t.box_any, 4 * k);
            for (beyond, sign) in [1.0f32, 1.001, 1.5, 3.0, 10.0, 1e3, 1e6].into_iter().flat_map(|b| [(b, 1.0f32), (b, -1.0)]) {
                p[2] = sign * beyond * face;
                let vref = reference(&qp, e, p.map(f64::from));
                worst_off = worst_off.max((vref[0] - f(sign) * e).abs() / e);
                assert!((vref[0] - f(sign) * e).abs() <= 1e-9 * e, "axis {axis} {p:?}: u0 {} not saturated", vref[0]);
                assert_eq!(first_move_nm(t, p).to_bits(), (sign * t.envelope_nm).to_bits(), "axis {axis} {p:?}");
                assert_eq!(clip_to_box_any(t, p)[2], sign * face);
            }
            p[2] = f32::INFINITY;
            assert_eq!(first_move_nm(t, p), t.envelope_nm);
        }
    }
    println!("beyond the rate face the exact u0 is within {worst_off:.1e} E of the envelope");
}

const H_S: f64 = 1.25e-3;
const SUB: usize = 5;

struct Body {
    inertia: [f64; 3],
    lag_up_s: f64,
    lag_down_s: f64,
    q: [f64; 4],
    w: [f64; 3],
    up: [f64; 3],
    down: [f64; 3],
    queued: [f32; 3],
    disturbance_nm: [f64; 3],
}

impl Body {
    fn new(scale: f64, lag_up_s: f64, lag_down_s: f64) -> Self {
        Body {
            inertia: INERTIA_MARV_TOML_CAD_NM_PER_RADS2.map(|j| f64::from(j) * scale),
            lag_up_s,
            lag_down_s,
            q: [1.0, 0.0, 0.0, 0.0],
            w: [0.0; 3],
            up: [0.0; 3],
            down: [0.0; 3],
            queued: [0.0; 3],
            disturbance_nm: [0.0; 3],
        }
    }

    fn nav(&self, k: u64) -> NavState {
        NavState {
            t_us: 1_000_000 + k * 1_250,
            attitude_quat: self.q.map(|v| v as f32),
            rates_rads: self.w.map(|v| v as f32),
            velocity_mps: [0.0; 3],
            position_m: [0.0; 3],
            valid: all_valid(),
            sigma: None,
        }
    }

    fn advance(&mut self, command_nm: [f32; 3]) {
        let applied = self.queued.map(f64::from);
        self.queued = command_nm;
        let dt = H_S / SUB as f64;
        let (gu, gd) = (1.0 - (-dt / self.lag_up_s).exp(), 1.0 - (-dt / self.lag_down_s).exp());
        for _ in 0..SUB {
            let mut tau = [0.0; 3];
            for i in 0..3 {
                self.up[i] += gu * (applied[i] - self.up[i]);
                self.down[i] += gd * (applied[i] - self.down[i]);
                tau[i] = 0.5 * (self.up[i] + self.down[i]) + self.disturbance_nm[i];
            }
            let [jx, jy, jz] = self.inertia;
            let [p, q, r] = self.w;
            let wdot = [
                (tau[0] - (jz - jy) * q * r) / jx,
                (tau[1] - (jx - jz) * r * p) / jy,
                (tau[2] - (jy - jx) * p * q) / jz,
            ];
            let [a, b, c, d] = self.q;
            let qdot = [
                0.5 * (-b * p - c * q - d * r),
                0.5 * (a * p + c * r - d * q),
                0.5 * (a * q - b * r + d * p),
                0.5 * (a * r + b * q - c * p),
            ];
            for (w, d) in self.w.iter_mut().zip(wdot) {
                *w += d * dt;
            }
            for (q, d) in self.q.iter_mut().zip(qdot) {
                *q += d * dt;
            }
            let n = self.q.iter().map(|v| v * v).sum::<f64>().sqrt();
            self.q = self.q.map(|v| v / n);
        }
    }

    fn angle_rad(&self, axis: usize) -> f64 {
        2.0 * self.q[axis + 1].atan2(self.q[0])
    }
}

fn all_valid() -> Valid {
    Valid {
        tilt: true,
        heading: true,
        rates: true,
        velocity_ne: true,
        velocity_d: true,
        position_ne: true,
        position_d: true,
    }
}

const NO_LIMIT: Saturation = Saturation {
    roll: false,
    pitch: false,
    yaw: false,
    thrust_low: false,
    thrust_high: false,
};

const FS_HZ: f32 = 800.0;
const PERIOD_US: u64 = 1_250;

fn weight_n() -> f32 {
    Settings::DEFAULT.ref_n
}

fn ground_n() -> f32 {
    Tuning::DEFAULT.ground_thrust_g * (weight_n() / GRAVITY_MPS2) * GRAVITY_MPS2
}

fn contract<L: TorqueLaw>(law: L) -> CtlContract<L> {
    CtlContract::new(&Tuning::DEFAULT, FS_HZ, weight_n(), law)
}

fn controller() -> CtlContract<Empc> {
    contract(Empc::new())
}

fn about(axis: usize, angle_rad: f32) -> [f32; 4] {
    let mut q = [(angle_rad / 2.0).cos(), 0.0, 0.0, 0.0];
    q[axis + 1] = (angle_rad / 2.0).sin();
    q
}

fn attitude(q: [f32; 4]) -> Setpoint {
    Setpoint::Attitude {
        attitude_quat: q,
        heading_rate_rads: 0.0,
        thrust_n: weight_n(),
    }
}

fn rates_sp(rates_rads: [f32; 3], thrust_n: f32) -> Setpoint {
    Setpoint::Rates { rates_rads, thrust_n }
}

fn interior_gain(axis: usize) -> [f64; 5] {
    let t = &TABLES[axis];
    let i = t.active.iter().position(|a| *a == [0, 0, 0]).unwrap();
    t.gain_any[i].map(f64::from)
}

const SWEEP_SCALE: [f64; 3] = [0.75, 1.0, 1.25];
const SWEEP_LAG_S: [(f32, f32); 3] = [(LAG_UP_MARV_TOML_S, LAG_DOWN_MARV_TOML_S), (0.03, 0.03), (0.06, 0.06)];

struct Response {
    rise_s: f64,
    overshoot_frac: f64,
    settle_s: f64,
    cross_rad: f64,
}

const STEP_RAD: f32 = 0.2;

fn step_response<L: TorqueLaw>(law: L, axis: usize, scale: f64, lag_up_s: f64, lag_down_s: f64) -> Response {
    let mut c = contract(law);
    let mut body = Body::new(scale, lag_up_s, lag_down_s);
    let sp = attitude(about(axis, STEP_RAD));
    let mut y = Vec::new();
    let mut cross: f64 = 0.0;
    for k in 0..(3.0 / H_S) as u64 {
        let d = c.update(&body.nav(k), &sp, &NO_LIMIT).unwrap();
        assert!(admissible_torque(&d.torque_nm));
        body.advance(d.torque_nm);
        y.push(body.angle_rad(axis));
        for other in (0..3).filter(|o| *o != axis) {
            cross = cross.max(body.angle_rad(other).abs());
        }
    }
    let target = f64::from(STEP_RAD);
    let first = |frac: f64| y.iter().position(|v| *v >= frac * target).map(|i| (i + 1) as f64 * H_S);
    let rise_s = first(0.9).unwrap_or(f64::INFINITY) - first(0.1).unwrap_or(0.0);
    let peak = y.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let settle_s = y.iter().rposition(|v| (v - target).abs() > 0.02 * target).map_or(0.0, |i| (i + 2) as f64 * H_S);
    assert_eq!(c.fallbacks(), 0);
    Response {
        rise_s,
        overshoot_frac: (peak - target) / target,
        settle_s,
        cross_rad: cross,
    }
}

const RISE_ROLL_PITCH_S: (f64, f64) = (0.13, 0.28);
const OVERSHOOT_ROLL_PITCH_FRAC: f64 = 0.01;
const SETTLE_ROLL_PITCH_S: f64 = 0.65;
const RISE_YAW_S: (f64, f64) = (0.38, 0.62);
const OVERSHOOT_YAW_FRAC: f64 = 0.01;
const SETTLE_YAW_S: f64 = 1.35;
const RISE_OF_LQI_RATIO: (f64, f64) = (0.75, 1.25);
const SETTLE_OF_LQI_RATIO: f64 = 1.25;

fn meets_step_bounds(axis: usize, r: &Response, lqi: &Response) -> bool {
    let (rise, over, settle) = if axis < 2 {
        (RISE_ROLL_PITCH_S, OVERSHOOT_ROLL_PITCH_FRAC, SETTLE_ROLL_PITCH_S)
    } else {
        (RISE_YAW_S, OVERSHOOT_YAW_FRAC, SETTLE_YAW_S)
    };
    let rise_ratio = r.rise_s / lqi.rise_s;
    rise.0 <= r.rise_s
        && r.rise_s <= rise.1
        && r.overshoot_frac <= over
        && r.settle_s <= settle
        && r.cross_rad < 0.01
        && RISE_OF_LQI_RATIO.0 <= rise_ratio
        && rise_ratio <= RISE_OF_LQI_RATIO.1
        && r.settle_s <= SETTLE_OF_LQI_RATIO * lqi.settle_s
}

#[test]
fn a_0_2_rad_attitude_step_meets_the_lqi_bounds_and_stays_near_lqi_at_every_card_inertia_and_lag() {
    let mut seen = Vec::new();
    for axis in 0..3 {
        for scale in SWEEP_SCALE {
            for (up, down) in SWEEP_LAG_S {
                let r = step_response(Empc::new(), axis, scale, f64::from(up), f64::from(down));
                let l = step_response(Lqi::new(), axis, scale, f64::from(up), f64::from(down));
                seen.push(format!(
                    "axis {axis} inertia x{scale} lag {up}/{down}: empc rise {:.3} s overshoot {:.3} % settle {:.3} s cross {:.5} rad | lqi rise {:.3} s overshoot {:.3} % settle {:.3} s",
                    r.rise_s,
                    100.0 * r.overshoot_frac,
                    r.settle_s,
                    r.cross_rad,
                    l.rise_s,
                    100.0 * l.overshoot_frac,
                    l.settle_s
                ));
                assert!(meets_step_bounds(axis, &r, &l), "{}", seen.join("\n"));
            }
        }
    }
    println!("{}", seen.join("\n"));
}

fn flipped_tables() -> &'static [AxisTable; 3] {
    let flip = |t: &AxisTable| AxisTable {
        gain_any: Vec::leak(t.gain_any.iter().map(|g| g.map(|v| -v)).collect()),
        ..*t
    };
    Box::leak(Box::new([flip(&TABLES[0]), flip(&TABLES[1]), flip(&TABLES[2])]))
}

fn off_by_one_leaf_tables() -> &'static [AxisTable; 3] {
    let shift = |t: &AxisTable| {
        let n = t.gain_any.len() as u8;
        let bump = |c: u8| if c & LEAF != 0 { LEAF | (((c & !LEAF) + 1) % n) } else { c };
        AxisTable {
            next: Vec::leak(t.next.iter().map(|[l, r]| [bump(*l), bump(*r)]).collect()),
            root: bump(t.root),
            ..*t
        }
    };
    Box::leak(Box::new([shift(&TABLES[0]), shift(&TABLES[1]), shift(&TABLES[2])]))
}

#[test]
fn negative_control_a_sign_flipped_table_fails_the_optimality_audit_and_the_step_bounds() {
    let a = audit(flipped_tables(), 2_000, 0x5eed_0001);
    assert!(a.failures > 1_000, "failures {}", a.failures);
    let law = Empc::with_tables(flipped_tables(), INTEGRAL_LIMIT_RAD);
    let mut c = contract(law);
    let mut body = Body::new(1.0, 0.045, 0.06);
    let sp = attitude(about(0, STEP_RAD));
    let mut diverged = false;
    for k in 0..800u64 {
        let d = c.update(&body.nav(k), &sp, &NO_LIMIT).unwrap();
        body.advance(d.torque_nm);
        diverged |= body.angle_rad(0).abs() > 1.0 || c.fallbacks() > 0;
    }
    println!("sign flip: audit failures {} of 6000, end angle {} rad, fallbacks {}", a.failures, body.angle_rad(0), c.fallbacks());
    assert!(diverged, "end angle {}", body.angle_rad(0));
}

#[test]
fn negative_control_an_off_by_one_leaf_fails_the_optimality_and_coverage_audits() {
    let a = audit(off_by_one_leaf_tables(), 2_000, 0x5eed_0001);
    assert!(a.failures > 500, "failures {}", a.failures);
    let t = &off_by_one_leaf_tables()[0];
    let qp0 = qp(0, &BLOCKS);
    let mut r = Rng(7);
    let misses = (0..2_000).filter(|k| !region_holds(t, &qp0, 0, sample(&mut r, t.box_any, *k))).count();
    println!("off-by-one leaf: audit failures {} of 6000, roll region misses {misses} of 2000", a.failures);
    assert!(misses > 500, "misses {misses}");
}

const DISTURBANCE_NM: [f64; 3] = [0.05, -0.05, 0.01];
const DISTURBANCE_ON_S: (f64, f64) = (0.5, 4.5);
const DISTURBANCE_PEAK_OF_LQR_OFFSET_FRAC: f64 = 0.5;
const DISTURBANCE_PEAK_OF_LQI_RATIO: f64 = 1.25;
const DISTURBANCE_BAND_OF_LQR_OFFSET_FRAC: f64 = 0.02;
const DISTURBANCE_SETTLE_S: [f64; 3] = [0.75, 0.75, 1.5];
const DISTURBANCE_RESIDUAL_RAD: f64 = 1e-5;

fn lqr_offset_rad(axis: usize, d_nm: f64) -> f64 {
    d_nm * (1.0 + f64::from(lqr::K_LAG_RATIO[axis])) / f64::from(lqr::K_ANGLE_NM_PER_RAD[axis])
}

struct Held {
    peak_rad: f64,
    settle_on_s: f64,
    settle_off_s: f64,
    residual_rad: f64,
    held_rad: f32,
    end_rad: f64,
    fallbacks: u32,
}

fn disturbance_run<L: TorqueLaw>(law: L, axis: usize, d_nm: f64, scale: f64, lag: (f32, f32), integral: impl Fn(&L) -> f32) -> Held {
    let band = DISTURBANCE_BAND_OF_LQR_OFFSET_FRAC * lqr_offset_rad(axis, d_nm).abs();
    let mut c = contract(law);
    let mut body = Body::new(scale, f64::from(lag.0), f64::from(lag.1));
    let sp = attitude([1.0, 0.0, 0.0, 0.0]);
    let mut h = Held {
        peak_rad: 0.0,
        settle_on_s: 0.0,
        settle_off_s: 0.0,
        residual_rad: f64::NAN,
        held_rad: f32::NAN,
        end_rad: 0.0,
        fallbacks: 0,
    };
    for k in 0..(7.0 / H_S) as u64 {
        let t_s = k as f64 * H_S;
        let on = (DISTURBANCE_ON_S.0..DISTURBANCE_ON_S.1).contains(&t_s);
        body.disturbance_nm[axis] = if on { d_nm } else { 0.0 };
        let out = c.update(&body.nav(k), &sp, &NO_LIMIT).unwrap();
        body.advance(out.torque_nm);
        let e = body.angle_rad(axis);
        h.peak_rad = h.peak_rad.max(e.abs());
        if e.abs() > band {
            if on {
                h.settle_on_s = t_s + H_S - DISTURBANCE_ON_S.0;
            } else if t_s >= DISTURBANCE_ON_S.1 {
                h.settle_off_s = t_s + H_S - DISTURBANCE_ON_S.1;
            }
        }
        if (DISTURBANCE_ON_S.1 - 0.01..DISTURBANCE_ON_S.1).contains(&t_s) {
            h.residual_rad = e.abs();
            h.held_rad = integral(c.law());
        }
    }
    h.end_rad = body.angle_rad(axis).abs();
    h.fallbacks = c.fallbacks();
    h
}

#[test]
fn a_constant_disturbance_torque_leaves_no_steady_error_and_settles_inside_the_bound_at_every_inertia_and_lag() {
    let mut seen = Vec::new();
    for (axis, d_nm) in DISTURBANCE_NM.into_iter().enumerate() {
        let lqr_off = lqr_offset_rad(axis, d_nm).abs();
        let band = DISTURBANCE_BAND_OF_LQR_OFFSET_FRAC * lqr_off;
        let g = interior_gain(axis);
        let held_want_rad = -d_nm * (1.0 - g[3]) / g[0];
        for scale in SWEEP_SCALE {
            for lag in SWEEP_LAG_S {
                let m = disturbance_run(Empc::new(), axis, d_nm, scale, lag, |l| l.integral_state_rad()[axis]);
                let l = disturbance_run(Lqi::new(), axis, d_nm, scale, lag, |l| l.integral_state_rad()[axis]);
                seen.push(format!(
                    "axis {axis} inertia x{scale} lag {}/{}: lqr offset {lqr_off:.5} rad, empc peak {:.5} rad (lqi {:.5}), settle on {:.3} s off {:.3} s (lqi {:.3}/{:.3}), residual {:.2e} rad, integral {:.6} vs {held_want_rad:.6} rad, end {:.2e} rad",
                    lag.0, lag.1, m.peak_rad, l.peak_rad, m.settle_on_s, m.settle_off_s, l.settle_on_s, l.settle_off_s, m.residual_rad, m.held_rad, m.end_rad
                ));
                let msg = seen.join("\n");
                assert!(m.peak_rad <= DISTURBANCE_PEAK_OF_LQR_OFFSET_FRAC * lqr_off, "{msg}");
                assert!(m.peak_rad <= DISTURBANCE_PEAK_OF_LQI_RATIO * l.peak_rad, "{msg}");
                assert!(m.settle_on_s <= DISTURBANCE_SETTLE_S[axis] && m.settle_off_s <= DISTURBANCE_SETTLE_S[axis], "{msg}");
                assert!(m.residual_rad <= DISTURBANCE_RESIDUAL_RAD, "{msg}");
                assert!((f64::from(m.held_rad) - held_want_rad).abs() <= 0.01 * held_want_rad.abs(), "{msg}");
                assert!(m.end_rad <= band, "{msg}");
                assert_eq!(m.fallbacks, 0);
            }
        }
    }
    println!("{}", seen.join("\n"));
}

fn pinned_run(law: Empc, axis: usize, over: f64) -> (bool, f32, f64, f64) {
    let g = interior_gain(axis);
    let limit = f64::from(INTEGRAL_LIMIT_RAD[axis]);
    let hold_nm = g[0] * limit / (1.0 - g[3]);
    let d_nm = over * hold_nm;
    let mut c = contract(law);
    let mut body = Body::new(1.0, f64::from(LAG_UP_MARV_TOML_S), f64::from(LAG_DOWN_MARV_TOML_S));
    body.disturbance_nm[axis] = d_nm;
    let sp = attitude([1.0, 0.0, 0.0, 0.0]);
    let mut inside = true;
    for k in 0..(6.0 / H_S) as u64 {
        let out = c.update(&body.nav(k), &sp, &NO_LIMIT).unwrap();
        body.advance(out.torque_nm);
        inside &= c.law().integral_state_rad()[axis].abs() <= INTEGRAL_LIMIT_RAD[axis];
    }
    let want_error_rad = -(d_nm * (1.0 - g[3]) - g[0] * limit) / g[1];
    let error_rad = -2.0 * (body.angle_rad(axis) / 2.0).sin();
    (inside, c.law().integral_state_rad()[axis], error_rad, want_error_rad)
}

#[test]
fn a_disturbance_beyond_the_integral_limit_pins_the_integral_and_leaves_the_offset_the_table_predicts() {
    for (axis, over) in [(0usize, 1.1f64), (2, 1.25)] {
        let (inside, held, error_rad, want_error_rad) = pinned_run(Empc::new(), axis, over);
        assert!(inside, "axis {axis}");
        assert_eq!(held.to_bits(), (-INTEGRAL_LIMIT_RAD[axis]).to_bits(), "axis {axis}");
        assert!((error_rad - want_error_rad).abs() <= 0.01 * want_error_rad.abs(), "axis {axis}: {error_rad} vs {want_error_rad}");
    }
}

#[test]
fn negative_control_without_the_integral_clamp_the_integral_leaves_the_table_box() {
    for (axis, over) in [(0usize, 1.1f64), (2, 1.25)] {
        let (inside, held, _, _) = pinned_run(Empc::with_tables(&TABLES, [f32::INFINITY; 3]), axis, over);
        println!("axis {axis}: without the clamp the integral ends at {held} rad, box {} rad", TABLES[axis].box_any[0]);
        assert!(!inside, "axis {axis}: integral {held}");
        assert!(held.abs() > TABLES[axis].box_any[0], "axis {axis}: integral {held}");
    }
}

const RATES_WANT_RADS: [f64; 3] = [1.0, -0.5, 0.3];
const RATES_OVERSHOOT_FRAC: f64 = 0.4;
const RATES_SETTLE_S: [f64; 3] = [0.5, 0.5, 0.9];
const RATES_RESIDUAL_RADS: f64 = 1e-4;

#[test]
fn a_rates_setpoint_is_tracked_with_no_steady_error_against_the_gyroscopic_torque_at_every_inertia_and_lag() {
    let mut seen = Vec::new();
    for scale in SWEEP_SCALE {
        for (up, down) in SWEEP_LAG_S {
            let mut c = controller();
            let mut body = Body::new(scale, f64::from(up), f64::from(down));
            let sp = rates_sp(RATES_WANT_RADS.map(|v| v as f32), weight_n());
            let mut peak = [0.0f64; 3];
            let mut settle = [0.0f64; 3];
            for k in 0..(3.0 / H_S) as u64 {
                let out = c.update(&body.nav(k), &sp, &NO_LIMIT).unwrap();
                body.advance(out.torque_nm);
                for i in 0..3 {
                    let want = RATES_WANT_RADS[i];
                    peak[i] = peak[i].max(body.w[i] / want);
                    if (body.w[i] - want).abs() > 0.02 * want.abs() {
                        settle[i] = (k + 2) as f64 * H_S;
                    }
                }
            }
            let err: [f64; 3] = core::array::from_fn(|i| (body.w[i] - RATES_WANT_RADS[i]).abs());
            seen.push(format!("inertia x{scale} lag {up}/{down}: overshoot {:?} settle {settle:?} s residual {err:?} rad/s", peak.map(|p| p - 1.0)));
            let msg = seen.join("\n");
            for i in 0..3 {
                assert!(peak[i] - 1.0 <= RATES_OVERSHOOT_FRAC, "{msg}");
                assert!(settle[i] <= RATES_SETTLE_S[i], "{msg}");
                assert!(err[i] <= RATES_RESIDUAL_RADS, "{msg}");
            }
            assert_eq!(c.fallbacks(), 0);
        }
    }
    println!("{}", seen.join("\n"));
}

fn level_nav(t_us: u64) -> NavState {
    NavState {
        t_us,
        attitude_quat: [1.0, 0.0, 0.0, 0.0],
        rates_rads: [0.0; 3],
        velocity_mps: [0.0; 3],
        position_m: [0.0; 3],
        valid: all_valid(),
        sigma: None,
    }
}

#[test]
fn a_limited_axis_freezes_the_integral_in_the_growing_direction_only() {
    let mut c = controller();
    let sp = rates_sp([4.0, -3.0, 0.2], weight_n());
    let roll_limited = Saturation { roll: true, ..NO_LIMIT };
    let mut t = 1_000_000;
    for _ in 0..5 {
        t += PERIOD_US;
        c.update(&level_nav(t), &sp, &NO_LIMIT).unwrap();
    }
    let before = c.law().integral_state_rad();
    assert!(before[0] > 0.0 && before[1] < 0.0 && before[2] > 0.0, "{before:?}");
    let mut prev = before;
    for k in 0..200 {
        t += PERIOD_US;
        let d = c.update(&level_nav(t), &sp, &roll_limited).unwrap();
        let now = c.law().integral_state_rad();
        assert!(now[0].abs() <= prev[0].abs(), "step {k}: the limited roll integral grew: {prev:?} -> {now:?}");
        assert!(now[1].abs() >= prev[1].abs() && now[2].abs() >= prev[2].abs(), "step {k}: {prev:?} -> {now:?}");
        assert!(admissible_torque(&d.torque_nm));
        prev = now;
    }
    assert_eq!(prev[0].to_bits(), before[0].to_bits());
    assert!(prev[1].abs() > 1.5 * before[1].abs() && prev[2].abs() > 1.5 * before[2].abs(), "{before:?} -> {prev:?}");
    let back = rates_sp([-4.0, -3.0, 0.2], weight_n());
    t += PERIOD_US;
    c.update(&level_nav(t), &back, &roll_limited).unwrap();
    let shrunk = c.law().integral_state_rad();
    assert!(shrunk[0].abs() < prev[0].abs(), "a limited integral must still shrink: {prev:?} -> {shrunk:?}");
}

#[test]
fn below_ground_thrust_the_integral_is_zero_and_the_torque_still_acts() {
    let mut c = controller();
    let below = ground_n() * 0.99;
    let mut t = 1_000_000;
    for _ in 0..2 {
        t += PERIOD_US;
        c.update(&level_nav(t), &rates_sp([2.0, -2.0, 1.0], weight_n()), &NO_LIMIT).unwrap();
    }
    assert!(c.law().integral_state_rad().iter().all(|v| *v != 0.0));
    for k in 0..300 {
        t += PERIOD_US;
        let d = c.update(&level_nav(t), &rates_sp([2.0, -2.0, 1.0], below), &NO_LIMIT).unwrap();
        assert_eq!(c.law().integral_state_rad(), [0.0; 3], "step {k}");
        assert_eq!(c.law().lag_state_nm(), [0.0; 3], "step {k}");
        assert!(d.torque_nm[0] > 0.0 && d.torque_nm[1] < 0.0 && d.torque_nm[2] > 0.0, "step {k}");
    }
    t += PERIOD_US;
    c.update(&level_nav(t), &rates_sp([2.0, -2.0, 1.0], ground_n()), &NO_LIMIT).unwrap();
    let i = c.law().integral_state_rad();
    assert!(i[0] > 0.0 && i[1] < 0.0 && i[2] > 0.0, "at ground thrust the integral runs again: {i:?}");
}

#[test]
fn reset_returns_the_empc_and_the_contract_to_a_fresh_start_bit_for_bit() {
    let run = |c: &mut CtlContract<Empc>, k0: u64| {
        let mut body = Body::new(1.0, 0.045, 0.06);
        body.disturbance_nm = [0.03, -0.02, 0.005];
        let sp = attitude(about(0, 0.3));
        let mut out = Vec::new();
        for k in 0..800 {
            let d = c.update(&body.nav(k0 + k), &sp, &NO_LIMIT).unwrap();
            body.advance(d.torque_nm);
            out.push(d.torque_nm.map(f32::to_bits));
        }
        out
    };
    let mut fresh = controller();
    let mut used = controller();
    let first = run(&mut used, 0);
    assert!(used.law().integral_state_rad().iter().all(|v| *v != 0.0));
    assert_ne!(used.law().lag_state_nm(), [0.0; 3]);
    used.reset();
    assert_eq!(*used.law(), Empc::new());
    assert_eq!(used.rate_log().p_nm, [0.0; 3]);
    assert_eq!(run(&mut used, 10_000), run(&mut fresh, 10_000));
    assert_eq!(first, run(&mut controller(), 0));
}

#[test]
fn contract_thrust_and_refusals_are_the_pids_bit_for_bit_with_the_empc_inside_and_its_torque_always_admissible() {
    let mut bare = CascadedPid::new(&Tuning::DEFAULT, FS_HZ, weight_n());
    let mut c = controller();
    let mut r = Rng(0x0bad_cafe);
    let mut t_us = 1_000_000u64;
    let (mut refused, mut differ, mut ground, mut air) = (0, 0, 0, 0);
    for k in 0..6_000usize {
        t_us += if k % 501 == 250 { 20_000 } else { PERIOD_US };
        if k % 1_700 == 1_000 {
            bare.reset();
            c.reset();
        }
        let nav = NavState {
            t_us,
            attitude_quat: r.quat(0.4),
            rates_rads: [r.unit() * 2.0, r.unit() * 2.0, r.unit()],
            velocity_mps: [r.unit(), r.unit(), r.unit() * 0.5],
            position_m: [r.unit() * 3.0, r.unit() * 3.0, -2.0 + r.unit()],
            valid: all_valid(),
            sigma: None,
        };
        let thrust_n = 7.0 + 7.0 * r.unit();
        let sp = match (k / 300) % 4 {
            0 => rates_sp([r.unit() * 3.0, r.unit() * 3.0, r.unit()], thrust_n),
            1 => Setpoint::Attitude {
                attitude_quat: r.quat(0.5),
                heading_rate_rads: r.unit(),
                thrust_n,
            },
            2 => Setpoint::Position {
                position_m: [r.unit() * 4.0, r.unit() * 4.0, -2.0 + r.unit()],
                velocity_mps: [r.unit(), r.unit(), r.unit() * 0.5],
                heading_rad: r.unit() * 3.0,
                heading_rate_rads: r.unit() * 0.5,
                accel_d_mps2: r.unit(),
                accel_ne_mps2: [r.unit(), r.unit()],
            },
            _ if r.bit(3) => Setpoint::Waypoint {
                position_m: [1.0, 2.0, -3.0],
                heading_rad: 0.5,
            },
            _ => rates_sp([0.0; 3], thrust_n),
        };
        let limited = Saturation {
            roll: r.bit(5),
            pitch: r.bit(5),
            yaw: r.bit(4),
            thrust_low: r.bit(7),
            thrust_high: r.bit(7),
        };
        let p = bare.update(&nav, &sp, &limited);
        let d = c.update(&nav, &sp, &limited);
        assert_eq!(d.is_err(), p.is_err(), "step {k}");
        assert_eq!(d.as_ref().ok().map(|o| o.thrust_n.to_bits()), p.as_ref().ok().map(|o| o.thrust_n.to_bits()), "step {k}");
        assert!(c.law().integral_state_rad().iter().zip(INTEGRAL_LIMIT_RAD).all(|(z, l)| z.abs() <= l), "step {k}");
        match (d, p) {
            (Ok(d), Ok(p)) => {
                assert!(admissible_torque(&d.torque_nm), "step {k}: {d:?}");
                assert_eq!(c.rate_log().p_nm.map(f32::to_bits), d.torque_nm.map(f32::to_bits), "step {k}");
                differ += usize::from(d.torque_nm.map(f32::to_bits) != p.torque_nm.map(f32::to_bits));
                if p.thrust_n < ground_n() {
                    ground += 1;
                } else {
                    air += 1;
                }
            }
            _ => refused += 1,
        }
    }
    assert_eq!(c.fallbacks(), 0);
    assert!(refused > 50 && differ > 4_000 && ground > 100 && air > 1_000, "refused {refused} differ {differ} ground {ground} air {air}");
}

struct Spiked {
    empc: Empc,
    bad_at: usize,
    calls: usize,
}

impl TorqueLaw for Spiked {
    fn torque_nm(&mut self, input: &LawInput) -> [f32; 3] {
        self.calls += 1;
        let out = self.empc.torque_nm(input);
        if self.calls == self.bad_at { [out[0], f32::NAN, out[2]] } else { out }
    }

    fn reset(&mut self) {
        self.empc.reset();
    }
}

#[test]
fn contract_a_bad_empc_torque_gives_the_pid_torque_latched_and_counted_and_reset_restarts_a_fresh_empc() {
    let mut bare = CascadedPid::new(&Tuning::DEFAULT, FS_HZ, weight_n());
    let mut c = contract(Spiked {
        empc: Empc::new(),
        bad_at: 60,
        calls: 0,
    });
    let mut body = Body::new(1.0, 0.045, 0.06);
    body.disturbance_nm = [0.02, 0.0, 0.0];
    let sp = attitude(about(1, 0.1));
    for k in 1..=200u64 {
        let nav = body.nav(k);
        let d = c.update(&nav, &sp, &NO_LIMIT).unwrap();
        let p = bare.update(&nav, &sp, &NO_LIMIT).unwrap();
        assert_eq!(d.thrust_n.to_bits(), p.thrust_n.to_bits());
        if k < 60 {
            assert!(!c.fallen_back(), "step {k}");
            assert_ne!(d.torque_nm.map(f32::to_bits), p.torque_nm.map(f32::to_bits), "step {k}");
        } else {
            assert!(c.fallen_back(), "step {k}");
            assert_eq!(c.fallbacks(), 1, "step {k}");
            assert_eq!(d.torque_nm.map(f32::to_bits), p.torque_nm.map(f32::to_bits), "step {k}: not the PID torque");
            assert_eq!(c.law().calls, 60, "step {k}: the law ran while latched");
        }
        body.advance(d.torque_nm);
    }
    c.reset();
    assert!(!c.fallen_back());
    assert_eq!(c.law().empc, Empc::new());
    let mut fresh = controller();
    let mut body = Body::new(1.0, 0.045, 0.06);
    for k in 0..400u64 {
        let nav = body.nav(10_000 + k);
        let d = c.update(&nav, &sp, &NO_LIMIT).unwrap();
        let f = fresh.update(&nav, &sp, &NO_LIMIT).unwrap();
        assert_eq!(d.torque_nm.map(f32::to_bits), f.torque_nm.map(f32::to_bits), "step {k} after reset");
        body.advance(d.torque_nm);
    }
    assert_eq!(c.fallbacks(), 1);
}

#[test]
fn a_nan_gyro_rate_makes_the_empc_torque_nan_and_the_contract_falls_back_to_the_pid() {
    for axis in 0..3 {
        let mut p = [0.0f32; 4];
        p[axis] = f32::NAN;
        assert!(first_move_nm(&TABLES[axis], p).is_nan(), "axis {axis}");
    }
    let mut bare = CascadedPid::new(&Tuning::DEFAULT, FS_HZ, weight_n());
    let mut c = controller();
    let sp = attitude(about(0, 0.1));
    let mut t = 1_000_000;
    for k in 0..50 {
        t += PERIOD_US;
        let mut nav = level_nav(t);
        if k == 20 {
            nav.rates_rads[1] = f32::NAN;
        }
        let p = bare.update(&nav, &sp, &NO_LIMIT).unwrap();
        let d = c.update(&nav, &sp, &NO_LIMIT).unwrap();
        if k < 20 {
            assert!(!c.fallen_back() && admissible_torque(&d.torque_nm), "step {k}: {d:?}");
        } else {
            assert!(c.fallen_back(), "step {k}");
            assert_eq!(d.torque_nm.map(f32::to_bits), p.torque_nm.map(f32::to_bits), "step {k}: not the PID torque");
        }
    }
    assert_eq!(c.fallbacks(), 1);
}

#[test]
fn the_empc_torque_stays_inside_the_envelope_and_its_states_inside_the_table_box_for_any_sound_input() {
    let mut c = controller();
    let mut r = Rng(99);
    let mut t = 1_000_000;
    for k in 0..20_000 {
        t += PERIOD_US;
        let q = if k % 3 == 0 { [0.0, 1.0, 0.0, 0.0] } else { r.quat(3.0) };
        let nav = NavState {
            attitude_quat: q,
            rates_rads: [r.unit() * 1e3, r.unit() * 1e3, r.unit() * 1e3],
            ..level_nav(t)
        };
        let sp = if k % 2 == 0 {
            Setpoint::Attitude {
                attitude_quat: r.quat(3.0),
                heading_rate_rads: r.unit() * 50.0,
                thrust_n: 2.0 * weight_n(),
            }
        } else {
            rates_sp([r.unit() * 1e3, r.unit() * 1e3, r.unit() * 1e3], 2.0 * weight_n())
        };
        let lim = Saturation {
            roll: r.bit(2),
            pitch: r.bit(2),
            yaw: r.bit(2),
            ..NO_LIMIT
        };
        let Ok(d) = c.update(&nav, &sp, &lim) else {
            continue;
        };
        assert!(admissible_torque(&d.torque_nm), "step {k}: {d:?}");
        for (axis, tb) in TABLES.iter().enumerate() {
            assert!(c.law().integral_state_rad()[axis].abs() <= tb.box_any[0], "step {k}");
            assert!(c.law().lag_state_nm()[axis].abs() <= tb.box_any[3], "step {k}");
        }
    }
    assert_eq!(c.fallbacks(), 0);
}

#[test]
fn the_table_fits_its_budget_and_the_worst_lookup_is_bounded() {
    let regions: Vec<usize> = TABLES.iter().map(|t| t.gain_any.len()).collect();
    let nodes: Vec<usize> = TABLES.iter().map(|t| t.plane_any.len()).collect();
    let bytes: usize = TABLES.iter().map(|t| 1 + 16 + 22 * t.plane_any.len() + 23 * t.gain_any.len() + 36 + 48 + 64 + 4).sum();
    assert_eq!(bytes, TABLE_BYTES);
    const { assert!(TABLE_BYTES <= 12 * 1024) };
    assert!(regions.iter().all(|r| *r <= 27));
    let worst_ops = BST_DEPTH_MAX * (4 + 3 + 1) + (4 + 4) + 2 * 4 + 2;
    println!("table {TABLE_BYTES} B, regions {regions:?}, nodes {nodes:?}, depth {BST_DEPTH_MAX}, worst lookup {worst_ops} flops and compares");
}
