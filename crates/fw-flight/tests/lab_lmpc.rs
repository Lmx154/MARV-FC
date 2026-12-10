#![cfg(feature = "lab")]

use core::cell::Cell;
use core::cmp::Ordering;
use core::ops::{Add, Mul, Neg, Sub};

use fw_core::calib::GRAVITY_MPS2;
use fw_flight::gnc::{Controller, NavState, Saturation, Setpoint, Valid};
use fw_flight::hover_ref::Settings;
use fw_flight::lab::ctl::{CtlContract, LawInput, TORQUE_ENVELOPE_NM, Target, TorqueLaw, admissible_torque};
use fw_flight::lab::empc::{AxisTable, Empc, first_move_nm};
use fw_flight::lab::empc_table::TABLES as EMPC_TABLES;
use fw_flight::lab::lmpc::{Arith, Lmpc, LmpcAxis, Solution, UNCONVERGED_OF_ENVELOPE_FRAC, iterate_any, start_any};
use fw_flight::lab::lmpc_table::{ITERATIONS, ITERATIONS_MAX, TABLES};
use fw_flight::lab::lqi::{INTEGRAL_LIMIT_RAD, Lqi};
use fw_flight::lab::lqr::{self, INERTIA_MARV_TOML_CAD_NM_PER_RADS2, LAG_DOWN_MARV_TOML_S, LAG_UP_MARV_TOML_S};
use fw_flight::pid::CascadedPid;
use fw_flight::tuning::Tuning;

fn f(v: f32) -> f64 {
    f64::from(v)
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

fn clip(t: &AxisTable, p: [f32; 4]) -> [f64; 4] {
    core::array::from_fn(|j| f(p[j].clamp(-t.box_any[j], t.box_any[j])))
}

fn exact(t: &AxisTable, p: [f64; 4]) -> [f64; 3] {
    let h = t.hessian_any.map(|row| row.map(f64::from));
    let lin: [f64; 3] = t.linear_any.map(|row| (0..4).map(|c| f(row[c]) * p[c]).sum());
    let e = f(t.envelope_nm);
    let mut best: Option<(f64, [f64; 3])> = None;
    for code in 0..27u8 {
        let active = [code % 3, (code / 3) % 3, code / 9];
        let mut v = active.map(|a| match a {
            1 => e,
            2 => -e,
            _ => 0.0,
        });
        let free: Vec<usize> = (0..3).filter(|&i| active[i] == 0).collect();
        if !free.is_empty() {
            let a = free.iter().map(|&i| free.iter().map(|&j| h[i][j]).collect()).collect();
            let b = free.iter().map(|&i| -lin[i] - (0..3).filter(|j| active[*j] != 0).map(|j| h[i][j] * v[j]).sum::<f64>()).collect();
            for (&i, x) in free.iter().zip(solve(a, b)) {
                v[i] = x;
            }
        }
        if v.iter().any(|x| x.abs() > e * (1.0 + 1e-12)) {
            continue;
        }
        let cost: f64 = (0..3).map(|i| v[i] * ((0..3).map(|j| h[i][j] * v[j]).sum::<f64>() + 2.0 * lin[i])).sum();
        if best.is_none_or(|(b, _)| cost < b) {
            best = Some((cost, v));
        }
    }
    best.unwrap().1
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

const TOL_OF_ENVELOPE_FRAC: f64 = 0.01;
const CERTIFICATE_SLACK_OF_ENVELOPE_FRAC: f64 = 1e-5;
const CORRUPT: [[f32; 3]; 3] = [[f32::NAN; 3], [f32::INFINITY, f32::NEG_INFINITY, 0.0], [1e30, -1e30, 1e30]];

#[derive(Default, Debug)]
struct Audit {
    runs: usize,
    failures: usize,
    failures_by_start: [usize; 4],
    out_of_envelope: usize,
    certificate_misses: usize,
    worst_exact_frac: f64,
    worst_empc_frac: f64,
    worst_residual_frac: f64,
    worst_by_start: [f64; 4],
}

fn audit<const K: usize>(tables: &[LmpcAxis; 3], samples: usize, seed: u32, guard: bool) -> Audit {
    let mut a = Audit::default();
    let mut r = Rng(seed);
    for (axis, t) in tables.iter().enumerate() {
        let et = &EMPC_TABLES[axis];
        let e = f(et.envelope_nm);
        let mut prev = [0.0f32; 3];
        let mut points: Vec<[f32; 4]> = (0..16u32)
            .map(|corner| core::array::from_fn(|j| if corner >> j & 1 == 1 { et.box_any[j] } else { -et.box_any[j] }))
            .collect();
        points.push([0.0; 4]);
        for k in 0..samples {
            points.push(sample(&mut r, et.box_any, k));
        }
        for (k, p) in points.into_iter().enumerate() {
            let u_exact = exact(et, clip(et, p))[0];
            let u_empc = f(first_move_nm(et, p));
            let random: [f32; 3] = core::array::from_fn(|i| TABLES[axis].bound_any[i] * r.unit());
            for (s, start) in [[0.0; 3], prev, random, CORRUPT[k % 3]].into_iter().enumerate() {
                let from = if guard { start_any(t, start) } else { start };
                let sol = iterate_any::<f32, K>(t, p, from);
                let u0 = f(sol.u0_nm);
                let err_exact = (u0 - u_exact).abs() / e;
                let err_empc = (u0 - u_empc).abs() / e;
                a.runs += 1;
                a.worst_exact_frac = a.worst_exact_frac.max(err_exact);
                a.worst_empc_frac = a.worst_empc_frac.max(err_empc);
                a.worst_residual_frac = a.worst_residual_frac.max(f(sol.residual_nm) / e);
                a.worst_by_start[s] = a.worst_by_start[s].max(err_exact);
                let outside = !(u0.abs() <= e * (1.0 + 1e-6));
                a.out_of_envelope += usize::from(outside);
                a.certificate_misses += usize::from(!(err_exact <= f(sol.residual_nm) / e + CERTIFICATE_SLACK_OF_ENVELOPE_FRAC));
                if !(err_exact <= TOL_OF_ENVELOPE_FRAC && err_empc <= TOL_OF_ENVELOPE_FRAC) || outside {
                    a.failures += 1;
                    a.failures_by_start[s] += 1;
                }
                if s == 1 {
                    prev = sol.moves_any;
                }
            }
        }
    }
    a
}

#[test]
fn the_fista_data_is_the_jacobi_scaled_empc_qp_with_its_step_momentum_and_certificate() {
    assert!(ITERATIONS <= ITERATIONS_MAX);
    assert_eq!(ITERATIONS_MAX, 40);
    let close = |got: f32, want: f64, scale: f64| (f(got) - want).abs() <= 2e-5 * want.abs() + 1e-6 * scale;
    for (axis, (t, et)) in TABLES.iter().zip(&EMPC_TABLES).enumerate() {
        assert_eq!(t.box_any.map(f32::to_bits), et.box_any.map(f32::to_bits), "axis {axis}");
        assert_eq!(t.envelope_nm.to_bits(), TORQUE_ENVELOPE_NM[axis].to_bits(), "axis {axis}");
        let h = et.hessian_any.map(|row| row.map(f64::from));
        let d: [f64; 3] = core::array::from_fn(|i| 1.0 / h[i][i].sqrt());
        let hs: [[f64; 3]; 3] = core::array::from_fn(|i| core::array::from_fn(|j| d[i] * h[i][j] * d[j]));
        let mut a = hs;
        for _ in 0..60 {
            for p in 0..3 {
                for q in p + 1..3 {
                    if a[p][q] == 0.0 {
                        continue;
                    }
                    let th = 0.5 * (2.0 * a[p][q]).atan2(a[q][q] - a[p][p]);
                    let (c, s) = (th.cos(), th.sin());
                    for row in a.iter_mut() {
                        let (kp, kq) = (row[p], row[q]);
                        row[p] = c * kp - s * kq;
                        row[q] = s * kp + c * kq;
                    }
                    let (rp, rq) = (a[p], a[q]);
                    for k in 0..3 {
                        a[p][k] = c * rp[k] - s * rq[k];
                        a[q][k] = s * rp[k] + c * rq[k];
                    }
                }
            }
        }
        let ev = [a[0][0], a[1][1], a[2][2]];
        let (lip, mu) = (2.0 * ev.iter().copied().fold(f64::MIN, f64::max), 2.0 * ev.iter().copied().fold(f64::MAX, f64::min));
        let trace: f64 = (0..3).map(|i| hs[i][i]).sum();
        assert!((ev.iter().sum::<f64>() - trace).abs() < 1e-9, "axis {axis} {ev:?}");
        assert!(close(t.lipschitz_any, lip, 1.0) && close(t.convexity_any, mu, 1.0), "axis {axis}: L {} mu {} vs {lip} {mu}", t.lipschitz_any, t.convexity_any);
        let root = (lip / mu).sqrt();
        assert!(close(t.momentum_ratio, (root - 1.0) / (root + 1.0), 1.0), "axis {axis}");
        assert!(close(t.certify_any, d[0] * lip / mu, d[0]), "axis {axis}");
        let e = f(et.envelope_nm);
        for i in 0..3 {
            assert!(close(t.scale_any[i], d[i], d[i]), "axis {axis} D[{i}]");
            assert!(close(t.bound_any[i], e / d[i], e / d[i]), "axis {axis} bound[{i}]");
            for j in 0..3 {
                let want = f64::from(u8::from(i == j)) - 2.0 * hs[i][j] / lip;
                assert!(close(t.iterate_any[i][j], want, 1.0), "axis {axis} G[{i}][{j}] {} vs {want}", t.iterate_any[i][j]);
            }
            let fs = et.linear_any[i].iter().fold(0.0f64, |m, v| m.max(f(*v).abs()));
            for j in 0..4 {
                let want = -2.0 * d[i] * f(et.linear_any[i][j]) / lip;
                assert!(close(t.drive_any[i][j], want, 2.0 * d[i] * fs / lip), "axis {axis} drive[{i}][{j}] {} vs {want}", t.drive_any[i][j]);
            }
        }
        println!("axis {axis}: L {lip:.5} mu {mu:.5} L/mu {:.3} momentum {:.4} D {d:?}", lip / mu, t.momentum_ratio);
    }
}

#[test]
fn ten_thousand_random_parameters_per_axis_cold_and_warm_give_u0_within_one_percent_of_e_of_the_exact_qp_and_the_empc_table() {
    let a = audit::<ITERATIONS>(&TABLES, 10_000, 0x5eed_0001, true);
    println!(
        "K {ITERATIONS}: {} runs, failures {}, worst |u0 - u0*| {:.2e} E (exact QP), {:.2e} E (EMPC table), by start (cold, warm, random, corrupt) {:?} E, worst residual {:.2e} E, certificate misses {}, outside E {}",
        a.runs, a.failures, a.worst_exact_frac, a.worst_empc_frac, a.worst_by_start, a.worst_residual_frac, a.certificate_misses, a.out_of_envelope
    );
    assert_eq!(a.runs, 3 * 4 * 10_017);
    assert_eq!(a.failures, 0);
    assert_eq!(a.out_of_envelope, 0);
    assert_eq!(a.certificate_misses, 0);
    assert!(a.worst_exact_frac <= TOL_OF_ENVELOPE_FRAC && a.worst_empc_frac <= TOL_OF_ENVELOPE_FRAC);
}

#[test]
fn the_iteration_count_meets_the_tolerance_with_margin_and_stays_under_the_cap() {
    let worst = [
        (5, audit::<5>(&TABLES, 2_000, 0x5eed_0002, true).worst_exact_frac),
        (10, audit::<10>(&TABLES, 2_000, 0x5eed_0002, true).worst_exact_frac),
        (15, audit::<15>(&TABLES, 2_000, 0x5eed_0002, true).worst_exact_frac),
        (20, audit::<20>(&TABLES, 2_000, 0x5eed_0002, true).worst_exact_frac),
        (25, audit::<25>(&TABLES, 2_000, 0x5eed_0002, true).worst_exact_frac),
        (30, audit::<30>(&TABLES, 2_000, 0x5eed_0002, true).worst_exact_frac),
        (40, audit::<40>(&TABLES, 2_000, 0x5eed_0002, true).worst_exact_frac),
    ];
    println!("worst |u0 - u0*| / E by K: {worst:?}");
    let least = worst.iter().find(|(_, w)| *w <= TOL_OF_ENVELOPE_FRAC).map(|(k, _)| *k).unwrap();
    assert!(least <= ITERATIONS && ITERATIONS <= ITERATIONS_MAX, "least K {least}");
    assert!(worst.iter().all(|(k, w)| *k < ITERATIONS || *w <= 0.1 * TOL_OF_ENVELOPE_FRAC), "{worst:?}");
}

fn step_times_ten() -> &'static [LmpcAxis; 3] {
    let bad = |t: &LmpcAxis| LmpcAxis {
        iterate_any: core::array::from_fn(|i| core::array::from_fn(|j| 10.0 * t.iterate_any[i][j] - 9.0 * f32::from(u8::from(i == j)))),
        drive_any: t.drive_any.map(|row| row.map(|v| 10.0 * v)),
        ..*t
    };
    Box::leak(Box::new([bad(&TABLES[0]), bad(&TABLES[1]), bad(&TABLES[2])]))
}

fn no_projection() -> &'static [LmpcAxis; 3] {
    let bad = |t: &LmpcAxis| LmpcAxis {
        bound_any: [f32::INFINITY; 3],
        ..*t
    };
    Box::leak(Box::new([bad(&TABLES[0]), bad(&TABLES[1]), bad(&TABLES[2])]))
}

#[test]
fn negative_control_a_step_ten_times_one_over_l_fails_the_accuracy_audit_and_trips_the_counter() {
    let a = audit::<ITERATIONS>(step_times_ten(), 2_000, 0x5eed_0001, true);
    println!("step x10: {} of {} runs fail, worst {:.3} E, worst residual {:.3e} E", a.failures, a.runs, a.worst_exact_frac, a.worst_residual_frac);
    assert!(a.failures > a.runs / 2, "failures {}", a.failures);
    let mut c = contract(Lmpc::with_tables(step_times_ten(), INTEGRAL_LIMIT_RAD));
    let mut body = Body::new(1.0, 0.045, 0.06);
    let sp = attitude(about(0, STEP_RAD));
    for k in 0..400u64 {
        let d = c.update(&body.nav(k), &sp, &NO_LIMIT).unwrap();
        body.advance(d.torque_nm);
    }
    println!("step x10 in the law: unconverged {:?}, fallbacks {}", c.law().unconverged(), c.fallbacks());
    assert!(c.law().unconverged()[0] > 100, "{:?}", c.law().unconverged());
    assert_eq!(c.fallbacks(), 0);
}

#[test]
fn negative_control_without_the_projection_u0_leaves_the_envelope_and_misses_the_exact_qp() {
    let a = audit::<ITERATIONS>(no_projection(), 2_000, 0x5eed_0001, true);
    println!("no projection: {} of {} runs fail, {} outside E, worst {:.3} E", a.failures, a.runs, a.out_of_envelope, a.worst_exact_frac);
    assert!(a.failures > a.runs / 4 && a.out_of_envelope > a.runs / 4, "{a:?}");
}

#[test]
fn negative_control_a_corrupted_warm_start_without_the_guard_poisons_every_later_step_until_reset() {
    let a = audit::<ITERATIONS>(&TABLES, 2_000, 0x5eed_0001, false);
    println!("unguarded: {} of {} runs fail (by start, cold warm random corrupt: {:?}), {} outside E", a.failures, a.runs, a.failures_by_start, a.out_of_envelope);
    assert_eq!(a.failures_by_start[..3], [0; 3], "{a:?}");
    assert!(a.failures_by_start[3] >= a.runs / 4 / 2, "{a:?}");
    let mut r = Rng(31);
    for (axis, t) in TABLES.iter().enumerate() {
        let et = &EMPC_TABLES[axis];
        let e = f(et.envelope_nm);
        for corrupt in CORRUPT.into_iter().take(2) {
            let (mut raw, mut guarded) = (corrupt, corrupt);
            for k in 0..200 {
                let p = sample(&mut r, et.box_any, k);
                let want = exact(et, clip(et, p))[0];
                let s_raw = iterate_any::<f32, ITERATIONS>(t, p, raw);
                let s_guarded = iterate_any::<f32, ITERATIONS>(t, p, start_any(t, guarded));
                assert!(s_raw.u0_nm.is_nan(), "axis {axis} step {k}: {corrupt:?} -> {}", s_raw.u0_nm);
                assert!((f(s_guarded.u0_nm) - want).abs() <= TOL_OF_ENVELOPE_FRAC * e, "axis {axis} step {k}");
                raw = s_raw.moves_any;
                guarded = s_guarded.moves_any;
            }
        }
    }
    let mut fresh = Lmpc::new();
    let mut hit = Lmpc::new();
    let mut r = Rng(5);
    for k in 0..400 {
        if k == 100 {
            hit.set_warm_moves(CORRUPT);
        }
        let nav = NavState {
            attitude_quat: r.quat(0.5),
            rates_rads: [r.unit() * 3.0, r.unit() * 3.0, r.unit()],
            ..level_nav(1_000_000 + k * PERIOD_US)
        };
        let input = law_input(&nav, Target::Attitude {
            attitude_quat: r.quat(0.5),
            rates_ff_rads: [0.0; 3],
        });
        let (a_nm, b_nm) = (fresh.torque_nm(&input), hit.torque_nm(&input));
        assert!(admissible_torque(&b_nm), "step {k}: {b_nm:?}");
        for i in 0..3 {
            assert!(f((a_nm[i] - b_nm[i]).abs()) <= TOL_OF_ENVELOPE_FRAC * f(TORQUE_ENVELOPE_NM[i]), "step {k} axis {i}: {a_nm:?} vs {b_nm:?}");
        }
    }
    assert!(hit.moves_any().iter().flatten().all(|v| v.is_finite()));
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Ops {
    mul: usize,
    add: usize,
    neg: usize,
    cmp: usize,
    finite: usize,
}

thread_local! {
    static OPS: Cell<Ops> = const { Cell::new(Ops { mul: 0, add: 0, neg: 0, cmp: 0, finite: 0 }) };
}

fn bump(g: impl Fn(&mut Ops)) {
    OPS.with(|c| {
        let mut o = c.get();
        g(&mut o);
        c.set(o);
    });
}

#[derive(Clone, Copy, Debug)]
struct Tally(f32);

impl Add for Tally {
    type Output = Tally;
    fn add(self, o: Tally) -> Tally {
        bump(|n| n.add += 1);
        Tally(self.0 + o.0)
    }
}

impl Sub for Tally {
    type Output = Tally;
    fn sub(self, o: Tally) -> Tally {
        bump(|n| n.add += 1);
        Tally(self.0 - o.0)
    }
}

impl Mul for Tally {
    type Output = Tally;
    fn mul(self, o: Tally) -> Tally {
        bump(|n| n.mul += 1);
        Tally(self.0 * o.0)
    }
}

impl Neg for Tally {
    type Output = Tally;
    fn neg(self) -> Tally {
        bump(|n| n.neg += 1);
        Tally(-self.0)
    }
}

impl PartialEq for Tally {
    fn eq(&self, o: &Tally) -> bool {
        bump(|n| n.cmp += 1);
        self.0 == o.0
    }
}

impl PartialOrd for Tally {
    fn partial_cmp(&self, o: &Tally) -> Option<Ordering> {
        bump(|n| n.cmp += 1);
        self.0.partial_cmp(&o.0)
    }
}

impl Arith for Tally {
    fn of(value_any: f32) -> Tally {
        Tally(value_any)
    }

    fn finite(self) -> bool {
        bump(|n| n.finite += 1);
        self.0.is_finite()
    }
}

fn counted(t: &LmpcAxis, p: [f32; 4], warm: [f32; 3]) -> (Ops, Solution<Tally>) {
    OPS.with(|c| c.set(Ops::default()));
    let start = start_any(t, warm.map(Tally));
    let sol = iterate_any::<Tally, ITERATIONS>(t, p.map(Tally), start);
    (OPS.with(Cell::get), sol)
}

#[test]
fn the_worst_case_solve_is_a_fixed_count_of_operations_with_no_divide() {
    let k = ITERATIONS;
    let bound = Ops {
        mul: 12 + 12 * k + 9 + 2,
        add: 9 + 15 * k + 9 + 3 + 2,
        neg: 3 + 4 + 3 + 3,
        cmp: 6 + 8 + 6 * k + 6 + 3,
        finite: 3,
    };
    let mut worst = Ops::default();
    let mut r = Rng(77);
    for (axis, t) in TABLES.iter().enumerate() {
        for n in 0..3_000 {
            let p = sample(&mut r, t.box_any, n).map(|v| v * 1.5);
            let warm: [f32; 3] = match n % 4 {
                0 => CORRUPT[n % 3],
                1 => [0.0; 3],
                _ => core::array::from_fn(|i| 1.2 * t.bound_any[i] * r.unit()),
            };
            let (ops, sol) = counted(t, p, warm);
            let plain = iterate_any::<f32, ITERATIONS>(t, p, start_any(t, warm));
            assert_eq!(sol.u0_nm.0.to_bits(), plain.u0_nm.to_bits(), "axis {axis}: the counted solve is the f32 solve");
            assert_eq!(sol.residual_nm.0.to_bits(), plain.residual_nm.to_bits());
            assert_eq!((ops.mul, ops.add), (bound.mul, bound.add), "axis {axis}: {ops:?}");
            assert!(ops.cmp <= bound.cmp && ops.neg <= bound.neg && ops.finite <= bound.finite, "axis {axis}: {ops:?} vs {bound:?}");
            worst = Ops {
                mul: worst.mul.max(ops.mul),
                add: worst.add.max(ops.add),
                neg: worst.neg.max(ops.neg),
                cmp: worst.cmp.max(ops.cmp),
                finite: worst.finite.max(ops.finite),
            };
        }
    }
    assert_eq!((worst.mul, worst.add, worst.cmp, worst.finite), (bound.mul, bound.add, bound.cmp, bound.finite));
    assert!(worst.neg <= bound.neg);
    let flops = 3 * (bound.mul + bound.add + bound.neg);
    println!(
        "K {k}: per axis measured worst {worst:?}, bound {bound:?}; per step (3 axes) {flops} flops and {} compares in the solve, 0 divides (Arith has no Div); the law adds 1 divide and 1 expf per step",
        3 * (bound.cmp + bound.finite)
    );
    assert!(flops <= 3 * 700 && 3 * (bound.cmp + bound.finite) <= 3 * 200);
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

fn controller() -> CtlContract<Lmpc> {
    contract(Lmpc::new())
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

fn law_input(nav: &NavState, target: Target) -> LawInput<'_> {
    LawInput {
        target,
        nav,
        rates_rads: nav.rates_rads,
        dt_s: 1.0 / FS_HZ,
        limited: NO_LIMIT,
        below_ground: false,
        pid_torque_nm: [0.0; 3],
    }
}

fn interior_gain(axis: usize) -> [f64; 5] {
    let t = &EMPC_TABLES[axis];
    let i = t.active.iter().position(|a| *a == [0, 0, 0]).unwrap();
    t.gain_any[i].map(f64::from)
}

#[test]
fn the_lmpc_law_agrees_with_the_empc_law_within_one_percent_of_e_on_ten_thousand_random_inputs() {
    let mut lmpc = Lmpc::new();
    let mut empc = Empc::new();
    let mut r = Rng(0xa9e3);
    let mut worst = [0.0f64; 3];
    for k in 0..10_000u64 {
        let nav = NavState {
            attitude_quat: r.quat(1.5),
            rates_rads: [r.unit() * 8.0, r.unit() * 8.0, r.unit() * 4.0],
            ..level_nav(1_000_000 + k * PERIOD_US)
        };
        let target = if r.bit(3) {
            Target::Rates {
                rates_rads: [r.unit() * 8.0, r.unit() * 8.0, r.unit() * 4.0],
            }
        } else {
            Target::Attitude {
                attitude_quat: r.quat(1.5),
                rates_ff_rads: [r.unit(), r.unit(), r.unit()],
            }
        };
        let input = law_input(&nav, target);
        let (a_nm, b_nm) = (lmpc.torque_nm(&input), empc.torque_nm(&input));
        assert!(admissible_torque(&a_nm), "step {k}: {a_nm:?}");
        for i in 0..3 {
            worst[i] = worst[i].max(f((a_nm[i] - b_nm[i]).abs()) / f(TORQUE_ENVELOPE_NM[i]));
        }
    }
    println!("worst |LMPC - EMPC| per axis {worst:?} E, unconverged {:?}, last residual {:?} N m", lmpc.unconverged(), lmpc.residual_nm());
    assert!(worst.iter().all(|w| *w <= TOL_OF_ENVELOPE_FRAC), "{worst:?}");
    assert_eq!(lmpc.unconverged(), [0; 3]);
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
fn a_0_2_rad_attitude_step_meets_the_empc_bounds_and_stays_near_lqi_at_every_card_inertia_and_lag() {
    let mut seen = Vec::new();
    for axis in 0..3 {
        for scale in SWEEP_SCALE {
            for (up, down) in SWEEP_LAG_S {
                let r = step_response(Lmpc::new(), axis, scale, f64::from(up), f64::from(down));
                let l = step_response(Lqi::new(), axis, scale, f64::from(up), f64::from(down));
                seen.push(format!(
                    "axis {axis} inertia x{scale} lag {up}/{down}: lmpc rise {:.3} s overshoot {:.3} % settle {:.3} s cross {:.5} rad | lqi rise {:.3} s overshoot {:.3} % settle {:.3} s",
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
                let m = disturbance_run(Lmpc::new(), axis, d_nm, scale, lag, |l| l.integral_state_rad()[axis]);
                let l = disturbance_run(Lqi::new(), axis, d_nm, scale, lag, |l| l.integral_state_rad()[axis]);
                seen.push(format!(
                    "axis {axis} inertia x{scale} lag {}/{}: lqr offset {lqr_off:.5} rad, lmpc peak {:.5} rad (lqi {:.5}), settle on {:.3} s off {:.3} s (lqi {:.3}/{:.3}), residual {:.2e} rad, integral {:.6} vs {held_want_rad:.6} rad, end {:.2e} rad",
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

fn pinned_run(law: Lmpc, axis: usize, over: f64) -> (bool, f32, f64, f64) {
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
fn a_disturbance_beyond_the_integral_limit_pins_the_integral_and_leaves_the_offset_the_qp_predicts() {
    for (axis, over) in [(0usize, 1.1f64), (2, 1.25)] {
        let (inside, held, error_rad, want_error_rad) = pinned_run(Lmpc::new(), axis, over);
        assert!(inside, "axis {axis}");
        assert_eq!(held.to_bits(), (-INTEGRAL_LIMIT_RAD[axis]).to_bits(), "axis {axis}");
        assert!((error_rad - want_error_rad).abs() <= 0.01 * want_error_rad.abs(), "axis {axis}: {error_rad} vs {want_error_rad}");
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
            assert_eq!(c.law().unconverged(), [0; 3], "{msg}");
        }
    }
    println!("{}", seen.join("\n"));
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
fn reset_returns_the_lmpc_and_the_contract_to_a_fresh_cold_start_bit_for_bit() {
    let run = |c: &mut CtlContract<Lmpc>, k0: u64| {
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
    assert!(used.law().moves_any().iter().flatten().all(|v| *v != 0.0));
    used.reset();
    assert_eq!(*used.law(), Lmpc::new());
    assert_eq!(used.law().moves_any(), [[0.0; 3]; 3]);
    assert_eq!(used.rate_log().p_nm, [0.0; 3]);
    assert_eq!(run(&mut used, 10_000), run(&mut fresh, 10_000));
    assert_eq!(first, run(&mut controller(), 0));
}

#[test]
fn contract_thrust_and_refusals_are_the_pids_bit_for_bit_with_the_lmpc_inside_and_its_torque_always_admissible() {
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
    lmpc: Lmpc,
    bad_at: usize,
    calls: usize,
}

impl TorqueLaw for Spiked {
    fn torque_nm(&mut self, input: &LawInput) -> [f32; 3] {
        self.calls += 1;
        let out = self.lmpc.torque_nm(input);
        if self.calls == self.bad_at { [out[0], f32::NAN, out[2]] } else { out }
    }

    fn reset(&mut self) {
        self.lmpc.reset();
    }
}

#[test]
fn contract_a_bad_lmpc_torque_gives_the_pid_torque_latched_and_counted_and_reset_restarts_a_fresh_lmpc() {
    let mut bare = CascadedPid::new(&Tuning::DEFAULT, FS_HZ, weight_n());
    let mut c = contract(Spiked {
        lmpc: Lmpc::new(),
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
    assert_eq!(c.law().lmpc, Lmpc::new());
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
fn a_nan_gyro_rate_makes_the_lmpc_torque_nan_and_the_contract_falls_back_to_the_pid() {
    for (axis, t) in TABLES.iter().enumerate() {
        for j in 0..4 {
            let mut p = [0.0f32; 4];
            p[j] = f32::NAN;
            let sol = iterate_any::<f32, ITERATIONS>(t, p, start_any(t, [0.0; 3]));
            assert!(sol.u0_nm.is_nan() && sol.residual_nm.is_nan(), "axis {axis} p[{j}]");
            assert_eq!(start_any(t, sol.moves_any), [0.0; 3], "axis {axis}: a non-finite warm start is a cold start");
        }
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
fn the_solver_output_stays_inside_the_envelope_for_any_finite_parameter_and_any_warm_start() {
    let mut r = Rng(4242);
    let wild = [0.0, 1.0, -1.0, 1e3, -1e3, 1e30, -1e30, f32::INFINITY, f32::NEG_INFINITY, f32::MAX, f32::MIN];
    let mut runs = 0;
    for (axis, t) in TABLES.iter().enumerate() {
        let e = t.envelope_nm;
        for n in 0..20_000 {
            let p: [f32; 4] = core::array::from_fn(|j| if r.bit(3) { wild[(r.0 >> 4) as usize % wild.len()] } else { t.box_any[j] * 4.0 * r.unit() });
            let warm: [f32; 3] = match n % 5 {
                0 => CORRUPT[n % 3],
                1 => core::array::from_fn(|_| wild[(r.0 >> 7) as usize % wild.len()] * r.unit()),
                _ => core::array::from_fn(|i| 3.0 * t.bound_any[i] * r.unit()),
            };
            let sol = iterate_any::<f32, ITERATIONS>(t, p, start_any(t, warm));
            assert!(sol.u0_nm.abs() <= e * (1.0 + 1e-6), "axis {axis}: {p:?} {warm:?} -> {}", sol.u0_nm);
            assert!(sol.moves_any.iter().zip(t.bound_any).all(|(w, b)| w.abs() <= b), "axis {axis}: {p:?} {warm:?}");
            assert!(sol.residual_nm.is_finite(), "axis {axis}");
            runs += 1;
        }
    }
    println!("{runs} solves with wild parameters and warm starts, u0 always within E");
}

#[test]
fn the_lmpc_torque_stays_inside_the_envelope_and_its_states_inside_the_box_for_any_sound_input() {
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
    println!("unconverged under wild input {:?} of 20000 steps", c.law().unconverged());
}

#[test]
fn the_residual_counter_stays_zero_in_closed_loop_and_its_tolerance_is_the_accuracy_bound() {
    assert_eq!(UNCONVERGED_OF_ENVELOPE_FRAC, TOL_OF_ENVELOPE_FRAC as f32);
    for axis in 0..3 {
        let mut c = controller();
        let mut body = Body::new(1.0, f64::from(LAG_UP_MARV_TOML_S), f64::from(LAG_DOWN_MARV_TOML_S));
        body.disturbance_nm[axis] = 0.03;
        let sp = attitude(about(axis, 0.5));
        let mut worst = 0.0f32;
        for k in 0..2_400u64 {
            let d = c.update(&body.nav(k), &sp, &NO_LIMIT).unwrap();
            body.advance(d.torque_nm);
            worst = worst.max(c.law().residual_nm()[axis] / TORQUE_ENVELOPE_NM[axis]);
        }
        println!("axis {axis}: 0.5 rad step with a disturbance, worst residual {worst:.2e} E, unconverged {:?}", c.law().unconverged());
        assert_eq!(c.law().unconverged(), [0; 3]);
    }
}
