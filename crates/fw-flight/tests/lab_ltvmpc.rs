#![cfg(feature = "lab")]

use core::cell::Cell;
use core::cmp::Ordering;
use core::ops::{Add, Mul, Neg, Sub};
use core::sync::atomic::{AtomicU32, Ordering as MemOrdering};

use fw_core::calib::GRAVITY_MPS2;
use fw_core::xcore::{Seqlock, TripleBuffer};
use fw_flight::gnc::{Controller, NavState, Saturation, Setpoint, Valid};
use fw_flight::hover_ref::Settings;
use fw_flight::lab::ctl::{CtlContract, LawInput, TORQUE_ENVELOPE_NM, Target, TorqueLaw, admissible_torque};
use fw_flight::lab::empc_table::{BLOCKS, TABLES as EMPC_TABLES};
use fw_flight::lab::link::{LabState, LinkStats, PLAN_AGE_MAX_US, PlanGate, RESUME_PLANS, SLICE_CAP_US, SOLVE_PERIOD_US, age_us};
use fw_flight::lab::lmpc::{Arith, Lmpc};
use fw_flight::lab::lmpc_table::{ITERATIONS, TABLES};
use fw_flight::lab::lqi::{ANGLE_TO_RATE_PER_S, BRYSON_INTEGRAL_RAD, INTEGRAL_LIMIT_RAD, Lqi};
use fw_flight::lab::lqr::{
    BRYSON_ANGLE_RAD, BRYSON_RATE_RADS, BRYSON_TORQUE_NM, DESIGN_PERIOD_S, INERTIA_MARV_TOML_CAD_NM_PER_RADS2, LAG_DESIGN_S,
    LAG_DOWN_MARV_TOML_S, LAG_UP_MARV_TOML_S,
};
use fw_flight::lab::ltv::{
    Condenser, HORIZON_STEPS, LtvPlan, MOVES, PARAMS, Real, SCALE_ANY, STEP_GAIN_ANY, UNITS, gyro_jacobian_nm_per_rads,
    gyro_torque_nm,
};
use fw_flight::lab::ltvmpc::{BOUND_ANY, LtvLink, LtvMpc, LtvSolution, ltv_iterate_any, ltv_params_any, ltv_start_any};
use fw_flight::pid::CascadedPid;
use fw_flight::tuning::Tuning;

const H_S: f64 = 1.25e-3;
const SUB: usize = 5;
const FS_HZ: f32 = 800.0;
const PERIOD_US: u64 = 1_250;
const LATENCY_US: u64 = 12_500;
const CAD: [f32; 3] = INERTIA_MARV_TOML_CAD_NM_PER_RADS2;

fn f(v: f32) -> f64 {
    f64::from(v)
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

    fn rates(&mut self, roll_pitch_rads: f32, yaw_rads: f32) -> [f32; 3] {
        [roll_pitch_rads * self.unit(), roll_pitch_rads * self.unit(), yaw_rads * self.unit()]
    }
}

fn store() -> &'static mut LtvPlan {
    Box::leak(Box::new(LtvPlan::NONE))
}

fn plan_at(rates_rads: [f32; 3], seq: u32, t_src_us: u64) -> LtvPlan {
    let mut c = Condenser::<f32>::new();
    c.start_at(rates_rads);
    c.run();
    assert!(c.done() && c.valid());
    c.plan(seq, seq, t_src_us)
}

fn plan_with_jacobian(rates_rads: [f32; 3], jacobian: [[f32; 3]; 3], seq: u32, t_src_us: u64) -> LtvPlan {
    let mut c = Condenser::<f32>::new();
    c.start(rates_rads, jacobian);
    c.run();
    c.plan(seq, seq, t_src_us)
}

type Wide = [[f64; 18]; 18];

fn continuous(g: [[f64; 3]; 3]) -> Wide {
    let mut m = [[0.0; 18]; 18];
    for a in 0..3 {
        let i = 4 * a;
        let j = f(CAD[a]);
        m[i][i + 1] = f(ANGLE_TO_RATE_PER_S[a]);
        m[i][i + 2] = 1.0;
        m[i + 1][i + 2] = 1.0;
        for b in 0..3 {
            m[i + 2][4 * b + 2] = -g[a][b] / j;
        }
        m[i + 2][i + 3] = -1.0 / j;
        m[i + 2][15 + a] = -1.0 / j;
        m[i + 3][i + 3] = -1.0 / f(LAG_DESIGN_S);
        m[i + 3][12 + a] = 1.0 / f(LAG_DESIGN_S);
    }
    m
}

fn expm(m: &Wide, h: f64) -> Wide {
    let mut e = [[0.0; 18]; 18];
    let mut term = [[0.0; 18]; 18];
    for i in 0..18 {
        e[i][i] = 1.0;
        term[i][i] = 1.0;
    }
    for k in 1..40 {
        let mut next = [[0.0; 18]; 18];
        for i in 0..18 {
            for l in 0..18 {
                if term[i][l] != 0.0 {
                    for j in 0..18 {
                        next[i][j] += term[i][l] * m[l][j] * h / k as f64;
                    }
                }
            }
        }
        term = next;
        for i in 0..18 {
            for j in 0..18 {
                e[i][j] += term[i][j];
            }
        }
    }
    e
}

struct Reference {
    disc: Wide,
    hess: [[f64; 9]; 9],
    lin: [[f64; 15]; 9],
}

fn reference(rates_rads: [f32; 3], jacobian_sign: f64) -> Reference {
    let g = gyro_jacobian_nm_per_rads(CAD, rates_rads).map(|r| r.map(|v| jacobian_sign * f(v)));
    let disc = expm(&continuous(g), f(DESIGN_PERIOD_S));
    let q: [[f64; 4]; 3] = core::array::from_fn(|a| {
        [
            1.0 / f(BRYSON_INTEGRAL_RAD[a]).powi(2),
            1.0 / f(BRYSON_ANGLE_RAD[a]).powi(2),
            1.0 / f(BRYSON_RATE_RADS[a]).powi(2),
            0.0,
        ]
    });
    let mut x = [[0.0f64; 24]; 12];
    for i in 0..12 {
        x[i][9 + i] = 1.0;
    }
    let mut hess = [[0.0; 9]; 9];
    let mut lin = [[0.0; 15]; 9];
    for a in 0..3 {
        for j in 0..3 {
            hess[3 * a + j][3 * a + j] = BLOCKS[j] as f64 / f(BRYSON_TORQUE_NM[a]).powi(2);
        }
    }
    let owner = |k: usize| if k < BLOCKS[0] { 0 } else if k < BLOCKS[0] + BLOCKS[1] { 1 } else { 2 };
    for k in 0..HORIZON_STEPS {
        let mut next = [[0.0f64; 24]; 12];
        for i in 0..12 {
            for c in 0..24 {
                next[i][c] = (0..12).map(|l| disc[i][l] * x[l][c]).sum();
            }
            for b in 0..3 {
                next[i][3 * b + owner(k)] += disc[i][12 + b];
                next[i][21 + b] += disc[i][15 + b];
            }
        }
        x = next;
        let mut weight = [[0.0f64; 12]; 12];
        for a in 0..3 {
            for s in 0..4 {
                for t in 0..4 {
                    weight[4 * a + s][4 * a + t] = if k + 1 < HORIZON_STEPS {
                        if s == t { q[a][s] } else { 0.0 }
                    } else {
                        f(EMPC_TABLES[a].terminal_any[s][t])
                    };
                }
            }
        }
        for r in 0..9 {
            for c in 0..24 {
                let v: f64 = (0..12).map(|i| (0..12).map(|l| x[i][r] * weight[i][l] * x[l][c]).sum::<f64>()).sum();
                if c < 9 {
                    hess[r][c] += v;
                } else {
                    lin[r][c - 9] += v;
                }
            }
        }
    }
    Reference { disc, hess, lin }
}

fn exact_u0(r: &Reference, q: [f32; PARAMS]) -> [f64; 3] {
    let e: [f64; 9] = core::array::from_fn(|i| f(TORQUE_ENVELOPE_NM[i / 3]));
    let lin: [f64; 9] = core::array::from_fn(|i| (0..15).map(|j| r.lin[i][j] * f(q[j])).sum());
    let lip = 2.0 * (0..9).map(|i| (0..9).map(|j| r.hess[i][j].abs()).sum::<f64>()).fold(0.0, f64::max);
    let mut v = [0.0f64; 9];
    for _ in 0..20_000 {
        let grad: [f64; 9] = core::array::from_fn(|i| 2.0 * ((0..9).map(|j| r.hess[i][j] * v[j]).sum::<f64>() + lin[i]));
        for i in 0..9 {
            v[i] = (v[i] - grad[i] / lip).clamp(-e[i], e[i]);
        }
    }
    [v[0], v[3], v[6]]
}

fn law_params(rates_rads: [f32; 3], p: [[f32; 4]; 3], plan: &LtvPlan) -> [f32; PARAMS] {
    ltv_params_any(&plan.jacobian_nm_per_rads, rates_rads, p)
}

fn sample_p(r: &mut Rng, k: usize) -> [[f32; 4]; 3] {
    let scale = [1.0, 0.3, 0.1, 0.03][k % 4];
    core::array::from_fn(|a| core::array::from_fn(|j| EMPC_TABLES[a].box_any[j] * scale * r.unit()))
}

const DISCRETE_TOL_OF_COLUMN_FRAC: f64 = 1e-5;
const CONDENSED_TOL_OF_SCALE_FRAC: f64 = 1e-4;

#[test]
fn the_gyroscopic_jacobian_is_the_derivative_of_omega_cross_j_omega() {
    let mut r = Rng(3);
    for _ in 0..200 {
        let w = r.rates(8.0, 5.0);
        let g = gyro_jacobian_nm_per_rads(CAD, w);
        for b in 0..3 {
            let mut up = w.map(f64::from);
            let mut down = up;
            up[b] += 1e-4;
            down[b] -= 1e-4;
            let torque = |v: [f64; 3]| {
                let j = CAD.map(f64::from);
                [(j[2] - j[1]) * v[1] * v[2], (j[0] - j[2]) * v[2] * v[0], (j[1] - j[0]) * v[0] * v[1]]
            };
            let (tu, td) = (torque(up), torque(down));
            for a in 0..3 {
                let fd = (tu[a] - td[a]) / 2e-4;
                assert!((fd - f(g[a][b])).abs() <= 1e-6, "{w:?} G[{a}][{b}] {} vs {fd}", g[a][b]);
            }
        }
        let t = gyro_torque_nm(CAD, w);
        let j = CAD;
        let cross = [
            w[1] * (j[2] * w[2]) - w[2] * (j[1] * w[1]),
            w[2] * (j[0] * w[0]) - w[0] * (j[2] * w[2]),
            w[0] * (j[1] * w[1]) - w[1] * (j[0] * w[0]),
        ];
        for a in 0..3 {
            assert!((t[a] - cross[a]).abs() <= 1e-6, "{w:?}");
        }
    }
}

#[test]
fn the_discretised_coupled_model_and_the_condensed_qp_match_an_f64_reference_at_hover_and_at_large_rates() {
    let mut worst = (0.0f64, 0.0f64, 0.0f64);
    for w in [[0.0, 0.0, 0.0], [3.0, 0.0, 2.0], [-6.0, 4.0, -3.0], [0.0, 8.0, 5.0], [7.0, -7.0, 4.0]] {
        let mut c = Condenser::<f32>::new();
        c.start_at(w);
        c.run();
        assert!(c.valid());
        let r = reference(w, 1.0);
        let d = c.discrete_any();
        for j in 0..18 {
            let scale = (0..12).map(|i| r.disc[i][j].abs()).fold(0.0, f64::max).max(1e-12);
            for i in 0..12 {
                let e = (f(d[i][j]) - r.disc[i][j]).abs() / scale;
                worst.0 = worst.0.max(e);
                assert!(e <= DISCRETE_TOL_OF_COLUMN_FRAC, "{w:?} A[{i}][{j}] {} vs {}", d[i][j], r.disc[i][j]);
            }
        }
        let h = c.hessian_any();
        let hs = r.hess.iter().flatten().fold(0.0f64, |m, v| m.max(v.abs()));
        for i in 0..9 {
            for j in 0..9 {
                let e = (f(h[i][j]) - r.hess[i][j]).abs() / hs;
                worst.1 = worst.1.max(e);
                assert!(e <= CONDENSED_TOL_OF_SCALE_FRAC, "{w:?} H[{i}][{j}] {} vs {}", h[i][j], r.hess[i][j]);
            }
        }
        let plan = c.plan(1, 1, 0);
        let gain: [f64; 9] = core::array::from_fn(|i| f(STEP_GAIN_ANY[i]) * f(SCALE_ANY[i]));
        let sigma = (1.0 - f(plan.iterate_any[0][0])) / (gain[0] * f(SCALE_ANY[0]) * r.hess[0][0]);
        assert!(sigma > 0.5 && sigma <= 1.0 + 1e-6, "{w:?}: step factor {sigma}");
        for i in 0..9 {
            for j in 0..9 {
                let want = f64::from(u8::from(i == j)) - sigma * gain[i] * r.hess[i][j] * f(SCALE_ANY[j]);
                let e = (f(plan.iterate_any[i][j]) - want).abs();
                worst.2 = worst.2.max(e);
                assert!(e <= CONDENSED_TOL_OF_SCALE_FRAC, "{w:?} iterate[{i}][{j}] {} vs {want}", plan.iterate_any[i][j]);
            }
            let scale = (0..15).map(|j| (gain[i] * r.lin[i][j]).abs()).fold(0.0, f64::max);
            for j in 0..15 {
                let want = -sigma * gain[i] * r.lin[i][j];
                let e = (f(plan.drive_any[i][j]) - want).abs() / scale;
                worst.2 = worst.2.max(e);
                assert!(e <= CONDENSED_TOL_OF_SCALE_FRAC, "{w:?} drive[{i}][{j}] {} vs {want}", plan.drive_any[i][j]);
            }
        }
        println!("{w:?} rad/s: step factor {sigma:.6}, certificate {:?}", plan.certify_any);
    }
    println!("worst: discrete {:.2e} of column, H {:.2e} of max |H|, iterate and drive {:.2e}", worst.0, worst.1, worst.2);
}

#[test]
fn at_hover_the_plan_is_lmpcs_iteration_block_for_block_and_the_hessian_is_the_empc_tables() {
    let mut c = Condenser::<f32>::new();
    c.start_at([0.0; 3]);
    c.run();
    let plan = c.plan(1, 1, 0);
    let h = c.hessian_any();
    let mut worst = [0.0f64; 3];
    for a in 0..3 {
        let t = &TABLES[a];
        let et = &EMPC_TABLES[a];
        let hs = et.hessian_any.iter().flatten().fold(0.0f32, |m, v| m.max(v.abs()));
        for i in 0..3 {
            for j in 0..3 {
                worst[0] = worst[0].max(f((h[3 * a + i][3 * a + j] - et.hessian_any[i][j]).abs() / hs));
                worst[1] = worst[1].max(f((plan.iterate_any[3 * a + i][3 * a + j] - t.iterate_any[i][j]).abs()));
            }
            let ds = t.drive_any[i].iter().fold(0.0f32, |m, v| m.max(v.abs()));
            for j in 0..4 {
                worst[2] = worst[2].max(f((plan.drive_any[3 * a + i][4 * a + j] - t.drive_any[i][j]).abs() / ds));
            }
            for b in (0..3).filter(|b| *b != a) {
                for j in 0..3 {
                    assert_eq!(plan.iterate_any[3 * a + i][3 * b + j], 0.0, "axis {a}: coupling at hover");
                }
                for j in 0..4 {
                    assert_eq!(plan.drive_any[3 * a + i][4 * b + j], 0.0, "axis {a}: coupling at hover");
                }
                assert_eq!(plan.drive_any[3 * a + i][12 + b], 0.0);
            }
        }
    }
    println!("hover: |H - EMPC H| {:.2e} of max, |G - LMPC G| {:.2e}, |drive - LMPC drive| {:.2e} of row max", worst[0], worst[1], worst[2]);
    assert!(worst.iter().all(|w| *w <= 1e-4), "{worst:?}");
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

fn weight_n() -> f32 {
    Settings::DEFAULT.ref_n
}

fn ground_n() -> f32 {
    Tuning::DEFAULT.ground_thrust_g * (weight_n() / GRAVITY_MPS2) * GRAVITY_MPS2
}

fn contract<L: TorqueLaw>(law: L) -> CtlContract<L> {
    CtlContract::new(&Tuning::DEFAULT, FS_HZ, weight_n(), law)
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

fn random_target(r: &mut Rng) -> Target {
    if r.bit(3) {
        Target::Rates {
            rates_rads: [r.unit() * 8.0, r.unit() * 8.0, r.unit() * 4.0],
        }
    } else {
        Target::Attitude {
            attitude_quat: r.quat(1.5),
            rates_ff_rads: [r.unit(), r.unit(), r.unit()],
        }
    }
}

fn engage(law: &mut LtvMpc<'_>, rates_rads: [f32; 3], t_us: u64) -> u32 {
    let plan = plan_at(rates_rads, 0, t_us);
    for seq in 1..=RESUME_PLANS {
        law.set_ltv_plan(&LtvPlan { seq, state_seq: seq, ..plan }, 0);
    }
    assert!(law.gate().engaged());
    RESUME_PLANS
}

const HOVER_EQUAL_OF_ENVELOPE_FRAC: f64 = 1e-4;

#[test]
fn engaged_on_hover_plans_the_ltv_torque_equals_lmpcs_within_1e_4_of_e_on_ten_thousand_random_inputs() {
    let t0 = 1_000_000u64;
    let mut ltv = LtvMpc::new(store());
    let mut lmpc = Lmpc::new();
    let mut seq = engage(&mut ltv, [0.0; 3], t0);
    let hover = plan_at([0.0; 3], 0, t0);
    let mut r = Rng(0xa9e3);
    let mut worst = [0.0f64; 3];
    for k in 0..10_000u64 {
        let t_us = t0 + k * PERIOD_US;
        if k % 16 == 0 {
            seq += 1;
            ltv.set_ltv_plan(&LtvPlan { seq, state_seq: seq, t_src_us: t_us, ..hover }, 0);
        }
        let nav = NavState {
            attitude_quat: r.quat(1.5),
            ..level_nav(t_us)
        };
        let input = law_input(&nav, random_target(&mut r));
        let (a_nm, b_nm) = (ltv.torque_nm(&input), lmpc.torque_nm(&input));
        assert!(admissible_torque(&a_nm), "step {k}: {a_nm:?}");
        for i in 0..3 {
            worst[i] = worst[i].max(f((a_nm[i] - b_nm[i]).abs()) / f(TORQUE_ENVELOPE_NM[i]));
        }
    }
    println!("hover-frozen LTV vs LMPC: worst |u| difference per axis {worst:?} E; LTV steps {}, unconverged {}", ltv.ltv_steps(), ltv.unconverged());
    assert_eq!((ltv.ltv_steps(), ltv.lmpc_steps()), (10_000, 0));
    assert!(worst.iter().all(|w| *w <= HOVER_EQUAL_OF_ENVELOPE_FRAC), "{worst:?}");
}

const TOL_OF_ENVELOPE_FRAC: f64 = 0.01;
const CERTIFICATE_SLACK_OF_ENVELOPE_FRAC: f64 = 1e-5;
const CORRUPT: [[f32; MOVES]; 3] = [[f32::NAN; MOVES], [f32::INFINITY; MOVES], [1e30; MOVES]];

#[derive(Default, Debug)]
struct Audit {
    runs: usize,
    failures: usize,
    out_of_envelope: usize,
    certificate_misses: usize,
    worst_frac: f64,
    worst_residual_frac: f64,
}

fn audit<const K: usize>(points: &[[f32; 3]], samples: usize, seed: u32) -> Audit {
    let mut a = Audit::default();
    let mut r = Rng(seed);
    for w in points {
        let plan = plan_at(*w, 1, 0);
        let reference = reference(*w, 1.0);
        let mut prev = [0.0f32; MOVES];
        for k in 0..samples {
            let q = law_params(*w, sample_p(&mut r, k), &plan);
            let want = exact_u0(&reference, q);
            let random: [f32; MOVES] = core::array::from_fn(|i| BOUND_ANY[i] * r.unit());
            for (s, start) in [[0.0; MOVES], prev, random, CORRUPT[k % 3]].into_iter().enumerate() {
                let sol: LtvSolution<f32> = ltv_iterate_any::<f32, K>(&plan, q, ltv_start_any(start));
                let mut bad = false;
                for i in 0..3 {
                    let e = f(TORQUE_ENVELOPE_NM[i]);
                    let err = (f(sol.u0_nm[i]) - want[i]).abs() / e;
                    a.worst_frac = a.worst_frac.max(err);
                    a.worst_residual_frac = a.worst_residual_frac.max(f(sol.residual_nm[i]) / e);
                    let outside = !(f(sol.u0_nm[i]).abs() <= e * (1.0 + 1e-6));
                    a.out_of_envelope += usize::from(outside);
                    a.certificate_misses += usize::from(!(err <= f(sol.residual_nm[i]) / e + CERTIFICATE_SLACK_OF_ENVELOPE_FRAC));
                    bad |= !(err <= TOL_OF_ENVELOPE_FRAC) || outside;
                }
                a.runs += 1;
                a.failures += usize::from(bad);
                if s == 1 {
                    prev = sol.moves_any;
                }
            }
        }
    }
    a
}

fn audit_points() -> Vec<[f32; 3]> {
    let mut points = vec![[0.0, 0.0, 0.0], [3.0, 0.0, 2.0], [-6.0, 4.0, -3.0], [0.0, 8.0, 5.0], [7.0, -7.0, 4.0]];
    let mut r = Rng(0x11);
    points.extend((0..11).map(|_| r.rates(8.0, 5.0)));
    points
}

#[test]
fn at_rates_up_to_8_rad_s_the_fixed_iteration_solve_gives_u0_within_one_percent_of_e_of_the_exact_coupled_qp_from_any_start() {
    let a = audit::<ITERATIONS>(&audit_points(), 120, 0x5eed_0001);
    println!(
        "K {ITERATIONS}: {} runs, failures {}, worst |u0 - u0*| {:.2e} E, worst residual {:.2e} E, certificate misses {}, outside E {}",
        a.runs, a.failures, a.worst_frac, a.worst_residual_frac, a.certificate_misses, a.out_of_envelope
    );
    assert_eq!(a.runs, 16 * 120 * 4);
    assert_eq!((a.failures, a.out_of_envelope, a.certificate_misses), (0, 0, 0));
}

#[test]
fn never_engaged_or_after_a_stale_plan_the_ltv_law_is_lmpc_bit_for_bit() {
    let t0 = 1_000_000u64;
    let mut r = Rng(0x77);
    let mut ltv = LtvMpc::new(store());
    let mut lmpc = Lmpc::new();
    for k in 0..2_000u64 {
        let nav = NavState {
            attitude_quat: r.quat(0.8),
            rates_rads: r.rates(6.0, 3.0),
            ..level_nav(t0 + k * PERIOD_US)
        };
        let input = law_input(&nav, random_target(&mut r));
        assert_eq!(ltv.torque_nm(&input).map(f32::to_bits), lmpc.torque_nm(&input).map(f32::to_bits), "step {k}");
        assert_eq!(ltv.lmpc(), &lmpc, "step {k}");
    }
    assert_eq!((ltv.ltv_steps(), ltv.lmpc_steps()), (0, 2_000));
    let t1 = t0 + 2_000 * PERIOD_US;
    let mut seq = engage(&mut ltv, [2.0, -1.0, 1.5], t1);
    let mut stale_at = None;
    let mut twin = Lmpc::new();
    let mut matched = 0;
    for k in 0..400u64 {
        let t_us = t1 + k * PERIOD_US;
        if k < 160 && k % 16 == 0 {
            seq += 1;
            ltv.set_ltv_plan(&plan_at([2.0, -1.0, 1.5], seq, t_us), 0);
        }
        if k == 300 {
            seq += 1;
            ltv.set_ltv_plan(&plan_at([2.0, -1.0, 1.5], seq, t_us - u64::from(PLAN_AGE_MAX_US) - 1), PLAN_AGE_MAX_US + 1);
        }
        let nav = NavState {
            attitude_quat: r.quat(0.8),
            rates_rads: r.rates(6.0, 3.0),
            ..level_nav(t_us)
        };
        let input = law_input(&nav, random_target(&mut r));
        let before = *ltv.lmpc();
        let a = ltv.torque_nm(&input);
        if ltv.gate().engaged() {
            assert!(stale_at.is_none(), "step {k}: engaged again without three fresh plans");
            continue;
        }
        if stale_at.is_none() {
            stale_at = Some(k);
            twin = before;
        }
        let b = twin.torque_nm(&input);
        assert_eq!(a.map(f32::to_bits), b.map(f32::to_bits), "step {k}: fallback is not LMPC bit for bit");
        assert_eq!(ltv.lmpc(), &twin, "step {k}");
        matched += 1;
    }
    let first = stale_at.unwrap();
    println!("plans stop at step 144, gate falls back at step {first}; {matched} fallback steps bit for bit; gate {:?}", ltv.gate());
    assert_eq!(u64::from(first), 144 + u64::from(PLAN_AGE_MAX_US) / PERIOD_US + 1);
    assert_eq!(matched, 400 - first as usize);
    assert_eq!(ltv.gate().fallbacks(), 1);
    assert_eq!(ltv.gate().refused(), 1);
}

#[test]
fn a_poisoned_plan_is_refused_counted_and_never_stored_and_three_fresh_plans_resume() {
    let t = 5_000_000u64;
    let good = plan_at([3.0, 0.0, 2.0], 0, t);
    let poisons: [fn(&mut LtvPlan); 6] = [
        |p| p.iterate_any[4][5] = f32::NAN,
        |p| p.drive_any[8][14] = f32::INFINITY,
        |p| p.jacobian_nm_per_rads[1][2] = f32::NAN,
        |p| p.certify_any[2] = f32::NAN,
        |p| p.rates_lin_rads[0] = f32::NEG_INFINITY,
        |p| p.drive_any[0][0] = f32::NAN,
    ];
    for (n, poison) in poisons.iter().enumerate() {
        let mut law = LtvMpc::new(store());
        let mut seq = engage(&mut law, [3.0, 0.0, 2.0], t);
        let stored = *law.plan();
        let mut bad = LtvPlan { seq: seq + 1, ..good };
        poison(&mut bad);
        law.set_ltv_plan(&bad, 0);
        seq += 1;
        assert!(!law.gate().engaged(), "poison {n}");
        assert_eq!((law.gate().refused(), law.gate().fallbacks()), (1, 1), "poison {n}");
        assert_eq!(law.plan(), &stored, "poison {n}: a refused plan was stored");
        for k in 1..=RESUME_PLANS {
            assert!(!law.gate().engaged(), "poison {n}: resumed after {} fresh plans", k - 1);
            law.set_ltv_plan(&LtvPlan { seq: seq + k, state_seq: seq + k, ..good }, 0);
        }
        assert!(law.gate().engaged(), "poison {n}");
    }
    let mut c = Condenser::<f32>::new();
    c.start([0.0; 3], [[1e30, -1e30, 1e30], [1e30, 1e30, -1e30], [-1e30, 1e30, 1e30]]);
    c.run();
    let blown = c.plan(9, 9, t);
    assert!(!blown.finite() && !c.valid(), "an overflowing linearisation gives a plan the gate refuses");
    let mut law = LtvMpc::new(store());
    engage(&mut law, [0.0; 3], t);
    law.set_ltv_plan(&blown, 0);
    assert!(!law.gate().engaged());
}

const CROSS_RATES_RADS: [f32; 3] = [3.0, 0.0, 2.0];
const CROSS_RMS_OF_LMPC_RATIO: f64 = 0.5;
const CROSS_PEAK_OF_LMPC_RATIO: f64 = 0.7;
const WARM_S: f64 = 0.25;
const HOVER: Setpoint = Setpoint::Rates {
    rates_rads: [0.0; 3],
    thrust_n: Settings::DEFAULT.ref_n,
};

struct Core0 {
    seq: u32,
    next_us: u64,
    queued: Option<(u64, LtvPlan)>,
    jacobian_sign: f32,
}

impl Core0 {
    fn new(start_us: u64, jacobian_sign: f32) -> Self {
        Core0 {
            seq: 0,
            next_us: start_us,
            queued: None,
            jacobian_sign,
        }
    }

    fn tick(&mut self, nav: &NavState, mut offer: impl FnMut(&LtvPlan, u32)) {
        if let Some((due, plan)) = self.queued
            && nav.t_us >= due
        {
            offer(&plan, age_us(nav.t_us, plan.t_src_us));
            self.queued = None;
        }
        if nav.t_us >= self.next_us {
            self.seq += 1;
            let g = gyro_jacobian_nm_per_rads(CAD, nav.rates_rads).map(|r| r.map(|v| self.jacobian_sign * v));
            self.queued = Some((nav.t_us + LATENCY_US, plan_with_jacobian(nav.rates_rads, g, self.seq, nav.t_us)));
            self.next_us += u64::from(SOLVE_PERIOD_US);
        }
    }
}

struct Body {
    inertia: [f64; 3],
    lag_up_s: f64,
    lag_down_s: f64,
    q: [f64; 4],
    w: [f64; 3],
    up: [f64; 3],
    down: [f64; 3],
    queued: [f32; 3],
}

impl Body {
    fn new(scale: f64, lag_up_s: f64, lag_down_s: f64) -> Self {
        Body {
            inertia: CAD.map(|j| f64::from(j) * scale),
            lag_up_s,
            lag_down_s,
            q: [1.0, 0.0, 0.0, 0.0],
            w: [0.0; 3],
            up: [0.0; 3],
            down: [0.0; 3],
            queued: [0.0; 3],
        }
    }

    fn nav(&self, k: u64) -> NavState {
        NavState {
            t_us: 1_000_000 + k * PERIOD_US,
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
                tau[i] = 0.5 * (self.up[i] + self.down[i]);
            }
            let [jx, jy, jz] = self.inertia;
            let [p, q, r] = self.w;
            let wdot = [(tau[0] - (jz - jy) * q * r) / jx, (tau[1] - (jx - jz) * r * p) / jy, (tau[2] - (jy - jx) * p * q) / jz];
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

struct Flown {
    w: Vec<[f64; 3]>,
    angle: Vec<[f64; 3]>,
    ltv_steps: u32,
    unconverged: u32,
    fallbacks: u32,
}

fn fly_ltv(gate: PlanGate, sp: &Setpoint, warm_s: f64, seconds: f64, scale: f64, lag: (f64, f64), jacobian_sign: f32) -> Flown {
    let mut c = contract(LtvMpc::with_gate(store(), gate));
    let mut body = Body::new(scale, lag.0, lag.1);
    let mut core0 = Core0::new(body.nav(0).t_us, jacobian_sign);
    let mut out = Flown {
        w: Vec::new(),
        angle: Vec::new(),
        ltv_steps: 0,
        unconverged: 0,
        fallbacks: 0,
    };
    for k in 0..(seconds / H_S) as u64 {
        let nav = body.nav(k);
        core0.tick(&nav, |p, age| c.set_ltv_plan(p, age));
        let d = c.update(&nav, if (k as f64) * H_S < warm_s { &HOVER } else { sp }, &NO_LIMIT).unwrap();
        assert!(admissible_torque(&d.torque_nm));
        body.advance(d.torque_nm);
        out.w.push(body.w);
        out.angle.push(core::array::from_fn(|a| body.angle_rad(a)));
    }
    out.ltv_steps = c.law().ltv_steps();
    out.unconverged = c.law().unconverged();
    out.fallbacks = c.fallbacks();
    out
}

fn fly_law<L: TorqueLaw>(law: L, sp: &Setpoint, warm_s: f64, seconds: f64, scale: f64, lag: (f64, f64)) -> Flown {
    let mut c = contract(law);
    let mut body = Body::new(scale, lag.0, lag.1);
    let mut out = Flown {
        w: Vec::new(),
        angle: Vec::new(),
        ltv_steps: 0,
        unconverged: 0,
        fallbacks: 0,
    };
    for k in 0..(seconds / H_S) as u64 {
        let d = c.update(&body.nav(k), if (k as f64) * H_S < warm_s { &HOVER } else { sp }, &NO_LIMIT).unwrap();
        assert!(admissible_torque(&d.torque_nm));
        body.advance(d.torque_nm);
        out.w.push(body.w);
        out.angle.push(core::array::from_fn(|a| body.angle_rad(a)));
    }
    out.fallbacks = c.fallbacks();
    out
}

fn cross(run: &Flown, axis: usize) -> (f64, f64) {
    let peak = run.w.iter().map(|w| w[axis].abs()).fold(0.0, f64::max);
    let rms = (run.w.iter().map(|w| w[axis] * w[axis]).sum::<f64>() / run.w.len() as f64).sqrt();
    (peak, rms)
}

fn rates_sp(rates_rads: [f32; 3]) -> Setpoint {
    Setpoint::Rates {
        rates_rads,
        thrust_n: weight_n(),
    }
}

#[test]
fn at_roll_3_and_yaw_2_rad_s_ltv_holds_the_pitch_rate_rms_within_half_and_its_peak_within_0_7_of_lmpcs_cross_axis_error() {
    let sp = rates_sp(CROSS_RATES_RADS);
    let mut seen = Vec::new();
    for scale in SWEEP_SCALE {
        for lag in SWEEP_LAG_S {
            let lag = (f64::from(lag.0), f64::from(lag.1));
            let l = fly_law(Lmpc::new(), &sp, WARM_S, 3.0, scale, lag);
            let t = fly_ltv(PlanGate::new(PLAN_AGE_MAX_US), &sp, WARM_S, 3.0, scale, lag, 1.0);
            let (lp, lr) = cross(&l, 1);
            let (tp, tr) = cross(&t, 1);
            seen.push(format!(
                "inertia x{scale} lag {lag:?}: pitch-rate peak LTV {tp:.5} vs LMPC {lp:.5} rad/s ({:.3}), RMS {tr:.5} vs {lr:.5} ({:.3}); LTV steps {}, unconverged {}",
                tp / lp,
                tr / lr,
                t.ltv_steps,
                t.unconverged
            ));
            let msg = seen.join("\n");
            assert!(tp <= CROSS_PEAK_OF_LMPC_RATIO * lp && tr <= CROSS_RMS_OF_LMPC_RATIO * lr, "{msg}");
            assert_eq!((t.fallbacks, l.fallbacks, t.unconverged), (0, 0, 0), "{msg}");
            assert!(t.ltv_steps as usize >= t.w.len() - 60, "{msg}");
        }
    }
    println!("{}", seen.join("\n"));
}

const SWEEP_SCALE: [f64; 3] = [0.75, 1.0, 1.25];
const SWEEP_LAG_S: [(f32, f32); 3] = [(LAG_UP_MARV_TOML_S, LAG_DOWN_MARV_TOML_S), (0.03, 0.03), (0.06, 0.06)];
const STEP_RAD: f32 = 0.2;
const RISE_ROLL_PITCH_S: (f64, f64) = (0.13, 0.28);
const OVERSHOOT_ROLL_PITCH_FRAC: f64 = 0.01;
const SETTLE_ROLL_PITCH_S: f64 = 0.65;
const RISE_YAW_S: (f64, f64) = (0.38, 0.62);
const OVERSHOOT_YAW_FRAC: f64 = 0.01;
const SETTLE_YAW_S: f64 = 1.35;
const RISE_OF_LQI_RATIO: (f64, f64) = (0.75, 1.25);
const SETTLE_OF_LQI_RATIO: f64 = 1.25;
const CROSS_STEP_RAD: f64 = 0.01;
const RATES_WANT_RADS: [f64; 3] = [1.0, -0.5, 0.3];
const RATES_OVERSHOOT_FRAC: f64 = 0.4;
const RATES_SETTLE_S: [f64; 3] = [0.5, 0.5, 0.9];
const RATES_RESIDUAL_RADS: f64 = 1e-4;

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

struct Response {
    rise_s: f64,
    overshoot_frac: f64,
    settle_s: f64,
    cross_rad: f64,
}

fn response(run: &Flown, axis: usize) -> Response {
    let y: Vec<f64> = run.angle.iter().map(|a| a[axis]).collect();
    let target = f64::from(STEP_RAD);
    let first = |frac: f64| y.iter().position(|v| *v >= frac * target).map(|i| (i + 1) as f64 * H_S);
    let peak = y.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    Response {
        rise_s: first(0.9).unwrap_or(f64::INFINITY) - first(0.1).unwrap_or(0.0),
        overshoot_frac: (peak - target) / target,
        settle_s: y.iter().rposition(|v| (v - target).abs() > 0.02 * target).map_or(0.0, |i| (i + 2) as f64 * H_S),
        cross_rad: run.angle.iter().flat_map(|a| (0..3).filter(|o| *o != axis).map(move |o| a[o].abs())).fold(0.0, f64::max),
    }
}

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
        && r.cross_rad < CROSS_STEP_RAD
        && RISE_OF_LQI_RATIO.0 <= rise_ratio
        && rise_ratio <= RISE_OF_LQI_RATIO.1
        && r.settle_s <= SETTLE_OF_LQI_RATIO * lqi.settle_s
}

#[test]
fn closed_loop_sweep_over_inertia_and_lag_meets_lmpcs_step_and_rates_bounds() {
    let mut seen = Vec::new();
    for scale in SWEEP_SCALE {
        for (up, down) in SWEEP_LAG_S {
            let lag = (f64::from(up), f64::from(down));
            for axis in 0..3 {
                let sp = attitude(about(axis, STEP_RAD));
                let t = fly_ltv(PlanGate::new(PLAN_AGE_MAX_US), &sp, 0.0, 3.0, scale, lag, 1.0);
                let l = fly_law(Lqi::new(), &sp, 0.0, 3.0, scale, lag);
                let (tr, lr) = (response(&t, axis), response(&l, axis));
                seen.push(format!(
                    "axis {axis} inertia x{scale} lag {up}/{down}: ltv rise {:.3} s overshoot {:.3} % settle {:.3} s cross {:.5} rad | lqi rise {:.3} s settle {:.3} s; LTV steps {}, unconverged {}",
                    tr.rise_s,
                    100.0 * tr.overshoot_frac,
                    tr.settle_s,
                    tr.cross_rad,
                    lr.rise_s,
                    lr.settle_s,
                    t.ltv_steps,
                    t.unconverged
                ));
                let msg = seen.join("\n");
                assert!(meets_step_bounds(axis, &tr, &lr), "{msg}");
                assert_eq!((t.fallbacks, t.unconverged), (0, 0), "{msg}");
                assert!(t.ltv_steps as usize >= t.w.len() - 60, "{msg}");
            }
            let sp = rates_sp(RATES_WANT_RADS.map(|v| v as f32));
            let t = fly_ltv(PlanGate::new(PLAN_AGE_MAX_US), &sp, 0.0, 3.0, scale, lag, 1.0);
            let mut peak = [0.0f64; 3];
            let mut settle = [0.0f64; 3];
            for (k, w) in t.w.iter().enumerate() {
                for i in 0..3 {
                    peak[i] = peak[i].max(w[i] / RATES_WANT_RADS[i]);
                    if (w[i] - RATES_WANT_RADS[i]).abs() > 0.02 * RATES_WANT_RADS[i].abs() {
                        settle[i] = (k + 2) as f64 * H_S;
                    }
                }
            }
            let end = t.w[t.w.len() - 1];
            let err: [f64; 3] = core::array::from_fn(|i| (end[i] - RATES_WANT_RADS[i]).abs());
            seen.push(format!("rates inertia x{scale} lag {up}/{down}: overshoot {:?} settle {settle:?} s residual {err:?} rad/s", peak.map(|p| p - 1.0)));
            let msg = seen.join("\n");
            for i in 0..3 {
                assert!(peak[i] - 1.0 <= RATES_OVERSHOOT_FRAC && settle[i] <= RATES_SETTLE_S[i] && err[i] <= RATES_RESIDUAL_RADS, "{msg}");
            }
            assert_eq!((t.fallbacks, t.unconverged), (0, 0), "{msg}");
        }
    }
    println!("{}", seen.join("\n"));
}

#[test]
fn contract_thrust_and_refusals_are_the_pids_bit_for_bit_with_the_ltv_law_inside_and_its_torque_always_admissible() {
    let mut bare = CascadedPid::new(&Tuning::DEFAULT, FS_HZ, weight_n());
    let mut c = contract(LtvMpc::new(store()));
    let mut r = Rng(0x0bad_cafe);
    let mut t_us = 1_000_000u64;
    let mut seq = 0u32;
    let plans: Vec<LtvPlan> = [[0.0, 0.0, 0.0], [2.0, -2.0, 1.0], [-3.0, 1.0, -1.0]].iter().map(|w| plan_at(*w, 0, 0)).collect();
    let (mut refused, mut differ, mut ground, mut air) = (0, 0, 0, 0);
    for k in 0..6_000usize {
        t_us += if k % 501 == 250 { 60_000 } else { PERIOD_US };
        if k % 1_700 == 1_000 {
            bare.reset();
            c.reset();
        }
        if k % 16 == 0 {
            seq += 1;
            c.set_ltv_plan(&LtvPlan { seq, state_seq: seq, t_src_us: t_us, ..plans[(k / 16) % 3] }, 0);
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
            0 => Setpoint::Rates {
                rates_rads: [r.unit() * 3.0, r.unit() * 3.0, r.unit()],
                thrust_n,
            },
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
            _ => Setpoint::Rates {
                rates_rads: [0.0; 3],
                thrust_n,
            },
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
        assert!(c.law().lmpc().integral_state_rad().iter().zip(INTEGRAL_LIMIT_RAD).all(|(z, l)| z.abs() <= l), "step {k}");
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
    let law = c.law();
    println!("refused {refused} differ {differ} ground {ground} air {air}; LTV steps {}, LMPC steps {}, gate {:?}", law.ltv_steps(), law.lmpc_steps(), law.gate());
    assert_eq!(c.fallbacks(), 0);
    assert!(refused > 50 && differ > 4_000 && ground > 100 && air > 1_000, "refused {refused} differ {differ} ground {ground} air {air}");
    assert!(law.ltv_steps() > 3_000 && law.lmpc_steps() > 100 && law.gate().fallbacks() >= 10, "{:?}", law.gate());
}

#[test]
fn a_nan_gyro_rate_makes_the_ltv_torque_nan_and_the_contract_falls_back_to_the_pid() {
    let mut bare = CascadedPid::new(&Tuning::DEFAULT, FS_HZ, weight_n());
    let mut c = contract(LtvMpc::new(store()));
    let t0 = 1_000_000u64;
    let plan = plan_at([0.0; 3], 0, t0);
    for seq in 1..=RESUME_PLANS {
        c.set_ltv_plan(&LtvPlan { seq, state_seq: seq, ..plan }, 0);
    }
    let sp = attitude(about(0, 0.1));
    for k in 0..50u64 {
        let mut nav = level_nav(t0 + (k + 1) * PERIOD_US);
        if k == 20 {
            nav.rates_rads[1] = f32::NAN;
        }
        let p = bare.update(&nav, &sp, &NO_LIMIT).unwrap();
        let d = c.update(&nav, &sp, &NO_LIMIT).unwrap();
        if k < 20 {
            assert!(!c.fallen_back() && admissible_torque(&d.torque_nm), "step {k}: {d:?}");
            assert!(c.law().gate().engaged());
        } else {
            assert!(c.fallen_back(), "step {k}");
            assert_eq!(d.torque_nm.map(f32::to_bits), p.torque_nm.map(f32::to_bits), "step {k}: not the PID torque");
        }
    }
    assert_eq!(c.fallbacks(), 1);
    assert_eq!(c.law().ltv_steps(), 21);
}

#[test]
fn reset_keeps_the_gate_and_the_plan_and_returns_the_lmpc_states_to_a_cold_start() {
    let mut law = LtvMpc::new(store());
    engage(&mut law, [1.0, 1.0, 1.0], 1_000);
    let nav = level_nav(2_000);
    law.torque_nm(&law_input(&nav, Target::Rates { rates_rads: [1.0, 2.0, 3.0] }));
    assert_ne!(law.lmpc(), &Lmpc::new());
    let plan = *law.plan();
    law.reset();
    assert!(law.gate().engaged());
    assert_eq!(law.plan(), &plan);
    assert_eq!(law.lmpc(), &Lmpc::new());
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Ops {
    mul: usize,
    add: usize,
    neg: usize,
    cmp: usize,
    finite: usize,
    root: usize,
    inverse: usize,
}

thread_local! {
    static OPS: Cell<Ops> = const { Cell::new(Ops { mul: 0, add: 0, neg: 0, cmp: 0, finite: 0, root: 0, inverse: 0 }) };
}

fn bump(g: impl Fn(&mut Ops)) {
    OPS.with(|c| {
        let mut o = c.get();
        g(&mut o);
        c.set(o);
    });
}

fn ops() -> Ops {
    OPS.with(Cell::get)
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

impl Real for Tally {
    fn root(self) -> Tally {
        bump(|n| n.root += 1);
        Tally(self.0.sqrt())
    }

    fn inverse(self) -> Tally {
        bump(|n| n.inverse += 1);
        Tally(1.0 / self.0)
    }

    fn get_any(self) -> f32 {
        self.0
    }
}

const CORE1_FLOPS_MAX: usize = 5_000;
const CORE1_COMPARES_MAX: usize = 500;

#[test]
fn the_core1_step_is_a_fixed_count_of_operations_with_no_divide_and_within_its_budget() {
    let k = ITERATIONS;
    let bound = Ops {
        mul: 237 + 90 * k,
        add: 255 + 108 * k,
        neg: 45 + 9 * k,
        cmp: 75 + 18 * k,
        finite: 9,
        root: 0,
        inverse: 0,
    };
    let mut worst = Ops::default();
    let mut r = Rng(77);
    for n in 0..60 {
        let w = r.rates(8.0, 5.0);
        let plan = plan_at(w, 1, 0);
        for m in 0..50 {
            let p = sample_p(&mut r, m).map(|row| row.map(|v| v * 1.5));
            let warm: [f32; MOVES] = match m % 4 {
                0 => CORRUPT[m % 3],
                1 => [0.0; MOVES],
                _ => core::array::from_fn(|i| 1.2 * BOUND_ANY[i] * r.unit()),
            };
            OPS.with(|c| c.set(Ops::default()));
            let q = ltv_params_any(&plan.jacobian_nm_per_rads, w.map(Tally), p.map(|row| row.map(Tally)));
            let sol = ltv_iterate_any::<Tally, ITERATIONS>(&plan, q, ltv_start_any(warm.map(Tally)));
            let o = ops();
            let plain = ltv_iterate_any::<f32, ITERATIONS>(&plan, law_params(w, p, &plan), ltv_start_any(warm));
            assert_eq!(sol.u0_nm.map(|v| v.0.to_bits()), plain.u0_nm.map(f32::to_bits), "point {n}: the counted solve is the f32 solve");
            assert_eq!(sol.residual_nm.map(|v| v.0.to_bits()), plain.residual_nm.map(f32::to_bits));
            assert_eq!((o.mul, o.add), (bound.mul, bound.add), "point {n}: {o:?}");
            assert!(o.cmp <= bound.cmp && o.neg <= bound.neg && o.finite <= bound.finite && o.root == 0 && o.inverse == 0, "{o:?} vs {bound:?}");
            worst = Ops {
                mul: worst.mul.max(o.mul),
                add: worst.add.max(o.add),
                neg: worst.neg.max(o.neg),
                cmp: worst.cmp.max(o.cmp),
                finite: worst.finite.max(o.finite),
                root: 0,
                inverse: 0,
            };
        }
    }
    assert_eq!((worst.mul, worst.add, worst.cmp, worst.finite), (bound.mul, bound.add, bound.cmp, bound.finite));
    let flops = bound.mul + bound.add + bound.neg;
    println!(
        "K {k}: measured worst {worst:?}, bound {bound:?}: {flops} flops and {} compares per step in the LTV solve, 0 divides; the plan is {} B, copied once per new sequence",
        bound.cmp + bound.finite,
        core::mem::size_of::<LtvPlan>()
    );
    assert!(flops <= CORE1_FLOPS_MAX && bound.cmp + bound.finite <= CORE1_COMPARES_MAX);
}

const CYCLES_PER_FLOP: f64 = 2.5;
const CYCLES_PER_ROOT_OR_DIVIDE: f64 = 14.0;
const CLK_SYS_MHZ: f64 = 150.0;
const UNIT_FLOPS_MAX: usize = 2_600;
const SLICE_US: u32 = 150;

fn modelled_us(o: Ops) -> f64 {
    (CYCLES_PER_FLOP * (o.mul + o.add + o.neg + o.cmp) as f64 + CYCLES_PER_ROOT_OR_DIVIDE * (o.root + o.inverse) as f64) / CLK_SYS_MHZ
}

fn modelled_clock(weight: f64) -> impl FnMut() -> u64 {
    move || (weight * modelled_us(ops())) as u64
}

fn slices(condenser: &mut Condenser<Tally>, slice_us: u32, weight: f64) -> Vec<u32> {
    let mut out = Vec::new();
    OPS.with(|c| c.set(Ops::default()));
    while !condenser.idle() {
        out.push(condenser.slice(slice_us, modelled_clock(weight)));
        assert!(out.len() < 10 * UNITS, "the solve does not end");
    }
    out
}

#[test]
fn the_core0_solve_runs_in_units_of_bounded_work_and_slices_under_the_200_us_cap() {
    let mut worst_unit = 0usize;
    let mut total = Ops::default();
    let mut c = Condenser::<Tally>::new();
    c.start_at([3.0, 0.0, 2.0]);
    OPS.with(|o| o.set(Ops::default()));
    let mut units = 0;
    while !c.idle() {
        let before = ops();
        c.unit();
        let after = ops();
        let flops = (after.mul + after.add + after.neg + after.cmp) - (before.mul + before.add + before.neg + before.cmp);
        worst_unit = worst_unit.max(flops);
        units += 1;
        total = after;
    }
    assert_eq!(units, UNITS);
    let plain = plan_at([3.0, 0.0, 2.0], 1, 0);
    let counted = c.plan(1, 1, 0);
    assert_eq!(format!("{counted:?}"), format!("{plain:?}"), "the counted condenser is the f32 condenser");
    let total_flops = total.mul + total.add + total.neg + total.cmp;
    println!(
        "core 0: {units} units, worst unit {worst_unit} flops ({:.1} us modelled), total {total_flops} flops and {} roots or divides ({:.0} us modelled at {CYCLES_PER_FLOP} cycles per flop, {CLK_SYS_MHZ} MHz)",
        worst_unit as f64 * CYCLES_PER_FLOP / CLK_SYS_MHZ,
        total.root + total.inverse,
        modelled_us(total)
    );
    assert!(worst_unit <= UNIT_FLOPS_MAX, "worst unit {worst_unit} flops");
    let mut c = Condenser::<Tally>::new();
    for w in [[3.0, 0.0, 2.0], [0.0; 3], [-5.0, 5.0, 3.0]] {
        c.start_at(w);
        let s = slices(&mut c, SLICE_US, 1.0);
        let longest = *s.iter().max().unwrap();
        println!("{w:?}: {} slices of at most {longest} us (target {SLICE_US} us, cap {SLICE_CAP_US} us), unit max {} us", s.len(), c.unit_max_us());
        assert!(longest <= SLICE_CAP_US && c.done(), "{s:?}");
        assert_eq!(c.units() as usize, UNITS);
    }
}

#[test]
fn negative_control_a_solve_without_slices_or_with_a_unit_eight_times_heavier_breaks_the_slice_cap() {
    let mut c = Condenser::<Tally>::new();
    c.start_at([3.0, 0.0, 2.0]);
    OPS.with(|o| o.set(Ops::default()));
    c.run();
    let whole_us = modelled_us(ops());
    println!("the whole solve in one go: {whole_us:.0} us");
    assert!(whole_us > f64::from(SLICE_CAP_US));
    let mut c = Condenser::<Tally>::new();
    c.start_at([3.0, 0.0, 2.0]);
    let s = slices(&mut c, SLICE_US, 8.0);
    let over = s.iter().filter(|v| **v > SLICE_CAP_US).count();
    println!("units 8x heavier: {over} of {} slices over the cap, longest {} us", s.len(), s.iter().max().unwrap());
    assert!(over > 0 && s.iter().any(|v| *v > SLICE_CAP_US));
}

#[test]
fn negative_control_a_plan_with_the_jacobian_sign_flipped_fails_the_reference_check() {
    let w = [3.0, 0.0, 2.0];
    let good = reference(w, 1.0);
    let g = gyro_jacobian_nm_per_rads(CAD, w).map(|r| r.map(|v| -v));
    let mut c = Condenser::<f32>::new();
    c.start(w, g);
    c.run();
    let h = c.hessian_any();
    let hs = good.hess.iter().flatten().fold(0.0f64, |m, v| m.max(v.abs()));
    let worst = (0..81).map(|n| (f(h[n / 9][n % 9]) - good.hess[n / 9][n % 9]).abs() / hs).fold(0.0, f64::max);
    let d = c.discrete_any();
    let worst_a = (0..12).flat_map(|i| (0..12).map(move |j| (i, j))).map(|(i, j)| (f(d[i][j]) - good.disc[i][j]).abs()).fold(0.0, f64::max);
    println!("flipped Jacobian: H off by {worst:.2e} of max |H|, A off by {worst_a:.2e}");
    assert!(worst > CONDENSED_TOL_OF_SCALE_FRAC || worst_a > DISCRETE_TOL_OF_COLUMN_FRAC);
    let flipped = reference(w, -1.0);
    let worst_ref = (0..81).map(|n| (f(h[n / 9][n % 9]) - flipped.hess[n / 9][n % 9]).abs() / hs).fold(0.0, f64::max);
    assert!(worst_ref <= CONDENSED_TOL_OF_SCALE_FRAC, "the flipped plan is the flipped reference: {worst_ref:.2e}");
    let sp = rates_sp(CROSS_RATES_RADS);
    let lag = (f64::from(LAG_UP_MARV_TOML_S), f64::from(LAG_DOWN_MARV_TOML_S));
    let right = cross(&fly_ltv(PlanGate::new(PLAN_AGE_MAX_US), &sp, WARM_S, 3.0, 1.0, lag, 1.0), 1);
    let wrong = cross(&fly_ltv(PlanGate::new(PLAN_AGE_MAX_US), &sp, WARM_S, 3.0, 1.0, lag, -1.0), 1);
    println!("pitch-rate peak and RMS: right sign {right:?}, flipped {wrong:?} rad/s");
}

#[test]
fn negative_control_a_gate_that_accepts_stale_plans_keeps_flying_the_last_plan_instead_of_lmpc() {
    let t0 = 1_000_000u64;
    let mut r = Rng(0x78);
    let mut ltv = LtvMpc::with_gate(store(), PlanGate::new(u32::MAX));
    let mut seq = engage(&mut ltv, [3.0, 0.0, 2.0], t0);
    seq += 1;
    ltv.set_ltv_plan(&plan_at([3.0, 0.0, 2.0], seq, t0), 0);
    let mut twin = *ltv.lmpc();
    let mut differ = 0;
    for k in 0..400u64 {
        let nav = NavState {
            attitude_quat: r.quat(0.8),
            rates_rads: r.rates(6.0, 3.0),
            ..level_nav(t0 + 100_000 + k * PERIOD_US)
        };
        let input = law_input(&nav, random_target(&mut r));
        let before = *ltv.lmpc();
        if k == 0 {
            twin = before;
        }
        let a = ltv.torque_nm(&input);
        let b = twin.torque_nm(&input);
        differ += usize::from(a.map(f32::to_bits) != b.map(f32::to_bits));
        twin = *ltv.lmpc();
    }
    println!("stale plans accepted: {differ} of 400 steps differ from LMPC, LTV steps {}", ltv.ltv_steps());
    assert!(ltv.gate().engaged() && differ > 300 && ltv.ltv_steps() == 400);
}

const FLIGHT_RS: &str = include_str!("../../../src/flight.rs");
const LTVMPC_RS: &str = include_str!("../src/lab/ltvmpc.rs");

#[test]
fn ltv_link_reads_a_plan_only_when_its_sequence_changed_and_never_waits_on_core0() {
    let state = Seqlock::new(LabState::NONE);
    let plans = TripleBuffer::new(LtvPlan::NONE);
    let plan_seq = AtomicU32::new(0);
    let stats = LinkStats::new();
    let mut writer = plans.take_writer().unwrap();
    let mut link = LtvLink::new(state.take_writer().unwrap(), plans.take_reader().unwrap(), &plan_seq, &stats);
    let g = PlanGate::new(PLAN_AGE_MAX_US);
    let nav = |t_us| NavState {
        rates_rads: [0.1, -0.2, 0.3],
        ..level_nav(t_us)
    };
    let mut got: Option<(LtvPlan, u32)> = None;
    assert!(!link.take_plan(1_000_000, |p, a| got = Some((*p, a))));
    for step in 1..=8u64 {
        link.end_step(&nav(1_000_000 + step), [1.0, 0.0, 0.0, 0.0], [0.25, 0.5, 0.75], &g);
    }
    let s = state.read();
    assert_eq!((s.seq, s.t_us, s.rates_rads, s.law_any), (8, 1_000_008, [0.1, -0.2, 0.3], [0.25, 0.5, 0.75]));
    let p = plan_at(s.rates_rads, 1, s.t_us);
    writer.write(p);
    assert!(!link.take_plan(1_003_008, |p, a| got = Some((*p, a))), "a plan written without its sequence published is not read");
    plan_seq.store(1, MemOrdering::Release);
    assert!(link.take_plan(1_003_008, |p, a| got = Some((*p, a))));
    assert_eq!(got.take(), Some((p, 3_000)));
    assert!(!link.take_plan(1_004_008, |p, a| got = Some((*p, a))));
    assert_eq!(got, None);
    assert_eq!((stats.age_samples(), stats.age_max_us()), (2, 4_000));
    for token in ["try_read", "read_once", "Seqlock<", "Seqlock::", "&Seqlock", ".lock(", "loop {", "while "] {
        assert!(!LTVMPC_RS.contains(token), "crates/fw-flight/src/lab/ltvmpc.rs names {token}");
    }
    assert_eq!(LTVMPC_RS.matches(".read(").count(), LTVMPC_RS.matches("self.plan.read(").count());
    let start = FLIGHT_RS.find("impl Controller for LabController").unwrap();
    let block = &FLIGHT_RS[start..start + FLIGHT_RS[start..].find("\n}\n").unwrap()];
    assert!(block.contains("set_ltv_plan(") && block.contains("take_plan(") && !block.contains("read("), "{block}");
}
