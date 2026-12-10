#![cfg(feature = "lab")]
#![allow(clippy::suspicious_arithmetic_impl, reason = "the counting type tallies each operation it performs")]

use core::cell::Cell;
use core::cmp::Ordering;
use core::ops::{Add, Mul, Neg, Sub};

use fw_core::calib::GRAVITY_MPS2;
use fw_flight::lab::lmpc::Arith;
use fw_flight::lab::nmpc::{
    BRYSON_MOVE_CHANGE_RAD, BRYSON_MOVE_RAD, BRYSON_POSITION_M, BRYSON_TILT_RAD, BRYSON_VELOCITY_MPS, Design, HORIZON_S, INPUTS, ITERATIONS, MOVES,
    Measurement, NODES, Real, Rti, SLICES, SOLVE_PERIOD_S, STATES, SUBSTEP_S, SUBSTEPS, TERMINAL_RATIO, Warm,
};
use fw_flight::tuning::Tuning;
use marv_card::MASS;

const G: f64 = GRAVITY_MPS2 as f64;
const FLIGHT_S: f64 = 1.25e-3;
const PLANT_SUB: usize = 5;
const PLANT_LAG_S: f64 = 0.25;

#[derive(Clone, Copy, Debug, PartialEq, PartialOrd)]
struct F64(f64);

impl Add for F64 {
    type Output = F64;
    fn add(self, o: F64) -> F64 {
        F64(self.0 + o.0)
    }
}

impl Sub for F64 {
    type Output = F64;
    fn sub(self, o: F64) -> F64 {
        F64(self.0 - o.0)
    }
}

impl Mul for F64 {
    type Output = F64;
    fn mul(self, o: F64) -> F64 {
        F64(self.0 * o.0)
    }
}

impl Neg for F64 {
    type Output = F64;
    fn neg(self) -> F64 {
        F64(-self.0)
    }
}

impl Arith for F64 {
    fn of(value_any: f32) -> F64 {
        F64(f64::from(value_any))
    }

    fn finite(self) -> bool {
        self.0.is_finite()
    }
}

impl Real for F64 {
    fn inverse(self) -> F64 {
        F64(1.0 / self.0)
    }

    fn root(self) -> F64 {
        F64(self.0.sqrt())
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Ops {
    mul: usize,
    add: usize,
    neg: usize,
    cmp: usize,
    finite: usize,
    inverse: usize,
    root: usize,
}

const CYCLES_PER_FLOP: usize = 3;
const CYCLES_PER_DIVIDE: usize = 14;
const SLICE_TARGET_CYCLES: usize = 6_000;
const STEP_BUDGET_CYCLES: usize = 15_000;

impl Ops {
    fn cycles(&self) -> usize {
        CYCLES_PER_FLOP * (self.mul + self.add + self.neg + self.cmp + self.finite) + CYCLES_PER_DIVIDE * (self.inverse + self.root)
    }

    fn max(self, o: Ops) -> Ops {
        Ops {
            mul: self.mul.max(o.mul),
            add: self.add.max(o.add),
            neg: self.neg.max(o.neg),
            cmp: self.cmp.max(o.cmp),
            finite: self.finite.max(o.finite),
            inverse: self.inverse.max(o.inverse),
            root: self.root.max(o.root),
        }
    }
}

thread_local! {
    static OPS: Cell<Ops> = const { Cell::new(Ops { mul: 0, add: 0, neg: 0, cmp: 0, finite: 0, inverse: 0, root: 0 }) };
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

impl Real for Tally {
    fn inverse(self) -> Tally {
        bump(|n| n.inverse += 1);
        Tally(1.0 / self.0)
    }

    fn root(self) -> Tally {
        bump(|n| n.root += 1);
        Tally(libm::sqrtf(self.0))
    }
}

trait Lift: Real {
    fn lift(v: f64) -> Self;
    fn low(self) -> f64;
}

impl Lift for f32 {
    fn lift(v: f64) -> f32 {
        v as f32
    }
    fn low(self) -> f64 {
        f64::from(self)
    }
}

impl Lift for F64 {
    fn lift(v: f64) -> F64 {
        F64(v)
    }
    fn low(self) -> f64 {
        self.0
    }
}

impl Lift for Tally {
    fn lift(v: f64) -> Tally {
        Tally(v as f32)
    }
    fn low(self) -> f64 {
        f64::from(self.0)
    }
}

fn cast_warm<A: Lift, B: Lift>(w: &Warm<A>) -> Warm<B> {
    Warm {
        nodes_any: w.nodes_any.map(|n| n.map(|v| B::lift(v.low()))),
        moves_rad: w.moves_rad.map(|n| n.map(|v| B::lift(v.low()))),
        predicted_any: w.predicted_any.map(|v| B::lift(v.low())),
        disturbance_mps2: w.disturbance_mps2.map(|v| B::lift(v.low())),
        applied_rad: w.applied_rad.map(|v| B::lift(v.low())),
        cold: w.cold,
    }
}

fn cast_measurement<A: Lift, B: Lift>(m: &Measurement<A>) -> Measurement<B> {
    let c = |a: [A; 2]| a.map(|v| B::lift(v.low()));
    Measurement {
        position_m: c(m.position_m),
        velocity_mps: c(m.velocity_mps),
        tilt_rad: c(m.tilt_rad),
        reference_m: c(m.reference_m),
    }
}

fn design() -> Design {
    Design::new(&Tuning::DEFAULT)
}

fn tilt_max() -> f64 {
    f64::from(Tuning::DEFAULT.angle_max_rad)
}

fn cone(t: [f64; 2]) -> [f64; 2] {
    let n = (t[0] * t[0] + t[1] * t[1]).sqrt();
    let m = tilt_max();
    if n > m { [t[0] * m / n, t[1] * m / n] } else { t }
}

#[derive(Clone, Copy, Debug)]
struct Plant {
    p: [f64; 2],
    v: [f64; 2],
    tau: [f64; 2],
    wind_n: [f64; 2],
}

impl Plant {
    fn new() -> Self {
        Plant {
            p: [0.0; 2],
            v: [0.0; 2],
            tau: [0.0; 2],
            wind_n: [0.0; 2],
        }
    }

    fn step(&mut self, target_rad: [f64; 2]) {
        let t = cone(target_rad);
        let h = FLIGHT_S / PLANT_SUB as f64;
        let l = 1.0 - (-h / PLANT_LAG_S).exp();
        let m = f64::from(MASS);
        for _ in 0..PLANT_SUB {
            for (tau, t) in self.tau.iter_mut().zip(t) {
                *tau += l * (t - *tau);
            }
            let n = (self.tau[0] * self.tau[0] + self.tau[1] * self.tau[1]).sqrt();
            let k = if n > 1e-12 { G * n.tan() / n } else { G };
            for i in 0..2 {
                self.v[i] += h * (k * self.tau[i] + self.wind_n[i] / m);
                self.p[i] += h * self.v[i];
            }
        }
    }

    fn measure<T: Lift>(&self, reference_m: [f64; 2]) -> Measurement<T> {
        let c = |a: [f64; 2]| a.map(T::lift);
        Measurement {
            position_m: c(self.p),
            velocity_mps: c(self.v),
            tilt_rad: c(self.tau),
            reference_m: c(reference_m),
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct Scenario {
    name: &'static str,
    reference_m: [f64; 2],
    wind_n: [f64; 2],
    wind_from_s: f64,
    duration_s: f64,
}

#[derive(Clone, Debug, Default)]
struct Trace {
    t_s: Vec<f64>,
    p_m: Vec<[f64; 2]>,
    target_rad: Vec<[f64; 2]>,
}

fn run_nmpc<T: Lift>(sc: &Scenario, mut at_start: impl FnMut(&Rti<T>, &Measurement<T>), mut per_slice: impl FnMut(usize, &dyn Fn())) -> Trace {
    let mut rti: Rti<T> = Rti::new(design());
    let mut plant = Plant::new();
    let mut tr = Trace::default();
    let steps = (sc.duration_s / FLIGHT_S).round() as usize;
    for k in 0..steps {
        let t = k as f64 * FLIGHT_S;
        plant.wind_n = if t >= sc.wind_from_s { sc.wind_n } else { [0.0; 2] };
        let phase = k % SLICES;
        if phase == 0 {
            let m = plant.measure::<T>(sc.reference_m);
            at_start(&rti, &m);
            let cell = core::cell::RefCell::new(&mut rti);
            per_slice(phase, &|| {
                let mut r = cell.borrow_mut();
                r.start(&m);
                r.slice(phase);
            });
        } else {
            let cell = core::cell::RefCell::new(&mut rti);
            per_slice(phase, &|| cell.borrow_mut().slice(phase));
        }
        let target = rti.target_rad().map(|v| v.low());
        plant.step(target);
        tr.t_s.push(t + FLIGHT_S);
        tr.p_m.push(plant.p);
        tr.target_rad.push(target);
    }
    tr
}

fn run_plain<T: Lift>(sc: &Scenario) -> Trace {
    run_nmpc::<T>(sc, |_, _| {}, |_, f| f())
}

fn run_pd(sc: &Scenario) -> Trace {
    let t = Tuning::DEFAULT;
    let kp = f64::from(t.psc_posxy_p_per_s * t.psc_velxy_p_per_s);
    let kd = f64::from(t.psc_velxy_p_per_s);
    let mut plant = Plant::new();
    let mut tr = Trace::default();
    let steps = (sc.duration_s / FLIGHT_S).round() as usize;
    for k in 0..steps {
        let time = k as f64 * FLIGHT_S;
        plant.wind_n = if time >= sc.wind_from_s { sc.wind_n } else { [0.0; 2] };
        let a = [kp * (sc.reference_m[0] - plant.p[0]) - kd * plant.v[0], kp * (sc.reference_m[1] - plant.p[1]) - kd * plant.v[1]];
        let n = (a[0] * a[0] + a[1] * a[1]).sqrt();
        let target = if n > 0.0 {
            let th = (n / G).atan().min(tilt_max());
            [th * a[0] / n, th * a[1] / n]
        } else {
            [0.0; 2]
        };
        plant.step(target);
        tr.t_s.push(time + FLIGHT_S);
        tr.p_m.push(plant.p);
        tr.target_rad.push(target);
    }
    tr
}

fn error_m(p: [f64; 2], r: [f64; 2]) -> f64 {
    ((p[0] - r[0]).powi(2) + (p[1] - r[1]).powi(2)).sqrt()
}

#[derive(Debug)]
struct StepMetrics {
    overshoot_m: f64,
    settle_s: f64,
    iae_metre_seconds: f64,
    peak_tilt_deg: f64,
}

fn step_metrics(tr: &Trace, r: [f64; 2], band_m: f64) -> StepMetrics {
    let len = error_m([0.0; 2], r);
    let dir = [r[0] / len, r[1] / len];
    let mut m = StepMetrics {
        overshoot_m: 0.0,
        settle_s: 0.0,
        iae_metre_seconds: 0.0,
        peak_tilt_deg: 0.0,
    };
    for (i, (&t, &p)) in tr.t_s.iter().zip(&tr.p_m).enumerate() {
        let along = p[0] * dir[0] + p[1] * dir[1];
        m.overshoot_m = m.overshoot_m.max(along - len);
        let e = error_m(p, r);
        if e > band_m {
            m.settle_s = t;
        }
        m.iae_metre_seconds += e * FLIGHT_S;
        let [a, b] = tr.target_rad[i];
        m.peak_tilt_deg = m.peak_tilt_deg.max((a * a + b * b).sqrt().to_degrees());
    }
    m
}

fn mean_error_after(tr: &Trace, r: [f64; 2], from_s: f64) -> f64 {
    let e: Vec<f64> = tr.t_s.iter().zip(&tr.p_m).filter(|(t, _)| **t >= from_s).map(|(_, p)| error_m(*p, r)).collect();
    e.iter().sum::<f64>() / e.len() as f64
}

fn peak_error_after(tr: &Trace, r: [f64; 2], from_s: f64) -> f64 {
    tr.t_s.iter().zip(&tr.p_m).filter(|(t, _)| **t >= from_s).map(|(_, p)| error_m(*p, r)).fold(0.0, f64::max)
}

fn profiles() -> Vec<Scenario> {
    let mut out = Vec::new();
    for &size in &[0.5, 2.0, 5.0] {
        for &deg in &[0.0f64, 45.0, 135.0, 250.0] {
            let a = deg.to_radians();
            out.push(Scenario {
                name: "step",
                reference_m: [size * a.cos(), size * a.sin()],
                wind_n: [0.0; 2],
                wind_from_s: 0.0,
                duration_s: 6.0,
            });
        }
    }
    for &(force, deg) in &[(1.5f64, 90.0f64), (3.0, 200.0), (0.7, 330.0)] {
        let a = deg.to_radians();
        out.push(Scenario {
            name: "wind hold",
            reference_m: [0.0; 2],
            wind_n: [force * a.cos(), force * a.sin()],
            wind_from_s: 0.5,
            duration_s: 8.0,
        });
    }
    out.push(Scenario {
        name: "step in wind",
        reference_m: [2.0, -1.0],
        wind_n: [-1.0, 1.0],
        wind_from_s: 0.0,
        duration_s: 8.0,
    });
    out
}

fn solve_lin(mut a: Vec<Vec<f64>>, mut b: Vec<f64>) -> Vec<f64> {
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

fn exact_qp(h: &[[f64; MOVES]; MOVES], q: &[f64; MOVES], hi: f64) -> [f64; MOVES] {
    let mut best: Option<(f64, [f64; MOVES])> = None;
    let mut code_count = 1usize;
    for _ in 0..MOVES {
        code_count *= 3;
    }
    for code in 0..code_count {
        let mut c = code;
        let mut active = [0u8; MOVES];
        for a in active.iter_mut() {
            *a = (c % 3) as u8;
            c /= 3;
        }
        let mut v = active.map(|a| match a {
            1 => hi,
            2 => -hi,
            _ => 0.0,
        });
        let free: Vec<usize> = (0..MOVES).filter(|&i| active[i] == 0).collect();
        if !free.is_empty() {
            let a = free.iter().map(|&i| free.iter().map(|&j| h[i][j]).collect()).collect();
            let b = free.iter().map(|&i| -q[i] - (0..MOVES).filter(|j| active[*j] != 0).map(|j| h[i][j] * v[j]).sum::<f64>()).collect();
            for (&i, x) in free.iter().zip(solve_lin(a, b)) {
                v[i] = x;
            }
        }
        if v.iter().any(|x| x.abs() > hi * (1.0 + 1e-12)) {
            continue;
        }
        let cost: f64 = (0..MOVES).map(|i| v[i] * (0.5 * (0..MOVES).map(|j| h[i][j] * v[j]).sum::<f64>() + q[i])).sum();
        if best.is_none_or(|(b, _)| cost < b) {
            best = Some((cost, v));
        }
    }
    best.unwrap().1
}

fn eigen(m: &[[f64; MOVES]; MOVES]) -> [f64; MOVES] {
    let mut a = *m;
    for _ in 0..100 {
        for p in 0..MOVES {
            for q in p + 1..MOVES {
                if a[p][q].abs() < 1e-300 {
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
                for k in 0..MOVES {
                    a[p][k] = c * rp[k] - s * rq[k];
                    a[q][k] = s * rp[k] + c * rq[k];
                }
            }
        }
    }
    core::array::from_fn(|i| a[i][i])
}

fn condition(m: &[[f64; MOVES]; MOVES]) -> f64 {
    let e = eigen(m);
    let lo = e.iter().copied().fold(f64::INFINITY, f64::min);
    let hi = e.iter().copied().fold(0.0, f64::max);
    hi / lo
}

fn jacobi_scaled(m: &[[f64; MOVES]; MOVES]) -> [[f64; MOVES]; MOVES] {
    core::array::from_fn(|i| core::array::from_fn(|j| m[i][j] / (m[i][i] * m[j][j]).sqrt()))
}

fn low_matrix<T: Lift>(m: &[[T; MOVES]; MOVES]) -> [[f64; MOVES]; MOVES] {
    m.map(|r| r.map(|v| v.low()))
}

fn deg_between(a: [f64; 2], b: [f64; 2]) -> f64 {
    error_m(a, b).to_degrees()
}

const F32_FIRST_MOVE_MAX_DEG: f64 = 0.5;
const F32_FIRST_MOVE_RMS_DEG: f64 = 0.05;
const FISTA_FIRST_MOVE_MAX_DEG: f64 = 1.0;

#[derive(Debug, Default)]
struct Agreement {
    n: usize,
    worst_deg: f64,
    rms_deg: f64,
    qp_worst_deg: f64,
    qp_rms_deg: f64,
    qp32_worst_deg: f64,
    cond_min: f64,
    cond_max: f64,
    cond_scaled_max: f64,
    residual_worst_deg: f64,
}

fn agreement(d: Design, verbose: bool) -> Agreement {
    let hi = f64::from(d.tilt_max_rad());
    let mut g = Agreement {
        cond_min: f64::INFINITY,
        ..Agreement::default()
    };
    let (mut sum2, mut sum2_qp, mut n_qp) = (0.0f64, 0.0f64, 0usize);
    for (s, sc) in profiles().iter().enumerate() {
        let (mut sw, mut sk) = (0.0f64, 0.0f64);
        let mut seen = 0usize;
        run_nmpc::<F64>(
            sc,
            |rti, m| {
                let mut a: Rti<F64> = Rti::with_warm(d, rti.warm());
                let mut b: Rti<f32> = Rti::with_warm(d, cast_warm(&rti.warm()));
                let ta = a.solve(m).map(|v| v.0);
                let tb = b.solve(&cast_measurement(m)).map(f64::from);
                let diff = deg_between(ta, tb);
                g.worst_deg = g.worst_deg.max(diff);
                sw = sw.max(diff);
                sum2 += diff * diff;
                g.n += 1;
                let h = low_matrix(&a.hessian_any());
                let k = condition(&h);
                g.cond_max = g.cond_max.max(k);
                g.cond_min = g.cond_min.min(k);
                g.cond_scaled_max = g.cond_scaled_max.max(condition(&jacobi_scaled(&h)));
                sk = sk.max(k);
                g.residual_worst_deg = g.residual_worst_deg.max(a.residual_rad().0.to_degrees());
                seen += 1;
                if seen % 3 == 1 {
                    let q = a.linear_any().map(|v| v.0);
                    let ex = exact_qp(&h, &q, hi);
                    let fa = a.warm().moves_rad[0].map(|v| v.0);
                    let fb = b.warm().moves_rad[0].map(f64::from);
                    let e = deg_between(fa, [ex[0], ex[1]]);
                    g.qp_worst_deg = g.qp_worst_deg.max(e);
                    g.qp32_worst_deg = g.qp32_worst_deg.max(deg_between(fb, [ex[0], ex[1]]));
                    sum2_qp += e * e;
                    n_qp += 1;
                }
            },
            |_, f| f(),
        );
        if verbose {
            println!("profile {s} ({}, ref {:.2?} m, wind {:.2?} N): worst f32-f64 first move {sw:.2e} deg, worst cond(H) {sk:.3e}", sc.name, sc.reference_m, sc.wind_n);
        }
    }
    g.rms_deg = (sum2 / g.n as f64).sqrt();
    g.qp_rms_deg = (sum2_qp / n_qp as f64).sqrt();
    g
}

fn report(label: &str, g: &Agreement) {
    println!(
        "{label}: {} solves: f32 vs f64 first-move tilt max {:.3e} deg, rms {:.3e} deg (acceptance max {F32_FIRST_MOVE_MAX_DEG} deg, rms {F32_FIRST_MOVE_RMS_DEG} deg)",
        g.n, g.worst_deg, g.rms_deg
    );
    println!("{label}: cond(H) {:.3e} to {:.3e}; Jacobi-scaled cond worst {:.3e}", g.cond_min, g.cond_max, g.cond_scaled_max);
    println!(
        "{label}: FISTA ({ITERATIONS} iterations) vs exact QP, first move: f64 max {:.3e} deg rms {:.3e} deg, f32 max {:.3e} deg; worst fixed-point residual {:.3e} deg",
        g.qp_worst_deg, g.qp_rms_deg, g.qp32_worst_deg, g.residual_worst_deg
    );
}

#[test]
fn f32_first_move_agrees_with_f64_over_hover_and_step_profiles() {
    let g = agreement(design(), true);
    report("nominal weights", &g);
    assert!(g.n > 2_000);
    assert!(g.worst_deg <= F32_FIRST_MOVE_MAX_DEG && g.rms_deg <= F32_FIRST_MOVE_RMS_DEG);
    assert!(g.qp_worst_deg <= FISTA_FIRST_MOVE_MAX_DEG && g.qp32_worst_deg <= FISTA_FIRST_MOVE_MAX_DEG);
}

const STRESS_WEIGHTS: [(f32, f32); 2] = [(0.1, 2.5), (0.03, 10.0)];

#[test]
fn f32_still_agrees_when_heavier_position_weights_raise_the_condition_number() {
    for (position_m, change_rad) in STRESS_WEIGHTS {
        let g = agreement(Design::weighted(&Tuning::DEFAULT, position_m, change_rad), false);
        report(&format!("stress: position {position_m} m, move change {change_rad} rad"), &g);
        assert!(g.worst_deg <= F32_FIRST_MOVE_MAX_DEG && g.rms_deg <= F32_FIRST_MOVE_RMS_DEG);
    }
}

#[test]
fn f32_and_f64_closed_loops_stay_together() {
    let mut worst = 0.0f64;
    for sc in profiles() {
        let a = run_plain::<F64>(&sc);
        let b = run_plain::<f32>(&sc);
        let d = a.p_m.iter().zip(&b.p_m).map(|(x, y)| error_m(*x, *y)).fold(0.0, f64::max);
        worst = worst.max(d);
    }
    println!("closed loop, f32 vs f64 NMPC: worst position difference {worst:.3e} m over all profiles");
    assert!(worst <= 0.01);
}

fn rollout(x0: [f64; STATES], moves: &[[f64; INPUTS]; NODES], dist: [f64; 2]) -> [[f64; STATES]; NODES] {
    let lag = 1.0 / f64::from(Tuning::DEFAULT.atc_ang_rp_p_per_s);
    let l = 1.0 - (-f64::from(SUBSTEP_S) / lag).exp();
    let h = f64::from(SUBSTEP_S);
    let g = G;
    let mut x = x0;
    let mut out = [[0.0; STATES]; NODES];
    for (k, u) in moves.iter().enumerate() {
        for _ in 0..SUBSTEPS {
            let s = (x[4] * x[4] + x[5] * x[5]).min(0.6);
            let ratio = 1.0 + s * (1.0 / 3.0 + s * (2.0 / 15.0 + s * (17.0 / 315.0 + s * 62.0 / 2835.0)));
            let a = [g * ratio * x[4] + dist[0], g * ratio * x[5] + dist[1]];
            x = [
                x[0] + h * x[2] + 0.5 * h * h * a[0],
                x[1] + h * x[3] + 0.5 * h * h * a[1],
                x[2] + h * a[0],
                x[3] + h * a[1],
                x[4] + l * (u[0] - x[4]),
                x[5] + l * (u[1] - x[5]),
            ];
        }
        out[k] = x;
    }
    out
}

fn nonlinear_cost(x0: [f64; STATES], moves: &[[f64; INPUTS]; NODES], dist: [f64; 2], applied: [f64; 2], reference: [f64; 2]) -> f64 {
    let w = |s: f32| 1.0 / f64::from(s * s);
    let u = [-dist[0] / G, -dist[1] / G];
    let s = u[0] * u[0] + u[1] * u[1];
    let k = 1.0 - s / 3.0 + s * s / 5.0;
    let hold = [k * u[0], k * u[1]];
    let nodes = rollout(x0, moves, dist);
    let mut cost = 0.0;
    for (k, x) in nodes.iter().enumerate() {
        let t = if k + 1 == NODES { f64::from(TERMINAL_RATIO) } else { 1.0 };
        let r = [reference[0], reference[1], 0.0, 0.0, hold[0], hold[1]];
        let wr = [w(BRYSON_POSITION_M), w(BRYSON_POSITION_M), w(BRYSON_VELOCITY_MPS), w(BRYSON_VELOCITY_MPS), w(BRYSON_TILT_RAD), w(BRYSON_TILT_RAD)];
        for i in 0..STATES {
            cost += t * wr[i] * (x[i] - r[i]).powi(2);
        }
    }
    let mut prev = applied;
    for m in moves {
        for i in 0..INPUTS {
            cost += w(BRYSON_MOVE_RAD) * (m[i] - hold[i]).powi(2) + w(BRYSON_MOVE_CHANGE_RAD) * (m[i] - prev[i]).powi(2);
        }
        prev = *m;
    }
    cost
}

#[test]
fn repeated_rti_steps_reach_the_optimum_of_the_nonlinear_blocked_problem() {
    let d = design();
    let hi = f64::from(d.tilt_max_rad());
    let cases: [[[f64; 2]; 4]; 4] = [
        [[0.0, 0.0], [0.0, 0.0], [0.0, 0.0], [2.0, 0.0]],
        [[0.5, -0.3], [1.5, 0.4], [0.2, -0.1], [-1.0, 2.0]],
        [[0.0, 0.0], [0.0, 0.0], [0.05, 0.1], [0.3, 0.2]],
        [[4.0, 1.0], [-2.0, 0.5], [-0.3, 0.3], [0.0, 0.0]],
    ];
    for (c, &[p, v, tau, r]) in cases.iter().enumerate() {
        let m = Measurement {
            position_m: p.map(F64),
            velocity_mps: v.map(F64),
            tilt_rad: tau.map(F64),
            reference_m: r.map(F64),
        };
        let mut rti: Rti<F64> = Rti::new(d);
        let mut gaps = Vec::new();
        let mut applied = [0.0; 2];
        let mut x0 = [0.0; STATES];
        for _ in 0..12 {
            let mut w = rti.warm();
            w.applied_rad = [F64(0.0); 2];
            w.predicted_any[2] = m.velocity_mps[0];
            w.predicted_any[3] = m.velocity_mps[1];
            rti = Rti::with_warm(d, w);
            applied = w.applied_rad.map(|v| v.0);
            rti.start(&m);
            x0 = rti.warm().predicted_any.map(|v| v.0);
            let before = rti.warm();
            let moves = before.moves_rad.map(|u| u.map(|v| v.0));
            let nodes = rollout(x0, &moves, [0.0; 2]);
            let gap = nodes.iter().zip(&before.nodes_any).flat_map(|(a, b)| a.iter().zip(b).map(|(x, y)| (x - y.0).abs())).fold(0.0, f64::max);
            gaps.push(gap);
            for phase in 0..SLICES {
                rti.slice(phase);
            }
        }
        let w = rti.warm();
        let star = w.moves_rad.map(|u| u.map(|v| v.0));
        let j_star = nonlinear_cost(x0, &star, [0.0; 2], applied, r);
        let mut seed = 0x9e37_79b9u32 ^ c as u32;
        let mut unit = || {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            f64::from(seed >> 8) / f64::from(1u32 << 24) * 2.0 - 1.0
        };
        let mut worst_gain = f64::INFINITY;
        for _ in 0..400 {
            let trial = star.map(|u| u.map(|x| (x + 0.02 * unit()).clamp(-hi, hi)));
            worst_gain = worst_gain.min(nonlinear_cost(x0, &trial, [0.0; 2], applied, r) - j_star);
        }
        println!("case {c}: node gaps per RTI step {:?}; cost {j_star:.6}; least increase over 400 feasible perturbations {worst_gain:.3e}; moves {star:.4?}", gaps.iter().map(|g| format!("{g:.1e}")).collect::<Vec<_>>());
        assert!(*gaps.last().unwrap() <= 1e-6, "case {c}: {gaps:?}");
        assert!(worst_gain >= -1e-6 * j_star.max(1.0), "case {c}: {worst_gain}");
    }
}

#[test]
fn ops_per_solve_and_per_slice_fit_the_flight_step() {
    let mut per_phase = [Ops::default(); SLICES];
    let mut total_worst = Ops::default();
    let mut total_worst_cycles = 0usize;
    let mut solves = 0usize;
    let mut bitwise = 0usize;
    for sc in profiles() {
        let mut total = Ops::default();
        let mut phase_ops: Vec<Ops> = Vec::new();
        let tr = run_nmpc::<Tally>(
            &sc,
            |_, _| {},
            |phase, f| {
                OPS.with(|c| c.set(Ops::default()));
                f();
                let o = OPS.with(Cell::get);
                per_phase[phase] = per_phase[phase].max(o);
                if phase == 0 {
                    total = Ops::default();
                    phase_ops.clear();
                }
                phase_ops.push(o);
                total = Ops {
                    mul: total.mul + o.mul,
                    add: total.add + o.add,
                    neg: total.neg + o.neg,
                    cmp: total.cmp + o.cmp,
                    finite: total.finite + o.finite,
                    inverse: total.inverse + o.inverse,
                    root: total.root + o.root,
                };
                if phase == SLICES - 1 {
                    solves += 1;
                    total_worst = total_worst.max(total);
                    total_worst_cycles = total_worst_cycles.max(total.cycles());
                }
            },
        );
        let plain = run_plain::<f32>(&sc);
        bitwise += usize::from(tr.target_rad.iter().zip(&plain.target_rad).all(|(a, b)| a == b));
    }
    let n = profiles().len();
    assert_eq!(bitwise, n, "the counted solve is the f32 solve");
    let worst_slice = per_phase.iter().map(Ops::cycles).max().unwrap();
    let (wi, _) = per_phase.iter().enumerate().max_by_key(|(_, o)| o.cycles()).unwrap();
    for (i, o) in per_phase.iter().enumerate() {
        println!("slice {i:2}: worst {o:?} = {} cycles", o.cycles());
    }
    let flops = total_worst.mul + total_worst.add + total_worst.neg;
    println!(
        "{solves} solves: worst whole RTI solve {total_worst:?}: {flops} flops, {} compares, {} divides/roots, {total_worst_cycles} cycles ({:.0} us at 150 MHz) = {:.1} % of {SLICES} flight steps' {STEP_BUDGET_CYCLES}-cycle budget",
        total_worst.cmp + total_worst.finite,
        total_worst.inverse + total_worst.root,
        total_worst_cycles as f64 / 150.0,
        100.0 * total_worst_cycles as f64 / (SLICES * STEP_BUDGET_CYCLES) as f64
    );
    println!(
        "worst slice {wi}: {worst_slice} cycles ({:.1} us at 150 MHz), target {SLICE_TARGET_CYCLES}; horizon {HORIZON_S} s in {NODES} blocks, solve period {SOLVE_PERIOD_S} s",
        worst_slice as f64 / 150.0
    );
    println!("solver state: Rti<f32> {} bytes", core::mem::size_of::<Rti<f32>>());
    assert!(worst_slice <= SLICE_TARGET_CYCLES);
    assert!(total_worst_cycles <= SLICES * SLICE_TARGET_CYCLES);
}

const STEP_SETTLE_MAX_S: f64 = 3.5;
const STEP_BAND_M: f64 = 0.1;
const STEP_OVERSHOOT_MAX_M: f64 = 0.2;
const WIND_PEAK_MAX_M: f64 = 0.5;
const WIND_FINAL_MAX_M: f64 = 0.05;
const PD_WIND_OFFSET_MIN_M: f64 = 0.5;

#[test]
fn closed_loop_rti_tracks_a_2_m_step_and_holds_against_wind_beside_a_pd_loop() {
    let step = Scenario {
        name: "2 m step N",
        reference_m: [2.0, 0.0],
        wind_n: [0.0; 2],
        wind_from_s: 0.0,
        duration_s: 8.0,
    };
    let diagonal = Scenario {
        name: "2 m step NE",
        reference_m: [2.0 * core::f64::consts::FRAC_1_SQRT_2; 2],
        wind_n: [0.0; 2],
        wind_from_s: 0.0,
        duration_s: 8.0,
    };
    for sc in [step, diagonal] {
        let a = step_metrics(&run_plain::<f32>(&sc), sc.reference_m, STEP_BAND_M);
        let b = step_metrics(&run_pd(&sc), sc.reference_m, STEP_BAND_M);
        println!("{}: RTI-NMPC {a:?}; PD {b:?}", sc.name);
        assert!(a.settle_s <= STEP_SETTLE_MAX_S && a.overshoot_m <= STEP_OVERSHOOT_MAX_M, "{}: {a:?}", sc.name);
        assert!(a.peak_tilt_deg <= tilt_max().to_degrees() + 1e-4);
    }
    let force_n = 1.5;
    let wind = Scenario {
        name: "hold, 1.5 N wind E from 1 s",
        reference_m: [0.0; 2],
        wind_n: [0.0, force_n],
        wind_from_s: 1.0,
        duration_s: 12.0,
    };
    let a = run_plain::<f32>(&wind);
    let b = run_pd(&wind);
    let (pa, pb) = (peak_error_after(&a, wind.reference_m, 0.0), peak_error_after(&b, wind.reference_m, 0.0));
    let (fa, fb) = (mean_error_after(&a, wind.reference_m, 10.0), mean_error_after(&b, wind.reference_m, 10.0));
    println!(
        "{}: wind accel {:.3} m/s2; RTI-NMPC peak {pa:.3} m, mean over 10-12 s {fa:.4} m; PD peak {pb:.3} m, mean over 10-12 s {fb:.4} m",
        wind.name,
        force_n / f64::from(MASS)
    );
    assert!(pa <= WIND_PEAK_MAX_M && fa <= WIND_FINAL_MAX_M);
    assert!(fb >= PD_WIND_OFFSET_MIN_M && fa < fb);
}
