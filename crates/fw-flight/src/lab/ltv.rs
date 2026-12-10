#![allow(clippy::indexing_slicing, clippy::needless_range_loop, reason = "fixed-size condensing arrays indexed by constants and bounded loops")]

use super::empc_table::{BLOCKS, TABLES as EMPC_TABLES};
use super::link::{SLICE_CAP_US, Stamped};
use super::lmpc::Arith;
use super::lmpc_table::TABLES as LMPC_TABLES;
use super::lqi::{ANGLE_TO_RATE_PER_S, BRYSON_INTEGRAL_RAD};
use super::lqr::{BRYSON_ANGLE_RAD, BRYSON_RATE_RADS, BRYSON_TORQUE_NM, DESIGN_PERIOD_S, INERTIA_MARV_TOML_CAD_NM_PER_RADS2, LAG_DESIGN_S};

pub const AXES: usize = 3;
pub const STATES: usize = 12;
pub const MOVES: usize = 9;
pub const PARAMS: usize = 15;
pub const COLUMNS: usize = MOVES + PARAMS;
pub const WIDE: usize = STATES + 6;
pub const HORIZON_STEPS: usize = BLOCKS[0] + BLOCKS[1] + BLOCKS[2];
pub const TAYLOR_TERMS: usize = 12;
pub const POWER_ITERATIONS: usize = 32;
pub const ITERATIONS_PER_UNIT: usize = 4;
pub const UNITS: usize =
    TAYLOR_TERMS + 2 * AXES * HORIZON_STEPS + 1 + POWER_ITERATIONS / ITERATIONS_PER_UNIT + 1 + POWER_ITERATIONS / ITERATIONS_PER_UNIT + 1;

pub const SCALE_ANY: [f32; MOVES] = per_move([LMPC_TABLES[0].scale_any, LMPC_TABLES[1].scale_any, LMPC_TABLES[2].scale_any]);

pub const STEP_GAIN_ANY: [f32; MOVES] = per_axis_move([
    2.0 / LMPC_TABLES[0].lipschitz_any,
    2.0 / LMPC_TABLES[1].lipschitz_any,
    2.0 / LMPC_TABLES[2].lipschitz_any,
]);

pub const WEIGHT_STATE_ANY: [[f32; 4]; AXES] = [weight_state(0), weight_state(1), weight_state(2)];

pub const WEIGHT_TORQUE_ANY: [f32; AXES] = [
    1.0 / (BRYSON_TORQUE_NM[0] * BRYSON_TORQUE_NM[0]),
    1.0 / (BRYSON_TORQUE_NM[1] * BRYSON_TORQUE_NM[1]),
    1.0 / (BRYSON_TORQUE_NM[2] * BRYSON_TORQUE_NM[2]),
];

const fn weight_state(axis: usize) -> [f32; 4] {
    [
        1.0 / (BRYSON_INTEGRAL_RAD[axis] * BRYSON_INTEGRAL_RAD[axis]),
        1.0 / (BRYSON_ANGLE_RAD[axis] * BRYSON_ANGLE_RAD[axis]),
        1.0 / (BRYSON_RATE_RADS[axis] * BRYSON_RATE_RADS[axis]),
        0.0,
    ]
}

const fn per_move(rows: [[f32; 3]; AXES]) -> [f32; MOVES] {
    let [[a0, a1, a2], [b0, b1, b2], [c0, c1, c2]] = rows;
    [a0, a1, a2, b0, b1, b2, c0, c1, c2]
}

const fn per_axis_move(values: [f32; AXES]) -> [f32; MOVES] {
    let [a, b, c] = values;
    [a, a, a, b, b, b, c, c, c]
}

pub trait Real: Arith {
    fn root(self) -> Self;
    fn inverse(self) -> Self;
    fn get_any(self) -> f32;
}

impl Real for f32 {
    fn root(self) -> f32 {
        libm::sqrtf(self)
    }

    fn inverse(self) -> f32 {
        1.0 / self
    }

    fn get_any(self) -> f32 {
        self
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LtvPlan {
    pub seq: u32,
    pub state_seq: u32,
    pub t_src_us: u64,
    pub rates_lin_rads: [f32; 3],
    pub jacobian_nm_per_rads: [[f32; 3]; 3],
    pub iterate_any: [[f32; MOVES]; MOVES],
    pub drive_any: [[f32; PARAMS]; MOVES],
    pub certify_any: [f32; AXES],
}

impl LtvPlan {
    pub const NONE: LtvPlan = LtvPlan {
        seq: 0,
        state_seq: 0,
        t_src_us: 0,
        rates_lin_rads: [0.0; 3],
        jacobian_nm_per_rads: [[0.0; 3]; 3],
        iterate_any: [[0.0; MOVES]; MOVES],
        drive_any: [[0.0; PARAMS]; MOVES],
        certify_any: [0.0; AXES],
    };

    pub fn finite(&self) -> bool {
        self.rates_lin_rads.iter().all(|v| v.is_finite())
            && self.jacobian_nm_per_rads.iter().flatten().all(|v| v.is_finite())
            && self.iterate_any.iter().flatten().all(|v| v.is_finite())
            && self.drive_any.iter().flatten().all(|v| v.is_finite())
            && self.certify_any.iter().all(|v| v.is_finite())
    }
}

impl Stamped for LtvPlan {
    fn seq(&self) -> u32 {
        self.seq
    }

    fn t_src_us(&self) -> u64 {
        self.t_src_us
    }

    fn finite(&self) -> bool {
        LtvPlan::finite(self)
    }
}

pub fn gyro_torque_nm(inertia_nm_per_rads2: [f32; 3], rates_rads: [f32; 3]) -> [f32; 3] {
    let [jx, jy, jz] = inertia_nm_per_rads2;
    let [p, q, r] = rates_rads;
    [(jz - jy) * q * r, (jx - jz) * r * p, (jy - jx) * p * q]
}

pub fn gyro_jacobian_nm_per_rads(inertia_nm_per_rads2: [f32; 3], rates_rads: [f32; 3]) -> [[f32; 3]; 3] {
    let [jx, jy, jz] = inertia_nm_per_rads2;
    let [p, q, r] = rates_rads;
    [
        [0.0, (jz - jy) * r, (jz - jy) * q],
        [(jx - jz) * r, 0.0, (jx - jz) * p],
        [(jy - jx) * q, (jy - jx) * p, 0.0],
    ]
}

fn owner(step: usize) -> usize {
    if step < BLOCKS[0] {
        0
    } else if step < BLOCKS[0] + BLOCKS[1] {
        1
    } else {
        2
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Stage {
    Idle,
    Taylor(usize),
    Dynamics(usize, usize),
    Cost(usize, usize),
    Scale,
    Power(usize),
    Cholesky,
    Inverse(usize),
    Finish,
    Done,
}

#[derive(Clone, Copy, Debug)]
pub struct Condenser<T> {
    stage: Stage,
    rates_lin_rads: [f32; 3],
    jacobian_nm_per_rads: [[f32; 3]; 3],
    coupling: [[T; 3]; 3],
    term: [[T; WIDE]; STATES],
    disc: [[T; WIDE]; STATES],
    x: [[T; COLUMNS]; STATES],
    x_next: [[T; COLUMNS]; STATES],
    hess: [[T; MOVES]; MOVES],
    lin: [[T; PARAMS]; MOVES],
    m: [[T; MOVES]; MOVES],
    chol: [[T; MOVES]; MOVES],
    v: [T; MOVES],
    lam_up: T,
    lam_low: T,
    valid: bool,
    certify: [T; AXES],
    unit_max_us: u32,
    units: u32,
}

impl<T: Real> Default for Condenser<T> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T: Real> Condenser<T> {
    pub fn new() -> Self {
        let zero = T::of(0.0);
        Condenser {
            stage: Stage::Idle,
            rates_lin_rads: [0.0; 3],
            jacobian_nm_per_rads: [[0.0; 3]; 3],
            coupling: [[zero; 3]; 3],
            term: [[zero; WIDE]; STATES],
            disc: [[zero; WIDE]; STATES],
            x: [[zero; COLUMNS]; STATES],
            x_next: [[zero; COLUMNS]; STATES],
            hess: [[zero; MOVES]; MOVES],
            lin: [[zero; PARAMS]; MOVES],
            m: [[zero; MOVES]; MOVES],
            chol: [[zero; MOVES]; MOVES],
            v: [zero; MOVES],
            lam_up: zero,
            lam_low: zero,
            valid: false,
            certify: [zero; AXES],
            unit_max_us: 0,
            units: 0,
        }
    }

    pub fn start_at(&mut self, rates_lin_rads: [f32; 3]) {
        self.start(rates_lin_rads, gyro_jacobian_nm_per_rads(INERTIA_MARV_TOML_CAD_NM_PER_RADS2, rates_lin_rads));
    }

    pub fn start(&mut self, rates_lin_rads: [f32; 3], jacobian_nm_per_rads: [[f32; 3]; 3]) {
        self.rates_lin_rads = rates_lin_rads;
        self.jacobian_nm_per_rads = jacobian_nm_per_rads;
        self.stage = Stage::Taylor(1);
        self.units = 0;
    }

    pub fn done(&self) -> bool {
        self.stage == Stage::Done
    }

    pub fn idle(&self) -> bool {
        self.stage == Stage::Idle || self.stage == Stage::Done
    }

    pub fn units(&self) -> u32 {
        self.units
    }

    pub fn unit_max_us(&self) -> u32 {
        self.unit_max_us
    }

    pub fn valid(&self) -> bool {
        self.valid
    }

    pub fn run(&mut self) {
        while !self.idle() {
            self.unit();
        }
    }

    pub fn slice<F: FnMut() -> u64>(&mut self, slice_us: u32, mut now_us: F) -> u32 {
        let target_us = slice_us.clamp(1, SLICE_CAP_US);
        let began = now_us();
        let mut spent_us = 0;
        while !self.idle() {
            let t0 = now_us();
            self.unit();
            let t1 = now_us();
            self.unit_max_us = self.unit_max_us.max(u32::try_from(t1.saturating_sub(t0)).unwrap_or(u32::MAX));
            spent_us = u32::try_from(t1.saturating_sub(began)).unwrap_or(u32::MAX);
            if spent_us.saturating_add(self.unit_max_us) > target_us {
                break;
            }
        }
        spent_us
    }

    pub fn plan(&self, seq: u32, state_seq: u32, t_src_us: u64) -> LtvPlan {
        LtvPlan {
            seq,
            state_seq,
            t_src_us,
            rates_lin_rads: self.rates_lin_rads,
            jacobian_nm_per_rads: self.jacobian_nm_per_rads,
            iterate_any: self.m.map(|row| row.map(T::get_any)),
            drive_any: self.lin.map(|row| row.map(T::get_any)),
            certify_any: self.certify.map(T::get_any),
        }
    }

    pub fn hessian_any(&self) -> [[f32; MOVES]; MOVES] {
        core::array::from_fn(|i| core::array::from_fn(|j| self.hess[i.min(j)][i.max(j)].get_any()))
    }

    pub fn discrete_any(&self) -> [[f32; WIDE]; STATES] {
        self.disc.map(|row| row.map(T::get_any))
    }

    pub fn unit(&mut self) {
        let next = match self.stage {
            Stage::Idle | Stage::Done => return,
            Stage::Taylor(1) => {
                self.init();
                Stage::Taylor(2)
            }
            Stage::Taylor(k) => {
                self.taylor(k);
                if k < TAYLOR_TERMS { Stage::Taylor(k + 1) } else { Stage::Dynamics(0, 0) }
            }
            Stage::Dynamics(k, a) => {
                self.dynamics(k, a);
                if a + 1 < AXES {
                    Stage::Dynamics(k, a + 1)
                } else {
                    core::mem::swap(&mut self.x, &mut self.x_next);
                    Stage::Cost(k, 0)
                }
            }
            Stage::Cost(k, a) => {
                if k + 1 < HORIZON_STEPS {
                    self.cost(a);
                } else {
                    self.terminal(a);
                }
                if a + 1 < AXES {
                    Stage::Cost(k, a + 1)
                } else if k + 1 < HORIZON_STEPS {
                    Stage::Dynamics(k + 1, 0)
                } else {
                    Stage::Scale
                }
            }
            Stage::Scale => {
                self.scale();
                Stage::Power(0)
            }
            Stage::Power(n) => {
                self.power(n + 1 == POWER_ITERATIONS / ITERATIONS_PER_UNIT);
                if n + 1 < POWER_ITERATIONS / ITERATIONS_PER_UNIT { Stage::Power(n + 1) } else { Stage::Cholesky }
            }
            Stage::Cholesky => {
                self.cholesky();
                Stage::Inverse(0)
            }
            Stage::Inverse(n) => {
                self.inverse_power(n + 1 == POWER_ITERATIONS / ITERATIONS_PER_UNIT);
                if n + 1 < POWER_ITERATIONS / ITERATIONS_PER_UNIT { Stage::Inverse(n + 1) } else { Stage::Finish }
            }
            Stage::Finish => {
                self.finish();
                Stage::Done
            }
        };
        self.stage = next;
        self.units = self.units.wrapping_add(1);
    }

    fn init(&mut self) {
        let zero = T::of(0.0);
        let one = T::of(1.0);
        let h = DESIGN_PERIOD_S;
        let g = self.jacobian_nm_per_rads;
        for a in 0..AXES {
            for b in 0..AXES {
                self.coupling[a][b] = -(T::of(h / INERTIA_MARV_TOML_CAD_NM_PER_RADS2[a]) * T::of(g[a][b]));
            }
        }
        self.term = [[zero; WIDE]; STATES];
        for a in 0..AXES {
            let i = 4 * a;
            self.term[i][i + 1] = T::of(ANGLE_TO_RATE_PER_S[a] * h);
            self.term[i][i + 2] = T::of(h);
            self.term[i + 1][i + 2] = T::of(h);
            for b in 0..AXES {
                self.term[i + 2][4 * b + 2] = self.coupling[a][b];
            }
            self.term[i + 2][i + 3] = T::of(-h / INERTIA_MARV_TOML_CAD_NM_PER_RADS2[a]);
            self.term[i + 2][15 + a] = T::of(-h / INERTIA_MARV_TOML_CAD_NM_PER_RADS2[a]);
            self.term[i + 3][i + 3] = T::of(-h / LAG_DESIGN_S);
            self.term[i + 3][12 + a] = T::of(h / LAG_DESIGN_S);
        }
        for (i, (d, t)) in self.disc.iter_mut().zip(&self.term).enumerate() {
            for (j, (dv, tv)) in d.iter_mut().zip(t).enumerate() {
                *dv = if i == j { one + *tv } else { *tv };
            }
        }
        self.x = [[zero; COLUMNS]; STATES];
        for (i, row) in self.x.iter_mut().enumerate() {
            row[MOVES + i] = one;
        }
        self.hess = [[zero; MOVES]; MOVES];
        self.lin = [[zero; PARAMS]; MOVES];
        for a in 0..AXES {
            for (j, n) in BLOCKS.iter().enumerate() {
                self.hess[3 * a + j][3 * a + j] = T::of(WEIGHT_TORQUE_ANY[a] * *n as f32);
            }
        }
        self.valid = true;
    }

    fn taylor(&mut self, k: usize) {
        let h = DESIGN_PERIOD_S;
        let over_k = T::of(1.0 / k as f32);
        let zero = T::of(0.0);
        for (t, d) in self.term.iter_mut().zip(self.disc.iter_mut()) {
            let mut n = [zero; WIDE];
            for a in 0..AXES {
                let i = 4 * a;
                let inv_j = -h / INERTIA_MARV_TOML_CAD_NM_PER_RADS2[a];
                n[i + 1] = t[i] * T::of(ANGLE_TO_RATE_PER_S[a] * h);
                let mut rate = (t[i] + t[i + 1]) * T::of(h);
                for b in 0..AXES {
                    rate = rate + t[4 * b + 2] * self.coupling[b][a];
                }
                n[i + 2] = rate;
                n[i + 3] = t[i + 2] * T::of(inv_j) + t[i + 3] * T::of(-h / LAG_DESIGN_S);
                n[12 + a] = t[i + 3] * T::of(h / LAG_DESIGN_S);
                n[15 + a] = t[i + 2] * T::of(inv_j);
            }
            for ((tv, dv), nv) in t.iter_mut().zip(d.iter_mut()).zip(n) {
                *tv = nv * over_k;
                *dv = *dv + *tv;
            }
        }
    }

    fn dynamics(&mut self, k: usize, a: usize) {
        let col = owner(k);
        let d = &self.disc;
        let x = &self.x;
        for s in 0..4 {
            let i = 4 * a + s;
            let row = &d[i];
            let out = &mut self.x_next[i];
            for (c, o) in out.iter_mut().enumerate() {
                let own = if s == 3 {
                    row[i] * x[i][c]
                } else {
                    let mut acc = row[2] * x[2][c] + row[3] * x[3][c];
                    for b in 1..AXES {
                        acc = acc + row[4 * b + 2] * x[4 * b + 2][c] + row[4 * b + 3] * x[4 * b + 3][c];
                    }
                    match s {
                        0 => row[i] * x[i][c] + row[i + 1] * x[i + 1][c] + acc,
                        1 => row[i] * x[i][c] + acc,
                        _ => acc,
                    }
                };
                *o = own;
            }
            for b in 0..AXES {
                out[3 * b + col] = out[3 * b + col] + row[12 + b];
                out[COLUMNS - AXES + b] = out[COLUMNS - AXES + b] + row[15 + b];
            }
        }
    }

    fn cost(&mut self, a: usize) {
        for s in 0..3 {
            let row = &self.x[4 * a + s];
            let w = T::of(WEIGHT_STATE_ANY[a][s]);
            for r in 0..MOVES {
                let qx = w * row[r];
                for c in r..MOVES {
                    self.hess[r][c] = self.hess[r][c] + qx * row[c];
                }
                for (l, xv) in self.lin[r].iter_mut().zip(&row[MOVES..]) {
                    *l = *l + qx * *xv;
                }
            }
        }
    }

    fn terminal(&mut self, a: usize) {
        let p = EMPC_TABLES[a].terminal_any;
        let mut y = [[T::of(0.0); COLUMNS]; 4];
        for (s, ys) in y.iter_mut().enumerate() {
            for (c, yv) in ys.iter_mut().enumerate() {
                let mut acc = T::of(p[s][0]) * self.x[4 * a][c];
                for t in 1..4 {
                    acc = acc + T::of(p[s][t]) * self.x[4 * a + t][c];
                }
                *yv = acc;
            }
        }
        for (s, ys) in y.iter().enumerate() {
            let row = &self.x[4 * a + s];
            for r in 0..MOVES {
                let xr = row[r];
                for c in r..MOVES {
                    self.hess[r][c] = self.hess[r][c] + xr * ys[c];
                }
                for (l, yv) in self.lin[r].iter_mut().zip(&ys[MOVES..]) {
                    *l = *l + xr * *yv;
                }
            }
        }
    }

    fn scale(&mut self) {
        let s: [T; MOVES] = core::array::from_fn(|i| T::of(SCALE_ANY[i]) * T::of(STEP_GAIN_ANY[i]).root());
        for i in 0..MOVES {
            for j in 0..MOVES {
                self.m[i][j] = s[i] * self.hess[i.min(j)][i.max(j)] * s[j];
            }
        }
        self.v = [T::of(1.0 / 3.0); MOVES];
    }

    fn mul_m(&self, v: &[T; MOVES]) -> [T; MOVES] {
        self.m.map(|row| {
            let mut acc = row[0] * v[0];
            for (r, x) in row.iter().zip(v).skip(1) {
                acc = acc + *r * *x;
            }
            acc
        })
    }

    fn power(&mut self, last: bool) {
        for _ in 0..ITERATIONS_PER_UNIT {
            let y = self.mul_m(&self.v);
            self.v = normalised(y);
        }
        if last {
            let y = self.mul_m(&self.v);
            let rho = dot(&self.v, &y);
            let r: [T; MOVES] = core::array::from_fn(|i| y[i] - rho * self.v[i]);
            self.lam_up = rho + dot(&r, &r).root();
            if !self.lam_up.finite() {
                self.valid = false;
            }
        }
    }

    fn cholesky(&mut self) {
        let zero = T::of(0.0);
        self.chol = [[zero; MOVES]; MOVES];
        for j in 0..MOVES {
            let mut d = self.m[j][j];
            for k in 0..j {
                d = d - self.chol[j][k] * self.chol[j][k];
            }
            let positive = d > zero && d.finite();
            if !positive {
                self.valid = false;
                d = T::of(1.0);
            }
            let root = d.root();
            self.chol[j][j] = root;
            let inv = root.inverse();
            for i in j + 1..MOVES {
                let mut acc = self.m[i][j];
                for k in 0..j {
                    acc = acc - self.chol[i][k] * self.chol[j][k];
                }
                self.chol[i][j] = acc * inv;
            }
        }
        self.v = [T::of(1.0 / 3.0); MOVES];
    }

    fn solve_m(&self, v: &[T; MOVES]) -> [T; MOVES] {
        let l = &self.chol;
        let mut z = *v;
        for i in 0..MOVES {
            let mut acc = z[i];
            for k in 0..i {
                acc = acc - l[i][k] * z[k];
            }
            z[i] = acc * l[i][i].inverse();
        }
        for i in (0..MOVES).rev() {
            let mut acc = z[i];
            for k in i + 1..MOVES {
                acc = acc - l[k][i] * z[k];
            }
            z[i] = acc * l[i][i].inverse();
        }
        z
    }

    fn inverse_power(&mut self, last: bool) {
        for _ in 0..ITERATIONS_PER_UNIT {
            let y = self.solve_m(&self.v);
            self.v = normalised(y);
        }
        if last {
            let y = self.solve_m(&self.v);
            let nu = dot(&self.v, &y);
            let r: [T; MOVES] = core::array::from_fn(|i| y[i] - nu * self.v[i]);
            self.lam_low = (nu + dot(&r, &r).root()).inverse();
            let positive = self.lam_low > T::of(0.0) && self.lam_low.finite();
            if !positive {
                self.valid = false;
            }
        }
    }

    fn finish(&mut self) {
        let one = T::of(1.0);
        let sigma = if self.lam_up > one { self.lam_up.inverse() } else { one };
        for i in 0..MOVES {
            let g = T::of(STEP_GAIN_ANY[i]) * sigma * T::of(SCALE_ANY[i]);
            for j in 0..MOVES {
                let step = g * self.hess[i.min(j)][i.max(j)] * T::of(SCALE_ANY[j]);
                self.m[i][j] = if i == j { one - step } else { -step };
            }
            for l in self.lin[i].iter_mut() {
                *l = -(g * *l);
            }
        }
        let mut widest = T::of(STEP_GAIN_ANY[0]).inverse().root();
        for g in STEP_GAIN_ANY {
            let w = T::of(g).inverse().root();
            if w > widest {
                widest = w;
            }
        }
        let shrink = (sigma * self.lam_low).inverse();
        for (a, c) in self.certify.iter_mut().enumerate() {
            *c = if self.valid {
                T::of(SCALE_ANY[3 * a]) * T::of(STEP_GAIN_ANY[3 * a]).root() * widest * shrink
            } else {
                T::of(f32::NAN)
            };
        }
    }
}

fn dot<T: Real>(a: &[T; MOVES], b: &[T; MOVES]) -> T {
    let mut acc = a[0] * b[0];
    for (x, y) in a.iter().zip(b).skip(1) {
        acc = acc + *x * *y;
    }
    acc
}

fn normalised<T: Real>(y: [T; MOVES]) -> [T; MOVES] {
    let inv = dot(&y, &y).root().inverse();
    y.map(|v| v * inv)
}
