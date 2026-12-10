#![allow(clippy::indexing_slicing, clippy::needless_range_loop, reason = "fixed-size horizon arrays indexed by constants and bounded loops")]

use super::lmpc::Arith;
use crate::tuning::Tuning;
use fw_core::calib::GRAVITY_MPS2;

pub const NODES: usize = 3;
pub const STATES: usize = 6;
pub const INPUTS: usize = 2;
pub const MOVES: usize = NODES * INPUTS;
pub const SUBSTEPS: usize = 4;
pub const BLOCK_S: f32 = 0.4;
pub const HORIZON_S: f32 = NODES as f32 * BLOCK_S;
pub const SUBSTEP_S: f32 = BLOCK_S / SUBSTEPS as f32;
pub const SLICES: usize = 32;
pub const FLIGHT_PERIOD_S: f32 = 1.25e-3;
pub const SOLVE_PERIOD_S: f32 = SLICES as f32 * FLIGHT_PERIOD_S;
pub const SLICE_START: usize = 0;
pub const SLICE_CONDENSE: usize = 1 + NODES * SUBSTEPS;
pub const SLICE_HESSIAN: usize = SLICE_CONDENSE + 1;
pub const SLICE_GRADIENT: usize = SLICE_HESSIAN + 1;
pub const SLICE_FISTA: usize = SLICE_GRADIENT + 1;
pub const SLICE_FINISH: usize = SLICES - 1;
pub const FISTA_SLICES: usize = SLICE_FINISH - SLICE_FISTA;
pub const ITERATIONS_PER_SLICE: usize = 3;
pub const ITERATIONS: usize = FISTA_SLICES * ITERATIONS_PER_SLICE;
pub const BRYSON_POSITION_M: f32 = 0.5;
pub const BRYSON_VELOCITY_MPS: f32 = 1.5;
pub const BRYSON_TILT_RAD: f32 = 1.0;
pub const BRYSON_MOVE_RAD: f32 = 0.6;
pub const BRYSON_MOVE_CHANGE_RAD: f32 = 0.25;
pub const TERMINAL_RATIO: f32 = 3.0;
pub const OBSERVER_FRAC: f32 = 0.08;
pub const TILT_SQUARED_MAX_RAD: f32 = 0.6;
pub const PIVOT_MIN_ANY: f32 = 1e-6;

const TAN_RATIO: [f32; 4] = [1.0 / 3.0, 2.0 / 15.0, 17.0 / 315.0, 62.0 / 2835.0];
const ATAN_RATIO: [f32; 2] = [-1.0 / 3.0, 1.0 / 5.0];

const fn momentum() -> [f32; ITERATIONS] {
    let mut out = [0.0; ITERATIONS];
    let mut k = 0;
    while k < ITERATIONS {
        out[k] = k as f32 / (k as f32 + 3.0);
        k += 1;
    }
    out
}

pub const MOMENTUM_RATIO: [f32; ITERATIONS] = momentum();

pub trait Real: Arith {
    fn inverse(self) -> Self;
    fn root(self) -> Self;
}

impl Real for f32 {
    fn inverse(self) -> f32 {
        1.0 / self
    }

    fn root(self) -> f32 {
        libm::sqrtf(self)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Design {
    gravity: f32,
    substep_lag: f32,
    delay_lag: f32,
    tilt_max: f32,
    disturbance_max: f32,
    node_weight: [[f32; STATES]; NODES],
    move_weight: f32,
    change_weight: f32,
    observer: f32,
}

impl Design {
    pub fn new(tuning: &Tuning) -> Design {
        Design::weighted(tuning, BRYSON_POSITION_M, BRYSON_MOVE_CHANGE_RAD)
    }

    pub fn weighted(tuning: &Tuning, position_m: f32, move_change_rad: f32) -> Design {
        let lag_s = 1.0 / tuning.atc_ang_rp_p_per_s;
        let w = |s: f32| 1.0 / (s * s);
        let stage = [
            w(position_m),
            w(position_m),
            w(BRYSON_VELOCITY_MPS),
            w(BRYSON_VELOCITY_MPS),
            w(BRYSON_TILT_RAD),
            w(BRYSON_TILT_RAD),
        ];
        Design {
            gravity: GRAVITY_MPS2,
            substep_lag: 1.0 - libm::expf(-SUBSTEP_S / lag_s),
            delay_lag: 1.0 - libm::expf(-SOLVE_PERIOD_S / lag_s),
            tilt_max: tuning.angle_max_rad,
            disturbance_max: GRAVITY_MPS2 * libm::tanf(tuning.angle_max_rad),
            node_weight: [stage, stage, stage.map(|v| TERMINAL_RATIO * v)],
            move_weight: w(BRYSON_MOVE_RAD),
            change_weight: w(move_change_rad),
            observer: OBSERVER_FRAC,
        }
    }

    pub fn tilt_max_rad(&self) -> f32 {
        self.tilt_max
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Measurement<T> {
    pub position_m: [T; 2],
    pub velocity_mps: [T; 2],
    pub tilt_rad: [T; 2],
    pub reference_m: [T; 2],
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Warm<T> {
    pub nodes_any: [[T; STATES]; NODES],
    pub moves_rad: [[T; INPUTS]; NODES],
    pub predicted_any: [T; STATES],
    pub disturbance_mps2: [T; 2],
    pub applied_rad: [T; 2],
    pub cold: bool,
}

#[derive(Clone, Copy, Debug)]
struct Work<T> {
    x0: [T; STATES],
    x: [T; STATES],
    sens: [[T; STATES + INPUTS]; STATES],
    a: [[[T; STATES]; STATES]; NODES],
    b: [[[T; INPUTS]; STATES]; NODES],
    end: [[T; STATES]; NODES],
    g: [[[[T; INPUTS]; STATES]; NODES]; NODES],
    e: [[T; STATES]; NODES],
    hold: [T; INPUTS],
    reference: [T; 2],
    h: [[T; MOVES]; MOVES],
    q: [T; MOVES],
    scale: [T; MOVES],
    z: [T; MOVES],
    y: [T; MOVES],
    iteration: usize,
    residual: T,
}

#[derive(Clone, Copy, Debug)]
pub struct Rti<T> {
    design: Design,
    warm: Warm<T>,
    work: Work<T>,
}

fn zero<T: Real>() -> T {
    T::of(0.0)
}

fn within<T: Real>(x: T, lo: T, hi: T) -> T {
    let mut out = x;
    if out < lo {
        out = lo;
    }
    if out > hi {
        out = hi;
    }
    out
}

fn magnitude<T: Real>(x: T) -> T {
    if x < zero() { -x } else { x }
}

struct Accel<T> {
    value: [T; 2],
    jacobian: [[T; 2]; 2],
}

fn accel<T: Real>(d: &Design, tilt: [T; 2], disturbance: [T; 2]) -> Accel<T> {
    let [t0, t1] = tilt;
    let s = within(t0 * t0 + t1 * t1, zero(), T::of(TILT_SQUARED_MAX_RAD));
    let [c1, c2, c3, c4] = TAN_RATIO;
    let ratio = T::of(1.0) + s * (T::of(c1) + s * (T::of(c2) + s * (T::of(c3) + s * T::of(c4))));
    let slope = T::of(c1) + s * (T::of(2.0 * c2) + s * (T::of(3.0 * c3) + s * T::of(4.0 * c4)));
    let gr = T::of(d.gravity) * ratio;
    let k = T::of(2.0 * d.gravity) * slope;
    let [d0, d1] = disturbance;
    let cross = k * t0 * t1;
    Accel {
        value: [gr * t0 + d0, gr * t1 + d1],
        jacobian: [[gr + k * t0 * t0, cross], [cross, gr + k * t1 * t1]],
    }
}

fn advance<T: Real>(d: &Design, x: [T; STATES], u: [T; INPUTS], disturbance: [T; 2], h_s: f32, lag: f32) -> [T; STATES] {
    let a = accel(d, [x[4], x[5]], disturbance).value;
    let h = T::of(h_s);
    let hh = T::of(0.5 * h_s * h_s);
    let l = T::of(lag);
    [
        x[0] + h * x[2] + hh * a[0],
        x[1] + h * x[3] + hh * a[1],
        x[2] + h * a[0],
        x[3] + h * a[1],
        x[4] + l * (u[0] - x[4]),
        x[5] + l * (u[1] - x[5]),
    ]
}

fn identity<T: Real>() -> [[T; STATES + INPUTS]; STATES] {
    let mut s = [[zero(); STATES + INPUTS]; STATES];
    for i in 0..STATES {
        s[i][i] = T::of(1.0);
    }
    s
}

fn hold_tilt<T: Real>(d: &Design, disturbance: [T; 2]) -> [T; INPUTS] {
    let inv_g = T::of(1.0 / d.gravity);
    let u = [-disturbance[0] * inv_g, -disturbance[1] * inv_g];
    let s = u[0] * u[0] + u[1] * u[1];
    let [c1, c2] = ATAN_RATIO;
    let k = T::of(1.0) + s * (T::of(c1) + s * T::of(c2));
    let hi = T::of(d.tilt_max);
    [within(k * u[0], -hi, hi), within(k * u[1], -hi, hi)]
}

impl<T: Real> Rti<T> {
    pub fn new(design: Design) -> Rti<T> {
        let z = zero();
        Rti::with_warm(design, Warm {
            nodes_any: [[z; STATES]; NODES],
            moves_rad: [[z; INPUTS]; NODES],
            predicted_any: [z; STATES],
            disturbance_mps2: [z; 2],
            applied_rad: [z; 2],
            cold: true,
        })
    }

    pub fn with_warm(design: Design, warm: Warm<T>) -> Rti<T> {
        let z = zero();
        Rti {
            design,
            warm,
            work: Work {
                x0: [z; STATES],
                x: [z; STATES],
                sens: [[z; STATES + INPUTS]; STATES],
                a: [[[z; STATES]; STATES]; NODES],
                b: [[[z; INPUTS]; STATES]; NODES],
                end: [[z; STATES]; NODES],
                g: [[[[z; INPUTS]; STATES]; NODES]; NODES],
                e: [[z; STATES]; NODES],
                hold: [z; INPUTS],
                reference: [z; 2],
                h: [[z; MOVES]; MOVES],
                q: [z; MOVES],
                scale: [z; MOVES],
                z: [z; MOVES],
                y: [z; MOVES],
                iteration: 0,
                residual: z,
            },
        }
    }

    pub fn design(&self) -> &Design {
        &self.design
    }

    pub fn warm(&self) -> Warm<T> {
        self.warm
    }

    pub fn target_rad(&self) -> [T; 2] {
        self.warm.applied_rad
    }

    pub fn residual_rad(&self) -> T {
        self.work.residual
    }

    pub fn hessian_any(&self) -> [[T; MOVES]; MOVES] {
        self.work.h
    }

    pub fn linear_any(&self) -> [T; MOVES] {
        self.work.q
    }

    pub fn bound_rad(&self) -> T {
        T::of(self.design.tilt_max)
    }

    pub fn start(&mut self, m: &Measurement<T>) {
        let d = self.design;
        let w = &mut self.warm;
        if !w.cold {
            let k = T::of(d.observer * (1.0 / SOLVE_PERIOD_S));
            let lim = T::of(d.disturbance_max);
            for i in 0..2 {
                let next = w.disturbance_mps2[i] + k * (m.velocity_mps[i] - w.predicted_any[2 + i]);
                w.disturbance_mps2[i] = within(next, -lim, lim);
            }
        }
        let measured = [m.position_m[0], m.position_m[1], m.velocity_mps[0], m.velocity_mps[1], m.tilt_rad[0], m.tilt_rad[1]];
        let x0 = advance(&d, measured, w.applied_rad, w.disturbance_mps2, SOLVE_PERIOD_S, d.delay_lag);
        let hold = hold_tilt(&d, w.disturbance_mps2);
        if w.cold {
            w.nodes_any = [x0; NODES];
            w.moves_rad = [hold; NODES];
            w.cold = false;
        }
        w.predicted_any = x0;
        self.work.x0 = x0;
        self.work.x = x0;
        self.work.sens = identity();
        self.work.hold = hold;
        self.work.reference = m.reference_m;
    }

    pub fn slice(&mut self, phase: usize) {
        match phase {
            SLICE_START => {}
            p if p < SLICE_CONDENSE => self.substep(p - 1),
            SLICE_CONDENSE => self.condense(),
            SLICE_HESSIAN => self.hessian(),
            SLICE_GRADIENT => self.gradient(),
            p if p < SLICE_FINISH => self.fista(),
            SLICE_FINISH => self.finish(),
            _ => {}
        }
    }

    pub fn solve(&mut self, m: &Measurement<T>) -> [T; 2] {
        self.start(m);
        for phase in 0..SLICES {
            self.slice(phase);
        }
        self.warm.applied_rad
    }

    fn substep(&mut self, index: usize) {
        let d = self.design;
        let block = index / SUBSTEPS;
        let u = self.warm.moves_rad[block];
        let wk = &mut self.work;
        let x = wk.x;
        let acc = accel(&d, [x[4], x[5]], self.warm.disturbance_mps2);
        let h = T::of(SUBSTEP_S);
        let hh = T::of(0.5 * SUBSTEP_S * SUBSTEP_S);
        let l = T::of(d.substep_lag);
        let keep = T::of(1.0 - d.substep_lag);
        let j = acc.jacobian;
        let s = &mut wk.sens;
        for c in 0..STATES + INPUTS {
            let jt0 = j[0][0] * s[4][c] + j[0][1] * s[5][c];
            let jt1 = j[1][0] * s[4][c] + j[1][1] * s[5][c];
            s[0][c] = s[0][c] + h * s[2][c] + hh * jt0;
            s[1][c] = s[1][c] + h * s[3][c] + hh * jt1;
            s[2][c] = s[2][c] + h * jt0;
            s[3][c] = s[3][c] + h * jt1;
            s[4][c] = keep * s[4][c];
            s[5][c] = keep * s[5][c];
        }
        s[4][STATES] = s[4][STATES] + l;
        s[5][STATES + 1] = s[5][STATES + 1] + l;
        let a = acc.value;
        wk.x = [
            x[0] + h * x[2] + hh * a[0],
            x[1] + h * x[3] + hh * a[1],
            x[2] + h * a[0],
            x[3] + h * a[1],
            x[4] + l * (u[0] - x[4]),
            x[5] + l * (u[1] - x[5]),
        ];
        if index % SUBSTEPS == SUBSTEPS - 1 {
            for r in 0..STATES {
                for c in 0..STATES {
                    wk.a[block][r][c] = wk.sens[r][c];
                }
                for c in 0..INPUTS {
                    wk.b[block][r][c] = wk.sens[r][STATES + c];
                }
            }
            wk.end[block] = wk.x;
            wk.x = self.warm.nodes_any[block];
            wk.sens = identity();
        }
    }

    fn condense(&mut self) {
        let wk = &mut self.work;
        let nodes = self.warm.nodes_any;
        let moves = self.warm.moves_rad;
        let mut gap_prev = [zero(); STATES];
        for k in 0..NODES {
            let mut gap = [zero(); STATES];
            for r in 0..STATES {
                let mut acc = wk.end[k][r] - nodes[k][r];
                if k > 0 {
                    for c in 0..STATES {
                        acc = acc + wk.a[k][r][c] * gap_prev[c];
                    }
                }
                gap[r] = acc;
            }
            for j in 0..NODES {
                for r in 0..STATES {
                    for i in 0..INPUTS {
                        wk.g[k][j][r][i] = if j == k {
                            wk.b[k][r][i]
                        } else if j < k {
                            let mut acc = zero();
                            for c in 0..STATES {
                                acc = acc + wk.a[k][r][c] * wk.g[k - 1][j][c][i];
                            }
                            acc
                        } else {
                            zero()
                        };
                    }
                }
            }
            for r in 0..STATES {
                let mut acc = nodes[k][r] + gap[r];
                for j in 0..=k {
                    for i in 0..INPUTS {
                        acc = acc - wk.g[k][j][r][i] * moves[j][i];
                    }
                }
                wk.e[k][r] = acc;
            }
            gap_prev = gap;
        }
    }

    fn hessian(&mut self) {
        let d = self.design;
        let wk = &mut self.work;
        let mut weighted = [[[[zero(); INPUTS]; STATES]; NODES]; NODES];
        for k in 0..NODES {
            for j in 0..=k {
                for r in 0..STATES {
                    for i in 0..INPUTS {
                        weighted[k][j][r][i] = T::of(d.node_weight[k][r]) * wk.g[k][j][r][i];
                    }
                }
            }
        }
        let rw = T::of(d.move_weight);
        let sw = T::of(d.change_weight);
        for a in 0..MOVES {
            let (ja, ia) = (a / INPUTS, a % INPUTS);
            for b in a..MOVES {
                let (jb, ib) = (b / INPUTS, b % INPUTS);
                let mut acc = zero();
                for k in ja.max(jb)..NODES {
                    for r in 0..STATES {
                        acc = acc + wk.g[k][ja][r][ia] * weighted[k][jb][r][ib];
                    }
                }
                if a == b {
                    let changes = if ja + 1 < NODES { T::of(2.0) } else { T::of(1.0) };
                    acc = acc + rw + changes * sw;
                } else if ia == ib && jb == ja + 1 {
                    acc = acc - sw;
                }
                wk.h[a][b] = acc;
                wk.h[b][a] = acc;
            }
        }
    }

    fn gradient(&mut self) {
        let d = self.design;
        let wk = &mut self.work;
        let rw = T::of(d.move_weight);
        let sw = T::of(d.change_weight);
        let mut dev = [[zero(); STATES]; NODES];
        for k in 0..NODES {
            let refs = [wk.reference[0], wk.reference[1], zero(), zero(), wk.hold[0], wk.hold[1]];
            for r in 0..STATES {
                dev[k][r] = T::of(d.node_weight[k][r]) * (wk.e[k][r] - refs[r]);
            }
        }
        for a in 0..MOVES {
            let (ja, ia) = (a / INPUTS, a % INPUTS);
            let mut acc = -(rw * wk.hold[ia]);
            if ja == 0 {
                acc = acc - sw * self.warm.applied_rad[ia];
            }
            for k in ja..NODES {
                for r in 0..STATES {
                    acc = acc + wk.g[k][ja][r][ia] * dev[k][r];
                }
            }
            wk.q[a] = acc;
        }
        let floor = T::of(PIVOT_MIN_ANY);
        let mut inv = [zero(); MOVES];
        let mut bound: T = zero();
        for a in 0..MOVES {
            let pivot = if wk.h[a][a] > floor { wk.h[a][a] } else { floor };
            inv[a] = pivot.inverse();
            let mut row: T = zero();
            for b in 0..MOVES {
                row = row + magnitude(wk.h[a][b]);
            }
            let r = row * inv[a];
            if r > bound {
                bound = r;
            }
        }
        let step = if bound > T::of(1.0) { bound.inverse() } else { T::of(1.0) };
        let hi = T::of(d.tilt_max);
        for a in 0..MOVES {
            wk.scale[a] = step * inv[a];
            let warm = self.warm.moves_rad[a / INPUTS][a % INPUTS];
            let start = if warm.finite() { within(warm, -hi, hi) } else { zero() };
            wk.z[a] = start;
            wk.y[a] = start;
        }
        wk.iteration = 0;
    }

    fn projected(&self, y: &[T; MOVES]) -> [T; MOVES] {
        let wk = &self.work;
        let hi = T::of(self.design.tilt_max);
        let mut out = [zero(); MOVES];
        for a in 0..MOVES {
            let mut grad = wk.q[a];
            for b in 0..MOVES {
                grad = grad + wk.h[a][b] * y[b];
            }
            out[a] = within(y[a] - wk.scale[a] * grad, -hi, hi);
        }
        out
    }

    fn fista(&mut self) {
        for _ in 0..ITERATIONS_PER_SLICE {
            let k = self.work.iteration;
            if k >= ITERATIONS {
                return;
            }
            let next = self.projected(&self.work.y);
            let beta = T::of(MOMENTUM_RATIO[k]);
            let wk = &mut self.work;
            for a in 0..MOVES {
                wk.y[a] = next[a] + beta * (next[a] - wk.z[a]);
                wk.z[a] = next[a];
            }
            wk.iteration = k + 1;
        }
    }

    fn finish(&mut self) {
        let z = self.work.z;
        let after = self.projected(&z);
        let mut residual: T = zero();
        for a in 0..MOVES {
            residual = residual + magnitude(z[a] - after[a]);
        }
        let mut nodes = [[zero(); STATES]; NODES];
        let mut finite = residual.finite();
        for k in 0..NODES {
            for r in 0..STATES {
                let mut acc = self.work.e[k][r];
                for j in 0..=k {
                    for i in 0..INPUTS {
                        acc = acc + self.work.g[k][j][r][i] * z[j * INPUTS + i];
                    }
                }
                finite = finite && acc.finite();
                nodes[k][r] = acc;
            }
        }
        self.work.residual = residual;
        let w = &mut self.warm;
        if !finite {
            w.cold = true;
            return;
        }
        w.nodes_any = nodes;
        for j in 0..NODES {
            for i in 0..INPUTS {
                w.moves_rad[j][i] = z[j * INPUTS + i];
            }
        }
        let hi = T::of(self.design.tilt_max);
        let [o0, o1] = [z[0], z[1]];
        let n2 = o0 * o0 + o1 * o1;
        w.applied_rad = if n2 > hi * hi {
            let k = hi * n2.root().inverse();
            [k * o0, k * o1]
        } else {
            [o0, o1]
        };
    }
}
