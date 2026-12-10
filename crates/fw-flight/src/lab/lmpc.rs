use core::ops::{Add, Mul, Neg, Sub};

use super::ctl::{LawInput, TORQUE_ENVELOPE_NM, Target, TorqueLaw, wind_any};
use super::lmpc_table::{ITERATIONS, TABLES};
use super::lqi::{ANGLE_TO_RATE_PER_S, INTEGRAL_LIMIT_RAD};
use super::lqr::{LAG_DESIGN_S, attitude_error_rad};

pub const UNCONVERGED_OF_ENVELOPE_FRAC: f32 = 0.01;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LmpcAxis {
    pub box_any: [f32; 4],
    pub drive_any: [[f32; 4]; 3],
    pub iterate_any: [[f32; 3]; 3],
    pub bound_any: [f32; 3],
    pub scale_any: [f32; 3],
    pub momentum_ratio: f32,
    pub lipschitz_any: f32,
    pub convexity_any: f32,
    pub certify_any: f32,
    pub envelope_nm: f32,
}

pub trait Arith: Copy + PartialOrd + Add<Output = Self> + Sub<Output = Self> + Mul<Output = Self> + Neg<Output = Self> {
    fn of(value_any: f32) -> Self;
    fn finite(self) -> bool;
}

impl Arith for f32 {
    fn of(value_any: f32) -> f32 {
        value_any
    }

    fn finite(self) -> bool {
        self.is_finite()
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Solution<T> {
    pub u0_nm: T,
    pub moves_any: [T; 3],
    pub residual_nm: T,
}

fn within<T: Arith>(x: T, lo: T, hi: T) -> T {
    let mut out = x;
    if out < lo {
        out = lo;
    }
    if out > hi {
        out = hi;
    }
    out
}

fn lanes<T: Copy, U>(a: [T; 3], b: [T; 3], f: impl Fn(T, T) -> U) -> [U; 3] {
    let [a0, a1, a2] = a;
    let [b0, b1, b2] = b;
    [f(a0, b0), f(a1, b1), f(a2, b2)]
}

fn dot3<T: Arith>(row: [f32; 3], x: [T; 3]) -> T {
    let [r0, r1, r2] = row;
    let [x0, x1, x2] = x;
    T::of(r0) * x0 + T::of(r1) * x1 + T::of(r2) * x2
}

fn dot4<T: Arith>(row: [f32; 4], x: [T; 4]) -> T {
    let [r0, r1, r2, r3] = row;
    let [x0, x1, x2, x3] = x;
    T::of(r0) * x0 + T::of(r1) * x1 + T::of(r2) * x2 + T::of(r3) * x3
}

fn projected_step<T: Arith>(iterate: &[[f32; 3]; 3], y: [T; 3], drive: [T; 3], lo: [T; 3], hi: [T; 3]) -> [T; 3] {
    let [g0, g1, g2] = *iterate;
    let [d0, d1, d2] = drive;
    let [l0, l1, l2] = lo;
    let [h0, h1, h2] = hi;
    [within(dot3(g0, y) + d0, l0, h0), within(dot3(g1, y) + d1, l1, h1), within(dot3(g2, y) + d2, l2, h2)]
}

pub fn start_any<T: Arith>(axis: &LmpcAxis, warm_any: [T; 3]) -> [T; 3] {
    let [w0, w1, w2] = warm_any;
    if !(w0.finite() && w1.finite() && w2.finite()) {
        return [T::of(0.0); 3];
    }
    lanes(warm_any, axis.bound_any.map(T::of), |w, h| within(w, -h, h))
}

pub fn iterate_any<T: Arith, const K: usize>(axis: &LmpcAxis, p_any: [T; 4], start_any: [T; 3]) -> Solution<T> {
    let [p0, p1, p2, p3] = p_any;
    let [b0, b1, b2, b3] = axis.box_any.map(T::of);
    let p = [within(p0, -b0, b0), within(p1, -b1, b1), within(p2, -b2, b2), within(p3, -b3, b3)];
    let drive = axis.drive_any.map(|row| dot4(row, p));
    let hi = axis.bound_any.map(T::of);
    let lo = hi.map(|h| -h);
    let beta = T::of(axis.momentum_ratio);
    let mut w = start_any;
    let mut y = start_any;
    for _ in 0..K {
        let next = projected_step(&axis.iterate_any, y, drive, lo, hi);
        y = lanes(next, w, |n, o| n + beta * (n - o));
        w = next;
    }
    let after = projected_step(&axis.iterate_any, w, drive, lo, hi);
    let [r0, r1, r2] = lanes(w, after, |a, b| {
        let r = a - b;
        if r < T::of(0.0) { -r } else { r }
    });
    let [w0, _, _] = w;
    let [s0, _, _] = axis.scale_any;
    Solution {
        u0_nm: T::of(s0) * w0,
        moves_any: w,
        residual_nm: T::of(axis.certify_any) * (r0 + r1 + r2),
    }
}

fn clamp_within(x: f32, limit: f32) -> f32 {
    let mut out = x;
    if out < -limit {
        out = -limit;
    }
    if out > limit {
        out = limit;
    }
    out
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct AxisState {
    integral_rad: f32,
    lag_nm: f32,
    u_prev_nm: f32,
    moves_any: [f32; 3],
    residual_nm: f32,
    unconverged: u32,
}

struct Shared {
    a_frac: f32,
    dt_s: f32,
    ground: bool,
}

struct AxisDesign {
    angle_to_rate_per_s: f32,
    integral_limit_rad: f32,
}

fn advance(s: &mut AxisState, angle_rad: f32, rate_error_rads: f32, limited: bool, shared: &Shared, d: &AxisDesign) -> [f32; 4] {
    let lag_next_nm = s.lag_nm + shared.a_frac * (s.u_prev_nm - s.lag_nm);
    s.lag_nm = wind_any(s.lag_nm, lag_next_nm, limited, shared.ground);
    let integral_next_rad = s.integral_rad + shared.dt_s * (d.angle_to_rate_per_s * angle_rad + rate_error_rads);
    s.integral_rad = clamp_within(wind_any(s.integral_rad, integral_next_rad, limited, shared.ground), d.integral_limit_rad);
    [s.integral_rad, angle_rad, rate_error_rads, s.lag_nm]
}

fn solve_axis(s: &mut AxisState, p_any: [f32; 4], table: &LmpcAxis, envelope_nm: f32) -> f32 {
    let start = start_any(table, s.moves_any);
    let sol = iterate_any::<f32, ITERATIONS>(table, p_any, start);
    s.moves_any = sol.moves_any;
    s.residual_nm = sol.residual_nm;
    if sol.residual_nm.is_nan() || sol.residual_nm > UNCONVERGED_OF_ENVELOPE_FRAC * table.envelope_nm {
        s.unconverged = s.unconverged.saturating_add(1);
    }
    let u_nm = clamp_within(sol.u0_nm, envelope_nm);
    s.u_prev_nm = u_nm;
    u_nm
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lmpc {
    tables: &'static [LmpcAxis; 3],
    integral_limit_rad: [f32; 3],
    axes: [AxisState; 3],
}

impl Default for Lmpc {
    fn default() -> Self {
        Lmpc::new()
    }
}

impl Lmpc {
    pub fn new() -> Self {
        Lmpc::with_tables(&TABLES, INTEGRAL_LIMIT_RAD)
    }

    pub fn with_tables(tables: &'static [LmpcAxis; 3], integral_limit_rad: [f32; 3]) -> Self {
        Lmpc {
            tables,
            integral_limit_rad,
            axes: [AxisState::default(); 3],
        }
    }

    pub fn integral_state_rad(&self) -> [f32; 3] {
        self.axes.map(|s| s.integral_rad)
    }

    pub fn lag_state_nm(&self) -> [f32; 3] {
        self.axes.map(|s| s.lag_nm)
    }

    pub fn residual_nm(&self) -> [f32; 3] {
        self.axes.map(|s| s.residual_nm)
    }

    pub fn unconverged(&self) -> [u32; 3] {
        self.axes.map(|s| s.unconverged)
    }

    pub fn moves_any(&self) -> [[f32; 3]; 3] {
        self.axes.map(|s| s.moves_any)
    }

    pub fn set_warm_moves(&mut self, moves_any: [[f32; 3]; 3]) {
        for (s, m) in self.axes.iter_mut().zip(moves_any) {
            s.moves_any = m;
        }
    }

    pub fn prepare_any(&mut self, input: &LawInput) -> [[f32; 4]; 3] {
        let (angle_rad, rate_ref_rads) = match input.target {
            Target::Attitude {
                attitude_quat,
                rates_ff_rads,
            } => (
                attitude_error_rad(input.nav.attitude_quat, attitude_quat),
                rates_ff_rads,
            ),
            Target::Rates { rates_rads } => ([0.0; 3], rates_rads),
        };
        let shared = Shared {
            a_frac: 1.0 - libm::expf(-input.dt_s / LAG_DESIGN_S),
            dt_s: input.dt_s,
            ground: input.below_ground,
        };
        let lim = input.limited;
        let [c0, c1, c2] = ANGLE_TO_RATE_PER_S;
        let [z0, z1, z2] = self.integral_limit_rad;
        let [a0, a1, a2] = angle_rad;
        let [s0, s1, s2] = rate_ref_rads;
        let [m0, m1, m2] = input.rates_rads;
        let [x0, x1, x2] = &mut self.axes;
        [
            advance(x0, a0, s0 - m0, lim.roll, &shared, &AxisDesign {
                angle_to_rate_per_s: c0,
                integral_limit_rad: z0,
            }),
            advance(x1, a1, s1 - m1, lim.pitch, &shared, &AxisDesign {
                angle_to_rate_per_s: c1,
                integral_limit_rad: z1,
            }),
            advance(x2, a2, s2 - m2, lim.yaw, &shared, &AxisDesign {
                angle_to_rate_per_s: c2,
                integral_limit_rad: z2,
            }),
        ]
    }

    pub fn solve_nm(&mut self, p_any: [[f32; 4]; 3]) -> [f32; 3] {
        let [t0, t1, t2] = self.tables;
        let [e0, e1, e2] = TORQUE_ENVELOPE_NM;
        let [p0, p1, p2] = p_any;
        let [x0, x1, x2] = &mut self.axes;
        [solve_axis(x0, p0, t0, e0), solve_axis(x1, p1, t1, e1), solve_axis(x2, p2, t2, e2)]
    }

    pub fn commit(&mut self, u_nm: [f32; 3], moves_any: [[f32; 3]; 3]) {
        for ((s, u), m) in self.axes.iter_mut().zip(u_nm).zip(moves_any) {
            s.u_prev_nm = u;
            s.moves_any = m;
        }
    }
}

impl TorqueLaw for Lmpc {
    fn torque_nm(&mut self, input: &LawInput) -> [f32; 3] {
        let p_any = self.prepare_any(input);
        self.solve_nm(p_any)
    }

    fn reset(&mut self) {
        *self = Lmpc::with_tables(self.tables, self.integral_limit_rad);
    }
}
