use core::sync::atomic::{AtomicU32, Ordering};

use fw_core::esc::LINES;
use fw_core::xcore::{SeqlockWriter, TripleReader};

use super::ctl::{LawInput, TORQUE_ENVELOPE_NM, TorqueLaw};
use super::link::{LabState, LinkStats, PLAN_AGE_MAX_US, PlanGate, STATE_EVERY_STEPS, age_us};
use super::lmpc::{Arith, Lmpc, UNCONVERGED_OF_ENVELOPE_FRAC};
use super::lmpc_table::{ITERATIONS, TABLES as LMPC_TABLES};
use super::lqr::INERTIA_MARV_TOML_CAD_NM_PER_RADS2;
use super::ltv::{AXES, LtvPlan, MOVES, PARAMS};
use crate::gnc::NavState;
use crate::tuning::Gains;

pub const BOUND_ANY: [f32; MOVES] = per_move([LMPC_TABLES[0].bound_any, LMPC_TABLES[1].bound_any, LMPC_TABLES[2].bound_any]);

pub const MOMENTUM_RATIO: [f32; MOVES] = per_axis_move([
    LMPC_TABLES[0].momentum_ratio,
    LMPC_TABLES[1].momentum_ratio,
    LMPC_TABLES[2].momentum_ratio,
]);

pub const BOX_ANY: [[f32; 4]; AXES] = [LMPC_TABLES[0].box_any, LMPC_TABLES[1].box_any, LMPC_TABLES[2].box_any];

pub const SCALE0_ANY: [f32; AXES] = [LMPC_TABLES[0].scale_any[0], LMPC_TABLES[1].scale_any[0], LMPC_TABLES[2].scale_any[0]];

const fn per_move(rows: [[f32; 3]; AXES]) -> [f32; MOVES] {
    let [[a0, a1, a2], [b0, b1, b2], [c0, c1, c2]] = rows;
    [a0, a1, a2, b0, b1, b2, c0, c1, c2]
}

const fn per_axis_move(values: [f32; AXES]) -> [f32; MOVES] {
    let [a, b, c] = values;
    [a, a, a, b, b, b, c, c, c]
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LtvSolution<T> {
    pub u0_nm: [T; AXES],
    pub moves_any: [T; MOVES],
    pub residual_nm: [T; AXES],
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

fn dot<T: Arith, const N: usize>(row: &[f32; N], x: &[T; N]) -> T {
    let mut acc = T::of(0.0);
    for (r, v) in row.iter().zip(x) {
        acc = acc + T::of(*r) * *v;
    }
    acc
}

fn clip4<T: Arith>(p_any: [T; 4], half_any: [f32; 4]) -> [T; 4] {
    let [a, b, c, d] = p_any;
    let [ha, hb, hc, hd] = half_any.map(T::of);
    [within(a, -ha, ha), within(b, -hb, hb), within(c, -hc, hc), within(d, -hd, hd)]
}

pub fn ltv_params_any<T: Arith>(jacobian_nm_per_rads: &[[f32; 3]; 3], rates_rads: [T; 3], p_any: [[T; 4]; AXES]) -> [T; PARAMS] {
    let [p0, p1, p2] = p_any;
    let [b0, b1, b2] = BOX_ANY;
    let [i0, a0, r0, l0] = clip4(p0, b0);
    let [i1, a1, r1, l1] = clip4(p1, b1);
    let [i2, a2, r2, l2] = clip4(p2, b2);
    let [jx, jy, jz] = INERTIA_MARV_TOML_CAD_NM_PER_RADS2;
    let [wp, wq, wr] = rates_rads;
    let rate0 = [-r0, -r1, -r2];
    let [g0, g1, g2] = jacobian_nm_per_rads;
    let [e0, e1, e2] = TORQUE_ENVELOPE_NM.map(T::of);
    let w0 = within(dot(g0, &rate0) - T::of(jz - jy) * wq * wr, -e0, e0);
    let w1 = within(dot(g1, &rate0) - T::of(jx - jz) * wr * wp, -e1, e1);
    let w2 = within(dot(g2, &rate0) - T::of(jy - jx) * wp * wq, -e2, e2);
    [i0, a0, r0, l0, i1, a1, r1, l1, i2, a2, r2, l2, w0, w1, w2]
}

pub fn ltv_start_any<T: Arith>(warm_any: [T; MOVES]) -> [T; MOVES] {
    if !warm_any.iter().all(|w| w.finite()) {
        return [T::of(0.0); MOVES];
    }
    let mut out = warm_any;
    for (o, h) in out.iter_mut().zip(BOUND_ANY) {
        *o = within(*o, -T::of(h), T::of(h));
    }
    out
}

fn projected_step<T: Arith>(iterate: &[[f32; MOVES]; MOVES], y: &[T; MOVES], drive: &[T; MOVES]) -> [T; MOVES] {
    let mut out = *drive;
    for ((o, row), h) in out.iter_mut().zip(iterate).zip(BOUND_ANY) {
        *o = within(dot(row, y) + *o, -T::of(h), T::of(h));
    }
    out
}

pub fn ltv_iterate_any<T: Arith, const K: usize>(plan: &LtvPlan, q_any: [T; PARAMS], start_any: [T; MOVES]) -> LtvSolution<T> {
    let drive: [T; MOVES] = plan.drive_any.map(|row| dot(&row, &q_any));
    let mut w = start_any;
    let mut y = start_any;
    for _ in 0..K {
        let next = projected_step(&plan.iterate_any, &y, &drive);
        for (((yv, n), o), b) in y.iter_mut().zip(&next).zip(&w).zip(MOMENTUM_RATIO) {
            *yv = *n + T::of(b) * (*n - *o);
        }
        w = next;
    }
    let after = projected_step(&plan.iterate_any, &w, &drive);
    let mut spread = T::of(0.0);
    for (a, b) in w.iter().zip(&after) {
        let r = *a - *b;
        spread = spread + if r < T::of(0.0) { -r } else { r };
    }
    let [m0, _, _, m3, _, _, m6, _, _] = w;
    let [s0, s1, s2] = SCALE0_ANY.map(T::of);
    LtvSolution {
        u0_nm: [s0 * m0, s1 * m3, s2 * m6],
        moves_any: w,
        residual_nm: plan.certify_any.map(|c| T::of(c) * spread),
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

#[derive(Debug, PartialEq)]
pub struct LtvMpc<'a> {
    lmpc: Lmpc,
    gate: PlanGate,
    plan: &'a mut LtvPlan,
    ltv_steps: u32,
    lmpc_steps: u32,
    unconverged: u32,
    residual_nm: [f32; AXES],
}

impl<'a> LtvMpc<'a> {
    pub fn new(plan: &'a mut LtvPlan) -> Self {
        Self::with_gate(plan, PlanGate::new(PLAN_AGE_MAX_US))
    }

    pub fn with_gate(plan: &'a mut LtvPlan, gate: PlanGate) -> Self {
        *plan = LtvPlan::NONE;
        LtvMpc {
            lmpc: Lmpc::new(),
            gate,
            plan,
            ltv_steps: 0,
            lmpc_steps: 0,
            unconverged: 0,
            residual_nm: [0.0; AXES],
        }
    }

    pub fn lmpc(&self) -> &Lmpc {
        &self.lmpc
    }

    pub fn gate(&self) -> &PlanGate {
        &self.gate
    }

    pub fn plan(&self) -> &LtvPlan {
        self.plan
    }

    pub fn ltv_steps(&self) -> u32 {
        self.ltv_steps
    }

    pub fn lmpc_steps(&self) -> u32 {
        self.lmpc_steps
    }

    pub fn unconverged(&self) -> u32 {
        self.unconverged
    }

    pub fn residual_nm(&self) -> [f32; AXES] {
        self.residual_nm
    }
}

impl TorqueLaw for LtvMpc<'_> {
    fn torque_nm(&mut self, input: &LawInput) -> [f32; 3] {
        let engaged = self.gate.step(input.nav.t_us);
        let p_any = self.lmpc.prepare_any(input);
        if !engaged {
            self.lmpc_steps = self.lmpc_steps.wrapping_add(1);
            return self.lmpc.solve_nm(p_any);
        }
        let q = ltv_params_any(&self.plan.jacobian_nm_per_rads, input.rates_rads, p_any);
        let [[w0, w1, w2], [w3, w4, w5], [w6, w7, w8]] = self.lmpc.moves_any();
        let warm = [w0, w1, w2, w3, w4, w5, w6, w7, w8];
        let sol = ltv_iterate_any::<f32, ITERATIONS>(self.plan, q, ltv_start_any(warm));
        let late = sol
            .residual_nm
            .iter()
            .zip(TORQUE_ENVELOPE_NM)
            .any(|(r, e)| r.is_nan() || *r > UNCONVERGED_OF_ENVELOPE_FRAC * e);
        if late {
            self.unconverged = self.unconverged.saturating_add(1);
        }
        self.residual_nm = sol.residual_nm;
        let [u0, u1, u2] = sol.u0_nm;
        let [e0, e1, e2] = TORQUE_ENVELOPE_NM;
        let u_nm = [clamp_within(u0, e0), clamp_within(u1, e1), clamp_within(u2, e2)];
        let [m0, m1, m2, m3, m4, m5, m6, m7, m8] = sol.moves_any;
        self.lmpc.commit(u_nm, [[m0, m1, m2], [m3, m4, m5], [m6, m7, m8]]);
        self.ltv_steps = self.ltv_steps.wrapping_add(1);
        u_nm
    }

    fn reset(&mut self) {
        self.lmpc.reset();
    }

    fn set_speed_limit_xy(&mut self, speed_mps: f32) {
        self.lmpc.set_speed_limit_xy(speed_mps);
    }

    fn set_gains(&mut self, gains: &Gains) {
        self.lmpc.set_gains(gains);
    }

    fn set_thrust_ref(&mut self, weight_ref_n: f32, pilot_thrust_max_g: f32) {
        self.lmpc.set_thrust_ref(weight_ref_n, pilot_thrust_max_g);
    }

    fn set_rotor_hz(&mut self, f1_hz: [Option<f32>; LINES], on: bool) {
        self.lmpc.set_rotor_hz(f1_hz, on);
    }

    fn set_ltv_plan(&mut self, plan: &LtvPlan, age_us: u32) {
        let before = self.gate.fresh();
        self.gate.offer(plan, age_us);
        if self.gate.fresh() != before {
            *self.plan = *plan;
        }
    }
}

pub struct LtvLink<'a> {
    state: SeqlockWriter<'a, LabState>,
    plan: TripleReader<'a, LtvPlan>,
    plan_seq: &'a AtomicU32,
    stats: &'a LinkStats,
    seen_seq: u32,
    t_src_us: Option<u64>,
    steps: u32,
}

impl<'a> LtvLink<'a> {
    pub fn new(
        state: SeqlockWriter<'a, LabState>,
        plan: TripleReader<'a, LtvPlan>,
        plan_seq: &'a AtomicU32,
        stats: &'a LinkStats,
    ) -> Self {
        LtvLink {
            state,
            plan,
            plan_seq,
            stats,
            seen_seq: 0,
            t_src_us: None,
            steps: 0,
        }
    }

    pub fn take_plan<F: FnOnce(&LtvPlan, u32)>(&mut self, now_us: u64, offer: F) -> bool {
        let seq = self.plan_seq.load(Ordering::Acquire);
        let taken = seq != self.seen_seq;
        if taken {
            self.seen_seq = seq;
            let (plan, _) = self.plan.read();
            self.t_src_us = Some(plan.t_src_us);
            offer(&plan, age_us(now_us, plan.t_src_us));
        }
        if let Some(t_src_us) = self.t_src_us {
            self.stats.note_age(age_us(now_us, t_src_us));
        }
        taken
    }

    pub fn end_step(&mut self, nav: &NavState, attitude_sp_quat: [f32; 4], law_any: [f32; 3], gate: &PlanGate) {
        self.stats.note_gate(gate);
        self.steps = self.steps.wrapping_add(1);
        if self.steps.is_multiple_of(STATE_EVERY_STEPS) {
            self.state.write(LabState {
                seq: self.steps,
                t_us: nav.t_us,
                attitude_quat: nav.attitude_quat,
                rates_rads: nav.rates_rads,
                attitude_sp_quat,
                law_any,
            });
        }
    }
}
