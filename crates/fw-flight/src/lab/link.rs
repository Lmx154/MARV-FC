use core::sync::atomic::{AtomicU32, Ordering};

use fw_core::xcore::{SeqlockWriter, TripleReader};

use crate::gnc::NavState;

pub const SOLVE_PERIOD_US: u32 = 20_000;
pub const PLAN_AGE_MAX_US: u32 = 2 * SOLVE_PERIOD_US;
pub const RESUME_PLANS: u32 = 3;
pub const STATE_EVERY_STEPS: u32 = 8;
pub const SLICE_CAP_US: u32 = 200;
pub const AGE_BIN_US: u32 = 1_000;
pub const AGE_BINS: usize = 64;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Plan {
    pub seq: u32,
    pub state_seq: u32,
    pub t_src_us: u64,
    pub torque_nm: [f32; 3],
}

impl Plan {
    pub const NONE: Plan = Plan {
        seq: 0,
        state_seq: 0,
        t_src_us: 0,
        torque_nm: [0.0; 3],
    };

    pub fn finite(&self) -> bool {
        self.torque_nm.iter().all(|v| v.is_finite())
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LabState {
    pub seq: u32,
    pub t_us: u64,
    pub attitude_quat: [f32; 4],
    pub rates_rads: [f32; 3],
    pub attitude_sp_quat: [f32; 4],
    pub law_any: [f32; 3],
}

impl LabState {
    pub const NONE: LabState = LabState {
        seq: 0,
        t_us: 0,
        attitude_quat: [1.0, 0.0, 0.0, 0.0],
        rates_rads: [0.0; 3],
        attitude_sp_quat: [1.0, 0.0, 0.0, 0.0],
        law_any: [0.0; 3],
    };
}

pub trait Stamped {
    fn seq(&self) -> u32;
    fn t_src_us(&self) -> u64;
    fn finite(&self) -> bool;
}

impl Stamped for Plan {
    fn seq(&self) -> u32 {
        self.seq
    }

    fn t_src_us(&self) -> u64 {
        self.t_src_us
    }

    fn finite(&self) -> bool {
        Plan::finite(self)
    }
}

pub fn age_us(now_us: u64, t_src_us: u64) -> u32 {
    now_us
        .checked_sub(t_src_us)
        .map_or(u32::MAX, |a| u32::try_from(a).unwrap_or(u32::MAX))
}

fn after(seq: u32, last: u32) -> bool {
    seq.wrapping_sub(last).wrapping_sub(1) < 1 << 31
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlanGate {
    max_age_us: u32,
    last_seq: Option<u32>,
    t_src_us: Option<u64>,
    run: u32,
    engaged: bool,
    fresh: u32,
    refused: u32,
    fallbacks: u32,
}

impl PlanGate {
    pub const fn new(max_age_us: u32) -> Self {
        PlanGate {
            max_age_us,
            last_seq: None,
            t_src_us: None,
            run: 0,
            engaged: false,
            fresh: 0,
            refused: 0,
            fallbacks: 0,
        }
    }

    pub fn offer<P: Stamped>(&mut self, plan: &P, age_us: u32) {
        let ordered = self.last_seq.is_none_or(|last| after(plan.seq(), last));
        self.last_seq = Some(plan.seq());
        if ordered && plan.finite() && age_us <= self.max_age_us {
            self.fresh = self.fresh.wrapping_add(1);
            self.t_src_us = Some(plan.t_src_us());
            self.run = self.run.saturating_add(1);
            if self.run >= RESUME_PLANS {
                self.engaged = true;
            }
        } else {
            self.refused = self.refused.wrapping_add(1);
            self.drop_plan();
        }
    }

    pub fn step(&mut self, now_us: u64) -> bool {
        if let Some(t_src_us) = self.t_src_us
            && age_us(now_us, t_src_us) > self.max_age_us
        {
            self.drop_plan();
        }
        self.engaged
    }

    fn drop_plan(&mut self) {
        if self.engaged {
            self.fallbacks = self.fallbacks.wrapping_add(1);
        }
        self.engaged = false;
        self.run = 0;
        self.t_src_us = None;
    }

    pub fn engaged(&self) -> bool {
        self.engaged
    }

    pub fn fresh(&self) -> u32 {
        self.fresh
    }

    pub fn refused(&self) -> u32 {
        self.refused
    }

    pub fn fallbacks(&self) -> u32 {
        self.fallbacks
    }
}

pub struct LinkStats {
    age_bins: [AtomicU32; AGE_BINS],
    age_max_us: AtomicU32,
    fresh: AtomicU32,
    refused: AtomicU32,
    fallbacks: AtomicU32,
}

impl Default for LinkStats {
    fn default() -> Self {
        Self::new()
    }
}

impl LinkStats {
    pub const fn new() -> Self {
        LinkStats {
            age_bins: [const { AtomicU32::new(0) }; AGE_BINS],
            age_max_us: AtomicU32::new(0),
            fresh: AtomicU32::new(0),
            refused: AtomicU32::new(0),
            fallbacks: AtomicU32::new(0),
        }
    }

    pub fn note_age(&self, age_us: u32) {
        let bin = usize::try_from(age_us / AGE_BIN_US).unwrap_or(usize::MAX).min(AGE_BINS - 1);
        if let Some(slot) = self.age_bins.get(bin) {
            slot.store(slot.load(Ordering::Relaxed).wrapping_add(1), Ordering::Relaxed);
        }
        if age_us > self.age_max_us.load(Ordering::Relaxed) {
            self.age_max_us.store(age_us, Ordering::Relaxed);
        }
    }

    pub fn note_gate(&self, gate: &PlanGate) {
        self.fresh.store(gate.fresh(), Ordering::Relaxed);
        self.refused.store(gate.refused(), Ordering::Relaxed);
        self.fallbacks.store(gate.fallbacks(), Ordering::Relaxed);
    }

    pub fn age_samples(&self) -> u64 {
        self.age_bins.iter().map(|b| u64::from(b.load(Ordering::Relaxed))).sum()
    }

    pub fn age_p99_us(&self) -> Option<u32> {
        let bins = self.age_bins.each_ref().map(|b| u64::from(b.load(Ordering::Relaxed)));
        let total: u64 = bins.iter().sum();
        if total == 0 {
            return None;
        }
        let rank = (total * 99).div_ceil(100);
        let mut seen = 0;
        for (i, n) in bins.iter().enumerate() {
            seen += n;
            if seen >= rank {
                return Some(if i + 1 == AGE_BINS {
                    self.age_max_us()
                } else {
                    u32::try_from(i + 1).unwrap_or(u32::MAX).saturating_mul(AGE_BIN_US)
                });
            }
        }
        Some(self.age_max_us())
    }

    pub fn age_max_us(&self) -> u32 {
        self.age_max_us.load(Ordering::Relaxed)
    }

    pub fn fresh(&self) -> u32 {
        self.fresh.load(Ordering::Relaxed)
    }

    pub fn refused(&self) -> u32 {
        self.refused.load(Ordering::Relaxed)
    }

    pub fn fallbacks(&self) -> u32 {
        self.fallbacks.load(Ordering::Relaxed)
    }
}

pub struct Core1Link<'a> {
    state: SeqlockWriter<'a, LabState>,
    plan: TripleReader<'a, Plan>,
    plan_seq: &'a AtomicU32,
    stats: &'a LinkStats,
    seen_seq: u32,
    t_src_us: Option<u64>,
    steps: u32,
}

impl<'a> Core1Link<'a> {
    pub fn new(
        state: SeqlockWriter<'a, LabState>,
        plan: TripleReader<'a, Plan>,
        plan_seq: &'a AtomicU32,
        stats: &'a LinkStats,
    ) -> Self {
        Core1Link {
            state,
            plan,
            plan_seq,
            stats,
            seen_seq: 0,
            t_src_us: None,
            steps: 0,
        }
    }

    pub fn take_plan(&mut self, now_us: u64) -> Option<(Plan, u32)> {
        let seq = self.plan_seq.load(Ordering::Acquire);
        let taken = if seq == self.seen_seq {
            None
        } else {
            self.seen_seq = seq;
            let (plan, _) = self.plan.read();
            self.t_src_us = Some(plan.t_src_us);
            Some((plan, age_us(now_us, plan.t_src_us)))
        };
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

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SyntheticLoad {
    left_us: u32,
    slice_us: u32,
}

impl SyntheticLoad {
    pub fn new(total_us: u32, slice_us: u32) -> Self {
        SyntheticLoad {
            left_us: total_us,
            slice_us: slice_us.clamp(1, SLICE_CAP_US),
        }
    }

    pub fn slice_us(&self) -> u32 {
        self.slice_us
    }

    pub fn done(&self) -> bool {
        self.left_us == 0
    }

    pub fn slice<F: FnMut() -> u64>(&mut self, mut now_us: F) -> u32 {
        let want = self.left_us.min(self.slice_us);
        let began = now_us();
        let mut spent = 0;
        while spent < want {
            spent = u32::try_from(now_us().saturating_sub(began)).unwrap_or(u32::MAX);
        }
        self.left_us = self.left_us.saturating_sub(spent);
        spent
    }
}
