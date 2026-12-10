use super::ctl::{LawInput, TorqueLaw};
use super::link::{PLAN_AGE_MAX_US, Plan, PlanGate};
use super::lqi::Lqi;
use crate::tuning::Gains;
use fw_core::esc::LINES;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlanEcho {
    lqi: Lqi,
    gate: PlanGate,
}

impl Default for PlanEcho {
    fn default() -> Self {
        Self::new()
    }
}

impl PlanEcho {
    pub fn new() -> Self {
        PlanEcho {
            lqi: Lqi::new(),
            gate: PlanGate::new(PLAN_AGE_MAX_US),
        }
    }

    pub fn lqi(&self) -> &Lqi {
        &self.lqi
    }

    pub fn gate(&self) -> &PlanGate {
        &self.gate
    }
}

impl TorqueLaw for PlanEcho {
    fn torque_nm(&mut self, input: &LawInput) -> [f32; 3] {
        self.gate.step(input.nav.t_us);
        self.lqi.torque_nm(input)
    }

    fn reset(&mut self) {
        self.lqi.reset();
    }

    fn set_speed_limit_xy(&mut self, speed_mps: f32) {
        self.lqi.set_speed_limit_xy(speed_mps);
    }

    fn set_gains(&mut self, gains: &Gains) {
        self.lqi.set_gains(gains);
    }

    fn set_thrust_ref(&mut self, weight_ref_n: f32, pilot_thrust_max_g: f32) {
        self.lqi.set_thrust_ref(weight_ref_n, pilot_thrust_max_g);
    }

    fn set_rotor_hz(&mut self, f1_hz: [Option<f32>; LINES], on: bool) {
        self.lqi.set_rotor_hz(f1_hz, on);
    }

    fn set_plan(&mut self, plan: &Plan, age_us: u32) {
        self.gate.offer(plan, age_us);
    }
}
