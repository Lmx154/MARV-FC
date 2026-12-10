use crate::gnc::{Controller, NavState, RateLog, Refused, Saturation, Setpoint, ThrustTorque};
use crate::mahony::DT_MAX_US;
use crate::pid::CascadedPid;
use crate::quat::down_in_body_norm;
use crate::tuning::{Gains, Tuning};
use fw_core::calib::GRAVITY_MPS2;
use fw_core::esc::LINES;
use marv_card::{K_F, MAX_ROTOR_SPEED, MIX};

pub const ROTOR_THRUST_MAX_N: f32 = K_F * MAX_ROTOR_SPEED * MAX_ROTOR_SPEED;

pub const TORQUE_ENVELOPE_NM: [f32; 3] = envelope_nm();

const fn largest_abs(a: f32, b: f32, c: f32, d: f32) -> f32 {
    a.abs().max(b.abs()).max(c.abs()).max(d.abs())
}

const fn envelope_nm() -> [f32; 3] {
    let [[_, x0, y0, z0], [_, x1, y1, z1], [_, x2, y2, z2], [_, x3, y3, z3]] = MIX;
    [
        ROTOR_THRUST_MAX_N / (2.0 * largest_abs(x0, x1, x2, x3)),
        ROTOR_THRUST_MAX_N / (2.0 * largest_abs(y0, y1, y2, y3)),
        ROTOR_THRUST_MAX_N / (2.0 * largest_abs(z0, z1, z2, z3)),
    ]
}

pub fn admissible_torque(torque_nm: &[f32; 3]) -> bool {
    torque_nm
        .iter()
        .zip(TORQUE_ENVELOPE_NM)
        .all(|(t, e)| t.is_finite() && t.abs() <= e)
}

pub fn wind_any(prev_any: f32, next_any: f32, limited: bool, below_ground: bool) -> f32 {
    if below_ground {
        0.0
    } else if limited && next_any.abs() > prev_any.abs() {
        prev_any
    } else {
        next_any
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Target {
    Attitude {
        attitude_quat: [f32; 4],
        rates_ff_rads: [f32; 3],
    },
    Rates {
        rates_rads: [f32; 3],
    },
}

#[derive(Clone, Copy, Debug)]
pub struct LawInput<'a> {
    pub target: Target,
    pub nav: &'a NavState,
    pub rates_rads: [f32; 3],
    pub dt_s: f32,
    pub limited: Saturation,
    pub below_ground: bool,
    pub pid_torque_nm: [f32; 3],
}

pub trait TorqueLaw {
    fn torque_nm(&mut self, input: &LawInput) -> [f32; 3];
    fn reset(&mut self);
    fn forget(&mut self) {
        self.reset();
    }
    fn set_speed_limit_xy(&mut self, _speed_mps: f32) {}
    fn set_gains(&mut self, _gains: &Gains) {}
    fn set_thrust_ref(&mut self, _weight_ref_n: f32, _pilot_thrust_max_g: f32) {}
    fn set_rotor_hz(&mut self, _f1_hz: [Option<f32>; LINES], _on: bool) {}
    fn set_plan(&mut self, _plan: &super::link::Plan, _age_us: u32) {}
    fn set_ltv_plan(&mut self, _plan: &super::ltv::LtvPlan, _age_us: u32) {}
}

#[derive(Clone, Copy, Debug)]
pub struct CtlContract<L: TorqueLaw> {
    pid: CascadedPid,
    law: L,
    ground_thrust_g: f32,
    ground_thrust_n: f32,
    t_prev_us: Option<u64>,
    torque_nm: [f32; 3],
    fallen_back: bool,
    fallbacks: u32,
}

impl<L: TorqueLaw> CtlContract<L> {
    pub fn new(tuning: &Tuning, fs_hz: f32, weight_ref_n: f32, law: L) -> Self {
        let mass = weight_ref_n / GRAVITY_MPS2;
        CtlContract {
            pid: CascadedPid::new(tuning, fs_hz, weight_ref_n),
            law,
            ground_thrust_g: tuning.ground_thrust_g,
            ground_thrust_n: tuning.ground_thrust_g * mass * GRAVITY_MPS2,
            t_prev_us: None,
            torque_nm: [0.0; 3],
            fallen_back: false,
            fallbacks: 0,
        }
    }

    pub fn pid(&self) -> &CascadedPid {
        &self.pid
    }

    pub fn law(&self) -> &L {
        &self.law
    }

    pub fn fallen_back(&self) -> bool {
        self.fallen_back
    }

    pub fn fallbacks(&self) -> u32 {
        self.fallbacks
    }

    pub fn set_plan(&mut self, plan: &super::link::Plan, age_us: u32) {
        self.law.set_plan(plan, age_us);
    }

    pub fn set_ltv_plan(&mut self, plan: &super::ltv::LtvPlan, age_us: u32) {
        self.law.set_ltv_plan(plan, age_us);
    }
}

impl<L: TorqueLaw> Controller for CtlContract<L> {
    fn update(
        &mut self,
        nav: &NavState,
        sp: &Setpoint,
        limited: &Saturation,
    ) -> Result<ThrustTorque, Refused> {
        let pid = self.pid.update(nav, sp, limited)?;
        let dt_s = match self.t_prev_us {
            Some(prev) => nav.t_us.saturating_sub(prev).min(DT_MAX_US) as f32 * 1e-6,
            None => 0.0,
        };
        self.t_prev_us = Some(nav.t_us);
        if self.fallen_back {
            return Ok(pid);
        }
        let log = self.pid.rate_log();
        let down = down_in_body_norm(nav.attitude_quat);
        let target = match *sp {
            Setpoint::Attitude {
                attitude_quat,
                heading_rate_rads,
                ..
            }
            | Setpoint::Altitude {
                attitude_quat,
                heading_rate_rads,
                ..
            } => Target::Attitude {
                attitude_quat,
                rates_ff_rads: down.map(|d| heading_rate_rads * d),
            },
            Setpoint::Position {
                heading_rate_rads, ..
            } => Target::Attitude {
                attitude_quat: self.pid.attitude_setpoint_quat(),
                rates_ff_rads: down.map(|d| heading_rate_rads * d),
            },
            Setpoint::Rates { .. } | Setpoint::Waypoint { .. } => Target::Rates {
                rates_rads: log.target_rads,
            },
        };
        let input = LawInput {
            target,
            nav,
            rates_rads: log.rate_rads,
            dt_s,
            limited: *limited,
            below_ground: pid.thrust_n < self.ground_thrust_n,
            pid_torque_nm: pid.torque_nm,
        };
        let torque_nm = self.law.torque_nm(&input);
        if !admissible_torque(&torque_nm) {
            self.fallen_back = true;
            self.fallbacks = self.fallbacks.wrapping_add(1);
            return Ok(pid);
        }
        self.torque_nm = torque_nm;
        Ok(ThrustTorque {
            thrust_n: pid.thrust_n,
            torque_nm,
        })
    }

    fn reset(&mut self) {
        self.pid.reset();
        if self.fallen_back {
            self.law.forget();
        } else {
            self.law.reset();
        }
        self.t_prev_us = None;
        self.torque_nm = [0.0; 3];
        self.fallen_back = false;
    }

    fn set_speed_limit_xy(&mut self, speed_mps: f32) {
        self.pid.set_speed_limit_xy(speed_mps);
        self.law.set_speed_limit_xy(speed_mps);
    }

    fn set_gains(&mut self, gains: &Gains) {
        self.pid.set_gains(gains);
        self.law.set_gains(gains);
    }

    fn set_thrust_ref(&mut self, weight_ref_n: f32, pilot_thrust_max_g: f32) {
        self.pid.set_thrust_ref(weight_ref_n, pilot_thrust_max_g);
        self.law.set_thrust_ref(weight_ref_n, pilot_thrust_max_g);
        let mass = weight_ref_n / GRAVITY_MPS2;
        self.ground_thrust_n = self.ground_thrust_g * mass * GRAVITY_MPS2;
    }

    fn attitude_setpoint_quat(&self) -> [f32; 4] {
        self.pid.attitude_setpoint_quat()
    }

    fn set_rotor_hz(&mut self, f1_hz: [Option<f32>; LINES], on: bool) {
        self.pid.set_rotor_hz(f1_hz, on);
        self.law.set_rotor_hz(f1_hz, on);
    }

    fn rate_log(&self) -> RateLog {
        let log = self.pid.rate_log();
        if self.fallen_back {
            return log;
        }
        RateLog {
            p_nm: self.torque_nm,
            i_nm: [0.0; 3],
            d_nm: [0.0; 3],
            ..log
        }
    }
}
