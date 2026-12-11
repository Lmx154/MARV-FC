use crate::imu::ImuSample;
use crate::tuning::Gains;
use fw_core::esc::LINES;
use fw_core::sample::{BaroSample, GnssSample, MagSample};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sensors {
    pub imu1: ImuSample,
    pub imu2: Option<ImuSample>,
    pub baro: Option<BaroSample>,
    pub mag: Option<MagSample>,
    pub gnss: Option<GnssSample>,
    pub external: Option<ExternalNavSample>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ExternalNavSample {
    pub t_us: u64,
    pub position_m: [f32; 3],
    pub velocity_mps: [f32; 3],
    pub attitude_quat: [f32; 4],
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Valid {
    pub tilt: bool,
    pub heading: bool,
    pub rates: bool,
    pub velocity_ne: bool,
    pub velocity_d: bool,
    pub position_ne: bool,
    pub position_d: bool,
}

impl Valid {
    pub const NONE: Valid = Valid {
        tilt: false,
        heading: false,
        rates: false,
        velocity_ne: false,
        velocity_d: false,
        position_ne: false,
        position_d: false,
    };

    pub fn covers(&self, need: &Valid) -> bool {
        (self.tilt || !need.tilt)
            && (self.heading || !need.heading)
            && (self.rates || !need.rates)
            && (self.velocity_ne || !need.velocity_ne)
            && (self.velocity_d || !need.velocity_d)
            && (self.position_ne || !need.position_ne)
            && (self.position_d || !need.position_d)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NavSigma {
    pub tilt_rad: f32,
    pub heading_rad: f32,
    pub velocity_ne_mps: f32,
    pub velocity_d_mps: f32,
    pub position_ne_m: f32,
    pub position_d_m: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NavState {
    pub t_us: u64,
    pub attitude_quat: [f32; 4],
    pub rates_rads: [f32; 3],
    pub velocity_mps: [f32; 3],
    pub position_m: [f32; 3],
    pub valid: Valid,
    pub sigma: Option<NavSigma>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GyroRates {
    pub rates_rads: [f32; 3],
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GeoPoint {
    pub lat_e7: i32,
    pub lon_e7: i32,
    pub alt_mm: i32,
}

pub trait Estimator {
    fn update(&mut self, sensors: &Sensors) -> NavState;
    fn origin(&self) -> Option<GeoPoint> {
        None
    }
    fn set_armed(&mut self, _armed: bool) {}
    fn gyro_rates(&self) -> Option<GyroRates> {
        None
    }
}

impl<E: Estimator + ?Sized> Estimator for &mut E {
    fn update(&mut self, sensors: &Sensors) -> NavState {
        (**self).update(sensors)
    }
    fn origin(&self) -> Option<GeoPoint> {
        (**self).origin()
    }
    fn set_armed(&mut self, armed: bool) {
        (**self).set_armed(armed);
    }
    fn gyro_rates(&self) -> Option<GyroRates> {
        (**self).gyro_rates()
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Mode {
    Acro,
    Angle,
    Altitude,
    Position,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Setpoint {
    Rates {
        rates_rads: [f32; 3],
        thrust_n: f32,
    },
    Attitude {
        attitude_quat: [f32; 4],
        heading_rate_rads: f32,
        thrust_n: f32,
    },
    Altitude {
        attitude_quat: [f32; 4],
        heading_rate_rads: f32,
        down_m: f32,
        velocity_d_mps: f32,
    },
    Position {
        position_m: [f32; 3],
        velocity_mps: [f32; 3],
        heading_rad: f32,
        heading_rate_rads: f32,
        accel_d_mps2: f32,
        accel_ne_mps2: [f32; 2],
    },
    Waypoint {
        position_m: [f32; 3],
        heading_rad: f32,
    },
}

impl Setpoint {
    pub fn requires(&self) -> Valid {
        let rates = Valid {
            rates: true,
            ..Valid::NONE
        };
        let attitude = Valid {
            tilt: true,
            ..rates
        };
        let altitude = Valid {
            velocity_d: true,
            position_d: true,
            ..attitude
        };
        match self {
            Setpoint::Rates { .. } => rates,
            Setpoint::Attitude { .. } => attitude,
            Setpoint::Altitude { .. } => altitude,
            Setpoint::Position { .. } | Setpoint::Waypoint { .. } => Valid {
                heading: true,
                velocity_ne: true,
                position_ne: true,
                ..altitude
            },
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThrustTorque {
    pub thrust_n: f32,
    pub torque_nm: [f32; 3],
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Saturation {
    pub roll: bool,
    pub pitch: bool,
    pub yaw: bool,
    pub thrust_low: bool,
    pub thrust_high: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Refused;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RateLog {
    pub target_rads: [f32; 3],
    pub p_nm: [f32; 3],
    pub i_nm: [f32; 3],
    pub d_nm: [f32; 3],
    pub rate_rads: [f32; 3],
    pub f1_hz: [f32; LINES],
    pub on: bool,
}

impl RateLog {
    pub const NONE: RateLog = RateLog {
        target_rads: [0.0; 3],
        p_nm: [0.0; 3],
        i_nm: [0.0; 3],
        d_nm: [0.0; 3],
        rate_rads: [0.0; 3],
        f1_hz: [0.0; LINES],
        on: false,
    };
}

pub trait Controller {
    fn update(
        &mut self,
        nav: &NavState,
        sp: &Setpoint,
        limited: &Saturation,
    ) -> Result<ThrustTorque, Refused>;
    fn reset(&mut self);
    fn set_speed_limit_xy(&mut self, _speed_mps: f32) {}
    fn set_gains(&mut self, _gains: &Gains) {}
    fn set_thrust_ref(&mut self, _weight_ref_n: f32, _pilot_thrust_max_g: f32) {}
    fn attitude_setpoint_quat(&self) -> [f32; 4] {
        [0.0; 4]
    }
    fn set_rotor_hz(&mut self, _f1_hz: [Option<f32>; LINES], _on: bool) {}
    fn set_gyro_rates(&mut self, _gyro: Option<GyroRates>) {}
    fn rate_log(&self) -> RateLog {
        RateLog::NONE
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotorLevels {
    pub level: [u16; LINES],
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Allocation {
    pub levels: MotorLevels,
    pub saturation: Saturation,
}

pub trait Allocator {
    fn allocate(&mut self, demand: &ThrustTorque) -> Allocation;
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::imu::{ImuReading, ImuSample};
    use crate::mahony::Mahony;
    use crate::tuning::Tuning;

    #[test]
    fn a_borrowed_estimator_gives_the_same_states_as_the_one_it_borrows() {
        let mut owned = Mahony::new(&Tuning::DEFAULT);
        let mut lent = Mahony::new(&Tuning::DEFAULT);
        let mut by_ref = &mut lent;
        let mut last = None;
        for i in 0..400u64 {
            let t = i as f32 * 0.01;
            let s = Sensors {
                imu1: ImuSample {
                    reading: ImuReading {
                        gyro_rads: [0.3 * t, -0.2, 0.1],
                        accel_mps2: [1.0 + 0.5 * t, -0.7, -9.7],
                        temperature_c: 0.0,
                    },
                    t_us: i * 1_250,
                    seq: i as u32,
                },
                imu2: None,
                baro: None,
                mag: None,
                gnss: None,
                external: None,
            };
            let armed = i >= 100;
            owned.set_armed(armed);
            by_ref.set_armed(armed);
            let (a, b) = (owned.update(&s), by_ref.update(&s));
            assert_eq!(a, b, "step {i}");
            assert_eq!(owned.origin(), by_ref.origin());
            last = Some(a);
        }
        let last = last.unwrap();
        assert!(last.valid.tilt, "the samples must align the filter, or the test proves nothing");
    }

    #[test]
    fn requires_per_variant_and_covers() {
        let want = |tilt, heading, vne, vd, pne, pd| Valid {
            tilt,
            heading,
            rates: true,
            velocity_ne: vne,
            velocity_d: vd,
            position_ne: pne,
            position_d: pd,
        };
        let (q, v) = ([1.0, 0.0, 0.0, 0.0], [0.0; 3]);
        let rates = Setpoint::Rates {
            rates_rads: v,
            thrust_n: 0.0,
        };
        let attitude = Setpoint::Attitude {
            attitude_quat: q,
            heading_rate_rads: 0.0,
            thrust_n: 0.0,
        };
        let altitude = Setpoint::Altitude {
            attitude_quat: q,
            heading_rate_rads: 0.0,
            down_m: 0.0,
            velocity_d_mps: 0.0,
        };
        let position = Setpoint::Position {
            position_m: v,
            velocity_mps: v,
            heading_rad: 0.0,
            heading_rate_rads: 0.0,
            accel_d_mps2: 0.0,
            accel_ne_mps2: [0.0; 2],
        };
        let waypoint = Setpoint::Waypoint {
            position_m: v,
            heading_rad: 0.0,
        };
        let all = want(true, true, true, true, true, true);
        assert_eq!(
            rates.requires(),
            want(false, false, false, false, false, false)
        );
        assert_eq!(
            attitude.requires(),
            want(true, false, false, false, false, false)
        );
        assert_eq!(
            altitude.requires(),
            want(true, false, false, true, false, true)
        );
        assert_eq!(position.requires(), all);
        assert_eq!(waypoint.requires(), all);

        assert!(Valid::NONE.covers(&Valid::NONE));
        assert!(all.covers(&altitude.requires()));
        assert!(attitude.requires().covers(&rates.requires()));
        assert!(!Valid::NONE.covers(&rates.requires()));
        assert!(!altitude.requires().covers(&position.requires()));
        let baro = Valid {
            position_d: true,
            ..attitude.requires()
        };
        assert!(!baro.covers(&altitude.requires()));
    }

    #[test]
    fn an_attitude_only_estimator_has_no_origin() {
        let mut m = Mahony::new(&Tuning::DEFAULT);
        assert_eq!(m.origin(), None);
        for i in 0..400u64 {
            let s = Sensors {
                imu1: ImuSample {
                    reading: ImuReading {
                        gyro_rads: [0.0; 3],
                        accel_mps2: [0.0, 0.0, -9.8],
                        temperature_c: 0.0,
                    },
                    t_us: i * 1_250,
                    seq: i as u32,
                },
                imu2: None,
                baro: None,
                mag: None,
                gnss: None,
                external: None,
            };
            m.set_armed(true);
            m.update(&s);
            assert_eq!(m.origin(), None, "step {i}");
        }
    }
}
