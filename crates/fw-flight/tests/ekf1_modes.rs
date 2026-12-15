#![cfg(feature = "lab")]

use fw_core::calib::GRAVITY_MPS2;
use fw_core::esc::LINES;
use fw_core::handshake::Handshake;
use fw_core::rc::{RcSample, RcSource, Sticks, Switch3};
use fw_flight::alloc::CardAllocator;
use fw_flight::gnc::{Mode, Sensors};
use fw_flight::hands_off::{Command, CommandResult, DenyReason, Link, Refusal, State, StationCommand};
use fw_flight::hover_ref::Settings;
use fw_flight::imu::{ImuReading, ImuSample};
use fw_flight::lab::{Contract, Ekf1};
use fw_flight::pid::CascadedPid;
use fw_flight::step::{Flight, FlightInputs, StepOut};
use fw_flight::tuning::Tuning;

const DT_US: u64 = 1_250;

type Ekf1Flight = Flight<Contract<Ekf1>, CascadedPid, CardAllocator>;

struct Rig {
    f: Ekf1Flight,
    t_us: u64,
    source: RcSource,
}

impl Rig {
    fn new(source: RcSource) -> Self {
        let tuning = Tuning::DEFAULT;
        let handshake: &'static Handshake = Box::leak(Box::new(Handshake::new()));
        handshake.set_permit(true);
        let f = Flight::new(
            Contract::new(Ekf1::new(&tuning)),
            CascadedPid::new(&tuning, 1e6 / DT_US as f32, Settings::DEFAULT.ref_n),
            CardAllocator::new(),
            &tuning,
            handshake,
            Settings::DEFAULT.ref_n,
        );
        Rig { f, t_us: 1_000_000, source }
    }

    fn step(&mut self, rc: Option<(bool, f32, Switch3, bool)>) -> StepOut {
        self.t_us += DT_US;
        let t_us = self.t_us;
        let inputs = FlightInputs {
            sensors: Sensors {
                imu1: ImuSample {
                    reading: ImuReading {
                        gyro_rads: [0.0; 3],
                        accel_mps2: [0.0, 0.0, -GRAVITY_MPS2],
                        temperature_c: 25.0,
                    },
                    t_us,
                    seq: (t_us / DT_US) as u32,
                },
                imu2: None,
                baro: None,
                mag: None,
                gnss: None,
                external: None,
            },
            rc: rc.map(|(arm, throttle_norm, switch6, mission)| RcSample {
                sticks: Sticks {
                    roll_norm: 0.0,
                    pitch_norm: 0.0,
                    throttle_norm,
                    yaw_norm: 0.0,
                },
                arm,
                switch6,
                source: self.source,
                mission,
                excite: false,
                t_us,
            }),
            erpm: [None; LINES],
        };
        self.f.step(&inputs)
    }

    fn run(&mut self, seconds: f32, rc: Option<(bool, f32, Switch3, bool)>) -> Vec<StepOut> {
        (0..(seconds * 1e6 / DT_US as f32) as usize).map(|_| self.step(rc)).collect()
    }

    fn fly(&mut self) {
        self.run(0.5, Some((false, 0.0, Switch3::Low, false)));
        let armed = self.run(0.2, Some((true, 0.0, Switch3::Low, false)));
        assert!(armed.last().is_some_and(|o| o.armed), "the EKF1 image arms");
        let up = self.run(3.0, Some((true, 0.7, Switch3::Low, false)));
        assert!(up.iter().all(|o| o.armed && o.mode == Mode::Angle));
        assert!(up.iter().all(|o| o.nav.valid.tilt && o.nav.valid.rates && !o.nav.valid.position_d));
        assert_eq!(self.f.hands_off_state(), State::Pilot);
        assert_eq!(self.f.estimator().refused(), 0, "the contract refused a clean EKF1 output");
    }
}

#[test]
fn ekf1_flies_angle_only_and_falls_back_from_altitude_and_position() {
    let mut r = Rig::new(RcSource::Crsf);
    r.fly();
    for (switch6, selected) in [(Switch3::Middle, Mode::Altitude), (Switch3::High, Mode::Position)] {
        let outs = r.run(2.0, Some((true, 0.7, switch6, false)));
        for o in &outs {
            assert_eq!((o.selected, o.mode, o.armed), (selected, Mode::Angle, true), "{switch6:?}");
        }
    }
    assert_eq!(r.f.refusals().0, Some(Refusal::NoHeight), "position held refused for want of height");
    assert_eq!(r.f.hands_off_state(), State::Pilot);
}

#[test]
fn ekf1_radio_loss_airborne_is_blind_descent() {
    let mut r = Rig::new(RcSource::Crsf);
    r.fly();
    let lost = r.run(1.5, None);
    assert!(lost.iter().all(|o| o.armed && o.mode == Mode::Angle));
    assert_eq!(r.f.hands_off_state(), State::Blind);
}

#[test]
fn ekf1_mission_start_and_hold_entry_are_denied() {
    let mut r = Rig::new(RcSource::Receiver);
    r.fly();
    let outs = r.run(0.5, Some((true, 0.7, Switch3::High, true)));
    assert!(outs.iter().all(|o| o.armed && o.mode == Mode::Angle));
    assert_eq!(r.f.hands_off_state(), State::Pilot);
    assert_eq!(r.f.refusals().1, Some(Refusal::Tier), "hold entry refused: tier below T3");
    r.f.set_last_radio_heartbeat_us(Some(r.t_us));
    r.f.set_command(StationCommand {
        command: Command::Start,
        link: Link::Radio,
    });
    r.step(Some((true, 0.7, Switch3::High, true)));
    assert_eq!(r.f.take_command_result(), Some(CommandResult::Denied(DenyReason::NotInThisState)));
    assert_eq!(r.f.hands_off_state(), State::Pilot);
}
