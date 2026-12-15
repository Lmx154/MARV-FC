#![cfg(feature = "lab")]

use fw_core::calib::GRAVITY_MPS2;
use fw_core::esc::LINES;
use fw_core::handshake::Handshake;
use fw_core::rc::{RcSample, RcSource, Sticks, Switch3};
use fw_core::sample::{BaroReading, BaroSample};
use fw_flight::alloc::CardAllocator;
use fw_flight::gnc::{Mode, Sensors};
use fw_flight::hands_off::{Command, CommandResult, DenyReason, Link, Refusal, State, StationCommand};
use fw_flight::hover_ref::Settings;
use fw_flight::imu::{ImuReading, ImuSample};
use fw_flight::lab::ekf2::{D_VALID_SIGMA_M, VD_VALID_SIGMA_MPS};
use fw_flight::lab::{Contract, Ekf2};
use fw_flight::pid::CascadedPid;
use fw_flight::step::{Flight, FlightInputs, StepOut};
use fw_flight::tuning::Tuning;

const DT_US: u64 = 1_250;
const BARO_EVERY: u64 = 16;

type Ekf2Flight = Flight<Contract<Ekf2>, CascadedPid, CardAllocator>;

struct Rig {
    f: Ekf2Flight,
    t_us: u64,
    source: RcSource,
    baro: bool,
}

impl Rig {
    fn new(source: RcSource) -> Self {
        let tuning = Tuning::DEFAULT;
        let handshake: &'static Handshake = Box::leak(Box::new(Handshake::new()));
        handshake.set_permit(true);
        let f = Flight::new(
            Contract::new(Ekf2::new(&tuning)),
            CascadedPid::new(&tuning, 1e6 / DT_US as f32, Settings::DEFAULT.ref_n),
            CardAllocator::new(),
            &tuning,
            handshake,
            Settings::DEFAULT.ref_n,
        );
        Rig { f, t_us: 1_000_000, source, baro: true }
    }

    fn step(&mut self, rc: Option<(bool, f32, Switch3, bool)>) -> StepOut {
        self.t_us += DT_US;
        let t_us = self.t_us;
        let n = t_us / DT_US;
        let inputs = FlightInputs {
            sensors: Sensors {
                imu1: ImuSample {
                    reading: ImuReading {
                        gyro_rads: [0.0; 3],
                        accel_mps2: [0.0, 0.0, -GRAVITY_MPS2],
                        temperature_c: 25.0,
                    },
                    t_us,
                    seq: n as u32,
                },
                imu2: None,
                baro: (self.baro && n.is_multiple_of(BARO_EVERY)).then_some(BaroSample {
                    reading: BaroReading {
                        pressure_pa: 101_325.0,
                        temperature_c: 25.0,
                    },
                    t_us,
                    seq: (n / BARO_EVERY) as u32,
                }),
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
        self.run(2.0, Some((false, 0.0, Switch3::Low, false)));
        let armed = self.run(0.2, Some((true, 0.0, Switch3::Low, false)));
        assert!(armed.last().is_some_and(|o| o.armed), "the EKF2 image arms");
        let up = self.run(3.0, Some((true, 0.7, Switch3::Low, false)));
        assert!(up.iter().all(|o| o.armed && o.mode == Mode::Angle));
        assert!(up.iter().all(|o| o.nav.valid.tilt && o.nav.valid.rates && o.nav.valid.position_d && o.nav.valid.velocity_d));
        assert_eq!(self.f.hands_off_state(), State::Pilot);
        assert_eq!(self.f.estimator().refused(), 0, "the contract refused a clean EKF2 output");
    }
}

#[test]
fn ekf2_grants_altitude_and_refuses_position_and_mission() {
    let mut r = Rig::new(RcSource::Receiver);
    r.fly();
    let alt = r.run(2.0, Some((true, 0.5, Switch3::Middle, false)));
    let last = alt.last().unwrap();
    assert!(last.nav.valid.position_d && last.nav.valid.velocity_d, "{:?}", last.nav.valid);
    assert!(!last.nav.valid.heading && !last.nav.valid.position_ne && !last.nav.valid.velocity_ne);
    assert_eq!((last.selected, last.mode, last.armed), (Mode::Altitude, Mode::Altitude, true));
    let pos = r.run(2.0, Some((true, 0.5, Switch3::High, false)));
    for o in &pos[1..] {
        assert_eq!((o.selected, o.mode, o.armed), (Mode::Position, Mode::Altitude, true));
    }
    assert_eq!(r.f.refusals().0, Some(Refusal::NoHeading), "position refused: no heading and no NE position");
    let mission = r.run(0.5, Some((true, 0.5, Switch3::High, true)));
    assert!(mission.iter().all(|o| o.armed && o.mode == Mode::Altitude));
    assert_eq!(r.f.refusals().1, Some(Refusal::Tier), "hold entry refused: tier below T3");
    assert_eq!(r.f.hands_off_state(), State::Pilot);
    r.f.set_last_radio_heartbeat_us(Some(r.t_us));
    r.f.set_command(StationCommand {
        command: Command::Start,
        link: Link::Radio,
    });
    r.step(Some((true, 0.5, Switch3::High, true)));
    assert_eq!(r.f.take_command_result(), Some(CommandResult::Denied(DenyReason::NotInThisState)));
}

#[test]
fn ekf2_baro_outage_in_altitude_falls_back_to_angle_at_the_aid_timeout() {
    let mut r = Rig::new(RcSource::Crsf);
    r.fly();
    let alt = r.run(1.0, Some((true, 0.5, Switch3::Middle, false)));
    assert!(alt.last().is_some_and(|o| o.mode == Mode::Altitude));
    r.baro = false;
    let timeout_s = Tuning::DEFAULT.nav_aid_timeout_us as f32 * 1e-6;
    let outage = r.run(timeout_s + 1.0, Some((true, 0.5, Switch3::Middle, false)));
    let k = outage.iter().position(|o| o.mode != Mode::Altitude).expect("Altitude held through a baro outage longer than the aid timeout");
    let at = k as f32 * DT_US as f32 * 1e-6;
    let sigma = outage[k].nav.sigma.expect("EKF2 reports its sigmas");
    println!("baro lost in Altitude: mode left Altitude after {at:.4} s (aid timeout {timeout_s} s), sigma D {:.3} m vD {:.3} m/s", sigma.position_d_m, sigma.velocity_d_mps);
    assert!((1.0..=timeout_s + 0.01).contains(&at), "left Altitude at {at} s");
    assert!(at >= timeout_s - 0.03 || sigma.position_d_m > D_VALID_SIGMA_M || sigma.velocity_d_mps > VD_VALID_SIGMA_MPS, "left Altitude at {at} s with {sigma:?}");
    assert!(outage[..k].iter().all(|o| o.nav.valid.position_d && o.nav.valid.velocity_d));
    assert!(outage.iter().all(|o| o.armed && matches!(o.mode, Mode::Altitude | Mode::Angle)));
    assert_eq!(outage.last().map(|o| o.mode), Some(Mode::Angle));
}
