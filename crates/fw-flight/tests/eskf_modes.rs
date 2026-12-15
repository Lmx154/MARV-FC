use fw_core::calib::GRAVITY_MPS2;
use fw_core::esc::LINES;
use fw_core::handshake::Handshake;
use fw_core::rc::{RcSample, RcSource, Sticks, Switch3};
use fw_core::sample::{BaroReading, BaroSample};
use fw_flight::alloc::CardAllocator;
use fw_flight::eskf::{Aiding, Eskf};
use fw_flight::gnc::{Mode, Sensors};
use fw_flight::hands_off::{Refusal, State};
use fw_flight::hover_ref::Settings;
use fw_flight::imu::{ImuReading, ImuSample};
use fw_flight::pid::CascadedPid;
use fw_flight::step::{Flight, FlightInputs, StepOut};
use fw_flight::tuning::Tuning;

const DT_US: u64 = 1_250;
const BARO_EVERY: u64 = 20;

type EskfFlight = Flight<&'static mut Eskf, CascadedPid, CardAllocator>;

struct Rig {
    f: EskfFlight,
    t_us: u64,
    source: RcSource,
}

impl Rig {
    fn new(aiding: Aiding, source: RcSource) -> Self {
        let tuning = Tuning::DEFAULT;
        let handshake: &'static Handshake = Box::leak(Box::new(Handshake::new()));
        handshake.set_permit(true);
        let eskf: &'static mut Eskf = Box::leak(Box::new(Eskf::with_aiding(&tuning, aiding).unwrap()));
        let f = Flight::new(
            eskf,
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
                baro: n.is_multiple_of(BARO_EVERY).then_some(BaroSample {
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
        assert!(armed.last().is_some_and(|o| o.armed), "the ESKF image arms");
        let up = self.run(3.0, Some((true, 0.7, Switch3::Low, false)));
        assert!(up.iter().all(|o| o.armed && o.mode == Mode::Angle));
        assert!(up.iter().all(|o| o.nav.valid.tilt && o.nav.valid.rates));
        assert_eq!(self.f.hands_off_state(), State::Pilot);
    }
}

#[test]
fn eskf1_flies_angle_only_and_falls_back_from_altitude_and_position() {
    let mut r = Rig::new(Aiding::Imu, RcSource::Crsf);
    r.fly();
    for (switch6, selected) in [(Switch3::Middle, Mode::Altitude), (Switch3::High, Mode::Position)] {
        let outs = r.run(2.0, Some((true, 0.7, switch6, false)));
        for o in &outs {
            assert_eq!((o.selected, o.mode, o.armed), (selected, Mode::Angle, true), "{switch6:?}");
            assert!(!o.nav.valid.position_d && !o.nav.valid.velocity_d);
        }
    }
    assert_eq!(r.f.refusals().0, Some(Refusal::NoHeight));
    assert_eq!(r.f.hands_off_state(), State::Pilot);
}

#[test]
fn eskf1_radio_loss_airborne_is_blind_descent() {
    let mut r = Rig::new(Aiding::Imu, RcSource::Crsf);
    r.fly();
    let lost = r.run(1.5, None);
    assert!(lost.iter().all(|o| o.armed && o.mode == Mode::Angle));
    assert_eq!(r.f.hands_off_state(), State::Blind);
}

#[test]
fn eskf1_mission_hold_entry_is_refused() {
    let mut r = Rig::new(Aiding::Imu, RcSource::Receiver);
    r.fly();
    let outs = r.run(0.5, Some((true, 0.7, Switch3::High, true)));
    assert!(outs.iter().all(|o| o.armed && o.mode == Mode::Angle));
    assert_eq!(r.f.refusals().1, Some(Refusal::Tier));
    assert_eq!(r.f.hands_off_state(), State::Pilot);
}

#[test]
fn eskf2_grants_altitude_and_refuses_position_and_mission() {
    let mut r = Rig::new(Aiding::ImuBaro, RcSource::Receiver);
    r.fly();
    let alt = r.run(2.0, Some((true, 0.5, Switch3::Middle, false)));
    let last = alt.last().unwrap();
    assert!(last.nav.valid.position_d && last.nav.valid.velocity_d, "{:?}", last.nav.valid);
    assert!(!last.nav.valid.position_ne && !last.nav.valid.velocity_ne);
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
}
