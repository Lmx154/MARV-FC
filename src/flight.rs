use core::cell::RefCell;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use fw_core::dflog;
use fw_core::esc::LINES;
use fw_core::gnss_release::{Release, ReleaseStats, Timed as GnssTimed};
use fw_core::mission::{GDN_TARGETS, GdnTargets, select_targets};
use fw_core::rc::RcSample;
use fw_core::sample::{BaroReading, BaroSample, GnssReading, GnssSample, MagReading, MagSample};
use fw_core::xcore::{
    LogProducer, LogRing, Seqlock, SeqlockWriter, TripleBuffer, TripleReader, TripleWriter,
};
use fw_flight::alloc::CardAllocator;
use fw_flight::esc::log_fields;
use fw_flight::excite::{self, Settings as ExcSettings};
#[cfg(not(any(feature = "est-mahony", feature = "est-eskf1", feature = "est-eskf2", feature = "est-ekf1", feature = "est-ekf2", feature = "est-ukf2", feature = "est-mahony-baro")))]
use fw_flight::eskf::{Biases, Eskf, EskfError, NominalState, RING};
#[cfg(any(feature = "est-eskf1", feature = "est-eskf2"))]
use fw_flight::eskf::{Aiding, Biases, Eskf, EskfError};
use fw_flight::eskf::EskfStats;
#[cfg(not(any(feature = "est-mahony", feature = "est-eskf1", feature = "est-eskf2", feature = "est-ekf1", feature = "est-ekf2", feature = "est-ukf2", feature = "est-mahony-baro")))]
use fw_flight::eskf_out::{EskfSteer, SteerMix};
use fw_flight::gate::MotorCommand;
use fw_flight::gnc::{NavState, Sensors, Setpoint};
#[cfg(feature = "lab-ctl")]
use fw_flight::gnc::{Controller, RateLog, Refused, Saturation, ThrustTorque};
use fw_flight::hover_ref::{Adoption, Settings as HoverSettings};
use fw_flight::imu::{ImuSample, SampleSink, Stamp, StampSource};
#[cfg(feature = "est-mahony")]
use fw_flight::mahony::Mahony;
#[cfg(feature = "est-mahony-baro")]
use fw_flight::eskf::code;
#[cfg(feature = "est-mahony-baro")]
use fw_flight::mahony_baro::MahonyBaro;
#[cfg(feature = "est-ekf1")]
use fw_flight::lab::{Contract, Ekf1};
#[cfg(feature = "est-ekf2")]
use fw_flight::lab::{Contract, Ekf2};
#[cfg(feature = "est-ukf2")]
use fw_flight::lab::{Contract, Ukf2};
#[cfg(feature = "lab-ctl")]
use fw_flight::lab::ctl::CtlContract;
#[cfg(not(feature = "lab-ctl"))]
use fw_flight::pid::CascadedPid;
use fw_flight::step::{
    Flight, FlightInputs, ModeLog, RefusalText, StepOut, encode_mode, encode_nkf, encode_spn, encode_step, log_due,
};
use fw_flight::tuning::{GAIN_COUNT, GAIN_NAMES, Gains, Tuning};
use crate::step_profile::{self, Timed};
use static_cell::StaticCell;

#[cfg(any(
    all(feature = "est-mahony", feature = "est-eskf1"),
    all(feature = "est-mahony", feature = "est-eskf2"),
    all(feature = "est-mahony", feature = "est-ekf1"),
    all(feature = "est-eskf1", feature = "est-eskf2"),
    all(feature = "est-eskf1", feature = "est-ekf1"),
    all(feature = "est-mahony", feature = "est-ekf2"),
    all(feature = "est-eskf1", feature = "est-ekf2"),
    all(feature = "est-eskf2", feature = "est-ekf1"),
    all(feature = "est-eskf2", feature = "est-ekf2"),
    all(feature = "est-ekf1", feature = "est-ekf2"),
    all(feature = "est-mahony", feature = "est-ukf2"),
    all(feature = "est-eskf1", feature = "est-ukf2"),
    all(feature = "est-eskf2", feature = "est-ukf2"),
    all(feature = "est-ekf1", feature = "est-ukf2"),
    all(feature = "est-ekf2", feature = "est-ukf2"),
    all(feature = "est-mahony", feature = "est-mahony-baro"),
    all(feature = "est-eskf1", feature = "est-mahony-baro"),
    all(feature = "est-eskf2", feature = "est-mahony-baro"),
    all(feature = "est-ekf1", feature = "est-mahony-baro"),
    all(feature = "est-ekf2", feature = "est-mahony-baro"),
    all(feature = "est-ukf2", feature = "est-mahony-baro")
))]
compile_error!("the est-* features are exclusive: one estimator per image");

#[cfg(all(feature = "lab-est", not(feature = "hil")))]
compile_error!("lab estimators are HIL only: build a lab est-* feature with hil");

#[cfg(any(
    all(feature = "ctl-lqr", feature = "ctl-lqi"),
    all(feature = "ctl-lqr", feature = "ctl-so3"),
    all(feature = "ctl-lqr", feature = "ctl-ladrc"),
    all(feature = "ctl-lqr", feature = "ctl-indi"),
    all(feature = "ctl-lqr", feature = "ctl-aindi"),
    all(feature = "ctl-lqr", feature = "ctl-geol1"),
    all(feature = "ctl-lqr", feature = "ctl-stsmc"),
    all(feature = "ctl-lqr", feature = "ctl-empc"),
    all(feature = "ctl-lqr", feature = "ctl-lmpc"),
    all(feature = "ctl-lqi", feature = "ctl-so3"),
    all(feature = "ctl-lqi", feature = "ctl-ladrc"),
    all(feature = "ctl-lqi", feature = "ctl-indi"),
    all(feature = "ctl-lqi", feature = "ctl-aindi"),
    all(feature = "ctl-lqi", feature = "ctl-geol1"),
    all(feature = "ctl-lqi", feature = "ctl-stsmc"),
    all(feature = "ctl-lqi", feature = "ctl-empc"),
    all(feature = "ctl-lqi", feature = "ctl-lmpc"),
    all(feature = "ctl-so3", feature = "ctl-ladrc"),
    all(feature = "ctl-so3", feature = "ctl-indi"),
    all(feature = "ctl-so3", feature = "ctl-aindi"),
    all(feature = "ctl-so3", feature = "ctl-geol1"),
    all(feature = "ctl-so3", feature = "ctl-stsmc"),
    all(feature = "ctl-so3", feature = "ctl-empc"),
    all(feature = "ctl-so3", feature = "ctl-lmpc"),
    all(feature = "ctl-ladrc", feature = "ctl-indi"),
    all(feature = "ctl-ladrc", feature = "ctl-aindi"),
    all(feature = "ctl-ladrc", feature = "ctl-geol1"),
    all(feature = "ctl-ladrc", feature = "ctl-stsmc"),
    all(feature = "ctl-ladrc", feature = "ctl-empc"),
    all(feature = "ctl-ladrc", feature = "ctl-lmpc"),
    all(feature = "ctl-indi", feature = "ctl-aindi"),
    all(feature = "ctl-indi", feature = "ctl-geol1"),
    all(feature = "ctl-indi", feature = "ctl-stsmc"),
    all(feature = "ctl-indi", feature = "ctl-empc"),
    all(feature = "ctl-indi", feature = "ctl-lmpc"),
    all(feature = "ctl-aindi", feature = "ctl-geol1"),
    all(feature = "ctl-aindi", feature = "ctl-stsmc"),
    all(feature = "ctl-aindi", feature = "ctl-empc"),
    all(feature = "ctl-aindi", feature = "ctl-lmpc"),
    all(feature = "ctl-geol1", feature = "ctl-stsmc"),
    all(feature = "ctl-geol1", feature = "ctl-empc"),
    all(feature = "ctl-geol1", feature = "ctl-lmpc"),
    all(feature = "ctl-stsmc", feature = "ctl-empc"),
    all(feature = "ctl-stsmc", feature = "ctl-lmpc"),
    all(feature = "ctl-empc", feature = "ctl-lmpc"),
    all(feature = "ctl-lqr", feature = "ctl-plantest"),
    all(feature = "ctl-lqi", feature = "ctl-plantest"),
    all(feature = "ctl-so3", feature = "ctl-plantest"),
    all(feature = "ctl-ladrc", feature = "ctl-plantest"),
    all(feature = "ctl-indi", feature = "ctl-plantest"),
    all(feature = "ctl-aindi", feature = "ctl-plantest"),
    all(feature = "ctl-geol1", feature = "ctl-plantest"),
    all(feature = "ctl-stsmc", feature = "ctl-plantest"),
    all(feature = "ctl-empc", feature = "ctl-plantest"),
    all(feature = "ctl-lmpc", feature = "ctl-plantest"),
    all(feature = "ctl-lqr", feature = "ctl-ltvmpc"),
    all(feature = "ctl-lqi", feature = "ctl-ltvmpc"),
    all(feature = "ctl-so3", feature = "ctl-ltvmpc"),
    all(feature = "ctl-ladrc", feature = "ctl-ltvmpc"),
    all(feature = "ctl-indi", feature = "ctl-ltvmpc"),
    all(feature = "ctl-aindi", feature = "ctl-ltvmpc"),
    all(feature = "ctl-geol1", feature = "ctl-ltvmpc"),
    all(feature = "ctl-stsmc", feature = "ctl-ltvmpc"),
    all(feature = "ctl-empc", feature = "ctl-ltvmpc"),
    all(feature = "ctl-lmpc", feature = "ctl-ltvmpc"),
    all(feature = "ctl-plantest", feature = "ctl-ltvmpc")
))]
compile_error!("the ctl-* features are exclusive: one controller per image");

#[cfg(all(feature = "lab-ctl", not(feature = "hil")))]
compile_error!("lab controllers are HIL only: build a ctl-* feature with hil");

#[cfg(not(any(feature = "est-mahony", feature = "est-eskf1", feature = "est-eskf2", feature = "est-ekf1", feature = "est-ekf2", feature = "est-ukf2", feature = "est-mahony-baro")))]
pub type BoardEst = SteerMix<'static, RING>;
#[cfg(feature = "est-mahony")]
pub type BoardEst = Mahony;
#[cfg(any(feature = "est-eskf1", feature = "est-eskf2"))]
pub type BoardEst = Eskf;
#[cfg(feature = "est-ekf1")]
pub type BoardEst = Contract<Ekf1>;
#[cfg(feature = "est-ekf2")]
pub type BoardEst = Contract<Ekf2>;
#[cfg(feature = "est-ukf2")]
pub type BoardEst = Contract<Ukf2>;
#[cfg(feature = "est-mahony-baro")]
pub type BoardEst = MahonyBaro;

#[cfg(not(any(feature = "est-mahony", feature = "est-eskf1", feature = "est-eskf2", feature = "est-ekf1", feature = "est-ekf2", feature = "est-ukf2", feature = "est-mahony-baro")))]
pub const EST_NAME: &str = "ESKF3";
#[cfg(feature = "est-mahony")]
pub const EST_NAME: &str = "Mahony";
#[cfg(feature = "est-eskf1")]
pub const EST_NAME: &str = "ESKF1";
#[cfg(feature = "est-eskf2")]
pub const EST_NAME: &str = "ESKF2";
#[cfg(feature = "est-ekf1")]
pub const EST_NAME: &str = "EKF1";
#[cfg(feature = "est-ekf2")]
pub const EST_NAME: &str = "EKF2";
#[cfg(feature = "est-ukf2")]
pub const EST_NAME: &str = "UKF2";
#[cfg(feature = "est-mahony-baro")]
pub const EST_NAME: &str = "MahonyBaro";

#[cfg(not(feature = "lab-ctl"))]
pub type BoardController = CascadedPid;
#[cfg(feature = "lab-ctl")]
pub type BoardController = LabController;

#[cfg(feature = "ctl-lqr")]
pub type BoardLaw = fw_flight::lab::lqr::Lqr;
#[cfg(feature = "ctl-lqi")]
pub type BoardLaw = fw_flight::lab::lqi::Lqi;
#[cfg(feature = "ctl-so3")]
pub type BoardLaw = fw_flight::lab::so3::So3;
#[cfg(feature = "ctl-ladrc")]
pub type BoardLaw = fw_flight::lab::ladrc::Ladrc;
#[cfg(feature = "ctl-indi")]
pub type BoardLaw = fw_flight::lab::indi::Indi;
#[cfg(feature = "ctl-aindi")]
pub type BoardLaw = fw_flight::lab::adaptive_indi::AdaptiveIndi;
#[cfg(feature = "ctl-geol1")]
pub type BoardLaw = fw_flight::lab::geo_l1::GeoL1;
#[cfg(feature = "ctl-stsmc")]
pub type BoardLaw = fw_flight::lab::stsmc::Stsmc;
#[cfg(feature = "ctl-empc")]
pub type BoardLaw = fw_flight::lab::empc::Empc;
#[cfg(feature = "ctl-lmpc")]
pub type BoardLaw = fw_flight::lab::lmpc::Lmpc;
#[cfg(feature = "ctl-plantest")]
pub type BoardLaw = fw_flight::lab::plan_echo::PlanEcho;
#[cfg(feature = "ctl-ltvmpc")]
pub type BoardLaw = fw_flight::lab::ltvmpc::LtvMpc<'static>;

#[cfg(not(feature = "lab-ctl"))]
pub const CONTROLLER_NAME: &str = "CascadedPid";
#[cfg(feature = "ctl-lqr")]
pub const CONTROLLER_NAME: &str = "LQR";
#[cfg(feature = "ctl-lqi")]
pub const CONTROLLER_NAME: &str = "LQI";
#[cfg(feature = "ctl-so3")]
pub const CONTROLLER_NAME: &str = "SO3";
#[cfg(feature = "ctl-ladrc")]
pub const CONTROLLER_NAME: &str = "LADRC";
#[cfg(feature = "ctl-indi")]
pub const CONTROLLER_NAME: &str = "INDI";
#[cfg(feature = "ctl-aindi")]
pub const CONTROLLER_NAME: &str = "AINDI";
#[cfg(feature = "ctl-geol1")]
pub const CONTROLLER_NAME: &str = "GEOL1";
#[cfg(feature = "ctl-stsmc")]
pub const CONTROLLER_NAME: &str = "STSMC";
#[cfg(feature = "ctl-empc")]
pub const CONTROLLER_NAME: &str = "EMPC";
#[cfg(feature = "ctl-lmpc")]
pub const CONTROLLER_NAME: &str = "LMPC";
#[cfg(feature = "ctl-plantest")]
pub const CONTROLLER_NAME: &str = "PlanEcho";
#[cfg(feature = "ctl-ltvmpc")]
pub const CONTROLLER_NAME: &str = "LTVMPC";

#[cfg(feature = "lab-ctl")]
static CTL_FALLBACKS: AtomicU32 = AtomicU32::new(0);

#[cfg(feature = "lab-ctl")]
static CTL_FALLBACKS_SEEN: AtomicU32 = AtomicU32::new(0);

#[cfg(any(feature = "ctl-indi", feature = "ctl-aindi"))]
static CTL_ON_MODEL: AtomicBool = AtomicBool::new(false);

#[cfg(any(feature = "ctl-indi", feature = "ctl-aindi"))]
static CTL_MODEL_ENTRIES: AtomicU32 = AtomicU32::new(0);

#[cfg(any(feature = "ctl-indi", feature = "ctl-aindi"))]
static CTL_MODEL_STEPS: AtomicU32 = AtomicU32::new(0);

#[cfg(feature = "ctl-aindi")]
static CTL_GAIN_RATIO: [AtomicU32; 3] = [AtomicU32::new(0), AtomicU32::new(0), AtomicU32::new(0)];

#[cfg(feature = "ctl-aindi")]
static CTL_ADAPT_STEPS: [AtomicU32; 3] = [AtomicU32::new(0), AtomicU32::new(0), AtomicU32::new(0)];

#[cfg(feature = "ctl-lmpc")]
static CTL_UNCONVERGED: [AtomicU32; 3] = [AtomicU32::new(0), AtomicU32::new(0), AtomicU32::new(0)];

#[cfg(feature = "ctl-lmpc")]
static CTL_RESIDUAL: [AtomicU32; 3] = [AtomicU32::new(0), AtomicU32::new(0), AtomicU32::new(0)];

#[cfg(feature = "ctl-ltvmpc")]
static CTL_LTV_STEPS: AtomicU32 = AtomicU32::new(0);

#[cfg(feature = "ctl-ltvmpc")]
static LTV_WORK: static_cell::ConstStaticCell<fw_flight::lab::ltvmpc::LtvWork> =
    static_cell::ConstStaticCell::new(fw_flight::lab::ltvmpc::LtvWork::NONE);

#[cfg(feature = "ctl-ltvmpc")]
static CTL_LMPC_STEPS: AtomicU32 = AtomicU32::new(0);

#[cfg(feature = "ctl-ltvmpc")]
static CTL_LTV_UNCONVERGED: AtomicU32 = AtomicU32::new(0);

#[cfg(feature = "ctl-ltvmpc")]
static CTL_LTV_RESIDUAL: [AtomicU32; 3] = [AtomicU32::new(0), AtomicU32::new(0), AtomicU32::new(0)];

#[cfg(feature = "lab-ctl")]
pub struct LabController(
    CtlContract<BoardLaw>,
    #[cfg(feature = "ctl-plantest")] fw_flight::lab::link::Core1Link<'static>,
);

#[cfg(feature = "lab-ctl")]
impl Controller for LabController {
    fn update(&mut self, nav: &NavState, sp: &Setpoint, limited: &Saturation) -> Result<ThrustTorque, Refused> {
        #[cfg(feature = "ctl-plantest")]
        if let Some((plan, age_us)) = self.1.take_plan(nav.t_us) {
            self.0.set_plan(&plan, age_us);
        }
        let out = self.0.update(nav, sp, limited);
        CTL_FALLBACKS.store(self.0.fallbacks(), Ordering::Relaxed);
        #[cfg(any(feature = "ctl-indi", feature = "ctl-aindi"))]
        {
            let law = self.0.law();
            CTL_ON_MODEL.store(law.on_model(), Ordering::Relaxed);
            CTL_MODEL_ENTRIES.store(law.model_entries(), Ordering::Relaxed);
            CTL_MODEL_STEPS.store(law.model_steps(), Ordering::Relaxed);
        }
        #[cfg(feature = "ctl-aindi")]
        {
            let law = self.0.law();
            for (slot, ratio) in CTL_GAIN_RATIO.iter().zip(law.gain_ratio()) {
                slot.store(ratio.to_bits(), Ordering::Relaxed);
            }
            for (slot, steps) in CTL_ADAPT_STEPS.iter().zip(law.adapt_steps()) {
                slot.store(steps, Ordering::Relaxed);
            }
        }
        #[cfg(feature = "ctl-lmpc")]
        {
            let law = self.0.law();
            for (slot, count) in CTL_UNCONVERGED.iter().zip(law.unconverged()) {
                slot.store(count, Ordering::Relaxed);
            }
            for (slot, residual) in CTL_RESIDUAL.iter().zip(law.residual_nm()) {
                slot.store(residual.to_bits(), Ordering::Relaxed);
            }
        }
        #[cfg(feature = "ctl-plantest")]
        {
            let law = self.0.law();
            self.1.end_step(nav, self.0.attitude_setpoint_quat(), law.lqi().integral_state_rad(), law.gate());
        }
        #[cfg(feature = "ctl-ltvmpc")]
        {
            let law = self.0.law();
            CTL_LTV_STEPS.store(law.ltv_steps(), Ordering::Relaxed);
            CTL_LMPC_STEPS.store(law.lmpc_steps(), Ordering::Relaxed);
            CTL_LTV_UNCONVERGED.store(law.unconverged(), Ordering::Relaxed);
            for (slot, residual) in CTL_LTV_RESIDUAL.iter().zip(law.residual_nm()) {
                slot.store(residual.to_bits(), Ordering::Relaxed);
            }
        }
        out
    }

    fn reset(&mut self) {
        self.0.reset();
    }

    fn set_speed_limit_xy(&mut self, speed_mps: f32) {
        self.0.set_speed_limit_xy(speed_mps);
    }

    fn set_gains(&mut self, gains: &Gains) {
        self.0.set_gains(gains);
    }

    fn set_thrust_ref(&mut self, weight_ref_n: f32, pilot_thrust_max_g: f32) {
        self.0.set_thrust_ref(weight_ref_n, pilot_thrust_max_g);
    }

    fn attitude_setpoint_quat(&self) -> [f32; 4] {
        self.0.attitude_setpoint_quat()
    }

    fn set_rotor_hz(&mut self, f1_hz: [Option<f32>; LINES], on: bool) {
        self.0.set_rotor_hz(f1_hz, on);
    }

    fn rate_log(&self) -> RateLog {
        self.0.rate_log()
    }
}

pub fn identity() -> crate::device::TextLine {
    crate::device::TextLine::new(format_args!("estimator {}, controller {}", EST_NAME, CONTROLLER_NAME))
}

pub type BoardFlight = Flight<Timed<&'static mut BoardEst>, Timed<BoardController>, Timed<CardAllocator>>;

#[cfg(not(any(feature = "est-mahony", feature = "est-eskf1", feature = "est-eskf2", feature = "est-ekf1", feature = "est-ekf2", feature = "est-ukf2", feature = "est-mahony-baro")))]
const _: () = assert!(
    core::mem::size_of::<BoardFlight>() < core::mem::size_of::<Eskf>(),
    "BoardFlight holds an estimator by value: it must hold the &'static mut into STEER"
);

const _: () = assert!(
    Tuning::DEFAULT.nav_gps_delay_us <= Tuning::DEFAULT.nav_buffer_us,
    "Eskf::new(&Tuning::DEFAULT) would refuse the compiled tuning"
);
const _: () = assert!(
    Tuning::DEFAULT.nav_predict_us != 0
        && Tuning::DEFAULT.nav_buffer_us / Tuning::DEFAULT.nav_predict_us < fw_flight::eskf_out::OUT as u64,
    "EskfSteer::new(&Tuning::DEFAULT) would refuse the compiled tuning"
);

#[cfg(not(any(feature = "est-mahony", feature = "est-eskf1", feature = "est-eskf2", feature = "est-ekf1", feature = "est-ekf2", feature = "est-ukf2", feature = "est-mahony-baro")))]
static STEER_CORE: StaticCell<Result<Eskf, EskfError>> = StaticCell::new();

#[cfg(not(any(feature = "est-mahony", feature = "est-eskf1", feature = "est-eskf2", feature = "est-ekf1", feature = "est-ekf2", feature = "est-ukf2", feature = "est-mahony-baro")))]
#[inline(never)]
pub fn steer_core() -> Option<&'static mut Eskf> {
    STEER_CORE.try_init_with(|| Eskf::new(&Tuning::DEFAULT))?.as_mut().ok()
}

#[cfg(not(any(feature = "est-mahony", feature = "est-eskf1", feature = "est-eskf2", feature = "est-ekf1", feature = "est-ekf2", feature = "est-ukf2", feature = "est-mahony-baro")))]
static VERT: StaticCell<Result<Eskf, EskfError>> = StaticCell::new();

#[cfg(not(any(feature = "est-mahony", feature = "est-eskf1", feature = "est-eskf2", feature = "est-ekf1", feature = "est-ekf2", feature = "est-ukf2", feature = "est-mahony-baro")))]
#[inline(never)]
pub fn vert() -> Option<&'static mut Eskf> {
    VERT.try_init_with(|| Eskf::with_gps_vd(&Tuning::DEFAULT))?.as_mut().ok()
}

#[cfg(not(any(feature = "est-mahony", feature = "est-eskf1", feature = "est-eskf2", feature = "est-ekf1", feature = "est-ekf2", feature = "est-ukf2", feature = "est-mahony-baro")))]
static STEER: StaticCell<BoardEst> = StaticCell::new();

#[cfg(not(any(feature = "est-mahony", feature = "est-eskf1", feature = "est-eskf2", feature = "est-ekf1", feature = "est-ekf2", feature = "est-ukf2", feature = "est-mahony-baro")))]
#[inline(never)]
pub fn steer(
    core: Option<&'static mut Eskf>,
    vert: Option<&'static mut Eskf>,
) -> Option<&'static mut BoardEst> {
    let h = EskfSteer::new(core?, &Tuning::DEFAULT).ok()?;
    STEER.try_init(SteerMix::new(h, vert?))
}

#[cfg(not(any(feature = "est-mahony", feature = "est-eskf1", feature = "est-eskf2", feature = "est-ekf1", feature = "est-ekf2", feature = "est-ukf2", feature = "est-mahony-baro")))]
pub fn board_est() -> Option<&'static mut BoardEst> {
    steer(steer_core(), vert())
}

#[cfg(feature = "est-mahony")]
static MAHONY: StaticCell<Mahony> = StaticCell::new();

#[cfg(feature = "est-mahony")]
#[inline(never)]
pub fn board_est() -> Option<&'static mut BoardEst> {
    MAHONY.try_init(Mahony::new(&Tuning::DEFAULT))
}

#[cfg(feature = "est-eskf1")]
static ESKF1: StaticCell<Result<Eskf, EskfError>> = StaticCell::new();

#[cfg(feature = "est-eskf1")]
#[inline(never)]
pub fn board_est() -> Option<&'static mut BoardEst> {
    ESKF1.try_init_with(|| Eskf::with_aiding(&Tuning::DEFAULT, Aiding::Imu))?.as_mut().ok()
}

#[cfg(feature = "est-eskf2")]
static ESKF2: StaticCell<Result<Eskf, EskfError>> = StaticCell::new();

#[cfg(feature = "est-eskf2")]
#[inline(never)]
pub fn board_est() -> Option<&'static mut BoardEst> {
    ESKF2.try_init_with(|| Eskf::with_aiding(&Tuning::DEFAULT, Aiding::ImuBaro))?.as_mut().ok()
}

#[cfg(feature = "est-ekf1")]
static EKF1: StaticCell<BoardEst> = StaticCell::new();

#[cfg(feature = "est-ekf1")]
#[inline(never)]
pub fn board_est() -> Option<&'static mut BoardEst> {
    EKF1.try_init(Contract::new(Ekf1::new(&Tuning::DEFAULT)))
}

#[cfg(feature = "est-ekf2")]
static EKF2: StaticCell<BoardEst> = StaticCell::new();

#[cfg(feature = "est-ekf2")]
#[inline(never)]
pub fn board_est() -> Option<&'static mut BoardEst> {
    EKF2.try_init(Contract::new(Ekf2::new(&Tuning::DEFAULT)))
}

#[cfg(feature = "est-ukf2")]
static UKF2: StaticCell<BoardEst> = StaticCell::new();

#[cfg(feature = "est-ukf2")]
#[inline(never)]
pub fn board_est() -> Option<&'static mut BoardEst> {
    UKF2.try_init(Contract::new(Ukf2::new(&Tuning::DEFAULT)))
}

#[cfg(feature = "est-mahony-baro")]
static MAHONY_BARO: StaticCell<MahonyBaro> = StaticCell::new();

#[cfg(feature = "est-mahony-baro")]
#[inline(never)]
pub fn board_est() -> Option<&'static mut BoardEst> {
    MAHONY_BARO.try_init(MahonyBaro::new(&Tuning::DEFAULT))
}

#[cfg(not(any(feature = "est-mahony", feature = "est-eskf1", feature = "est-eskf2", feature = "est-ekf1", feature = "est-ekf2", feature = "est-ukf2", feature = "est-mahony-baro")))]
fn core_valid(core: &Eskf) -> u8 {
    u8::from(core.tilt_aligned()) | u8::from(core.yaw_aligned()) << 1
}

#[derive(Clone, Copy, Default)]
pub struct EstStat {
    pub valid: u8,
    pub d_m: f32,
    pub vd_mps: f32,
    pub sigma_d_m: f32,
    pub sigma_vd_mps: f32,
}

impl EstStat {
    #[cfg(not(any(feature = "est-mahony", feature = "est-eskf1", feature = "est-eskf2", feature = "est-ekf1", feature = "est-ekf2", feature = "est-ukf2", feature = "est-mahony-baro")))]
    fn of_core(core: &Eskf) -> Self {
        let NominalState { v_mps: v, p_m: p, .. } = core.nominal();
        let sig = core.sigmas();
        EstStat {
            valid: core_valid(core),
            d_m: p[2],
            vd_mps: v[2],
            sigma_d_m: sig.pos_m[2],
            sigma_vd_mps: sig.vel_mps[2],
        }
    }

    fn of(nav: &NavState) -> Self {
        let (sigma_d_m, sigma_vd_mps) =
            nav.sigma.map_or((f32::INFINITY, f32::INFINITY), |s| (s.position_d_m, s.velocity_d_mps));
        let v = nav.valid;
        EstStat {
            valid: u8::from(v.tilt)
                | u8::from(v.heading) << 1
                | u8::from(v.rates) << 2
                | u8::from(v.velocity_ne) << 3
                | u8::from(v.velocity_d) << 4
                | u8::from(v.position_ne) << 5
                | u8::from(v.position_d) << 6,
            d_m: nav.position_m[2],
            vd_mps: nav.velocity_mps[2],
            sigma_d_m,
            sigma_vd_mps,
        }
    }
}

#[derive(Clone, Copy, Default)]
pub struct NavPose {
    pub t_us: u64,
    pub attitude_quat: [f32; 4],
    pub rates_rads: [f32; 3],
    pub velocity_mps: [f32; 3],
    pub position_m: [f32; 3],
    pub sigma_ne_m: f32,
}

#[derive(Clone, Copy, Default)]
#[cfg_attr(
    feature = "est-mahony",
    expect(dead_code, reason = "the ESKF fields stay zero in a Mahony image, which has no ESKF")
)]
#[cfg_attr(
    any(feature = "est-eskf1", feature = "est-eskf2"),
    expect(dead_code, reason = "the ESKF3 core fields stay zero in an ESKF1 or ESKF2 image, which has one filter")
)]
#[cfg_attr(
    feature = "est-ekf1",
    expect(dead_code, reason = "the ESKF fields stay zero in an EKF1 image, which has no ESKF")
)]
#[cfg_attr(
    feature = "est-ekf2",
    expect(dead_code, reason = "the ESKF fields stay zero in an EKF2 image, which has no ESKF")
)]
#[cfg_attr(
    feature = "est-ukf2",
    expect(dead_code, reason = "the ESKF fields stay zero in a UKF2 image, which has no ESKF")
)]
#[cfg_attr(
    feature = "est-mahony-baro",
    expect(dead_code, reason = "the ESKF fields stay zero in a MahonyBaro image, which has no ESKF")
)]
pub struct NavStat {
    pub steps: u32,
    pub mb: EstStat,
    pub pose: NavPose,
    pub mb_baro: [u32; 3],
    pub shadow: bool,
    pub tilt_aligned: bool,
    pub yaw_aligned: bool,
    pub ek: EstStat,
    pub ek_stats: EskfStats,
}

pub static NAV_STAT: Seqlock<NavStat> = Seqlock::new(NavStat {
    steps: 0,
    mb: EstStat {
        valid: 0,
        d_m: 0.0,
        vd_mps: 0.0,
        sigma_d_m: 0.0,
        sigma_vd_mps: 0.0,
    },
    pose: NavPose {
        t_us: 0,
        attitude_quat: [0.0; 4],
        rates_rads: [0.0; 3],
        velocity_mps: [0.0; 3],
        position_m: [0.0; 3],
        sigma_ne_m: 0.0,
    },
    mb_baro: [0; 3],
    shadow: false,
    tilt_aligned: false,
    yaw_aligned: false,
    ek: EstStat {
        valid: 0,
        d_m: 0.0,
        vd_mps: 0.0,
        sigma_d_m: 0.0,
        sigma_vd_mps: 0.0,
    },
    ek_stats: EskfStats {
        predicts: 0,
        baro_fused: 0,
        baro_gated: 0,
        height_resets: 0,
        noaid: 0,
        noaid_dropped: 0,
        mag_refused: 0,
        mag_fused: 0,
        mag_gated: 0,
        yaw_aligns: 0,
        yaw_resets: 0,
        gps_epochs: 0,
        gps_unaccepted: 0,
        gps_prealign: 0,
        gps_disarmed: 0,
        gps_e1s: 0,
        gps_e3b: 0,
        gps_pos_fused: 0,
        gps_pos_gated: 0,
        gps_vel_fused: 0,
        gps_vel_gated: 0,
        gps_resets: 0,
        stale: 0,
        reinits: 0,
        max_jobs_per_step: 0,
        replaced: 0,
        dropped: 0,
        gps_vd_fused: 0,
        gps_vd_gated: 0,
        gps_vd_screened: 0,
        gps_vd_stale: 0,
    },
});

pub fn stat() {
    let refused = GAINS_REFUSED.load(Ordering::Relaxed);
    if refused != GAINS_REFUSED_SEEN.swap(refused, Ordering::Relaxed) {
        defmt::warn!(
            "[WARN] the flight core refused {=u32} set(s) of the gains since boot; it keeps the previous set",
            refused
        );
    }
    #[cfg(feature = "lab-ctl")]
    {
        let fallbacks = CTL_FALLBACKS.load(Ordering::Relaxed);
        #[cfg(not(any(feature = "ctl-indi", feature = "ctl-aindi", feature = "ctl-lmpc", feature = "ctl-ltvmpc")))]
        defmt::info!(
            "[STAT] CTL: {=str} (controls lab) in its contract around CascadedPid: fallbacks to the PID torque {=u32}",
            CONTROLLER_NAME,
            fallbacks
        );
        #[cfg(feature = "ctl-indi")]
        defmt::info!(
            "[STAT] CTL: {=str} (controls lab) in its contract around CascadedPid: fallbacks to the PID torque {=u32}; on the rotor model {=bool}, model entries {=u32}, model steps {=u32}",
            CONTROLLER_NAME,
            fallbacks,
            CTL_ON_MODEL.load(Ordering::Relaxed),
            CTL_MODEL_ENTRIES.load(Ordering::Relaxed),
            CTL_MODEL_STEPS.load(Ordering::Relaxed)
        );
        #[cfg(feature = "ctl-aindi")]
        defmt::info!(
            "[STAT] CTL: {=str} (controls lab) in its contract around CascadedPid: fallbacks to the PID torque {=u32}; on the rotor model {=bool}, model entries {=u32}, model steps {=u32}; effectiveness ratio estimate (x, y, z) {=f32}, {=f32}, {=f32}, its updates {=u32}, {=u32}, {=u32}",
            CONTROLLER_NAME,
            fallbacks,
            CTL_ON_MODEL.load(Ordering::Relaxed),
            CTL_MODEL_ENTRIES.load(Ordering::Relaxed),
            CTL_MODEL_STEPS.load(Ordering::Relaxed),
            f32::from_bits(CTL_GAIN_RATIO[0].load(Ordering::Relaxed)),
            f32::from_bits(CTL_GAIN_RATIO[1].load(Ordering::Relaxed)),
            f32::from_bits(CTL_GAIN_RATIO[2].load(Ordering::Relaxed)),
            CTL_ADAPT_STEPS[0].load(Ordering::Relaxed),
            CTL_ADAPT_STEPS[1].load(Ordering::Relaxed),
            CTL_ADAPT_STEPS[2].load(Ordering::Relaxed)
        );
        #[cfg(feature = "ctl-lmpc")]
        defmt::info!(
            "[STAT] CTL: {=str} (controls lab) in its contract around CascadedPid: fallbacks to the PID torque {=u32}; unconverged solves (x, y, z) {=u32}, {=u32}, {=u32}; last residual (x, y, z) {=f32}, {=f32}, {=f32} N m",
            CONTROLLER_NAME,
            fallbacks,
            CTL_UNCONVERGED[0].load(Ordering::Relaxed),
            CTL_UNCONVERGED[1].load(Ordering::Relaxed),
            CTL_UNCONVERGED[2].load(Ordering::Relaxed),
            f32::from_bits(CTL_RESIDUAL[0].load(Ordering::Relaxed)),
            f32::from_bits(CTL_RESIDUAL[1].load(Ordering::Relaxed)),
            f32::from_bits(CTL_RESIDUAL[2].load(Ordering::Relaxed))
        );
        #[cfg(feature = "ctl-ltvmpc")]
        defmt::info!(
            "[STAT] CTL: {=str} (controls lab) in its contract around CascadedPid: fallbacks to the PID torque {=u32}; steps on the LTV plan {=u32}, on the LMPC fallback {=u32}; unconverged LTV solves {=u32}; last residual (x, y, z) {=f32}, {=f32}, {=f32} N m",
            CONTROLLER_NAME,
            fallbacks,
            CTL_LTV_STEPS.load(Ordering::Relaxed),
            CTL_LMPC_STEPS.load(Ordering::Relaxed),
            CTL_LTV_UNCONVERGED.load(Ordering::Relaxed),
            f32::from_bits(CTL_LTV_RESIDUAL[0].load(Ordering::Relaxed)),
            f32::from_bits(CTL_LTV_RESIDUAL[1].load(Ordering::Relaxed)),
            f32::from_bits(CTL_LTV_RESIDUAL[2].load(Ordering::Relaxed))
        );
        if fallbacks != CTL_FALLBACKS_SEEN.swap(fallbacks, Ordering::Relaxed) {
            defmt::warn!("[WARN] {=str} torque refused by its contract: the PID torque flies until the next reset", CONTROLLER_NAME);
            crate::text_fmt(
                mavlink_device::dialect::MavSeverity::MAV_SEVERITY_WARNING,
                format_args!("{} torque refused: PID torque until reset", CONTROLLER_NAME),
            );
        }
    }
    let Some(s) = NAV_STAT.try_read(4) else {
        defmt::info!("[STAT] NAV: not read");
        return;
    };
    #[cfg(feature = "est-mahony")]
    defmt::info!(
        "[STAT] NAV: steps {=u32}; steering (Mahony) valid {=u8:#x}, D {=f32} m (sigma {=f32}), vD {=f32} m/s (sigma {=f32}); no ESKF in this image",
        s.steps,
        s.mb.valid,
        s.mb.d_m,
        s.mb.sigma_d_m,
        s.mb.vd_mps,
        s.mb.sigma_vd_mps
    );
    #[cfg(feature = "est-ekf1")]
    defmt::info!(
        "[STAT] NAV: steps {=u32}; steering (EKF1, controls lab) valid {=u8:#x}, D {=f32} m (sigma {=f32}), vD {=f32} m/s (sigma {=f32}), tilt aligned {=bool}; no ESKF in this image",
        s.steps,
        s.mb.valid,
        s.mb.d_m,
        s.mb.sigma_d_m,
        s.mb.vd_mps,
        s.mb.sigma_vd_mps,
        s.tilt_aligned
    );
    #[cfg(feature = "est-ekf2")]
    defmt::info!(
        "[STAT] NAV: steps {=u32}; steering (EKF2, controls lab) valid {=u8:#x}, D {=f32} m (sigma {=f32}), vD {=f32} m/s (sigma {=f32}), baro fused {=u32} gated {=u32} height resets {=u32}, tilt aligned {=bool}; no ESKF in this image",
        s.steps,
        s.mb.valid,
        s.mb.d_m,
        s.mb.sigma_d_m,
        s.mb.vd_mps,
        s.mb.sigma_vd_mps,
        s.mb_baro[0],
        s.mb_baro[1],
        s.mb_baro[2],
        s.tilt_aligned
    );
    #[cfg(feature = "est-ukf2")]
    defmt::info!(
        "[STAT] NAV: steps {=u32}; steering (UKF2, controls lab) valid {=u8:#x}, D {=f32} m (sigma {=f32}), vD {=f32} m/s (sigma {=f32}), baro fused {=u32} gated {=u32} height resets {=u32}, tilt aligned {=bool}; no ESKF in this image",
        s.steps,
        s.mb.valid,
        s.mb.d_m,
        s.mb.sigma_d_m,
        s.mb.vd_mps,
        s.mb.sigma_vd_mps,
        s.mb_baro[0],
        s.mb_baro[1],
        s.mb_baro[2],
        s.tilt_aligned
    );
    #[cfg(feature = "est-mahony-baro")]
    defmt::info!(
        "[STAT] NAV: steps {=u32}; steering (MahonyBaro) valid {=u8:#x}, D {=f32} m (sigma {=f32}), vD {=f32} m/s (sigma {=f32}), baro fused {=u32} gated {=u32} height resets {=u32}; no ESKF in this image",
        s.steps,
        s.mb.valid,
        s.mb.d_m,
        s.mb.sigma_d_m,
        s.mb.vd_mps,
        s.mb.sigma_vd_mps,
        s.mb_baro[0],
        s.mb_baro[1],
        s.mb_baro[2]
    );
    #[cfg(any(feature = "est-eskf1", feature = "est-eskf2"))]
    defmt::info!(
        "[STAT] NAV: steps {=u32}; steering ({=str}, one filter) valid {=u8:#x}, D {=f32} m (sigma {=f32}), vD {=f32} m/s (sigma {=f32}), baro fused {=u32} gated {=u32} height resets {=u32}, tilt aligned {=bool}, yaw aligned {=bool}, predicts {=u32}, reinits {=u32}, most jobs in a step {=u32}, replaced {=u32}, dropped {=u32}",
        s.steps,
        EST_NAME,
        s.mb.valid,
        s.mb.d_m,
        s.mb.sigma_d_m,
        s.mb.vd_mps,
        s.mb.sigma_vd_mps,
        s.mb_baro[0],
        s.mb_baro[1],
        s.mb_baro[2],
        s.tilt_aligned,
        s.yaw_aligned,
        s.ek_stats.predicts,
        s.ek_stats.reinits,
        s.ek_stats.max_jobs_per_step,
        s.ek_stats.replaced,
        s.ek_stats.dropped
    );
    #[cfg(not(any(feature = "est-mahony", feature = "est-eskf1", feature = "est-eskf2", feature = "est-ekf1", feature = "est-ekf2", feature = "est-ukf2", feature = "est-mahony-baro")))]
    let (m, e, k) = (&s.mb, &s.ek, &s.ek_stats);
    #[cfg(not(any(feature = "est-mahony", feature = "est-eskf1", feature = "est-eskf2", feature = "est-ekf1", feature = "est-ekf2", feature = "est-ukf2", feature = "est-mahony-baro")))]
    defmt::info!(
        "[STAT] NAV: steps {=u32}; steering (ESKF3 output + ESKF2 vertical) valid {=u8:#x}, D {=f32} m (sigma {=f32}), vD {=f32} m/s (sigma {=f32}), ESKF2 baro fused {=u32} gated {=u32} height resets {=u32}; ESKF3 core present {=bool}, tilt aligned {=bool}, yaw aligned {=bool}, align bits {=u8:#x}, horizon D {=f32} m (sigma {=f32}), vD {=f32} m/s (sigma {=f32}), predicts {=u32}, baro fused {=u32} gated {=u32}, compass refused {=u32} fused {=u32} gated {=u32}, GPS epochs {=u32} unaccepted {=u32} before yaw {=u32} disarmed {=u32} screened {=u32} scalars fused {=u32} gated {=u32}, resets height {=u32} yaw align {=u32} yaw {=u32} GPS {=u32}, reinits {=u32}, most jobs in a step {=u32}, replaced {=u32}, dropped {=u32}",
        s.steps,
        m.valid,
        m.d_m,
        m.sigma_d_m,
        m.vd_mps,
        m.sigma_vd_mps,
        s.mb_baro[0],
        s.mb_baro[1],
        s.mb_baro[2],
        s.shadow,
        s.tilt_aligned,
        s.yaw_aligned,
        e.valid,
        e.d_m,
        e.sigma_d_m,
        e.vd_mps,
        e.sigma_vd_mps,
        k.predicts,
        k.baro_fused,
        k.baro_gated,
        k.mag_refused,
        k.mag_fused,
        k.mag_gated,
        k.gps_epochs,
        k.gps_unaccepted,
        k.gps_prealign,
        k.gps_disarmed,
        k.gps_e1s.wrapping_add(k.gps_e3b),
        k.gps_pos_fused.wrapping_add(k.gps_vel_fused),
        k.gps_pos_gated.wrapping_add(k.gps_vel_gated),
        k.height_resets,
        k.yaw_aligns,
        k.yaw_resets,
        k.gps_resets,
        k.reinits,
        k.max_jobs_per_step,
        k.replaced,
        k.dropped
    );
}

const VALID_TILT: u8 = 1;
const VALID_HEADING: u8 = 1 << 1;
const VALID_RATES: u8 = 1 << 2;
const VALID_VELOCITY_NE: u8 = 1 << 3;
const VALID_VELOCITY_D: u8 = 1 << 4;
const VALID_POSITION_NE: u8 = 1 << 5;
const VALID_POSITION_D: u8 = 1 << 6;
const NAV_STALE_US: u64 = 1_000_000;
const UNKNOWN: f32 = f32::NAN;

fn nav_fresh(now_us: u64) -> Option<NavStat> {
    let s = NAV_STAT.try_read(4)?;
    (s.steps != 0 && now_us.saturating_sub(s.pose.t_us) < NAV_STALE_US).then_some(s)
}

fn valid_or_unknown<const N: usize>(valid: u8, bit: u8, values: [f32; N]) -> [f32; N] {
    if valid & bit == bit { values } else { [UNKNOWN; N] }
}

fn boot_ms(t_us: u64) -> u32 {
    u32::try_from(t_us / 1000).unwrap_or(u32::MAX)
}

pub fn push_attitude_quaternion(now_us: u64, out: &mut mavlink_device::Outgoing<'_>) -> bool {
    let Some(s) = nav_fresh(now_us) else {
        return false;
    };
    let [q1, q2, q3, q4] = valid_or_unknown(s.mb.valid, VALID_TILT, s.pose.attitude_quat);
    let [rollspeed, pitchspeed, yawspeed] = valid_or_unknown(s.mb.valid, VALID_RATES, s.pose.rates_rads);
    out.push(&mavlink_device::dialect::ATTITUDE_QUATERNION_DATA {
        time_boot_ms: boot_ms(s.pose.t_us),
        q1,
        q2,
        q3,
        q4,
        rollspeed,
        pitchspeed,
        yawspeed,
        repr_offset_q: [0.0; 4],
    })
    .is_ok()
}

pub fn push_local_position_ned(now_us: u64, out: &mut mavlink_device::Outgoing<'_>) -> bool {
    let Some(s) = nav_fresh(now_us) else {
        return false;
    };
    let v = s.mb.valid;
    let ([pn, pe, pd], [vn, ve, vd]) = (s.pose.position_m, s.pose.velocity_mps);
    let [x, y] = valid_or_unknown(v, VALID_POSITION_NE, [pn, pe]);
    let [z] = valid_or_unknown(v, VALID_POSITION_D, [pd]);
    let [vx, vy] = valid_or_unknown(v, VALID_VELOCITY_NE, [vn, ve]);
    let [vz] = valid_or_unknown(v, VALID_VELOCITY_D, [vd]);
    out.push(&mavlink_device::dialect::LOCAL_POSITION_NED_DATA {
        time_boot_ms: boot_ms(s.pose.t_us),
        x,
        y,
        z,
        vx,
        vy,
        vz,
    })
    .is_ok()
}

pub fn push_estimator_status(now_us: u64, out: &mut mavlink_device::Outgoing<'_>) -> bool {
    use mavlink_device::dialect::EstimatorStatusFlags as F;
    let Some(s) = nav_fresh(now_us) else {
        return false;
    };
    let v = s.mb.valid;
    let flag = |bits: u8, f: F| if v & bits == bits { f } else { F::empty() };
    let flags = flag(VALID_TILT | VALID_HEADING, F::ESTIMATOR_ATTITUDE)
        | flag(VALID_VELOCITY_NE, F::ESTIMATOR_VELOCITY_HORIZ)
        | flag(VALID_VELOCITY_D, F::ESTIMATOR_VELOCITY_VERT)
        | flag(VALID_POSITION_NE, F::ESTIMATOR_POS_HORIZ_REL)
        | flag(VALID_POSITION_D, F::ESTIMATOR_POS_VERT_ABS);
    let accuracy = |bit: u8, sigma_m: f32| match valid_or_unknown(v, bit, [sigma_m]) {
        [m] if m.is_finite() => m,
        _ => UNKNOWN,
    };
    out.push(&mavlink_device::dialect::ESTIMATOR_STATUS_DATA {
        time_usec: s.pose.t_us,
        vel_ratio: UNKNOWN,
        pos_horiz_ratio: UNKNOWN,
        pos_vert_ratio: UNKNOWN,
        mag_ratio: UNKNOWN,
        hagl_ratio: UNKNOWN,
        tas_ratio: UNKNOWN,
        pos_horiz_accuracy: accuracy(VALID_POSITION_NE, s.pose.sigma_ne_m),
        pos_vert_accuracy: accuracy(VALID_POSITION_D, s.mb.sigma_d_m),
        flags,
    })
    .is_ok()
}

#[derive(Clone, Copy)]
pub struct FlightOut {
    pub t_us: u64,
    pub motors: MotorCommand,
    pub published_us: u32,
    pub edge: bool,
}

const _: () = assert!(core::mem::size_of::<FlightOut>() == 24);

pub static OUT: Seqlock<FlightOut> = Seqlock::new(FlightOut {
    t_us: 0,
    motors: MotorCommand::STOP,
    published_us: 0,
    edge: false,
});

pub static FLIGHT_BARO: TripleBuffer<BaroSample> = TripleBuffer::new(BaroSample {
    reading: BaroReading {
        pressure_pa: 0.0,
        temperature_c: 0.0,
    },
    t_us: 0,
    seq: 0,
});

pub static FLIGHT_MAG: TripleBuffer<MagSample> = TripleBuffer::new(MagSample {
    reading: MagReading {
        field_ut: [0.0; 3],
        temperature_c: 0.0,
    },
    t_us: 0,
    seq: 0,
    expected: None,
});

pub static FLIGHT_GNSS: TripleBuffer<GnssTimed> = TripleBuffer::new(GnssTimed {
    sample: GnssSample {
        reading: GnssReading {
            fix_type: 1,
            lat_e7: None,
            lon_e7: None,
            alt_mm: None,
            speed_mm_s: None,
            course_cdeg: None,
            sats_used: None,
            hdop_x100: None,
            vdop_x100: None,
            time: None,
            date: None,
            lat_std_mm: None,
            lon_std_mm: None,
            alt_std_mm: None,
            vel_ned_mm_s: None,
        },
        t_us: 0,
        seq: 0,
    },
    hold: false,
});

pub static GNSS_RELEASE: Seqlock<ReleaseStats> = Seqlock::new(ReleaseStats::ZERO);

static GNSS_HOLD: static_cell::ConstStaticCell<Release> = static_cell::ConstStaticCell::new(Release::new());

pub static FLIGHT_SPEED_XY_MPS: TripleBuffer<f32> = TripleBuffer::new(Tuning::DEFAULT.pilot_speed_xy_mps);

static SPEED_WRITER: Mutex<CriticalSectionRawMutex, RefCell<Option<TripleWriter<'static, f32>>>> =
    Mutex::new(RefCell::new(None));

pub fn init_speed() {
    let Some(writer) = FLIGHT_SPEED_XY_MPS.take_writer() else {
        defmt::panic!("[FAIL] PILOT_SPEED_XY writer taken twice");
    };
    SPEED_WRITER.lock(|w| *w.borrow_mut() = Some(writer));
    push_speed("boot");
}

pub fn push_speed(why: &str) {
    let value = crate::store::with(|p| match p.get_named(fw_settings::flight::SPEED_XY) {
        Some(mavlink_device::ParamValue::F32(v)) => Some(v),
        _ => None,
    })
    .flatten()
    .unwrap_or(Tuning::DEFAULT.pilot_speed_xy_mps);
    SPEED_WRITER.lock(|w| {
        if let Some(writer) = w.borrow_mut().as_mut() {
            writer.write(value);
        }
    });
    defmt::info!(
        "[INFO] PILOT_SPEED_XY {=f32} m/s pushed to the flight core ({=str}); it takes effect at the next arming",
        value,
        why
    );
}

pub static FLIGHT_NOTCH: TripleBuffer<i32> = TripleBuffer::new(NOTCH_POLES_DEFAULT);

const NOTCH_POLES_DEFAULT: i32 = fw_flight::step::NOTCH_POLES_DEFAULT;

static NOTCH_WRITER: Mutex<CriticalSectionRawMutex, RefCell<Option<TripleWriter<'static, i32>>>> =
    Mutex::new(RefCell::new(None));

pub fn init_notch() {
    let Some(writer) = FLIGHT_NOTCH.take_writer() else {
        defmt::panic!("[FAIL] MOT_POLES writer taken twice");
    };
    NOTCH_WRITER.lock(|w| *w.borrow_mut() = Some(writer));
    push_notch("boot");
}

pub fn push_notch(why: &str) {
    let poles = crate::store::with(|p| match p.get_named(fw_settings::esc::POLES) {
        Some(mavlink_device::ParamValue::I32(v)) => Some(v),
        _ => None,
    })
    .flatten()
    .unwrap_or(NOTCH_POLES_DEFAULT);
    NOTCH_WRITER.lock(|w| {
        if let Some(writer) = w.borrow_mut().as_mut() {
            writer.write(poles);
        }
    });
    defmt::info!(
        "[INFO] MOT_POLES {=i32} pushed to the flight core ({=str}); it takes effect at the next arming",
        poles,
        why
    );
}

pub static FLIGHT_GAINS: TripleBuffer<Gains> = TripleBuffer::new(Gains::of(&Tuning::DEFAULT));

static GAINS_REFUSED: AtomicU32 = AtomicU32::new(0);

static GAINS_REFUSED_SEEN: AtomicU32 = AtomicU32::new(0);

pub static GAINS_RATIO_TEXT: AtomicU32 = AtomicU32::new(0);

const GAINS_RATIO_QUIET_US: u64 = 2_000_000;

pub fn gains_ratio_text(seen: &mut u32) {
    let word = GAINS_RATIO_TEXT.load(Ordering::Acquire);
    if word != *seen {
        *seen = word;
        crate::text(
            mavlink_device::dialect::MavSeverity::MAV_SEVERITY_WARNING,
            "gains refused: ratio rule, set in force kept",
        );
    }
}

static GAINS_WRITER: Mutex<CriticalSectionRawMutex, RefCell<Option<TripleWriter<'static, Gains>>>> =
    Mutex::new(RefCell::new(None));

pub fn init_gains() {
    let Some(writer) = FLIGHT_GAINS.take_writer() else {
        defmt::panic!("[FAIL] ATC_* gains writer taken twice");
    };
    GAINS_WRITER.lock(|w| *w.borrow_mut() = Some(writer));
    push_gains("boot");
}

pub fn push_gains(why: &str) {
    let defaults = Gains::of(&Tuning::DEFAULT);
    let value = crate::store::with(|p| {
        let mut g = defaults;
        for (v, name) in g.values_any.iter_mut().zip(GAIN_NAMES) {
            if let Some(mavlink_device::ParamValue::F32(x)) = p.get_named(name) {
                *v = x;
            }
        }
        g
    })
    .unwrap_or(defaults);
    GAINS_WRITER.lock(|w| {
        if let Some(writer) = w.borrow_mut().as_mut() {
            writer.write(value);
        }
    });
    let changed = value.values_any.iter().zip(defaults.values_any.iter()).filter(|(a, b)| a.to_bits() != b.to_bits()).count();
    defmt::info!(
        "[INFO] ATC_* gains: {=usize} of {=usize} differ from the compiled defaults, pushed to the flight core ({=str}); they take effect at the next arming",
        changed,
        GAIN_COUNT,
        why
    );
}

pub static FLIGHT_EXC: TripleBuffer<ExcSettings> = TripleBuffer::new(ExcSettings::OFF);

pub static EXC_EVENT: [AtomicU32; 3] = [AtomicU32::new(0), AtomicU32::new(0), AtomicU32::new(0)];

static EXC_WRITER: Mutex<CriticalSectionRawMutex, RefCell<Option<TripleWriter<'static, ExcSettings>>>> =
    Mutex::new(RefCell::new(None));

pub fn init_exc() {
    let Some(writer) = FLIGHT_EXC.take_writer() else {
        defmt::panic!("[FAIL] EXC_* writer taken twice");
    };
    EXC_WRITER.lock(|w| *w.borrow_mut() = Some(writer));
    push_exc("boot");
}

pub fn push_exc(why: &str) {
    let off = ExcSettings::OFF;
    let value = crate::store::with(|p| {
        let small = |name, default: u8| match p.get_named(name) {
            Some(mavlink_device::ParamValue::I32(v)) => u8::try_from(v).unwrap_or(u8::MAX),
            _ => default,
        };
        ExcSettings {
            axis: small(fw_settings::flight::EXC_AXIS, off.axis),
            wave: small(fw_settings::flight::EXC_WAVE, off.wave),
            scale_frac: match p.get_named(fw_settings::flight::EXC_SCALE) {
                Some(mavlink_device::ParamValue::F32(x)) => x,
                _ => off.scale_frac,
            },
        }
    })
    .unwrap_or(off);
    EXC_WRITER.lock(|w| {
        if let Some(writer) = w.borrow_mut().as_mut() {
            writer.write(value);
        }
    });
    defmt::info!(
        "[INFO] EXC_AXIS {=u8} EXC_WAVE {=u8} EXC_SCALE {=f32} pushed to the flight core ({=str}); in range {=bool}; they take effect at the next arming",
        value.axis,
        value.wave,
        value.scale_frac,
        why,
        value.in_range()
    );
}

fn exc_event(i: usize, a: u8, b: u8, c: u8) {
    if let Some(cell) = EXC_EVENT.get(i) {
        let count = (cell.load(Ordering::Relaxed) >> 24).wrapping_add(1);
        cell.store(count << 24 | u32::from(a) << 16 | u32::from(b) << 8 | u32::from(c), Ordering::Release);
    }
}

pub fn exc_texts(seen: &mut [u32; 3]) {
    use mavlink_device::dialect::MavSeverity;
    for (i, (cell, last)) in EXC_EVENT.iter().zip(seen.iter_mut()).enumerate() {
        let word = cell.load(Ordering::Acquire);
        if word == *last {
            continue;
        }
        *last = word;
        let [_, a, b, c] = word.to_be_bytes();
        let (text, severity) = if i == 0 {
            let s = ExcSettings { axis: a, wave: b, scale_frac: f32::from(c) / 100.0 };
            (excite::arming_text(s), MavSeverity::MAV_SEVERITY_NOTICE)
        } else if b <= excite::ST_COMPLETED {
            (excite::text(a, b), MavSeverity::MAV_SEVERITY_INFO)
        } else {
            (excite::text(a, b), MavSeverity::MAV_SEVERITY_WARNING)
        };
        if i == 1 {
            crate::led::event(true);
        } else if b >= excite::ST_REFUSED_OFF {
            crate::led::event(false);
        }
        let n = text.iter().position(|&c| c == 0).unwrap_or(text.len());
        if let Ok(line) = core::str::from_utf8(text.get(..n).unwrap_or_default()) {
            crate::text(severity, line);
        }
    }
}

pub type GdnSet = GdnTargets;

const GDN_OFF: GdnSet = GdnTargets {
    count: 0,
    radius_m: 2.0,
    targets: [(0, 0); GDN_TARGETS],
    alts_m: [0.0; GDN_TARGETS],
    return_m: 0.0,
    plan_id: 0,
    heights_ok: false,
    alt_max_m: fw_core::mission::ALT_MAX_DEFAULT_M,
};

const _: () = assert!(GDN_OFF.radius_m == fw_flight::step::MISSION_OFF.radius_m);

pub static FLIGHT_GDN: TripleBuffer<GdnSet> = TripleBuffer::new(GDN_OFF);

static GDN_WRITER: Mutex<CriticalSectionRawMutex, RefCell<Option<TripleWriter<'static, GdnSet>>>> =
    Mutex::new(RefCell::new(None));

pub fn init_gdn() {
    let Some(writer) = FLIGHT_GDN.take_writer() else {
        defmt::panic!("[FAIL] GDN writer taken twice");
    };
    GDN_WRITER.lock(|w| *w.borrow_mut() = Some(writer));
    push_gdn("boot");
}

pub fn push_gdn(why: &str) {
    use fw_settings::flight::{GDN_ALT_MAX, GDN_ALT_MIN, GDN_RADIUS};
    let (radius, limits) = crate::store::with(|p| {
        let float = |name| match p.get_named(name) {
            Some(mavlink_device::ParamValue::F32(v)) => v,
            _ => f32::NAN,
        };
        let radius = match p.get_named(GDN_RADIUS) {
            Some(mavlink_device::ParamValue::F32(v)) => v,
            _ => GDN_OFF.radius_m,
        };
        (radius, (float(GDN_ALT_MIN), float(GDN_ALT_MAX)))
    })
    .unwrap_or((GDN_OFF.radius_m, (f32::NAN, f32::NAN)));
    let (items, items_len, changes, plan_id) = crate::mission::committed();
    let value = select_targets(radius, items.get(..items_len).unwrap_or(&[]), plan_id, limits);
    crate::mission::note_pushed(changes);
    GDN_WRITER.lock(|w| {
        if let Some(writer) = w.borrow_mut().as_mut() {
            writer.write(value);
        }
    });
    defmt::info!(
        "[INFO] mission: {=u8} targets, GDN_RADIUS {=f32} m pushed to the flight core ({=str})",
        value.count,
        value.radius_m,
        why
    );
}

pub static FLIGHT_HOVER: TripleBuffer<HoverSettings> = TripleBuffer::new(HoverSettings::DEFAULT);

static HOVER_WRITER: Mutex<CriticalSectionRawMutex, RefCell<Option<TripleWriter<'static, HoverSettings>>>> =
    Mutex::new(RefCell::new(None));

pub fn init_hover() {
    let Some(writer) = FLIGHT_HOVER.take_writer() else {
        defmt::panic!("[FAIL] HOV_* writer taken twice");
    };
    HOVER_WRITER.lock(|w| *w.borrow_mut() = Some(writer));
    push_hover("boot");
}

pub fn hover_values() -> Option<fw_settings::hover::Values> {
    use mavlink_device::ParamStore;
    crate::store::with(|p| core::array::from_fn(|k| p.get((fw_settings::hover::AT + k) as u16)))
}

fn hover_write(writes: &[(usize, mavlink_device::ParamValue)]) -> bool {
    use mavlink_device::ParamStore;
    crate::store::with(|p| {
        let mut ok = true;
        for &(k, v) in writes {
            ok &= p.set((fw_settings::hover::AT + k) as u16, v).is_ok();
        }
        ok
    })
    .unwrap_or(false)
}

pub fn push_hover(why: &str) {
    let (s, note) = match hover_values() {
        Some(values) => fw_settings::hover::settings(&values),
        None => (HoverSettings::DEFAULT, Some("store not ready, the default reference")),
    };
    HOVER_WRITER.lock(|w| {
        if let Some(writer) = w.borrow_mut().as_mut() {
            writer.write(s);
        }
    });
    defmt::info!(
        "[INFO] HOVREF {=f32} N, level {=u16} ({=str}), HOV_LEARN {=bool}, bounds {=f32}..{=f32} N, PILOT_THR_MAX_G {=f32} pushed to the flight core ({=str}); it takes effect disarmed",
        s.ref_n,
        fw_flight::hover_ref::hover_level(s.ref_n),
        s.source.text(),
        s.learn,
        s.min_n,
        s.max_n,
        s.pilot_thrust_max_g,
        why
    );
    if let Some(note) = note {
        defmt::warn!("[INFO] HOVREF: {=str}", note);
        if why == "boot" {
            crate::text_fmt(mavlink_device::dialect::MavSeverity::MAV_SEVERITY_WARNING, format_args!("HOVREF {}", note));
        }
    }
}

pub static HOVER_ADOPTED: Seqlock<Option<(u32, Adoption)>> = Seqlock::new(None);

static HOVER_SEEN: AtomicU32 = AtomicU32::new(0);

static HOVER_SAVE: AtomicBool = AtomicBool::new(false);

static HOVER_TRIES: AtomicU32 = AtomicU32::new(0);

const HOVER_TRIES_MAX: u32 = 3;

fn armed_core0() -> bool {
    crate::esc::flight_spin() || crate::settings::HANDSHAKE.armed() || crate::actions::motor_spin()
}

pub fn announce_identity() {
    if !armed_core0() {
        crate::text(mavlink_device::dialect::MavSeverity::MAV_SEVERITY_INFO, identity().as_str());
    }
}

pub fn hover_poll() {
    use mavlink_device::dialect::MavSeverity;
    let Some(Some((n, a))) = HOVER_ADOPTED.try_read(4) else {
        return;
    };
    if n == HOVER_SEEN.swap(n, Ordering::Relaxed) {
        return;
    }
    defmt::info!(
        "[INFO] HOVREF learned: {=f32} -> {=f32} N, level {=u16}, {=f32} s of gated hover {=f32} m above arming",
        a.old_n,
        a.new_n,
        a.new_level,
        a.accumulated_s,
        a.mean_height_m
    );
    let tenths = (a.new_n * 10.0 + 0.5) as u32;
    crate::text_fmt(
        MavSeverity::MAV_SEVERITY_INFO,
        format_args!("HOVREF {}.{} N (lvl {}) learned", tenths / 10, tenths % 10, a.new_level),
    );
    match hover_write(&fw_settings::hover::adopted(a.new_n)) {
        true => {
            HOVER_TRIES.store(0, Ordering::Relaxed);
            HOVER_SAVE.store(true, Ordering::Relaxed);
            push_hover("learned");
            hover_retry();
        }
        false => {
            defmt::warn!("[INFO] HOVREF learned value not stored in the parameters; in force until reboot");
            crate::text(MavSeverity::MAV_SEVERITY_WARNING, "HOVREF not stored: in force until reboot");
        }
    }
}

pub fn hover_retry() {
    if fw_settings::hover::save_due(HOVER_SAVE.load(Ordering::Relaxed), armed_core0(), false) {
        crate::actions::wake_saver();
    }
}

pub fn hover_save_due(busy: bool) -> bool {
    fw_settings::hover::save_due(HOVER_SAVE.load(Ordering::Relaxed), armed_core0(), busy)
}

pub fn hover_save() {
    use mavlink_device::dialect::MavSeverity;
    if armed_core0() {
        return;
    }
    match crate::settings::save() {
        Ok(_) => {
            HOVER_SAVE.store(false, Ordering::Relaxed);
            defmt::info!("[INFO] HOVREF learned value saved");
            crate::text(MavSeverity::MAV_SEVERITY_INFO, "HOVREF saved");
        }
        Err(why) if !fw_settings::hover::counts_as_try(why) => {
            defmt::info!("[INFO] HOVREF save refused ({=str}), not a try; it waits for disarmed", why);
        }
        Err(why) => {
            let tries = HOVER_TRIES.fetch_add(1, Ordering::Relaxed) + 1;
            defmt::warn!("[INFO] HOVREF save failed ({=str}), try {=u32} of {=u32}", why, tries, HOVER_TRIES_MAX);
            if tries >= HOVER_TRIES_MAX {
                HOVER_SAVE.store(false, Ordering::Relaxed);
                crate::text_fmt(
                    MavSeverity::MAV_SEVERITY_WARNING,
                    format_args!("HOVREF not saved: {}; in force until reboot", why),
                );
            }
        }
    }
}

pub static REFUSAL_TEXT: [AtomicU32; 2] = [AtomicU32::new(0), AtomicU32::new(0)];

pub fn refusal_texts(seen: &mut [u32; 2]) {
    use fw_flight::hands_off::Refusal;
    const ALL: [Refusal; 9] = [
        Refusal::NoHeight,
        Refusal::NoHeading,
        Refusal::NoPosition,
        Refusal::NotAirborne,
        Refusal::Tier,
        Refusal::Track,
        Refusal::BattCrit,
        Refusal::LinkLost,
        Refusal::ArmOff,
    ];
    for (kind, (cell, last)) in REFUSAL_TEXT.iter().zip(seen.iter_mut()).enumerate() {
        let word = cell.load(Ordering::Acquire);
        if word == *last {
            continue;
        }
        *last = word;
        if let Some(&r) = ALL.iter().find(|r| **r as u32 == word & 0xFF) {
            let text = fw_flight::step::refusal_msg(kind == 1, r);
            let n = text.iter().position(|&c| c == 0).unwrap_or(text.len());
            if let Ok(line) = core::str::from_utf8(text.get(..n).unwrap_or_default()) {
                crate::text(mavlink_device::dialect::MavSeverity::MAV_SEVERITY_WARNING, line);
            }
        }
    }
}

pub const LOG_BYTES: usize = 16384;
pub static LOG: LogRing<LOG_BYTES> = LogRing::new();

const BLOCK: usize = dflog::IMU.length as usize
    + dflog::NAV.length as usize
    + dflog::SETP.length as usize
    + dflog::DMD.length as usize
    + dflog::MOT.length as usize
    + dflog::PIDT.length as usize
    + dflog::NTCH.length as usize;
const _: () = assert!(BLOCK <= fw_core::xcore::PUSH_WITH_MAX);

pub struct Stepper {
    flight: BoardFlight,
    out: SeqlockWriter<'static, FlightOut>,
    rc: TripleReader<'static, RcSample>,
    baro: TripleReader<'static, BaroSample>,
    mag: TripleReader<'static, MagSample>,
    gnss: TripleReader<'static, GnssTimed>,
    gnss_release: &'static mut Release,
    gnss_stat: SeqlockWriter<'static, ReleaseStats>,
    speed: TripleReader<'static, f32>,
    notch: TripleReader<'static, i32>,
    gdn: TripleReader<'static, GdnSet>,
    gains: TripleReader<'static, Gains>,
    hover: TripleReader<'static, HoverSettings>,
    exc: TripleReader<'static, ExcSettings>,
    exc_running: bool,
    gains_since_us: u64,
    gains_told: bool,
    hover_adopted: SeqlockWriter<'static, Option<(u32, Adoption)>>,
    hover_count: u32,
    station: crate::station::Core1,
    log: LogProducer<'static, LOG_BYTES>,
    step: u32,
    esc_since_us: u64,
    predicts: [u32; 2],
    #[cfg(not(any(feature = "est-mahony", feature = "est-eskf1", feature = "est-eskf2", feature = "est-ekf1", feature = "est-ekf2", feature = "est-ukf2", feature = "est-mahony-baro")))]
    corrected: u32,
    #[cfg(feature = "est-mahony-baro")]
    baro_seen: [u32; 3],
    stat: SeqlockWriter<'static, NavStat>,
    mode_log: ModeLog,
    ho_logged: Option<fw_flight::hands_off::State>,
    wp_logged: Option<u8>,
    k_logged: bool,
    plan_logged: Option<(Option<u32>, u8)>,
    refusal_text: [RefusalText; 2],
    was_armed: bool,
    exchange_first: bool,
}

pub struct Stepped {
    out: StepOut,
    esc: Option<(u64, fw_flight::esc::LogFields, u16)>,
    report: RcSample,
    fresh: bool,
    answered: Option<(fw_flight::hands_off::Command, Option<fw_flight::hands_off::CommandResult>)>,
}

impl Stepper {
    pub fn new(
        rc: Option<TripleReader<'static, RcSample>>,
        steer: Option<&'static mut BoardEst>,
        period_us: u32,
        rate_p_lpf_hz: f32,
        exchange_first: bool,
    ) -> Option<Self> {
        let tuning = Tuning { rate_p_lpf_hz, ..Tuning::DEFAULT };
        #[cfg(not(feature = "lab-ctl"))]
        let flight = Flight::new(
            Timed(steer?),
            Timed(CascadedPid::new(&tuning, 1_000_000.0 / period_us.max(1) as f32, HoverSettings::DEFAULT.ref_n)),
            Timed(CardAllocator::new()),
            &Tuning::DEFAULT,
            &crate::settings::HANDSHAKE,
            HoverSettings::DEFAULT.ref_n,
        );
        #[cfg(feature = "lab-ctl")]
        let flight = Flight::new(
            Timed(steer?),
            Timed(LabController(CtlContract::new(
                &tuning,
                1_000_000.0 / period_us.max(1) as f32,
                HoverSettings::DEFAULT.ref_n,
                #[cfg(not(feature = "ctl-ltvmpc"))]
                BoardLaw::new(),
                #[cfg(feature = "ctl-ltvmpc")]
                BoardLaw::new(LTV_WORK.try_take()?),
            ),
            #[cfg(feature = "ctl-plantest")]
            crate::lab_link::core1()?)),
            Timed(CardAllocator::new()),
            &Tuning::DEFAULT,
            &crate::settings::HANDSHAKE,
            HoverSettings::DEFAULT.ref_n,
        );
        Some(Self {
            flight,
            out: OUT.take_writer()?,
            rc: rc?,
            baro: FLIGHT_BARO.take_reader()?,
            mag: FLIGHT_MAG.take_reader()?,
            gnss: FLIGHT_GNSS.take_reader()?,
            gnss_release: GNSS_HOLD.try_take()?,
            gnss_stat: GNSS_RELEASE.take_writer()?,
            speed: FLIGHT_SPEED_XY_MPS.take_reader()?,
            notch: FLIGHT_NOTCH.take_reader()?,
            gdn: FLIGHT_GDN.take_reader()?,
            gains: FLIGHT_GAINS.take_reader()?,
            hover: FLIGHT_HOVER.take_reader()?,
            exc: FLIGHT_EXC.take_reader()?,
            exc_running: false,
            gains_since_us: 0,
            gains_told: false,
            hover_adopted: HOVER_ADOPTED.take_writer()?,
            hover_count: 0,
            station: crate::station::Core1::new()?,
            log: LOG.take_producer()?,
            step: 0,
            esc_since_us: 0,
            predicts: [0; 2],
            #[cfg(not(any(feature = "est-mahony", feature = "est-eskf1", feature = "est-eskf2", feature = "est-ekf1", feature = "est-ekf2", feature = "est-ukf2", feature = "est-mahony-baro")))]
            corrected: 0,
            #[cfg(feature = "est-mahony-baro")]
            baro_seen: [0; 3],
            stat: NAV_STAT.take_writer()?,
            mode_log: ModeLog::new(),
            ho_logged: None,
            wp_logged: None,
            k_logged: false,
            plan_logged: None,
            refusal_text: [RefusalText::new(); 2],
            was_armed: false,
            exchange_first,
        })
    }

    #[cfg(feature = "est-mahony")]
    fn log_nav(&mut self, out: &StepOut) {
        const NKF: usize = dflog::NKF1.length as usize + dflog::NKF2.length as usize;
        let p0 = (out.nav.t_us / Tuning::DEFAULT.nav_predict_us) as u32;
        if p0 != self.predicts[0] {
            self.predicts[0] = p0;
            if out.armed || p0.is_multiple_of(8) {
                self.log.push_with(NKF, |b| encode_nkf(b, 0, &out.nav, [0.0; 3], [0.0; 3]));
            }
        }
        if self.step.is_multiple_of(64) {
            self.stat.write(NavStat {
                steps: self.step,
                mb: EstStat::of(&out.nav),
                pose: NavPose::of(&out.nav),
                ..NavStat::default()
            });
        }
    }

    #[cfg(feature = "est-ekf1")]
    fn log_nav(&mut self, out: &StepOut) {
        const NKF: usize = dflog::NKF1.length as usize + dflog::NKF2.length as usize;
        let ekf = self.flight.estimator().inner();
        let bg = ekf.gyro_bias_rads();
        let p0 = (out.nav.t_us / Tuning::DEFAULT.nav_predict_us) as u32;
        if p0 != self.predicts[0] {
            self.predicts[0] = p0;
            if out.armed || p0.is_multiple_of(8) {
                self.log.push_with(NKF, |b| encode_nkf(b, 0, &out.nav, bg, [0.0; 3]));
            }
        }
        if self.step.is_multiple_of(64) {
            self.stat.write(NavStat {
                steps: self.step,
                mb: EstStat::of(&out.nav),
                pose: NavPose::of(&out.nav),
                tilt_aligned: ekf.tilt_aligned(),
                ..NavStat::default()
            });
        }
    }

    #[cfg(feature = "est-ekf2")]
    fn log_nav(&mut self, out: &StepOut) {
        const NKF: usize = dflog::NKF1.length as usize + dflog::NKF2.length as usize;
        let ekf = self.flight.estimator().inner();
        let bg = ekf.gyro_bias_rads();
        let ba = [0.0, 0.0, ekf.accel_z_bias_mps2()];
        let p0 = (out.nav.t_us / Tuning::DEFAULT.nav_predict_us) as u32;
        if p0 != self.predicts[0] {
            self.predicts[0] = p0;
            if out.armed || p0.is_multiple_of(8) {
                self.log.push_with(NKF, |b| encode_nkf(b, 0, &out.nav, bg, ba));
            }
        }
        if self.step.is_multiple_of(64) {
            let k = ekf.stats();
            self.stat.write(NavStat {
                steps: self.step,
                mb: EstStat::of(&out.nav),
                pose: NavPose::of(&out.nav),
                mb_baro: [k.baro_fused, k.baro_gated, k.height_resets],
                tilt_aligned: ekf.tilt_aligned(),
                ..NavStat::default()
            });
        }
    }

    #[cfg(feature = "est-ukf2")]
    fn log_nav(&mut self, out: &StepOut) {
        const NKF: usize = dflog::NKF1.length as usize + dflog::NKF2.length as usize;
        let ukf = self.flight.estimator().inner();
        let bg = ukf.gyro_bias_rads();
        let ba = [0.0, 0.0, ukf.accel_z_bias_mps2()];
        let p0 = (out.nav.t_us / Tuning::DEFAULT.nav_predict_us) as u32;
        if p0 != self.predicts[0] {
            self.predicts[0] = p0;
            if out.armed || p0.is_multiple_of(8) {
                self.log.push_with(NKF, |b| encode_nkf(b, 0, &out.nav, bg, ba));
            }
        }
        if self.step.is_multiple_of(64) {
            let k = ukf.stats();
            self.stat.write(NavStat {
                steps: self.step,
                mb: EstStat::of(&out.nav),
                pose: NavPose::of(&out.nav),
                mb_baro: [k.baro_fused, k.baro_gated, k.height_resets],
                tilt_aligned: ukf.tilt_aligned(),
                ..NavStat::default()
            });
        }
    }

    #[cfg(feature = "est-mahony-baro")]
    fn log_nav(&mut self, out: &StepOut) {
        const NKF: usize = dflog::NKF1.length as usize + dflog::NKF2.length as usize;
        let vert = self.flight.estimator().vert();
        let p0 = (out.nav.t_us / Tuning::DEFAULT.nav_predict_us) as u32;
        if p0 != self.predicts[0] {
            self.predicts[0] = p0;
            if out.armed || p0.is_multiple_of(8) {
                let ba = [0.0, 0.0, vert.bias_d_mps2()];
                self.log.push_with(NKF, |b| encode_nkf(b, 0, &out.nav, [0.0; 3], ba));
            }
        }
        let seen = [vert.fused(), vert.rejected(), vert.resets()];
        if seen[0] != self.baro_seen[0] || seen[1] != self.baro_seen[1] {
            let src = if seen[2] != self.baro_seen[2] { code::HEIGHT_RESET } else { code::BARO };
            let ok = if seen[1] != self.baro_seen[1] && seen[2] == self.baro_seen[2] { code::GATED } else { code::FUSED };
            self.baro_seen = seen;
            let inn = vert.last_baro();
            let t_us = out.nav.t_us;
            self.log.push_with(dflog::NKI.length.into(), |b| {
                dflog::encode_nki(b, t_us, 0, src, inn.inn_meas, inn.var_meas2, ok)
            });
        }
        if self.step.is_multiple_of(64) {
            self.stat.write(NavStat {
                steps: self.step,
                mb: EstStat::of(&out.nav),
                pose: NavPose::of(&out.nav),
                mb_baro: seen,
                ..NavStat::default()
            });
        }
    }

    #[cfg(any(feature = "est-eskf1", feature = "est-eskf2"))]
    fn log_nav(&mut self, out: &StepOut) {
        const NKF: usize = dflog::NKF1.length as usize + dflog::NKF2.length as usize;
        let eskf: &BoardEst = self.flight.estimator();
        let p0 = eskf.stats().predicts;
        if p0 != self.predicts[0] {
            self.predicts[0] = p0;
            if out.armed || p0.is_multiple_of(8) {
                let Biases { bg_rads: bg, ba_mps2: ba } = eskf.biases();
                self.log.push_with(NKF, |b| encode_nkf(b, 0, &out.nav, bg, ba));
            }
        }
        for ev in eskf.events() {
            self.log.push_with(dflog::NKI.length.into(), |b| {
                dflog::encode_nki(b, ev.t_us, 0, ev.src, ev.inn_meas, ev.var_meas2, ev.ok)
            });
        }
        if self.step.is_multiple_of(64) {
            let k = eskf.stats();
            self.stat.write(NavStat {
                steps: self.step,
                mb: EstStat::of(&out.nav),
                pose: NavPose::of(&out.nav),
                mb_baro: [k.baro_fused, k.baro_gated, k.height_resets],
                tilt_aligned: eskf.tilt_aligned(),
                yaw_aligned: eskf.yaw_aligned(),
                ek_stats: *k,
                ..NavStat::default()
            });
        }
    }

    #[cfg(not(any(feature = "est-mahony", feature = "est-eskf1", feature = "est-eskf2", feature = "est-ekf1", feature = "est-ekf2", feature = "est-ukf2", feature = "est-mahony-baro")))]
    fn log_nav(&mut self, out: &StepOut) {
        const NKF: usize = dflog::NKF1.length as usize + dflog::NKF2.length as usize;
        let armed = out.armed;
        let mix: &BoardEst = self.flight.estimator();
        let core = mix.steer().core();
        let vert = mix.vert();
        let p0 = core.stats().predicts;
        if p0 != self.predicts[0] {
            self.predicts[0] = p0;
            if armed || p0 % 8 == 0 {
                let Biases { bg_rads: bg, ba_mps2: ba } = core.biases();
                self.log.push_with(NKF, |b| encode_nkf(b, 0, &out.nav, bg, ba));
                if let Some(t_us) = core.horizon_us() {
                    let NominalState { q_quat: q, v_mps: v, p_m: p } = core.nominal();
                    let valid = core_valid(core);
                    self.log.push_with(dflog::NKF1.length.into(), |b| {
                        dflog::encode_nkf1(b, t_us, 2, q, v, p, valid)
                    });
                }
            }
        }
        for ev in core.events() {
            self.log.push_with(dflog::NKI.length.into(), |b| {
                dflog::encode_nki(b, ev.t_us, 0, ev.src, ev.inn_meas, ev.var_meas2, ev.ok)
            });
        }
        let c = mix.steer().corrected();
        if c != self.corrected {
            self.corrected = c;
            if c.is_multiple_of(20) {
                let tr = mix.steer().tracking();
                let t_us = out.nav.t_us;
                self.log.push_with(dflog::NKI.length.into(), |b| {
                    dflog::encode_nki(b, t_us, 0, 10, tr.att_rad, tr.vel_mps, 1)
                });
                self.log.push_with(dflog::NKI.length.into(), |b| {
                    dflog::encode_nki(b, t_us, 0, 11, tr.pos_m, tr.t_d_s, 1)
                });
            }
        }
        if let Some(nav) = mix.vert_nav() {
            let p1 = vert.stats().predicts;
            if p1 != self.predicts[1] {
                self.predicts[1] = p1;
                if armed || p1 % 8 == 0 {
                    let Biases { bg_rads: bg, ba_mps2: ba } = vert.biases();
                    self.log.push_with(NKF, |b| encode_nkf(b, 1, nav, bg, ba));
                }
            }
            for ev in vert.events() {
                self.log.push_with(dflog::NKI.length.into(), |b| {
                    dflog::encode_nki(b, ev.t_us, 1, ev.src, ev.inn_meas, ev.var_meas2, ev.ok)
                });
            }
        }
        if self.step.is_multiple_of(64) {
            self.stat.write(NavStat {
                steps: self.step,
                mb: EstStat::of(&out.nav),
                pose: NavPose::of(&out.nav),
                mb_baro: [vert.stats().baro_fused, vert.stats().baro_gated, vert.stats().height_resets],
                shadow: true,
                tilt_aligned: core.tilt_aligned(),
                yaw_aligned: core.yaw_aligned(),
                ek: EstStat::of_core(core),
                ek_stats: *core.stats(),
            });
        }
    }
}

impl Stepper {
    fn push_msg(&mut self, t_us: u64, text: &[u8]) -> bool {
        self.log.push_with(dflog::MSG.length.into(), |b| dflog::encode_msg(b, t_us, text))
    }
}

impl SampleSink for Stepper {
    type Stepped = Stepped;

    fn sample(&mut self, sample: &ImuSample, stamp: Stamp) -> Stepped {
        let begun_us = crate::now_us();
        if stamp.source == StampSource::Edge {
            step_profile::note(step_profile::EDGE, sample.t_us, begun_us);
        }
        let (report, fresh) = self.rc.read();
        let (baro, baro_fresh) = self.baro.read();
        let (mag, mag_fresh) = self.mag.read();
        let (gnss, gnss_fresh) = self.gnss.read();
        let gnss = self.gnss_release.step(gnss_fresh.then_some(gnss), sample.t_us);
        if gnss.is_some() {
            self.gnss_stat.write(self.gnss_release.stats());
        }
        let (speed, speed_fresh) = self.speed.read();
        if speed_fresh {
            self.flight.set_pilot_speed_xy(speed);
        }
        let (notch, notch_fresh) = self.notch.read();
        if notch_fresh {
            self.flight.set_notch(notch);
        }
        let (gains, gains_fresh) = self.gains.read();
        if gains_fresh {
            self.gains_since_us = sample.t_us;
            self.gains_told = false;
            if !self.flight.set_gains(gains) {
                GAINS_REFUSED.fetch_add(1, Ordering::Relaxed);
            }
        }
        let (gdn, gdn_fresh) = self.gdn.read();
        if gdn_fresh {
            self.flight.set_mission(gdn);
        }
        let (hover, hover_fresh) = self.hover.read();
        if hover_fresh {
            self.flight.set_hover_settings(hover);
        }
        let (exc, exc_fresh) = self.exc.read();
        if exc_fresh {
            self.flight.set_excitation(exc);
        }
        let esc = crate::esc::ESC.try_read(1);
        let erpm = esc.map_or([None; LINES], |s| s.lines.map(|l| l.erpm));
        let command = crate::station::before_step(&mut self.station, &mut self.flight);
        self.flight.set_battery_cell(crate::batt_fs::CELL.load(Ordering::Relaxed));
        let inputs = FlightInputs {
            sensors: Sensors {
                imu1: *sample,
                imu2: None,
                baro: baro_fresh.then_some(baro),
                mag: mag_fresh.then_some(mag),
                gnss,
                external: None,
            },
            rc: fresh.then_some(report),
            erpm,
        };
        let stepping_us = crate::now_us();
        step_profile::note(step_profile::INPUTS, begun_us, stepping_us);
        let out = self.flight.step(&inputs);
        let stepped_us = crate::now_us();
        step_profile::note(step_profile::STEP, stepping_us, stepped_us);
        let answered = crate::station::after_step(&mut self.flight, command);
        self.out.write(FlightOut {
            t_us: out.t_us,
            motors: out.motors,
            published_us: crate::now_us() as u32,
            edge: stamp.source == StampSource::Edge,
        });
        let published_us = crate::now_us();
        step_profile::note(step_profile::PUBLISH, stepped_us, published_us);
        crate::batt_fs::DESCENT.store(self.flight.batt_descent() as u8, Ordering::Relaxed);
        let esc = esc
            .filter(|status| status.exchanges > 0)
            .map(|status| (status.last_exchange_us, log_fields(&status, self.esc_since_us), status.step_delay_us));
        Stepped { out, esc, report, fresh, answered }
    }

    fn yields_before_log(&self) -> bool {
        self.exchange_first
    }

    fn log(&mut self, sample: &ImuSample, stamp: Stamp, stepped: Stepped) {
        let logging_us = crate::now_us();
        let Stepped { out, esc, report, fresh, answered } = stepped;
        let due = log_due(self.step, out.armed);
        self.step = self.step.wrapping_add(1);
        if due.imu {
            let r = &sample.reading;
            let len = if due.block { BLOCK } else { dflog::IMU.length as usize };
            self.log.push_with(len, |b| {
                let n = dflog::encode_imu(
                    b,
                    sample.t_us,
                    0,
                    r.gyro_rads,
                    r.accel_mps2,
                    r.temperature_c,
                    stamp.source as u8,
                    stamp.edge_minus_wake_us,
                );
                if due.block {
                    n + encode_step(&out, b.get_mut(n..).unwrap_or_default())
                } else {
                    n
                }
            });
        }
        if self.mode_log.pending(&out)
            && self
                .log
                .push_with(dflog::MODE.length.into(), |b| encode_mode(&out, b))
        {
            self.mode_log.done(&out);
        }
        let ho = self.flight.hands_off_state();
        let reason = self.flight.hands_off_reason();
        if self.ho_logged != Some(ho)
            && self.push_msg(out.t_us, &fw_flight::step::hands_off_reason_msg(ho, reason))
        {
            self.ho_logged = Some(ho);
            if reason == Some(fw_flight::hands_off::Reason::StationLost) {
                let age_ms = self
                    .flight
                    .last_radio_heartbeat_us()
                    .map(|t| (out.t_us.saturating_sub(t) / 1000).min(u64::from(u32::MAX)) as u32);
                self.push_msg(out.t_us, &fw_flight::step::station_lost_msg(age_ms, crate::station::gcs_sender()));
            }
        }
        if let Some((command, result)) = answered {
            self.push_msg(out.t_us, &fw_flight::step::command_msg(command, result));
        }
        let plan = self.flight.plan_seen();
        if self.plan_logged != Some(plan)
            && self.push_msg(out.t_us, &fw_flight::step::plan_msg(plan.0, plan.1))
        {
            self.plan_logged = Some(plan);
        }
        let wp = self.flight.leg_active();
        if let Some(k) = wp
            && wp != self.wp_logged
            && self.push_msg(out.t_us, &fw_flight::step::leg_msg(k))
        {
            self.wp_logged = wp;
        } else if wp.is_none() {
            self.wp_logged = None;
        }
        let crash = self.flight.crash_status();
        if let Some(text) = fw_flight::step::crash_msg(self.k_logged, &crash)
            && self.push_msg(out.t_us, &text)
        {
            self.k_logged = crash.would_fire();
        }
        if let Some(note) = self.flight.fall_note() {
            self.push_msg(out.t_us, &fw_flight::step::fall_msg(note));
        }
        if let Some(note) = self.flight.arm_note() {
            self.push_msg(out.t_us, &fw_flight::step::arm_msg(note));
        }
        if due.block && matches!(out.setpoint, Setpoint::Altitude { .. } | Setpoint::Position { .. }) {
            self.log
                .push_with(dflog::SPN.length.into(), |b| encode_spn(&out, b));
        }
        if due.esc
            && let Some((t, f, step_delay_us)) = esc
        {
            self.esc_since_us = t;
            self.log.push_with(dflog::ESC.length.into(), |b| {
                dflog::encode_esc(b, t, f.erpm, f.volts_cv, f.temp_c, f.flags, step_delay_us)
            });
        }
        if fresh {
            let s = report.sticks;
            self.log.push_with(dflog::RCS.length.into(), |b| {
                dflog::encode_rcs(
                    b,
                    report.t_us,
                    [s.roll_norm, s.pitch_norm, s.throttle_norm, s.yaw_norm],
                    report.arm,
                )
            });
        }
        self.log_hover(&out);
        self.log_exc(&out);
        if self.flight.gains_refused() {
            let quiet = out.t_us.saturating_sub(self.gains_since_us) >= GAINS_RATIO_QUIET_US;
            if (quiet && !self.gains_told) || (out.armed && !self.was_armed) {
                self.gains_told = true;
                GAINS_RATIO_TEXT.fetch_add(1, Ordering::Release);
            }
        }
        self.log_nav(&out);
        self.was_armed = out.armed;
        self.refusals(&out);
        step_profile::note(step_profile::LOGGING, logging_us, crate::now_us());
    }
}

impl Stepper {
    fn log_hover(&mut self, out: &StepOut) {
        if out.armed && !self.was_armed {
            let s = self.flight.hover_settings();
            let f = dflog::Href {
                ref_n: self.flight.weight_ref_n(),
                source: s.source as u8,
                learn: u8::from(s.learn),
                min_n: s.min_n,
                max_n: s.max_n,
                thr_max_g: s.pilot_thrust_max_g,
                level: fw_flight::hover_ref::hover_level(self.flight.weight_ref_n()),
            };
            self.log.push_with(dflog::HREF.length.into(), |b| dflog::encode_href(b, out.t_us, &f));
        }
        if let Some(a) = self.flight.take_hover_adoption() {
            self.hover_count = self.hover_count.wrapping_add(1);
            self.hover_adopted.write(Some((self.hover_count, a)));
            let f = dflog::Hadp {
                old_n: a.old_n,
                new_n: a.new_n,
                new_level: a.new_level,
                secs_s: a.accumulated_s,
                height_m: a.mean_height_m,
            };
            self.log.push_with(dflog::HADP.length.into(), |b| dflog::encode_hadp(b, out.t_us, &f));
            self.push_msg(out.t_us, &fw_flight::hover_ref::adopt_msg(a.new_n, a.new_level));
        }
    }

    fn log_exc(&mut self, out: &StepOut) {
        if out.armed && !self.was_armed {
            let s = self.flight.excitation_in_force();
            if s.axis != excite::AXIS_OFF {
                exc_event(0, s.axis, s.wave, (s.scale_frac * 100.0 + 0.5) as u8);
            }
        }
        if let Some(l) = self.flight.excitation_log() {
            self.log.push_with(dflog::EXC.length.into(), |b| dflog::encode_exc(b, out.t_us, l.ax, l.st, l.val_any));
            let running = l.st == excite::ST_RUNNING;
            if running != self.exc_running || !running {
                exc_event(if running { 1 } else { 2 }, l.ax, l.st, 0);
            }
            self.exc_running = running;
        }
    }

    fn refusals(&mut self, out: &StepOut) {
        let (pos, hold) = self.flight.refusals();
        for ((gate, r), cell) in self.refusal_text.iter_mut().zip([pos, hold]).zip(REFUSAL_TEXT.iter()) {
            if gate.due(r, out.t_us)
                && let Some(r) = r
            {
                let count = (cell.load(Ordering::Relaxed) >> 8).wrapping_add(1);
                cell.store(count << 8 | r as u32, Ordering::Release);
            }
        }
    }
}

impl NavPose {
    fn of(nav: &NavState) -> Self {
        NavPose {
            t_us: nav.t_us,
            attitude_quat: nav.attitude_quat,
            rates_rads: nav.rates_rads,
            velocity_mps: nav.velocity_mps,
            position_m: nav.position_m,
            sigma_ne_m: nav.sigma.map_or(f32::INFINITY, |s| s.position_ne_m),
        }
    }
}
