use core::ops::Deref;
use core::sync::atomic::{AtomicU32, Ordering};

use fw_core::esc::LINES;
use fw_core::step_profile::{WORDS, fold, split};
use fw_flight::gnc::{
    Allocation, Allocator, Controller, Estimator, GeoPoint, GyroRates, NavState, RateLog, Refused, Saturation, Sensors, Setpoint,
    ThrustTorque,
};
use fw_flight::tuning::Gains;

pub const EDGE: usize = 0;
pub const INPUTS: usize = 1;
pub const STEP: usize = 2;
pub const ESTIMATOR: usize = 3;
pub const CONTROLLER: usize = 4;
pub const ALLOCATOR: usize = 5;
pub const PUBLISH: usize = 6;
pub const LOGGING: usize = 7;

static WINDOW: [AtomicU32; WORDS] = [const { AtomicU32::new(0) }; WORDS];

#[inline(always)]
pub fn note(phase: usize, begun_us: u64, ended_us: u64) {
    let took_us = u32::try_from(ended_us.saturating_sub(begun_us)).unwrap_or(u32::MAX);
    if let Some(w) = WINDOW.get(phase / 2) {
        w.update(Ordering::Relaxed, Ordering::Relaxed, |v| fold(v, phase, took_us));
    }
}

pub struct Timed<T>(pub T);

impl<T> Deref for Timed<T> {
    type Target = T;

    fn deref(&self) -> &T {
        &self.0
    }
}

impl<E: Estimator> Estimator for Timed<E> {
    fn update(&mut self, sensors: &Sensors) -> NavState {
        let begun_us = crate::now_us();
        let nav = self.0.update(sensors);
        note(ESTIMATOR, begun_us, crate::now_us());
        nav
    }

    fn origin(&self) -> Option<GeoPoint> {
        self.0.origin()
    }

    fn set_armed(&mut self, armed: bool) {
        self.0.set_armed(armed);
    }

    fn gyro_rates(&self) -> Option<GyroRates> {
        self.0.gyro_rates()
    }
}

impl<C: Controller> Controller for Timed<C> {
    fn update(&mut self, nav: &NavState, sp: &Setpoint, limited: &Saturation) -> Result<ThrustTorque, Refused> {
        let begun_us = crate::now_us();
        let out = self.0.update(nav, sp, limited);
        note(CONTROLLER, begun_us, crate::now_us());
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

    fn set_gyro_rates(&mut self, gyro: Option<GyroRates>) {
        self.0.set_gyro_rates(gyro);
    }
}

impl<A: Allocator> Allocator for Timed<A> {
    fn allocate(&mut self, demand: &ThrustTorque) -> Allocation {
        let begun_us = crate::now_us();
        let out = self.0.allocate(demand);
        note(ALLOCATOR, begun_us, crate::now_us());
        out
    }
}

pub fn stat() {
    if cfg!(feature = "quiet-stat") {
        return;
    }
    let [(edge, inputs), (step, estimator), (controller, allocator), (publish, logging)] =
        WINDOW.each_ref().map(|w| split(w.swap(0, Ordering::Relaxed)));
    defmt::info!(
        "[STAT] STEP: longest in the last 10 s window: edge to step {=u32} us, inputs {=u32} us, flight step {=u32} us (estimator {=u32} us, controller {=u32} us, allocator {=u32} us), publish {=u32} us, logging {=u32} us",
        edge,
        inputs,
        step,
        estimator,
        controller,
        allocator,
        publish,
        logging
    );
}
