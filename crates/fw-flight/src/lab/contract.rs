use crate::gnc::{Estimator, GeoPoint, NavState, Sensors, Valid};

pub const QUAT_NORM_TOL_FRAC: f32 = 1e-3;

pub fn admissible(nav: &NavState) -> bool {
    let finite = nav
        .attitude_quat
        .iter()
        .chain(&nav.rates_rads)
        .chain(&nav.velocity_mps)
        .chain(&nav.position_m)
        .all(|v| v.is_finite());
    let sigma_known_or_unknown = nav.sigma.is_none_or(|s| {
        [s.tilt_rad, s.heading_rad, s.velocity_ne_mps, s.velocity_d_mps, s.position_ne_m, s.position_d_m]
            .iter()
            .all(|v| *v >= 0.0)
    });
    let norm_quat = libm::sqrtf(nav.attitude_quat.iter().map(|v| v * v).sum());
    finite && sigma_known_or_unknown && (norm_quat - 1.0).abs() <= QUAT_NORM_TOL_FRAC
}

#[derive(Clone, Copy, Debug)]
pub struct Contract<E: Estimator> {
    inner: E,
    refused: u32,
}

impl<E: Estimator> Contract<E> {
    pub fn new(inner: E) -> Self {
        Contract { inner, refused: 0 }
    }

    pub fn inner(&self) -> &E {
        &self.inner
    }

    pub fn refused(&self) -> u32 {
        self.refused
    }
}

impl<E: Estimator> Estimator for Contract<E> {
    fn update(&mut self, sensors: &Sensors) -> NavState {
        let nav = self.inner.update(sensors);
        if admissible(&nav) {
            return nav;
        }
        self.refused = self.refused.wrapping_add(1);
        NavState {
            valid: Valid::NONE,
            ..nav
        }
    }

    fn origin(&self) -> Option<GeoPoint> {
        self.inner.origin()
    }

    fn set_armed(&mut self, armed: bool) {
        self.inner.set_armed(armed);
    }
}
