use super::link::Stamped;
use super::lmpc::Arith;
use super::lqr::INERTIA_MARV_TOML_CAD_NM_PER_RADS2;
use super::ltv_table::{
    CERTIFY_BASE_ANY, CONVEXITY_ANY, CONVEXITY_LOSS_ANY, DRIVE_ANY, ITERATE_ANY, RATES_LIN_MAX_RADS, STEP_GROWTH_ANY,
};

pub const AXES: usize = 3;
pub const MOVES: usize = 9;
pub const PARAMS: usize = 15;
pub const EXPANSION_TERMS: usize = 10;
pub const ROWS_PER_UNIT: usize = 1;
pub const BUILD_UNITS: usize = MOVES.div_ceil(ROWS_PER_UNIT);
pub const SLICES: usize = 16;

const _: () = assert!(BUILD_UNITS <= SLICES);

pub trait Real: Arith {
    fn root(self) -> Self;
    fn inverse(self) -> Self;
    fn get_any(self) -> f32;
}

impl Real for f32 {
    fn root(self) -> f32 {
        libm::sqrtf(self)
    }

    fn inverse(self) -> f32 {
        1.0 / self
    }

    fn get_any(self) -> f32 {
        self
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LtvLin {
    pub seq: u32,
    pub state_seq: u32,
    pub t_src_us: u64,
    pub rates_lin_rads: [f32; 3],
}

impl LtvLin {
    pub const NONE: LtvLin = LtvLin {
        seq: 0,
        state_seq: 0,
        t_src_us: 0,
        rates_lin_rads: [0.0; 3],
    };

    pub fn finite(&self) -> bool {
        self.rates_lin_rads.iter().all(|v| v.is_finite())
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LtvPlan {
    pub seq: u32,
    pub state_seq: u32,
    pub t_src_us: u64,
    pub rates_lin_rads: [f32; 3],
    pub jacobian_nm_per_rads: [[f32; 3]; 3],
    pub iterate_any: [[f32; MOVES]; MOVES],
    pub drive_any: [[f32; PARAMS]; MOVES],
    pub certify_any: [f32; AXES],
}

impl LtvPlan {
    pub const NONE: LtvPlan = LtvPlan {
        seq: 0,
        state_seq: 0,
        t_src_us: 0,
        rates_lin_rads: [0.0; 3],
        jacobian_nm_per_rads: [[0.0; 3]; 3],
        iterate_any: [[0.0; MOVES]; MOVES],
        drive_any: [[0.0; PARAMS]; MOVES],
        certify_any: [0.0; AXES],
    };

    pub fn finite(&self) -> bool {
        self.rates_lin_rads.iter().all(|v| v.is_finite())
            && self.jacobian_nm_per_rads.iter().flatten().all(|v| v.is_finite())
            && self.iterate_any.iter().flatten().all(|v| v.is_finite())
            && self.drive_any.iter().flatten().all(|v| v.is_finite())
            && self.certify_any.iter().all(|v| v.is_finite())
    }
}

impl Stamped for LtvPlan {
    fn seq(&self) -> u32 {
        self.seq
    }

    fn t_src_us(&self) -> u64 {
        self.t_src_us
    }

    fn finite(&self) -> bool {
        LtvPlan::finite(self)
    }
}

pub fn gyro_torque_nm(inertia_nm_per_rads2: [f32; 3], rates_rads: [f32; 3]) -> [f32; 3] {
    let [jx, jy, jz] = inertia_nm_per_rads2;
    let [p, q, r] = rates_rads;
    [(jz - jy) * q * r, (jx - jz) * r * p, (jy - jx) * p * q]
}

pub fn gyro_jacobian_nm_per_rads(inertia_nm_per_rads2: [f32; 3], rates_rads: [f32; 3]) -> [[f32; 3]; 3] {
    let [jx, jy, jz] = inertia_nm_per_rads2;
    let [p, q, r] = rates_rads;
    [
        [0.0, (jz - jy) * r, (jz - jy) * q],
        [(jx - jz) * r, 0.0, (jx - jz) * p],
        [(jy - jx) * q, (jy - jx) * p, 0.0],
    ]
}

fn within<T: Arith>(x: T, limit: T) -> T {
    let mut out = x;
    if out < -limit {
        out = -limit;
    }
    if out > limit {
        out = limit;
    }
    out
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Builder {
    lin: LtvLin,
    coeff_any: [f32; EXPANSION_TERMS],
    sigma_frac: f32,
    row: usize,
    busy: bool,
}

impl Default for Builder {
    fn default() -> Self {
        Self::new()
    }
}

impl Builder {
    pub const fn new() -> Self {
        Builder {
            lin: LtvLin::NONE,
            coeff_any: [0.0; EXPANSION_TERMS],
            sigma_frac: 0.0,
            row: 0,
            busy: false,
        }
    }

    pub fn start(&mut self, lin: &LtvLin) {
        self.lin = *lin;
        self.row = 0;
        self.busy = true;
    }

    pub fn busy(&self) -> bool {
        self.busy
    }

    pub fn lin(&self) -> &LtvLin {
        &self.lin
    }

    pub fn unit<T: Real>(&mut self, out: &mut LtvPlan) -> bool {
        if !self.busy {
            return false;
        }
        if self.row == 0 {
            self.head::<T>(out);
        }
        let end = (self.row + ROWS_PER_UNIT).min(MOVES);
        for r in self.row..end {
            self.fill_row::<T>(r, out);
        }
        self.row = end;
        if end == MOVES {
            self.busy = false;
        }
        !self.busy
    }

    pub fn run<T: Real>(&mut self, out: &mut LtvPlan) {
        while !self.unit::<T>(out) && self.busy {}
    }

    fn head<T: Real>(&mut self, out: &mut LtvPlan) {
        let [a, b, c] = self.lin.rates_lin_rads.map(|v| within(T::of(v), T::of(RATES_LIN_MAX_RADS)));
        let coeff = [T::of(1.0), a, b, c, a * a, b * b, c * c, a * b, a * c, b * c];
        let norm = (a * a + b * b + c * c).root();
        let sigma = (T::of(1.0) + T::of(STEP_GROWTH_ANY) * norm).inverse();
        let convexity = T::of(CONVEXITY_ANY) - T::of(CONVEXITY_LOSS_ANY) * norm;
        let shrink = (sigma * convexity).inverse();
        self.coeff_any = coeff.map(T::get_any);
        self.sigma_frac = sigma.get_any();
        out.seq = self.lin.seq;
        out.state_seq = self.lin.state_seq;
        out.t_src_us = self.lin.t_src_us;
        out.rates_lin_rads = self.lin.rates_lin_rads;
        out.jacobian_nm_per_rads = gyro_jacobian_nm_per_rads(INERTIA_MARV_TOML_CAD_NM_PER_RADS2, self.lin.rates_lin_rads);
        for (o, base) in out.certify_any.iter_mut().zip(CERTIFY_BASE_ANY) {
            *o = (T::of(base) * shrink).get_any();
        }
    }

    fn fill_row<T: Real>(&self, r: usize, out: &mut LtvPlan) {
        let sigma = T::of(self.sigma_frac);
        let coeff = self.coeff_any.map(T::of);
        let (Some(it_row), Some(dr_row)) = (out.iterate_any.get_mut(r), out.drive_any.get_mut(r)) else {
            return;
        };
        for (j, o) in it_row.iter_mut().enumerate() {
            let mut acc = T::of(0.0);
            for (c, table) in coeff.iter().zip(&ITERATE_ANY) {
                acc = acc + *c * T::of(table.get(r).and_then(|row| row.get(j)).copied().unwrap_or(f32::NAN));
            }
            let step = sigma * acc;
            *o = if j == r { (T::of(1.0) - step).get_any() } else { (-step).get_any() };
        }
        for (j, o) in dr_row.iter_mut().enumerate() {
            let mut acc = T::of(0.0);
            for (c, table) in coeff.iter().zip(&DRIVE_ANY) {
                acc = acc + *c * T::of(table.get(r).and_then(|row| row.get(j)).copied().unwrap_or(f32::NAN));
            }
            *o = (-(sigma * acc)).get_any();
        }
    }
}
