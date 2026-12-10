use super::ctl::{LawInput, TORQUE_ENVELOPE_NM, Target, TorqueLaw, wind_any};
use super::empc_table::{BST_DEPTH_MAX, TABLES};
use super::lqi::{ANGLE_TO_RATE_PER_S, INTEGRAL_LIMIT_RAD};
use super::lqr::{LAG_DESIGN_S, attitude_error_rad};

pub const LEAF: u8 = 0x80;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AxisTable {
    pub root: u8,
    pub box_any: [f32; 4],
    pub plane_any: &'static [[f32; 5]],
    pub next: &'static [[u8; 2]],
    pub gain_any: &'static [[f32; 5]],
    pub active: &'static [[u8; 3]],
    pub hessian_any: [[f32; 3]; 3],
    pub linear_any: [[f32; 4]; 3],
    pub terminal_any: [[f32; 4]; 4],
    pub envelope_nm: f32,
}

fn clamp_within(x: f32, limit: f32) -> f32 {
    let mut out = x;
    if out < -limit {
        out = -limit;
    }
    if out > limit {
        out = limit;
    }
    out
}

fn dot4(w: &[f32; 5], p: &[f32; 4]) -> f32 {
    w[0] * p[0] + w[1] * p[1] + w[2] * p[2] + w[3] * p[3]
}

pub fn clip_to_box_any(table: &AxisTable, p_any: [f32; 4]) -> [f32; 4] {
    let [p0, p1, p2, p3] = p_any;
    let [b0, b1, b2, b3] = table.box_any;
    [clamp_within(p0, b0), clamp_within(p1, b1), clamp_within(p2, b2), clamp_within(p3, b3)]
}

pub fn locate(table: &AxisTable, p_any: [f32; 4]) -> Option<(usize, usize)> {
    let mut at = table.root;
    let mut depth = 0;
    while depth < BST_DEPTH_MAX && at & LEAF == 0 {
        let i = usize::from(at);
        let plane = table.plane_any.get(i)?;
        let next = table.next.get(i)?;
        at = if dot4(plane, &p_any) <= plane[4] { next[0] } else { next[1] };
        depth += 1;
    }
    if at & LEAF == 0 {
        return None;
    }
    Some((usize::from(at & !LEAF), depth))
}

pub fn first_move_nm(table: &AxisTable, p_any: [f32; 4]) -> f32 {
    let p = clip_to_box_any(table, p_any);
    match locate(table, p).and_then(|(region, _)| table.gain_any.get(region)) {
        Some(g) => dot4(g, &p) + g[4],
        None => f32::NAN,
    }
}

struct Shared {
    a_frac: f32,
    dt_s: f32,
    ground: bool,
}

struct AxisDesign<'a> {
    table: &'a AxisTable,
    angle_to_rate_per_s: f32,
    integral_limit_rad: f32,
    envelope_nm: f32,
}

fn axis(
    integral_rad: &mut f32,
    lag_nm: &mut f32,
    u_prev_nm: f32,
    angle_rad: f32,
    rate_error_rads: f32,
    limited: bool,
    shared: &Shared,
    d: &AxisDesign,
) -> f32 {
    let lag_next_nm = *lag_nm + shared.a_frac * (u_prev_nm - *lag_nm);
    *lag_nm = wind_any(*lag_nm, lag_next_nm, limited, shared.ground);
    let integral_next_rad = *integral_rad + shared.dt_s * (d.angle_to_rate_per_s * angle_rad + rate_error_rads);
    *integral_rad =
        clamp_within(wind_any(*integral_rad, integral_next_rad, limited, shared.ground), d.integral_limit_rad);
    let u_nm = first_move_nm(d.table, [*integral_rad, angle_rad, rate_error_rads, *lag_nm]);
    clamp_within(u_nm, d.envelope_nm)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Empc {
    tables: &'static [AxisTable; 3],
    integral_limit_rad: [f32; 3],
    integral_rad: [f32; 3],
    lag_nm: [f32; 3],
    u_prev_nm: [f32; 3],
}

impl Default for Empc {
    fn default() -> Self {
        Empc::new()
    }
}

impl Empc {
    pub fn new() -> Self {
        Empc::with_tables(&TABLES, INTEGRAL_LIMIT_RAD)
    }

    pub fn with_tables(tables: &'static [AxisTable; 3], integral_limit_rad: [f32; 3]) -> Self {
        Empc {
            tables,
            integral_limit_rad,
            integral_rad: [0.0; 3],
            lag_nm: [0.0; 3],
            u_prev_nm: [0.0; 3],
        }
    }

    pub fn integral_state_rad(&self) -> [f32; 3] {
        self.integral_rad
    }

    pub fn lag_state_nm(&self) -> [f32; 3] {
        self.lag_nm
    }
}

impl TorqueLaw for Empc {
    fn torque_nm(&mut self, input: &LawInput) -> [f32; 3] {
        let (angle_rad, rate_ref_rads) = match input.target {
            Target::Attitude {
                attitude_quat,
                rates_ff_rads,
            } => (
                attitude_error_rad(input.nav.attitude_quat, attitude_quat),
                rates_ff_rads,
            ),
            Target::Rates { rates_rads } => ([0.0; 3], rates_rads),
        };
        let shared = Shared {
            a_frac: 1.0 - libm::expf(-input.dt_s / LAG_DESIGN_S),
            dt_s: input.dt_s,
            ground: input.below_ground,
        };
        let lim = input.limited;
        let [t0, t1, t2] = self.tables;
        let [c0, c1, c2] = ANGLE_TO_RATE_PER_S;
        let [z0, z1, z2] = self.integral_limit_rad;
        let [e0, e1, e2] = TORQUE_ENVELOPE_NM;
        let [a0, a1, a2] = angle_rad;
        let [s0, s1, s2] = rate_ref_rads;
        let [m0, m1, m2] = input.rates_rads;
        let [p0, p1, p2] = self.u_prev_nm;
        let [i0, i1, i2] = &mut self.integral_rad;
        let [l0, l1, l2] = &mut self.lag_nm;
        let out_nm = [
            axis(i0, l0, p0, a0, s0 - m0, lim.roll, &shared, &AxisDesign {
                table: t0,
                angle_to_rate_per_s: c0,
                integral_limit_rad: z0,
                envelope_nm: e0,
            }),
            axis(i1, l1, p1, a1, s1 - m1, lim.pitch, &shared, &AxisDesign {
                table: t1,
                angle_to_rate_per_s: c1,
                integral_limit_rad: z1,
                envelope_nm: e1,
            }),
            axis(i2, l2, p2, a2, s2 - m2, lim.yaw, &shared, &AxisDesign {
                table: t2,
                angle_to_rate_per_s: c2,
                integral_limit_rad: z2,
                envelope_nm: e2,
            }),
        ];
        self.u_prev_nm = out_nm;
        out_nm
    }

    fn reset(&mut self) {
        *self = Empc::with_tables(self.tables, self.integral_limit_rad);
    }
}
