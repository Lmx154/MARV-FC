use super::ctl::{LawInput, TORQUE_ENVELOPE_NM, Target, TorqueLaw};
use super::lqr::INERTIA_MARV_TOML_CAD_NM_PER_RADS2;
use crate::quat::cross_any;

pub const ITAE_COEFF_RATIO: [f32; 2] = [1.75, 2.15];

pub const BANDWIDTH_RADS: f32 = 10.884_354;

pub const K_R_NM_PER_RAD: [f32; 3] = [0.348_954_6, 0.335_329_95, 0.624_118_6];

pub const K_OMEGA_NM_PER_RADS: [f32; 3] = [0.068_929_44, 0.066_238_15, 0.123_282_94];

fn columns(q_quat: [f32; 4]) -> [[f32; 3]; 3] {
    let [w, x, y, z] = q_quat;
    let (ww, xx, yy, zz) = (w * w, x * x, y * y, z * z);
    let (xy, xz, yz, wx, wy, wz) = (x * y, x * z, y * z, w * x, w * y, w * z);
    [
        [ww + xx - yy - zz, 2.0 * (xy + wz), 2.0 * (xz - wy)],
        [2.0 * (xy - wz), ww - xx + yy - zz, 2.0 * (yz + wx)],
        [2.0 * (xz + wy), 2.0 * (yz - wx), ww - xx - yy + zz],
    ]
}

fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    let ([a0, a1, a2], [b0, b1, b2]) = (a, b);
    a0 * b0 + a1 * b1 + a2 * b2
}

pub fn attitude_error_norm(q_quat: [f32; 4], q_sp_quat: [f32; 4]) -> [f32; 3] {
    let [r0, r1, r2] = columns(q_quat);
    let [d0, d1, d2] = columns(q_sp_quat);
    [
        0.5 * (dot(d2, r1) - dot(d1, r2)),
        0.5 * (dot(d0, r2) - dot(d2, r0)),
        0.5 * (dot(d1, r0) - dot(d0, r1)),
    ]
}

fn axis(k_r: f32, k_w: f32, e_r: f32, e_w: f32, gyro_nm: f32, j: f32, transport: f32, envelope_nm: f32) -> f32 {
    (-k_r * e_r - k_w * e_w + gyro_nm - j * transport).clamp(-envelope_nm, envelope_nm)
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct So3;

impl So3 {
    pub fn new() -> Self {
        So3
    }
}

impl TorqueLaw for So3 {
    fn torque_nm(&mut self, input: &LawInput) -> [f32; 3] {
        let w = input.rates_rads;
        let (e_r, w_ref, transport) = match input.target {
            Target::Attitude {
                attitude_quat,
                rates_ff_rads,
            } => (
                attitude_error_norm(input.nav.attitude_quat, attitude_quat),
                rates_ff_rads,
                cross_any(w, rates_ff_rads),
            ),
            Target::Rates { rates_rads } => ([0.0; 3], rates_rads, [0.0; 3]),
        };
        let [j0, j1, j2] = INERTIA_MARV_TOML_CAD_NM_PER_RADS2;
        let [w0, w1, w2] = w;
        let [g0, g1, g2] = cross_any(w, [j0 * w0, j1 * w1, j2 * w2]);
        let [kr0, kr1, kr2] = K_R_NM_PER_RAD;
        let [kw0, kw1, kw2] = K_OMEGA_NM_PER_RADS;
        let [e0, e1, e2] = e_r;
        let [s0, s1, s2] = w_ref;
        let [t0, t1, t2] = transport;
        let [v0, v1, v2] = TORQUE_ENVELOPE_NM;
        [
            axis(kr0, kw0, e0, w0 - s0, g0, j0, t0, v0),
            axis(kr1, kw1, e1, w1 - s1, g1, j1, t1, v1),
            axis(kr2, kw2, e2, w2 - s2, g2, j2, t2, v2),
        ]
    }

    fn reset(&mut self) {}
}
