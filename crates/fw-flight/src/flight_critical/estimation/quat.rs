use core::f32::consts::PI;

pub(crate) fn mul_quat(a_quat: [f32; 4], b_quat: [f32; 4]) -> [f32; 4] {
    let [aw, ax, ay, az] = a_quat;
    let [bw, bx, by, bz] = b_quat;
    [
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ]
}

pub(crate) fn conj_quat(q_quat: [f32; 4]) -> [f32; 4] {
    let [w, x, y, z] = q_quat;
    [w, -x, -y, -z]
}

pub(crate) fn normalise_quat(q_quat: [f32; 4]) -> [f32; 4] {
    let n = libm::sqrtf(q_quat.iter().map(|v| v * v).sum());
    if n > 0.0 {
        q_quat.map(|v| v / n)
    } else {
        [1.0, 0.0, 0.0, 0.0]
    }
}

pub(crate) fn cross_any(a_any: [f32; 3], b_any: [f32; 3]) -> [f32; 3] {
    let [ax, ay, az] = a_any;
    let [bx, by, bz] = b_any;
    [ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx]
}

pub(crate) fn down_in_body_norm(q_quat: [f32; 4]) -> [f32; 3] {
    let [w, x, y, z] = q_quat;
    [
        2.0 * (x * z - w * y),
        2.0 * (y * z + w * x),
        w * w - x * x - y * y + z * z,
    ]
}

pub(crate) fn pt1_any(y_any: f32, x_any: f32, dt_s: f32, cutoff_hz: f32) -> f32 {
    let rc = 1.0 / (2.0 * PI * cutoff_hz);
    y_any + dt_s / (dt_s + rc) * (x_any - y_any)
}
