use core::f32::consts::PI;

pub(crate) fn mul(a: [f32; 4], b: [f32; 4]) -> [f32; 4] {
    let [aw, ax, ay, az] = a;
    let [bw, bx, by, bz] = b;
    [
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ]
}

pub(crate) fn conj(q: [f32; 4]) -> [f32; 4] {
    let [w, x, y, z] = q;
    [w, -x, -y, -z]
}

pub(crate) fn normalise(q: [f32; 4]) -> [f32; 4] {
    let n = libm::sqrtf(q.iter().map(|v| v * v).sum());
    if n > 0.0 {
        q.map(|v| v / n)
    } else {
        [1.0, 0.0, 0.0, 0.0]
    }
}

pub(crate) fn cross(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    let [ax, ay, az] = a;
    let [bx, by, bz] = b;
    [ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx]
}

pub(crate) fn down_in_body(q: [f32; 4]) -> [f32; 3] {
    let [w, x, y, z] = q;
    [
        2.0 * (x * z - w * y),
        2.0 * (y * z + w * x),
        w * w - x * x - y * y + z * z,
    ]
}

pub(crate) fn pt1(y: f32, x: f32, dt_s: f32, cutoff_hz: f32) -> f32 {
    let rc = 1.0 / (2.0 * PI * cutoff_hz);
    y + dt_s / (dt_s + rc) * (x - y)
}
