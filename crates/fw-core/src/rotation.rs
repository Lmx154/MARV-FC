use core::f32::consts::FRAC_1_SQRT_2;

const H: f32 = FRAC_1_SQRT_2;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Rotation {
    #[default]
    None = 0,
    Yaw45 = 1,
    Yaw90 = 2,
    Yaw135 = 3,
    Yaw180 = 4,
    Yaw225 = 5,
    Yaw270 = 6,
    Yaw315 = 7,
    Roll180 = 8,
    Roll180Yaw45 = 9,
    Roll180Yaw90 = 10,
    Roll180Yaw135 = 11,
    Pitch180 = 12,
    Roll180Yaw225 = 13,
    Roll180Yaw270 = 14,
    Roll180Yaw315 = 15,
}

pub const MIN: i32 = 0;
pub const MAX: i32 = 15;

impl Rotation {
    pub const fn from_i32(v: i32) -> Option<Self> {
        Some(match v {
            0 => Self::None,
            1 => Self::Yaw45,
            2 => Self::Yaw90,
            3 => Self::Yaw135,
            4 => Self::Yaw180,
            5 => Self::Yaw225,
            6 => Self::Yaw270,
            7 => Self::Yaw315,
            8 => Self::Roll180,
            9 => Self::Roll180Yaw45,
            10 => Self::Roll180Yaw90,
            11 => Self::Roll180Yaw135,
            12 => Self::Pitch180,
            13 => Self::Roll180Yaw225,
            14 => Self::Roll180Yaw270,
            15 => Self::Roll180Yaw315,
            _ => return Option::None,
        })
    }

    pub const fn as_i32(self) -> i32 {
        self as i32
    }

    pub const fn matrix_norm(self) -> [[f32; 3]; 3] {
        match self {
            Self::None => [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            Self::Yaw45 => [[H, -H, 0.0], [H, H, 0.0], [0.0, 0.0, 1.0]],
            Self::Yaw90 => [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
            Self::Yaw135 => [[-H, -H, 0.0], [H, -H, 0.0], [0.0, 0.0, 1.0]],
            Self::Yaw180 => [[-1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0]],
            Self::Yaw225 => [[-H, H, 0.0], [-H, -H, 0.0], [0.0, 0.0, 1.0]],
            Self::Yaw270 => [[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
            Self::Yaw315 => [[H, H, 0.0], [-H, H, 0.0], [0.0, 0.0, 1.0]],
            Self::Roll180 => [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]],
            Self::Roll180Yaw45 => [[H, H, 0.0], [H, -H, 0.0], [0.0, 0.0, -1.0]],
            Self::Roll180Yaw90 => [[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]],
            Self::Roll180Yaw135 => [[-H, H, 0.0], [H, H, 0.0], [0.0, 0.0, -1.0]],
            Self::Pitch180 => [[-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, -1.0]],
            Self::Roll180Yaw225 => [[-H, -H, 0.0], [-H, H, 0.0], [0.0, 0.0, -1.0]],
            Self::Roll180Yaw270 => [[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]],
            Self::Roll180Yaw315 => [[H, -H, 0.0], [-H, -H, 0.0], [0.0, 0.0, -1.0]],
        }
    }

    pub fn rotate_any(self, v_any: [f32; 3]) -> [f32; 3] {
        let [[a, b, c], [d, e, f], [g, h, i]] = self.matrix_norm();
        let [x, y, z] = v_any;
        [
            a * x + b * y + c * z,
            d * x + e * y + f * z,
            g * x + h * y + i * z,
        ]
    }

    pub fn rotate_inverse_any(self, v_any: [f32; 3]) -> [f32; 3] {
        let [[a, b, c], [d, e, f], [g, h, i]] = self.matrix_norm();
        let [x, y, z] = v_any;
        [
            a * x + d * y + g * z,
            b * x + e * y + h * z,
            c * x + f * y + i * z,
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ardupilot(r: i32, v: [f32; 3]) -> [f32; 3] {
        let [mut x, mut y, mut z] = v;
        let t;
        match r {
            0 => {}
            1 => {
                t = H * (x - y);
                y = H * (x + y);
                x = t;
            }
            2 => {
                t = x;
                x = -y;
                y = t;
            }
            3 => {
                t = -H * (x + y);
                y = H * (x - y);
                x = t;
            }
            4 => {
                x = -x;
                y = -y;
            }
            5 => {
                t = H * (y - x);
                y = -H * (x + y);
                x = t;
            }
            6 => {
                t = x;
                x = y;
                y = -t;
            }
            7 => {
                t = H * (x + y);
                y = H * (y - x);
                x = t;
            }
            8 => {
                y = -y;
                z = -z;
            }
            9 => {
                t = H * (x + y);
                y = H * (x - y);
                x = t;
                z = -z;
            }
            10 => {
                t = x;
                x = y;
                y = t;
                z = -z;
            }
            11 => {
                t = H * (y - x);
                y = H * (y + x);
                x = t;
                z = -z;
            }
            12 => {
                x = -x;
                z = -z;
            }
            13 => {
                t = -H * (x + y);
                y = H * (y - x);
                x = t;
                z = -z;
            }
            14 => {
                t = x;
                x = -y;
                y = -t;
                z = -z;
            }
            15 => {
                t = H * (x - y);
                y = -H * (x + y);
                x = t;
                z = -z;
            }
            _ => panic!("{r}"),
        }
        [x, y, z]
    }

    fn close(a: [f32; 3], b: [f32; 3]) -> bool {
        a.iter().zip(b).all(|(p, q)| (p - q).abs() <= 1e-6)
    }

    fn det(m: [[f32; 3]; 3]) -> f32 {
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    }

    #[test]
    fn all_sixteen_equal_ardupilots_formulas_and_are_proper_rotations() {
        for r in MIN..=MAX {
            let rot = Rotation::from_i32(r).unwrap();
            assert_eq!(rot.as_i32(), r);
            for v in [[1.0, 2.0, 3.0], [0.3, -1.7, 2.9]] {
                assert!(close(rot.rotate_any(v), ardupilot(r, v)), "{r} {v:?}");
                assert!(close(rot.rotate_inverse_any(rot.rotate_any(v)), v), "{r} {v:?}");
                assert!(close(rot.rotate_any(rot.rotate_inverse_any(v)), v), "{r} {v:?}");
            }
            let m = rot.matrix_norm();
            for i in 0..3 {
                for j in 0..3 {
                    let dot: f32 = (0..3).map(|k| m[k][i] * m[k][j]).sum();
                    let want = if i == j { 1.0 } else { 0.0 };
                    assert!((dot - want).abs() <= 1e-6, "{r} columns {i} {j}");
                }
            }
            assert!((det(m) - 1.0).abs() <= 1e-6, "{r}: {}", det(m));
        }
        assert_eq!(Rotation::from_i32(-1), None);
        assert_eq!(Rotation::from_i32(16), None);
        assert_eq!(Rotation::default(), Rotation::None);
    }

    #[test]
    fn the_names_are_the_yaw_steps_and_the_upside_down_ones_are_roll_180_then_the_same_yaw() {
        let yaws = [
            Rotation::None,
            Rotation::Yaw45,
            Rotation::Yaw90,
            Rotation::Yaw135,
            Rotation::Yaw180,
            Rotation::Yaw225,
            Rotation::Yaw270,
            Rotation::Yaw315,
        ];
        let flipped = [
            Rotation::Roll180,
            Rotation::Roll180Yaw45,
            Rotation::Roll180Yaw90,
            Rotation::Roll180Yaw135,
            Rotation::Pitch180,
            Rotation::Roll180Yaw225,
            Rotation::Roll180Yaw270,
            Rotation::Roll180Yaw315,
        ];
        for (k, (yaw, flip)) in yaws.into_iter().zip(flipped).enumerate() {
            assert_eq!(yaw.as_i32(), k as i32);
            assert_eq!(flip.as_i32(), 8 + k as i32);
            let a = k as f32 * core::f32::consts::FRAC_PI_4;
            assert!(close(yaw.rotate_any([1.0, 0.0, 0.0]), [a.cos(), a.sin(), 0.0]), "{k}");
            assert_eq!(yaw.rotate_any([0.0, 0.0, 1.0]), [0.0, 0.0, 1.0]);
            for v in [[1.0, 2.0, 3.0], [0.3, -1.7, 2.9]] {
                let want = yaw.rotate_any(Rotation::Roll180.rotate_any(v));
                assert!(close(flip.rotate_any(v), want), "{k} {v:?}");
            }
        }
    }

    #[test]
    fn the_mountings_map_the_owners_axes() {
        assert_eq!(
            Rotation::Roll180.rotate_any([0.0, 0.0, 9.81]),
            [0.0, 0.0, -9.81]
        );
        assert_eq!(Rotation::Roll180.rotate_any([1.0, 2.0, 3.0]), [1.0, -2.0, -3.0]);
        let mag = Rotation::from_i32(10).unwrap();
        assert_eq!(mag.rotate_any([0.0, 1.0, 0.0]), [1.0, 0.0, 0.0]);
        assert_eq!(mag.rotate_any([1.0, 0.0, 0.0]), [0.0, 1.0, 0.0]);
        assert_eq!(mag.rotate_any([0.0, 0.0, 1.0]), [0.0, 0.0, -1.0]);
    }
}
