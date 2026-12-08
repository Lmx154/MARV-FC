use crate::gnc::{Allocation, Allocator, MotorLevels, Saturation, ThrustTorque};
use marv_card::{IDLE_LEVEL, K_F, LEVEL_MAX, LEVEL_MIN, MAX_ROTOR_SPEED, MIX, SPEED_AT_LEVEL_MIN};

const _: () = assert!(IDLE_LEVEL <= LEVEL_MAX);

#[derive(Clone, Copy, Debug)]
pub struct CardAllocator {
    t_lo_n: f32,
    t_hi_n: f32,
}

impl CardAllocator {
    pub fn new() -> Self {
        let idle = speed_rads(IDLE_LEVEL);
        CardAllocator {
            t_lo_n: K_F * idle * idle,
            t_hi_n: K_F * MAX_ROTOR_SPEED * MAX_ROTOR_SPEED,
        }
    }

    pub fn collective_min_n(&self) -> f32 {
        4.0 * self.t_lo_n
    }

    pub fn collective_max_n(&self) -> f32 {
        4.0 * self.t_hi_n
    }

    fn thrusts(&self, demand: &ThrustTorque) -> ([f32; 4], Saturation) {
        let (lo, hi) = (self.t_lo_n, self.t_hi_n);
        let [tx, ty, tz] = demand.torque_nm;

        let c = demand.thrust_n.max(4.0 * lo).min(4.0 * hi);
        let thrust_low = c > demand.thrust_n;
        let mut thrust_high = c < demand.thrust_n;
        if thrust_low {
            let all = Saturation {
                roll: true,
                pitch: true,
                yaw: true,
                thrust_low,
                thrust_high,
            };
            return ([lo; 4], all);
        }

        let base = MIX.map(|[m_t, ..]| m_t * c);
        let roll_pitch = MIX.map(|[_, m_x, m_y, _]| m_x * tx + m_y * ty);
        let spread = largest(&roll_pitch) - smallest(&roll_pitch);
        let a = largest_fit(
            &base,
            &roll_pitch,
            lo,
            f32::INFINITY,
            ((hi - lo) / spread).min(1.0),
        );
        let mut u = base;
        for (ui, ri) in u.iter_mut().zip(roll_pitch) {
            *ui += a * ri;
        }
        let d = (hi - largest(&u)).min(0.0);
        thrust_high |= d < 0.0;
        for ui in u.iter_mut() {
            *ui += d;
        }

        let yaw = MIX.map(|[.., m_z]| m_z * tz);
        let e = largest_fit(&u, &yaw, lo, hi, 1.0);

        for (ui, yi) in u.iter_mut().zip(yaw) {
            *ui = (*ui + e * yi).max(lo).min(hi);
        }
        let saturation = Saturation {
            roll: a < 1.0,
            pitch: a < 1.0,
            yaw: e < 1.0,
            thrust_low,
            thrust_high,
        };
        (u, saturation)
    }
}

impl Default for CardAllocator {
    fn default() -> Self {
        Self::new()
    }
}

impl Allocator for CardAllocator {
    fn allocate(&mut self, demand: &ThrustTorque) -> Allocation {
        let (thrusts, saturation) = self.thrusts(demand);
        Allocation {
            levels: MotorLevels {
                level: thrusts.map(level),
            },
            saturation,
        }
    }
}

fn speed_rads(level: u16) -> f32 {
    let span =
        (f32::from(level) - f32::from(LEVEL_MIN)) / (f32::from(LEVEL_MAX) - f32::from(LEVEL_MIN));
    SPEED_AT_LEVEL_MIN + span * (MAX_ROTOR_SPEED - SPEED_AT_LEVEL_MIN)
}

fn level(thrust_n: f32) -> u16 {
    let w = libm::sqrtf(thrust_n / K_F);
    let span = (w - SPEED_AT_LEVEL_MIN) / (MAX_ROTOR_SPEED - SPEED_AT_LEVEL_MIN);
    let l =
        libm::roundf(f32::from(LEVEL_MIN) + span * (f32::from(LEVEL_MAX) - f32::from(LEVEL_MIN)));
    (l as u16).clamp(IDLE_LEVEL, LEVEL_MAX)
}

fn largest_fit(base: &[f32; 4], delta: &[f32; 4], lo: f32, hi: f32, cap: f32) -> f32 {
    let (mut s_min, mut s_max) = (0.0f32, cap);
    for (&b, &dl) in base.iter().zip(delta) {
        if dl > 0.0 {
            s_min = s_min.max((lo - b) / dl);
            s_max = s_max.min((hi - b) / dl);
        } else if dl < 0.0 {
            s_min = s_min.max((hi - b) / dl);
            s_max = s_max.min((lo - b) / dl);
        } else if b < lo || b > hi {
            return 0.0;
        }
    }
    if s_min <= s_max { s_max } else { 0.0 }
}

fn largest(v: &[f32; 4]) -> f32 {
    v.iter().fold(f32::NEG_INFINITY, |m, &x| m.max(x))
}

fn smallest(v: &[f32; 4]) -> f32 {
    v.iter().fold(f32::INFINITY, |m, &x| m.min(x))
}

#[cfg(test)]
mod tests {
    use super::*;
    use fw_core::calib::GRAVITY_MPS2;
    use marv_card::ROTORS;

    const NO_FLAGS: Saturation = Saturation {
        roll: false,
        pitch: false,
        yaw: false,
        thrust_low: false,
        thrust_high: false,
    };

    fn demand(thrust_n: f32, torque_nm: [f32; 3]) -> ThrustTorque {
        ThrustTorque {
            thrust_n,
            torque_nm,
        }
    }

    #[test]
    fn allocator_zero_throttle_is_idle_on_all_four() {
        let out = CardAllocator::new().allocate(&demand(0.0, [0.0; 3]));
        assert_eq!(out.levels.level, [IDLE_LEVEL; 4]);
        let want = Saturation {
            roll: true,
            pitch: true,
            yaw: true,
            thrust_low: true,
            thrust_high: false,
        };
        assert_eq!(out.saturation, want);
        let out = CardAllocator::new().allocate(&demand(0.0, [5.0, -5.0, 5.0]));
        assert_eq!(out.levels.level, [IDLE_LEVEL; 4]);
        assert_eq!(out.saturation, want);
    }

    #[test]
    fn allocator_signs_follow_the_conventions() {
        let mut alloc = CardAllocator::new();
        let hover = crate::RIG_MASS_KG * GRAVITY_MPS2;
        let base = alloc.allocate(&demand(hover, [0.0; 3]));
        assert_eq!(base.saturation, NO_FLAGS);
        let w = libm::sqrtf(hover / (4.0 * K_F));
        let want = f32::from(LEVEL_MIN)
            + (w - SPEED_AT_LEVEL_MIN) / (MAX_ROTOR_SPEED - SPEED_AT_LEVEL_MIN)
                * (f32::from(LEVEL_MAX) - f32::from(LEVEL_MIN));
        for l in base.levels.level {
            assert!((f32::from(l) - want).abs() <= 1.0, "{l} vs {want}");
        }
        let lv = base.levels.level;
        assert!(
            lv.iter().max().unwrap() - lv.iter().min().unwrap() <= 1,
            "{lv:?}"
        );

        let small = 0.01;
        for (axis, up) in [(0, [2, 3]), (1, [0, 2]), (2, [0, 3])] {
            for sign in [1.0f32, -1.0] {
                let mut t = [0.0; 3];
                t[axis] = sign * small;
                let out = alloc.allocate(&demand(hover, t));
                assert_eq!(out.saturation, NO_FLAGS, "axis {axis} sign {sign}");
                for line in 0..4 {
                    let rises = up.contains(&line) == (sign > 0.0);
                    let (now, was) = (out.levels.level[line], base.levels.level[line]);
                    assert!(
                        if rises { now > was } else { now < was },
                        "axis {axis} sign {sign} line {line}: {now} vs {was}"
                    );
                }
            }
        }
    }

    #[test]
    fn allocator_gives_up_yaw_first() {
        let mut alloc = CardAllocator::new();
        let hover = crate::RIG_MASS_KG * GRAVITY_MPS2;
        let (tx, tz) = (0.1, 10.0);
        let d = demand(hover, [tx, 0.0, tz]);
        let (u, sat) = alloc.thrusts(&d);
        assert!(sat.yaw && !sat.roll && !sat.pitch, "{sat:?}");
        let roll: f32 = ROTORS
            .iter()
            .zip(u)
            .map(|(r, t)| -r.position_m[1] * t)
            .sum();
        let pitch: f32 = ROTORS.iter().zip(u).map(|(r, t)| r.position_m[0] * t).sum();
        assert!((roll - tx).abs() < 1e-4, "roll {roll}");
        assert!(pitch.abs() < 1e-4, "pitch {pitch}");
        for t in u {
            assert!(t >= alloc.t_lo_n && t <= alloc.t_hi_n, "{u:?}");
        }
        for l in alloc.allocate(&d).levels.level {
            assert!((IDLE_LEVEL..=LEVEL_MAX).contains(&l));
        }
        let out = alloc.allocate(&demand(8.0 * alloc.t_hi_n, [0.0; 3]));
        assert!(out.saturation.thrust_high, "{:?}", out.saturation);
        assert_eq!(out.levels.level, [LEVEL_MAX; 4]);
    }

    #[test]
    fn the_level_map_runs_from_the_card_idle_speed_to_the_card_maximum() {
        assert_eq!(speed_rads(LEVEL_MIN), SPEED_AT_LEVEL_MIN);
        assert!((speed_rads(LEVEL_MAX) - MAX_ROTOR_SPEED).abs() < 1e-5 * MAX_ROTOR_SPEED);
        let a = CardAllocator::new();
        assert_eq!(level(a.t_lo_n), IDLE_LEVEL);
        assert_eq!(level(a.t_hi_n), LEVEL_MAX);
        assert_eq!(level(f32::NAN), IDLE_LEVEL);
    }

    #[test]
    fn roll_and_pitch_are_given_up_after_yaw_and_the_collective_is_only_lowered() {
        let alloc = CardAllocator::new();
        let hover = crate::RIG_MASS_KG * GRAVITY_MPS2;
        let (u, sat) = alloc.thrusts(&demand(hover, [10.0, 0.0, 0.0]));
        assert!(sat.roll && sat.pitch && !sat.yaw, "{sat:?}");
        for t in u {
            assert!(t >= alloc.t_lo_n && t <= alloc.t_hi_n, "{u:?}");
        }
        let (lo, hi) = (alloc.collective_min_n(), alloc.collective_max_n());
        for c in [1.2 * lo, hover, 0.9 * hi] {
            let (u, _) = alloc.thrusts(&demand(c, [0.3, -0.2, 0.0]));
            assert!(u.iter().sum::<f32>() <= c + 1e-3, "{c}: {u:?}");
        }
        let c = 0.98 * hi;
        let (u, sat) = alloc.thrusts(&demand(c, [0.3, 0.0, 0.0]));
        assert!(sat.thrust_high, "{sat:?}");
        assert!(u.iter().sum::<f32>() < c - 0.1, "{u:?}");
    }

    #[test]
    fn largest_fit_is_the_largest_step_inside_the_window_and_zero_when_none_fits() {
        let base = [1.0; 4];
        assert_eq!(largest_fit(&base, &[1.0, 0.0, 0.0, 0.0], 0.0, 3.0, 10.0), 2.0);
        assert_eq!(largest_fit(&base, &[1.0, 0.0, 0.0, 0.0], 0.0, 3.0, 1.5), 1.5);
        assert_eq!(largest_fit(&base, &[-1.0, 0.0, 0.0, 0.0], 0.0, 3.0, 10.0), 1.0);
        assert_eq!(largest_fit(&[5.0; 4], &[0.0; 4], 0.0, 3.0, 10.0), 0.0);
        assert_eq!(largest_fit(&[0.0, 3.0, 2.0, 2.0], &[1.0, 1.0, 0.0, 0.0], 1.0, 3.0, 10.0), 0.0);
    }
}
