use fw_core::params::{Apply, ParamDef};
use mavlink_device::ParamValue;
use mavlink_device::marv::MarvDevice;

const DEVICE: u8 = MarvDevice::MARV_DEVICE_RC as u8;

pub const CHANNELS: usize = 8;
const PER_CHANNEL: usize = 5;
const FUNCTIONS: usize = 4;

pub const COUNT: usize = CHANNELS * PER_CHANNEL + FUNCTIONS;

pub const RC_OFFSET: usize = crate::baro::COUNT
    + crate::mag::COUNT
    + crate::batt::COUNT
    + crate::imu::COUNT
    + crate::sd::COUNT;

pub const MAP_ROLL: &str = "RCMAP_ROLL";
pub const MAP_PITCH: &str = "RCMAP_PITCH";
pub const MAP_THROTTLE: &str = "RCMAP_THROTTLE";
pub const MAP_YAW: &str = "RCMAP_YAW";

const US_MIN: i32 = 800;
const US_MAX: i32 = 2200;

const fn channel(
    min: &'static str,
    trim: &'static str,
    max: &'static str,
    rev: &'static str,
    dz: &'static str,
) -> [ParamDef; PER_CHANNEL] {
    [
        ParamDef::i32(min, DEVICE, 1100, US_MIN, US_MAX, Apply::Live),
        ParamDef::i32(trim, DEVICE, 1500, US_MIN, US_MAX, Apply::Live),
        ParamDef::i32(max, DEVICE, 1900, US_MIN, US_MAX, Apply::Live),
        ParamDef::i32(rev, DEVICE, 0, 0, 1, Apply::Live),
        ParamDef::i32(dz, DEVICE, 0, 0, 200, Apply::Live),
    ]
}

const CH: [[ParamDef; PER_CHANNEL]; CHANNELS] = [
    channel("RC1_MIN", "RC1_TRIM", "RC1_MAX", "RC1_REVERSED", "RC1_DZ"),
    channel("RC2_MIN", "RC2_TRIM", "RC2_MAX", "RC2_REVERSED", "RC2_DZ"),
    channel("RC3_MIN", "RC3_TRIM", "RC3_MAX", "RC3_REVERSED", "RC3_DZ"),
    channel("RC4_MIN", "RC4_TRIM", "RC4_MAX", "RC4_REVERSED", "RC4_DZ"),
    channel("RC5_MIN", "RC5_TRIM", "RC5_MAX", "RC5_REVERSED", "RC5_DZ"),
    channel("RC6_MIN", "RC6_TRIM", "RC6_MAX", "RC6_REVERSED", "RC6_DZ"),
    channel("RC7_MIN", "RC7_TRIM", "RC7_MAX", "RC7_REVERSED", "RC7_DZ"),
    channel("RC8_MIN", "RC8_TRIM", "RC8_MAX", "RC8_REVERSED", "RC8_DZ"),
];

pub static TABLE: [ParamDef; COUNT] = build();

#[allow(clippy::indexing_slicing, reason = "the loops run exactly over the sources' lengths")]
const fn build() -> [ParamDef; COUNT] {
    let mut out = [CH[0][0]; COUNT];
    let mut n = 0;
    let mut c = 0;
    while c < CHANNELS {
        let mut k = 0;
        while k < PER_CHANNEL {
            out[n] = CH[c][k];
            n += 1;
            k += 1;
        }
        c += 1;
    }
    out[n] = ParamDef::i32(MAP_ROLL, DEVICE, 1, 1, CHANNELS as i32, Apply::Live);
    out[n + 1] = ParamDef::i32(MAP_PITCH, DEVICE, 2, 1, CHANNELS as i32, Apply::Live);
    out[n + 2] = ParamDef::i32(MAP_THROTTLE, DEVICE, 3, 1, CHANNELS as i32, Apply::Live);
    out[n + 3] = ParamDef::i32(MAP_YAW, DEVICE, 4, 1, CHANNELS as i32, Apply::Live);
    out
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Channel {
    pub min: i32,
    pub trim: i32,
    pub max: i32,
    pub reversed: bool,
    pub dz: i32,
}

const DEFAULT_CHANNEL: Channel = Channel {
    min: 1100,
    trim: 1500,
    max: 1900,
    reversed: false,
    dz: 0,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RcMap {
    pub channels: [Channel; CHANNELS],
    pub roll: i32,
    pub pitch: i32,
    pub throttle: i32,
    pub yaw: i32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Axes {
    pub x: i16,
    pub y: i16,
    pub z: i16,
    pub r: i16,
}

pub use fw_core::rc::Sticks;
pub use fw_core::rc::Switch3;

fn int(v: Option<ParamValue>, def: &ParamDef) -> i32 {
    match v {
        Some(ParamValue::I32(i)) => i,
        _ => match def.default {
            ParamValue::I32(i) => i,
            ParamValue::F32(_) => 0,
        },
    }
}

impl RcMap {
    pub fn from_values(values: &[Option<ParamValue>; COUNT]) -> Self {
        let mut channels = [DEFAULT_CHANNEL; CHANNELS];
        let mut get = values.iter().zip(TABLE.iter());
        for ch in &mut channels {
            let mut next = || get.next().map_or(0, |(v, d)| int(*v, d));
            ch.min = next();
            ch.trim = next();
            ch.max = next();
            ch.reversed = next() != 0;
            ch.dz = next();
        }
        let mut next = |default: i32| {
            let c = get.next().map_or(default, |(v, d)| int(*v, d));
            if (1..=CHANNELS as i32).contains(&c) {
                c
            } else {
                default
            }
        };
        let roll = next(1);
        let pitch = next(2);
        let throttle = next(3);
        let yaw = next(4);
        Self {
            channels,
            roll,
            pitch,
            throttle,
            yaw,
        }
    }

    pub fn defaults() -> Self {
        Self::from_values(&[None; COUNT])
    }

    fn channel(&self, number: i32) -> Channel {
        usize::try_from(number - 1)
            .ok()
            .and_then(|i| self.channels.get(i).copied())
            .unwrap_or(DEFAULT_CHANNEL)
    }

    pub fn sticks(&self, pwm: &[u16; 16]) -> Sticks {
        let at = |number: i32| {
            usize::try_from(number - 1)
                .ok()
                .and_then(|i| pwm.get(i).copied())
                .unwrap_or(0)
        };
        Sticks {
            roll_norm: angle_norm(at(self.roll), &self.channel(self.roll)),
            pitch_norm: angle_norm(at(self.pitch), &self.channel(self.pitch)),
            throttle_norm: range_norm(at(self.throttle), &self.channel(self.throttle)),
            yaw_norm: angle_norm(at(self.yaw), &self.channel(self.yaw)),
        }
    }

    pub fn axes(&self, pwm: &[u16; 16]) -> Axes {
        let s = self.sticks(pwm);
        Axes {
            x: scale(s.pitch_norm),
            y: scale(s.roll_norm),
            z: scale(s.throttle_norm),
            r: scale(s.yaw_norm),
        }
    }
}

const AXIS_MAX: i32 = 1000;

fn scale(x: f32) -> i16 {
    let y = x * AXIS_MAX as f32;
    let r = if y >= 0.0 {
        (y + 0.5) as i32
    } else {
        -((-y + 0.5) as i32)
    };
    r.clamp(-AXIS_MAX, AXIS_MAX) as i16
}

pub fn angle_norm(pwm: u16, ch: &Channel) -> f32 {
    if ch.max <= ch.min {
        return 0.0;
    }
    #[allow(clippy::manual_clamp, reason = "not `clamp`: it panics when MIN is above MAX")]
    let r = i32::from(pwm).max(ch.min).min(ch.max);
    let hi = ch.trim + ch.dz;
    let lo = ch.trim - ch.dz;
    let s = if ch.reversed { -1.0 } else { 1.0 };
    let v = if r > hi && ch.max != hi {
        s * (r - hi) as f32 / (ch.max - hi) as f32
    } else if r < lo && lo != ch.min {
        s * (r - lo) as f32 / (lo - ch.min) as f32
    } else {
        0.0
    };
    v.clamp(-1.0, 1.0)
}

pub fn range_norm(pwm: u16, ch: &Channel) -> f32 {
    if ch.max <= ch.min {
        return 0.0;
    }
    #[allow(clippy::manual_clamp, reason = "not `clamp`: it panics when MIN is above MAX")]
    let mut r = i32::from(pwm).max(ch.min).min(ch.max);
    if ch.reversed {
        r = ch.max - (r - ch.min);
    }
    let lo = ch.min + ch.dz;
    let v = if r > lo {
        (r - lo) as f32 / (ch.max - lo) as f32
    } else {
        0.0
    };
    v.clamp(0.0, 1.0)
}

pub const ARM_SWITCH_HIGH_US: u16 = 1800;

pub fn arm_switch(ch5_us: u16) -> bool {
    ch5_us > ARM_SWITCH_HIGH_US
}

pub const MARK_GAP_US: u64 = 1_000_000;

pub const MARK_HACC_MAX_CM: u32 = 9999;

#[derive(Clone, Copy, Debug, Default)]
pub struct MarkTracker {
    prev: Option<(bool, u64)>,
    count: u32,
}

impl MarkTracker {
    pub const fn new() -> Self {
        Self { prev: None, count: 0 }
    }

    pub fn update(&mut self, receiver: bool, ch9_us: u16, at_us: u64) -> Option<u32> {
        if !receiver {
            return None;
        }
        let on = arm_switch(ch9_us);
        let was = match self.prev {
            Some((was, t)) if at_us.saturating_sub(t) <= MARK_GAP_US => Some(was),
            _ => None,
        };
        self.prev = Some((on, at_us));
        if on && was == Some(false) {
            self.count = self.count.saturating_add(1);
            Some(self.count)
        } else {
            None
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MarkText {
    pub n: u32,
    pub pos: Option<(i32, i32, u32)>,
}

impl core::fmt::Display for MarkText {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self.pos {
            Some((lat, lon, hacc)) => {
                write!(f, "MARK {} {} {} {}", self.n, lat, lon, hacc.min(MARK_HACC_MAX_CM))
            }
            None => write!(f, "MARK {} NOFIX", self.n),
        }
    }
}

pub const fn mark_fix(fix_type: u8) -> bool {
    fix_type >= 3
}

pub const MODE_BAND_LOW_NORM: f32 = 1.0 / 3.0;
pub const MODE_BAND_HIGH_NORM: f32 = 2.0 / 3.0;

pub fn mode_switch(ch6_us: u16, ch: &Channel) -> Switch3 {
    let n = if ch6_us == 0 { 0.0 } else { range_norm(ch6_us, ch) };
    if n < MODE_BAND_LOW_NORM {
        Switch3::Low
    } else if n > MODE_BAND_HIGH_NORM {
        Switch3::High
    } else {
        Switch3::Middle
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use fw_core::params::Params;

    const fn ch(min: i32, trim: i32, max: i32, rev: i32, dz: i32) -> Channel {
        Channel {
            min,
            trim,
            max,
            reversed: rev != 0,
            dz,
        }
    }

    fn out(v: f32) -> i32 {
        i32::from(scale(v))
    }

    #[test]
    fn the_table_is_44_parameters_all_live_five_per_channel_then_the_four_function_maps() {
        assert_eq!(COUNT, 44);
        assert_eq!(TABLE.len(), 44);
        let mut it = TABLE.iter();
        for n in 1..=8 {
            for (suffix, default, min, max, calibration) in [
                ("MIN", 1100, 800, 2200, false),
                ("TRIM", 1500, 800, 2200, false),
                ("MAX", 1900, 800, 2200, false),
                ("REVERSED", 0, 0, 1, false),
                ("DZ", 0, 0, 200, false),
            ] {
                let d = it.next().unwrap();
                assert_eq!(d.name, std::format!("RC{n}_{suffix}"));
                assert_eq!(d.device, 7);
                assert_eq!(d.default, ParamValue::I32(default), "{}", d.name);
                assert_eq!(d.min, ParamValue::I32(min), "{}", d.name);
                assert_eq!(d.max, ParamValue::I32(max), "{}", d.name);
                assert_eq!(d.apply, Apply::Live, "{}", d.name);
                assert_eq!(d.calibration, calibration, "{}", d.name);
                assert!(!d.read_only);
            }
        }
        for (name, default) in [
            ("RCMAP_ROLL", 1),
            ("RCMAP_PITCH", 2),
            ("RCMAP_THROTTLE", 3),
            ("RCMAP_YAW", 4),
        ] {
            let d = it.next().unwrap();
            assert_eq!(d.name, name);
            assert_eq!(d.device, 7);
            assert_eq!(d.default, ParamValue::I32(default));
            assert_eq!(d.min, ParamValue::I32(1));
            assert_eq!(d.max, ParamValue::I32(8));
            assert_eq!(d.apply, Apply::Live);
            assert!(!d.calibration && !d.read_only);
        }
        assert!(it.next().is_none());
        assert!("RCMAP_THROTTLE".len() <= 16);
        Params::<COUNT>::new(&TABLE).unwrap();
    }

    #[test]
    fn reset_calibration_leaves_the_end_points_and_reset_all_resets_them() {
        use mavlink_device::{ParamName, ParamStore};
        let mut p = Params::<{ crate::COUNT }>::new(&crate::TABLE).unwrap();
        let min = p.find(&ParamName::new("RC1_MIN").unwrap()).unwrap();
        let off = p.find(&ParamName::new("MAG_OFFX").unwrap()).unwrap();
        p.set(min, ParamValue::I32(1000)).unwrap();
        p.set(off, ParamValue::F32(10.0)).unwrap();
        assert_eq!(p.reset_calibration(), 1);
        assert_eq!(p.get(off), Some(ParamValue::F32(0.0)));
        assert_eq!(p.get(min), Some(ParamValue::I32(1000)));
        p.set(off, ParamValue::F32(10.0)).unwrap();
        assert_eq!(p.reset_all(), 2);
        assert_eq!(p.get(off), Some(ParamValue::F32(0.0)));
        assert_eq!(p.get(min), Some(ParamValue::I32(1100)));
    }

    #[test]
    fn the_rc_table_keeps_its_place_in_the_firmware_table() {
        assert_eq!(RC_OFFSET, 26);
        for (i, d) in TABLE.iter().enumerate() {
            assert_eq!(crate::TABLE[RC_OFFSET + i].name, d.name);
            assert_eq!(crate::TABLE[RC_OFFSET + i].device, d.device);
            assert_eq!(crate::TABLE[RC_OFFSET + i].default, d.default);
        }
        assert_eq!(crate::TABLE[0].name, "BARO_ODR_HZ");
        assert_eq!(crate::TABLE[RC_OFFSET - 1].name, "LOG_BACKEND_TYPE");
    }

    #[test]
    fn angle_worked_examples_of_ardupilot_pwm_to_angle_dz_trim_divided_by_high_in() {
        let rows: &[(Channel, &[(u16, i32)])] = &[
            (
                ch(1100, 1500, 1900, 0, 0),
                &[
                    (1500, 0),
                    (1700, 500),
                    (1300, -500),
                    (1900, 1000),
                    (2012, 1000),
                    (1100, -1000),
                    (988, -1000),
                ],
            ),
            (
                ch(988, 1500, 2012, 0, 0),
                &[
                    (2012, 1000),
                    (1756, 500),
                    (1244, -500),
                    (1600, 195),
                    (1400, -195),
                    (988, -1000),
                ],
            ),
            (
                ch(988, 1500, 2012, 0, 20),
                &[
                    (1510, 0),
                    (1520, 0),
                    (1521, 2),
                    (1766, 500),
                    (1234, -500),
                    (2012, 1000),
                ],
            ),
            (
                ch(988, 1500, 2012, 1, 0),
                &[(1756, -500), (1244, 500), (2012, -1000)],
            ),
            (
                ch(1000, 1600, 2000, 0, 0),
                &[(1800, 500), (1300, -500), (1000, -1000), (2000, 1000)],
            ),
            (
                ch(1100, 1000, 1900, 0, 0),
                &[(1100, 111), (1550, 611), (1900, 1000)],
            ),
            (
                ch(1400, 1500, 1600, 0, 200),
                &[(1400, 0), (1500, 0), (1600, 0)],
            ),
            (
                ch(1900, 1500, 1100, 0, 0),
                &[(988, 0), (1500, 0), (2012, 0)],
            ),
        ];
        for (c, cases) in rows {
            for &(pwm, want) in *cases {
                assert_eq!(out(angle_norm(pwm, c)), want, "{c:?} pwm {pwm}");
            }
        }
    }

    #[test]
    fn range_worked_examples_of_ardupilot_pwm_to_range_dz_divided_by_high_in_trim_ignored() {
        let rows: &[(Channel, &[(u16, i32)])] = &[
            (
                ch(1100, 1500, 1900, 0, 0),
                &[(988, 0), (1100, 0), (1500, 500), (1900, 1000), (2012, 1000)],
            ),
            (
                ch(988, 1500, 2012, 0, 0),
                &[(988, 0), (1244, 250), (1500, 500), (2012, 1000)],
            ),
            (
                ch(988, 1500, 2012, 0, 30),
                &[(1018, 0), (1515, 500), (2012, 1000)],
            ),
            (
                ch(988, 1500, 2012, 1, 0),
                &[(988, 1000), (1244, 750), (2012, 0)],
            ),
            (
                ch(1400, 1500, 1600, 0, 200),
                &[(1400, 0), (1500, 0), (1600, 0)],
            ),
            (
                ch(1900, 1500, 1100, 0, 0),
                &[(988, 0), (1500, 0), (2012, 0)],
            ),
        ];
        for (c, cases) in rows {
            for &(pwm, want) in *cases {
                assert_eq!(out(range_norm(pwm, c)), want, "{c:?} pwm {pwm}");
            }
        }
    }

    fn report(first4: [u16; 4]) -> [u16; 16] {
        let mut p = [1500u16; 16];
        p[..4].copy_from_slice(&first4);
        p
    }

    #[test]
    fn the_map_example() {
        let mut map = RcMap::defaults();
        let pwm = report([1700, 1300, 1500, 1900]);
        let s = map.sticks(&pwm);
        assert_eq!(
            (out(s.roll_norm), out(s.pitch_norm), out(s.throttle_norm), out(s.yaw_norm)),
            (500, -500, 500, 1000)
        );
        assert_eq!(
            map.axes(&pwm),
            Axes {
                x: -500,
                y: 500,
                z: 500,
                r: 1000
            }
        );
        map.roll = 2;
        map.pitch = 1;
        let s = map.sticks(&pwm);
        assert_eq!((out(s.roll_norm), out(s.pitch_norm)), (-500, 500));
        map.roll = 1;
        map.yaw = 1;
        let s = map.sticks(&pwm);
        assert_eq!((out(s.roll_norm), out(s.yaw_norm)), (500, 500));
    }

    #[test]
    fn the_map_is_built_from_the_values_in_table_order() {
        let mut values = [None; COUNT];
        assert_eq!(RcMap::from_values(&values), RcMap::defaults());
        values[5] = Some(ParamValue::I32(900));
        values[8] = Some(ParamValue::I32(1));
        values[43] = Some(ParamValue::I32(8));
        let m = RcMap::from_values(&values);
        assert_eq!(m.channels[1].min, 900);
        assert!(m.channels[1].reversed);
        assert!(!m.channels[0].reversed);
        assert_eq!(m.yaw, 8);
        assert_eq!((m.roll, m.pitch, m.throttle), (1, 2, 3));
    }

    #[test]
    fn every_corner_of_the_ranges_and_every_input_is_well_defined() {
        for min in [800, 2200] {
            for trim in [800, 2200] {
                for max in [800, 2200] {
                    for rev in [0, 1] {
                        for dz in [0, 200] {
                            let c = ch(min, trim, max, rev, dz);
                            let mut prev_a = f32::MIN;
                            let mut prev_r = f32::MIN;
                            for pwm in 0..=u16::MAX {
                                let a = angle_norm(pwm, &c);
                                let r = range_norm(pwm, &c);
                                assert!(a.is_finite() && (-1.0..=1.0).contains(&a), "{c:?} {pwm}");
                                assert!(r.is_finite() && (0.0..=1.0).contains(&r), "{c:?} {pwm}");
                                if rev == 0 {
                                    assert!(a >= prev_a && r >= prev_r, "{c:?} {pwm}");
                                }
                                prev_a = a;
                                prev_r = r;
                                let n = ch(c.min, c.trim, c.max, 1 - rev, c.dz);
                                assert_eq!(angle_norm(pwm, &n), -a, "{c:?} {pwm}");
                                if c.max > c.min {
                                    let r = i32::from(pwm).max(c.min).min(c.max);
                                    let mirrored = u16::try_from(c.max - (r - c.min)).unwrap();
                                    assert_eq!(range_norm(pwm, &n), range_norm(mirrored, &c), "{c:?} {pwm}");
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn a_function_map_outside_1_to_8_reads_as_the_functions_default() {
        let mut values = [None; COUNT];
        let first_function = CHANNELS * PER_CHANNEL;
        values[first_function] = Some(ParamValue::I32(9));
        values[first_function + 1] = Some(ParamValue::I32(0));
        let m = RcMap::from_values(&values);
        assert_eq!((m.roll, m.pitch, m.throttle, m.yaw), (1, 2, 3, 4));
    }

    #[test]
    fn the_dead_zone_gives_zero() {
        for (min, trim, max, dz) in [(1100, 1500, 1900, 50), (988, 1500, 2012, 200)] {
            let c = ch(min, trim, max, 0, dz);
            for pwm in (trim - dz)..=(trim + dz) {
                assert_eq!(angle_norm(u16::try_from(pwm).unwrap(), &c), 0.0);
            }
            for pwm in 0..=(min + dz) {
                assert_eq!(range_norm(u16::try_from(pwm).unwrap(), &c), 0.0);
            }
        }
    }

    #[test]
    fn the_axes_are_scaled_and_rounded_away_from_zero() {
        assert_eq!(scale(0.0), 0);
        assert_eq!(scale(0.0005), 1);
        assert_eq!(scale(-0.0005), -1);
        assert_eq!(scale(1.0), 1000);
        assert_eq!(scale(-1.0), -1000);
    }

    #[test]
    fn the_arm_switch_is_on_strictly_above_1800_ardupilots_aux_switch_pwm_trigger_high_and_a_missing_channel_is_off() {
        assert!(!arm_switch(1800));
        assert!(arm_switch(1801));
        assert!(!arm_switch(0));
        assert!(arm_switch(2000));
    }

    fn mode_at(pwm: u16, min: i32, max: i32, reversed: bool) -> Switch3 {
        mode_switch(pwm, &ch(min, (min + max) / 2, max, i32::from(reversed), 0))
    }

    #[test]
    fn the_mode_switch_decodes_thirds_with_edges_in_the_middle() {
        let (min, max) = (1100, 1700);
        let at = |pwm: u16| mode_at(pwm, min, max, false);
        assert_eq!(range_norm(1300, &ch(min, 1400, max, 0, 0)), MODE_BAND_LOW_NORM);
        assert_eq!(range_norm(1500, &ch(min, 1400, max, 0, 0)), MODE_BAND_HIGH_NORM);
        assert_eq!(at(1300), Switch3::Middle);
        assert_eq!(at(1500), Switch3::Middle);
        assert_eq!(at(1299), Switch3::Low);
        assert_eq!(at(1301), Switch3::Middle);
        assert_eq!(at(1499), Switch3::Middle);
        assert_eq!(at(1501), Switch3::High);
        assert_eq!(at(1100), Switch3::Low);
        assert_eq!(at(1700), Switch3::High);
        assert_eq!(at(900), Switch3::Low);
        assert_eq!(at(2100), Switch3::High);
        assert_eq!(mode_at(1100, min, max, true), Switch3::High);
        assert_eq!(mode_at(1700, min, max, true), Switch3::Low);
        assert_eq!(mode_at(1400, min, max, true), Switch3::Middle);
    }

    #[test]
    fn an_absent_or_invalid_channel_6_is_low() {
        assert_eq!(mode_at(0, 1100, 1900, false), Switch3::Low);
        assert_eq!(mode_at(0, 1100, 1900, true), Switch3::Low);
        assert_eq!(mode_switch(0, &DEFAULT_CHANNEL), Switch3::Low);
        for (min, max) in [(1900, 1100), (1500, 1500)] {
            for pwm in [0, 1100, 1500, 1900, 2100] {
                assert_eq!(mode_at(pwm, min, max, false), Switch3::Low);
                assert_eq!(mode_at(pwm, min, max, true), Switch3::Low);
            }
        }
    }

    #[test]
    fn marks_count_rising_edges_only() {
        let mut m = MarkTracker::new();
        let mut t = 0u64;
        let mut step = |m: &mut MarkTracker, us: u16| {
            t += 100_000;
            m.update(true, us, t)
        };
        assert_eq!(step(&mut m, 1000), None);
        assert_eq!(step(&mut m, 2000), Some(1));
        assert_eq!(step(&mut m, 2000), None);
        assert_eq!(step(&mut m, 1000), None);
        assert_eq!(step(&mut m, 1800), None);
        assert_eq!(step(&mut m, 1801), Some(2));
    }

    #[test]
    fn a_switch_already_high_at_the_first_report_or_after_a_gap_is_no_mark() {
        let mut m = MarkTracker::new();
        assert_eq!(m.update(true, 2000, 0), None);
        assert_eq!(m.update(true, 2000, 100_000), None);
        assert_eq!(m.update(true, 1000, 200_000), None);
        assert_eq!(m.update(true, 2000, 300_000), Some(1));
        assert_eq!(m.update(true, 1000, 400_000), None);
        assert_eq!(m.update(true, 2000, 400_000 + MARK_GAP_US + 1), None);
        assert_eq!(m.update(true, 1000, 400_000 + MARK_GAP_US + 2), None);
        assert_eq!(m.update(true, 2000, 400_000 + MARK_GAP_US + 3), Some(2));
    }

    #[test]
    fn other_sources_are_ignored() {
        let mut m = MarkTracker::new();
        assert_eq!(m.update(true, 1000, 0), None);
        assert_eq!(m.update(false, 2000, 100), None);
        assert_eq!(m.update(false, 1000, 200), None);
        assert_eq!(m.update(true, 2000, 300), Some(1));
    }

    #[test]
    fn mark_text_formats_and_fits() {
        let t = |n, pos| std::format!("{}", MarkText { n, pos });
        assert_eq!(t(3, Some((261886799, -981234567, 120))), "MARK 3 261886799 -981234567 120");
        assert_eq!(t(7, None), "MARK 7 NOFIX");
        assert_eq!(t(1, Some((-1, -2, 50_000))), "MARK 1 -1 -2 9999");
        let worst = t(u32::MAX, Some((i32::MIN, i32::MIN, u32::MAX)));
        assert!(worst.len() <= 50, "{worst}");
        assert!(mark_fix(3) && mark_fix(4) && !mark_fix(2) && !mark_fix(1));
    }
}
