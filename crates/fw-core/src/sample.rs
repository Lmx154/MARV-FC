#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BaroReading {
    pub pressure_pa: f32,
    pub temperature_c: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MagReading {
    pub field_ut: [f32; 3],
    pub temperature_c: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MagExpected {
    pub strength_ut: f32,
    pub inclination_rad: f32,
    pub tol_strength_frac: f32,
    pub tol_inclination_rad: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GnssReading {
    pub fix_type: u8,
    pub lat_e7: Option<i32>,
    pub lon_e7: Option<i32>,
    pub alt_mm: Option<i32>,
    pub speed_mm_s: Option<u32>,
    pub course_cdeg: Option<u16>,
    pub sats_used: Option<u8>,
    pub hdop_x100: Option<u16>,
    pub vdop_x100: Option<u16>,
    pub time: Option<UtcTime>,
    pub date: Option<UtcDate>,
    pub lat_std_mm: Option<u32>,
    pub lon_std_mm: Option<u32>,
    pub alt_std_mm: Option<u32>,
    pub vel_ned_mm_s: Option<[i32; 3]>,
}

pub fn horizontal_std_mm(lat_std_mm: Option<u32>, lon_std_mm: Option<u32>) -> Option<u32> {
    let (lat, lon) = (u64::from(lat_std_mm?), u64::from(lon_std_mm?));
    Some(u32::try_from((lat * lat).saturating_add(lon * lon).isqrt()).unwrap_or(u32::MAX))
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UtcTime {
    pub hour: u8,
    pub minute: u8,
    pub second: u8,
    pub millis: u16,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UtcDate {
    pub year: u16,
    pub month: u8,
    pub day: u8,
}

impl BaroReading {
    pub const fn sample(self, t_us: u64, seq: u32) -> BaroSample {
        BaroSample {
            reading: self,
            t_us,
            seq,
        }
    }
}

impl MagReading {
    pub const fn sample(self, t_us: u64, seq: u32) -> MagSample {
        MagSample {
            reading: self,
            t_us,
            seq,
            expected: None,
        }
    }
}

impl GnssReading {
    pub const fn sample(self, t_us: u64, seq: u32) -> GnssSample {
        GnssSample {
            reading: self,
            t_us,
            seq,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BaroSample {
    pub reading: BaroReading,
    pub t_us: u64,
    pub seq: u32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MagSample {
    pub reading: MagReading,
    pub t_us: u64,
    pub seq: u32,
    pub expected: Option<MagExpected>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GnssSample {
    pub reading: GnssReading,
    pub t_us: u64,
    pub seq: u32,
}

#[cfg(test)]
mod tests {
    use super::*;

    const BARO: BaroReading = BaroReading {
        pressure_pa: 101_325.5,
        temperature_c: 24.25,
    };
    const MAG: MagReading = MagReading {
        field_ut: [21.5, -3.25, 40.125],
        temperature_c: 30.5,
    };
    const GNSS: GnssReading = GnssReading {
        fix_type: 3,
        lat_e7: Some(254_000_001),
        lon_e7: Some(-801_000_002),
        alt_mm: Some(12_345),
        speed_mm_s: Some(1_234),
        course_cdeg: Some(35_999),
        sats_used: Some(11),
        hdop_x100: Some(87),
        vdop_x100: Some(132),
        time: Some(UtcTime {
            hour: 12,
            minute: 34,
            second: 5,
            millis: 200,
        }),
        date: Some(UtcDate {
            year: 2026,
            month: 11,
            day: 20,
        }),
        lat_std_mm: Some(1200),
        lon_std_mm: Some(900),
        alt_std_mm: Some(2500),
        vel_ned_mm_s: Some([1_000, -2_000, 3_000]),
    };

    #[test]
    fn each_reading_becomes_its_sample_with_its_time_and_seq() {
        let b = BARO.sample(1_000_123, 7);
        assert_eq!((b.reading, b.t_us, b.seq), (BARO, 1_000_123, 7));
        let m = MAG.sample(2_000_456, u32::MAX);
        assert_eq!((m.reading, m.t_us, m.seq), (MAG, 2_000_456, u32::MAX));
        assert_eq!(m.expected, None);
        let g = GNSS.sample(u64::MAX, 0);
        assert_eq!((g.reading, g.t_us, g.seq), (GNSS, u64::MAX, 0));
    }

    fn fresh_once<T: Copy + PartialEq + core::fmt::Debug>(initial: T, a: T, b: T, c: T) {
        let cell = crate::xcore::TripleBuffer::new(initial);
        let (mut w, mut r) = (cell.take_writer().unwrap(), cell.take_reader().unwrap());
        assert_eq!(r.read(), (initial, false));
        w.write(a);
        assert_eq!(r.read(), (a, true));
        assert_eq!(r.read(), (a, false));
        assert_eq!(r.read(), (a, false));
        w.write(b);
        w.write(c);
        assert_eq!(r.read(), (c, true));
        assert_eq!(r.read(), (c, false));
    }

    #[test]
    fn a_sample_is_fresh_once_on_the_flight_side() {
        fresh_once(
            BARO.sample(0, 0),
            BARO.sample(10, 1),
            BARO.sample(20, 2),
            BARO.sample(30, 3),
        );
        fresh_once(
            MAG.sample(0, 0),
            MAG.sample(10, 1),
            MAG.sample(20, 2),
            MAG.sample(30, 3),
        );
        fresh_once(
            GNSS.sample(0, 0),
            GNSS.sample(10, 1),
            GNSS.sample(20, 2),
            GNSS.sample(30, 3),
        );
    }

    #[test]
    fn horizontal_std_needs_both_and_does_not_overflow() {
        assert_eq!(horizontal_std_mm(Some(3000), Some(4000)), Some(5000));
        assert_eq!(horizontal_std_mm(Some(1), Some(1)), Some(1));
        assert_eq!(horizontal_std_mm(Some(0), Some(0)), Some(0));
        assert_eq!(horizontal_std_mm(Some(3000), None), None);
        assert_eq!(horizontal_std_mm(None, Some(4000)), None);
        assert_eq!(horizontal_std_mm(None, None), None);
        assert_eq!(horizontal_std_mm(Some(u32::MAX), Some(0)), Some(u32::MAX));
        assert_eq!(
            horizontal_std_mm(Some(u32::MAX), Some(u32::MAX)),
            Some(u32::MAX)
        );
    }
}
