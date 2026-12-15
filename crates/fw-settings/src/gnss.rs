use fw_core::params::{Apply, Candidate, ParamDef};
use fw_core::sample::{GnssReading, UtcDate, UtcTime};
use mavlink_device::marv::MarvDevice;
use sam_m10q::{Config, Constellations, Pvt, ValSet};

const DEVICE: u8 = MarvDevice::MARV_DEVICE_GNSS as u8;

pub const RATE_MS: &str = "GPS_RATE_MS";

pub const SET: &str = "GPS_GNSS";

pub const COUNT: usize = 1;

pub const SET_COUNT: usize = 1;

pub static TABLE: [ParamDef; COUNT] = [ParamDef::i32(
    RATE_MS,
    DEVICE,
    200,
    100,
    1000,
    Apply::Configure,
)];

pub static SET_TABLE: [ParamDef; SET_COUNT] = [ParamDef::i32(SET, DEVICE, 0, 0, 2, Apply::Configure)];

const MAVLINK_FIX_TYPE_NO_FIX: u8 = 1;
const MAVLINK_FIX_TYPE_3D: u8 = 3;
const NANOS_PER_MILLI: i32 = 1_000_000;
const HEAD_MOT_UNITS_PER_CDEG: i32 = 1000;
const CDEG_PER_TURN: i32 = 36_000;
const WHOLE_SECOND_MS: u32 = 1000;

const BAD_RATE: &str = "not 100, 200, 500 or 1000";
const BAD_SET: &str = "not 0, 1 or 2";

pub fn constellations(value: Option<i32>) -> Constellations {
    match value {
        Some(1) => Constellations::GpsGal,
        Some(2) => Constellations::GpsGalGlo,
        _ => Constellations::GpsGalBdsQzss,
    }
}

fn fits(ms: u16, set: Constellations) -> Result<(), &'static str> {
    if ms >= set.min_meas_rate_ms() {
        return Ok(());
    }
    Err(match set {
        Constellations::GpsGalBdsQzss => "100 ms too fast for GPS_GNSS 0",
        Constellations::GpsGal => "100 ms too fast for GPS_GNSS 1",
        Constellations::GpsGalGlo => "100 ms too fast for GPS_GNSS 2",
    })
}

pub fn validate(candidate: &Candidate<'_>) -> Result<(), &'static str> {
    let ms = match candidate.i32(RATE_MS) {
        Some(v @ (100 | 200 | 500 | 1000)) => u16::try_from(v).map_err(|_| BAD_RATE)?,
        _ => return Err(BAD_RATE),
    };
    let set = match candidate.i32(SET) {
        Some(0) | None => Constellations::GpsGalBdsQzss,
        Some(1) => Constellations::GpsGal,
        Some(2) => Constellations::GpsGalGlo,
        Some(_) => return Err(BAD_SET),
    };
    fits(ms, set)
}

pub fn rate_ms(value: Option<i32>) -> Result<u16, &'static str> {
    match value {
        Some(v @ (100 | 200 | 500 | 1000)) => u16::try_from(v).map_err(|_| BAD_RATE),
        _ => Err(BAD_RATE),
    }
}

pub fn rate_and_set(rate: Option<i32>, set: Option<i32>) -> Result<(u16, Constellations), &'static str> {
    let ms = rate_ms(rate)?;
    let set = constellations(set);
    fits(ms, set)?;
    Ok((ms, set))
}

pub fn config(ms: u16, set: Constellations) -> Config {
    Config {
        meas_rate_ms: ms,
        constellations: set,
        candidate_bauds: [115_200, 9_600, 38_400],
        ..Config::default()
    }
}

pub const CORE0_EDGE_STAMP: &str = "CORE0_EDGE_STAMP";

pub const CORE0_COUNT: usize = 1;

pub const CORE0_AT: usize = SLOW_AT - CORE0_COUNT;

pub static CORE0_TABLE: [ParamDef; CORE0_COUNT] = [ParamDef::i32(CORE0_EDGE_STAMP, 0, 1, 0, 1, Apply::Reboot)];

pub fn core0_edge_stamp(value: Option<i32>) -> bool {
    value != Some(0)
}

pub const SLOW_EDGE_TIME: &str = "SLOW_EDGE_TIME";

pub const SLOW_COUNT: usize = 1;

pub const SLOW_AT: usize = EPOCH_AT - SLOW_COUNT;

pub static SLOW_TABLE: [ParamDef; SLOW_COUNT] = [ParamDef::i32(SLOW_EDGE_TIME, 0, 1, 0, 1, Apply::Reboot)];

pub fn slow_edge_time(value: Option<i32>) -> bool {
    value != Some(0)
}

pub const EPOCH: &str = "GNSS_EPOCH";

pub const EPOCH_COUNT: usize = 1;

pub const EPOCH_AT: usize = crate::sd::ARM_AT - EPOCH_COUNT;

pub static EPOCH_TABLE: [ParamDef; EPOCH_COUNT] = [ParamDef::i32(EPOCH, 0, 1, 0, 1, Apply::Reboot)];

pub fn epoch(value: Option<i32>) -> bool {
    value != Some(0)
}

pub const KEY_RATE_TIMEREF: u32 = 0x2021_0003;
pub const KEY_TP_PULSE_DEF: u32 = 0x2005_0023;
pub const KEY_TP_PULSE_LENGTH_DEF: u32 = 0x2005_0030;
pub const KEY_TP_PERIOD_TP1: u32 = 0x4005_0002;
pub const KEY_TP_PERIOD_LOCK_TP1: u32 = 0x4005_0003;
pub const KEY_TP_LEN_TP1: u32 = 0x4005_0004;
pub const KEY_TP_LEN_LOCK_TP1: u32 = 0x4005_0005;
pub const KEY_TP_TP1_ENA: u32 = 0x1005_0007;
pub const KEY_TP_SYNC_GNSS_TP1: u32 = 0x1005_0008;
pub const KEY_TP_USE_LOCKED_TP1: u32 = 0x1005_0009;
pub const KEY_TP_ALIGN_TO_TOW_TP1: u32 = 0x1005_000a;
pub const KEY_TP_POL_TP1: u32 = 0x1005_000b;
pub const KEY_TP_TIMEGRID_TP1: u32 = 0x2005_000c;
pub const KEY_MSGOUT_UBX_TIM_TP_UART1: u32 = 0x2091_017e;

pub const TIME_GPS: u32 = 1;
pub const PULSE_DEF_PERIOD: u32 = 0;
pub const PULSE_LENGTH_DEF_LENGTH: u32 = 1;
pub const TP_PERIOD_US: u32 = 1_000_000;
pub const TP_LEN_UNLOCKED_US: u32 = 0;
pub const TP_LEN_LOCKED_US: u32 = 100_000;
pub const TIM_TP_PER_EPOCH: u32 = 1;

pub const TIMING_PAIRS: [(u32, u32); 14] = [
    (KEY_RATE_TIMEREF, TIME_GPS),
    (KEY_TP_PULSE_DEF, PULSE_DEF_PERIOD),
    (KEY_TP_PULSE_LENGTH_DEF, PULSE_LENGTH_DEF_LENGTH),
    (KEY_TP_PERIOD_TP1, TP_PERIOD_US),
    (KEY_TP_PERIOD_LOCK_TP1, TP_PERIOD_US),
    (KEY_TP_LEN_TP1, TP_LEN_UNLOCKED_US),
    (KEY_TP_LEN_LOCK_TP1, TP_LEN_LOCKED_US),
    (KEY_TP_TP1_ENA, 1),
    (KEY_TP_SYNC_GNSS_TP1, 1),
    (KEY_TP_USE_LOCKED_TP1, 1),
    (KEY_TP_ALIGN_TO_TOW_TP1, 1),
    (KEY_TP_POL_TP1, 1),
    (KEY_TP_TIMEGRID_TP1, TIME_GPS),
    (KEY_MSGOUT_UBX_TIM_TP_UART1, TIM_TP_PER_EPOCH),
];

pub fn timing() -> Option<ValSet> {
    let mut set = ValSet::new();
    for (key, value) in TIMING_PAIRS {
        set.push(key, value)?;
    }
    Some(set)
}

#[allow(clippy::indexing_slicing, reason = "the loop runs exactly over TIMING_PAIRS")]
const fn timing_payload_len() -> usize {
    let mut len = 4;
    let mut i = 0;
    while i < TIMING_PAIRS.len() {
        len += 4 + match sam_m10q::config::key_size(TIMING_PAIRS[i].0) {
            Some(size) => size,
            None => 0,
        };
        i += 1;
    }
    len
}

pub const TIMING_FRAME_LEN: usize = 8 + timing_payload_len();

#[allow(clippy::indexing_slicing, reason = "every index is below TIMING_FRAME_LEN, checked at compile time")]
const fn timing_frame() -> [u8; TIMING_FRAME_LEN] {
    let mut f = [0u8; TIMING_FRAME_LEN];
    let payload = TIMING_FRAME_LEN - 8;
    let head = [0xB5, 0x62, 0x06, 0x8A, payload as u8, (payload >> 8) as u8, 0, sam_m10q::config::LAYER_RAM, 0, 0];
    let mut at = 0;
    while at < head.len() {
        f[at] = head[at];
        at += 1;
    }
    let mut i = 0;
    while i < TIMING_PAIRS.len() {
        let (key, value) = TIMING_PAIRS[i];
        let size = match sam_m10q::config::key_size(key) {
            Some(size) => size,
            None => 0,
        };
        let mut b = 0;
        while b < 4 + size {
            f[at] = if b < 4 { (key >> (8 * b)) as u8 } else { (value >> (8 * (b - 4))) as u8 };
            at += 1;
            b += 1;
        }
        i += 1;
    }
    let (mut ck_a, mut ck_b) = (0u8, 0u8);
    let mut c = 2;
    while c < at {
        ck_a = ck_a.wrapping_add(f[c]);
        ck_b = ck_b.wrapping_add(ck_a);
        c += 1;
    }
    f[at] = ck_a;
    f[at + 1] = ck_b;
    f
}

pub static TIMING_FRAME: [u8; TIMING_FRAME_LEN] = timing_frame();

fn utc_time(pvt: &Pvt) -> UtcTime {
    UtcTime {
        hour: pvt.hour,
        minute: pvt.min,
        second: pvt.sec,
        millis: u16::try_from((pvt.nano.max(0) / NANOS_PER_MILLI).min(999)).unwrap_or(0),
    }
}

pub fn reading(pvt: &Pvt) -> GnssReading {
    let fix = pvt.is_3d_fix_ok();
    GnssReading {
        fix_type: if fix { MAVLINK_FIX_TYPE_3D } else { MAVLINK_FIX_TYPE_NO_FIX },
        lat_e7: fix.then_some(pvt.lat),
        lon_e7: fix.then_some(pvt.lon),
        alt_mm: fix.then_some(pvt.h_msl),
        speed_mm_s: fix.then(|| u32::try_from(pvt.g_speed.max(0)).unwrap_or(0)),
        course_cdeg: fix.then(|| {
            u16::try_from((pvt.head_mot / HEAD_MOT_UNITS_PER_CDEG).rem_euclid(CDEG_PER_TURN)).unwrap_or(0)
        }),
        sats_used: Some(pvt.num_sv),
        hdop_x100: None,
        vdop_x100: None,
        time: (pvt.valid & Pvt::VALID_TIME != 0).then_some(utc_time(pvt)),
        date: (pvt.valid & Pvt::VALID_DATE != 0).then_some(UtcDate {
            year: pvt.year,
            month: pvt.month,
            day: pvt.day,
        }),
        lat_std_mm: fix.then_some(pvt.h_acc),
        lon_std_mm: fix.then_some(pvt.h_acc),
        alt_std_mm: fix.then_some(pvt.v_acc),
        vel_ned_mm_s: fix.then_some([pvt.vel_n, pvt.vel_e, pvt.vel_d]),
    }
}

pub const CONFIGURE_RETRY_MS: u64 = 5000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RetryReport {
    Quiet,
    Warn,
    Applied {
        tries: u32,
    },
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Retry {
    tries: u32,
    due_ms: Option<u64>,
}

impl Retry {
    pub fn begin(&mut self, retry: bool) -> u32 {
        if !retry {
            self.tries = 0;
        }
        self.tries = self.tries.saturating_add(1);
        self.due_ms = None;
        self.tries
    }

    pub fn end(&mut self, ok: bool, now_ms: u64) -> RetryReport {
        if ok {
            self.due_ms = None;
            return match self.tries {
                0 | 1 => RetryReport::Quiet,
                tries => RetryReport::Applied { tries },
            };
        }
        self.due_ms = Some(now_ms.saturating_add(CONFIGURE_RETRY_MS));
        if self.tries <= 1 {
            RetryReport::Warn
        } else {
            RetryReport::Quiet
        }
    }

    pub fn due(&self, now_ms: u64) -> bool {
        self.due_ms.is_some_and(|t| now_ms >= t)
    }
}

pub const PPS_MAX_AGE_US: u64 = 1_000_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PpsPair {
    pub edge_us: u64,
    pub latency_us: i32,
    pub pulses: u32,
    pub unpaired: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct LatestEdge {
    board_us: u64,
    used_by_a_fix: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pps {
    edge: Option<LatestEdge>,
    pub pulses: u32,
    pub paired: u32,
    pub unpaired: u32,
    pub last_us: i32,
    pub min_us: i32,
    pub max_us: i32,
}

impl Pps {
    pub const ZERO: Self = Self {
        edge: None,
        pulses: 0,
        paired: 0,
        unpaired: 0,
        last_us: 0,
        min_us: 0,
        max_us: 0,
    };

    pub fn edge(&mut self, t_us: u64) {
        if matches!(self.edge, Some(LatestEdge { used_by_a_fix: false, .. })) {
            self.unpaired = self.unpaired.saturating_add(1);
        }
        self.edge = Some(LatestEdge { board_us: t_us, used_by_a_fix: false });
        self.pulses = self.pulses.saturating_add(1);
    }

    pub fn fix(&mut self, tow_ms: u32, t_us: u64) -> Option<PpsPair> {
        if !tow_ms.is_multiple_of(WHOLE_SECOND_MS) {
            return None;
        }
        let Some(LatestEdge { board_us: edge_us, used_by_a_fix: false }) =
            self.edge.filter(|e| e.board_us <= t_us && t_us - e.board_us < PPS_MAX_AGE_US)
        else {
            self.unpaired = self.unpaired.saturating_add(1);
            return None;
        };
        self.edge = Some(LatestEdge { board_us: edge_us, used_by_a_fix: true });
        let latency_us = i32::try_from(t_us - edge_us).unwrap_or(i32::MAX);
        self.last_us = latency_us;
        self.min_us = if self.paired == 0 { latency_us } else { self.min_us.min(latency_us) };
        self.max_us = if self.paired == 0 { latency_us } else { self.max_us.max(latency_us) };
        self.paired = self.paired.saturating_add(1);
        Some(PpsPair {
            edge_us,
            latency_us,
            pulses: self.pulses,
            unpaired: self.unpaired,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use fw_core::params::Params;
    use mavlink_device::{ParamError, ParamStore, ParamValue};

    const ALLOWED: [u16; 4] = sam_m10q::config::MEAS_RATES_MS;
    const SETS: [Constellations; 3] = [
        Constellations::GpsGalBdsQzss,
        Constellations::GpsGal,
        Constellations::GpsGalGlo,
    ];
    const RATE_AT: usize = 80;
    const SET_AT: usize = crate::batt::FS_AT - 1 - crate::flight::COUNT;

    fn store() -> Params<{ crate::COUNT }> {
        let mut p = Params::<{ crate::COUNT }>::new(&crate::TABLE).unwrap();
        assert!(p.set_validator(DEVICE, validate));
        p
    }

    #[test]
    fn the_core0_edge_stamp_is_last_before_the_slow_edge_time_reboot_class_on_by_default_and_only_0_turns_it_off() {
        let def = &crate::TABLE[CORE0_AT];
        assert_eq!(CORE0_AT, crate::COUNT - 14);
        assert_eq!((def.name, def.apply, def.device, def.calibration), (CORE0_EDGE_STAMP, Apply::Reboot, 0, false));
        assert_eq!((def.default, def.min, def.max), (ParamValue::I32(1), ParamValue::I32(0), ParamValue::I32(1)));
        assert!(CORE0_EDGE_STAMP.len() <= 16);
        assert!(core0_edge_stamp(None));
        assert!(core0_edge_stamp(Some(1)));
        assert!(!core0_edge_stamp(Some(0)));
        let mut p = Params::<{ crate::COUNT }>::new(&crate::TABLE).unwrap();
        let i = p.find(&mavlink_device::ParamName::new(CORE0_EDGE_STAMP).unwrap()).unwrap();
        assert_eq!(p.set(i, ParamValue::I32(2)), Err(ParamError::OutOfRange));
        assert_eq!(p.set(i, ParamValue::I32(0)), Ok(ParamValue::I32(0)));
    }

    #[test]
    fn the_slow_edge_time_is_last_before_the_gnss_epoch_reboot_class_on_by_default_and_only_0_turns_it_off() {
        let def = &crate::TABLE[SLOW_AT];
        assert_eq!(SLOW_AT, crate::COUNT - 13);
        assert_eq!((def.name, def.apply, def.device, def.calibration), (SLOW_EDGE_TIME, Apply::Reboot, 0, false));
        assert_eq!((def.default, def.min, def.max), (ParamValue::I32(1), ParamValue::I32(0), ParamValue::I32(1)));
        assert!(SLOW_EDGE_TIME.len() <= 16);
        assert!(slow_edge_time(None));
        assert!(slow_edge_time(Some(1)));
        assert!(!slow_edge_time(Some(0)));
        let mut p = Params::<{ crate::COUNT }>::new(&crate::TABLE).unwrap();
        let i = p.find(&mavlink_device::ParamName::new(SLOW_EDGE_TIME).unwrap()).unwrap();
        assert_eq!(p.set(i, ParamValue::I32(2)), Err(ParamError::OutOfRange));
        assert_eq!(p.set(i, ParamValue::I32(0)), Ok(ParamValue::I32(0)));
    }

    #[test]
    fn the_gnss_epoch_is_last_before_the_log_arm_check_reboot_class_on_by_default_and_only_0_turns_it_off() {
        let def = &crate::TABLE[EPOCH_AT];
        assert_eq!(EPOCH_AT, crate::COUNT - 12);
        assert_eq!((def.name, def.apply, def.device, def.calibration), (EPOCH, Apply::Reboot, 0, false));
        assert_eq!((def.default, def.min, def.max), (ParamValue::I32(1), ParamValue::I32(0), ParamValue::I32(1)));
        assert!(EPOCH.len() <= 16);
        assert!(epoch(None));
        assert!(epoch(Some(1)));
        assert!(!epoch(Some(0)));
        let mut p = Params::<{ crate::COUNT }>::new(&crate::TABLE).unwrap();
        let i = p.find(&mavlink_device::ParamName::new(EPOCH).unwrap()).unwrap();
        assert_eq!(p.set(i, ParamValue::I32(2)), Err(ParamError::OutOfRange));
        assert_eq!(p.set(i, ParamValue::I32(0)), Ok(ParamValue::I32(0)));
    }

    #[test]
    fn the_timing_valset_is_gps_time_a_1_s_pulse_rising_at_the_top_of_the_gps_second_only_when_locked_and_tim_tp_out() {
        let set = timing().unwrap();
        let want: [(u32, &[u8]); 14] = [
            (0x2021_0003, &[1]),
            (0x2005_0023, &[0]),
            (0x2005_0030, &[1]),
            (0x4005_0002, &1_000_000u32.to_le_bytes()),
            (0x4005_0003, &1_000_000u32.to_le_bytes()),
            (0x4005_0004, &0u32.to_le_bytes()),
            (0x4005_0005, &100_000u32.to_le_bytes()),
            (0x1005_0007, &[1]),
            (0x1005_0008, &[1]),
            (0x1005_0009, &[1]),
            (0x1005_000a, &[1]),
            (0x1005_000b, &[1]),
            (0x2005_000c, &[1]),
            (0x2091_017e, &[1]),
        ];
        let mut payload = std::vec![0u8, sam_m10q::config::LAYER_RAM, 0, 0];
        for (key, value) in want {
            payload.extend_from_slice(&key.to_le_bytes());
            payload.extend_from_slice(value);
        }
        assert_eq!(set.pairs(), want.len());
        assert_eq!(set.payload(), payload.as_slice());
        assert_eq!(set.payload()[1], 0x01, "RAM layer only");
        let mut frame = [0u8; 2 * TIMING_FRAME_LEN];
        let len = set.write_frame(&mut frame).unwrap();
        assert_eq!((len, TIMING_FRAME_LEN), (94, 94));
        assert_eq!(TIMING_FRAME.as_slice(), &frame[..len]);
    }

    #[test]
    fn config_is_the_driver_default_with_the_stored_period_set_and_the_baud_scan_starting_at_the_115200_a_powered_receiver_already_runs_at() {
        for set in SETS {
            for ms in ALLOWED {
                let c = config(ms, set);
                assert!(c.is_valid(), "{ms}");
                assert_eq!(c.meas_rate_ms, ms);
                assert_eq!(c.constellations, set);
                assert_eq!(c.candidate_bauds, [115_200, 9_600, 38_400]);
                assert_eq!(
                    c,
                    Config {
                        meas_rate_ms: ms,
                        constellations: set,
                        candidate_bauds: c.candidate_bauds,
                        ..Config::default()
                    }
                );
                assert!(c.valset().is_some(), "{ms}");
            }
        }
        assert!(!config(300, Constellations::GpsGal).is_valid());
    }

    #[test]
    fn the_parameters_and_their_default() {
        let def = &TABLE[0];
        assert_eq!((def.name, def.device, def.default), ("GPS_RATE_MS", 5, ParamValue::I32(200)));
        assert_eq!((def.min, def.max), (ParamValue::I32(100), ParamValue::I32(1000)));
        assert_eq!(def.apply, Apply::Configure);
        let def = &SET_TABLE[0];
        assert_eq!((def.name, def.device, def.default), ("GPS_GNSS", 5, ParamValue::I32(0)));
        assert_eq!((def.min, def.max), (ParamValue::I32(0), ParamValue::I32(2)));
        assert_eq!(def.apply, Apply::Configure);
        assert_eq!(crate::TABLE[SET_AT].name, "GPS_GNSS");
        assert_eq!(crate::TABLE[RATE_AT].name, "GPS_RATE_MS");
        assert_eq!(rate_and_set(Some(200), Some(0)), Ok((200, Constellations::GpsGalBdsQzss)));
        assert_eq!(config(200, Constellations::GpsGalBdsQzss).constellations, Config::default().constellations);
    }

    #[test]
    fn the_validator_matrix_only_100_ms_with_gps_gnss_1_is_allowed_among_the_periods_the_limits_cut() {
        const NAMES: [&str; 3] = ["GPS_GNSS 0", "GPS_GNSS 1", "GPS_GNSS 2"];
        for (k, set) in SETS.iter().enumerate() {
            for ms in ALLOWED {
                let mut p = store();
                assert_eq!(p.set(SET_AT as u16, ParamValue::I32(k as i32)), Ok(ParamValue::I32(k as i32)));
                let r = p.set(RATE_AT as u16, ParamValue::I32(ms as i32));
                if ms >= set.min_meas_rate_ms() {
                    assert_eq!(r, Ok(ParamValue::I32(ms as i32)), "{k} {ms}");
                } else {
                    assert_eq!((ms, r), (100, Err(ParamError::Rejected)), "{k} {ms}");
                    let text = p.take_notice().unwrap().kind.text();
                    assert!(text.contains("100") && text.contains(NAMES[k]), "{text}");
                    assert!("GPS_RATE_MS: ".len() + text.len() <= 50);
                }
            }
        }
        let mut p = store();
        assert_eq!(p.set(SET_AT as u16, ParamValue::I32(1)), Ok(ParamValue::I32(1)));
        assert_eq!(p.set(RATE_AT as u16, ParamValue::I32(100)), Ok(ParamValue::I32(100)));
        for g in [0, 2] {
            assert_eq!(p.set(SET_AT as u16, ParamValue::I32(g)), Err(ParamError::Rejected));
            assert!(p.take_notice().unwrap().kind.text().ends_with(["GPS_GNSS 0", "GPS_GNSS 1", "GPS_GNSS 2"][g as usize]));
        }
        assert_eq!(p.set(SET_AT as u16, ParamValue::I32(1)), Ok(ParamValue::I32(1)));
        assert_eq!(p.set(RATE_AT as u16, ParamValue::I32(300)), Err(ParamError::Rejected));
        assert_eq!(p.take_notice().unwrap().kind.text(), "not 100, 200, 500 or 1000");
        assert!("GPS_RATE_MS: ".len() + BAD_RATE.len() <= 50);
        assert_eq!(p.set(RATE_AT as u16, ParamValue::I32(50)), Err(ParamError::OutOfRange));
        assert_eq!(p.set(SET_AT as u16, ParamValue::I32(3)), Err(ParamError::OutOfRange));
        assert_eq!(p.set(SET_AT as u16, ParamValue::I32(-1)), Err(ParamError::OutOfRange));
    }

    #[test]
    fn rate_ms_agrees_with_the_validator() {
        for v in 100..=1000 {
            let mut p = store();
            assert!(p.set(SET_AT as u16, ParamValue::I32(1)).is_ok());
            let accepted = p.set(RATE_AT as u16, ParamValue::I32(v)).is_ok();
            assert_eq!(rate_ms(Some(v)).is_ok(), accepted, "{v}");
            if accepted {
                assert_eq!(rate_ms(Some(v)), Ok(v as u16));
            }
        }
        assert_eq!(rate_ms(Some(300)), Err(BAD_RATE));
        for v in [None, Some(0), Some(-200), Some(65_736), Some(i32::MAX)] {
            assert_eq!(rate_ms(v), Err(BAD_RATE), "{v:?}");
        }
    }

    #[test]
    fn the_boot_sanitiser_defaults_an_unknown_gps_gnss_and_refuses_a_pair_that_breaks_a_limit() {
        assert_eq!(constellations(Some(0)), Constellations::GpsGalBdsQzss);
        assert_eq!(constellations(Some(1)), Constellations::GpsGal);
        assert_eq!(constellations(Some(2)), Constellations::GpsGalGlo);
        for v in [None, Some(3), Some(-1), Some(i32::MAX)] {
            assert_eq!(constellations(v), Constellations::GpsGalBdsQzss, "{v:?}");
        }
        assert_eq!(rate_and_set(Some(100), Some(1)), Ok((100, Constellations::GpsGal)));
        assert!(rate_and_set(Some(100), Some(0)).is_err());
        assert!(rate_and_set(Some(100), Some(2)).is_err());
        assert!(rate_and_set(Some(100), None).is_err());
        assert_eq!(rate_and_set(Some(200), Some(7)), Ok((200, Constellations::GpsGalBdsQzss)));
        assert_eq!(rate_and_set(Some(300), Some(1)), Err(BAD_RATE));
        assert_eq!(rate_and_set(None, Some(1)), Err(BAD_RATE));
    }

    #[test]
    fn an_old_record_without_gps_gnss_loads_with_the_default() {
        use fw_core::record::{self, Boot, Entry, SECTOR_LEN};
        use mavlink_device::ParamName;
        let old = &crate::TABLE[..SET_AT];
        let entries = old.iter().map(|d| Entry {
            name: ParamName::new(d.name).unwrap(),
            value: d.default,
        });
        let mut a = [0u8; SECTOR_LEN];
        let b = [0xFFu8; SECTOR_LEN];
        record::encode(7, entries, &mut a).unwrap();
        let Boot::Current { record, .. } = record::choose(&a, &b).boot else {
            panic!("the old record is not current");
        };
        assert_eq!(record.declared_count(), SET_AT);
        let mut p = store();
        assert_eq!(p.set(SET_AT as u16, ParamValue::I32(2)), Ok(ParamValue::I32(2)));
        p.reset_all();
        for entry in record.entries() {
            assert_eq!(p.load(&entry.name, entry.value), Ok(true));
        }
        assert_eq!(p.get_named(SET), Some(ParamValue::I32(0)));
        let get = |n| match p.get_named(n) {
            Some(ParamValue::I32(v)) => Some(v),
            _ => None,
        };
        assert_eq!(
            rate_and_set(get(RATE_MS), get(SET)),
            Ok((200, Constellations::GpsGalBdsQzss))
        );
    }

    fn good_3d_fix_with_distinct_field_values() -> Pvt {
        Pvt {
            itow: 123_456_789,
            year: 2026,
            month: 11,
            day: 22,
            hour: 14,
            min: 5,
            sec: 9,
            valid: Pvt::VALID_DATE | Pvt::VALID_TIME | Pvt::FULLY_RESOLVED,
            t_acc: 30,
            nano: 200_999_999,
            fix_type: 3,
            flags: Pvt::GNSS_FIX_OK,
            flags2: 0,
            num_sv: 17,
            lon: -987_654_321,
            lat: 301_234_567,
            height: 250_000,
            h_msl: 212_345,
            h_acc: 1_800,
            v_acc: 2_700,
            vel_n: 1_500,
            vel_e: -2_500,
            vel_d: 350,
            g_speed: 2_914,
            head_mot: 31_500_000,
            s_acc: 80,
            head_acc: 100_000,
            p_dop: 120,
            flags3: 0,
        }
    }

    #[test]
    fn a_valid_3d_fix_maps_every_field() {
        assert_eq!(
            reading(&good_3d_fix_with_distinct_field_values()),
            GnssReading {
                fix_type: 3,
                lat_e7: Some(301_234_567),
                lon_e7: Some(-987_654_321),
                alt_mm: Some(212_345),
                speed_mm_s: Some(2_914),
                course_cdeg: Some(31_500),
                sats_used: Some(17),
                hdop_x100: None,
                vdop_x100: None,
                time: Some(UtcTime { hour: 14, minute: 5, second: 9, millis: 200 }),
                date: Some(UtcDate { year: 2026, month: 11, day: 22 }),
                lat_std_mm: Some(1_800),
                lon_std_mm: Some(1_800),
                alt_std_mm: Some(2_700),
                vel_ned_mm_s: Some([1_500, -2_500, 350]),
            }
        );
    }

    #[test]
    fn the_altitude_is_the_height_above_mean_sea_level_not_the_ellipsoid_height() {
        let p = good_3d_fix_with_distinct_field_values();
        assert_ne!(p.h_msl, p.height);
        assert_eq!(reading(&p).alt_mm, Some(p.h_msl));
    }

    #[test]
    fn latitude_and_longitude_sigma_are_both_h_acc_and_not_h_acc_over_root_2() {
        let p = good_3d_fix_with_distinct_field_values();
        let r = reading(&p);
        assert_eq!((r.lat_std_mm, r.lon_std_mm), (Some(p.h_acc), Some(p.h_acc)));
    }

    #[test]
    fn hdop_and_vdop_are_none_because_nav_pvt_carries_p_dop_only() {
        let p = good_3d_fix_with_distinct_field_values();
        assert_ne!(p.p_dop, 0);
        let r = reading(&p);
        assert_eq!((r.hdop_x100, r.vdop_x100), (None, None));
    }

    #[test]
    fn a_pvt_that_is_not_a_usable_3d_fix_has_no_position_velocity_or_accuracy() {
        type Edit = fn(&mut Pvt);
        let controls: [(&str, Edit); 6] = [
            ("fixType 2", |p| p.fix_type = 2),
            ("fixType 4", |p| p.fix_type = 4),
            ("fixType 0", |p| p.fix_type = 0),
            ("gnssFixOK 0", |p| p.flags &= !Pvt::GNSS_FIX_OK),
            ("invalidLlh 1", |p| p.flags3 |= Pvt::INVALID_LLH),
            ("fixType 5 (time only)", |p| p.fix_type = 5),
        ];
        for (name, edit) in controls {
            let mut p = good_3d_fix_with_distinct_field_values();
            edit(&mut p);
            let r = reading(&p);
            assert_eq!(r.fix_type, 1, "{name}");
            assert_eq!(
                (r.lat_e7, r.lon_e7, r.alt_mm, r.speed_mm_s, r.course_cdeg),
                (None, None, None, None, None),
                "{name}"
            );
            assert_eq!(
                (r.lat_std_mm, r.lon_std_mm, r.alt_std_mm, r.vel_ned_mm_s),
                (None, None, None, None),
                "{name}"
            );
            assert_eq!(r.sats_used, Some(17), "{name}");
            assert!(r.time.is_some() && r.date.is_some(), "{name}");
            assert_eq!((r.hdop_x100, r.vdop_x100), (None, None), "{name}");
        }
    }

    #[test]
    fn time_and_date_follow_their_own_valid_bits_and_a_negative_nano_from_epoch_alignment_is_0_ms() {
        let mut p = good_3d_fix_with_distinct_field_values();
        p.valid = Pvt::VALID_DATE;
        let r = reading(&p);
        assert_eq!((r.time, r.date.is_some()), (None, true));
        p.valid = Pvt::VALID_TIME;
        let r = reading(&p);
        assert_eq!((r.time.is_some(), r.date), (true, None));
        p.valid = 0;
        let r = reading(&p);
        assert_eq!((r.time, r.date), (None, None));
        p.valid = Pvt::VALID_TIME;
        p.nano = -1_234;
        assert_eq!(reading(&p).time.map(|t| t.millis), Some(0));
        p.nano = 999_999_999;
        assert_eq!(reading(&p).time.map(|t| t.millis), Some(999));
    }

    #[test]
    fn speed_is_clamped_and_the_course_is_normalised() {
        let mut p = good_3d_fix_with_distinct_field_values();
        p.g_speed = -5;
        assert_eq!(reading(&p).speed_mm_s, Some(0));
        p.g_speed = i32::MAX;
        assert_eq!(reading(&p).speed_mm_s, Some(i32::MAX as u32));
        for (head_mot, cdeg) in [
            (0, 0),
            (1_000, 1),
            (999, 0),
            (35_999_000, 35_999),
            (36_000_000, 0),
            (-1_000, 35_999),
            (-36_000_000, 0),
            (72_000_000 + 5_000, 5),
            (i32::MIN, (i32::MIN / 1000).rem_euclid(36_000) as u16),
            (i32::MAX, (i32::MAX / 1000).rem_euclid(36_000) as u16),
        ] {
            p.head_mot = head_mot;
            assert_eq!(reading(&p).course_cdeg, Some(cdeg), "{head_mot}");
            assert!(cdeg < 36_000);
        }
    }


    #[test]
    fn pps_pairs_the_whole_second_fix_with_its_fresh_edge() {
        let mut p = Pps::ZERO;
        assert_eq!(p.fix(200, 10), None);
        assert_eq!(p.unpaired, 0);
        assert_eq!(p.fix(1000, 50_000), None);
        assert_eq!(p.unpaired, 1);
        p.edge(1_000_000);
        assert_eq!(p.fix(1200, 1_250_000), None);
        assert_eq!(p.unpaired, 1);
        let pair = p.fix(2000, 1_060_000).unwrap();
        assert_eq!((pair.edge_us, pair.latency_us, pair.pulses, pair.unpaired), (1_000_000, 60_000, 1, 1));
        assert_eq!(p.fix(3000, 1_070_000), None);
        assert_eq!(p.unpaired, 2);
        p.edge(2_000_000);
        assert_eq!(p.fix(4000, 3_000_000), None);
        assert_eq!(p.unpaired, 3);
        p.edge(5_000_000);
        assert_eq!(p.fix(5000, 4_999_999), None);
        assert_eq!(p.unpaired, 5);
        p.edge(6_000_000);
        assert_eq!(p.fix(6000, 6_040_000).unwrap().latency_us, 40_000);
        p.edge(7_000_000);
        assert_eq!(p.fix(7000, 7_090_000).unwrap().latency_us, 90_000);
        assert_eq!((p.paired, p.last_us, p.min_us, p.max_us), (3, 90_000, 40_000, 90_000));
        let before = p.unpaired;
        p.edge(8_000_000);
        p.edge(9_000_000);
        assert_eq!((p.unpaired, p.pulses), (before + 1, 7));
    }

    #[test]
    fn the_retry_schedule() {
        let mut r = Retry::default();
        assert!(!r.due(u64::MAX));
        assert_eq!(r.begin(false), 1);
        assert_eq!(r.end(true, 100), RetryReport::Quiet);
        assert!(!r.due(u64::MAX));
        assert_eq!(r.begin(false), 1);
        assert_eq!(r.end(false, 1000), RetryReport::Warn);
        assert!(!r.due(1000 + CONFIGURE_RETRY_MS - 1));
        assert!(r.due(1000 + CONFIGURE_RETRY_MS));
        assert_eq!(r.begin(true), 2);
        assert!(!r.due(u64::MAX));
        assert_eq!(r.end(false, 7000), RetryReport::Quiet);
        assert!(r.due(7000 + CONFIGURE_RETRY_MS));
        assert_eq!(r.begin(true), 3);
        assert_eq!(r.end(true, 13000), RetryReport::Applied { tries: 3 });
        assert!(!r.due(u64::MAX));
        assert_eq!(r.begin(false), 1);
        assert_eq!(r.end(false, 20000), RetryReport::Warn);
        assert_eq!(r.begin(false), 1);
    }
}
