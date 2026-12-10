use crate::health::ErrorKind;
use crate::rawdl::crc32;
use crate::sample::{BaroReading, GnssReading, MagExpected, MagReading, UtcDate, UtcTime};

pub const MAGIC: [u8; 2] = *b"MH";
pub const VERSION: u8 = 1;
pub const HEADER_LEN: usize = 5;
pub const CRC_LEN: usize = 4;
pub const LINES: usize = 4;
pub const RC_CHANNELS: usize = 16;
pub const MAX_PAYLOAD: usize = GNSS_LEN as usize;
pub const MAX_FRAME: usize = HEADER_LEN + MAX_PAYLOAD + CRC_LEN;
pub const HOLD_US: u64 = 250_000;
pub const REPLY_SILENT: u32 = u32::MAX;

const SENSE: u8 = 1;
const BARO: u8 = 2;
const MAG: u8 = 3;
const GNSS: u8 = 4;
const BATT: u8 = 5;
const MOTORS: u8 = 6;
const RC: u8 = 7;
const RESET: u8 = 8;

const SENSE_LEN: u8 = 46;
const BARO_LEN: u8 = 8;
const MAG_LEN: u8 = 33;
const GNSS_LEN: u8 = 59;
const BATT_LEN: u8 = 8;
const MOTORS_LEN: u8 = 26;
const RC_LEN: u8 = 32;
const RESET_LEN: u8 = 0;

const GNSS_FIELDS: u32 = 14;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sense {
    pub token: u16,
    pub gyro_rads: [f32; 3],
    pub accel_mps2: [f32; 3],
    pub temperature_c: f32,
    pub reply_words: [u32; LINES],
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mag {
    pub reading: MagReading,
    pub expected: Option<MagExpected>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Batt {
    pub voltage_v: f32,
    pub current_a: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rc {
    pub channels_us: [u16; RC_CHANNELS],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Motors {
    pub seq: u32,
    pub t_us: u64,
    pub words: [u16; LINES],
    pub token: u16,
    pub echo_age_us: u32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Message {
    Sense(Sense),
    Baro(BaroReading),
    Mag(Mag),
    Gnss(GnssReading),
    Batt(Batt),
    Rc(Rc),
    Reset,
    Motors(Motors),
}

impl Message {
    const fn kind(&self) -> (u8, u8) {
        match self {
            Self::Sense(_) => (SENSE, SENSE_LEN),
            Self::Baro(_) => (BARO, BARO_LEN),
            Self::Mag(_) => (MAG, MAG_LEN),
            Self::Gnss(_) => (GNSS, GNSS_LEN),
            Self::Batt(_) => (BATT, BATT_LEN),
            Self::Rc(_) => (RC, RC_LEN),
            Self::Reset => (RESET, RESET_LEN),
            Self::Motors(_) => (MOTORS, MOTORS_LEN),
        }
    }
}

const fn payload_len(kind: u8) -> Option<u8> {
    match kind {
        SENSE => Some(SENSE_LEN),
        BARO => Some(BARO_LEN),
        MAG => Some(MAG_LEN),
        GNSS => Some(GNSS_LEN),
        BATT => Some(BATT_LEN),
        RC => Some(RC_LEN),
        RESET => Some(RESET_LEN),
        MOTORS => Some(MOTORS_LEN),
        _ => None,
    }
}

struct Put<'a> {
    out: &'a mut [u8],
    at: usize,
}

impl Put<'_> {
    fn bytes(&mut self, b: &[u8]) -> Option<()> {
        let end = self.at.checked_add(b.len())?;
        self.out.get_mut(self.at..end)?.copy_from_slice(b);
        self.at = end;
        Some(())
    }

    fn f32s(&mut self, values: &[f32]) -> Option<()> {
        values.iter().try_for_each(|v| self.bytes(&v.to_le_bytes()))
    }
}

struct Get<'a> {
    buf: &'a [u8],
    at: usize,
}

impl Get<'_> {
    fn array<const N: usize>(&mut self) -> Option<[u8; N]> {
        let end = self.at.checked_add(N)?;
        let a = self.buf.get(self.at..end)?.try_into().ok()?;
        self.at = end;
        Some(a)
    }

    fn u8(&mut self) -> Option<u8> {
        self.array().map(|[b]: [u8; 1]| b)
    }

    fn u16(&mut self) -> Option<u16> {
        self.array().map(u16::from_le_bytes)
    }

    fn u32(&mut self) -> Option<u32> {
        self.array().map(u32::from_le_bytes)
    }

    fn i32(&mut self) -> Option<i32> {
        self.array().map(i32::from_le_bytes)
    }

    fn u64(&mut self) -> Option<u64> {
        self.array().map(u64::from_le_bytes)
    }

    fn f32(&mut self) -> Option<f32> {
        self.array().map(f32::from_le_bytes)
    }

    fn f32x3(&mut self) -> Option<[f32; 3]> {
        Some([self.f32()?, self.f32()?, self.f32()?])
    }
}

fn put_gnss(g: &GnssReading, put: &mut Put<'_>) -> Option<()> {
    let present = [
        g.lat_e7.is_some(),
        g.lon_e7.is_some(),
        g.alt_mm.is_some(),
        g.speed_mm_s.is_some(),
        g.course_cdeg.is_some(),
        g.sats_used.is_some(),
        g.hdop_x100.is_some(),
        g.vdop_x100.is_some(),
        g.time.is_some(),
        g.date.is_some(),
        g.lat_std_mm.is_some(),
        g.lon_std_mm.is_some(),
        g.alt_std_mm.is_some(),
        g.vel_ned_mm_s.is_some(),
    ];
    let mask = present
        .iter()
        .enumerate()
        .fold(0u16, |m, (bit, &on)| m | (u16::from(on) << bit));
    let time = g.time.unwrap_or(UtcTime {
        hour: 0,
        minute: 0,
        second: 0,
        millis: 0,
    });
    let date = g.date.unwrap_or(UtcDate {
        year: 0,
        month: 0,
        day: 0,
    });
    put.bytes(&[g.fix_type])?;
    put.bytes(&mask.to_le_bytes())?;
    put.bytes(&g.lat_e7.unwrap_or_default().to_le_bytes())?;
    put.bytes(&g.lon_e7.unwrap_or_default().to_le_bytes())?;
    put.bytes(&g.alt_mm.unwrap_or_default().to_le_bytes())?;
    put.bytes(&g.speed_mm_s.unwrap_or_default().to_le_bytes())?;
    put.bytes(&g.course_cdeg.unwrap_or_default().to_le_bytes())?;
    put.bytes(&[g.sats_used.unwrap_or_default()])?;
    put.bytes(&g.hdop_x100.unwrap_or_default().to_le_bytes())?;
    put.bytes(&g.vdop_x100.unwrap_or_default().to_le_bytes())?;
    put.bytes(&[time.hour, time.minute, time.second])?;
    put.bytes(&time.millis.to_le_bytes())?;
    put.bytes(&date.year.to_le_bytes())?;
    put.bytes(&[date.month, date.day])?;
    put.bytes(&g.lat_std_mm.unwrap_or_default().to_le_bytes())?;
    put.bytes(&g.lon_std_mm.unwrap_or_default().to_le_bytes())?;
    put.bytes(&g.alt_std_mm.unwrap_or_default().to_le_bytes())?;
    g.vel_ned_mm_s
        .unwrap_or_default()
        .iter()
        .try_for_each(|v| put.bytes(&v.to_le_bytes()))
}

fn get_gnss(get: &mut Get<'_>) -> Option<GnssReading> {
    let fix_type = get.u8()?;
    let mask = get.u16()?;
    if u32::from(mask) >> GNSS_FIELDS != 0 {
        return None;
    }
    let has = |bit: u32| mask & (1 << bit) != 0;
    let lat_e7 = get.i32()?;
    let lon_e7 = get.i32()?;
    let alt_mm = get.i32()?;
    let speed_mm_s = get.u32()?;
    let course_cdeg = get.u16()?;
    let sats_used = get.u8()?;
    let hdop_x100 = get.u16()?;
    let vdop_x100 = get.u16()?;
    let time = UtcTime {
        hour: get.u8()?,
        minute: get.u8()?,
        second: get.u8()?,
        millis: get.u16()?,
    };
    let date = UtcDate {
        year: get.u16()?,
        month: get.u8()?,
        day: get.u8()?,
    };
    let lat_std_mm = get.u32()?;
    let lon_std_mm = get.u32()?;
    let alt_std_mm = get.u32()?;
    let vel_ned_mm_s = [get.i32()?, get.i32()?, get.i32()?];
    Some(GnssReading {
        fix_type,
        lat_e7: has(0).then_some(lat_e7),
        lon_e7: has(1).then_some(lon_e7),
        alt_mm: has(2).then_some(alt_mm),
        speed_mm_s: has(3).then_some(speed_mm_s),
        course_cdeg: has(4).then_some(course_cdeg),
        sats_used: has(5).then_some(sats_used),
        hdop_x100: has(6).then_some(hdop_x100),
        vdop_x100: has(7).then_some(vdop_x100),
        time: has(8).then_some(time),
        date: has(9).then_some(date),
        lat_std_mm: has(10).then_some(lat_std_mm),
        lon_std_mm: has(11).then_some(lon_std_mm),
        alt_std_mm: has(12).then_some(alt_std_mm),
        vel_ned_mm_s: has(13).then_some(vel_ned_mm_s),
    })
}

fn put_payload(message: &Message, put: &mut Put<'_>) -> Option<()> {
    match message {
        Message::Sense(s) => {
            put.bytes(&s.token.to_le_bytes())?;
            put.f32s(&s.gyro_rads)?;
            put.f32s(&s.accel_mps2)?;
            put.f32s(&[s.temperature_c])?;
            s.reply_words
                .iter()
                .try_for_each(|w| put.bytes(&w.to_le_bytes()))
        }
        Message::Baro(b) => put.f32s(&[b.pressure_pa, b.temperature_c]),
        Message::Mag(m) => {
            put.f32s(&m.reading.field_ut)?;
            put.f32s(&[m.reading.temperature_c])?;
            put.bytes(&[u8::from(m.expected.is_some())])?;
            let e = m.expected.unwrap_or(MagExpected {
                strength_ut: 0.0,
                inclination_rad: 0.0,
                tol_strength_frac: 0.0,
                tol_inclination_rad: 0.0,
            });
            put.f32s(&[
                e.strength_ut,
                e.inclination_rad,
                e.tol_strength_frac,
                e.tol_inclination_rad,
            ])
        }
        Message::Gnss(g) => put_gnss(g, put),
        Message::Batt(b) => put.f32s(&[b.voltage_v, b.current_a]),
        Message::Rc(r) => r
            .channels_us
            .iter()
            .try_for_each(|c| put.bytes(&c.to_le_bytes())),
        Message::Reset => Some(()),
        Message::Motors(m) => {
            put.bytes(&m.seq.to_le_bytes())?;
            put.bytes(&m.t_us.to_le_bytes())?;
            m.words
                .iter()
                .try_for_each(|w| put.bytes(&w.to_le_bytes()))?;
            put.bytes(&m.token.to_le_bytes())?;
            put.bytes(&m.echo_age_us.to_le_bytes())
        }
    }
}

fn get_payload(kind: u8, payload: &[u8]) -> Option<Message> {
    let get = &mut Get {
        buf: payload,
        at: 0,
    };
    let message = match kind {
        SENSE => Message::Sense(Sense {
            token: get.u16()?,
            gyro_rads: get.f32x3()?,
            accel_mps2: get.f32x3()?,
            temperature_c: get.f32()?,
            reply_words: [get.u32()?, get.u32()?, get.u32()?, get.u32()?],
        }),
        BARO => Message::Baro(BaroReading {
            pressure_pa: get.f32()?,
            temperature_c: get.f32()?,
        }),
        MAG => {
            let reading = MagReading {
                field_ut: get.f32x3()?,
                temperature_c: get.f32()?,
            };
            let present = get.u8()?;
            let e = MagExpected {
                strength_ut: get.f32()?,
                inclination_rad: get.f32()?,
                tol_strength_frac: get.f32()?,
                tol_inclination_rad: get.f32()?,
            };
            let expected = match present {
                0 => None,
                1 => Some(e),
                _ => return None,
            };
            Message::Mag(Mag { reading, expected })
        }
        GNSS => Message::Gnss(get_gnss(get)?),
        BATT => Message::Batt(Batt {
            voltage_v: get.f32()?,
            current_a: get.f32()?,
        }),
        RC => {
            let mut channels_us = [0u16; RC_CHANNELS];
            for c in &mut channels_us {
                *c = get.u16()?;
            }
            Message::Rc(Rc { channels_us })
        }
        RESET => Message::Reset,
        MOTORS => Message::Motors(Motors {
            seq: get.u32()?,
            t_us: get.u64()?,
            words: [get.u16()?, get.u16()?, get.u16()?, get.u16()?],
            token: get.u16()?,
            echo_age_us: get.u32()?,
        }),
        _ => return None,
    };
    (get.at == payload.len()).then_some(message)
}

pub fn encode(message: &Message, out: &mut [u8]) -> Option<usize> {
    let (kind, len) = message.kind();
    let body = HEADER_LEN + usize::from(len);
    let total = body + CRC_LEN;
    let put = &mut Put {
        out: out.get_mut(..total)?,
        at: 0,
    };
    put.bytes(&MAGIC)?;
    put.bytes(&[VERSION, kind, len])?;
    put_payload(message, put)?;
    if put.at != body {
        return None;
    }
    let crc = crc32(put.out.get(..body)?);
    put.bytes(&crc.to_le_bytes())?;
    Some(total)
}

enum Scan {
    More,
    Drop { rejected: bool },
    Frame { len: usize, message: Message },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Deframer {
    buf: [u8; MAX_FRAME],
    len: usize,
    rejected: u32,
}

impl Deframer {
    pub const fn new() -> Self {
        Self {
            buf: [0; MAX_FRAME],
            len: 0,
            rejected: 0,
        }
    }

    pub fn rejected(&self) -> u32 {
        self.rejected
    }

    pub fn feed(&mut self, bytes: &[u8], mut on_message: impl FnMut(Message)) {
        for &byte in bytes {
            if let Some(slot) = self.buf.get_mut(self.len) {
                *slot = byte;
                self.len += 1;
            }
            loop {
                match self.scan() {
                    Scan::More => break,
                    Scan::Drop { rejected } => {
                        self.rejected = self.rejected.wrapping_add(u32::from(rejected));
                        self.consume(1);
                    }
                    Scan::Frame { len, message } => {
                        self.consume(len);
                        on_message(message);
                    }
                }
            }
        }
    }

    fn consume(&mut self, n: usize) {
        if let Some(live) = self.buf.get_mut(..self.len) {
            live.rotate_left(n.min(live.len()));
        }
        self.len = self.len.saturating_sub(n);
    }

    fn scan(&self) -> Scan {
        let b = self.buf.get(..self.len).unwrap_or(&[]);
        for (i, want) in MAGIC.iter().enumerate() {
            match b.get(i) {
                None => return Scan::More,
                Some(got) if got != want => return Scan::Drop { rejected: false },
                Some(_) => {}
            }
        }
        let reject = Scan::Drop { rejected: true };
        let (Some(&version), Some(&kind), Some(&len)) = (b.get(2), b.get(3), b.get(4)) else {
            return match (b.get(2), b.get(3)) {
                (Some(&v), _) if v != VERSION => reject,
                (_, Some(&k)) if payload_len(k).is_none() => reject,
                _ => Scan::More,
            };
        };
        if version != VERSION || payload_len(kind) != Some(len) {
            return reject;
        }
        let body = HEADER_LEN + usize::from(len);
        let Some(frame) = b.get(..body + CRC_LEN) else {
            return Scan::More;
        };
        let (head, crc) = frame.split_at(body);
        let crc = crc.try_into().map_or(0, u32::from_le_bytes);
        if crc32(head) != crc {
            return reject;
        }
        match get_payload(kind, head.get(HEADER_LEN..).unwrap_or(&[])) {
            Some(message) => Scan::Frame {
                len: body + CRC_LEN,
                message,
            },
            None => reject,
        }
    }
}

impl Default for Deframer {
    fn default() -> Self {
        Self::new()
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fed<T> {
    pub value: T,
    pub at_us: u64,
}

fn fresh<T>(fed: &Fed<T>, now_us: u64) -> bool {
    now_us.saturating_sub(fed.at_us) < HOLD_US
}

pub fn substitute_imu<T>(real: T, fed: Option<Fed<T>>, now_us: u64) -> Result<T, ErrorKind> {
    match fed {
        None => Ok(real),
        Some(f) if fresh(&f, now_us) => Ok(f.value),
        Some(_) => Err(ErrorKind::Timeout),
    }
}

pub fn substitute_slow<T>(fed: Option<Fed<T>>, now_us: u64) -> Option<T> {
    match fed {
        Some(f) if fresh(&f, now_us) => Some(f.value),
        _ => None,
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Staleness {
    pub muted_unfed: u32,
    pub muted_stale: u32,
    pub age_max_us: u64,
    pub stale: bool,
}

impl Staleness {
    pub const NEW: Self = Self {
        muted_unfed: 0,
        muted_stale: 0,
        age_max_us: 0,
        stale: false,
    };

    pub fn note<T>(&mut self, fed: Option<&Fed<T>>, now_us: u64) -> bool {
        let Some(f) = fed else {
            self.muted_unfed = self.muted_unfed.saturating_add(1);
            return false;
        };
        self.age_max_us = self.age_max_us.max(now_us.saturating_sub(f.at_us));
        let was = self.stale;
        self.stale = !fresh(f, now_us);
        if self.stale {
            self.muted_stale = self.muted_stale.saturating_add(1);
        }
        self.stale && !was
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec::Vec;

    const SENSE_MSG: Message = Message::Sense(Sense {
        token: 0xBEEF,
        gyro_rads: [0.125, -1.5, 3.25],
        accel_mps2: [0.5, -0.25, -9.80665],
        temperature_c: 31.5,
        reply_words: [0x000F_FFFF, 1, 0x0012_3456, 0],
    });
    const MOTORS_MSG: Message = Message::Motors(Motors {
        seq: 0xDEAD_BEEF,
        t_us: 0x0123_4567_89AB_CDEF,
        words: [0x0001, 0x7FF0, 0xFFFF, 0x5A5A],
        token: 0xBEEF,
        echo_age_us: 1_234,
    });
    const BARO_MSG: Message = Message::Baro(BaroReading {
        pressure_pa: 101_325.5,
        temperature_c: 24.25,
    });
    const MAG_MSG: Message = Message::Mag(Mag {
        reading: MagReading {
            field_ut: [21.5, -3.25, 40.125],
            temperature_c: 30.5,
        },
        expected: Some(MagExpected {
            strength_ut: 48.5,
            inclination_rad: 0.75,
            tol_strength_frac: 0.2,
            tol_inclination_rad: 0.1,
        }),
    });
    const MAG_NO_EXPECTED: Message = Message::Mag(Mag {
        reading: MagReading {
            field_ut: [1.0, 2.0, 3.0],
            temperature_c: -5.0,
        },
        expected: None,
    });
    const GNSS_FULL: Message = Message::Gnss(GnssReading {
        fix_type: 3,
        lat_e7: Some(254_000_001),
        lon_e7: Some(-801_000_002),
        alt_mm: Some(-12_345),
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
            month: 12,
            day: 9,
        }),
        lat_std_mm: Some(1200),
        lon_std_mm: Some(900),
        alt_std_mm: Some(2500),
        vel_ned_mm_s: Some([1_000, -2_000, 3_000]),
    });
    const GNSS_SPARSE: Message = Message::Gnss(GnssReading {
        fix_type: 0,
        lat_e7: None,
        lon_e7: Some(0),
        alt_mm: None,
        speed_mm_s: None,
        course_cdeg: None,
        sats_used: Some(0),
        hdop_x100: None,
        vdop_x100: None,
        time: None,
        date: Some(UtcDate {
            year: 2026,
            month: 1,
            day: 1,
        }),
        lat_std_mm: None,
        lon_std_mm: None,
        alt_std_mm: None,
        vel_ned_mm_s: None,
    });
    const BATT_MSG: Message = Message::Batt(Batt {
        voltage_v: 16.25,
        current_a: -0.5,
    });
    const RC_MSG: Message = Message::Rc(Rc {
        channels_us: [
            1500, 1500, 988, 1500, 2012, 988, 1000, 2000, 1234, 1777, 0, 1, 65535, 1500, 1501, 1499,
        ],
    });
    const ALL: [Message; 10] = [
        Message::Reset,
        RC_MSG,
        SENSE_MSG,
        BARO_MSG,
        MAG_MSG,
        MAG_NO_EXPECTED,
        GNSS_FULL,
        GNSS_SPARSE,
        BATT_MSG,
        MOTORS_MSG,
    ];

    fn frame(m: &Message) -> Vec<u8> {
        let mut out = [0u8; MAX_FRAME];
        let n = encode(m, &mut out).unwrap();
        out[..n].to_vec()
    }

    fn deframe(d: &mut Deframer, bytes: &[u8]) -> Vec<Message> {
        let mut got = Vec::new();
        d.feed(bytes, |m| got.push(m));
        got
    }

    #[test]
    fn every_message_round_trips_in_one_push() {
        for m in ALL {
            let f = frame(&m);
            assert_eq!(&f[..2], b"MH");
            assert_eq!(f[2], VERSION);
            assert_eq!(usize::from(f[4]), f.len() - HEADER_LEN - CRC_LEN);
            let mut d = Deframer::new();
            assert_eq!(deframe(&mut d, &f), [m]);
            assert_eq!(d.rejected(), 0);
        }
    }

    #[test]
    fn a_stream_of_all_messages_pushed_byte_by_byte_comes_out_whole_and_in_order() {
        let stream: Vec<u8> = ALL.iter().flat_map(frame).collect();
        let mut d = Deframer::new();
        let mut got = Vec::new();
        for b in &stream {
            got.extend(deframe(&mut d, core::slice::from_ref(b)));
        }
        assert_eq!(got, ALL);
        assert_eq!(d.rejected(), 0);
    }

    #[test]
    fn split_pushes_at_every_cut_give_the_same_messages() {
        let stream: Vec<u8> = ALL.iter().flat_map(frame).collect();
        for cut in 0..=stream.len() {
            let mut d = Deframer::new();
            let mut got = deframe(&mut d, &stream[..cut]);
            got.extend(deframe(&mut d, &stream[cut..]));
            assert_eq!(got, ALL, "cut at {cut}");
        }
    }

    #[test]
    fn sense_motors_and_rc_fit_one_usb_packet() {
        assert_eq!(frame(&SENSE_MSG).len(), 55);
        assert_eq!(frame(&MOTORS_MSG).len(), 35);
        assert!(frame(&SENSE_MSG).len() <= 63);
        assert!(frame(&MOTORS_MSG).len() <= 63);
        assert_eq!(frame(&RC_MSG).len(), 41);
        assert!(frame(&RC_MSG).len() <= 63);
        assert_eq!(frame(&Message::Reset).len(), 9);
        for m in ALL {
            assert!(frame(&m).len() <= MAX_FRAME);
        }
    }

    #[test]
    fn encode_refuses_a_short_buffer_and_writes_into_an_exact_one() {
        let n = frame(&SENSE_MSG).len();
        let mut short = [0u8; 54];
        assert_eq!(encode(&SENSE_MSG, &mut short), None);
        let mut exact = [0u8; 55];
        assert_eq!(encode(&SENSE_MSG, &mut exact), Some(n));
        assert_eq!(exact.to_vec(), frame(&SENSE_MSG));
    }

    #[test]
    fn any_single_bit_flip_is_rejected_and_the_next_frame_still_decodes() {
        let good = frame(&SENSE_MSG);
        let next = frame(&BATT_MSG);
        for byte in 0..good.len() {
            for bit in 0..8 {
                let mut bad = good.clone();
                bad[byte] ^= 1 << bit;
                bad.extend(&next);
                let mut d = Deframer::new();
                let got = deframe(&mut d, &bad);
                assert_eq!(got, [BATT_MSG], "flip byte {byte} bit {bit}");
            }
        }
    }

    #[test]
    fn a_bad_crc_counts_as_rejected() {
        let mut bad = frame(&MOTORS_MSG);
        let last = bad.len() - 1;
        bad[last] ^= 0x80;
        let mut d = Deframer::new();
        assert!(deframe(&mut d, &bad).is_empty());
        assert_eq!(d.rejected(), 1);
    }

    #[test]
    fn a_wrong_version_an_unknown_type_and_a_wrong_length_are_rejected() {
        for (at, value) in [(2, VERSION + 1), (3, 0), (3, 99), (4, SENSE_LEN + 1)] {
            let mut bad = frame(&SENSE_MSG);
            bad[at] = value;
            let tail = HEADER_LEN + usize::from(SENSE_LEN);
            let crc = crc32(&bad[..tail]);
            bad[tail..].copy_from_slice(&crc.to_le_bytes());
            let mut d = Deframer::new();
            assert!(deframe(&mut d, &bad).is_empty(), "byte {at} = {value}");
            assert!(d.rejected() >= 1);
        }
    }

    #[test]
    fn a_payload_that_fails_its_own_rules_is_rejected_even_with_a_good_crc() {
        let mut bad = frame(&MAG_MSG);
        bad[HEADER_LEN + 16] = 2;
        let tail = HEADER_LEN + usize::from(MAG_LEN);
        let crc = crc32(&bad[..tail]);
        bad[tail..].copy_from_slice(&crc.to_le_bytes());
        let mut d = Deframer::new();
        assert!(deframe(&mut d, &bad).is_empty());
        assert_eq!(d.rejected(), 1);

        let mut bad = frame(&GNSS_FULL);
        bad[HEADER_LEN + 2] |= 0x40;
        let tail = HEADER_LEN + usize::from(GNSS_LEN);
        let crc = crc32(&bad[..tail]);
        bad[tail..].copy_from_slice(&crc.to_le_bytes());
        let mut d = Deframer::new();
        assert!(deframe(&mut d, &bad).is_empty());
        assert_eq!(d.rejected(), 1);
    }

    #[test]
    fn garbage_before_between_and_inside_frames_is_skipped() {
        let mut stream = b"xxMMH\x01\x01MH".to_vec();
        stream.extend(frame(&SENSE_MSG));
        stream.extend([0x4D, 0x48, 0x01, 0x06, 0x1A, 1, 2, 3]);
        stream.extend(frame(&GNSS_FULL));
        stream.extend([0xFF; 100]);
        let mut truncated = frame(&MOTORS_MSG);
        truncated.truncate(20);
        stream.extend(truncated);
        stream.extend(frame(&BARO_MSG));
        let mut d = Deframer::new();
        assert_eq!(deframe(&mut d, &stream), [SENSE_MSG, GNSS_FULL, BARO_MSG]);
        let mut d = Deframer::new();
        let mut got = Vec::new();
        for b in &stream {
            got.extend(deframe(&mut d, core::slice::from_ref(b)));
        }
        assert_eq!(got, [SENSE_MSG, GNSS_FULL, BARO_MSG]);
    }

    #[test]
    fn a_frame_hidden_inside_a_broken_longer_one_is_found() {
        let mut stream = frame(&GNSS_FULL)[..20].to_vec();
        stream.extend(frame(&BATT_MSG));
        stream.extend(frame(&BARO_MSG));
        stream.extend([0u8; 40]);
        let mut d = Deframer::new();
        assert_eq!(deframe(&mut d, &stream), [BATT_MSG, BARO_MSG]);
    }

    #[test]
    fn never_fed_gives_the_real_imu_reading_and_no_slow_reading() {
        assert_eq!(substitute_imu(7, None, 1_000_000), Ok(7));
        assert_eq!(substitute_slow(None::<Fed<i32>>, 1_000_000), None);
    }

    #[test]
    fn fed_within_250_ms_gives_the_sim_value_held_between_frames() {
        let fed = Some(Fed {
            value: 9,
            at_us: 1_000_000,
        });
        for now_us in [1_000_000, 1_100_000, 1_249_999, 999_000] {
            assert_eq!(substitute_imu(7, fed, now_us), Ok(9));
            assert_eq!(substitute_slow(fed, now_us), Some(9));
        }
    }

    #[test]
    fn fed_and_stale_is_a_timeout_for_the_imu_and_no_reading_for_the_slow_devices() {
        let fed = Some(Fed {
            value: 9,
            at_us: 1_000_000,
        });
        for now_us in [1_250_000, 2_000_000, u64::MAX] {
            assert_eq!(substitute_imu(7, fed, now_us), Err(ErrorKind::Timeout));
            assert_eq!(substitute_slow(fed, now_us), None);
        }
    }

    fn muted_unless_fresh<T: Copy + PartialEq + core::fmt::Debug>(fed: T) {
        let at_us = 1_000_000;
        let f = Some(Fed { value: fed, at_us });
        assert_eq!(substitute_slow(None::<Fed<T>>, at_us), None);
        assert_eq!(substitute_slow(f, at_us), Some(fed));
        assert_eq!(substitute_slow(f, at_us + HOLD_US - 1), Some(fed));
        assert_eq!(substitute_slow(f, at_us + HOLD_US), None);
        assert_eq!(substitute_slow(f, u64::MAX), None);
    }

    #[test]
    fn every_slow_sensor_is_muted_while_never_fed_or_stale() {
        let Message::Baro(baro) = BARO_MSG else { unreachable!() };
        let Message::Mag(mag) = MAG_MSG else { unreachable!() };
        let Message::Gnss(gnss) = GNSS_FULL else { unreachable!() };
        let Message::Batt(batt) = BATT_MSG else { unreachable!() };
        muted_unless_fresh(baro);
        muted_unless_fresh((mag.reading, mag.reading.field_ut));
        muted_unless_fresh(mag.expected);
        muted_unless_fresh(gnss);
        muted_unless_fresh(batt);
    }

    #[test]
    fn staleness_counts_each_muted_reading_and_flags_only_the_entry_into_stale() {
        let fed = Fed {
            value: 9,
            at_us: 1_000_000,
        };
        let mut s = Staleness::NEW;
        assert!(!s.note(None::<&Fed<i32>>, 5_000_000));
        assert!(!s.note(None::<&Fed<i32>>, 5_000_001));
        assert_eq!(
            s,
            Staleness {
                muted_unfed: 2,
                ..Staleness::NEW
            }
        );
        assert!(!s.note(Some(&fed), 1_249_999));
        assert_eq!(
            s,
            Staleness {
                muted_unfed: 2,
                muted_stale: 0,
                age_max_us: 249_999,
                stale: false
            }
        );
        assert!(s.note(Some(&fed), 1_250_000));
        assert!(!s.note(Some(&fed), 1_400_000));
        assert!(!s.note(Some(&fed), 1_300_000));
        assert_eq!(
            s,
            Staleness {
                muted_unfed: 2,
                muted_stale: 3,
                age_max_us: 400_000,
                stale: true
            }
        );
        let again = Fed {
            value: 9,
            at_us: 2_000_000,
        };
        assert!(!s.note(Some(&again), 2_100_000));
        assert!(!s.stale);
        assert!(s.note(Some(&again), 2_300_000));
        assert_eq!(
            s,
            Staleness {
                muted_unfed: 2,
                muted_stale: 4,
                age_max_us: 400_000,
                stale: true
            }
        );
    }

    #[test]
    fn staleness_counts_exactly_the_readings_substitute_slow_mutes() {
        let fed = Fed {
            value: 9,
            at_us: 1_000_000,
        };
        let mut s = Staleness::NEW;
        let mut muted = 0;
        for now_us in (0..40).map(|k| 900_000 + k * 25_000) {
            s.note(Some(&fed), now_us);
            if substitute_slow(Some(fed), now_us).is_none() {
                muted += 1;
            }
        }
        assert_eq!(s.muted_stale, muted);
        assert_eq!(muted, 26);
        assert_eq!(s.muted_unfed, 0);
        assert_eq!(s.age_max_us, 875_000);
    }

    #[test]
    fn staleness_counts_saturate() {
        let fed = Fed { value: 9, at_us: 0 };
        let mut s = Staleness {
            muted_unfed: u32::MAX,
            muted_stale: u32::MAX,
            age_max_us: 0,
            stale: true,
        };
        assert!(!s.note(Some(&fed), HOLD_US));
        assert!(!s.note(None::<&Fed<i32>>, HOLD_US));
        assert_eq!((s.muted_unfed, s.muted_stale), (u32::MAX, u32::MAX));
    }
}
