pub const SYNC1: u8 = 0xB5;
pub const SYNC2: u8 = 0x62;
pub const TIM_TP: (u8, u8) = (0x0D, 0x01);
pub const ACK_ACK: (u8, u8) = (0x05, 0x01);
pub const ACK_NAK: (u8, u8) = (0x05, 0x00);
pub const TIM_TP_LEN: usize = 16;
pub const ACK_LEN: usize = 2;
pub const MAX_PAYLOAD: usize = 256;
pub const Q_ERR_INVALID: u8 = 0x10;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TimTp {
    pub tow_ms: u32,
    pub tow_sub_ms_2_32: u32,
    pub q_err_ps: i32,
    pub week: u16,
    pub flags: u8,
    pub ref_info: u8,
}

impl TimTp {
    pub fn q_err_valid(&self) -> bool {
        self.flags & Q_ERR_INVALID == 0
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    TimTp(TimTp),
    Ack { class: u8, id: u8 },
    Nak { class: u8, id: u8 },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum State {
    Sync1,
    Sync2,
    Class,
    Id,
    LenLo,
    LenHi,
    Payload,
    CkA,
    CkB,
}

#[derive(Clone, Debug)]
pub struct Tap {
    state: State,
    class: u8,
    id: u8,
    len: usize,
    at: usize,
    ck: (u8, u8),
    ck_a: u8,
    payload: [u8; TIM_TP_LEN],
    frames: u32,
    bad_checksum: u32,
}

impl Default for Tap {
    fn default() -> Self {
        Self::new()
    }
}

fn u32_at(p: &[u8], at: usize) -> u32 {
    p.get(at..at + 4)
        .and_then(|b| b.try_into().ok())
        .map_or(0, u32::from_le_bytes)
}

impl Tap {
    pub const fn new() -> Self {
        Self {
            state: State::Sync1,
            class: 0,
            id: 0,
            len: 0,
            at: 0,
            ck: (0, 0),
            ck_a: 0,
            payload: [0; TIM_TP_LEN],
            frames: 0,
            bad_checksum: 0,
        }
    }

    pub fn frames(&self) -> u32 {
        self.frames
    }

    pub fn bad_checksum(&self) -> u32 {
        self.bad_checksum
    }

    fn sum(&mut self, byte: u8) {
        self.ck.0 = self.ck.0.wrapping_add(byte);
        self.ck.1 = self.ck.1.wrapping_add(self.ck.0);
    }

    fn after_header(&mut self) -> State {
        if self.len > MAX_PAYLOAD {
            State::Sync1
        } else if self.len == 0 {
            State::CkA
        } else {
            State::Payload
        }
    }

    pub fn push(&mut self, byte: u8) -> Option<Event> {
        self.state = match self.state {
            State::Sync1 if byte == SYNC1 => State::Sync2,
            State::Sync1 => State::Sync1,
            State::Sync2 if byte == SYNC2 => {
                self.ck = (0, 0);
                State::Class
            }
            State::Sync2 if byte == SYNC1 => State::Sync2,
            State::Sync2 => State::Sync1,
            State::Class => {
                self.sum(byte);
                self.class = byte;
                State::Id
            }
            State::Id => {
                self.sum(byte);
                self.id = byte;
                State::LenLo
            }
            State::LenLo => {
                self.sum(byte);
                self.len = usize::from(byte);
                State::LenHi
            }
            State::LenHi => {
                self.sum(byte);
                self.len |= usize::from(byte) << 8;
                self.at = 0;
                self.after_header()
            }
            State::Payload => {
                self.sum(byte);
                if let Some(slot) = self.payload.get_mut(self.at) {
                    *slot = byte;
                }
                self.at += 1;
                if self.at < self.len { State::Payload } else { State::CkA }
            }
            State::CkA => {
                self.ck_a = byte;
                State::CkB
            }
            State::CkB => {
                self.state = State::Sync1;
                if (self.ck_a, byte) != self.ck {
                    self.bad_checksum = self.bad_checksum.wrapping_add(1);
                    return None;
                }
                self.frames = self.frames.wrapping_add(1);
                return self.decode();
            }
        };
        None
    }

    fn decode(&self) -> Option<Event> {
        let p = &self.payload;
        let [class, id, .., w0, w1, flags, ref_info] = *p;
        match ((self.class, self.id), self.len) {
            (TIM_TP, TIM_TP_LEN) => Some(Event::TimTp(TimTp {
                tow_ms: u32_at(p, 0),
                tow_sub_ms_2_32: u32_at(p, 4),
                q_err_ps: u32_at(p, 8) as i32,
                week: u16::from_le_bytes([w0, w1]),
                flags,
                ref_info,
            })),
            (ACK_ACK, ACK_LEN) => Some(Event::Ack { class, id }),
            (ACK_NAK, ACK_LEN) => Some(Event::Nak { class, id }),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec;
    use std::vec::Vec;

    fn frame(class: u8, id: u8, payload: &[u8]) -> Vec<u8> {
        let mut body = vec![class, id];
        body.extend_from_slice(&u16::try_from(payload.len()).unwrap().to_le_bytes());
        body.extend_from_slice(payload);
        let (mut a, mut b) = (0u8, 0u8);
        for &x in &body {
            a = a.wrapping_add(x);
            b = b.wrapping_add(a);
        }
        let mut out = vec![SYNC1, SYNC2];
        out.extend_from_slice(&body);
        out.extend_from_slice(&[a, b]);
        out
    }

    fn tim_tp_payload(tow_ms: u32, sub: u32, q_err_ps: i32, week: u16, flags: u8, ref_info: u8) -> Vec<u8> {
        let mut p = Vec::new();
        p.extend_from_slice(&tow_ms.to_le_bytes());
        p.extend_from_slice(&sub.to_le_bytes());
        p.extend_from_slice(&q_err_ps.to_le_bytes());
        p.extend_from_slice(&week.to_le_bytes());
        p.extend_from_slice(&[flags, ref_info]);
        p
    }

    fn events(tap: &mut Tap, bytes: &[u8]) -> Vec<Event> {
        bytes.iter().filter_map(|&b| tap.push(b)).collect()
    }

    #[test]
    fn an_ack_of_cfg_valset_matches_its_hand_worked_checksum() {
        let bytes = [0xB5, 0x62, 0x05, 0x01, 0x02, 0x00, 0x06, 0x8A, 0x98, 0xC1];
        assert_eq!(frame(0x05, 0x01, &[0x06, 0x8A]), bytes);
        let mut tap = Tap::new();
        assert_eq!(events(&mut tap, &bytes), [Event::Ack { class: 0x06, id: 0x8A }]);
        assert_eq!((tap.frames(), tap.bad_checksum()), (1, 0));
    }

    #[test]
    fn a_tim_tp_decodes_every_field_little_endian_with_a_negative_q_err() {
        let p = tim_tp_payload(345_601_000, 0x8000_0000, -1_234, 2_345, 0x01, 0x00);
        let mut tap = Tap::new();
        let got = events(&mut tap, &frame(0x0D, 0x01, &p));
        let want = TimTp { tow_ms: 345_601_000, tow_sub_ms_2_32: 0x8000_0000, q_err_ps: -1_234, week: 2_345, flags: 1, ref_info: 0 };
        assert_eq!(got, [Event::TimTp(want)]);
        assert!(want.q_err_valid());
        assert!(!TimTp { flags: Q_ERR_INVALID, ..want }.q_err_valid());
    }

    #[test]
    fn frames_between_garbage_a_nav_pvt_and_a_nak_are_found_and_other_frames_are_skipped_by_length() {
        let pvt = [SYNC1; 92];
        let mut bytes = vec![0x00, SYNC1, 0x00, SYNC1, SYNC1];
        bytes.extend(frame(0x01, 0x07, &pvt)[1..].iter());
        bytes.extend(frame(0x01, 0x07, &pvt));
        bytes.extend(frame(0x05, 0x00, &[0x06, 0x8A]));
        bytes.extend(frame(0x0D, 0x01, &tim_tp_payload(1_000, 0, 5, 1, 0, 0)));
        let mut tap = Tap::new();
        let got = events(&mut tap, &bytes);
        assert_eq!(got.len(), 2);
        assert_eq!(got[0], Event::Nak { class: 0x06, id: 0x8A });
        assert!(matches!(got[1], Event::TimTp(TimTp { tow_ms: 1_000, q_err_ps: 5, .. })));
        assert_eq!(tap.frames(), 4);
    }

    #[test]
    fn a_frame_split_across_reads_byte_by_byte_still_decodes() {
        let bytes = frame(0x0D, 0x01, &tim_tp_payload(7, 8, 9, 10, 0, 0));
        let mut tap = Tap::new();
        let mut got = Vec::new();
        for chunk in bytes.chunks(3) {
            got.extend(events(&mut tap, chunk));
        }
        assert_eq!(got.len(), 1);
    }

    #[test]
    fn a_bad_checksum_a_wrong_length_and_an_oversize_length_give_nothing() {
        let mut bad = frame(0x0D, 0x01, &tim_tp_payload(7, 8, 9, 10, 0, 0));
        let last = bad.len() - 1;
        bad[last] ^= 1;
        let mut tap = Tap::new();
        assert!(events(&mut tap, &bad).is_empty());
        assert_eq!(tap.bad_checksum(), 1);
        assert!(events(&mut tap, &frame(0x0D, 0x01, &[0; 15])).is_empty());
        assert!(events(&mut tap, &frame(0x05, 0x01, &[0x06])).is_empty());
        let mut huge = vec![SYNC1, SYNC2, 0x0D, 0x01, 0x01, 0x01];
        huge.extend(frame(0x05, 0x01, &[0x06, 0x8A]));
        assert_eq!(events(&mut tap, &huge), [Event::Ack { class: 0x06, id: 0x8A }]);
    }
}
