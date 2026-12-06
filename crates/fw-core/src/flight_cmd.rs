use core::sync::atomic::{AtomicU32, Ordering};

use mavlink_device::marv::MavCmd;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FlightCommand {
    Start,
    Pause,
    Abort,
    Land,
    Return,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Decoded {
    Other,
    BadParams,
    Command(FlightCommand),
}

pub fn decode(command: MavCmd, params_any: &[f32; 7]) -> Decoded {
    match command {
        MavCmd::MAV_CMD_MISSION_START => Decoded::Command(FlightCommand::Start),
        MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH => Decoded::Command(FlightCommand::Return),
        MavCmd::MAV_CMD_DO_PAUSE_CONTINUE if params_any[0] == 0.0 => Decoded::Command(FlightCommand::Pause),
        MavCmd::MAV_CMD_DO_SET_MODE if params_any[0] == 1.0 && params_any[1] == 3.0 => Decoded::Command(FlightCommand::Abort),
        MavCmd::MAV_CMD_DO_SET_MODE if params_any[0] == 1.0 && params_any[1] == 6.0 => Decoded::Command(FlightCommand::Land),
        MavCmd::MAV_CMD_DO_PAUSE_CONTINUE | MavCmd::MAV_CMD_DO_SET_MODE => Decoded::BadParams,
        _ => Decoded::Other,
    }
}

pub const STATION: (u8, u8) = (255, 190);

pub fn station_heartbeat_us(kept: Option<u64>, last_gcs_us: Option<u64>, sender: Option<(u8, u8)>) -> Option<u64> {
    match (last_gcs_us, sender) {
        (Some(t), Some(s)) if s == STATION => Some(t),
        _ => kept,
    }
}

pub const SENDERS_SEEN_MAX: usize = 8;

#[derive(Clone, Copy, Debug, Default)]
pub struct SendersSeen {
    seen: [(u8, u8); SENDERS_SEEN_MAX],
    n: usize,
}

impl SendersSeen {
    pub const fn new() -> Self {
        Self { seen: [(0, 0); SENDERS_SEEN_MAX], n: 0 }
    }

    pub fn first(&mut self, sender: (u8, u8)) -> bool {
        let kept = self.seen.get(..self.n).unwrap_or_default();
        if kept.contains(&sender) {
            return false;
        }
        match self.seen.get_mut(self.n) {
            Some(slot) => {
                *slot = sender;
                self.n += 1;
                true
            }
            None => false,
        }
    }
}

const RADIO: u8 = 0x10;

pub fn request_byte(command: FlightCommand, radio: bool) -> u8 {
    let c = match command {
        FlightCommand::Start => 1,
        FlightCommand::Pause => 2,
        FlightCommand::Abort => 3,
        FlightCommand::Land => 4,
        FlightCommand::Return => 5,
    };
    c | if radio { RADIO } else { 0 }
}

pub fn request_of(byte: u8) -> Option<(FlightCommand, bool)> {
    let c = match byte & !RADIO {
        1 => FlightCommand::Start,
        2 => FlightCommand::Pause,
        3 => FlightCommand::Abort,
        4 => FlightCommand::Land,
        5 => FlightCommand::Return,
        _ => return None,
    };
    Some((c, byte & RADIO != 0))
}

pub const ACCEPTED: u8 = 0xFF;

const SEQ_MASK: u32 = 0x00FF_FFFF;

fn word(seq: u32, payload: u8) -> u32 {
    (seq << 8) | u32::from(payload)
}

pub struct Mailbox {
    req: AtomicU32,
    ans: AtomicU32,
    claim: AtomicU32,
    last: AtomicU32,
}

impl Default for Mailbox {
    fn default() -> Self {
        Self::new()
    }
}

impl Mailbox {
    pub const fn new() -> Self {
        Self {
            req: AtomicU32::new(0),
            ans: AtomicU32::new(0),
            claim: AtomicU32::new(0),
            last: AtomicU32::new(0),
        }
    }

    pub fn post(&self, payload: u8) -> Option<u32> {
        let mut seq = (self.last.load(Ordering::Relaxed).wrapping_add(1)) & SEQ_MASK;
        if seq == 0 {
            seq = 1;
        }
        self.claim.compare_exchange(0, seq, Ordering::Acquire, Ordering::Relaxed).ok()?;
        self.last.store(seq, Ordering::Relaxed);
        if self.req.compare_exchange(0, word(seq, payload), Ordering::Release, Ordering::Relaxed).is_err() {
            self.claim.store(0, Ordering::Release);
            return None;
        }
        Some(seq)
    }

    pub fn poll(&self, seq: u32) -> Option<u8> {
        let a = self.ans.load(Ordering::Acquire);
        (seq != 0 && a >> 8 == seq).then_some(a as u8)
    }

    pub fn withdraw(&self, seq: u32, payload: u8) -> bool {
        self.req
            .compare_exchange(word(seq, payload), 0, Ordering::AcqRel, Ordering::Relaxed)
            .is_ok()
    }

    pub fn end(&self, seq: u32, payload: u8) {
        let _ = self.withdraw(seq, payload);
        let _ = self.claim.compare_exchange(seq, 0, Ordering::Release, Ordering::Relaxed);
    }

    pub fn take(&self) -> Option<(u32, u8)> {
        if self.req.load(Ordering::Relaxed) == 0 {
            return None;
        }
        let w = self.req.swap(0, Ordering::AcqRel);
        (w != 0).then_some((w >> 8, w as u8))
    }

    pub fn answer(&self, seq: u32, payload: u8) {
        self.ans.store(word(seq & SEQ_MASK, payload), Ordering::Release);
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Exchange {
    Answered(u8),
    Timeout,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pending {
    seq: u32,
    payload: u8,
    posted_us: u64,
    taken: bool,
}

impl Pending {
    pub fn post(mailbox: &Mailbox, payload: u8, now_us: u64) -> Option<Pending> {
        let seq = mailbox.post(payload)?;
        Some(Pending { seq, payload, posted_us: now_us, taken: false })
    }

    pub fn check(&mut self, mailbox: &Mailbox, now_us: u64, bound_us: u64) -> Option<Exchange> {
        if let Some(a) = mailbox.poll(self.seq) {
            mailbox.end(self.seq, self.payload);
            return Some(Exchange::Answered(a));
        }
        if !self.taken && now_us.saturating_sub(self.posted_us) >= bound_us {
            if mailbox.withdraw(self.seq, self.payload) {
                mailbox.end(self.seq, self.payload);
                return Some(Exchange::Timeout);
            }
            self.taken = true;
        }
        None
    }

    pub fn abandon(self, mailbox: &Mailbox) {
        mailbox.end(self.seq, self.payload);
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;

    const P: [f32; 7] = [0.0; 7];

    fn with(i: usize, v: f32, j: usize, w: f32) -> [f32; 7] {
        let mut p = P;
        p[i] = v;
        p[j] = w;
        p
    }

    #[test]
    fn decode_table_of_the_contract() {
        use FlightCommand::*;
        assert_eq!(decode(MavCmd::MAV_CMD_MISSION_START, &P), Decoded::Command(Start));
        assert_eq!(decode(MavCmd::MAV_CMD_MISSION_START, &[1.0; 7]), Decoded::Command(Start), "ignored");
        assert_eq!(decode(MavCmd::MAV_CMD_DO_PAUSE_CONTINUE, &P), Decoded::Command(Pause));
        assert_eq!(decode(MavCmd::MAV_CMD_DO_PAUSE_CONTINUE, &with(0, 1.0, 1, 0.0)), Decoded::BadParams, "continue");
        assert_eq!(decode(MavCmd::MAV_CMD_DO_PAUSE_CONTINUE, &with(0, f32::NAN, 1, 0.0)), Decoded::BadParams);
        assert_eq!(decode(MavCmd::MAV_CMD_DO_SET_MODE, &with(0, 1.0, 1, 3.0)), Decoded::Command(Abort));
        assert_eq!(decode(MavCmd::MAV_CMD_DO_SET_MODE, &with(0, 1.0, 1, 6.0)), Decoded::Command(Land));
        for (p1, p2) in [(0.0, 3.0), (0.0, 6.0), (1.0, 4.0), (1.0, 0.0), (2.0, 3.0), (1.0, 3.5), (1.0, f32::NAN)] {
            assert_eq!(decode(MavCmd::MAV_CMD_DO_SET_MODE, &with(0, p1, 1, p2)), Decoded::BadParams, "{p1} {p2}");
        }
        assert_eq!(decode(MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH, &P), Decoded::Command(Return));
        for c in [
            MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION,
            MavCmd::MAV_CMD_PREFLIGHT_STORAGE,
            MavCmd::MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN,
            MavCmd::MAV_CMD_DO_MOTOR_TEST,
            MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
            MavCmd::MAV_CMD_NAV_LAND,
        ] {
            assert_eq!(decode(c, &P), Decoded::Other);
        }
    }

    #[test]
    fn only_pause_param1_and_set_mode_param1_and_param2_are_checked() {
        use FlightCommand::*;
        let ones = [1.0; 7];
        assert_eq!(decode(MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH, &ones), Decoded::Command(Return));
        assert_eq!(decode(MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH, &[f32::NAN; 7]), Decoded::Command(Return));
        assert_eq!(decode(MavCmd::MAV_CMD_MISSION_START, &[f32::NAN; 7]), Decoded::Command(Start));
        let mut pause = ones;
        pause[0] = 0.0;
        assert_eq!(decode(MavCmd::MAV_CMD_DO_PAUSE_CONTINUE, &pause), Decoded::Command(Pause));
        let mut abort = ones;
        abort[1] = 3.0;
        assert_eq!(decode(MavCmd::MAV_CMD_DO_SET_MODE, &abort), Decoded::Command(Abort));
        abort[1] = 6.0;
        assert_eq!(decode(MavCmd::MAV_CMD_DO_SET_MODE, &abort), Decoded::Command(Land));
    }

    #[test]
    fn the_request_byte_is_the_command_one_to_five_with_the_radio_bit_0x10() {
        use FlightCommand::*;
        for (n, c) in [Start, Pause, Abort, Land, Return].into_iter().enumerate() {
            assert_eq!(request_byte(c, false), n as u8 + 1);
            assert_eq!(request_byte(c, true), n as u8 + 1 + 0x10);
        }
    }

    #[test]
    fn only_the_station_sender_moves_the_station_heartbeat_time() {
        assert_eq!(station_heartbeat_us(None, None, None), None, "no heartbeat: none");
        let t = station_heartbeat_us(None, Some(1_000), Some(STATION));
        assert_eq!(t, Some(1_000), "the station at t1");
        let t = station_heartbeat_us(t, Some(2_000), Some((254, 190)));
        assert_eq!(t, Some(1_000), "another GCS-type sender at t2 does not move it");
        for other in [(255, 191), (0, 190), (1, 1), (255, 0)] {
            assert_eq!(station_heartbeat_us(t, Some(2_500), Some(other)), Some(1_000), "{other:?}");
        }
        assert_eq!(station_heartbeat_us(t, None, None), Some(1_000), "never cleared");
        let t = station_heartbeat_us(t, Some(3_000), Some(STATION));
        assert_eq!(t, Some(3_000), "the station at t3");
        assert_eq!(station_heartbeat_us(None, Some(2_000), Some((254, 190))), None, "only others: none");
        assert_eq!(STATION, (255, 190));
    }

    #[test]
    fn request_byte_round_trips_and_rejects_others() {
        use FlightCommand::*;
        for c in [Start, Pause, Abort, Land, Return] {
            for radio in [false, true] {
                assert_eq!(request_of(request_byte(c, radio)), Some((c, radio)));
            }
        }
        for b in [0u8, 6, 0x10, 0x16, 0x20, 0xFF] {
            assert_eq!(request_of(b), None, "{b:#x}");
        }
    }

    #[test]
    fn senders_seen_reports_each_sender_once_up_to_the_cap() {
        let mut s = SendersSeen::new();
        assert!(s.first(STATION));
        assert!(!s.first(STATION), "seen already");
        assert!(s.first((1, 1)));
        assert!(!s.first((1, 1)));
        for k in 2..SENDERS_SEEN_MAX as u8 {
            assert!(s.first((k, 0)), "{k}");
        }
        assert!(!s.first((200, 0)), "the cap: no ninth");
        assert!(!s.first(STATION));
    }

    #[test]
    fn a_request_is_taken_exactly_once_and_answered_with_its_sequence_number() {
        let m = Mailbox::new();
        let s = m.post(0x11).unwrap();
        assert_eq!(m.post(0x12), None, "one command at a time");
        assert_eq!(m.take(), Some((s, 0x11)));
        assert_eq!(m.take(), None, "consumed once");
        assert_eq!(m.poll(s), None);
        m.answer(s, ACCEPTED);
        assert_eq!(m.poll(s), Some(ACCEPTED));
        assert!(!m.withdraw(s, 0x11), "already taken");
        m.end(s, 0x11);
        let s2 = m.post(0x13).unwrap();
        assert_ne!(s2, s);
        assert_eq!(m.poll(s2), None, "the old answer is not the new one's");
    }

    #[test]
    fn take_on_an_empty_slot_is_none_and_leaves_it_empty_and_postable() {
        let m = Mailbox::new();
        for _ in 0..3 {
            assert_eq!(m.take(), None);
            assert_eq!(m.req.load(Ordering::Relaxed), 0);
        }
        let s = m.post(0x12).unwrap();
        assert_eq!(m.take(), Some((s, 0x12)), "a request posted after empty takes is taken once");
        assert_eq!(m.take(), None);
        assert_eq!(m.poll(s), None, "the empty takes answered nothing");
    }

    #[test]
    fn no_replay_after_a_restart_of_the_flight_side() {
        let m = Mailbox::new();
        let s = m.post(0x14).unwrap();
        assert_eq!(m.take(), Some((s, 0x14)));
        for _ in 0..3 {
            assert_eq!(m.take(), None);
        }
        let fresh = Mailbox::new();
        assert_eq!(fresh.take(), None);
        assert_eq!(fresh.poll(0), None, "sequence 0 is never an answer");
    }

    #[test]
    fn sequence_numbers_wrap_past_zero_and_a_stale_answer_is_never_taken() {
        let m = Mailbox::new();
        m.last.store(SEQ_MASK - 1, Ordering::Relaxed);
        let a = m.post(1).unwrap();
        assert_eq!(a, SEQ_MASK);
        assert_eq!(m.take(), Some((a, 1)));
        m.answer(a, 4);
        m.end(a, 1);
        let b = m.post(2).unwrap();
        assert_eq!(b, 1, "0 is skipped");
        assert_eq!(m.poll(b), None, "the answer to {a:#x} is not {b}'s");
        assert_eq!(m.take(), Some((1, 2)));
        m.answer(b, 8);
        assert_eq!(m.poll(b), Some(8));
        m.end(b, 2);
    }

    #[test]
    fn pending_check_answers_and_times_out_both_ways_and_abandon_withdraws() {
        let m = Mailbox::new();
        let mut p = Pending::post(&m, 0x13, 0).unwrap();
        assert_eq!(p.check(&m, 10, 100), None);
        let (s, b) = m.take().unwrap();
        assert_eq!(b, 0x13);
        assert_eq!(p.check(&m, 20, 100), None);
        m.answer(s, 13);
        assert_eq!(p.check(&m, 30, 100), Some(Exchange::Answered(13)));
        let mut p = Pending::post(&m, 0x11, 1_000).unwrap();
        assert_eq!(Pending::post(&m, 0x12, 1_000), None, "one at a time");
        assert_eq!(p.check(&m, 1_099, 100), None);
        assert_eq!(p.check(&m, 1_100, 100), Some(Exchange::Timeout));
        assert_eq!(m.take(), None, "a withdrawn request is never applied");
        let mut p = Pending::post(&m, 0x14, 3_000).unwrap();
        let (s, _) = m.take().unwrap();
        assert_eq!(p.check(&m, 3_150, 100), None);
        m.answer(s, ACCEPTED);
        assert_eq!(p.check(&m, 3_160, 100), Some(Exchange::Answered(ACCEPTED)));
        let p = Pending::post(&m, 0x15, 4_000).unwrap();
        p.abandon(&m);
        assert_eq!(m.take(), None);
        assert!(Pending::post(&m, 0x15, 4_001).is_some());
    }

    #[test]
    fn a_taken_command_is_never_timed_out_only_answered_or_dropped_with_its_link() {
        let m = Mailbox::new();
        let mut p = Pending::post(&m, 0x13, 0).unwrap();
        let (s, _) = m.take().unwrap();
        assert_eq!(p.check(&m, 100, 100), None, "taken: wait for its answer");
        for t in [200, 10_000, 60_000_000] {
            assert_eq!(p.check(&m, t, 100), None, "still waiting at {t}");
        }
        m.answer(s, ACCEPTED);
        assert_eq!(p.check(&m, 60_000_001, 100), Some(Exchange::Answered(ACCEPTED)));
        let mut p = Pending::post(&m, 0x14, 1_000).unwrap();
        let (old, _) = m.take().unwrap();
        assert_eq!(p.check(&m, 1_000_000, 100), None);
        assert_eq!(Pending::post(&m, 0x15, 1_000_000), None, "still outstanding");
        p.abandon(&m);
        let mut q = Pending::post(&m, 0x15, 2_000_000).unwrap();
        m.answer(old, 4);
        assert_eq!(q.check(&m, 2_000_010, 100), None, "the answer to {old} is not the next command's");
        let (s, b) = m.take().unwrap();
        assert_eq!((b, s != old), (0x15, true));
        m.answer(s, 9);
        assert_eq!(q.check(&m, 2_000_020, 100), Some(Exchange::Answered(9)));
        assert!(Pending::post(&m, 0x11, 2_000_030).is_some(), "ended: free");
    }
}
