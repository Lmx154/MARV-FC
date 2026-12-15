use crate::health::State;
use crate::led::ROLL_CALL_END_MS;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Reasons(u8);

impl Reasons {
    pub const BOOTING: Reasons = Reasons(1);
    pub const IMU1: Reasons = Reasons(1 << 1);
    pub const ESC: Reasons = Reasons(1 << 2);
    pub const BUSY: Reasons = Reasons(1 << 3);
    pub const SD: Reasons = Reasons(1 << 4);
    pub const BARO: Reasons = Reasons(1 << 5);

    pub const fn bits(self) -> u8 {
        self.0
    }

    pub const fn from_bits(bits: u8) -> Self {
        Self(bits)
    }

    pub const fn is_empty(self) -> bool {
        self.0 == 0
    }

    pub const fn contains(self, other: Reasons) -> bool {
        self.0 & other.0 == other.0
    }

    pub const fn refusal(self) -> &'static str {
        if self.contains(Self::BOOTING) {
            "Arming refused: booting"
        } else if self.contains(Self::IMU1) {
            "Arming refused: IMU1 not OK"
        } else if self.contains(Self::ESC) {
            "Arming refused: ESC not OK"
        } else if self.contains(Self::BARO) {
            "Arming refused: baro not OK"
        } else if self.contains(Self::SD) {
            "Arming refused: SD not OK"
        } else {
            "Arming refused: busy"
        }
    }
}

pub fn reasons(
    uptime_ms: u64,
    imu1: State,
    esc: State,
    baro: bool,
    sd: bool,
    calibrating: bool,
    book_busy: bool,
    test_spin: bool,
) -> Reasons {
    let mut bits = 0;
    if uptime_ms < u64::from(ROLL_CALL_END_MS) {
        bits |= Reasons::BOOTING.0;
    }
    if imu1 != State::Ok {
        bits |= Reasons::IMU1.0;
    }
    if esc != State::Ok {
        bits |= Reasons::ESC.0;
    }
    if baro {
        bits |= Reasons::BARO.0;
    }
    if sd {
        bits |= Reasons::SD.0;
    }
    if calibrating || book_busy || test_spin {
        bits |= Reasons::BUSY.0;
    }
    Reasons(bits)
}

pub const BARO_STALE_US: u64 = 1_000_000;
pub const BARO_FREE_MS: u64 = 5_000;

pub fn baro_healthy(state: State, stuck: bool, newest_us_pa: Option<(u64, f32)>, now_us: u64) -> bool {
    state == State::Ok
        && !stuck
        && newest_us_pa.is_some_and(|(t_us, pressure_pa)| {
            now_us.saturating_sub(t_us) < BARO_STALE_US && pressure_pa.is_finite() && pressure_pa > 0.0
        })
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct BaroCheck {
    was_armed: bool,
    last_arms: u32,
    free_until_ms: Option<u64>,
}

impl BaroCheck {
    pub const fn new() -> Self {
        Self { was_armed: false, last_arms: 0, free_until_ms: None }
    }

    pub fn refuses(&mut self, now_ms: u64, armed: bool, arms: u32, healthy: bool) -> bool {
        if armed {
            self.was_armed = true;
            self.last_arms = arms;
            self.free_until_ms = None;
            return false;
        }
        if self.was_armed || arms != self.last_arms {
            self.was_armed = false;
            self.last_arms = arms;
            self.free_until_ms = Some(now_ms.saturating_add(BARO_FREE_MS));
        }
        if self.free_until_ms.is_some_and(|until| now_ms < until) {
            return false;
        }
        !healthy
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SdCheck {
    met: bool,
}

impl SdCheck {
    pub const fn new() -> Self {
        Self { met: false }
    }

    pub fn refuses(&mut self, required: bool, sd: State) -> bool {
        self.met |= !required || sd == State::Ok;
        !self.met
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const NOT_OK: [State; 5] = [
        State::Starting,
        State::Degraded,
        State::Recovering,
        State::Failed,
        State::Absent,
    ];

    #[test]
    fn reasons_empty_only_when_all_four_hold() {
        let ready = |uptime_ms| reasons(uptime_ms, State::Ok, State::Ok, false, false, false, false, false);
        assert_eq!(ROLL_CALL_END_MS, 9150);
        assert_eq!(ready(9149), Reasons::BOOTING);
        assert_eq!(ready(9149).refusal(), "Arming refused: booting");
        assert!(ready(9150).is_empty());
        assert!(ready(0).contains(Reasons::BOOTING));

        for state in NOT_OK {
            let r = reasons(9150, state, State::Ok, false, false, false, false, false);
            assert_eq!(r, Reasons::IMU1, "IMU1 {state:?}");
            assert_eq!(r.refusal(), "Arming refused: IMU1 not OK", "IMU1 {state:?}");
            let r = reasons(9150, State::Ok, state, false, false, false, false, false);
            assert_eq!(r, Reasons::ESC, "ESC {state:?}");
            assert_eq!(r.refusal(), "Arming refused: ESC not OK", "ESC {state:?}");
        }

        for (calibrating, book_busy, test_spin) in [
            (true, false, false),
            (false, true, false),
            (false, false, true),
        ] {
            let r = reasons(
                9150,
                State::Ok,
                State::Ok,
                false,
                false,
                calibrating,
                book_busy,
                test_spin,
            );
            assert_eq!(r, Reasons::BUSY);
            assert_eq!(r.refusal(), "Arming refused: busy");
        }

        let all = reasons(0, State::Failed, State::Absent, false, false, true, true, true);
        assert_eq!(all.bits(), 0b1111);
        assert_eq!(reasons(0, State::Failed, State::Absent, false, true, true, true, true).bits(), 0b11111);
        assert_eq!(all.refusal(), "Arming refused: booting");
        assert_eq!(
            Reasons::from_bits(all.bits() & !Reasons::BOOTING.bits()).refusal(),
            "Arming refused: IMU1 not OK"
        );
        assert_eq!(Reasons::default().refusal(), "Arming refused: busy");
    }

    #[test]
    fn the_refusal_names_the_first_reason_in_the_order_booting_imu1_esc_baro_sd_busy() {
        let all = Reasons::BOOTING.bits()
            | Reasons::IMU1.bits()
            | Reasons::ESC.bits()
            | Reasons::BARO.bits()
            | Reasons::SD.bits()
            | Reasons::BUSY.bits();
        let without = |gone: &[Reasons]| {
            Reasons::from_bits(gone.iter().fold(all, |bits, r| bits & !r.bits())).refusal()
        };
        assert_eq!(without(&[]), "Arming refused: booting");
        assert_eq!(without(&[Reasons::BOOTING]), "Arming refused: IMU1 not OK");
        assert_eq!(without(&[Reasons::BOOTING, Reasons::IMU1]), "Arming refused: ESC not OK");
        assert_eq!(without(&[Reasons::BOOTING, Reasons::IMU1, Reasons::ESC]), "Arming refused: baro not OK");
        assert_eq!(without(&[Reasons::BOOTING, Reasons::IMU1, Reasons::ESC, Reasons::BARO]), "Arming refused: SD not OK");
        assert_eq!(
            without(&[Reasons::BOOTING, Reasons::IMU1, Reasons::ESC, Reasons::BARO, Reasons::SD]),
            "Arming refused: busy"
        );
        let r = reasons(9150, State::Ok, State::Ok, true, false, false, false, false);
        assert_eq!(r, Reasons::BARO);
        assert_eq!(Reasons::BARO.bits(), 1 << 5);
    }

    #[test]
    fn baro_healthy_needs_ok_not_stuck_a_sample_under_one_second_old_and_a_finite_positive_pressure() {
        let now = 10_000_000;
        let fresh = Some((now - 500_000, 101_325.0));
        assert!(baro_healthy(State::Ok, false, fresh, now));
        for state in NOT_OK {
            assert!(!baro_healthy(state, false, fresh, now), "{state:?}");
        }
        assert!(!baro_healthy(State::Ok, true, fresh, now));
        assert!(!baro_healthy(State::Ok, false, None, now));
        assert!(baro_healthy(State::Ok, false, Some((now - 999_999, 101_325.0)), now));
        assert!(!baro_healthy(State::Ok, false, Some((now - 1_000_000, 101_325.0)), now));
        assert!(!baro_healthy(State::Ok, false, Some((now - 1_000_001, 101_325.0)), now));
        assert!(baro_healthy(State::Ok, false, Some((now + 5, 101_325.0)), now));
        for bad in [f32::NAN, 0.0, -1.0, -101_325.0, f32::INFINITY, f32::NEG_INFINITY] {
            assert!(!baro_healthy(State::Ok, false, Some((now, bad)), now), "{bad}");
        }
    }

    #[test]
    fn the_baro_check_refuses_when_unhealthy_never_while_armed_and_frees_five_seconds_after_disarm() {
        let mut check = BaroCheck::new();
        assert!(check.refuses(0, false, 0, false));
        assert!(!check.refuses(10, false, 0, true));
        assert!(check.refuses(20, false, 0, false));
        assert!(!check.refuses(30, true, 0, false));
        assert!(!check.refuses(40, true, 0, true));
        assert!(!check.refuses(1_000, false, 0, false));
        assert!(!check.refuses(1_000 + BARO_FREE_MS - 1, false, 0, false));
        assert!(check.refuses(1_000 + BARO_FREE_MS, false, 0, false));
        let mut check = BaroCheck::new();
        assert!(!check.refuses(100, true, 0, false));
        assert!(!check.refuses(200, false, 0, false));
        assert!(!check.refuses(200 + BARO_FREE_MS - 1, false, 0, false));
        assert!(check.refuses(200 + BARO_FREE_MS, false, 0, false));
        assert!(check.refuses(200 + BARO_FREE_MS + 1, false, 0, false));
        assert!(!check.refuses(200 + BARO_FREE_MS + 2, false, 0, true));
        assert!(check.refuses(200 + BARO_FREE_MS + 3, false, 0, false));
        assert!(!check.refuses(20_000, true, 0, false));
        assert!(!check.refuses(20_100, false, 0, false));
        assert!(!check.refuses(20_100 + BARO_FREE_MS - 1, false, 0, false));
        assert!(check.refuses(20_100 + BARO_FREE_MS, false, 0, false));
    }

    #[test]
    fn a_baro_that_died_on_the_pad_after_being_ok_is_refused_and_a_dead_one_at_power_up_too() {
        let mut check = BaroCheck::new();
        for t in 0..5 {
            assert!(!check.refuses(t * 100, false, 0, true));
        }
        for t in 5..100 {
            assert!(check.refuses(t * 100, false, 0, false));
        }
    }

    #[test]
    fn through_the_real_handshake_a_re_arm_after_the_baro_died_is_allowed_at_4999_ms_and_refused_at_5001_ms() {
        use crate::handshake::Handshake;
        for (gap_ms, allowed) in [(4_999u64, true), (5_001, false)] {
            let mut check = BaroCheck::new();
            let hs = Handshake::new();
            let step = |check: &mut BaroCheck, hs: &Handshake, t: u64, healthy: bool| {
                let r = reasons(9150 + t, State::Ok, State::Ok, check.refuses(9150 + t, hs.armed(), hs.arms(), healthy), false, false, false, false);
                hs.set_permit(r.is_empty());
            };
            step(&mut check, &hs, 0, true);
            assert!(hs.try_arm());
            step(&mut check, &hs, 10, false);
            assert!(hs.armed());
            step(&mut check, &hs, 20, false);
            hs.disarm();
            step(&mut check, &hs, 30, false);
            step(&mut check, &hs, 30 + gap_ms, false);
            assert_eq!(hs.try_arm(), allowed, "gap {gap_ms}");
        }
    }

    #[test]
    fn an_arming_the_ticks_never_saw_renews_the_free_window_and_the_ground_case_stays_refused() {
        use crate::handshake::Handshake;
        let hs = Handshake::new();
        hs.set_permit(true);
        let mut check = BaroCheck::new();
        let t0 = 100_000u64;
        assert!(!check.refuses(t0 - 10, hs.armed(), hs.arms(), true));
        assert!(hs.try_arm());
        assert!(!check.refuses(t0, hs.armed(), hs.arms(), true));
        hs.disarm();
        assert!(!check.refuses(t0 + 10, hs.armed(), hs.arms(), false));
        assert!(hs.try_arm());
        hs.disarm();
        assert!(!check.refuses(t0 + 4_900 + 10, hs.armed(), hs.arms(), false));
        assert!(!check.refuses(t0 + 6_000, hs.armed(), hs.arms(), false));
        assert!(!check.refuses(t0 + 4_910 + BARO_FREE_MS - 1, hs.armed(), hs.arms(), false));
        assert!(check.refuses(t0 + 4_910 + BARO_FREE_MS, hs.armed(), hs.arms(), false));

        let hs = Handshake::new();
        hs.set_permit(true);
        let mut check = BaroCheck::new();
        assert!(hs.try_arm());
        assert!(!check.refuses(1_000, hs.armed(), hs.arms(), false));
        hs.disarm();
        assert!(!check.refuses(1_010, hs.armed(), hs.arms(), false));
        assert!(!check.refuses(1_010 + BARO_FREE_MS - 1, hs.armed(), hs.arms(), false));
        assert!(check.refuses(1_010 + BARO_FREE_MS, hs.armed(), hs.arms(), false));
        assert!(check.refuses(60_000, hs.armed(), hs.arms(), false));
    }

    #[test]
    fn the_arm_count_wraps_without_a_new_window_being_missed() {
        let mut check = BaroCheck::new();
        assert!(!check.refuses(0, true, u32::MAX, false));
        assert!(!check.refuses(10, false, 0, false));
        assert!(!check.refuses(10 + BARO_FREE_MS - 1, false, 0, false));
        assert!(check.refuses(10 + BARO_FREE_MS, false, 0, false));
    }

    #[test]
    fn the_sd_reason_alone_is_exactly_sd_and_the_sd_flag_false_changes_nothing() {
        let r = reasons(9150, State::Ok, State::Ok, false, true, false, false, false);
        assert_eq!(r, Reasons::SD);
        assert_eq!(r.refusal(), "Arming refused: SD not OK");
        assert!(reasons(9150, State::Ok, State::Ok, false, false, false, false, false).is_empty());
    }

    const ALL: [State; 6] = [
        State::Starting,
        State::Ok,
        State::Degraded,
        State::Recovering,
        State::Failed,
        State::Absent,
    ];

    fn sequence(len: usize, mut code: usize) -> [(bool, State); 4] {
        let mut out = [(false, State::Ok); 4];
        for slot in out.iter_mut().take(len) {
            let digit = code % 12;
            code /= 12;
            *slot = (digit >= 6, ALL[digit % 6]);
        }
        out
    }

    #[test]
    fn the_sd_latch_is_monotone_and_refuses_only_while_every_call_so_far_required_it_and_saw_a_state_not_ok() {
        for len in 0..=4 {
            for code in 0..12usize.pow(len as u32) {
                let seq = sequence(len, code);
                let mut check = SdCheck::new();
                let mut released = false;
                let mut all_required_not_ok = true;
                for &(required, state) in &seq[..len] {
                    all_required_not_ok &= required && state != State::Ok;
                    let refused = check.refuses(required, state);
                    assert_eq!(refused, all_required_not_ok);
                    if released {
                        assert!(!refused);
                    }
                    released |= !refused;
                }
            }
        }
    }

    #[test]
    fn with_the_parameter_off_the_sd_latch_never_refuses() {
        for first in ALL {
            for len in 0..=3 {
                for code in 0..12usize.pow(len as u32) {
                    let seq = sequence(len, code);
                    let mut check = SdCheck::new();
                    assert!(!check.refuses(false, first));
                    for &(required, state) in &seq[..len] {
                        assert!(!check.refuses(required, state));
                    }
                }
            }
        }
    }

    #[test]
    fn the_sd_latch_through_the_real_handshake_refuses_until_the_card_was_ok_once_and_never_again() {
        use crate::handshake::Handshake;
        let step = |check: &mut SdCheck, hs: &Handshake, sd: State| {
            let r = reasons(9150, State::Ok, State::Ok, false, check.refuses(true, sd), false, false, false);
            hs.set_permit(r.is_empty());
        };
        for len in 0..=4 {
            for code in 0..12usize.pow(len as u32) {
                let seq = sequence(len, code);
                let mut check = SdCheck::new();
                let hs = Handshake::new();
                let mut ok_seen = false;
                for &(_, state) in &seq[..len] {
                    step(&mut check, &hs, state);
                    ok_seen |= state == State::Ok;
                    if ok_seen {
                        assert!(hs.try_arm());
                        hs.disarm();
                    } else {
                        assert!(!hs.try_arm());
                        assert!(!hs.armed());
                    }
                }
            }
        }
        let mut check = SdCheck::new();
        let hs = Handshake::new();
        step(&mut check, &hs, State::Ok);
        assert!(hs.try_arm());
        hs.disarm();
        for state in ALL {
            step(&mut check, &hs, state);
            assert!(hs.try_arm());
            hs.disarm();
        }
    }
}
