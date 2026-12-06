use crate::health::State;
use crate::led::ROLL_CALL_END_MS;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Reasons(u8);

impl Reasons {
    pub const BOOTING: Reasons = Reasons(1);
    pub const IMU1: Reasons = Reasons(1 << 1);
    pub const ESC: Reasons = Reasons(1 << 2);
    pub const BUSY: Reasons = Reasons(1 << 3);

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
        } else {
            "Arming refused: busy"
        }
    }
}

pub fn reasons(
    uptime_ms: u64,
    imu1: State,
    esc: State,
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
    if calibrating || book_busy || test_spin {
        bits |= Reasons::BUSY.0;
    }
    Reasons(bits)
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
        let ready = |uptime_ms| reasons(uptime_ms, State::Ok, State::Ok, false, false, false);
        assert_eq!(ROLL_CALL_END_MS, 9150);
        assert_eq!(ready(9149), Reasons::BOOTING);
        assert_eq!(ready(9149).refusal(), "Arming refused: booting");
        assert!(ready(9150).is_empty());
        assert!(ready(0).contains(Reasons::BOOTING));

        for state in NOT_OK {
            let r = reasons(9150, state, State::Ok, false, false, false);
            assert_eq!(r, Reasons::IMU1, "IMU1 {state:?}");
            assert_eq!(r.refusal(), "Arming refused: IMU1 not OK", "IMU1 {state:?}");
            let r = reasons(9150, State::Ok, state, false, false, false);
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
                calibrating,
                book_busy,
                test_spin,
            );
            assert_eq!(r, Reasons::BUSY);
            assert_eq!(r.refusal(), "Arming refused: busy");
        }

        let all = reasons(0, State::Failed, State::Absent, true, true, true);
        assert_eq!(all.bits(), 0b1111);
        assert_eq!(all.refusal(), "Arming refused: booting");
        assert_eq!(
            Reasons::from_bits(all.bits() & !Reasons::BOOTING.bits()).refusal(),
            "Arming refused: IMU1 not OK"
        );
        assert_eq!(Reasons::default().refusal(), "Arming refused: busy");
    }

    #[test]
    fn the_refusal_names_the_first_reason_in_the_order_booting_imu1_esc_busy() {
        let all = Reasons::BOOTING.bits() | Reasons::IMU1.bits() | Reasons::ESC.bits() | Reasons::BUSY.bits();
        let without = |gone: &[Reasons]| {
            Reasons::from_bits(gone.iter().fold(all, |bits, r| bits & !r.bits())).refusal()
        };
        assert_eq!(without(&[]), "Arming refused: booting");
        assert_eq!(without(&[Reasons::BOOTING]), "Arming refused: IMU1 not OK");
        assert_eq!(without(&[Reasons::BOOTING, Reasons::IMU1]), "Arming refused: ESC not OK");
        assert_eq!(without(&[Reasons::BOOTING, Reasons::IMU1, Reasons::ESC]), "Arming refused: busy");
    }
}
