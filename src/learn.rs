//! The station's motor-learner commands (design perf-learn-20261127 M5, `docs/motor-learn.md`): `MAV_CMD_USER_1`
//! (31010), answered at once on core 0 (no action book entry, like the motor test).
//! param1 = 1 read: param2 the index ([`read`]); the value in `COMMAND_ACK.result_param2`.
//! param1 = 2 save: the live map's covered knots into the `LRN_*` parameters, then the one flash save (read back).
//! param1 = 3 clear: the `LRN_*` parameters to their defaults (nothing saved), then the flash save.
//! Every one is refused while armed, while flight throttles are sent or while a motor-test spin runs; save and clear also
//! while an action runs. The saved map is the learner's starting point at the next boot only: nothing flies on it.
//! The live map comes from core 1 ([`crate::flight::LEARN_MAP`], written at disarmed steps).

use core::cell::RefCell;

use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use fw_core::xcore::TripleReader;
use fw_flight::learn_store::{self, Saved};
use fw_flight::motor_learn::{KNOTS, LiveMap, Prior};
use mavlink_device::dialect::MavSeverity;
use mavlink_device::marv::MavResult;
use mavlink_device::{CommandOutcome, CommandRequest};

use crate::store;

/// `result_param2` of a refusal: armed (or throttles sent, or a motor-test spin).
pub const CODE_ARMED: i32 = 1;
/// `result_param2` of a refusal: no live map from the flight core yet.
pub const CODE_NO_MAP: i32 = 2;
/// `result_param2` of a refusal: unknown operation or index.
pub const CODE_BAD: i32 = 3;
/// `result_param2` of a refusal: an action (a calibration, a save) is running.
pub const CODE_BUSY: i32 = 4;
/// `result_param2` of a failed save: the flash save failed (the parameters are put back).
pub const CODE_FLASH: i32 = 5;

const OP_READ: f32 = 1.0;
const OP_SAVE: f32 = 2.0;
const OP_CLEAR: f32 = 3.0;

/// Core 0's reader of the live map, taken at first use.
static LIVE: Mutex<CriticalSectionRawMutex, RefCell<Option<TripleReader<'static, Option<LiveMap>>>>> =
    Mutex::new(RefCell::new(None));

/// The latest live map core 1 handed over; `None` before the first.
fn live() -> Option<LiveMap> {
    LIVE.lock(|r| {
        let mut r = r.borrow_mut();
        if r.is_none() {
            *r = crate::flight::LEARN_MAP.take_reader();
        }
        r.as_mut().and_then(|r| r.read().0)
    })
}

fn answer(result: MavResult, code: i32) -> CommandOutcome {
    CommandOutcome { result, progress: 0, result_param2: code }
}

/// The stored map's state for the station: 0 nothing saved, 1 usable, 2 schema version, 3 card changed, 4 a knot out of
/// the form, 5 K_F out of range.
fn status(s: &Saved, prior: &Prior) -> i32 {
    match learn_store::check(s, prior, learn_store::card_kf()) {
        Ok(false) => 0,
        Ok(true) => 1,
        Err("schema version") => 2,
        Err("card changed") => 3,
        Err("knot out of range") => 4,
        Err(_) => 5,
    }
}

/// One read (disarmed): 0..=67 live knot m*17+k, 68 live K_F (f32 bits), 100..=167 saved knot (0: nothing saved there
/// or the stored map not usable), 168 saved `LRN_KF` (f32 bits; 0 the card's), 169 the stored map's [`status`],
/// 200..=216 the card prior's knot k (count 0), 217 the card's K_F (f32 bits), 218 this firmware's card hash. Knots in
/// the readout form (`learn_store::pack`).
fn read(index: usize) -> Option<i32> {
    let prior = Prior::card();
    let n = 4 * KNOTS;
    match index {
        i if i < n => live().map(|l| learn_store::live_knot(&l, i / KNOTS, i % KNOTS)),
        68 => live().map(|l| l.kf.to_bits() as i32),
        i if (100..100 + n).contains(&i) || i == 168 || i == 169 => {
            let s = store::with(|p| fw_settings::learn::saved(p))?;
            let usable = status(&s, &prior) == 1;
            Some(match i {
                168 => s.kf.to_bits() as i32,
                169 => status(&s, &prior),
                i if usable => learn_store::saved_knot(&s, &prior, (i - 100) / KNOTS, (i - 100) % KNOTS),
                _ => 0,
            })
        }
        i if (200..200 + KNOTS).contains(&i) => Some(learn_store::prior_knot(&prior, i - 200)),
        217 => Some(learn_store::card_kf().to_bits() as i32),
        218 => Some(learn_store::card_hash()),
        _ => None,
    }
}

/// `MAV_CMD_USER_1`: see the module text.
pub fn command(req: &CommandRequest, now_ms: u64) -> CommandOutcome {
    let op = req.params[0];
    let what = if op == OP_SAVE { "save" } else { "clear" };
    let writes = op == OP_SAVE || op == OP_CLEAR;
    if writes {
        // As every other storage action: the permit is cleared before ARMED is loaded (`fw_core::handshake`); the
        // supervisor tick sets it again.
        crate::settings::HANDSHAKE.set_permit(false);
    }
    let flying = crate::esc::flight_spin() || crate::settings::HANDSHAKE.armed() || crate::actions::motor_spin();
    if flying {
        if writes {
            crate::text_fmt(MavSeverity::MAV_SEVERITY_WARNING, format_args!("LRN {} refused: armed", what));
        }
        defmt::info!("[INFO] learn op {=f32}: DENIED, armed", op);
        return answer(MavResult::MAV_RESULT_DENIED, CODE_ARMED);
    }
    if op == OP_READ {
        let index = req.params[1];
        let valid = (0.0..=255.0).contains(&index) && (index as u32) as f32 == index;
        return match valid.then(|| read(index as usize)) {
            Some(Some(v)) => answer(MavResult::MAV_RESULT_ACCEPTED, v),
            Some(None) if (index as usize) < 4 * KNOTS + 1 => answer(MavResult::MAV_RESULT_DENIED, CODE_NO_MAP),
            _ => answer(MavResult::MAV_RESULT_DENIED, CODE_BAD),
        };
    }
    if !writes {
        return answer(MavResult::MAV_RESULT_DENIED, CODE_BAD);
    }
    if crate::actions::busy(now_ms) {
        crate::text_fmt(MavSeverity::MAV_SEVERITY_WARNING, format_args!("LRN {} refused: busy", what));
        return answer(MavResult::MAV_RESULT_TEMPORARILY_REJECTED, CODE_BUSY);
    }
    let prior = Prior::card();
    let Some(old) = store::with(|p| fw_settings::learn::saved(p)) else {
        return answer(MavResult::MAV_RESULT_FAILED, CODE_FLASH);
    };
    let (new, replaced) = if op == OP_SAVE {
        let Some(l) = live() else {
            crate::text(MavSeverity::MAV_SEVERITY_WARNING, "LRN save refused: no live map");
            return answer(MavResult::MAV_RESULT_DENIED, CODE_NO_MAP);
        };
        learn_store::merge(&old, &l, &prior, learn_store::card_kf())
    } else {
        (Saved::NONE, 0)
    };
    let put = store::with(|p| fw_settings::learn::put(p, &new)).unwrap_or(Err("store not ready"));
    let saved = put.and_then(|()| crate::settings::save().map(|_| ()));
    match saved {
        Ok(()) => {
            defmt::info!("[INFO] learn {=str}: {=usize} knots replaced, saved", what, replaced);
            if op == OP_SAVE {
                crate::text_fmt(
                    MavSeverity::MAV_SEVERITY_INFO,
                    format_args!("LRN saved: {} knots, KF {}e-9", replaced, (new.kf * 1e9 + 0.5) as u32),
                );
            } else {
                crate::text(MavSeverity::MAV_SEVERITY_INFO, "LRN cleared: card prior from next boot");
            }
            answer(MavResult::MAV_RESULT_ACCEPTED, i32::try_from(replaced).unwrap_or(i32::MAX))
        }
        Err(why) => {
            // The RAM store goes back to the map it held, so a later `param save` does not write this one.
            let _ = store::with(|p| fw_settings::learn::put(p, &old));
            defmt::warn!("[INFO] learn {=str} failed: {=str}; parameters put back", what, why);
            crate::text_fmt(MavSeverity::MAV_SEVERITY_WARNING, format_args!("LRN {} failed: {}", what, why));
            answer(MavResult::MAV_RESULT_FAILED, CODE_FLASH)
        }
    }
}
