//! The station's motor-learner commands (design perf-learn-20261127 M5, `docs/motor-learn.md`): `MAV_CMD_USER_1`
//! (31010) on core 0.
//! param1 = 1 read: param2 the index ([`read`]); the value in `COMMAND_ACK.result_param2`, answered at once (no action book entry).
//! param1 = 2 save: the live map's covered knots into the `LRN_*` parameters, then the one flash save (read back).
//! param1 = 3 clear: the `LRN_*` parameters to their defaults (nothing saved), then the flash save.
//! Every one is refused at once while armed, while flight throttles are sent or while a motor-test spin runs; save and clear also
//! while an action runs. An accepted save or clear is an action of the book (`actions`, IN_PROGRESS, then one final ACK);
//! the flash saver task runs it ([`execute`]), which checks again (armed, the live map) before it writes.
//! The saved map is the learner's starting point at the next boot only: nothing flies on it.
//! The live map comes from core 1 ([`crate::flight::LEARN_MAP`], written at disarmed steps).

use fw_core::admission::Action;
use fw_flight::learn_store::{self, Refusal};
use fw_flight::motor_learn::LiveMap;
use mavlink_device::dialect::MavSeverity;
use mavlink_device::marv::MavResult;
use mavlink_device::{CommandOutcome, CommandRequest};

use crate::store;

/// `result_param2` of a failed save: the flash save failed (the parameters are put back). Refusals are 1-4
/// (`learn_store::Refusal`).
pub const CODE_FLASH: i32 = 5;

const OP_READ: f32 = 1.0;
const OP_SAVE: f32 = 2.0;
const OP_CLEAR: f32 = 3.0;

/// The latest live map core 1 handed over; `None` before the first (or when 8 copies all overlapped a write).
fn live() -> Option<LiveMap> {
    crate::flight::LEARN_MAP.try_read(8).flatten()
}

fn answer(result: MavResult, code: i32) -> CommandOutcome {
    CommandOutcome { result, progress: 0, result_param2: code }
}

fn refused(r: Refusal) -> CommandOutcome {
    let (result, code) = match r {
        Refusal::Armed => (MavResult::MAV_RESULT_DENIED, 1),
        Refusal::NoMap => (MavResult::MAV_RESULT_DENIED, 2),
        Refusal::Bad => (MavResult::MAV_RESULT_DENIED, 3),
        Refusal::Busy => (MavResult::MAV_RESULT_TEMPORARILY_REJECTED, 4),
    };
    answer(result, code)
}

/// `MAV_CMD_USER_1`: see the module text. The decisions are `learn_store::plan_write` and `learn_store::read`.
pub fn command(req: &CommandRequest, link: u8, now_ms: u64) -> CommandOutcome {
    let op = req.params[0];
    let writes = op == OP_SAVE || op == OP_CLEAR;
    if writes {
        // As every other storage action: the permit is cleared before ARMED is loaded (`fw_core::handshake`); the
        // supervisor tick sets it again.
        crate::settings::HANDSHAKE.set_permit(false);
    }
    let armed = crate::esc::flight_spin() || crate::settings::HANDSHAKE.armed() || crate::actions::motor_spin();
    let Some(stored) = store::with(|p| fw_settings::learn::saved(p)) else {
        return answer(MavResult::MAV_RESULT_FAILED, CODE_FLASH);
    };
    if op == OP_READ {
        let index = req.params[1];
        if !((0.0..=255.0).contains(&index) && (index as u32) as f32 == index) {
            return refused(Refusal::Bad);
        }
        return match learn_store::read(index as usize, armed, &stored, live().as_ref()) {
            Ok(v) => answer(MavResult::MAV_RESULT_ACCEPTED, v),
            Err(r) => refused(r),
        };
    }
    if !writes {
        return refused(Refusal::Bad);
    }
    let what = if op == OP_SAVE { "save" } else { "clear" };
    let action = if op == OP_SAVE { Action::LearnSave } else { Action::LearnClear };
    let live = live();
    let admitted = crate::actions::admit_learn(action, req, link, now_ms, |busy| {
        learn_store::plan_write(op == OP_SAVE, armed, busy, &stored, live.as_ref()).map(|_| ())
    });
    admitted.unwrap_or_else(|r| {
        defmt::info!("[INFO] learn {=str} refused: {=str}", what, why(r));
        crate::text_fmt(MavSeverity::MAV_SEVERITY_WARNING, format_args!("LRN {} refused: {}", what, why(r)));
        refused(r)
    })
}

fn why(r: Refusal) -> &'static str {
    match r {
        Refusal::Armed => "armed",
        Refusal::Busy => "busy",
        Refusal::NoMap => "no live map",
        Refusal::Bad => "bad request",
    }
}

/// The flash saver's part of an admitted save (`save`) or clear: `learn_store::plan_write` again with what holds now
/// (DENIED 1 armed, 2 no live map), then the parameters and the flash save; ACCEPTED with the knots replaced, or FAILED 5.
pub fn execute(save: bool) -> CommandOutcome {
    let what = if save { "save" } else { "clear" };
    let armed = crate::esc::flight_spin() || crate::settings::HANDSHAKE.armed() || crate::actions::motor_spin();
    let Some(stored) = store::with(|p| fw_settings::learn::saved(p)) else {
        return answer(MavResult::MAV_RESULT_FAILED, CODE_FLASH);
    };
    let (new, replaced) = match learn_store::plan_write(save, armed, false, &stored, live().as_ref()) {
        Ok(plan) => plan,
        Err(r) => {
            defmt::info!("[INFO] learn {=str} refused when it ran: {=str}", what, why(r));
            crate::text_fmt(MavSeverity::MAV_SEVERITY_WARNING, format_args!("LRN {} refused: {}", what, why(r)));
            return refused(r);
        }
    };
    let put = store::with(|p| fw_settings::learn::put(p, &new)).unwrap_or(Err("store not ready"));
    match put.and_then(|()| crate::settings::save().map(|_| ())) {
        Ok(()) => {
            defmt::info!("[INFO] learn {=str}: {=usize} knots replaced, saved", what, replaced);
            if save {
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
            let _ = store::with(|p| fw_settings::learn::put(p, &stored));
            defmt::warn!("[INFO] learn {=str} failed: {=str}; parameters put back", what, why);
            crate::text_fmt(MavSeverity::MAV_SEVERITY_WARNING, format_args!("LRN {} failed: {}", what, why));
            answer(MavResult::MAV_RESULT_FAILED, CODE_FLASH)
        }
    }
}
