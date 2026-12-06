use fw_core::admission::Action;
use fw_flight::learn_store::{self, Refusal};
use fw_flight::motor_learn::LiveMap;
use mavlink_device::dialect::MavSeverity;
use mavlink_device::marv::MavResult;
use mavlink_device::{CommandOutcome, CommandRequest};

use crate::store;

pub const CODE_FLASH: i32 = 5;

const OP_READ: f32 = 1.0;
const OP_SAVE: f32 = 2.0;
const OP_CLEAR: f32 = 3.0;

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

pub fn command(req: &CommandRequest, link: u8, now_ms: u64) -> CommandOutcome {
    let op = req.params[0];
    let writes = op == OP_SAVE || op == OP_CLEAR;
    if writes {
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
                    format_args!("LRN saved: {} knots, KF {}e-9", replaced, (new.kf_n_per_rads2 * 1e9 + 0.5) as u32),
                );
            } else {
                crate::text(MavSeverity::MAV_SEVERITY_INFO, "LRN cleared: card prior from next boot");
            }
            answer(MavResult::MAV_RESULT_ACCEPTED, i32::try_from(replaced).unwrap_or(i32::MAX))
        }
        Err(why) => {
            let _ = store::with(|p| fw_settings::learn::put(p, &stored));
            defmt::warn!("[INFO] learn {=str} failed: {=str}; parameters put back", what, why);
            crate::text_fmt(MavSeverity::MAV_SEVERITY_WARNING, format_args!("LRN {} failed: {}", what, why));
            answer(MavResult::MAV_RESULT_FAILED, CODE_FLASH)
        }
    }
}
