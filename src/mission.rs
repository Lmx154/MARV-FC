use core::cell::RefCell;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use fw_core::mission::{
    MAX_ITEMS, Frame, Item, Link, MISSION_ACK_ID, MISSION_CLEAR_ALL_ID, MISSION_COUNT_ID,
    MISSION_ITEM_INT_ID, MISSION_REQUEST_INT_ID, MISSION_REQUEST_LIST_ID, MissionService, Tx,
    TxMsg, decode, result,
};
use mavlink_device::dialect::{
    MISSION_ACK_DATA, MISSION_COUNT_DATA, MISSION_ITEM_INT_DATA, MISSION_REQUEST_INT_DATA,
    MavCmd, MavFrame, MavMissionResult, MavMissionType,
};
use mavlink_device::{Incoming, Outgoing};

pub const ACCEPT: [(u32, u8); 6] = [
    (MISSION_REQUEST_LIST_ID, 132),
    (MISSION_COUNT_ID, 221),
    (MISSION_CLEAR_ALL_ID, 232),
    (MISSION_ACK_ID, 153),
    (MISSION_REQUEST_INT_ID, 196),
    (MISSION_ITEM_INT_ID, 38),
];

pub const SLOT_ID: u32 = MISSION_ITEM_INT_ID;
pub const USB_INTERVAL_US: i32 = crate::logdl::INTERVAL_US;
pub const RADIO_INTERVAL_US: i32 = 40_000;

struct State {
    svc: MissionService,
    slots: [Option<Tx>; 2],
}

static STATE: Mutex<CriticalSectionRawMutex, RefCell<State>> = Mutex::new(RefCell::new(State {
    svc: MissionService::new(),
    slots: [None, None],
}));

static ACTIVE: AtomicBool = AtomicBool::new(false);
static CHANGES: AtomicU32 = AtomicU32::new(0);
static PUSHED: AtomicU32 = AtomicU32::new(0);

fn index(link: Link) -> usize {
    match link {
        Link::Usb => 0,
        Link::Radio => 1,
    }
}

fn offer(slots: &mut [Option<Tx>; 2], tx: Tx) {
    if let Some(slot) = slots.get_mut(index(tx.link)) {
        match slot {
            Some(waiting)
                if waiting.dst_system != tx.dst_system
                    || waiting.dst_component != tx.dst_component => {}
            _ => *slot = Some(tx),
        }
    }
}

fn publish(st: &State) {
    ACTIVE.store(
        st.svc.busy() || st.slots.iter().any(Option::is_some),
        Ordering::Relaxed,
    );
    CHANGES.store(st.svc.change_counter(), Ordering::Relaxed);
}

pub fn message(link: Link, m: Incoming<'_>) -> bool {
    let Some((target_system, target_component, msg)) = decode(m.message_id, m.payload) else {
        return false;
    };
    let frame = Frame {
        link,
        src_system: m.system_id,
        src_component: m.component_id,
        target_system,
        target_component,
        msg,
    };
    let armed = false;
    let (alt_min, alt_max) = crate::store::with(|p| {
        let get = |name| match p.get_named(name) {
            Some(mavlink_device::ParamValue::F32(v)) => v,
            _ => f32::NAN,
        };
        (get(fw_settings::flight::GDN_ALT_MIN), get(fw_settings::flight::GDN_ALT_MAX))
    })
    .unwrap_or((f32::NAN, f32::NAN));
    STATE.lock(|c| {
        let mut st = c.borrow_mut();
        st.svc.set_limits(alt_min, alt_max);
        if let Some(tx) = st.svc.handle(m.now_us, armed, &frame) {
            offer(&mut st.slots, tx);
        }
        publish(&st);
    });
    true
}

pub fn sample(link: Link, now_us: u64, out: &mut Outgoing<'_>) -> bool {
    if !ACTIVE.load(Ordering::Relaxed) {
        return false;
    }
    let tx = STATE.lock(|c| {
        let mut st = c.borrow_mut();
        if let Some(tx) = st.svc.poll(now_us) {
            offer(&mut st.slots, tx);
        }
        let waiting = st.slots.get_mut(index(link)).and_then(Option::take);
        publish(&st);
        waiting
    });
    tx.is_some_and(|tx| push(&tx, out))
}

pub fn link_down(link: Link) {
    STATE.lock(|c| {
        let mut st = c.borrow_mut();
        st.svc.link_down(link);
        if let Some(slot) = st.slots.get_mut(index(link)) {
            *slot = None;
        }
        publish(&st);
    });
}

pub fn committed() -> ([Item; MAX_ITEMS], usize, u32, u32) {
    STATE.lock(|c| {
        let st = c.borrow();
        let mut items = [Item::default(); MAX_ITEMS];
        for (dst, src) in items.iter_mut().zip(st.svc.items()) {
            *dst = *src;
        }
        (items, st.svc.items().len(), st.svc.change_counter(), st.svc.plan_id())
    })
}

pub fn note_pushed(changes: u32) {
    PUSHED.store(changes, Ordering::Relaxed);
}

pub fn changed() -> bool {
    CHANGES.load(Ordering::Relaxed) != PUSHED.load(Ordering::Relaxed)
}

fn result_code(r: u8) -> MavMissionResult {
    match r {
        result::ACCEPTED => MavMissionResult::MAV_MISSION_ACCEPTED,
        result::UNSUPPORTED_FRAME => MavMissionResult::MAV_MISSION_UNSUPPORTED_FRAME,
        result::UNSUPPORTED => MavMissionResult::MAV_MISSION_UNSUPPORTED,
        result::NO_SPACE => MavMissionResult::MAV_MISSION_NO_SPACE,
        result::INVALID => MavMissionResult::MAV_MISSION_INVALID,
        result::INVALID_PARAM5_X => MavMissionResult::MAV_MISSION_INVALID_PARAM5_X,
        result::INVALID_PARAM6_Y => MavMissionResult::MAV_MISSION_INVALID_PARAM6_Y,
        result::INVALID_PARAM7 => MavMissionResult::MAV_MISSION_INVALID_PARAM7,
        result::INVALID_SEQUENCE => MavMissionResult::MAV_MISSION_INVALID_SEQUENCE,
        result::DENIED => MavMissionResult::MAV_MISSION_DENIED,
        result::OPERATION_CANCELLED => MavMissionResult::MAV_MISSION_OPERATION_CANCELLED,
        _ => MavMissionResult::MAV_MISSION_ERROR,
    }
}

fn plan_type(t: u8) -> MavMissionType {
    match t {
        1 => MavMissionType::MAV_MISSION_TYPE_FENCE,
        2 => MavMissionType::MAV_MISSION_TYPE_RALLY,
        255 => MavMissionType::MAV_MISSION_TYPE_ALL,
        _ => MavMissionType::MAV_MISSION_TYPE_MISSION,
    }
}

fn push(tx: &Tx, out: &mut Outgoing<'_>) -> bool {
    let (target_system, target_component) = (tx.dst_system, tx.dst_component);
    match tx.msg {
        TxMsg::RequestInt { seq } => out
            .push(&MISSION_REQUEST_INT_DATA {
                seq,
                target_system,
                target_component,
                mission_type: MavMissionType::MAV_MISSION_TYPE_MISSION,
            })
            .is_ok(),
        TxMsg::Count { count, opaque_id } => out
            .push(&MISSION_COUNT_DATA {
                count,
                target_system,
                target_component,
                mission_type: MavMissionType::MAV_MISSION_TYPE_MISSION,
                opaque_id,
            })
            .is_ok(),
        TxMsg::Ack { result, mission_type, opaque_id } => out
            .push(&MISSION_ACK_DATA {
                target_system,
                target_component,
                mavtype: result_code(result),
                mission_type: plan_type(mission_type),
                opaque_id,
            })
            .is_ok(),
        TxMsg::ReturnItem { seq, z_bits } => out
            .push(&MISSION_ITEM_INT_DATA {
                param1: 0.0,
                param2: 0.0,
                param3: 0.0,
                param4: 0.0,
                x: 0,
                y: 0,
                z: f32::from_bits(z_bits),
                seq,
                command: MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH,
                target_system,
                target_component,
                frame: MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT,
                current: 0,
                autocontinue: 1,
                mission_type: MavMissionType::MAV_MISSION_TYPE_MISSION,
            })
            .is_ok(),
        TxMsg::Item { seq, x, y, z_bits } => out
            .push(&MISSION_ITEM_INT_DATA {
                param1: 0.0,
                param2: 0.0,
                param3: 0.0,
                param4: 0.0,
                x,
                y,
                z: f32::from_bits(z_bits),
                seq,
                command: MavCmd::MAV_CMD_NAV_WAYPOINT,
                target_system,
                target_component,
                frame: MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT,
                current: 0,
                autocontinue: 1,
                mission_type: MavMissionType::MAV_MISSION_TYPE_MISSION,
            })
            .is_ok(),
    }
}
