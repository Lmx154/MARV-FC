use core::cell::{Cell, RefCell};
use core::sync::atomic::{AtomicBool, AtomicI32, AtomicU8, AtomicU32, Ordering};

use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use fw_core::flight_cmd::{Decoded, Exchange, Mailbox, Pending, decode, request_byte, station_heartbeat_us};
use fw_core::xcore::{TripleBuffer, TripleReader, TripleWriter};
use fw_flight::gnc::{Allocator, Controller, Estimator};
use fw_flight::gnc::GeoPoint;
use fw_flight::hands_off::{Command, CommandResult, Home, State};
use fw_flight::step::Flight;
use mavlink_device::marv::{MavCmd, MavResult};
use mavlink_device::{CommandOutcome, CommandRequest, LateAck, Peer};

pub static FLIGHT_CMD: Mailbox = Mailbox::new();

pub const BOUND_US: u64 = 50_000;

pub static MODE: AtomicU8 = AtomicU8::new(0);

static HOME_NED: [AtomicU32; 3] = [AtomicU32::new(0), AtomicU32::new(0), AtomicU32::new(0)];
static HOME_ORIGIN: [AtomicI32; 3] = [AtomicI32::new(0), AtomicI32::new(0), AtomicI32::new(0)];
static HOME_SET: AtomicBool = AtomicBool::new(false);

pub fn home() -> Option<(Home, GeoPoint)> {
    if !HOME_SET.load(Ordering::Acquire) {
        return None;
    }
    let f = |k: usize| f32::from_bits(HOME_NED[k].load(Ordering::Relaxed));
    let o = |k: usize| HOME_ORIGIN[k].load(Ordering::Relaxed);
    Some((Home { ne_m: [f(0), f(1)], d_m: f(2) }, GeoPoint { lat_e7: o(0), lon_e7: o(1), alt_mm: o(2) }))
}

pub static FLIGHT_STATION_HB: TripleBuffer<u64> = TripleBuffer::new(0);

pub static GCS_SENDER: AtomicU32 = AtomicU32::new(0);

pub fn gcs_sender() -> Option<(u8, u8)> {
    let v = GCS_SENDER.load(Ordering::Relaxed);
    (v != 0).then_some(((v >> 8) as u8, v as u8))
}

#[derive(Clone, Copy)]
struct Outstanding {
    pending: Pending,
    link: u8,
    command: MavCmd,
    target: Peer,
}

static OUTSTANDING: Mutex<CriticalSectionRawMutex, Cell<Option<Outstanding>>> = Mutex::new(Cell::new(None));

struct Writers {
    hb: Option<(TripleWriter<'static, u64>, Option<u64>)>,
}

static WRITERS: Mutex<CriticalSectionRawMutex, RefCell<Writers>> = Mutex::new(RefCell::new(Writers { hb: None }));

pub fn command(req: &CommandRequest, link: u8) -> Option<Option<CommandOutcome>> {
    let c = match decode(req.command, &req.params) {
        Decoded::Other => return None,
        Decoded::BadParams => {
            defmt::info!("[INFO] flight command {=u32} on link {=u8}: DENIED, parameters not in the table", req.command as u32, link);
            return Some(Some(outcome(0)));
        }
        Decoded::Command(c) => c,
    };
    let radio = link == crate::LINK_RADIO as u8;
    let posted = OUTSTANDING.lock(|o| {
        let pending = Pending::post(&FLIGHT_CMD, request_byte(c, radio), crate::now_us())?;
        o.set(Some(Outstanding {
            pending,
            link,
            command: req.command,
            target: req.sender,
        }));
        Some(())
    });
    if posted.is_none() {
        defmt::warn!("[INFO] flight command {=u32} on link {=u8}: DENIED, another one outstanding", req.command as u32, link);
        return Some(Some(outcome(0)));
    }
    defmt::info!("[INFO] flight command {=u32} on link {=u8}: posted to the flight step", req.command as u32, link);
    Some(None)
}

pub fn next_ack(link: u8) -> Option<LateAck> {
    let (o, result) = OUTSTANDING.lock(|cell| {
        let mut o = cell.take()?;
        if o.link != link {
            cell.set(Some(o));
            return None;
        }
        match o.pending.check(&FLIGHT_CMD, crate::now_us(), BOUND_US) {
            Some(r) => Some((o, r)),
            None => {
                cell.set(Some(o));
                None
            }
        }
    })?;
    let byte = match result {
        Exchange::Answered(b) => b,
        Exchange::Timeout => {
            defmt::warn!(
                "[INFO] flight command {=u32} on link {=u8}: DENIED, not taken by the flight step (withdrawn)",
                o.command as u32,
                link
            );
            0
        }
    };
    defmt::info!("[INFO] flight command {=u32} on link {=u8}: answer {=u8}", o.command as u32, link, byte);
    Some(LateAck {
        command: o.command,
        target: o.target,
        outcome: outcome(byte),
    })
}

pub fn link_lost(link: u8) {
    OUTSTANDING.lock(|cell| match cell.take() {
        Some(o) if o.link == link => o.pending.abandon(&FLIGHT_CMD),
        other => cell.set(other),
    });
}

fn outcome(byte: u8) -> CommandOutcome {
    let (accepted, code) = fw_flight::station::ack_of(byte);
    CommandOutcome {
        result: if accepted {
            MavResult::MAV_RESULT_ACCEPTED
        } else {
            MavResult::MAV_RESULT_DENIED
        },
        progress: 0,
        result_param2: code,
    }
}

pub fn custom_mode() -> u32 {
    u32::from(MODE.load(Ordering::Relaxed))
}

pub fn station_heartbeat(t_us: Option<u64>, sender: Option<(u8, u8)>) {
    if let Some((sys, comp)) = sender {
        GCS_SENDER.store(0x1_0000 | u32::from(sys) << 8 | u32::from(comp), Ordering::Relaxed);
    }
    WRITERS.lock(|w| {
        let mut w = w.borrow_mut();
        if w.hb.is_none() {
            w.hb = FLIGHT_STATION_HB.take_writer().map(|wr| (wr, None));
        }
        if let Some((wr, last)) = &mut w.hb
            && let Some(t) = station_heartbeat_us(*last, t_us, sender)
            && *last != Some(t)
        {
            wr.write(t);
            *last = Some(t);
        }
    });
}

pub struct Core1 {
    hb: TripleReader<'static, u64>,
}

impl Core1 {
    pub fn new() -> Option<Self> {
        Some(Self {
            hb: FLIGHT_STATION_HB.take_reader()?,
        })
    }
}

pub fn before_step<E: Estimator, C: Controller, A: Allocator>(
    io: &mut Core1,
    flight: &mut Flight<E, C, A>,
) -> Option<(u32, Command)> {
    let (hb, hb_fresh) = io.hb.read();
    if hb_fresh {
        flight.set_last_radio_heartbeat_us(Some(hb));
    }
    let (seq, c) = fw_flight::station::take(&FLIGHT_CMD)?;
    flight.set_command(c);
    Some((seq, c.command))
}

pub fn after_step<E: Estimator, C: Controller, A: Allocator>(
    flight: &mut Flight<E, C, A>,
    request: Option<(u32, Command)>,
) -> Option<(Command, Option<CommandResult>)> {
    let answered = request.map(|(seq, command)| {
        let result = flight.take_command_result();
        fw_flight::station::answer(&FLIGHT_CMD, seq, result);
        (command, result)
    });
    MODE.store(flight.hands_off_state().code(), Ordering::Relaxed);
    match flight.home_origin().filter(|_| flight.hands_off_state() != State::Stop) {
        Some((h, o)) => {
            for (a, v) in HOME_NED.iter().zip([h.ne_m[0], h.ne_m[1], h.d_m]) {
                a.store(v.to_bits(), Ordering::Relaxed);
            }
            for (a, v) in HOME_ORIGIN.iter().zip([o.lat_e7, o.lon_e7, o.alt_mm]) {
                a.store(v, Ordering::Relaxed);
            }
            HOME_SET.store(true, Ordering::Release);
        }
        None => HOME_SET.store(false, Ordering::Relaxed),
    }
    answered
}
