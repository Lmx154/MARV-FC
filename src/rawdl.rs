use core::cell::Cell;
use core::sync::atomic::{AtomicU8, Ordering};

use embassy_futures::select::{Either, Either3, select, select3};
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Timer};
use embedded_io_async::{Read, Write};
use fw_core::extring::LogConsumer;
use fw_core::health::State;
use fw_core::rawdl::{
    CRC_LEN, Deframer, HEADER_LEN, OP_EXIT, Op, Refused, Request, STATUS_BUSY, STATUS_OK,
    empty_reply, header_length, refusal,
};
use mavlink_device::dialect::MavSeverity;
use mavlink_device::marv::{MavCmd, MavResult};
use mavlink_device::{CommandOutcome, CommandRequest};

use crate::logdl::{self, HANDOVER_BYTES};

pub const COMMAND: MavCmd = MavCmd::MAV_CMD_USER_2;
pub const SLOT: usize = 8192;
pub const PAYLOAD_MAX: usize = (SLOT - HEADER_LEN - CRC_LEN) / 512 * 512;
const _: () = assert!(HANDOVER_BYTES.is_multiple_of(SLOT) && HANDOVER_BYTES / SLOT >= 2);

const IDLE: Duration = Duration::from_secs(5);
pub const SETTLE: Duration = Duration::from_secs(5);
pub const TICK: Duration = Duration::from_millis(10);
const QUEUE: usize = 8;
const COPY: usize = 8 * 63;
const COMMAND_ACK_ID: [u8; 3] = [77, 0, 0];

const OFF: u8 = 0;
const ASKED: u8 = 1;
const ON: u8 = 2;
const LEAVING: u8 = 3;

static STATE: AtomicU8 = AtomicU8::new(OFF);
static MAILBOX: Mutex<CriticalSectionRawMutex, Cell<Option<Request>>> = Mutex::new(Cell::new(None));
pub static WAKE_USB: Signal<CriticalSectionRawMutex, ()> = Signal::new();

pub fn armed() -> bool {
    crate::esc::flight_spin() || crate::settings::HANDSHAKE.armed()
}

pub fn command(req: &CommandRequest) -> CommandOutcome {
    let result = if req.params.first() != Some(&1.0) || armed() || crate::actions::motor_spin() {
        MavResult::MAV_RESULT_DENIED
    } else if crate::device::SD.status().state != State::Ok
        || crate::logger::OPEN.load(Ordering::Acquire) == 0
        || !crate::psram::ready()
        || STATE
            .compare_exchange(OFF, ASKED, Ordering::AcqRel, Ordering::Acquire)
            .is_err()
    {
        MavResult::MAV_RESULT_TEMPORARILY_REJECTED
    } else {
        MAILBOX.lock(|m| m.set(None));
        logdl::WAKE.signal(());
        MavResult::MAV_RESULT_ACCEPTED
    };
    defmt::info!(
        "[INFO] command {=u32} (download mode) from {=u8}/{=u8}: {=str}",
        req.command as u32,
        req.sender.system_id,
        req.sender.component_id,
        match result {
            MavResult::MAV_RESULT_ACCEPTED => "ACCEPTED",
            MavResult::MAV_RESULT_DENIED => "DENIED",
            _ => "TEMPORARILY_REJECTED",
        }
    );
    CommandOutcome::new(result)
}

pub fn is_ack(frame: &[u8]) -> bool {
    frame.first() == Some(&0xFD)
        && frame.get(7..10) == Some(&COMMAND_ACK_ID[..])
        && frame.get(10..12) == Some(&(COMMAND as u16).to_le_bytes()[..])
}

pub fn asked() -> bool {
    STATE.load(Ordering::Acquire) == ASKED
}

pub fn begin() -> bool {
    let begun = STATE
        .compare_exchange(ASKED, ON, Ordering::AcqRel, Ordering::Acquire)
        .is_ok();
    WAKE_USB.signal(());
    begun
}

pub fn on() -> bool {
    STATE.load(Ordering::Acquire) == ON
}

pub fn take_request() -> Option<Request> {
    let r = MAILBOX.lock(Cell::take);
    if r.is_some() {
        WAKE_USB.signal(());
    }
    r
}

pub fn leave() {
    let _ = STATE.compare_exchange(ON, LEAVING, Ordering::AcqRel, Ordering::Acquire);
    WAKE_USB.signal(());
}

pub fn abort() {
    if STATE
        .compare_exchange(ASKED, OFF, Ordering::AcqRel, Ordering::Acquire)
        .is_err()
    {
        leave();
        logdl::WAKE.signal(());
    }
}

pub fn finish() {
    let _ = STATE.compare_exchange(ON, OFF, Ordering::AcqRel, Ordering::Acquire);
    let _ = STATE.compare_exchange(LEAVING, OFF, Ordering::AcqRel, Ordering::Acquire);
    let _ = STATE.compare_exchange(ASKED, OFF, Ordering::AcqRel, Ordering::Acquire);
    WAKE_USB.signal(());
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Why {
    Host,
    Idle,
    Armed,
    LinkDown,
    Device,
    NotEntered,
}

fn why_name(why: Why) -> &'static str {
    match why {
        Why::Host => "host",
        Why::Idle => "idle",
        Why::Armed => "armed",
        Why::LinkDown => "link down",
        Why::Device => "SD",
        Why::NotEntered => "SD not ready",
    }
}

struct Session {
    deframer: Deframer,
    rx: [u8; 64],
    rx_pos: usize,
    rx_len: usize,
    queue: [Option<Request>; QUEUE],
    sent: u32,
    idle_at: Instant,
}

impl Session {
    fn next_event(&mut self) -> Option<Result<Request, Refused>> {
        while self.rx_pos < self.rx_len {
            let byte = self.rx.get(self.rx_pos).copied().unwrap_or(0);
            self.rx_pos += 1;
            if let Some(event) = self.deframer.push(byte) {
                return Some(event);
            }
        }
        None
    }

    fn enqueue(&mut self, r: Request) -> bool {
        match self.queue.iter_mut().find(|q| q.is_none()) {
            Some(q) => {
                *q = Some(r);
                true
            }
            None => false,
        }
    }

    fn post(&mut self) {
        if MAILBOX.lock(|m| {
            let empty = m.get().is_none();
            if empty && let Some(next) = self.queue.first().copied().flatten() {
                m.set(Some(next));
                return true;
            }
            false
        }) {
            self.queue.rotate_left(1);
            if let Some(last) = self.queue.last_mut() {
                *last = None;
            }
            logdl::WAKE.signal(());
        }
    }
}

fn drain(consumer: &mut LogConsumer<'static, HANDOVER_BYTES>) {
    let n = consumer.readable();
    consumer.consume(n);
}

async fn send<W: Write>(tx: &mut W, bytes: &[u8], until: Instant) -> Result<(), Why> {
    match select(tx.write_all(bytes), Timer::at(until)).await {
        Either::First(Ok(())) => Ok(()),
        Either::First(Err(_)) => Err(Why::LinkDown),
        Either::Second(()) => Err(Why::Idle),
    }
}

async fn send_slot<W: Write>(
    tx: &mut W,
    consumer: &mut LogConsumer<'static, HANDOVER_BYTES>,
    until: Instant,
) -> Result<u32, Why> {
    let (slot, _) = consumer.peek_up_to(SLOT);
    if slot.len() < HEADER_LEN {
        return Err(Why::Device);
    }
    let payload = header_length(slot);
    let len = (HEADER_LEN + payload + CRC_LEN).min(slot.len());
    let mut at = 0;
    while at < len {
        let n = (len - at).min(COPY);
        let mut piece = [0u8; COPY];
        if let (Some(dst), Some(src)) = (piece.get_mut(..n), slot.get(at..at + n)) {
            dst.copy_from_slice(src);
        }
        send(tx, piece.get(..n).unwrap_or(&[]), until).await?;
        at += n;
    }
    consumer.consume(SLOT);
    logdl::WAKE.signal(());
    Ok(u32::try_from(payload).unwrap_or(u32::MAX))
}

pub async fn serve<R: Read, W: Write>(
    rx: &mut R,
    tx: &mut W,
    consumer: Option<&mut LogConsumer<'static, HANDOVER_BYTES>>,
) {
    let began = Instant::now();
    let unlogged_at = crate::logger::UNLOGGED.load(Ordering::Relaxed);
    defmt::info!("[INFO] download mode: USB link raw, waiting for the SD task");
    let Some(consumer) = consumer else {
        finish();
        return;
    };
    let mut s = Session {
        deframer: Deframer::new(),
        rx: [0; 64],
        rx_pos: 0,
        rx_len: 0,
        queue: [None; QUEUE],
        sent: 0,
        idle_at: began + IDLE,
    };
    let why = match enter(consumer, began).await {
        Ok(()) => run(rx, tx, consumer, &mut s).await,
        Err(why) => why,
    };
    if STATE
        .compare_exchange(ASKED, OFF, Ordering::AcqRel, Ordering::Acquire)
        .is_err()
    {
        leave();
        logdl::WAKE.signal(());
    }
    let settle = Instant::now() + SETTLE;
    while STATE.load(Ordering::Acquire) != OFF && Instant::now() < settle {
        drain(consumer);
        let _ = select(WAKE_USB.wait(), Timer::after(TICK)).await;
    }
    drain(consumer);
    MAILBOX.lock(|m| m.set(None));
    let ms = began.elapsed().as_millis();
    let unlogged = crate::logger::UNLOGGED
        .load(Ordering::Relaxed)
        .wrapping_sub(unlogged_at);
    defmt::info!(
        "[INFO] download mode off ({=str}): {=u32} B sent in {=u64} ms ({=u64} B/s), {=u32} B of flight log dropped, SD task {=str}",
        why_name(why),
        s.sent,
        ms,
        u64::from(s.sent) * 1000 / ms.max(1),
        unlogged,
        if STATE.load(Ordering::Acquire) == OFF {
            "out"
        } else {
            "still leaving"
        }
    );
    crate::text_fmt(
        MavSeverity::MAV_SEVERITY_INFO,
        format_args!(
            "DL off {}: {} B, {} ms, {} B lost",
            why_name(why),
            s.sent,
            ms,
            unlogged
        ),
    );
}

async fn enter(
    consumer: &mut LogConsumer<'static, HANDOVER_BYTES>,
    began: Instant,
) -> Result<(), Why> {
    loop {
        drain(consumer);
        match STATE.load(Ordering::Acquire) {
            ON => {
                drain(consumer);
                defmt::info!(
                    "[INFO] download mode on after {=u64} ms",
                    began.elapsed().as_millis()
                );
                return Ok(());
            }
            ASKED => {}
            _ => return Err(Why::NotEntered),
        }
        if armed() {
            return Err(Why::Armed);
        }
        if began.elapsed() >= SETTLE {
            return Err(Why::NotEntered);
        }
        let _ = select(WAKE_USB.wait(), Timer::after(TICK)).await;
    }
}

async fn run<R: Read, W: Write>(
    rx: &mut R,
    tx: &mut W,
    consumer: &mut LogConsumer<'static, HANDOVER_BYTES>,
    s: &mut Session,
) -> Why {
    s.idle_at = Instant::now() + IDLE;
    loop {
        if armed() {
            return Why::Armed;
        }
        if !on() {
            return Why::Device;
        }
        if Instant::now() >= s.idle_at {
            return Why::Idle;
        }
        if s.rx_pos >= s.rx_len {
            match select(rx.read(&mut s.rx), core::future::ready(())).await {
                Either::First(Ok(n)) if n > 0 => (s.rx_pos, s.rx_len) = (0, n),
                Either::First(_) => return Why::LinkDown,
                Either::Second(()) => {}
            }
        }
        if let Some(event) = s.next_event() {
            s.idle_at = Instant::now() + IDLE;
            let refused = match event {
                Ok(Request { op: Op::Exit, .. }) => {
                    let _ = send(tx, &empty_reply(OP_EXIT, STATUS_OK, 0, 0), s.idle_at).await;
                    return Why::Host;
                }
                Ok(r) if s.enqueue(r) => None,
                Ok(r) => Some(Refused {
                    op: r.op.byte(),
                    status: STATUS_BUSY,
                    id: r.id,
                    offset: r.offset,
                    length: r.length,
                }),
                Err(r) => Some(r),
            };
            if let Some(r) = refused
                && let Err(why) = send(tx, &refusal(&r), s.idle_at).await
            {
                return why;
            }
            continue;
        }
        s.post();
        if consumer.readable() >= SLOT {
            match send_slot(tx, consumer, s.idle_at).await {
                Ok(n) => {
                    s.sent = s.sent.wrapping_add(n);
                    s.idle_at = Instant::now() + IDLE;
                }
                Err(why) => return why,
            }
            continue;
        }
        let tick = (Instant::now() + TICK).min(s.idle_at);
        match select3(rx.read(&mut s.rx), WAKE_USB.wait(), Timer::at(tick)).await {
            Either3::First(Ok(n)) if n > 0 => (s.rx_pos, s.rx_len) = (0, n),
            Either3::First(_) => return Why::LinkDown,
            Either3::Second(()) | Either3::Third(()) => {}
        }
    }
}
