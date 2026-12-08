use core::cell::{Cell, RefCell};

use core::sync::atomic::{AtomicU8, Ordering};
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use fw_core::admission::{Action, ActionBook, Effect, MotorTest};
use fw_core::calib::Kind;
use fw_core::esc::TestCmd;
use fw_core::selftest::{self, Verdict};

use fw_core::watchdog::task;
use fw_core::xcore::TripleWriter;
use mavlink_device::dialect::MavSeverity;
use mavlink_device::marv::{MarvDevice, MavCmd, MavResult};
use mavlink_device::{CommandOutcome, CommandRequest, LateAck};

use crate::calibration::Step;
use crate::device::{TextLine, error_name, find, raise_apply};
use crate::store;

static BOOK: Mutex<CriticalSectionRawMutex, RefCell<ActionBook>> =
    Mutex::new(RefCell::new(ActionBook::new()));

struct Motor {
    state: MotorTest,
    cell: TripleWriter<'static, TestCmd>,
}

static MOTOR: Mutex<CriticalSectionRawMutex, RefCell<Option<Motor>>> =
    Mutex::new(RefCell::new(None));

pub fn init_motor_test() {
    let cell = crate::esc::test_writer();
    MOTOR.lock(|m| {
        *m.borrow_mut() = Some(Motor {
            state: MotorTest::new(),
            cell,
        });
    });
}

pub fn motor_spin() -> bool {
    MOTOR.lock(|m| {
        m.borrow()
            .as_ref()
            .is_some_and(|m| m.state.spin_active(crate::now_us()))
    })
}

static SAVE_WAKE: Signal<CriticalSectionRawMutex, ()> = Signal::new();

pub fn wake_saver() {
    SAVE_WAKE.signal(());
}

pub fn admit_learn<R>(
    action: Action,
    req: &CommandRequest,
    link: u8,
    now_ms: u64,
    refusal: impl FnOnce(bool) -> Result<(), R>,
) -> Result<CommandOutcome, R> {
    let (decision, refused) = BOOK.lock(|b| {
        let mut book = b.borrow_mut();
        let refused = refusal(book.busy(now_ms)).err();
        (book.admit_action(action, req, link, refused.is_some(), now_ms), refused)
    });
    if let Effect::Start(action) = decision.effect {
        defmt::info!("[INFO] action {=str} starts", action_name(action));
        start(action, now_ms);
        return Ok(decision.outcome);
    }
    match refused {
        Some(r) if decision.outcome.result != MavResult::MAV_RESULT_IN_PROGRESS => Err(r),
        _ => Ok(decision.outcome),
    }
}

static PREARM: AtomicU8 = AtomicU8::new(fw_core::arming::Reasons::BOOTING.bits());

pub fn permit(now_ms: u64, imu1: fw_core::health::State, esc: fw_core::health::State) {
    BOOK.lock(|b| {
        let book_busy = b.borrow_mut().busy(now_ms);
        let reasons = fw_core::arming::reasons(
            now_ms,
            imu1,
            esc,
            crate::calibration::calibrating(),
            book_busy,
            motor_spin(),
        );
        crate::settings::HANDSHAKE.set_permit(reasons.is_empty());
        PREARM.store(reasons.bits(), Ordering::Relaxed);
    });
}

pub fn refusal() -> &'static str {
    fw_core::arming::Reasons::from_bits(PREARM.load(Ordering::Relaxed)).refusal()
}

static RESTART_NUMBER: Mutex<CriticalSectionRawMutex, Cell<u32>> = Mutex::new(Cell::new(0));

fn result_name(result: MavResult) -> &'static str {
    match result {
        MavResult::MAV_RESULT_ACCEPTED => "ACCEPTED",
        MavResult::MAV_RESULT_TEMPORARILY_REJECTED => "TEMPORARILY_REJECTED",
        MavResult::MAV_RESULT_DENIED => "DENIED",
        MavResult::MAV_RESULT_UNSUPPORTED => "UNSUPPORTED",
        MavResult::MAV_RESULT_FAILED => "FAILED",
        MavResult::MAV_RESULT_IN_PROGRESS => "IN_PROGRESS",
        MavResult::MAV_RESULT_CANCELLED => "CANCELLED",
        _ => "other",
    }
}

const HOLD_MAX_MS: u64 = 300;

static HOLD_SINCE: Mutex<CriticalSectionRawMutex, [Cell<Option<u64>>; 2]> =
    Mutex::new([const { Cell::new(None) }; 2]);

fn action_name(action: Action) -> &'static str {
    match action {
        Action::GyroCalibration => "gyro calibration",
        Action::AccelCalibration => "accel calibration",
        Action::MagCalibration => "compass calibration",
        Action::StorageReload => "reload",
        Action::StorageSave => "save",
        Action::StorageDefaultsAll => "defaults",
        Action::StorageDefaultsCalibration => "calibration defaults",
        Action::Reboot => "reboot",
        Action::DeviceRestart(MarvDevice::MARV_DEVICE_IMU1) => "restart IMU1",
        Action::DeviceRestart(MarvDevice::MARV_DEVICE_IMU2) => "restart IMU2",
        Action::DeviceRestart(MarvDevice::MARV_DEVICE_BARO) => "restart BARO",
        Action::DeviceRestart(MarvDevice::MARV_DEVICE_MAG) => "restart MAG",
        Action::DeviceRestart(MarvDevice::MARV_DEVICE_GNSS) => "restart GNSS",
        Action::DeviceRestart(MarvDevice::MARV_DEVICE_BATT) => "restart BATT",
        Action::DeviceRestart(MarvDevice::MARV_DEVICE_SD) => "restart SD",
        Action::DeviceRestart(_) => "restart",
        Action::DeviceSelfTest(_) => "self-test",
        Action::LearnSave => "learn save",
        Action::LearnClear => "learn clear",
    }
}

pub fn command_deferrable(req: &CommandRequest, link: u8, now_ms: u64) -> Option<CommandOutcome> {
    match crate::station::command(req, link) {
        Some(outcome) => outcome,
        None => Some(command(req, link, now_ms)),
    }
}

pub fn command(req: &CommandRequest, link: u8, now_ms: u64) -> CommandOutcome {
    if req.command == MavCmd::MAV_CMD_DO_MOTOR_TEST {
        return motor_test(req, link, now_ms);
    }
    if req.command == MavCmd::MAV_CMD_USER_1 {
        return crate::learn::command(req, link, now_ms);
    }
    crate::settings::HANDSHAKE.set_permit(false);
    let flying = crate::esc::flight_spin() || crate::settings::HANDSHAKE.armed();
    let decision = BOOK.lock(|b| {
        let armed = flying
            || MOTOR.lock(|m| {
                m.borrow()
                    .as_ref()
                    .is_some_and(|m| m.state.spin_active(crate::now_us()))
            });
        b.borrow_mut().admit(req, link, armed, false, now_ms)
    });
    defmt::info!(
        "[INFO] command {=u32} on link {=u8} from {=u8}/{=u8}: {=str}{=str}{=str}",
        req.command as u32,
        link,
        req.sender.system_id,
        req.sender.component_id,
        result_name(decision.outcome.result),
        if decision.text.is_some() { ", " } else { "" },
        decision.text.unwrap_or("")
    );
    if let Some(reason) = decision.text {
        crate::text(MavSeverity::MAV_SEVERITY_WARNING, reason);
    }
    if let Effect::Start(action) = decision.effect {
        defmt::info!("[INFO] action {=str} starts", action_name(action));
        start(action, now_ms);
    }
    if decision.effect == Effect::CancelCalibration {
        crate::calibration::cancel();
    }
    decision.outcome
}

fn motor_test(req: &CommandRequest, link: u8, now_ms: u64) -> CommandOutcome {
    crate::settings::HANDSHAKE.set_permit(false);
    let flying = crate::esc::flight_spin() || crate::settings::HANDSHAKE.armed();
    let decision = BOOK.lock(|b| {
        MOTOR.lock(|m| {
            let mut m = m.borrow_mut();
            let m = m.as_mut()?;
            let busy = b.borrow_mut().busy(now_ms);
            let d = m.state.admit(&req.params, busy, flying, crate::now_us());
            if let Some(cmd) = d.cmd {
                m.cell.write(cmd);
            }
            Some(d)
        })
    });
    let Some(decision) = decision else {
        defmt::info!(
            "[INFO] command {=u32} on link {=u8} from {=u8}/{=u8}: UNSUPPORTED, no ESC task",
            req.command as u32,
            link,
            req.sender.system_id,
            req.sender.component_id
        );
        return CommandOutcome::new(MavResult::MAV_RESULT_UNSUPPORTED);
    };
    defmt::info!(
        "[INFO] command {=u32} on link {=u8} from {=u8}/{=u8}: {=str}{=str}{=str}",
        req.command as u32,
        link,
        req.sender.system_id,
        req.sender.component_id,
        result_name(decision.outcome.result),
        if decision.text.is_some() { ", " } else { "" },
        decision.text.unwrap_or("")
    );
    if let Some(reason) = decision.text {
        crate::text(MavSeverity::MAV_SEVERITY_WARNING, reason);
    }
    if let Some(cmd) = decision.cmd {
        if cmd.level == 0 {
            defmt::info!("[INFO] motor test stop accepted: seq {=u32}", cmd.seq);
        } else {
            defmt::info!(
                "[INFO] motor test M{=u8} spin accepted: seq {=u32}, level {=u16}, until {=u64} us",
                decision.motor,
                cmd.seq,
                cmd.level,
                cmd.until_us
            );
        }
    }
    decision.outcome
}

pub fn next_ack(link: u8, now_ms: u64) -> Option<LateAck> {
    if let Some(ack) = crate::station::next_ack(link) {
        return Some(ack);
    }
    let mut by_bound = false;
    let link_ix = usize::from(link);
    if crate::texts_pending(link_ix) {
        let since = HOLD_SINCE
            .lock(|h| {
                let cell = h.get(link_ix)?;
                Some(cell.get().unwrap_or_else(|| {
                    cell.set(Some(now_ms));
                    now_ms
                }))
            })
            .unwrap_or(now_ms);
        if now_ms.saturating_sub(since) < HOLD_MAX_MS {
            return None;
        }
        by_bound = true;
    } else {
        clear_hold(link_ix);
    }
    let ack = BOOK.lock(|b| b.borrow_mut().next_ack(link, now_ms))?;
    if by_bound {
        clear_hold(link_ix);
        defmt::info!(
            "[INFO] ACK of command {=u32} held for texts: hold ended by the {=u64} ms bound",
            ack.command as u32,
            HOLD_MAX_MS
        );
    }
    if ack.outcome.result != MavResult::MAV_RESULT_IN_PROGRESS {
        defmt::info!(
            "[INFO] final ACK of command {=u32}: {=str}",
            ack.command as u32,
            result_name(ack.outcome.result)
        );
        if ack.command == MavCmd::MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN
            && ack.outcome.result == MavResult::MAV_RESULT_ACCEPTED
        {
            crate::watchdog::reboot_ack_handed(now_ms as u32);
        }
    }
    Some(ack)
}

fn clear_hold(link: usize) {
    HOLD_SINCE.lock(|h| {
        if let Some(cell) = h.get(link) {
            cell.set(None);
        }
    });
}

pub fn link_lost(link: u8) {
    crate::station::link_lost(link);
    BOOK.lock(|b| b.borrow_mut().link_lost(link));
}

fn start(action: Action, now_ms: u64) {
    let caller = crate::watchdog::RUNNING0.swap(task::ACTION, Ordering::Relaxed);
    run(action, now_ms);
    crate::watchdog::RUNNING0.store(caller, Ordering::Relaxed);
}

fn run(action: Action, now_ms: u64) {
    if let Action::DeviceRestart(id) = action
        && let Some(dev) = find(id)
    {
        let number = dev.request_restart();
        RESTART_NUMBER.lock(|n| n.set(number));
        return;
    }
    if let Action::DeviceSelfTest(id) = action
        && let Some(dev) = find(id)
    {
        let number = dev.request_self_test();
        RESTART_NUMBER.lock(|n| n.set(number));
        defmt::info!(
            "[INFO] action {=str} {=str}: request {=u32}, flag self-test set at {=u64} ms",
            action_name(action),
            dev.name,
            number,
            now_ms
        );
        return;
    }
    match action {
        Action::StorageDefaultsAll => defaults(false, now_ms),
        Action::StorageDefaultsCalibration => defaults(true, now_ms),
        Action::StorageSave | Action::StorageReload | Action::LearnSave | Action::LearnClear => {
            #[cfg(feature = "save-irq-negative")]
            if action == Action::StorageSave {
                let generation = BOOK.lock(|b| b.borrow_mut().saver_job(now_ms)).map_or(0, |(_, g)| g);
                return save(generation);
            }
            SAVE_WAKE.signal(());
        }
        Action::Reboot => {
            crate::watchdog::request_reboot(now_ms as u32);
            end(now_ms, action, MavResult::MAV_RESULT_ACCEPTED);
        }
        Action::MagCalibration => {
            if !crate::calibration::start_mag() {
                end(now_ms, action, MavResult::MAV_RESULT_FAILED);
            }
        }
        Action::GyroCalibration | Action::AccelCalibration => {
            let kind = if action == Action::GyroCalibration {
                Kind::Gyro
            } else {
                Kind::Accel
            };
            if !crate::calibration::start(kind) {
                end(now_ms, action, MavResult::MAV_RESULT_FAILED);
            }
        }
        other => {
            crate::text_fmt(
                MavSeverity::MAV_SEVERITY_WARNING,
                format_args!("{}: not built yet", action_name(other)),
            );
            end(now_ms, action, MavResult::MAV_RESULT_FAILED);
        }
    }
}

fn defaults(calibration_only: bool, now_ms: u64) {
    let action = if calibration_only {
        Action::StorageDefaultsCalibration
    } else {
        Action::StorageDefaultsAll
    };
    let Some((changed, configure, live)) = store::with(|p| {
        let changed = if calibration_only {
            p.reset_calibration()
        } else {
            p.reset_all()
        };
        (changed, p.take_configure_mask(), p.take_live_mask())
    }) else {
        end(now_ms, action, MavResult::MAV_RESULT_FAILED);
        return;
    };
    defmt::info!(
        "[INFO] action {=str}: {=u16} values changed, apply mask {=u32:#x}, live mask {=u32:#x}",
        action_name(action),
        changed,
        configure,
        live
    );
    raise_apply(configure);
    crate::calibration::raise_push(live);
    end(now_ms, action, MavResult::MAV_RESULT_ACCEPTED);
}

fn save(generation: u32) {
    let result = match crate::settings::save() {
        Ok(_) => MavResult::MAV_RESULT_ACCEPTED,
        Err(why) => {
            crate::text_fmt(
                MavSeverity::MAV_SEVERITY_WARNING,
                format_args!("save failed: {}", why),
            );
            MavResult::MAV_RESULT_FAILED
        }
    };
    end_outcome(now(), Action::StorageSave, Some(generation), CommandOutcome::new(result));
}

fn reload(generation: u32) {
    let result = match crate::settings::reload() {
        Ok(()) => MavResult::MAV_RESULT_ACCEPTED,
        Err(why) => {
            crate::text_fmt(
                MavSeverity::MAV_SEVERITY_WARNING,
                format_args!("reload failed: {}", why),
            );
            MavResult::MAV_RESULT_FAILED
        }
    };
    end_outcome(now(), Action::StorageReload, Some(generation), CommandOutcome::new(result));
}

fn now() -> u64 {
    embassy_time::Instant::now().as_millis()
}

#[embassy_executor::task]
pub async fn flash_saver() -> ! {
    fw_flight::tagged(&crate::watchdog::RUNNING0, task::ACTION, async {
        loop {
            SAVE_WAKE.wait().await;
            let Some((action, generation)) = BOOK.lock(|b| b.borrow_mut().saver_job(now())) else {
                if crate::flight::hover_save_due(BOOK.lock(|b| b.borrow_mut().busy(now()))) {
                    let _window = crate::psram::flash_window().await;
                    crate::flight::hover_save();
                } else {
                    defmt::info!("[INFO] flash saver: wake with no job");
                }
                continue;
            };
            #[cfg(feature = "arm-after-admit")]
            arm_after_admit(true);
            let window = match action {
                Action::StorageSave | Action::LearnSave | Action::LearnClear => {
                    Some(crate::psram::flash_window().await)
                }
                _ => None,
            };
            match action {
                Action::StorageSave => save(generation),
                Action::StorageReload => reload(generation),
                Action::LearnSave | Action::LearnClear => {
                    let outcome = crate::learn::execute(action == Action::LearnSave);
                    end_outcome(now(), action, Some(generation), outcome);
                }
                _ => {}
            }
            drop(window);
            #[cfg(feature = "arm-after-admit")]
            arm_after_admit(false);
        }
    })
    .await
}

#[cfg(feature = "arm-after-admit")]
fn arm_after_admit(arm: bool) {
    let hs = &crate::settings::HANDSHAKE;
    if arm {
        hs.set_permit(true);
        let armed = hs.try_arm();
        defmt::info!("[INFO] arm-after-admit: armed flag set before the action: {=bool}", armed);
    } else {
        hs.disarm();
        hs.set_permit(false);
        defmt::info!("[INFO] arm-after-admit: armed flag cleared after the action");
    }
}

fn end(now_ms: u64, action: Action, result: MavResult) {
    end_outcome(now_ms, action, None, CommandOutcome::new(result));
}

fn end_outcome(now_ms: u64, action: Action, job: Option<u32>, outcome: CommandOutcome) {
    let finished = BOOK.lock(|b| match job {
        Some(generation) => b.borrow_mut().finish_job(now_ms, generation, outcome),
        None => b.borrow_mut().finish_outcome(now_ms, outcome),
    });
    if finished {
        defmt::info!(
            "[INFO] action {=str} ended: {=str}",
            action_name(action),
            result_name(outcome.result)
        );
        led_event(action, outcome.result);
    } else if let Some(generation) = job {
        defmt::info!(
            "[INFO] action {=str}: result {=str} of admission {=u32} dropped, the books no longer hold it",
            action_name(action),
            result_name(outcome.result),
            generation
        );
    }
}

fn led_event(action: Action, result: MavResult) {
    if matches!(
        action,
        Action::StorageSave
            | Action::GyroCalibration
            | Action::AccelCalibration
            | Action::MagCalibration
    ) {
        match result {
            MavResult::MAV_RESULT_ACCEPTED => crate::led::event(true),
            MavResult::MAV_RESULT_FAILED => crate::led::event(false),
            _ => {}
        }
    }
}

pub fn tick(now_ms: u64) {
    let (timed_out, running) = BOOK.lock(|b| {
        let mut book = b.borrow_mut();
        (book.tick(now_ms), book.running())
    });
    if let Some(action) = timed_out {
        defmt::warn!(
            "[INFO] action {=str} ended: FAILED (time limit, {=u64} ms)",
            action_name(action),
            action.max_duration_ms()
        );
        led_event(action, MavResult::MAV_RESULT_FAILED);
        if let Action::DeviceSelfTest(id) = action
            && let Some(dev) = find(id)
        {
            dev.self_test_ended();
        }
    }
    match running {
        Some(
            action @ (Action::GyroCalibration | Action::AccelCalibration | Action::MagCalibration),
        ) => match crate::calibration::step() {
            Step::Progress(percent) => {
                BOOK.lock(|b| b.borrow_mut().set_progress(now_ms, percent));
            }
            Step::End(result) => end(now_ms, action, result),
        },
        _ => crate::calibration::idle(),
    }
    if let Some(action @ Action::DeviceRestart(id)) = running
        && let Some(dev) = find(id)
    {
        let number = RESTART_NUMBER.lock(Cell::get);
        let result = match dev.restart_outcome(number) {
            Some(true) => MavResult::MAV_RESULT_ACCEPTED,
            Some(false) => MavResult::MAV_RESULT_FAILED,
            None => return,
        };
        end(now_ms, action, result);
    }
    if let Some(action @ Action::DeviceSelfTest(id)) = running
        && let Some(dev) = find(id)
    {
        let number = RESTART_NUMBER.lock(Cell::get);
        let (Some(outcome), Some(device_ok)) =
            (dev.self_test_outcome(number), dev.restart_outcome(number))
        else {
            return;
        };
        let rows = dev.self_test_ended();
        let text = TextLine::new(format_args!(
            "{}",
            selftest::Text {
                device: id,
                name: dev.name,
                verdict: outcome.verdict,
                error_name,
            }
        ));
        defmt::info!(
            "[INFO] action {=str} {=str}: request {=u32}: {=str}; the test took {=u32} ms, the device came back Ok {=bool}; flag self-test cleared at {=u64} ms, rows sent with it since boot {=u32}",
            action_name(action),
            dev.name,
            number,
            text.as_str(),
            outcome.took_us / 1000,
            device_ok,
            now_ms,
            rows
        );
        let severity = if outcome.verdict == Verdict::Pass {
            MavSeverity::MAV_SEVERITY_INFO
        } else {
            MavSeverity::MAV_SEVERITY_WARNING
        };
        crate::text(severity, text.as_str());
        end(now_ms, action, outcome.result(device_ok));
    }
}
