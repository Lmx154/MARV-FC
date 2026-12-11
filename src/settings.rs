use core::cell::Cell;
use core::sync::atomic::{AtomicU32, Ordering};

use embassy_rp::Peri;
use embassy_rp::flash::{Blocking, Flash};
use embassy_rp::peripherals::FLASH;
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_time::Instant;
use fw_core::handshake::Handshake;
use fw_core::params::{Apply, LoadError};
use fw_core::record::{self, Boot, Decoded, Entry, SECTOR_LEN, Sector};
use mavlink_device::dialect::MavSeverity;
use mavlink_device::marv::MarvDevice;
use mavlink_device::{ParamName, ParamStore, ParamValue};
use static_cell::ConstStaticCell;

use crate::store;

const FLASH_SIZE: usize = 2 * 1024 * 1024;
pub const REGION_START: u32 = 0x001F_E000;
pub const REGION_END: u32 = 0x0020_0000;
const SECTOR: u32 = SECTOR_LEN as u32;
const _: () = assert!(REGION_END - REGION_START == 2 * SECTOR);
const _: () = assert!(REGION_END as usize == FLASH_SIZE);

const PONG_FRESH_MAX_MS: u32 = 100;
const SKIP_TEXTS: usize = 4;

pub static HANDSHAKE: Handshake = Handshake::new();
pub static SAVE_EPOCH: AtomicU32 = AtomicU32::new(0);

#[derive(Clone, Copy)]
struct Window {
    start_us: u64,
    end_us: u64,
}

static WINDOW: Mutex<CriticalSectionRawMutex, Cell<Option<Window>>> = Mutex::new(Cell::new(None));

pub fn overlaps_save(from: Instant, to: Instant) -> bool {
    WINDOW
        .lock(Cell::get)
        .is_some_and(|w| w.start_us <= to.as_micros() && w.end_us >= from.as_micros())
}

type Chip = Flash<'static, FLASH, Blocking, FLASH_SIZE>;

struct Storage {
    flash: Chip,
    bufs: &'static mut [[u8; SECTOR_LEN]; 3],
    write_sector: Sector,
    next_sequence: u32,
}

static BUFS: ConstStaticCell<[[u8; SECTOR_LEN]; 3]> = ConstStaticCell::new([[0; SECTOR_LEN]; 3]);
static STORAGE: Mutex<CriticalSectionRawMutex, Cell<Option<Storage>>> = Mutex::new(Cell::new(None));

pub fn init(flash: Peri<'static, FLASH>) {
    let storage = Storage {
        flash: Flash::new_blocking(flash),
        bufs: BUFS.take(),
        write_sector: Sector::A,
        next_sequence: 1,
    };
    STORAGE.lock(|c| c.set(Some(storage)));
}

fn with_storage<R>(f: impl FnOnce(&mut Storage) -> R) -> Option<R> {
    let mut storage = STORAGE.lock(Cell::take)?;
    let result = f(&mut storage);
    STORAGE.lock(|c| c.set(Some(storage)));
    Some(result)
}

const fn offset(sector: Sector) -> u32 {
    match sector {
        Sector::A => REGION_START,
        Sector::B => REGION_START + SECTOR,
    }
}

const fn sector_name(sector: Sector) -> &'static str {
    match sector {
        Sector::A => "A",
        Sector::B => "B",
    }
}

#[derive(Clone, Copy)]
enum Op<'a> {
    Erase { from: u32, to: u32 },
    Program { offset: u32, bytes: &'a [u8] },
}

#[expect(clippy::disallowed_methods, reason = "the one door to a flash erase or program: every range is checked against the settings region first")]
fn guarded(flash: &mut Chip, op: Op<'_>) -> Result<(), &'static str> {
    let (what, from, to) = match op {
        Op::Erase { from, to } => ("erase", from, to),
        Op::Program { offset, bytes } => (
            "program",
            offset,
            offset.saturating_add(u32::try_from(bytes.len()).unwrap_or(u32::MAX)),
        ),
    };
    #[cfg(feature = "hil")]
    crate::hil::no_flash(what)?;
    if from < REGION_START || to > REGION_END || from >= to {
        defmt::error!(
            "[FAIL] settings: {=str} of {=u32:#x}..{=u32:#x} refused, outside the settings region {=u32:#x}..{=u32:#x}",
            what,
            from,
            to,
            REGION_START,
            REGION_END
        );
        return Err("refused by the range guard");
    }
    crate::edge::BLACKOUT.begin();
    let result = match op {
        Op::Erase { from, to } => flash.blocking_erase(from, to),
        Op::Program { offset, bytes } => flash.blocking_write(offset, bytes),
    };
    crate::edge::BLACKOUT.end();
    crate::psram::after_flash_op();
    result.map_err(|e| {
        defmt::error!("[INFO] settings: {=str} failed: {}", what, e);
        "flash error"
    })
}

fn read(flash: &mut Chip, sector: Sector, buf: &mut [u8; SECTOR_LEN]) -> Result<(), &'static str> {
    flash
        .blocking_read(offset(sector), buf)
        .map_err(|_| "flash read error")
}

#[derive(defmt::Format)]
enum Seen {
    Erased,
    Invalid,
    Valid { sequence: u32, entries: usize },
}

fn seen(bytes: &[u8; SECTOR_LEN]) -> Seen {
    match record::decode(bytes) {
        Decoded::Erased => Seen::Erased,
        Decoded::Invalid => Seen::Invalid,
        Decoded::Valid(r) => Seen::Valid {
            sequence: r.sequence(),
            entries: r.declared_count(),
        },
    }
}

fn reason(error: LoadError) -> &'static str {
    match error {
        LoadError::UnknownName => "unknown name",
        LoadError::WrongType => "wrong type",
        LoadError::OutOfRange => "out of range",
    }
}

fn check_devices() -> [Option<(&'static str, &'static str)>; 4] {
    [
        reset_if_refused(
            MarvDevice::MARV_DEVICE_BARO,
            "BARO",
            store::baro_config().err(),
        ),
        reset_if_refused(
            MarvDevice::MARV_DEVICE_MAG,
            "MAG",
            store::mag_config().err(),
        ),
        reset_if_refused(
            MarvDevice::MARV_DEVICE_IMU1,
            "IMU1",
            store::imu1_setup().err(),
        ),
        reset_if_refused(
            MarvDevice::MARV_DEVICE_IMU2,
            "IMU2",
            store::imu2_setup().err(),
        ),
    ]
}

fn reset_if_refused(
    device: MarvDevice,
    name: &'static str,
    refused: Option<&'static str>,
) -> Option<(&'static str, &'static str)> {
    let reason = refused?;
    let id = device as u8;
    store::with(|p| fw_settings::reset_device_settings(p, id));
    defmt::warn!(
        "[INFO] settings: {=str} stored settings refused ({=str}): {=str} settings to their defaults in RAM, flash unchanged",
        name,
        reason,
        name
    );
    Some((name, reason))
}

fn values() -> [Option<ParamValue>; store::COUNT] {
    store::with(|p| core::array::from_fn(|i| p.get(u16::try_from(i).unwrap_or(u16::MAX))))
        .unwrap_or([None; store::COUNT])
}

fn load_from_flash(st: &mut Storage, what: &str) -> Result<u32, &'static str> {
    let [a, b, _] = &mut *st.bufs;
    read(&mut st.flash, Sector::A, a)?;
    read(&mut st.flash, Sector::B, b)?;
    let choice = record::choose(a, b);
    st.write_sector = choice.write_sector;
    st.next_sequence = choice.next_sequence;

    let before = values();
    let mut skips: [Option<(ParamName, &'static str)>; SKIP_TEXTS] = [None; SKIP_TEXTS];
    let mut loaded = 0u16;
    let mut skipped = 0u16;
    store::with(|p| {
        p.reset_all();
        let _ = (p.take_configure_mask(), p.take_live_mask(), p.take_notice());
        if let Boot::Current { record, .. } = choice.boot {
            for entry in record.entries() {
                let why = match p.load(&entry.name, entry.value) {
                    Ok(true) => {
                        loaded = loaded.saturating_add(1);
                        continue;
                    }
                    Ok(false) => "read only",
                    Err(e) => reason(e),
                };
                if let Some(slot) = skips.get_mut(usize::from(skipped)) {
                    *slot = Some((entry.name, why));
                }
                skipped = skipped.saturating_add(1);
            }
            skipped = skipped.saturating_add(u16::try_from(record.skipped()).unwrap_or(u16::MAX));
        }
        p.clear_dirty();
    })
    .ok_or("store not ready")?;
    let refused = check_devices();
    let after = values();
    let mut configure = 0u32;
    for ((def, old), new) in fw_settings::TABLE.iter().zip(before).zip(after) {
        if old != new && matches!(def.apply, Apply::Configure) {
            configure |= 1u32.checked_shl(u32::from(def.device)).unwrap_or(0);
        }
    }

    let (class, sector, sequence) = match choice.boot {
        Boot::Current { sector, record } => {
            let mut named = 0u16;
            for (name, why) in skips.iter().flatten() {
                crate::text_fmt(
                    MavSeverity::MAV_SEVERITY_WARNING,
                    format_args!("settings: skipped {} ({})", name.as_str(), why),
                );
                named += 1;
            }
            if skipped > named {
                crate::text_fmt(
                    MavSeverity::MAV_SEVERITY_WARNING,
                    format_args!("settings: ... and {} more skipped", skipped - named),
                );
            }
            ("record", sector_name(sector), record.sequence())
        }
        Boot::DefaultsErased => {
            crate::text_sticky(
                MavSeverity::MAV_SEVERITY_INFO,
                "settings: none stored, defaults",
            );
            ("none stored (both sectors erased), defaults", "-", 0)
        }
        Boot::DefaultsInvalid => {
            crate::text_sticky(
                MavSeverity::MAV_SEVERITY_WARNING,
                "settings: stored record invalid, defaults",
            );
            ("stored record invalid, defaults (nothing erased)", "-", 0)
        }
    };
    for (name, _) in refused.iter().flatten() {
        crate::text_fmt(
            MavSeverity::MAV_SEVERITY_WARNING,
            format_args!("{}: stored settings invalid, defaults", name),
        );
    }
    defmt::info!(
        "[INFO] settings {=str}: {=str}, sector {=str}, sequence {=u32}, {=u16} loaded, {=u16} skipped; sector A {}, sector B {}; next save to sector {=str} with sequence {=u32}; apply mask {=u32:#x}",
        what,
        class,
        sector,
        sequence,
        loaded,
        skipped,
        seen(a),
        seen(b),
        sector_name(choice.write_sector),
        choice.next_sequence,
        configure
    );
    Ok(configure)
}

pub fn boot() {
    match with_storage(|st| load_from_flash(st, "boot")) {
        Some(Ok(_)) => {}
        Some(Err(e)) => defmt::error!("[FAIL] settings boot: {=str}, running on defaults", e),
        None => defmt::error!("[FAIL] settings boot: storage not ready, running on defaults"),
    }
}

pub fn reload() -> Result<(), &'static str> {
    let configure = with_storage(|st| load_from_flash(st, "reload")).ok_or("storage busy")??;
    crate::device::raise_apply(configure);
    crate::calibration::raise_push(u32::MAX);
    Ok(())
}

pub fn save() -> Result<u64, &'static str> {
    let now_ms = Instant::now().as_millis() as u32;
    let age_ms = now_ms.wrapping_sub(crate::PONG_FRESH_MS.load(Ordering::Acquire));
    if age_ms > PONG_FRESH_MAX_MS {
        defmt::warn!(
            "[INFO] settings save refused: flight core not answering (PONG last fresh {=u32} ms ago), nothing written",
            age_ms
        );
        return Err("flight core not answering");
    }
    if !crate::psram::quiesced() {
        defmt::warn!("[INFO] settings save refused: a PSRAM lease is still held, nothing written");
        return Err("storage busy");
    }
    let result = with_storage(|st| {
        if !HANDSHAKE.begin_save() {
            defmt::warn!("[INFO] settings save refused: armed, nothing written");
            return Err("armed");
        }
        let written = write_record(st);
        HANDSHAKE.end_save();
        written
    })
    .unwrap_or(Err("storage busy"));
    if result.is_ok() {
        store::with(|p| p.clear_dirty());
    }
    result
}

fn write_record(st: &mut Storage) -> Result<u64, &'static str> {
    let mut entries: [Option<Entry>; store::COUNT] = [None; store::COUNT];
    let count = store::with(|p| {
        let mut n = 0usize;
        for (name, value) in p.non_default() {
            if let Some(slot) = entries.get_mut(n) {
                *slot = Some(Entry { name, value });
                n += 1;
            }
        }
        n
    })
    .ok_or("store not ready")?;
    let sector = st.write_sector;
    let sequence = st.next_sequence;
    let at = offset(sector);
    let [_, check, out] = &mut *st.bufs;
    let len = record::encode(sequence, entries.iter().flatten().copied(), out)
        .map_err(|_| "too many entries")?;

    let begun = Instant::now();
    WINDOW.lock(|w| {
        w.set(Some(Window {
            start_us: begun.as_micros(),
            end_us: u64::MAX,
        }));
    });
    let erased = guarded(
        &mut st.flash,
        Op::Erase {
            from: at,
            to: at + SECTOR,
        },
    );
    let erase_end = Instant::now();
    let programmed = erased.and_then(|()| {
        guarded(
            &mut st.flash,
            Op::Program {
                offset: at,
                bytes: out.get(..len).unwrap_or(&[]),
            },
        )
    });
    let ended = Instant::now();
    WINDOW.lock(|w| {
        w.set(Some(Window {
            start_us: begun.as_micros(),
            end_us: ended.as_micros(),
        }));
    });
    SAVE_EPOCH.fetch_add(1, Ordering::Release);

    let verified = programmed
        .and_then(|()| read(&mut st.flash, sector, check))
        .and_then(|()| match record::decode(check) {
            Decoded::Valid(r)
                if *check == *out
                    && r.sequence() == sequence
                    && r.declared_count() == count
                    && r.skipped() == 0 =>
            {
                Ok(())
            }
            _ => Err("verify failed"),
        });
    let stall_us = (ended - begun).as_micros();
    defmt::info!(
        "[INFO] settings save: sector {=str}, sequence {=u32}, {=usize} entries, {=usize} bytes, stall {=u64} us (erase {=u64} us, program {=u64} us), epoch {=u32}, verify {=str}",
        sector_name(sector),
        sequence,
        count,
        len,
        stall_us,
        (erase_end - begun).as_micros(),
        (ended - erase_end).as_micros(),
        SAVE_EPOCH.load(Ordering::Relaxed),
        match verified {
            Ok(()) => "ok",
            Err(e) => e,
        }
    );
    verified?;
    st.write_sector = sector.other();
    st.next_sequence = sequence.saturating_add(1);
    Ok(stall_us)
}

#[cfg(feature = "fake-armed")]
pub fn fake_arm() {
    HANDSHAKE.set_permit(true);
    let armed = HANDSHAKE.try_arm();
    defmt::info!("[INFO] fake-armed: armed flag set at boot: {=bool}", armed);
}
