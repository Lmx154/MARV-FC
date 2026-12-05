//! The firmware's one parameter store (`fw_core::params::Params` over the devices' tables), in RAM; `settings` loads it from flash at boot
//! and writes it there only on an explicit save (a write takes effect here and is lost at reset unless saved).
//! It sits in a critical-section mutex so the link task (through [`Store`]), the action code and the device tasks can all reach it; every access is short and none is held across an await.

use core::cell::RefCell;

use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use fw_core::params::Params;
use mavlink_device::dialect::MavSeverity;
use mavlink_device::marv::MarvDevice;
use mavlink_device::{ParamError, ParamName, ParamStore, ParamValue};

use crate::device::raise_apply;

pub const COUNT: usize = fw_settings::COUNT;

static PARAMS: Mutex<CriticalSectionRawMutex, RefCell<Option<Params<COUNT>>>> =
    Mutex::new(RefCell::new(None));

/// Builds the store from the table and installs the validators. Called once, before any task.
pub fn init() {
    let Ok(mut params) = Params::<COUNT>::new(&fw_settings::TABLE) else {
        defmt::panic!("[FAIL] parameter table rejected");
    };
    if !params.set_validator(
        MarvDevice::MARV_DEVICE_BARO as u8,
        fw_settings::baro::validate,
    ) || !params.set_validator(
        MarvDevice::MARV_DEVICE_MAG as u8,
        fw_settings::mag::validate,
    ) || !params.set_validator(
        MarvDevice::MARV_DEVICE_GNSS as u8,
        fw_settings::gnss::validate,
    ) {
        defmt::panic!("[FAIL] validator not installed");
    }
    PARAMS.lock(|cell| *cell.borrow_mut() = Some(params));
    defmt::info!(
        "[INFO] params: {=usize} parameters, in RAM; flash only on save",
        COUNT
    );
}

/// Runs `f` on the store (a short critical section; `f` must not call `with` again).
pub fn with<R>(f: impl FnOnce(&mut Params<COUNT>) -> R) -> Option<R> {
    #[cfg(feature = "lock-timing")]
    {
        crate::lock_timing::cold();
        PARAMS.lock(|cell| {
            let begun = crate::lock_timing::cycles();
            let r = cell.borrow_mut().as_mut().map(f);
            crate::lock_timing::note_hold(crate::lock_timing::cycles().wrapping_sub(begun));
            r
        })
    }
    #[cfg(not(feature = "lock-timing"))]
    PARAMS.lock(|cell| cell.borrow_mut().as_mut().map(f))
}

pub fn baro_config() -> Result<bmp581::Config, &'static str> {
    with(|params| {
        fw_settings::baro::settings_to_config(|name| match params.get_named(name) {
            Some(ParamValue::I32(v)) => Some(v),
            _ => None,
        })
    })
    .unwrap_or(Err("store not ready"))
}

pub fn mag_config() -> Result<bmm350::Config, &'static str> {
    with(|params| {
        let rate = match params.get_named(fw_settings::mag::ODR_HZ) {
            Some(ParamValue::F32(v)) => Some(v),
            _ => None,
        };
        let avg = match params.get_named(fw_settings::mag::AVG) {
            Some(ParamValue::I32(v)) => Some(v),
            _ => None,
        };
        fw_settings::mag::settings_to_config(rate, avg)
    })
    .unwrap_or(Err("store not ready"))
}

/// The GNSS receiver's fix interval in ms and constellation set from the stored `GPS_RATE_MS` and `GPS_GNSS`, if the
/// pair is one the validator accepts (an unknown `GPS_GNSS` is the default set).
pub fn gnss_rate_and_set() -> Result<(u16, sam_m10q::Constellations), &'static str> {
    with(|params| {
        let get = |name: &str| match params.get_named(name) {
            Some(ParamValue::I32(v)) => Some(v),
            _ => None,
        };
        (get(fw_settings::gnss::RATE_MS), get(fw_settings::gnss::SET))
    })
    .map_or(Err("store not ready"), |(rate, set)| {
        fw_settings::gnss::rate_and_set(rate, set)
    })
}

/// The three stored values of IMU `imu` (0 = IMU1, 1 = IMU2): the accelerometer full scale in g, the gyroscope full scale in dps, the rate in Hz.
pub fn imu_values(imu: usize) -> Option<(i32, i32, i32)> {
    let names = (
        fw_settings::imu::ACC_FS_G.get(imu)?,
        fw_settings::imu::GYR_FS_DPS.get(imu)?,
        fw_settings::imu::ODR_HZ.get(imu)?,
    );
    with(|params| {
        let get = |name: &str| match params.get_named(name) {
            Some(ParamValue::I32(v)) => Some(v),
            _ => None,
        };
        Some((get(names.0)?, get(names.1)?, get(names.2)?))
    })
    .flatten()
}

/// IMU1's whole setup from the stored values (read once, at boot, before core 1 starts).
pub fn imu1_setup() -> Result<fw_settings::imu::Imu1Setup, &'static str> {
    let (acc, gyr, odr) = imu_values(0).ok_or("store not ready")?;
    fw_settings::imu::imu1_setup(acc, gyr, odr)
}

/// IMU2's whole setup from the stored values (read once, at boot, before core 1 starts).
pub fn imu2_setup() -> Result<fw_settings::imu::Imu2Setup, &'static str> {
    let (acc, gyr, odr) = imu_values(1).ok_or("store not ready")?;
    fw_settings::imu::imu2_setup(acc, gyr, odr)
}

/// `AHRS_ORIENTATION`: the board's orientation (0 when it cannot be read). Read once at boot, in
/// `imu_setups`, and handed by value to core 1 and to `calibration::init`.
pub fn board() -> fw_core::rotation::Rotation {
    fw_settings::imu::board_rotation(
        with(
            |params| match params.get_named(fw_settings::imu::AHRS_ORIENTATION) {
                Some(ParamValue::I32(v)) => Some(v),
                _ => None,
            },
        )
        .flatten(),
    )
}

/// The compass's orientation `MAG_ORIENT`, its calibration (offsets and matrix) and the health test's expected
/// field, read together in one critical section for every sample: the rotation comes first, the calibration (body
/// frame) after it, the expected field last (`None` unless `MAG_CAL_TYPE` is 2 and `MAG_FLD_UT` > 0).
pub fn mag_frame() -> (
    fw_core::rotation::Rotation,
    fw_settings::mag::Calibration,
    Option<fw_core::sample::MagExpected>,
) {
    with(|params| {
        let orientation = match params.get_named(fw_settings::mag::ORIENT) {
            Some(ParamValue::I32(v)) => Some(v),
            _ => None,
        };
        let none = fw_settings::mag::Calibration::NONE;
        let ([dx, dy, dz], [xy, xz, yz]) = (none.diag, none.odiag);
        let offsets_ut = [
            fw_settings::mag::OFF_X,
            fw_settings::mag::OFF_Y,
            fw_settings::mag::OFF_Z,
        ]
        .map(|name| match params.get_named(name) {
            Some(ParamValue::F32(v)) => v,
            _ => 0.0,
        });
        // The six matrix terms by index (the table's last block, `CAL_OFFSET`, pinned by a test):
        // no name search inside the store's critical section.
        let term = |k: usize, default: f32| {
            match u16::try_from(fw_settings::mag::CAL_OFFSET + k)
                .ok()
                .and_then(|i| params.get(i))
            {
                Some(ParamValue::F32(v)) => v,
                _ => default,
            }
        };
        (
            fw_settings::mag::orientation(orientation),
            fw_settings::mag::Calibration {
                offsets_ut,
                diag: [term(0, dx), term(1, dy), term(2, dz)],
                odiag: [term(3, xy), term(4, xz), term(5, yz)],
            },
            fw_settings::mag::expected_from_store(params),
        )
    })
    .unwrap_or((
        fw_settings::mag::orientation(None),
        fw_settings::mag::Calibration::NONE,
        None,
    ))
}

/// The battery monitor's configuration for the next sample from the stored values (a value that
/// cannot be read keeps its default).
pub fn batt_config() -> adc_battery::BatteryConfig {
    let read = |params: &Params<COUNT>| {
        fw_settings::batt::settings_to_config(|name| match params.get_named(name) {
            Some(ParamValue::F32(v)) => Some(v),
            _ => None,
        })
    };
    with(|params| read(params).ok())
        .flatten()
        .unwrap_or_else(|| {
            fw_settings::batt::settings_to_config(|name| {
                fw_settings::batt::TABLE
                    .iter()
                    .find(|d| d.name == name)
                    .and_then(|d| match d.default {
                        ParamValue::F32(v) => Some(v),
                        ParamValue::I32(_) => None,
                    })
            })
            .unwrap_or_default()
        })
}

/// The low-battery monitor's settings from the stored values, by index (`fw_settings::batt::FS_AT`): no name search inside
/// the store's critical section. A value that cannot be read is the table's default.
pub fn batt_monitor_config() -> fw_core::battery::Config {
    use fw_settings::batt::{FS_AT, FS_TABLE, monitor_config};
    with(|params| {
        let at = |name: &str| {
            let k = FS_TABLE.iter().position(|d| d.name == name)?;
            params.get(u16::try_from(FS_AT + k).ok()?)
        };
        monitor_config(
            |name| match at(name) {
                Some(ParamValue::I32(v)) => Some(v),
                _ => None,
            },
            |name| match at(name) {
                Some(ParamValue::F32(v)) => Some(v),
                _ => None,
            },
        )
    })
    .unwrap_or(fw_core::battery::Config::DEFAULT)
}

pub struct Store;

impl ParamStore for Store {
    fn count(&self) -> u16 {
        with(|p| p.count()).unwrap_or(0)
    }

    fn name(&self, i: u16) -> Option<ParamName> {
        with(|p| p.name(i)).flatten()
    }

    fn get(&self, i: u16) -> Option<ParamValue> {
        with(|p| p.get(i)).flatten()
    }

    fn find(&self, n: &ParamName) -> Option<u16> {
        with(|p| p.find(n)).flatten()
    }

    fn set(&mut self, i: u16, v: ParamValue) -> Result<ParamValue, ParamError> {
        let (result, notice, configure, live, name) = with(|p| {
            (
                p.set(i, v),
                p.take_notice(),
                p.take_configure_mask(),
                p.take_live_mask(),
                p.name(i),
            )
        })
        .ok_or(ParamError::NotFound)?;
        let name = name.as_ref().map_or("?", ParamName::as_str);
        match result {
            Ok(echo) => {
                defmt::info!(
                    "[INFO] param {=str} = {}: accepted{=str}",
                    name,
                    echo,
                    if configure == 0 && live == 0 {
                        " (no change, nothing to apply)"
                    } else {
                        ""
                    }
                );
                raise_apply(configure);
                crate::calibration::raise_push(live);
            }
            Err(error) => {
                let reason = notice.map_or("refused", |n| n.kind.text());
                defmt::info!(
                    "[INFO] param {=str} = {}: refused, {} ({=str})",
                    name,
                    v,
                    error,
                    reason
                );
            }
        }
        if let Some(notice) = notice {
            let severity = if result.is_err() {
                MavSeverity::MAV_SEVERITY_WARNING
            } else {
                MavSeverity::MAV_SEVERITY_INFO
            };
            crate::text_fmt(
                severity,
                format_args!("{}: {}", notice.name.as_str(), notice.kind.text()),
            );
        }
        result
    }
}
