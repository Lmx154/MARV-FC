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

pub fn with<R>(f: impl FnOnce(&mut Params<COUNT>) -> R) -> Option<R> {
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

pub fn imu1_setup() -> Result<fw_settings::imu::Imu1Setup, &'static str> {
    let (acc, gyr, odr) = imu_values(0).ok_or("store not ready")?;
    fw_settings::imu::imu1_setup(acc, gyr, odr)
}

pub fn imu2_setup() -> Result<fw_settings::imu::Imu2Setup, &'static str> {
    let (acc, gyr, odr) = imu_values(1).ok_or("store not ready")?;
    fw_settings::imu::imu2_setup(acc, gyr, odr)
}

pub fn edge_stamp() -> bool {
    fw_settings::imu::edge_stamp(
        with(|params| match params.get_named(fw_settings::imu::EDGE_STAMP) {
            Some(ParamValue::I32(v)) => Some(v),
            _ => None,
        })
        .flatten(),
    )
}

fn esc_sync_value() -> Option<i32> {
    with(|params| match params.get_named(fw_settings::esc::SYNC) {
        Some(ParamValue::I32(v)) => Some(v),
        _ => None,
    })
    .flatten()
}

pub fn esc_sync() -> bool {
    fw_settings::esc::sync(esc_sync_value())
}

pub fn esc_exchange_first() -> bool {
    fw_settings::esc::exchange_first(esc_sync_value())
}

pub fn rate_p_lpf_hz() -> f32 {
    fw_settings::flight::rate_p_lpf_hz(
        with(|params| match params.get_named(fw_settings::flight::RATE_P_LPF) {
            Some(ParamValue::F32(v)) => Some(v),
            _ => None,
        })
        .flatten(),
    )
}

pub fn core0_edge_stamp() -> bool {
    fw_settings::gnss::core0_edge_stamp(
        with(|params| match params.get_named(fw_settings::gnss::CORE0_EDGE_STAMP) {
            Some(ParamValue::I32(v)) => Some(v),
            _ => None,
        })
        .flatten(),
    )
}

pub fn slow_edge_time() -> bool {
    fw_settings::gnss::slow_edge_time(
        with(|params| match params.get_named(fw_settings::gnss::SLOW_EDGE_TIME) {
            Some(ParamValue::I32(v)) => Some(v),
            _ => None,
        })
        .flatten(),
    )
}

pub fn gnss_epoch() -> bool {
    fw_settings::gnss::epoch(
        with(|params| match params.get_named(fw_settings::gnss::EPOCH) {
            Some(ParamValue::I32(v)) => Some(v),
            _ => None,
        })
        .flatten(),
    )
}

pub fn log_arm_check() -> bool {
    fw_settings::sd::arm_check(
        with(|params| match params.get_named(fw_settings::sd::ARM_CHECK) {
            Some(ParamValue::I32(v)) => Some(v),
            _ => None,
        })
        .flatten(),
    )
}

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
        let ([dx, dy, dz], [xy, xz, yz]) = (none.diag_ratio, none.odiag_ratio);
        let offsets_ut = [
            fw_settings::mag::OFF_X,
            fw_settings::mag::OFF_Y,
            fw_settings::mag::OFF_Z,
        ]
        .map(|name| match params.get_named(name) {
            Some(ParamValue::F32(v)) => v,
            _ => 0.0,
        });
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
                diag_ratio: [term(0, dx), term(1, dy), term(2, dz)],
                odiag_ratio: [term(3, xy), term(4, xz), term(5, yz)],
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
        use fw_settings::hover;
        let k = usize::from(i).checked_sub(hover::AT).filter(|k| *k < hover::COUNT);
        let mut station = None;
        if let Some(k) = k {
            let armed = crate::esc::flight_spin() || crate::settings::HANDSHAKE.armed() || crate::actions::motor_spin();
            let values = crate::flight::hover_values().ok_or(ParamError::NotFound)?;
            if let Err(why) = hover::admit(&values, k, v, armed) {
                let name = hover::TABLE.get(k).map_or("?", |d| d.name);
                defmt::info!("[INFO] param {=str} = {}: refused, {=str}", name, v, why);
                crate::text_fmt(MavSeverity::MAV_SEVERITY_WARNING, format_args!("{}: {}", name, why));
                return Err(ParamError::Rejected);
            }
            if let (hover::K_REF, ParamValue::F32(n)) = (k, v) {
                station = Some(hover::written_by_station(n));
            }
        }
        let (result, notice, configure, live, name) = with(|p| {
            let result = p.set(i, v);
            if let (Ok(_), Some(writes)) = (result, station) {
                for (j, value) in writes {
                    let _ = p.set((hover::AT + j) as u16, value);
                }
            }
            (
                result,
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
