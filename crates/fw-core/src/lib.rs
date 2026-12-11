#![no_std]
#![deny(unsafe_code)]
#![cfg_attr(
    not(test),
    deny(
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::panic,
        clippy::unreachable,
        clippy::todo,
        clippy::unimplemented,
        clippy::indexing_slicing,
        clippy::undocumented_unsafe_blocks
    )
)]

#[cfg(test)]
extern crate std;

pub mod admission;
pub mod arming;
pub mod battery;
pub mod calib;
pub mod dflog;
pub mod edge;
pub mod esc;
pub mod extring;
pub mod flight_cmd;
pub mod gnss_release;
pub mod gps_clock;
pub mod handshake;
pub mod health;
#[cfg(any(test, feature = "hil"))]
pub mod hil;
pub mod i2c;
pub mod lease;
pub mod led;
pub mod logfile;
pub mod mbr;
pub mod mission;
pub mod params;
pub mod rawdl;
pub mod rc;
pub mod record;
pub mod relay;
#[cfg(test)]
mod ring_contract;
pub mod rotation;
pub mod sample;
pub mod step_profile;
pub mod scratch;
pub mod selftest;
pub mod sys_status;
pub mod text_ring;
pub mod ubx_tap;
pub mod watchdog;
pub mod xcore;
