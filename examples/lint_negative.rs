#![no_std]
#![no_main]

use embassy_rp::flash::{Blocking, Flash};
use embassy_rp::peripherals::FLASH;
use {defmt_rtt as _, panic_probe as _};

#[allow(dead_code)]
fn suppression_without_reason() {}

#[unsafe(no_mangle)]
fn unfinished() {
    defmt::todo!();
}

#[unsafe(no_mangle)]
#[expect(clippy::disallowed_macros, reason = "the probe: clippy does not honour this on a function for a defmt macro")]
fn suppression_clippy_ignores() {
    defmt::unimplemented!();
}

#[unsafe(no_mangle)]
fn flash_outside_the_guard(flash: &mut Flash<'static, FLASH, Blocking, { 2 * 1024 * 1024 }>) {
    let _ = flash.blocking_erase(0, 4096);
    let _ = flash.blocking_write(0, &[0]);
}
