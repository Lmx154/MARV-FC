#![no_std]
#![no_main]

use {defmt_rtt as _, panic_probe as _};

#[unsafe(no_mangle)]
fn the_heading_override_of_the_simulator_in_the_board_image<E, C, A>(flight: &mut fw_flight::step::Flight<E, C, A>)
where
    E: fw_flight::gnc::Estimator,
    C: fw_flight::gnc::Controller,
    A: fw_flight::gnc::Allocator,
{
    flight.set_heading_ok(true);
}
