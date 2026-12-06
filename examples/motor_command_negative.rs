#![no_std]
#![no_main]

use {defmt_rtt as _, panic_probe as _};

#[unsafe(no_mangle)]
fn a_spinning_command_made_outside_the_gate() -> fw_flight::gate::MotorCommand {
    fw_flight::gate::MotorCommand { spin: None }
}
