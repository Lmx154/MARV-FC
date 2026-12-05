use fw_core::params::{Apply, ParamDef};

pub const BRIGHT: &str = "LED_BRIGHT";

pub const COUNT: usize = 1;

pub static TABLE: [ParamDef; COUNT] = [ParamDef::i32(BRIGHT, 0, 1, 0, 3, Apply::Live)];

#[cfg(test)]
mod tests {
    use super::*;
    use fw_core::led::level_brightness;
    use mavlink_device::ParamValue::I32;

    #[test]
    fn the_default_is_dim_and_the_range_runs_from_off_to_bright() {
        let def = &TABLE[0];
        assert_eq!((def.default, def.min, def.max), (I32(1), I32(0), I32(3)));
        assert_eq!(level_brightness(0), 0);
        assert_eq!(level_brightness(1), 20);
        assert_eq!(level_brightness(3), 255);
    }
}
