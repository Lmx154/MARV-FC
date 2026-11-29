//! The saved motor map of the shadow motor learner (design `perf-learn-20261127` M5; format: `docs/motor-learn.md`):
//! `LRN_VER`, `LRN_CARD`, `LRN_KF` and per motor (DShot line) nine `LRN_Mm_Pj`, two knots each (the table holds at most
//! 169 parameters: one per knot does not fit), appended to the table (only `MOT_MAP` follows).
//! All `Reboot`, device 0: read once at boot as the learner's starting point (the allocator copies it then); written by the
//! station's `learn save` and `learn clear` (`src/learn.rs`), or by hand. Every default is 0, "nothing saved", so an
//! unsaved map costs no flash.

use fw_core::params::{Apply, ParamDef, Params};
use fw_flight::learn_store::Saved;
use fw_flight::learn_store::PAIRS;
use mavlink_device::{ParamStore, ParamValue};

/// The number of learner parameters: version, card hash, K_F and 4 x 9 knot pairs.
pub const COUNT: usize = 3 + 4 * PAIRS;

/// Where [`TABLE`] starts in `fw_settings::TABLE`: appended, followed only by `MOT_MAP`.
pub const AT: usize = crate::COUNT - crate::esc::MAP_COUNT - COUNT;

/// The largest card-hash value (24 bits).
const MAX24: i32 = 0x00FF_FFFF;

/// `LRN_VER`, `LRN_CARD`, `LRN_KF`, then `LRN_M0_P0` .. `LRN_M3_P8` (motor-major; `learn_store::Saved::pairs`).
pub static TABLE: [ParamDef; COUNT] = [
    ParamDef::i32("LRN_VER", 0, 0, 0, 255, Apply::Reboot),
    ParamDef::i32("LRN_CARD", 0, 0, 0, MAX24, Apply::Reboot),
    ParamDef::f32("LRN_KF", 0, 0.0, 0.0, 1.0e-4, Apply::Reboot),
    pair("LRN_M0_P0"),
    pair("LRN_M0_P1"),
    pair("LRN_M0_P2"),
    pair("LRN_M0_P3"),
    pair("LRN_M0_P4"),
    pair("LRN_M0_P5"),
    pair("LRN_M0_P6"),
    pair("LRN_M0_P7"),
    pair("LRN_M0_P8"),
    pair("LRN_M1_P0"),
    pair("LRN_M1_P1"),
    pair("LRN_M1_P2"),
    pair("LRN_M1_P3"),
    pair("LRN_M1_P4"),
    pair("LRN_M1_P5"),
    pair("LRN_M1_P6"),
    pair("LRN_M1_P7"),
    pair("LRN_M1_P8"),
    pair("LRN_M2_P0"),
    pair("LRN_M2_P1"),
    pair("LRN_M2_P2"),
    pair("LRN_M2_P3"),
    pair("LRN_M2_P4"),
    pair("LRN_M2_P5"),
    pair("LRN_M2_P6"),
    pair("LRN_M2_P7"),
    pair("LRN_M2_P8"),
    pair("LRN_M3_P0"),
    pair("LRN_M3_P1"),
    pair("LRN_M3_P2"),
    pair("LRN_M3_P3"),
    pair("LRN_M3_P4"),
    pair("LRN_M3_P5"),
    pair("LRN_M3_P6"),
    pair("LRN_M3_P7"),
    pair("LRN_M3_P8"),
];

/// A knot pair: any 32 bits (`learn_store::Saved::knot`).
const fn pair(name: &'static str) -> ParamDef {
    ParamDef::i32(name, 0, 0, i32::MIN, i32::MAX, Apply::Reboot)
}

/// The saved map as the store holds it (a value of the wrong type reads as 0).
pub fn saved<const N: usize>(p: &Params<N>) -> Saved {
    let get = |i: usize| u16::try_from(AT + i).ok().and_then(|i| p.get(i));
    let int = |i: usize| match get(i) {
        Some(ParamValue::I32(v)) => v,
        _ => 0,
    };
    Saved {
        version: int(0),
        card: int(1),
        kf: match get(2) {
            Some(ParamValue::F32(v)) => v,
            _ => 0.0,
        },
        pairs: core::array::from_fn(|m| core::array::from_fn(|j| int(3 + m * PAIRS + j))),
    }
}

/// Puts `s` into the store as loaded values (no dirty flag, no notice; the caller saves). `Err` with the first name
/// refused (out of range): the store may then hold part of `s`, and the caller puts the old map back.
pub fn put<const N: usize>(p: &mut Params<N>, s: &Saved) -> Result<(), &'static str> {
    let values = [ParamValue::I32(s.version), ParamValue::I32(s.card), ParamValue::F32(s.kf)];
    let knots = s.pairs.iter().flatten().map(|&v| ParamValue::I32(v));
    // The firmware's table, not `TABLE`: a runtime reference to `TABLE` would keep a second copy of it in SRAM.
    for (def, value) in crate::TABLE.iter().skip(AT).zip(values.into_iter().chain(knots)) {
        let ok = mavlink_device::ParamName::new(def.name).ok().map(|name| p.load(&name, value));
        if !matches!(ok, Some(Ok(true))) {
            return Err(def.name);
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use fw_flight::learn_store;

    #[test]
    fn the_table_is_last_with_its_names_in_order() {
        assert_eq!(crate::TABLE[AT].name, "LRN_VER");
        assert_eq!(crate::TABLE[AT + 3].name, "LRN_M0_P0");
        assert_eq!(crate::TABLE[AT + 3 + PAIRS].name, "LRN_M1_P0");
        assert_eq!(crate::TABLE[AT + COUNT - 1].name, "LRN_M3_P8");
        assert_eq!(crate::TABLE[crate::COUNT - 1].name, "MOT_MAP");
        for m in 0..4 {
            for j in 0..PAIRS {
                assert_eq!(TABLE[3 + m * PAIRS + j].name, std::format!("LRN_M{m}_P{j}"));
            }
        }
        assert_eq!(crate::COUNT, 156);
    }

    #[test]
    fn put_and_saved_round_trip_and_defaults_are_nothing_saved() {
        let mut p = Params::<{ crate::COUNT }>::new(&crate::TABLE).unwrap();
        assert_eq!(saved(&p), Saved::NONE);
        let mut s = Saved { version: learn_store::VERSION, card: learn_store::card_hash(), kf: 3.93e-6, ..Saved::NONE };
        s.set_knot(1, 6, 0xF7FF);
        s.set_knot(1, 7, 0xFFFF);
        s.set_knot(3, 16, 0x1001);
        put(&mut p, &s).unwrap();
        assert_eq!(saved(&p), s);
        assert_eq!(p.get_named("LRN_M1_P3"), Some(ParamValue::I32(0xFFFF_F7FF_u32 as i32)));
        assert!(!p.dirty(), "loaded, not written");
        assert_eq!(p.non_default().count(), 5);
        put(&mut p, &Saved::NONE).unwrap();
        assert_eq!(saved(&p), Saved::NONE);
        assert_eq!(p.non_default().count(), 0, "a cleared map costs no flash");
        // Out of range: refused with the name.
        let bad = Saved { card: 1 << 24, ..s };
        assert_eq!(put(&mut p, &bad), Err("LRN_CARD"));
    }
}
