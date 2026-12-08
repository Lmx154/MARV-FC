use fw_core::params::{Apply, ParamDef, Params};
use fw_flight::learn_store::Saved;
use fw_flight::learn_store::PAIRS;
use mavlink_device::{ParamStore, ParamValue};

const META: usize = 3;
const MOTORS: usize = 4;

const _: () = assert!(MOTORS == Saved::NONE.pairs.len());

pub const COUNT: usize = META + MOTORS * PAIRS;

pub const AT: usize = crate::COUNT - crate::hover::COUNT - COUNT;

const CARD_HASH_MAX: i32 = 0x00FF_FFFF;

pub static TABLE: [ParamDef; COUNT] = [
    ParamDef::i32("LRN_VER", 0, 0, 0, 255, Apply::Reboot),
    ParamDef::i32("LRN_CARD", 0, 0, 0, CARD_HASH_MAX, Apply::Reboot),
    ParamDef::f32("LRN_KF", 0, 0.0, 0.0, 1.0e-4, Apply::Reboot),
    knot_pair("LRN_M0_P0"),
    knot_pair("LRN_M0_P1"),
    knot_pair("LRN_M0_P2"),
    knot_pair("LRN_M0_P3"),
    knot_pair("LRN_M0_P4"),
    knot_pair("LRN_M0_P5"),
    knot_pair("LRN_M0_P6"),
    knot_pair("LRN_M0_P7"),
    knot_pair("LRN_M0_P8"),
    knot_pair("LRN_M1_P0"),
    knot_pair("LRN_M1_P1"),
    knot_pair("LRN_M1_P2"),
    knot_pair("LRN_M1_P3"),
    knot_pair("LRN_M1_P4"),
    knot_pair("LRN_M1_P5"),
    knot_pair("LRN_M1_P6"),
    knot_pair("LRN_M1_P7"),
    knot_pair("LRN_M1_P8"),
    knot_pair("LRN_M2_P0"),
    knot_pair("LRN_M2_P1"),
    knot_pair("LRN_M2_P2"),
    knot_pair("LRN_M2_P3"),
    knot_pair("LRN_M2_P4"),
    knot_pair("LRN_M2_P5"),
    knot_pair("LRN_M2_P6"),
    knot_pair("LRN_M2_P7"),
    knot_pair("LRN_M2_P8"),
    knot_pair("LRN_M3_P0"),
    knot_pair("LRN_M3_P1"),
    knot_pair("LRN_M3_P2"),
    knot_pair("LRN_M3_P3"),
    knot_pair("LRN_M3_P4"),
    knot_pair("LRN_M3_P5"),
    knot_pair("LRN_M3_P6"),
    knot_pair("LRN_M3_P7"),
    knot_pair("LRN_M3_P8"),
];

const fn knot_pair(name: &'static str) -> ParamDef {
    ParamDef::i32(name, 0, 0, i32::MIN, i32::MAX, Apply::Reboot)
}

pub fn saved<const N: usize>(p: &Params<N>) -> Saved {
    let get = |i: usize| u16::try_from(AT + i).ok().and_then(|i| p.get(i));
    let int = |i: usize| match get(i) {
        Some(ParamValue::I32(v)) => v,
        _ => 0,
    };
    Saved {
        version: int(0),
        card: int(1),
        kf_n_per_rads2: match get(2) {
            Some(ParamValue::F32(v)) => v,
            _ => 0.0,
        },
        pairs: core::array::from_fn(|m| core::array::from_fn(|j| int(META + m * PAIRS + j))),
    }
}

pub fn put<const N: usize>(p: &mut Params<N>, s: &Saved) -> Result<(), &'static str> {
    let values = [ParamValue::I32(s.version), ParamValue::I32(s.card), ParamValue::F32(s.kf_n_per_rads2)];
    let knots = s.pairs.iter().flatten().map(|&v| ParamValue::I32(v));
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
        assert_eq!(crate::TABLE[crate::COUNT - 1 - crate::hover::COUNT].name, "LRN_M3_P8");
        for m in 0..4 {
            for j in 0..PAIRS {
                assert_eq!(TABLE[3 + m * PAIRS + j].name, std::format!("LRN_M{m}_P{j}"));
            }
        }
        assert_eq!(crate::COUNT, 164);
    }

    #[test]
    fn put_and_saved_round_trip_and_defaults_are_nothing_saved() {
        let mut p = Params::<{ crate::COUNT }>::new(&crate::TABLE).unwrap();
        assert_eq!(saved(&p), Saved::NONE);
        let mut s = Saved { version: learn_store::VERSION, card: learn_store::card_hash(), kf_n_per_rads2: 3.93e-6, ..Saved::NONE };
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
    }

    #[test]
    fn every_learner_parameter_is_reboot_device_0_and_defaults_to_nothing_saved() {
        for def in &TABLE {
            assert_eq!((def.apply, def.device), (Apply::Reboot, 0), "{}", def.name);
            assert!(matches!(def.default, ParamValue::I32(0) | ParamValue::F32(0.0)), "{}", def.name);
        }
    }

    #[test]
    fn put_refuses_an_out_of_range_value_with_its_name_and_the_store_keeps_what_came_before_it() {
        let mut p = Params::<{ crate::COUNT }>::new(&crate::TABLE).unwrap();
        let bad = Saved { version: learn_store::VERSION, card: 1 << 24, ..Saved::NONE };
        assert_eq!(put(&mut p, &bad), Err("LRN_CARD"));
        assert_eq!(saved(&p).version, learn_store::VERSION);
        assert_eq!(saved(&p).card, 0);
    }

    #[test]
    fn a_stored_value_of_the_wrong_type_reads_as_0() {
        use std::boxed::Box;
        use std::format;
        use std::vec::Vec;
        let defs = |float: bool| -> &'static [ParamDef] {
            let defs: Vec<ParamDef> = (0..crate::COUNT)
                .map(|i| {
                    let name: &'static str = Box::leak(format!("W{i}").into_boxed_str());
                    if float { ParamDef::f32(name, 0, 0.5, 0.0, 1.0, Apply::Reboot) } else { ParamDef::i32(name, 0, 7, 0, 9, Apply::Reboot) }
                })
                .collect();
            Box::leak(defs.into_boxed_slice())
        };
        let floats = saved(&Params::<{ crate::COUNT }>::new(defs(true)).unwrap());
        assert_eq!((floats.version, floats.card, floats.kf_n_per_rads2, floats.pairs), (0, 0, 0.5, [[0; PAIRS]; MOTORS]));
        let ints = saved(&Params::<{ crate::COUNT }>::new(defs(false)).unwrap());
        assert_eq!((ints.version, ints.card, ints.kf_n_per_rads2), (7, 7, 0.0));
    }
}
