use fw_core::params::{Apply, ParamDef};
use fw_flight::hover_ref::{
    self, LEARN_ALT_HI_M, LEARN_ALT_LO_M, LEARN_HI_S, LEARN_LO_S, MAX_HI_N, MAX_LO_N, MIN_HI_N, MIN_LO_N, Settings, Source,
    THR_MAX_HI_G, THR_MAX_LO_G,
};
use mavlink_device::ParamValue;

pub const REF_N: &str = "HOV_REF_N";
pub const LEARN: &str = "HOV_LEARN";
pub const MIN_N: &str = "HOV_MIN_N";
pub const MAX_N: &str = "HOV_MAX_N";
pub const LRN_S: &str = "HOV_LRN_S";
pub const LRN_ALT_M: &str = "HOV_LRN_ALT_M";
pub const THR_MAX_G: &str = "PILOT_THR_MAX_G";
pub const REF_SRC: &str = "HOV_REF_SRC";
pub const REF_CARD: &str = "HOV_REF_CARD";

pub const COUNT: usize = 9;

pub const AT: usize = crate::imu::STAMP_AT - COUNT;

pub const K_REF: usize = 0;
const K_LEARN: usize = 1;
const K_MIN: usize = 2;
const K_MAX: usize = 3;
const K_LRN_S: usize = 4;
const K_LRN_ALT: usize = 5;
const K_THR_MAX: usize = 6;
const K_SRC: usize = 7;
const K_CARD: usize = 8;

const CARD_HASH_MAX: i32 = 0x00FF_FFFF;

pub type Values = [Option<ParamValue>; COUNT];

pub static TABLE: [ParamDef; COUNT] = [
    ParamDef::f32(REF_N, 0, Settings::DEFAULT.ref_n, MIN_LO_N, MAX_HI_N, Apply::Live),
    ParamDef::i32(LEARN, 0, 1, 0, 1, Apply::Live),
    ParamDef::f32(MIN_N, 0, Settings::DEFAULT.min_n, MIN_LO_N, MIN_HI_N, Apply::Live),
    ParamDef::f32(MAX_N, 0, Settings::DEFAULT.max_n, MAX_LO_N, MAX_HI_N, Apply::Live),
    ParamDef::f32(LRN_S, 0, Settings::DEFAULT.learn_s, LEARN_LO_S, LEARN_HI_S, Apply::Live),
    ParamDef::f32(LRN_ALT_M, 0, Settings::DEFAULT.learn_alt_m, LEARN_ALT_LO_M, LEARN_ALT_HI_M, Apply::Live),
    ParamDef::f32(THR_MAX_G, 0, Settings::DEFAULT.pilot_thrust_max_g, THR_MAX_LO_G, THR_MAX_HI_G, Apply::Live),
    ParamDef::i32(REF_SRC, 0, Source::Default as i32, Source::Default as i32, Source::Seed as i32, Apply::Live),
    ParamDef::i32(REF_CARD, 0, 0, 0, CARD_HASH_MAX, Apply::Live),
];

fn read(values: &Values, proposed: Option<(usize, ParamValue)>) -> (Settings, bool) {
    let value = |k: usize| match proposed {
        Some((p, v)) if p == k => Some(v),
        _ => values.get(k).copied().flatten(),
    };
    let f = |k: usize| match value(k) {
        Some(ParamValue::F32(v)) => v,
        _ => f32::NAN,
    };
    let i = |k: usize| match value(k) {
        Some(ParamValue::I32(v)) => v,
        _ => 0,
    };
    let ref_n = f(K_REF);
    let default = ref_n.to_bits() == Settings::DEFAULT.ref_n.to_bits();
    let s = Settings {
        ref_n,
        source: if default { Source::Default } else { Source::of(i(K_SRC)) },
        learn: i(K_LEARN) != 0,
        min_n: f(K_MIN),
        max_n: f(K_MAX),
        learn_s: f(K_LRN_S),
        learn_alt_m: f(K_LRN_ALT),
        pilot_thrust_max_g: f(K_THR_MAX),
    };
    (s, default || i(K_CARD) == hover_ref::card_hash())
}

pub fn settings(values: &Values) -> (Settings, Option<&'static str>) {
    let (s, card_ok) = read(values, None);
    if !card_ok {
        let d = Settings { ref_n: Settings::DEFAULT.ref_n, source: Source::Default, ..s };
        if d.accepted() {
            return (d, Some("stored for another allocator card, the default reference"));
        }
    }
    if s.accepted() {
        (s, None)
    } else {
        (Settings { learn: s.learn, ..Settings::DEFAULT }, Some("the stored set is refused, the default reference and bounds"))
    }
}

pub fn admit(values: &Values, k: usize, value: ParamValue, armed: bool) -> Result<(), &'static str> {
    if k >= COUNT {
        return Ok(());
    }
    if armed {
        return Err("armed, the old value is kept");
    }
    if k == K_SRC || k == K_CARD {
        return Err("set by the firmware");
    }
    let (s, card_ok) = read(values, Some((k, value)));
    let s = if k != K_REF && !card_ok { Settings { ref_n: Settings::DEFAULT.ref_n, ..s } } else { s };
    if s.accepted() {
        Ok(())
    } else {
        Err("needs HOV_MIN_N <= HOV_REF_N <= HOV_MAX_N")
    }
}

pub fn written_by_station(ref_n: f32) -> [(usize, ParamValue); 2] {
    let default = ref_n.to_bits() == Settings::DEFAULT.ref_n.to_bits();
    let source = if default { Source::Default } else { Source::Seed };
    [(K_SRC, ParamValue::I32(source as i32)), (K_CARD, ParamValue::I32(hover_ref::card_hash()))]
}

pub fn adopted(new_n: f32) -> [(usize, ParamValue); 3] {
    [
        (K_REF, ParamValue::F32(new_n)),
        (K_SRC, ParamValue::I32(Source::Learned as i32)),
        (K_CARD, ParamValue::I32(hover_ref::card_hash())),
    ]
}

pub fn save_due(pending: bool, armed: bool, busy: bool) -> bool {
    pending && !armed && !busy
}

pub fn counts_as_try(why: &str) -> bool {
    why != "armed"
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use fw_core::params::Params;
    use mavlink_device::{ParamError, ParamStore};

    type P = Params<{ crate::COUNT }>;

    fn store() -> P {
        P::new(&crate::TABLE).unwrap()
    }

    fn values(p: &P) -> Values {
        core::array::from_fn(|k| p.get(u16::try_from(AT + k).unwrap()))
    }

    fn put(p: &mut P, writes: &[(usize, ParamValue)]) {
        for &(k, v) in writes {
            p.set(u16::try_from(AT + k).unwrap(), v).unwrap();
        }
    }

    fn set(p: &mut P, k: usize, v: ParamValue, armed: bool) -> Result<(), &'static str> {
        admit(&values(p), k, v, armed)?;
        p.set(u16::try_from(AT + k).unwrap(), v).map(|_| ()).map_err(|_| "range")?;
        if k == K_REF
            && let ParamValue::F32(n) = v
        {
            put(p, &written_by_station(n));
        }
        Ok(())
    }

    #[test]
    fn the_table_is_last_before_the_edge_stamp_its_indices_are_its_names_and_its_defaults_are_the_card_weight_with_learning_on() {
        assert_eq!(crate::TABLE[AT].name, REF_N);
        assert_eq!(crate::TABLE[crate::imu::STAMP_AT - 1].name, REF_CARD);
        assert_eq!(crate::COUNT, 129);
        assert_eq!(crate::TABLE[crate::batt::FS_AT].name, crate::batt::CELLS);
        assert_eq!(crate::TABLE[crate::mag::CAL_OFFSET].name, crate::mag::CAL_TABLE[0].name);
        let names = [(K_REF, REF_N), (K_LEARN, LEARN), (K_MIN, MIN_N), (K_MAX, MAX_N), (K_LRN_S, LRN_S), (K_LRN_ALT, LRN_ALT_M), (K_THR_MAX, THR_MAX_G), (K_SRC, REF_SRC), (K_CARD, REF_CARD)];
        for (k, name) in names {
            assert_eq!(TABLE[k].name, name);
        }
        let (s, why) = settings(&values(&store()));
        assert_eq!(why, None);
        assert_eq!(s, Settings { learn: true, ..Settings::DEFAULT });
        assert_eq!(s.weight_ref_n().to_bits(), Settings::DEFAULT.ref_n.to_bits());
        for def in &TABLE {
            assert_eq!((def.apply, def.device), (Apply::Live, 0), "{}", def.name);
        }
    }

    #[test]
    fn hard_ranges_are_the_parameter_ranges() {
        let mut p = store();
        for (k, lo, hi) in [
            (K_REF, 2.7_f32, 27.0_f32),
            (K_MIN, 2.7, 9.0),
            (K_MAX, 9.0, 27.0),
            (K_LRN_S, 5.0, 30.0),
            (K_LRN_ALT, 1.0, 50.0),
            (K_THR_MAX, 1.5, 4.0),
        ] {
            let i = u16::try_from(AT + k).unwrap();
            for bad in [f32::from_bits(lo.to_bits() - 1), f32::from_bits(hi.to_bits() + 1), f32::NAN, f32::INFINITY] {
                assert_eq!(p.set(i, ParamValue::F32(bad)), Err(ParamError::OutOfRange), "{} = {bad}", TABLE[k].name);
            }
        }
        assert_eq!(p.set(u16::try_from(AT + K_LEARN).unwrap(), ParamValue::I32(2)), Err(ParamError::OutOfRange));
    }

    #[test]
    fn i2_bad_combinations_and_armed_changes_are_refused_and_the_old_value_kept() {
        let mut p = store();
        assert_eq!(set(&mut p, K_REF, ParamValue::F32(10.5), false), Ok(()));
        assert_eq!(settings(&values(&p)).0.source, Source::Seed);
        for (k, v) in [
            (K_REF, ParamValue::F32(23.0)),
            (K_REF, ParamValue::F32(4.0)),
            (K_REF, ParamValue::F32(f32::NAN)),
            (K_MAX, ParamValue::F32(10.0)),
            (K_REF, ParamValue::F32(2.7)),
            (K_SRC, ParamValue::I32(1)),
            (K_CARD, ParamValue::I32(5)),
        ] {
            assert!(set(&mut p, k, v, false).is_err(), "{} = {v:?}", TABLE[k].name);
        }
        for (k, v) in [(K_REF, ParamValue::F32(11.0)), (K_LEARN, ParamValue::I32(0)), (K_THR_MAX, ParamValue::F32(3.0))] {
            assert_eq!(set(&mut p, k, v, true), Err("armed, the old value is kept"), "{}", TABLE[k].name);
        }
        let (s, why) = settings(&values(&p));
        assert_eq!(why, None);
        assert_eq!(s, Settings { ref_n: 10.5, source: Source::Seed, learn: true, ..Settings::DEFAULT });
        assert_eq!(admit(&values(&p), COUNT, ParamValue::F32(5.0), true), Ok(()), "other parameters are not this rule's");
        assert_eq!(set(&mut p, K_MAX, ParamValue::F32(10.5), false), Ok(()));
        assert_eq!(set(&mut p, K_REF, ParamValue::F32(Settings::DEFAULT.ref_n), false), Ok(()));
        assert_eq!(settings(&values(&p)).0.source, Source::Default);
        assert_eq!(set(&mut p, K_LEARN, ParamValue::I32(0), false), Ok(()));
        assert!(!settings(&values(&p)).0.learn);
    }

    #[test]
    fn i3_a_value_stored_for_another_allocator_card_falls_back_to_the_default_reference() {
        let mut p = store();
        assert_eq!(set(&mut p, K_REF, ParamValue::F32(13.0), false), Ok(()));
        assert_eq!(settings(&values(&p)).0.weight_ref_n(), 13.0);
        let other = (hover_ref::card_hash() % 0x00FF_FFFF) + 1;
        put(&mut p, &[(K_CARD, ParamValue::I32(other))]);
        let (s, why) = settings(&values(&p));
        assert!(why.is_some());
        assert_eq!(s.source, Source::Default);
        assert_eq!(s.weight_ref_n().to_bits(), Settings::DEFAULT.ref_n.to_bits());
        put(&mut p, &[(K_CARD, ParamValue::I32(0))]);
        assert_eq!(settings(&values(&p)).0.weight_ref_n().to_bits(), Settings::DEFAULT.ref_n.to_bits(), "no hash stored");
    }

    #[test]
    fn an_adoption_writes_the_value_as_learned_for_this_card_and_it_reads_back() {
        let mut p = store();
        put(&mut p, &adopted(9.73));
        let (s, why) = settings(&values(&p));
        assert_eq!(why, None);
        assert_eq!((s.ref_n, s.source), (9.73, Source::Learned));
        assert_eq!(p.non_default().count(), 3);
    }

    #[test]
    fn i7_the_hover_save_waits_for_disarmed_and_an_idle_book_and_an_armed_refusal_is_no_try() {
        assert!(save_due(true, false, false));
        assert!(!save_due(true, true, false), "armed: no flash write");
        assert!(!save_due(true, false, true), "another action holds the book");
        assert!(!save_due(false, false, false));
        assert!(!save_due(true, true, true));
        assert!(!counts_as_try("armed"));
        assert!(counts_as_try("storage busy") && counts_as_try("flight core not answering"));
    }

    #[test]
    fn a_stored_set_the_rules_refuse_falls_back_to_the_default() {
        let mut p = store();
        put(&mut p, &[(K_CARD, ParamValue::I32(hover_ref::card_hash())), (K_REF, ParamValue::F32(25.0))]);
        let (s, why) = settings(&values(&p));
        assert!(why.is_some());
        assert_eq!(s.weight_ref_n().to_bits(), Settings::DEFAULT.ref_n.to_bits());
        assert!(s.learn);
    }
}
