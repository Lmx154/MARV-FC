#![cfg(feature = "lab")]

use core::cell::Cell;
use core::sync::atomic::{AtomicU32, Ordering};

use fw_core::xcore::{Seqlock, TripleBuffer};
use fw_flight::gnc::{Controller, NavState, Saturation, Setpoint, Valid};
use fw_flight::hover_ref::Settings;
use fw_flight::lab::ctl::{CtlContract, TorqueLaw};
use fw_flight::lab::link::{
    AGE_BIN_US, AGE_BINS, Core1Link, LabState, LinkStats, PLAN_AGE_MAX_US, Plan, PlanGate, RESUME_PLANS, SLICE_CAP_US,
    SOLVE_PERIOD_US, STATE_EVERY_STEPS, SyntheticLoad, age_us,
};
use fw_flight::lab::lqi::Lqi;
use fw_flight::lab::plan_echo::PlanEcho;
use fw_flight::tuning::Tuning;

const FLIGHT_RS: &str = include_str!("../../../src/flight.rs");
const LINK_RS: &str = include_str!("../src/lab/link.rs");

fn plan(seq: u32, t_src_us: u64) -> Plan {
    Plan {
        seq,
        state_seq: seq,
        t_src_us,
        torque_nm: [0.0; 3],
    }
}

fn gate() -> PlanGate {
    PlanGate::new(PLAN_AGE_MAX_US)
}

fn engaged_gate(now_us: u64) -> (PlanGate, u32) {
    let mut g = gate();
    for seq in 1..=RESUME_PLANS {
        g.offer(&plan(seq, now_us), 0);
    }
    assert!(g.engaged());
    (g, RESUME_PLANS)
}

#[test]
fn the_limits_are_two_solve_periods_and_three_plans() {
    assert_eq!(SOLVE_PERIOD_US, 20_000);
    assert_eq!(PLAN_AGE_MAX_US, 2 * SOLVE_PERIOD_US);
    assert_eq!(RESUME_PLANS, 3);
    assert_eq!(SLICE_CAP_US, 200);
    assert!((8..=16).contains(&STATE_EVERY_STEPS));
}

#[test]
fn a_gate_engages_on_the_third_fresh_plan_and_not_before() {
    let mut g = gate();
    let t = 5_000_000;
    assert!(!g.step(t));
    g.offer(&plan(1, t), 1_000);
    assert!(!g.step(t));
    g.offer(&plan(2, t), PLAN_AGE_MAX_US);
    assert!(!g.step(t));
    g.offer(&plan(3, t), 0);
    assert!(g.step(t));
    assert_eq!((g.fresh(), g.refused(), g.fallbacks()), (3, 0, 0));
}

#[test]
fn a_plan_older_than_two_solve_periods_at_arrival_is_refused_and_falls_back() {
    let t = 5_000_000;
    let (mut g, seq) = engaged_gate(t);
    g.offer(&plan(seq + 1, t - u64::from(PLAN_AGE_MAX_US) - 1), PLAN_AGE_MAX_US + 1);
    assert!(!g.engaged());
    assert!(!g.step(t));
    assert_eq!((g.fresh(), g.refused(), g.fallbacks()), (3, 1, 1));
}

#[test]
fn a_plan_in_use_that_ages_past_two_solve_periods_falls_back_once_and_resumes_after_three_fresh_plans() {
    let t = 5_000_000;
    let (mut g, seq) = engaged_gate(t);
    assert!(g.step(t + u64::from(PLAN_AGE_MAX_US)));
    assert!(!g.step(t + u64::from(PLAN_AGE_MAX_US) + 1));
    assert!(!g.step(t + 10 * u64::from(PLAN_AGE_MAX_US)));
    assert_eq!((g.refused(), g.fallbacks()), (0, 1));
    let t2 = t + 20 * u64::from(PLAN_AGE_MAX_US);
    for k in 1..=RESUME_PLANS {
        assert!(!g.engaged(), "plan {k}");
        g.offer(&plan(seq + k, t2), 0);
        g.step(t2);
    }
    assert!(g.engaged());
    assert_eq!((g.fresh(), g.refused(), g.fallbacks()), (2 * RESUME_PLANS, 0, 1));
}

#[test]
fn a_poisoned_plan_is_refused_counted_and_not_latched() {
    let t = 5_000_000;
    for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        let (mut g, seq) = engaged_gate(t);
        let mut p = plan(seq + 1, t);
        p.torque_nm[1] = bad;
        g.offer(&p, 0);
        assert!(!g.step(t));
        assert_eq!((g.refused(), g.fallbacks()), (1, 1));
        for k in 2..=RESUME_PLANS + 1 {
            g.offer(&plan(seq + k, t), 0);
        }
        assert!(g.step(t));
        assert_eq!((g.fresh(), g.refused(), g.fallbacks()), (2 * RESUME_PLANS, 1, 1));
    }
}

#[test]
fn a_sequence_that_goes_backwards_or_repeats_is_refused_and_the_gate_resumes_from_the_new_sequence() {
    let t = 5_000_000;
    for back in [0u32, 1, 2, (1 << 31) - 1] {
        let (mut g, seq) = engaged_gate(t);
        let low = seq.wrapping_sub(back);
        g.offer(&plan(low, t), 0);
        assert!(!g.step(t), "back {back}");
        assert_eq!((g.refused(), g.fallbacks()), (1, 1), "back {back}");
        for k in 1..=RESUME_PLANS {
            assert!(!g.engaged());
            g.offer(&plan(low.wrapping_add(k), t), 0);
        }
        assert!(g.step(t), "back {back}");
        assert_eq!(g.refused(), 1);
    }
}

#[test]
fn the_sequence_may_wrap_through_zero() {
    let t = 5_000_000;
    let mut g = gate();
    for seq in [u32::MAX - 1, u32::MAX, 0, 1] {
        g.offer(&plan(seq, t), 0);
    }
    assert!(g.engaged());
    assert_eq!((g.fresh(), g.refused()), (4, 0));
}

#[test]
fn a_plan_from_the_future_is_refused() {
    let t = 5_000_000;
    let (mut g, seq) = engaged_gate(t);
    assert_eq!(age_us(t, t + 1), u32::MAX);
    g.offer(&plan(seq + 1, t + 1), age_us(t, t + 1));
    assert!(!g.engaged());
    assert_eq!(g.refused(), 1);
    let (mut g, _) = engaged_gate(t + 1);
    assert!(!g.step(t));
}

#[test]
fn a_refused_plan_while_resuming_restarts_the_count_of_three() {
    let t = 5_000_000;
    let mut g = gate();
    g.offer(&plan(1, t), 0);
    g.offer(&plan(2, t), 0);
    g.offer(&plan(3, t), PLAN_AGE_MAX_US + 1);
    g.offer(&plan(4, t), 0);
    g.offer(&plan(5, t), 0);
    assert!(!g.engaged());
    assert_eq!(g.fallbacks(), 0);
    g.offer(&plan(6, t), 0);
    assert!(g.engaged());
}

fn all_valid() -> Valid {
    Valid {
        tilt: true,
        heading: true,
        rates: true,
        velocity_ne: true,
        velocity_d: true,
        position_ne: true,
        position_d: true,
    }
}

struct Rng(u32);

impl Rng {
    fn next(&mut self) -> u32 {
        self.0 = self.0.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        self.0
    }

    fn unit(&mut self) -> f32 {
        (self.next() >> 8) as f32 / (1u32 << 24) as f32 * 2.0 - 1.0
    }

    fn quat(&mut self, tilt: f32) -> [f32; 4] {
        let v = [tilt * self.unit(), tilt * self.unit(), 3.0 * self.unit()];
        let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        let half = n / 2.0;
        let s = if n > 0.0 { half.sin() / n } else { 0.0 };
        [half.cos(), s * v[0], s * v[1], s * v[2]]
    }
}

#[test]
fn plan_echo_torque_is_lqis_bit_for_bit_whatever_the_plans() {
    let weight_n = Settings::DEFAULT.ref_n;
    let mut lqi = CtlContract::new(&Tuning::DEFAULT, 800.0, weight_n, Lqi::new());
    let mut echo = CtlContract::new(&Tuning::DEFAULT, 800.0, weight_n, PlanEcho::new());
    let mut r = Rng(0x5eed_1234);
    let mut t_us = 1_000_000u64;
    let mut seq = 0u32;
    let (mut torques, mut engaged_steps, mut dropped_steps) = (0, 0, 0);
    for k in 0..8_000usize {
        t_us += if k % 977 == 500 { 60_000 } else { 1_250 };
        if k % 2_100 == 1_000 {
            lqi.reset();
            echo.reset();
        }
        if k % 16 == 0 {
            let mut p = plan(seq.wrapping_add(1), t_us.saturating_sub(u64::from(r.next() % 15_000)));
            match r.next() % 23 {
                0 => p.torque_nm[0] = f32::NAN,
                1 => p.seq = seq.wrapping_sub(3),
                2 => p.t_src_us = t_us - 45_000,
                _ => p.torque_nm = [r.unit(), r.unit(), r.unit()],
            }
            seq = p.seq;
            echo.set_plan(&p, age_us(t_us, p.t_src_us));
            lqi.set_plan(&p, age_us(t_us, p.t_src_us));
        }
        let nav = NavState {
            t_us,
            attitude_quat: r.quat(0.4),
            rates_rads: [r.unit() * 2.0, r.unit() * 2.0, r.unit()],
            velocity_mps: [0.0; 3],
            position_m: [0.0; 3],
            valid: all_valid(),
            sigma: None,
        };
        let thrust_n = 7.0 + 7.0 * r.unit();
        let sp = if (k / 400) % 2 == 0 {
            Setpoint::Rates {
                rates_rads: [r.unit() * 3.0, r.unit() * 3.0, r.unit()],
                thrust_n,
            }
        } else {
            Setpoint::Attitude {
                attitude_quat: r.quat(0.5),
                heading_rate_rads: r.unit(),
                thrust_n,
            }
        };
        let limited = Saturation {
            roll: r.next() % 5 == 0,
            pitch: r.next() % 5 == 0,
            yaw: r.next() % 4 == 0,
            thrust_low: false,
            thrust_high: false,
        };
        let a = lqi.update(&nav, &sp, &limited);
        let b = echo.update(&nav, &sp, &limited);
        assert_eq!(a.is_ok(), b.is_ok(), "step {k}");
        if let (Ok(a), Ok(b)) = (a, b) {
            assert_eq!(a.torque_nm.map(f32::to_bits), b.torque_nm.map(f32::to_bits), "step {k}");
            assert_eq!(a.thrust_n.to_bits(), b.thrust_n.to_bits(), "step {k}");
            torques += 1;
        }
        assert_eq!(lqi.rate_log().p_nm.map(f32::to_bits), echo.rate_log().p_nm.map(f32::to_bits), "step {k}");
        assert_eq!(echo.law().lqi(), lqi.law(), "step {k}");
        if echo.law().gate().engaged() {
            engaged_steps += 1;
        } else {
            dropped_steps += 1;
        }
    }
    let g = echo.law().gate();
    assert_eq!((lqi.fallbacks(), echo.fallbacks()), (0, 0));
    assert!(torques > 7_000 && engaged_steps > 1_000 && dropped_steps > 1_000, "{torques} {engaged_steps} {dropped_steps}");
    assert!(g.fresh() > 100 && g.refused() > 20 && g.fallbacks() > 5, "{g:?}");
}

#[test]
fn plan_echo_keeps_its_gate_across_a_reset() {
    let mut law = PlanEcho::new();
    for seq in 1..=RESUME_PLANS {
        law.set_plan(&plan(seq, 1_000), 0);
    }
    law.reset();
    assert!(law.gate().engaged());
    assert_eq!(*law.lqi(), Lqi::new());
}

fn now_from(clock: &Cell<u64>, step_us: u64) -> impl FnMut() -> u64 + '_ {
    move || {
        clock.set(clock.get() + step_us);
        clock.get()
    }
}

#[test]
fn a_synthetic_load_runs_in_slices_none_longer_than_its_slice_plus_one_clock_step() {
    for (total_us, slice_us, step_us) in [(5_000, 160, 1), (5_000, 200, 1), (5_000, 160, 7), (1_000, 1_000, 3), (3, 0, 1), (0, 160, 1)] {
        let clock = Cell::new(1_000_000u64);
        let mut load = SyntheticLoad::new(total_us, slice_us);
        let cap = slice_us.clamp(1, SLICE_CAP_US);
        assert_eq!(load.slice_us(), cap);
        let (mut slices, mut spent_us) = (0u32, 0u32);
        while !load.done() {
            let t0 = clock.get();
            let s = load.slice(now_from(&clock, step_us));
            assert!(s >= 1 && u64::from(s) <= clock.get() - t0, "{total_us} {slice_us} {step_us}: {s}");
            assert!(s < cap + u32::try_from(step_us).unwrap(), "{total_us} {slice_us} {step_us}: slice {s} us, cap {cap} us");
            spent_us += s;
            slices += 1;
            assert!(slices <= total_us, "the load does not end");
        }
        assert!(spent_us >= total_us);
        if step_us == 1 {
            assert_eq!(slices, total_us.div_ceil(cap), "{total_us} {slice_us}");
            assert_eq!(spent_us, total_us);
        }
    }
}

#[test]
fn a_slice_never_asks_for_more_than_the_200_us_cap() {
    let clock = Cell::new(0u64);
    let mut load = SyntheticLoad::new(u32::MAX, u32::MAX);
    for _ in 0..100 {
        assert_eq!(load.slice(now_from(&clock, 1)), SLICE_CAP_US);
    }
    assert!(!load.done());
}

#[test]
fn the_age_statistics_give_the_99th_percentile_bin_edge_and_the_largest_age() {
    let stats = LinkStats::new();
    assert_eq!(stats.age_p99_us(), None);
    for _ in 0..990 {
        stats.note_age(4_500);
    }
    for _ in 0..10 {
        stats.note_age(37_200);
    }
    assert_eq!(stats.age_samples(), 1_000);
    assert_eq!(stats.age_p99_us(), Some(5 * AGE_BIN_US));
    assert_eq!(stats.age_max_us(), 37_200);
    stats.note_age(37_200);
    assert_eq!(stats.age_p99_us(), Some(38 * AGE_BIN_US));
    let over = LinkStats::new();
    over.note_age(u32::MAX);
    over.note_age(AGE_BINS as u32 * AGE_BIN_US);
    assert_eq!(over.age_p99_us(), Some(u32::MAX));
}

#[test]
fn core1_link_reads_a_plan_only_when_its_sequence_changed_and_publishes_the_state_every_few_steps() {
    let state = Seqlock::new(LabState::NONE);
    let plans = TripleBuffer::new(Plan::NONE);
    let plan_seq = AtomicU32::new(0);
    let stats = LinkStats::new();
    let mut writer = plans.take_writer().unwrap();
    let mut link = Core1Link::new(state.take_writer().unwrap(), plans.take_reader().unwrap(), &plan_seq, &stats);
    let g = gate();
    let nav = |t_us| NavState {
        t_us,
        attitude_quat: [0.5, 0.5, 0.5, 0.5],
        rates_rads: [0.1, -0.2, 0.3],
        velocity_mps: [0.0; 3],
        position_m: [0.0; 3],
        valid: all_valid(),
        sigma: None,
    };
    assert_eq!(link.take_plan(1_000_000), None);
    assert_eq!(stats.age_samples(), 0);
    for step in 1..STATE_EVERY_STEPS {
        link.end_step(&nav(1_000_000 + u64::from(step)), [1.0, 0.0, 0.0, 0.0], [0.0; 3], &g);
        assert_eq!(state.read().seq, 0);
    }
    link.end_step(&nav(1_000_008), [0.0, 1.0, 0.0, 0.0], [0.25, 0.5, 0.75], &g);
    let s = state.read();
    assert_eq!(
        s,
        LabState {
            seq: STATE_EVERY_STEPS,
            t_us: 1_000_008,
            attitude_quat: [0.5, 0.5, 0.5, 0.5],
            rates_rads: [0.1, -0.2, 0.3],
            attitude_sp_quat: [0.0, 1.0, 0.0, 0.0],
            law_any: [0.25, 0.5, 0.75],
        }
    );
    writer.write(plan(1, s.t_us));
    assert_eq!(link.take_plan(1_003_008), None, "a plan written without its sequence published is not read");
    plan_seq.store(1, Ordering::Release);
    assert_eq!(link.take_plan(1_003_008), Some((plan(1, s.t_us), 3_000)));
    assert_eq!(link.take_plan(1_004_008), None);
    writer.write(plan(2, 1_004_000));
    writer.write(plan(3, 1_005_000));
    plan_seq.store(3, Ordering::Release);
    assert_eq!(link.take_plan(1_006_000), Some((plan(3, 1_005_000), 1_000)));
    assert_eq!(stats.age_samples(), 3);
    assert_eq!(stats.age_max_us(), 4_000);
    let mut used = gate();
    used.offer(&plan(1, 0), 0);
    link.end_step(&nav(1_006_001), [1.0, 0.0, 0.0, 0.0], [0.0; 3], &used);
    assert_eq!((stats.fresh(), stats.refused(), stats.fallbacks()), (1, 0, 0));
}

fn blocks_naming(source: &str, name: &str) -> Vec<String> {
    let mut out = Vec::new();
    let lines: Vec<&str> = source.lines().collect();
    let mut i = 0;
    while i < lines.len() {
        let head = lines[i].trim_start();
        if (head.starts_with("pub struct ") || head.starts_with("impl ")) && head.contains(name) {
            let mut depth = 0i32;
            let mut opened = false;
            let mut text = String::new();
            while i < lines.len() {
                text.push_str(lines[i]);
                text.push('\n');
                for c in lines[i].chars() {
                    match c {
                        '{' | '(' => {
                            depth += 1;
                            opened = true;
                        }
                        '}' | ')' => depth -= 1,
                        _ => {}
                    }
                }
                i += 1;
                if opened && depth == 0 {
                    break;
                }
            }
            out.push(text);
        } else {
            i += 1;
        }
    }
    out
}

fn core1_waits(flight_rs: &str, link_rs: &str) -> Vec<String> {
    let mut bad = Vec::new();
    let blocks = blocks_naming(flight_rs, "LabController");
    if blocks.len() < 2 || !blocks.iter().any(|b| b.contains("take_plan(") && b.contains("end_step(")) {
        bad.push(format!("src/flight.rs: {} LabController blocks found, the one calling take_plan and end_step missing", blocks.len()));
    }
    for b in &blocks {
        if b.contains("read(") || b.contains("Seqlock") || b.contains("lab_link::STATE") {
            bad.push(format!("src/flight.rs: a LabController block reads a cell itself: {}", b.lines().next().unwrap_or("")));
        }
    }
    for token in ["try_read", "read_once", "Seqlock<", "Seqlock::", "&Seqlock"] {
        if link_rs.contains(token) {
            bad.push(format!("crates/fw-flight/src/lab/link.rs: names {token}"));
        }
    }
    let reads = link_rs.matches(".read(").count();
    let triple = link_rs.matches("self.plan.read(").count();
    if reads != triple || triple == 0 {
        bad.push(format!("crates/fw-flight/src/lab/link.rs: {reads} .read( calls, {triple} of them the plan TripleReader's"));
    }
    bad
}

#[test]
fn core1_never_waits_on_core0_the_lab_controller_and_its_link_read_no_seqlock() {
    assert_eq!(core1_waits(FLIGHT_RS, LINK_RS), Vec::<String>::new());
    let seqlock_read = FLIGHT_RS.replacen("if let Some((plan, age_us)) = self.1.take_plan(", "let _ = crate::lab_link::STATE.try_read(4);\n        if let Some((plan, age_us)) = self.1.take_plan(", 1);
    assert_ne!(seqlock_read, FLIGHT_RS);
    assert_eq!(core1_waits(&seqlock_read, LINK_RS).len(), 1);
    let link_spin = LINK_RS.replacen("let (plan, _) = self.plan.read();", "let (plan, _) = self.plan.read();\n            let _ = self.cell.read();", 1);
    assert_ne!(link_spin, LINK_RS);
    assert_eq!(core1_waits(FLIGHT_RS, &link_spin).len(), 1);
    let link_try = LINK_RS.replacen("pub struct Core1Link<'a> {", "pub struct Core1Link<'a> {\n    cell: &'a Seqlock<LabState>,", 1);
    assert_ne!(link_try, LINK_RS);
    assert_eq!(core1_waits(FLIGHT_RS, &link_try).len(), 1);
    let renamed = FLIGHT_RS.replace("LabController", "LabCtl");
    assert_eq!(core1_waits(&renamed, LINK_RS).len(), 1);
}
