use core::sync::atomic::{AtomicBool, AtomicU32, Ordering::SeqCst};

pub struct Handshake {
    armed: AtomicBool,
    save_intent: AtomicBool,
    permit: AtomicBool,
    arms: AtomicU32,
}

impl Handshake {
    pub const fn new() -> Self {
        Self {
            armed: AtomicBool::new(false),
            save_intent: AtomicBool::new(false),
            permit: AtomicBool::new(false),
            arms: AtomicU32::new(0),
        }
    }

    pub fn announce_save(&self) {
        self.save_intent.store(true, SeqCst);
    }

    pub fn confirm_save(&self) -> bool {
        if self.armed.load(SeqCst) {
            self.save_intent.store(false, SeqCst);
            false
        } else {
            true
        }
    }

    pub fn begin_save(&self) -> bool {
        self.announce_save();
        self.confirm_save()
    }

    pub fn end_save(&self) {
        self.save_intent.store(false, SeqCst);
    }

    pub fn announce_arm(&self) {
        self.armed.store(true, SeqCst);
    }

    pub fn confirm_arm(&self) -> bool {
        if self.save_intent.load(SeqCst) || !self.permit.load(SeqCst) {
            self.armed.store(false, SeqCst);
            false
        } else {
            self.arms.fetch_add(1, SeqCst);
            true
        }
    }

    pub fn arms(&self) -> u32 {
        self.arms.load(SeqCst)
    }

    pub fn try_arm(&self) -> bool {
        self.announce_arm();
        self.confirm_arm()
    }

    pub fn disarm(&self) {
        self.armed.store(false, SeqCst);
    }

    pub fn armed(&self) -> bool {
        self.armed.load(SeqCst)
    }

    pub fn set_permit(&self, permit: bool) {
        self.permit.store(permit, SeqCst);
    }

    pub fn permitted(&self) -> bool {
        self.permit.load(SeqCst)
    }
}

impl Default for Handshake {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::sync::atomic::AtomicU32;
    use std::thread;
    use std::vec::Vec;

    #[derive(Clone, Copy, Debug)]
    enum Step {
        ArmStore,
        ArmDecide,
        SaveStore,
        SaveDecide,
        PermitClear,
        AdmitDecide,
        TickRead,
        TickStore,
    }
    use Step::{
        AdmitDecide, ArmDecide, ArmStore, PermitClear, SaveDecide, SaveStore, TickRead, TickStore,
    };

    const ORDERS: [[Step; 4]; 6] = [
        [ArmStore, ArmDecide, SaveStore, SaveDecide],
        [ArmStore, SaveStore, ArmDecide, SaveDecide],
        [ArmStore, SaveStore, SaveDecide, ArmDecide],
        [SaveStore, ArmStore, ArmDecide, SaveDecide],
        [SaveStore, ArmStore, SaveDecide, ArmDecide],
        [SaveStore, SaveDecide, ArmStore, ArmDecide],
    ];

    const GATE: [&[Step]; 2] = [&[ArmStore], &[ArmDecide]];
    const ADMIT: [&[Step]; 2] = [&[PermitClear], &[AdmitDecide]];
    const TICK: &[&[Step]] = &[&[TickRead, TickStore]];

    fn merges(tick: &[&'static [Step]]) -> Vec<Vec<Step>> {
        fn go(left: [usize; 3], actors: &mut Vec<usize>, all: &mut Vec<Vec<usize>>) {
            if left == [0; 3] {
                all.push(actors.clone());
            }
            for actor in 0..3 {
                if left[actor] > 0 {
                    let mut l = left;
                    l[actor] -= 1;
                    actors.push(actor);
                    go(l, actors, all);
                    actors.pop();
                }
            }
        }
        let mut all = Vec::new();
        go(
            [GATE.len(), ADMIT.len(), tick.len()],
            &mut Vec::new(),
            &mut all,
        );
        all.into_iter()
            .filter_map(|actors| {
                let mut next = [0usize; 3];
                let mut steps = Vec::new();
                for actor in actors {
                    if actor == 2 && next[1] == 1 {
                        return None;
                    }
                    let atom = match actor {
                        0 => GATE[next[0]],
                        1 => ADMIT[next[1]],
                        _ => tick[next[2]],
                    };
                    next[actor] += 1;
                    steps.extend_from_slice(atom);
                }
                Some(steps)
            })
            .collect()
    }

    #[test]
    fn all_six_interleavings_never_both_win() {
        let mut outcomes = Vec::new();
        for order in ORDERS {
            let hs = Handshake::new();
            hs.set_permit(true);
            let (mut armed, mut saving) = (false, false);
            for step in order {
                match step {
                    ArmStore => hs.announce_arm(),
                    ArmDecide => armed = hs.confirm_arm(),
                    SaveStore => hs.announce_save(),
                    SaveDecide => saving = hs.confirm_save(),
                    PermitClear | AdmitDecide | TickRead | TickStore => unreachable!(),
                }
            }
            assert!(!(armed && saving), "{order:?}");
            assert_eq!(hs.armed(), armed, "{order:?}");
            assert_eq!(hs.save_intent.load(SeqCst), saving, "{order:?}");
            outcomes.push((armed, saving));
        }
        std::println!("handshake interleavings (armed, saving): {outcomes:?}");

        let orders = merges(TICK);
        let mut outcomes = Vec::new();
        for order in &orders {
            let hs = Handshake::new();
            hs.set_permit(true);
            let (mut armed, mut action, mut seen) = (false, false, false);
            for step in order {
                match step {
                    ArmStore => hs.announce_arm(),
                    ArmDecide => armed = hs.confirm_arm(),
                    PermitClear => hs.set_permit(false),
                    AdmitDecide => action = !hs.armed(),
                    TickRead => seen = action,
                    TickStore => hs.set_permit(!seen),
                    SaveStore | SaveDecide => unreachable!(),
                }
            }
            assert!(!(armed && action), "armed during an action: {order:?}");
            assert_eq!(hs.armed(), armed, "{order:?}");
            outcomes.push((armed, action));
        }
        std::println!(
            "pre-arm interleavings: {} orders, (armed, action): {outcomes:?}",
            orders.len()
        );
    }

    #[test]
    fn a_new_handshake_has_no_permit_and_arming_needs_it() {
        let hs = Handshake::new();
        assert!(!hs.armed());
        assert!(!hs.permitted());
        assert!(!hs.save_intent.load(SeqCst));
        assert!(!hs.try_arm());
        assert!(!hs.armed(), "ARMED withdrawn");
        hs.set_permit(true);
        assert!(hs.try_arm());
        assert!(hs.armed());
    }

    #[test]
    fn clearing_the_permit_while_armed_changes_nothing_until_the_next_arm() {
        let hs = Handshake::new();
        hs.set_permit(true);
        assert!(hs.try_arm());
        hs.set_permit(false);
        assert!(hs.armed());
        assert!(!hs.confirm_save(), "armed: no save");
        hs.disarm();
        assert!(!hs.try_arm(), "no permit: no arm");
    }

    #[test]
    fn armed_reads_true_between_announce_arm_and_a_confirm_arm_that_backs_out() {
        let hs = Handshake::new();
        hs.set_permit(true);
        hs.announce_save();
        hs.announce_arm();
        assert!(hs.armed());
        assert!(!hs.confirm_arm());
        assert!(!hs.armed());
    }

    #[test]
    fn a_save_is_refused_while_armed_with_its_intent_withdrawn_and_end_save_clears_the_intent() {
        let hs = Handshake::new();
        hs.set_permit(true);
        assert!(hs.begin_save());
        assert!(hs.save_intent.load(SeqCst));
        hs.end_save();
        assert!(!hs.save_intent.load(SeqCst));
        assert!(hs.try_arm());
        assert!(!hs.begin_save());
        assert!(!hs.save_intent.load(SeqCst));
        assert!(hs.armed());
    }

    #[test]
    fn negative_control_load_before_store_both_win() {
        let hs = Handshake::new();
        let arm_saw_intent = hs.save_intent.load(SeqCst);
        let save_saw_armed = hs.armed.load(SeqCst);
        hs.armed.store(true, SeqCst);
        hs.save_intent.store(true, SeqCst);
        let (armed, saving) = (!arm_saw_intent, !save_saw_armed);
        assert!(armed && saving);
    }

    #[test]
    fn two_threads_never_both_win() {
        const ROUNDS: u32 = 1_000_000;
        let hs = Handshake::new();
        hs.set_permit(true);
        let go = AtomicU32::new(0);
        let arm_done = AtomicU32::new(0);
        let save_done = AtomicU32::new(0);
        let arm_won = AtomicBool::new(false);
        let save_won = AtomicBool::new(false);
        let side = |done: &AtomicU32, won: &AtomicBool, attempt: &dyn Fn() -> bool| {
            for round in 1..=ROUNDS {
                while go.load(SeqCst) != round {
                    core::hint::spin_loop();
                }
                won.store(attempt(), SeqCst);
                done.store(round, SeqCst);
            }
        };
        let (mut armed_only, mut saved_only, mut neither) = (0u32, 0u32, 0u32);
        thread::scope(|s| {
            s.spawn(|| side(&arm_done, &arm_won, &|| hs.try_arm()));
            s.spawn(|| side(&save_done, &save_won, &|| hs.begin_save()));
            for round in 1..=ROUNDS {
                hs.disarm();
                hs.end_save();
                go.store(round, SeqCst);
                while arm_done.load(SeqCst) != round || save_done.load(SeqCst) != round {
                    core::hint::spin_loop();
                }
                match (arm_won.load(SeqCst), save_won.load(SeqCst)) {
                    (true, true) => panic!("both won in round {round}"),
                    (true, false) => armed_only += 1,
                    (false, true) => saved_only += 1,
                    (false, false) => neither += 1,
                }
            }
        });
        std::println!(
            "handshake two threads: armed only {armed_only}, saved only {saved_only}, neither {neither}"
        );
        assert_eq!(armed_only + saved_only + neither, ROUNDS);
    }
}
