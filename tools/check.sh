#!/usr/bin/env bash
set -u
bin=marv-v2-firmware
cd "$(dirname "$0")/.." || exit 1

usage() {
    cat <<'USAGE'
Usage: tools/check.sh [fast|res|arch] [--negative]
       tools/check.sh query <name> [--refs] [-n N]   tools/query.py on the release ELF already built (no build)
Refuses to run (exit 1) when FW_FLIGHT_LOCK_OFF is set to a non-empty value: that variable turns the flight-critical lock off.
Refuses to run (exit 1) when rustc is not the compiler rust-toolchain.toml pins (tools/toolchain.sh), e.g. under RUSTUP_TOOLCHAIN.
Every gate that needs no hardware, stopping at the first failing step:
  0. docs         CLAUDE.md and README.md are the only tracked Markdown; CLAUDE.md is the one line @README.md; README.md
                  has at most 60 lines and links only to tracked files
  1. comments     tools/comments.py: no comment token in a crate that declares [package.metadata.marv] comment-free; every
                  `// SAFETY: MARV-S-<n>` in a tracked .rs file is a table of tools/safety.toml and every table is used;
                  then tools/units.py: in a crate that declares unit-names, every pub float field, const and static, every
                  pub fn returning a float and every float parameter of a pub fn (destructured, generic or typed by a type
                  alias of a float included) ends in a unit suffix of tools/units.toml, no pub fn returns a tuple holding a
                  float, no float parameter of a pub fn and no float field of a tuple struct or enum variant of a pub type
                  is unnamed, no macro_rules! body and no item-level macro invocation mentions a float, and no float field,
                  const, static, fn result, parameter or typed let ends in _ms, _mss or _ms2; then tools/locked.py: every file
                  of crates/fw-flight/src/flight_critical/ has the hash recorded in crates/fw-flight/flight-critical.lock, no
                  listed file is missing and no .rs file of the folder is unlisted
  2. host-clippy  cargo host-clippy -p fw-core -p fw-flight -p fw-settings -- -D warnings; then cargo host-clippy -p fw-flight
                  --features lab -- -D warnings (the controls lab, crates/fw-flight/src/lab/)
  3. firmware-clippy  cargo clippy --release --bin marv-v2-firmware -- -D warnings; then the examples that must not compile,
                  each failing cargo check --release --example with its error: motor_command_negative E0451 (a motor
                  command built outside the gate), sim_hook_negative E0599 (the simulator's heading override in the board image)
  4. host-test    cargo host-test -p fw-core -p fw-flight -p fw-settings; then cargo host-test -p fw-flight --features restart-bench;
                  then cargo host-test -p fw-flight --features lab (the lab contract's poison test, tests/lab_contract.rs)
  5. deps         tools/deps.py: each crate's [package.metadata.marv] forbidden-deps, against cargo tree (no ELF needed)
  6. build        cargo clean --release -p marv-v2-firmware, then cargo build --release (no features)
  7. gates        tools/gates.sh on that ELF (the gates tools/run.sh applies before flashing); in the full run then
                  tools/review.py, a review list against main, not a gate: which of crates/fw-flight/flight-critical.lock,
                  tools/mem-budget.toml, tools/cores.toml and tools/safety.toml changed, and which tests of main have a changed
                  body or are gone (by package and fn name, the body compared as tokens without comments; `names only` when
                  identifiers alone differ, `renamed` when the same body stands under another name); it fails only on a tool error
  8. sim          full run only, after the review list: when the sibling checkout MARV-sim (next to this repository's root) exists,
                  in it cargo build --release -p marv-sim --locked, then python3 -I tools/m2_suite.py <dir> 8; its stdout, the
                  scenario table, must equal tools/sim-table.txt byte for byte; on a difference the diff (stored first) and
                  `git describe --always --dirty` of MARV-sim are printed and the step fails. MARV-sim builds this tree by path, and
                  its scenarios are not editable from here, so a behaviour change that edited unit tests would hide shows here.
                  With no such directory (CI, a git worktree) the step prints `check: step 8 SKIPPED: no MARV-sim checkout next to
                  this one, the simulator suite was not run` and goes on, and the last line says the suite was SKIPPED.
                  To refresh the table, from the MARV-sim root run the two commands above and write the suite's stdout to
                  tools/sim-table.txt; the table is the owner's to change, like a budget
  9. hil          full run only: cargo clippy --release --bin marv-v2-firmware --features hil -- -D warnings; then
                  cargo build --release --features hil and tools/gates.sh on that ELF with the feature hil, which makes
                  tools/arch.sh give tools/check-ram-code.py --hil (tools/cores.toml [hil]: no DShot driver, no PIO2_IRQ_0 on
                  core 1, a HIL symbol present)
 10. est          full run only, last: for each of est-mahony, est-eskf1, est-eskf2, est-mahony-baro and each with hil, hil,est-ekf1,
                  hil,est-ekf2, hil,est-ukf2, hil,ctl-lqr, hil,ctl-lqi, hil,ctl-so3, hil,ctl-ladrc, hil,ctl-indi, hil,ctl-aindi, hil,ctl-geol1, hil,ctl-stsmc, hil,ctl-empc, hil,ctl-lmpc, hil,ctl-plantest and hil,ctl-ltvmpc (the estimator variants Mahony, ESKF1, ESKF2 and MahonyBaro alone and in the HIL build; the
                  controls lab's EKF1, EKF2 and UKF2 in the HIL build only, lab estimators being HIL only; the controls lab's LQR, LQI, SO3, LADRC, INDI, AINDI, GEOL1, STSMC, EMPC, LMPC, PlanEcho and LTVMPC (both with the core-0 lab link) with the
                  default estimator in the HIL build only, lab controllers being HIL only, no est-* with ctl-* build), cargo clippy --release --bin marv-v2-firmware --features <it> -- -D warnings, cargo build
                  --release --features <it> and tools/gates.sh on that ELF with <it>: check-ram-code.py, place.py --check and
                  mem-ledger.py get --est <variant> (tools/cores.toml [est.<variant>] data roots; its lab, true for ekf1, ekf2 and ukf2,
                  lets check-ram-code.py accept fw_flight::lab symbols and requires one), check-ram-code.py also --ctl <variant>
                  (tools/cores.toml [ctl.<variant>] lab, true for lqr, lqi, so3, ladrc, indi, aindi, geol1, stsmc, empc, lmpc, plantest and ltvmpc, the same for a lab controller), mem-ledger.py checks
                  tools/mem-budget.toml for an est-* feature alone (no budget with hil), no panic ratchet; the release ELF is
                  built again without features after it
fast: only steps 0 to 3 and 5 (no test, no ELF, no gate), not with --negative, and its last line says so.
res: only steps 6 and 7, step 7 tools/res.sh (stack fit, SRAM budget); arch: only steps 5 to 7, step 7 tools/arch.sh
(check-ram-code with its timer-queue, interrupt-ownership, logging, critical-section, panic-path, controls-lab (I1) and software
double-precision (I5) checks, place --check, the S4 interrupt-save gate).
--negative also requires each negative control of the selected checks to fail its tool for its reason:
  res, no extra build, on a copy of tools/mem-budget.toml:
  budget-over   [class.code_core1] max 1 B under the measured figure  tools/mem-ledger.py exits 1 naming code_core1
  stack-over    [stack] rc_irq_max 1 B under the computed chain       tools/stack-chain.py --gate-res exits 1 naming SWI_IRQ_0
  arch, no extra build:
  deps-firmware      tools/deps.py marv-v2-firmware embassy-time exits 1 with a FAIL line naming a path
  timer-queue-core0  core 1's entry replaced by core 0's boot task (tools/cores.toml)  tools/check-ram-code.py
                     --entry-task exits 1 with a timer-queue FAIL line naming a path
  log-core0          the same root  tools/check-ram-code.py --entry-task exits 1 with a log FAIL line naming a path
  critical-section-core0  the same root  tools/check-ram-code.py --entry-task exits 1 with a critical-section FAIL line
                     naming a path
  panic-core0        the same root, with --panic-ratchet  tools/check-ram-code.py exits 1 with a panic FAIL line naming a path
  interrupt-undeclared  tools/cores.toml with the first of [core0] interrupts removed  tools/check-ram-code.py --cores
                     exits 1 with an interrupts FAIL line naming it
  double-undeclared  tools/cores.toml with the first of [core1.double.callers] removed  tools/check-ram-code.py --cores
                     exits 1 with a double FAIL line naming that caller
  arch, each feature built alone:
  ram-negative, rodata-negative, psram-negative  tools/check-ram-code.py exits 1
  hil-motor-negative                             tools/check-ram-code.py --hil exits 1 with an interrupts FAIL line naming PIO2_IRQ_0
  save-irq-negative                              tools/stack-chain.py --gate-arch exits nonzero naming S4 and settings::save
  lab-negative                                   tools/check-ram-code.py exits 1 with a lab FAIL line naming fw_flight::lab
  full run only, no build:
  comments           tools/comments.py --file on a temporary file of a line, a block, an outer and an inner doc comment, the doc
                     attributes #[doc = ..], #![doc = ..] and #[cfg_attr(.., doc = ..)], and two strings holding `//`: exits 1 with
                     a FAIL line for each of the seven and none for the strings; a file holding only `// SAFETY: MARV-S-001` exits 0;
                     a file with a syntax error exits 2; a file holding `// SAFETY: MARV-S-999999` exits 1 with a FAIL line naming it;
                     --register a copy of tools/safety.toml with one extra unused table exits 1 with a FAIL line naming it
  units              tools/units.py --file on a temporary file of a pub f32 field without a suffix, a private f32 field
                     ending in _ms, a pub fn returning f32 without a suffix, an f32 parameter ending in _ms, an f32
                     parameter of a pub fn without a suffix, a pub fn range_m returning (f32, f32), a destructured
                     (f32, f32) parameter with one name without a suffix, a wildcard f32 parameter, a parameter typed by
                     an alias of a float array, a fn returning an alias of a float tuple, a generic parameter bounded by
                     Into<f32>, a macro_rules! body with an f32, an item-level macro invocation with f32, a pub tuple
                     struct field and a pub enum tuple variant field of f32, a pub trait const of f32 and a pub trait
                     method returning f32 through an associated type, a generic bounded by a trait with an Into<f32> supertrait, a
                     parameter typed by `use core::primitive::f32 as Real`, and, next to them, a pub f32 field ending in _m, a
                     pub u32 field ending in _ms, a private fn returning f32 without a suffix, a pub fn x_mps returning
                     f32, a parameter timeout_ms: u64, a destructured (a_m, b_m) pair, a parameter _speed_mps: f32, an
                     alias of u32, a generic bounded by Into<u32>, a macro_rules! without a float, a u8 tuple struct,
                     a u32 trait const, a generic bounded by a trait with an Into<u32> supertrait and `use core::primitive::u32
                     as Count`: exits 1 with a FAIL line for each of the first nineteen and none for the others;
                     a file with a syntax error exits 2; --vocabulary a file with an empty meaning exits 2
  locked             tools/locked.py --root on a temporary copy of crates/fw-flight/flight-critical.lock and src/flight_critical/ with one
                     byte of src/flight_critical/estimation/mahony.rs changed: exits 1 with a FAIL line naming that file; the
                     unchanged copy exits 0; the real tree still exits 0
  lock-off           FW_FLIGHT_LOCK_OFF=1 tools/check.sh fast exits 1 with a FAILED line naming FW_FLIGHT_LOCK_OFF and prints no step 0
  toolchain          RUSTUP_TOOLCHAIN=stable tools/check.sh fast exits 1 with a FAILED line naming the pinned compiler and prints no step 0
  review             tools/review.py --files on two temporary files: a test whose assertion changed, a test removed, a test with one
                     constant renamed, a test with a new name, and, next to them, a test only reformatted, a test moved unchanged
                     into a mod, a test that lost a comment and a test added only in the new file: exits 0 with one `REVIEW test
                     changed:`, one `gone:`, one `changed, names only:` and one `renamed:` line naming the first four, and no line
                     for the other four
  lint-contracts    cargo clippy --release --example lint_negative exits 101 naming allow_attributes_without_reason,
                     disallowed_methods and disallowed_macros (a suppression without a reason, a flash erase and program
                     outside the guard, a defmt::todo!), and reports one unfulfilled expectation: the #[expect] on a function
                     holding a defmt::unimplemented!, which this clippy does not honour for a defmt macro; that is why
                     defmt::panic! and defmt::unwrap! are not in clippy.toml, and the control fails when it changes
  sim                a copy of the suite's table with the first ` PASS ` of the hover row turned into ` FAIL `: the step's comparison
                     with tools/sim-table.txt fails, the unaltered table still passes it (only when step 8 ran; no second suite run)
  est-exclusive      cargo check --release --bin marv-v2-firmware --features <two est-* features>, for each pair of est-mahony,
                     est-eskf1, est-eskf2, est-ekf1, est-ekf2, est-ukf2 and est-mahony-baro: exits 101 with the compile_error! of src/flight.rs (`the est-* features are
                     exclusive`)
  ctl-exclusive      cargo check --release --bin marv-v2-firmware --features <two ctl-* features>, for each pair of ctl-lqr,
                     ctl-lqi, ctl-so3, ctl-ladrc, ctl-indi, ctl-aindi, ctl-geol1, ctl-stsmc, ctl-empc, ctl-lmpc, ctl-plantest and ctl-ltvmpc: exits 101 with the compile_error! of src/flight.rs (`the ctl-* features are exclusive`)
  lab-hil-only       cargo check --release --bin marv-v2-firmware --features est-ekf1 (a lab estimator without hil): exits 101 with
                     the compile_error! of src/flight.rs (`lab estimators are HIL only`)
  ctl-hil-only       cargo check --release --bin marv-v2-firmware --features ctl-lqr (a lab controller without hil): exits 101 with
                     the compile_error! of src/flight.rs (`lab controllers are HIL only`)
  full run only, in step 10 on the hil,est-ekf1 ELF, no extra build:
  lab-variant        tools/cores.toml with [est.ekf1] lab = false: tools/check-ram-code.py --hil --est ekf1 --cores exits 1 with a
                     lab FAIL line naming fw_flight::lab (the lab image passes I1 by its variant's rule alone)
  full run only, in step 10 on the hil,ctl-lqr ELF, no extra build:
  ctl-variant        tools/cores.toml with [ctl.lqr] lab = false: tools/check-ram-code.py --hil --ctl lqr --cores exits 1 with a
                     lab FAIL line naming fw_flight::lab (the lab controller's image passes I1 by its variant's rule alone)
  then (also on failure) the default ELF is built again, so the release ELF is never left a negative-control build
Nothing is flashed. Exit 0 only if every step gave the required result.
USAGE
}

fail() {
    echo "check: FAILED at step: $1" >&2
    exit 1
}

negative=0
sim_ran=0
selector=""
readme_max_lines=60
query=()
if [ "${1:-}" = query ]; then
    shift
    [ "$#" -ge 1 ] || { usage >&2; exit 2; }
    query=("$@")
    set --
fi
for arg in "$@"; do
    case "$arg" in
        fast|res|arch) [ -z "$selector" ] || { usage >&2; exit 2; }; selector="$arg" ;;
        --negative) negative=1 ;;
        -h|--help) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
    esac
done
if [ "$selector" = fast ] && [ "$negative" -eq 1 ]; then
    usage >&2
    exit 2
fi

[ -z "${FW_FLIGHT_LOCK_OFF:-}" ] || fail "FW_FLIGHT_LOCK_OFF is set: the flight-critical lock is off for builds made with it, so no check may run with it"
tools/toolchain.sh || fail "rustc is not the pinned compiler (tools/toolchain.sh)"

build() {
    cargo clean --release -p "$bin" -q || return $?
    cargo build --release --bin "$bin" ${1:+--features "$1"}
}

dirty=0
restore_default() {
    [ "$dirty" -eq 1 ] || return 0
    dirty=0
    echo "== restore: build (no features)"
    build "" || { echo "check: the default build failed: the release ELF is a negative-control build" >&2; return 1; }
}
trap restore_default EXIT

target_dir="$(cargo metadata --format-version 1 --no-deps | sed -n 's/.*"target_directory":"\([^"]*\)".*/\1/p')"
elf="${target_dir:?cargo metadata gave no target directory}/thumbv8m.main-none-eabihf/release/${bin}"

if [ "${#query[@]}" -gt 0 ]; then
    [ -f "$elf" ] || { echo "check: no release ELF at $elf: build it first (tools/check.sh res, or cargo build --release)" >&2; exit 2; }
    exec python3 tools/query.py "$elf" "${query[@]}"
fi

set_key() {
    awk -v sec="[$1]" -v key="$2" -v val="$3" '/^\[/ {s = ($0 == sec)} s && $1 == key {$0 = key " = " val} {print}' tools/mem-budget.toml >"$4"
}

sim_same() {
    cmp -s tools/sim-table.txt "$1"
}

negative_arch() {
    local name="$1" want="$2" what="$3" status named
    shift 3
    python3 tools/check-ram-code.py "$elf" "$@" >"$work/check-$name.log" 2>&1
    status=$?
    grep -q "$want" "$work/check-$name.log"
    named=$?
    grep "$want" "$work/check-$name.log" | head -n 3
    echo "negative $name: check-ram-code.py $* exit $status (1 required), $what: $([ "$named" -eq 0 ] && echo yes || echo no)"
    { [ "$status" -eq 1 ] && [ "$named" -eq 0 ]; } || fail "negative control $name passed its tool"
}

negative_res() {
    local name="$1" tool="$2" want="$3" measured="$4" status named
    shift 4
    python3 "$tool" "$elf" "$@" >"$work/check-$name.log" 2>&1
    status=$?
    grep -q "$want" "$work/check-$name.log"
    named=$?
    grep '^FAIL ' "$work/check-$name.log"
    echo "negative $name: $tool limit 1 B under $measured B, exit $status (1 required), FAIL line /$want/: $([ "$named" -eq 0 ] && echo yes || echo no)"
    { [ "$status" -eq 1 ] && [ "$named" -eq 0 ]; } || fail "negative control $name passed its tool"
}

if [ -z "$selector" ] || [ "$selector" = fast ]; then
    echo "== step 0: docs"
    tracked_markdown="$(git ls-files '*.md' | tr '\n' ' ')"
    [ "$tracked_markdown" = "CLAUDE.md README.md " ] || fail "docs: the tracked Markdown is not CLAUDE.md and README.md alone: $tracked_markdown"
    [ "$(cat CLAUDE.md)" = "@README.md" ] || fail "docs: CLAUDE.md is not the one line @README.md"
    readme_lines="$(wc -l < README.md)"
    [ "$readme_lines" -le "$readme_max_lines" ] || fail "docs: README.md has $readme_lines lines, at most $readme_max_lines"
    for target in $(grep -oE '(\]\(|(src|href)=")[^)"#]+' README.md | sed -E 's/^(\]\(|(src|href)=")//' | grep -vE '^https?://'); do
        [ -n "$(git ls-files "$target")" ] || fail "docs: README.md links to $target, which is not tracked"
    done
    echo "== step 1: comments"
    python3 tools/comments.py || fail "comments"
    python3 tools/units.py || fail "comments: units"
    python3 tools/locked.py || fail "comments: locked"
    python3 -I tools/empc-gen.py --check || fail "comments: empc table"
    echo "== step 2: host-clippy"
    cargo host-clippy -p fw-core -p fw-flight -p fw-settings -- -D warnings || fail "host-clippy"
    cargo host-clippy -p fw-flight --features lab -- -D warnings || fail "host-clippy lab"
    echo "== step 3: firmware-clippy"
    cargo clippy --release --bin "$bin" -- -D warnings || fail "firmware-clippy"
    for pair in motor_command_negative:E0451 sim_hook_negative:E0599; do
        example="${pair%%:*}"
        code="${pair##*:}"
        compile_log="$(mktemp)"
        cargo check --release --example "$example" >"$compile_log" 2>&1
        status=$?
        errors="$(grep -c '^error\[' "$compile_log")"
        named="$(grep -c "^error\[$code\]" "$compile_log")"
        echo "must not compile: examples/$example.rs exit $status (101 required), errors $errors, of them $code $named (1 and 1 required)"
        rm -f "$compile_log"
        { [ "$status" -eq 101 ] && [ "$errors" -eq 1 ] && [ "$named" -eq 1 ]; } || fail "firmware-clippy: examples/$example.rs must fail to compile with $code alone"
    done
    if [ "$selector" != fast ]; then
        echo "== step 4: host-test"
        cargo host-test -p fw-core -p fw-flight -p fw-settings || fail "host-test"
        cargo host-test -p fw-flight --features restart-bench || fail "host-test restart-bench"
        cargo host-test -p fw-flight --features lab || fail "host-test lab"
    fi
fi
if [ "$selector" != res ]; then
    echo "== step 5: deps"
    python3 tools/deps.py || fail "deps"
fi
if [ "$selector" = fast ]; then
    echo "check: fast steps passed (0 to 3 and 5): no test was run, no ELF was built and no gate was applied"
    exit 0
fi
echo "== step 6: build (no features)"
build "" || fail "build"
echo "== step 7: ${selector:+$selector }gates"
work="$(mktemp -d)"
gates="tools/${selector:-gates}.sh"
log="$work/check-${selector:-gates}.log"
"$gates" "$elf" "$log" "" || fail "${selector:+$selector }gates"
if [ -z "$selector" ]; then
    echo "== review list (against main, not a gate)"
    python3 tools/review.py || fail "review"
    echo "== step 8: sim"
    sim_dir="$(cd .. && pwd)/MARV-sim"
    if [ -d "$sim_dir" ]; then
        sim_ran=1
        (cd "$sim_dir" && cargo build --release -p marv-sim --locked) || fail "sim: build"
        mkdir "$work/sim-out"
        (cd "$sim_dir" && python3 -I tools/m2_suite.py "$work/sim-out" 8) >"$work/sim-table.txt" || fail "sim: suite"
        if ! sim_same "$work/sim-table.txt"; then
            diff tools/sim-table.txt "$work/sim-table.txt"
            echo "MARV-sim revision: $(git -C "$sim_dir" describe --always --dirty)"
            fail "sim: the suite's table differs from tools/sim-table.txt"
        fi
        echo "sim: the suite's table equals tools/sim-table.txt"
    else
        echo "check: step 8 SKIPPED: no MARV-sim checkout next to this one, the simulator suite was not run"
    fi
fi

if [ "$negative" -eq 1 ] && [ "$selector" != arch ]; then
    echo "== negative control: budget-over"
    measured="$(sed -n 's/^    code, core 1 closure *\([0-9][0-9]*\) <=.*/\1/p' "$log")"
    [ -n "$measured" ] || fail "negative budget-over: no code_core1 figure in $log"
    set_key class.code_core1 max "$((measured - 1))" "$work/budget-over.toml"
    negative_res budget-over tools/mem-ledger.py '^FAIL mem-ledger budget: class code_core1 |' "$measured" --budget "$work/budget-over.toml"
    echo "== negative control: stack-over"
    measured="$(sed -n 's/^  rc: SWI_IRQ_0 \([0-9][0-9]*\) B .*/\1/p' "$log")"
    [ -n "$measured" ] || fail "negative stack-over: no SWI_IRQ_0 figure in $log"
    set_key stack rc_irq_max "$((measured - 1))" "$work/stack-over.toml"
    negative_res stack-over tools/stack-chain.py '^FAIL stack-chain rc: chain SWI_IRQ_0 |' "$measured" --gate-res --budget "$work/stack-over.toml"
fi
if [ "$negative" -eq 1 ] && [ "$selector" != res ]; then
    echo "== negative control: deps-firmware"
    python3 tools/deps.py marv-v2-firmware embassy-time >"$work/check-deps-firmware.log" 2>&1
    status=$?
    grep -q '^FAIL deps: marv-v2-firmware -> .*embassy-time | ' "$work/check-deps-firmware.log"
    named=$?
    grep '^FAIL deps: ' "$work/check-deps-firmware.log"
    echo "negative deps-firmware: deps.py marv-v2-firmware embassy-time exit $status (1 required), FAIL line with a path: $([ "$named" -eq 0 ] && echo yes || echo no)"
    { [ "$status" -eq 1 ] && [ "$named" -eq 0 ]; } || fail "negative control deps-firmware passed its tool"
    echo "== negative control: timer-queue-core0"
    boot_task="$(python3 -c 'import sys, tomllib; print(tomllib.load(open(sys.argv[1], "rb"))["core0"]["boot_task"])' tools/cores.toml)" \
        || fail "negative timer-queue-core0: no [core0] boot_task in tools/cores.toml"
    python3 tools/check-ram-code.py "$elf" --entry-task "$boot_task" >"$work/check-timer-queue-core0.log" 2>&1
    status=$?
    grep -q '^FAIL check-ram-code timer-queue: .* | .* -> .* | ' "$work/check-timer-queue-core0.log"
    named=$?
    grep '^FAIL check-ram-code timer-queue: ' "$work/check-timer-queue-core0.log" | head -n 3
    echo "negative timer-queue-core0: check-ram-code.py --entry-task $boot_task exit $status (1 required), timer-queue FAIL line with a path: $([ "$named" -eq 0 ] && echo yes || echo no)"
    { [ "$status" -eq 1 ] && [ "$named" -eq 0 ]; } || fail "negative control timer-queue-core0 passed its tool"
    echo "== negative control: log-core0"
    negative_arch log-core0 '^FAIL check-ram-code log: .* | .* -> .* | calls the log transport and not the panic terminal' "log FAIL line with a path and the violation" --entry-task "$boot_task"
    echo "== negative control: critical-section-core0"
    negative_arch critical-section-core0 '^FAIL check-ram-code critical-section: .* | .* -> .* | .*no declared caller' \
        "critical-section FAIL line with a path" --entry-task "$boot_task"
    echo "== negative control: panic-core0"
    negative_arch panic-core0 '^FAIL check-ram-code panic: .* | .* -> .* | calls /.*/, one of [0-9]* callers' \
        "panic FAIL line with a path" --entry-task "$boot_task" --panic-ratchet
    echo "== negative control: interrupt-undeclared"
    irq="$(python3 -c 'import sys, tomllib; print(tomllib.load(open(sys.argv[1], "rb"))["core0"]["interrupts"][0])' tools/cores.toml)" \
        || fail "negative interrupt-undeclared: no [core0] interrupts in tools/cores.toml"
    sed "/^\[core0\]\$/,/^\[/ s/^interrupts = \[\"$irq\", /interrupts = [/" tools/cores.toml >"$work/cores-undeclared.toml"
    cmp -s tools/cores.toml "$work/cores-undeclared.toml" && fail "negative interrupt-undeclared: $irq not removed from the copy"
    negative_arch interrupt-undeclared "^FAIL check-ram-code interrupts: $irq | .* | installed and declared nowhere" \
        "interrupts FAIL line naming $irq" --cores "$work/cores-undeclared.toml"
    echo "== negative control: double-undeclared"
    caller="$(python3 -c 'import sys, tomllib; print(next(iter(tomllib.load(open(sys.argv[1], "rb"))["core1"]["double"]["callers"])))' tools/cores.toml)" \
        || fail "negative double-undeclared: no [core1.double.callers] in tools/cores.toml"
    grep -vxF "\"$caller\" = 1" tools/cores.toml >"$work/cores-double.toml"
    cmp -s tools/cores.toml "$work/cores-double.toml" && fail "negative double-undeclared: $caller not removed from the copy"
    shown="$(sed 's/^\^//; s/\$$//' <<<"$caller")"
    negative_arch double-undeclared "^FAIL check-ram-code double: $shown | .* | calls .*software double precision, and is no declared caller" \
        "double FAIL line naming $shown" --cores "$work/cores-double.toml"
    for feature in ram-negative rodata-negative psram-negative save-irq-negative hil-motor-negative lab-negative; do
        echo "== negative control: $feature"
        dirty=1
        build "$feature" || fail "negative build $feature"
        if [ "$feature" = save-irq-negative ]; then
            python3 tools/stack-chain.py "$elf" --gate-arch >"$work/check-$feature.log" 2>&1
            status=$?
            [ "$status" -ne 0 ] && grep -q '^FAIL stack-chain S4:' "$work/check-$feature.log" && grep -q 'settings::save' "$work/check-$feature.log"
            named=$?
            grep '^FAIL ' "$work/check-$feature.log"
            echo "negative $feature: stack-chain.py --gate-arch exit $status (nonzero required), names S4 and settings::save: $([ "$named" -eq 0 ] && echo yes || echo no)"
            { [ "$status" -ne 0 ] && [ "$named" -eq 0 ]; } || fail "negative control $feature passed its tool"
        elif [ "$feature" = hil-motor-negative ]; then
            python3 tools/check-ram-code.py "$elf" --hil >"$work/check-$feature.log" 2>&1
            status=$?
            grep -q '^FAIL check-ram-code interrupts: PIO2_IRQ_0 | ' "$work/check-$feature.log"
            named=$?
            grep '^FAIL ' "$work/check-$feature.log"
            echo "negative $feature: check-ram-code.py --hil exit $status (1 required), interrupts FAIL line naming PIO2_IRQ_0: $([ "$named" -eq 0 ] && echo yes || echo no)"
            { [ "$status" -eq 1 ] && [ "$named" -eq 0 ]; } || fail "negative control $feature did not fail its tool"
        elif [ "$feature" = lab-negative ]; then
            python3 tools/check-ram-code.py "$elf" >"$work/check-$feature.log" 2>&1
            status=$?
            grep -q '^FAIL check-ram-code lab: .*fw_flight::lab::.* | ' "$work/check-$feature.log"
            named=$?
            grep '^FAIL ' "$work/check-$feature.log"
            echo "negative $feature: check-ram-code.py exit $status (1 required), lab FAIL line naming fw_flight::lab: $([ "$named" -eq 0 ] && echo yes || echo no)"
            { [ "$status" -eq 1 ] && [ "$named" -eq 0 ]; } || fail "negative control $feature did not fail its tool"
        else
            python3 tools/check-ram-code.py "$elf" >"$work/check-$feature.log" 2>&1
            status=$?
            grep -q '^FAIL check-ram-code: core 1 closure | ' "$work/check-$feature.log"
            named=$?
            grep '^FAIL ' "$work/check-$feature.log"
            echo "negative $feature: check-ram-code.py exit $status (1 required), core 1 closure FAIL line: $([ "$named" -eq 0 ] && echo yes || echo no)"
            { [ "$status" -eq 1 ] && [ "$named" -eq 0 ]; } || fail "negative control $feature did not fail its tool"
        fi
    done
fi
if [ "$negative" -eq 1 ] && [ -z "$selector" ]; then
    echo "== negative control: comments"
    printf '#![doc = "inner attribute"]\n// line\n/* block */\n/// outer\nfn f() {\n    //! inner\n}\nconst A: &str = "// in a string";\nconst B: &str = r#"/* in a raw string */"#;\n#[doc = "attribute"]\nstruct D;\n#[cfg_attr(all(), doc = "conditional")]\nstruct E;\n' >"$work/comments-negative.rs"
    python3 tools/comments.py --file "$work/comments-negative.rs" >"$work/check-comments.log" 2>&1
    status=$?
    grep '^FAIL comments: ' "$work/check-comments.log"
    failing="$(grep -c '^FAIL comments: ' "$work/check-comments.log")"
    strings="$(grep -c '^FAIL comments: .*in a \(raw \)\?string' "$work/check-comments.log")"
    printf '// SAFETY: MARV-S-001\n' >"$work/comments-safety.rs"
    python3 tools/comments.py --file "$work/comments-safety.rs" >"$work/check-comments-safety.log" 2>&1
    safety=$?
    printf '// SAFETY: MARV-S-999999\n' >"$work/comments-unknown.rs"
    python3 tools/comments.py --file "$work/comments-unknown.rs" >"$work/check-comments-unknown.log" 2>&1
    unknown=$?
    grep '^FAIL comments: ' "$work/check-comments-unknown.log"
    unknown_named="$(grep -c '^FAIL comments: .*MARV-S-999999' "$work/check-comments-unknown.log")"
    { cat tools/safety.toml; printf '\n[MARV-S-999998]\nclaim = "unused"\n'; } >"$work/safety-unused.toml"
    python3 tools/comments.py --register "$work/safety-unused.toml" >"$work/check-comments-unused.log" 2>&1
    unused=$?
    grep '^FAIL comments: ' "$work/check-comments-unused.log"
    unused_named="$(grep -c '^FAIL comments: MARV-S-999998 ' "$work/check-comments-unused.log")"
    printf 'fn f() {\n    let x = ;\n' >"$work/comments-broken.rs"
    python3 tools/comments.py --file "$work/comments-broken.rs" >"$work/check-comments-broken.log" 2>&1
    broken=$?
    cat "$work/check-comments-broken.log"
    echo "negative comments: comments.py --file exit $status (1 required), FAIL lines $failing (7 required), naming a string $strings (0 required); only a safety identifier: exit $safety (0 required); a syntax error: exit $broken (2 required); an unknown id: exit $unknown (1 required), FAIL lines naming it $unknown_named (1 required); an unused id: exit $unused (1 required), FAIL lines naming it $unused_named (1 required)"
    { [ "$status" -eq 1 ] && [ "$failing" -eq 7 ] && [ "$strings" -eq 0 ] && [ "$safety" -eq 0 ] && [ "$broken" -eq 2 ] && [ "$unknown" -eq 1 ] && [ "$unknown_named" -eq 1 ] && [ "$unused" -eq 1 ] && [ "$unused_named" -eq 1 ]; } || fail "negative control comments"
    echo "== negative control: units"
    printf 'pub struct S {\n    pub speed: f32,\n    v_ms: f32,\n    pub alt_m: f32,\n    pub timeout_ms: u32,\n}\npub fn climb() -> f32 {\n    0.0\n}\nfn wait(delay_ms: f32) {}\npub fn hold(level: f32) {}\npub fn range_m() -> (f32, f32) {\n    (0.0, 0.0)\n}\nfn gain() -> f32 {\n    1.0\n}\npub fn x_mps() -> f32 {\n    0.0\n}\npub fn arm_after(timeout_ms: u64) {}\npub type Grid = [[f32; 3]; 3];\npub type Pair = (f32, f32);\npub type Slot = u32;\npub fn tuple((a, b_m): (f32, f32)) {}\npub fn tuple_ok((a_m, b_m): (f32, f32)) {}\npub fn skip(_: f32) {}\npub fn skip_ok(_speed_mps: f32) {}\npub fn matrix(p: &mut Grid) {}\npub fn slot(s: Slot) {}\npub fn span_m() -> Pair {\n    (0.0, 0.0)\n}\npub fn scale<T: Into<f32>>(v: T) {}\npub fn count<T: Into<u32>>(v: T) {}\nmacro_rules! make {\n    () => {\n        1.0f32\n    };\n}\nmacro_rules! plain {\n    () => {\n        1u8\n    };\n}\nmake_all!(f32);\npub struct Meters(pub f32);\npub struct Id(pub u8);\npub enum Reading {\n    Raw(f32),\n}\npub trait Limit {\n    const MAX: f32;\n    const SLOTS: u32;\n}\npub trait Source {\n    type Out;\n    fn read(&self) -> Self::Out;\n}\nimpl Source for Meters {\n    type Out = f32;\n    fn read(&self) -> Self::Out {\n        self.0\n    }\n}\nuse core::primitive::f32 as Real;\nuse core::primitive::u32 as Count;\npub trait Sup: Into<f32> {}\npub trait Whole: Into<u32> {}\npub fn bound<T: Sup>(v: T) {}\npub fn bound_ok<T: Whole>(v: T) {}\npub fn renamed(x: Real) {}\npub fn renamed_ok(x: Count) {}\n' >"$work/units-negative.rs"
    python3 tools/units.py --file "$work/units-negative.rs" >"$work/check-units.log" 2>&1
    status=$?
    grep '^FAIL units: ' "$work/check-units.log"
    failing="$(grep -c '^FAIL units: ' "$work/check-units.log")"
    no_suffix="$(grep -c '^FAIL units: speed: f32 | ' "$work/check-units.log")"
    forbidden="$(grep -c '^FAIL units: v_ms: f32 | ' "$work/check-units.log")"
    fn_no_suffix="$(grep -c '^FAIL units: climb: () -> f32 | ' "$work/check-units.log")"
    param_forbidden="$(grep -c '^FAIL units: wait::delay_ms: f32 | ' "$work/check-units.log")"
    param_no_suffix="$(grep -c '^FAIL units: hold::level: f32 | ' "$work/check-units.log")"
    fn_tuple="$(grep -c '^FAIL units: range_m: () -> (f32, f32) | ' "$work/check-units.log")"
    destructured="$(grep -c '^FAIL units: tuple::a: (f32, f32) | ' "$work/check-units.log")"
    wildcard="$(grep -c '^FAIL units: skip::_: f32 | ' "$work/check-units.log")"
    alias_param="$(grep -c '^FAIL units: matrix::p: &mut Grid | ' "$work/check-units.log")"
    alias_tuple="$(grep -c '^FAIL units: span_m: () -> Pair | ' "$work/check-units.log")"
    generic="$(grep -c '^FAIL units: scale::v: T | ' "$work/check-units.log")"
    macro_body="$(grep -c '^FAIL units: make: macro_rules! | ' "$work/check-units.log")"
    macro_call="$(grep -c '^FAIL units: make_all: macro invocation | ' "$work/check-units.log")"
    tuple_field="$(grep -c '^FAIL units: Meters.0: f32 | ' "$work/check-units.log")"
    variant="$(grep -c '^FAIL units: Raw.0: f32 | ' "$work/check-units.log")"
    trait_const="$(grep -c '^FAIL units: MAX: f32 | ' "$work/check-units.log")"
    assoc_type="$(grep -c '^FAIL units: read: (&self) -> Self::Out | ' "$work/check-units.log")"
    super_bound="$(grep -c '^FAIL units: bound::v: T | ' "$work/check-units.log")"
    use_rename="$(grep -c '^FAIL units: renamed::x: Real | ' "$work/check-units.log")"
    printf 'pub struct S {\n    pub speed: f32\n' >"$work/units-broken.rs"
    python3 tools/units.py --file "$work/units-broken.rs" >"$work/check-units-broken.log" 2>&1
    broken=$?
    printf '[suffix]\nm = ""\n' >"$work/units-empty.toml"
    python3 tools/units.py --file "$work/units-negative.rs" --vocabulary "$work/units-empty.toml" >"$work/check-units-vocabulary.log" 2>&1
    vocabulary=$?
    echo "negative units: units.py --file exit $status (1 required), FAIL lines $failing (19 required), naming the field without a suffix $no_suffix, the float _ms $forbidden, the pub fn without a suffix $fn_no_suffix, the float parameter _ms $param_forbidden, the pub fn's parameter without a suffix $param_no_suffix and the pub fn returning a tuple $fn_tuple, a destructured parameter without a suffix $destructured, a wildcard parameter $wildcard, a parameter typed by an alias of a float $alias_param, a fn returning an alias of a float tuple $alias_tuple, a generic parameter bounded by Into<f32> $generic, a macro_rules! body with a float $macro_body, an item-level macro invocation with a float $macro_call, a tuple struct field $tuple_field, an enum tuple variant field $variant, a trait const $trait_const a trait method returning a float through an associated type $assoc_type, a generic bounded by a trait with an Into<f32> supertrait $super_bound and a parameter typed by a use-rename of f32 $use_rename (1 each required); a syntax error: exit $broken (2 required); an empty meaning: exit $vocabulary (2 required)"
    { [ "$status" -eq 1 ] && [ "$failing" -eq 19 ] && [ "$no_suffix" -eq 1 ] && [ "$forbidden" -eq 1 ] && [ "$fn_no_suffix" -eq 1 ] && [ "$param_forbidden" -eq 1 ] && [ "$param_no_suffix" -eq 1 ] && [ "$fn_tuple" -eq 1 ] && [ "$destructured" -eq 1 ] && [ "$wildcard" -eq 1 ] && [ "$alias_param" -eq 1 ] && [ "$alias_tuple" -eq 1 ] && [ "$generic" -eq 1 ] && [ "$macro_body" -eq 1 ] && [ "$macro_call" -eq 1 ] && [ "$tuple_field" -eq 1 ] && [ "$variant" -eq 1 ] && [ "$trait_const" -eq 1 ] && [ "$assoc_type" -eq 1 ] && [ "$super_bound" -eq 1 ] && [ "$use_rename" -eq 1 ] && [ "$broken" -eq 2 ] && [ "$vocabulary" -eq 2 ]; } || fail "negative control units"
    echo "== negative control: locked"
    victim=src/flight_critical/estimation/mahony.rs
    mkdir -p "$work/locked/crates/fw-flight/src"
    cp crates/fw-flight/flight-critical.lock "$work/locked/crates/fw-flight/"
    cp -R crates/fw-flight/src/flight_critical "$work/locked/crates/fw-flight/src/"
    python3 tools/locked.py --root "$work/locked" >"$work/check-locked-clean.log" 2>&1
    clean=$?
    printf ' ' >>"$work/locked/crates/fw-flight/$victim"
    python3 tools/locked.py --root "$work/locked" >"$work/check-locked.log" 2>&1
    status=$?
    grep '^FAIL locked: ' "$work/check-locked.log"
    failing="$(grep -c '^FAIL locked: ' "$work/check-locked.log")"
    named="$(grep -c "^FAIL locked: $victim | " "$work/check-locked.log")"
    python3 tools/locked.py >/dev/null 2>&1
    tree=$?
    echo "negative locked: locked.py --root on an unchanged copy exit $clean (0 required); with one byte appended to $victim exit $status (1 required), FAIL lines $failing (1 required), naming the file $named (1 required); the real tree still matches: exit $tree (0 required)"
    { [ "$clean" -eq 0 ] && [ "$status" -eq 1 ] && [ "$failing" -eq 1 ] && [ "$named" -eq 1 ] && [ "$tree" -eq 0 ]; } || fail "negative control locked"
    echo "== negative control: lock-off"
    FW_FLIGHT_LOCK_OFF=1 tools/check.sh fast >"$work/check-lock-off.log" 2>&1
    status=$?
    cat "$work/check-lock-off.log"
    named="$(grep -c '^check: FAILED at step: .*FW_FLIGHT_LOCK_OFF' "$work/check-lock-off.log")"
    reached="$(grep -c '^== step' "$work/check-lock-off.log")"
    echo "negative lock-off: FW_FLIGHT_LOCK_OFF=1 tools/check.sh fast exit $status (1 required), FAILED lines naming the variable $named (1 required), steps reached $reached (0 required)"
    { [ "$status" -eq 1 ] && [ "$named" -eq 1 ] && [ "$reached" -eq 0 ]; } || fail "negative control lock-off"
    echo "== negative control: toolchain"
    RUSTUP_TOOLCHAIN=stable tools/check.sh fast >"$work/check-toolchain.log" 2>&1
    status=$?
    cat "$work/check-toolchain.log"
    named="$(grep -c '^check: FAILED at step: rustc is not the pinned compiler' "$work/check-toolchain.log")"
    reached="$(grep -c '^== step' "$work/check-toolchain.log")"
    echo "negative toolchain: RUSTUP_TOOLCHAIN=stable tools/check.sh fast exit $status (1 required), FAILED lines naming the pinned compiler $named (1 required), steps reached $reached (0 required)"
    { [ "$status" -eq 1 ] && [ "$named" -eq 1 ] && [ "$reached" -eq 0 ]; } || fail "negative control toolchain"
    echo "== negative control: review"
    printf '#[test]\nfn edited() {\n    assert_eq!(1, 1);\n}\n#[test]\nfn removed() {\n    assert!(true);\n}\n#[test]\nfn reformatted() {\n    let a = 1; assert_eq!(a, 1);\n}\n#[test]\nfn moved() {\n    assert_eq!(2, 2);\n}\n#[test]\nfn other_name() {\n    assert_eq!(LIMIT, 3);\n}\n#[test]\nfn old_name() {\n    assert_eq!(4, 4);\n}\n#[test]\nfn commented() {\n    // a comment\n    assert_eq!(5, 5);\n}\n' >"$work/review-old.rs"
    printf '#[test]\nfn edited() {\n    assert_eq!(1, 2);\n}\n#[test]\nfn reformatted() {\n    let a   =\n        1;\n    assert_eq!(\n        a,\n        1\n    );\n}\nmod inner {\n    #[test]\n    fn moved() {\n        assert_eq!(2, 2);\n    }\n}\n#[test]\nfn added() {\n    assert_eq!(6, 6);\n}\n#[test]\nfn other_name() {\n    assert_eq!(LIMIT_M, 3);\n}\n#[test]\nfn new_name() {\n    assert_eq!(4, 4);\n}\n#[test]\nfn commented() {\n    assert_eq!(5, 5);\n}\n' >"$work/review-new.rs"
    python3 tools/review.py --files "$work/review-old.rs" "$work/review-new.rs" >"$work/check-review.log" 2>&1
    status=$?
    cat "$work/check-review.log"
    changed="$(grep -c '^REVIEW test changed: p edited | ' "$work/check-review.log")"
    gone="$(grep -c '^REVIEW test gone: p removed | ' "$work/check-review.log")"
    names="$(grep -c '^REVIEW test changed, names only: p other_name | ' "$work/check-review.log")"
    renamed="$(grep -c '^REVIEW test renamed: p old_name | ' "$work/check-review.log")"
    listed="$(grep -c '^REVIEW test ' "$work/check-review.log")"
    echo "negative review: review.py --files exit $status (0 required), changed line naming the edited test $changed, gone line naming the removed test $gone, names-only line naming the test with a renamed constant $names, renamed line naming the test with a new name $renamed (1 each required), REVIEW test lines $listed (4 required)"
    { [ "$status" -eq 0 ] && [ "$changed" -eq 1 ] && [ "$gone" -eq 1 ] && [ "$names" -eq 1 ] && [ "$renamed" -eq 1 ] && [ "$listed" -eq 4 ]; } || fail "negative control review"
    if [ "$sim_ran" -eq 1 ]; then
        echo "== negative control: sim"
        sed '/^hover /s/ PASS / FAIL /' "$work/sim-table.txt" >"$work/sim-table-fail.txt"
        sim_same "$work/sim-table.txt"
        clean=$?
        sim_same "$work/sim-table-fail.txt"
        altered=$?
        cmp -s "$work/sim-table.txt" "$work/sim-table-fail.txt" && fail "negative sim: the hover row was not altered in the copy"
        echo "negative sim: the unaltered table against tools/sim-table.txt exit $clean (0 required); the table with the first PASS of the hover row turned into FAIL exit $altered (1 required)"
        { [ "$clean" -eq 0 ] && [ "$altered" -eq 1 ]; } || fail "negative control sim"
    fi
    echo "== negative control: est-exclusive"
    for pair in est-mahony,est-eskf1 est-mahony,est-eskf2 est-mahony,est-ekf1 est-mahony,est-ekf2 est-mahony,est-ukf2 est-eskf1,est-eskf2 est-eskf1,est-ekf1 est-eskf1,est-ekf2 est-eskf1,est-ukf2 est-eskf2,est-ekf1 est-eskf2,est-ekf2 est-eskf2,est-ukf2 est-ekf1,est-ekf2 est-ekf1,est-ukf2 est-ekf2,est-ukf2 est-mahony,est-mahony-baro est-eskf1,est-mahony-baro est-eskf2,est-mahony-baro est-ekf1,est-mahony-baro est-ekf2,est-mahony-baro est-ukf2,est-mahony-baro; do
        cargo check --release --bin "$bin" --features "$pair" >"$work/check-est-exclusive-$pair.log" 2>&1
        status=$?
        grep -q '^error: the est-\* features are exclusive: one estimator per image$' "$work/check-est-exclusive-$pair.log"
        named=$?
        grep '^error: the est-' "$work/check-est-exclusive-$pair.log"
        echo "negative est-exclusive: cargo check --features $pair exit $status (101 required), the exclusivity compile_error!: $([ "$named" -eq 0 ] && echo yes || echo no)"
        { [ "$status" -eq 101 ] && [ "$named" -eq 0 ]; } || fail "negative control est-exclusive $pair compiled without the exclusivity error"
    done
    echo "== negative control: ctl-exclusive"
    for pair in ctl-lqr,ctl-lqi ctl-lqr,ctl-so3 ctl-lqr,ctl-ladrc ctl-lqr,ctl-indi ctl-lqr,ctl-aindi ctl-lqr,ctl-geol1 ctl-lqr,ctl-stsmc ctl-lqr,ctl-empc ctl-lqr,ctl-lmpc ctl-lqi,ctl-so3 ctl-lqi,ctl-ladrc ctl-lqi,ctl-indi ctl-lqi,ctl-aindi ctl-lqi,ctl-geol1 ctl-lqi,ctl-stsmc ctl-lqi,ctl-empc ctl-lqi,ctl-lmpc ctl-so3,ctl-ladrc ctl-so3,ctl-indi ctl-so3,ctl-aindi ctl-so3,ctl-geol1 ctl-so3,ctl-stsmc ctl-so3,ctl-empc ctl-so3,ctl-lmpc ctl-ladrc,ctl-indi ctl-ladrc,ctl-aindi ctl-ladrc,ctl-geol1 ctl-ladrc,ctl-stsmc ctl-ladrc,ctl-empc ctl-ladrc,ctl-lmpc ctl-indi,ctl-aindi ctl-indi,ctl-geol1 ctl-indi,ctl-stsmc ctl-indi,ctl-empc ctl-indi,ctl-lmpc ctl-aindi,ctl-geol1 ctl-aindi,ctl-stsmc ctl-aindi,ctl-empc ctl-aindi,ctl-lmpc ctl-geol1,ctl-stsmc ctl-geol1,ctl-empc ctl-geol1,ctl-lmpc ctl-stsmc,ctl-empc ctl-stsmc,ctl-lmpc ctl-empc,ctl-lmpc ctl-lqr,ctl-plantest ctl-lqi,ctl-plantest ctl-so3,ctl-plantest ctl-ladrc,ctl-plantest ctl-indi,ctl-plantest ctl-aindi,ctl-plantest ctl-geol1,ctl-plantest ctl-stsmc,ctl-plantest ctl-empc,ctl-plantest ctl-lmpc,ctl-plantest ctl-lqr,ctl-ltvmpc ctl-lqi,ctl-ltvmpc ctl-so3,ctl-ltvmpc ctl-ladrc,ctl-ltvmpc ctl-indi,ctl-ltvmpc ctl-aindi,ctl-ltvmpc ctl-geol1,ctl-ltvmpc ctl-stsmc,ctl-ltvmpc ctl-empc,ctl-ltvmpc ctl-lmpc,ctl-ltvmpc ctl-plantest,ctl-ltvmpc; do
        cargo check --release --bin "$bin" --features "$pair" >"$work/check-ctl-exclusive-$pair.log" 2>&1
        status=$?
        grep -q '^error: the ctl-\* features are exclusive: one controller per image$' "$work/check-ctl-exclusive-$pair.log"
        named=$?
        grep '^error: the ctl-' "$work/check-ctl-exclusive-$pair.log"
        echo "negative ctl-exclusive: cargo check --features $pair exit $status (101 required), the exclusivity compile_error!: $([ "$named" -eq 0 ] && echo yes || echo no)"
        { [ "$status" -eq 101 ] && [ "$named" -eq 0 ]; } || fail "negative control ctl-exclusive $pair compiled without the exclusivity error"
    done
    echo "== negative control: lab-hil-only"
    cargo check --release --bin "$bin" --features est-ekf1 >"$work/check-lab-hil-only.log" 2>&1
    status=$?
    grep -q '^error: lab estimators are HIL only: build a lab est-\* feature with hil$' "$work/check-lab-hil-only.log"
    named=$?
    grep '^error: lab estimators' "$work/check-lab-hil-only.log"
    echo "negative lab-hil-only: cargo check --features est-ekf1 exit $status (101 required), the HIL-only compile_error!: $([ "$named" -eq 0 ] && echo yes || echo no)"
    { [ "$status" -eq 101 ] && [ "$named" -eq 0 ]; } || fail "negative control lab-hil-only: a lab estimator compiled without hil"
    echo "== negative control: ctl-hil-only"
    cargo check --release --bin "$bin" --features ctl-lqr >"$work/check-ctl-hil-only.log" 2>&1
    status=$?
    grep -q '^error: lab controllers are HIL only: build a ctl-\* feature with hil$' "$work/check-ctl-hil-only.log"
    named=$?
    grep '^error: lab controllers' "$work/check-ctl-hil-only.log"
    echo "negative ctl-hil-only: cargo check --features ctl-lqr exit $status (101 required), the HIL-only compile_error!: $([ "$named" -eq 0 ] && echo yes || echo no)"
    { [ "$status" -eq 101 ] && [ "$named" -eq 0 ]; } || fail "negative control ctl-hil-only: a lab controller compiled without hil"
    echo "== negative control: lint-contracts"
    cargo clippy --release --example lint_negative -- -D warnings >"$work/check-lint-contracts.log" 2>&1
    status=$?
    named=0
    for lint in allow-attributes-without-reason disallowed-methods disallowed-macros; do
        grep -q "requested on the command line with \`-D clippy::$lint\`" "$work/check-lint-contracts.log" || named=1
    done
    grep -E '^error: (`allow` attribute without|use of a disallowed)' "$work/check-lint-contracts.log"
    ignored="$(grep -c '^error: this lint expectation is unfulfilled' "$work/check-lint-contracts.log")"
    echo "negative lint-contracts: clippy on examples/lint_negative.rs exit $status (101 required), names allow_attributes_without_reason, disallowed_methods and disallowed_macros: $([ "$named" -eq 0 ] && echo yes || echo no); the #[expect] on a function that clippy does not honour for a defmt macro: $ignored unfulfilled (1 required)"
    { [ "$status" -eq 101 ] && [ "$named" -eq 0 ]; } || fail "negative control lint-contracts passed clippy"
    [ "$ignored" -eq 1 ] || fail "negative control lint-contracts: clippy now honours #[expect(clippy::disallowed_macros)] on a function for a defmt macro, so defmt::panic! and defmt::unwrap! can be banned in clippy.toml with an #[expect] at each use"
fi
if [ -z "$selector" ]; then
    echo "== step 9: hil"
    cargo clippy --release --bin "$bin" --features hil -- -D warnings || fail "hil: firmware-clippy"
    dirty=1
    build hil || fail "hil: build"
    tools/gates.sh "$elf" "$work/check-hil.log" hil || fail "hil: gates"
    echo "== step 10: est"
    for features in est-mahony hil,est-mahony est-eskf1 hil,est-eskf1 est-eskf2 hil,est-eskf2 est-mahony-baro hil,est-mahony-baro hil,est-ekf1 hil,est-ekf2 hil,est-ukf2 hil,ctl-lqr hil,ctl-lqi hil,ctl-so3 hil,ctl-ladrc hil,ctl-indi hil,ctl-aindi hil,ctl-geol1 hil,ctl-stsmc hil,ctl-empc hil,ctl-lmpc hil,ctl-plantest hil,ctl-ltvmpc; do
        cargo clippy --release --bin "$bin" --features "$features" -- -D warnings || fail "est $features: firmware-clippy"
        build "$features" || fail "est $features: build"
        tools/gates.sh "$elf" "$work/check-est-$features.log" "$features" || fail "est $features: gates"
        if [ "$negative" -eq 1 ] && [ "$features" = hil,est-ekf1 ]; then
            echo "== negative control: lab-variant"
            sed '/^\[est\.ekf1\]$/,/^\[/ s/^lab = true$/lab = false/' tools/cores.toml >"$work/cores-lab-variant.toml"
            cmp -s tools/cores.toml "$work/cores-lab-variant.toml" && fail "negative lab-variant: [est.ekf1] lab not turned false in the copy"
            negative_arch lab-variant '^FAIL check-ram-code lab: .*fw_flight::lab::.* | ' "lab FAIL line naming fw_flight::lab" \
                --hil --est ekf1 --cores "$work/cores-lab-variant.toml"
        fi
        if [ "$negative" -eq 1 ] && [ "$features" = hil,ctl-lqr ]; then
            echo "== negative control: ctl-variant"
            sed '/^\[ctl\.lqr\]$/,/^\[/ s/^lab = true$/lab = false/' tools/cores.toml >"$work/cores-ctl-variant.toml"
            cmp -s tools/cores.toml "$work/cores-ctl-variant.toml" && fail "negative ctl-variant: [ctl.lqr] lab not turned false in the copy"
            negative_arch ctl-variant '^FAIL check-ram-code lab: .*fw_flight::lab::.* | ' "lab FAIL line naming fw_flight::lab" \
                --hil --ctl lqr --cores "$work/cores-ctl-variant.toml"
        fi
    done
fi
restore_default || fail "restore build"
if [ -z "$selector" ] && [ "$sim_ran" -eq 0 ]; then
    echo "check: all steps passed, the simulator suite SKIPPED"
else
    echo "check: all steps passed"
fi
rm -rf "$work"
