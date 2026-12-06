#!/usr/bin/env bash
set -u
bin=marv-v2-firmware
cd "$(dirname "$0")/.." || exit 1

usage() {
    cat <<'USAGE'
Usage: tools/check.sh [res|arch] [--negative]
       tools/check.sh query <name> [--refs] [-n N]   tools/query.py on the release ELF already built (no build)
Every gate that needs no hardware, stopping at the first failing step:
  0. docs         README.md is the only tracked Markdown, at most 60 lines, and links only to tracked files
  1. comments     tools/comments.py: no comment token in a crate that declares [package.metadata.marv] comment-free; every
                  `// SAFETY: MARV-S-<n>` in a tracked .rs file is a table of tools/safety.toml and every table is used;
                  then tools/units.py: in a crate that declares unit-names, every pub float field, const and static, every
                  pub fn returning a float and every float parameter of a pub fn ends in a unit suffix of tools/units.toml,
                  no pub fn returns a tuple holding a float, and no float field, const, static, fn result, parameter or
                  typed let ends in _ms, _mss or _ms2
  2. host-clippy  cargo host-clippy -p fw-core -p fw-flight -p fw-settings -- -D warnings
  3. firmware-clippy  cargo clippy --release --bin marv-v2-firmware -- -D warnings; then the examples that must not compile,
                  each failing cargo check --release --example with its error: motor_command_negative E0451 (a motor
                  command built outside the gate), sim_hook_negative E0599 (the simulator's heading override in the board image)
  4. host-test    cargo host-test -p fw-core -p fw-flight -p fw-settings; then cargo host-test -p fw-flight --features restart-bench
  5. deps         tools/deps.py: each crate's [package.metadata.marv] forbidden-deps, against cargo tree (no ELF needed)
  6. build        cargo clean --release -p marv-v2-firmware, then cargo build --release (no features)
  7. gates        tools/gates.sh on that ELF (the gates tools/run.sh applies before flashing)
res: only steps 6 and 7, step 7 tools/res.sh (stack fit, SRAM budget); arch: only steps 5 to 7, step 7 tools/arch.sh
(check-ram-code with its timer-queue, interrupt-ownership, logging, critical-section and panic-path checks, place --check, the S4
interrupt-save gate).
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
  arch, each feature built alone:
  ram-negative, rodata-negative, psram-negative  tools/check-ram-code.py exits 1
  save-irq-negative                              tools/stack-chain.py --gate-arch exits nonzero naming S4 and settings::save
  full run only, no build:
  comments           tools/comments.py --file on a temporary file of a line, a block, an outer and an inner doc comment, the doc
                     attributes #[doc = ..], #![doc = ..] and #[cfg_attr(.., doc = ..)], and two strings holding `//`: exits 1 with
                     a FAIL line for each of the seven and none for the strings; a file holding only `// SAFETY: MARV-S-001` exits 0;
                     a file with a syntax error exits 2; a file holding `// SAFETY: MARV-S-999999` exits 1 with a FAIL line naming it;
                     --register a copy of tools/safety.toml with one extra unused table exits 1 with a FAIL line naming it
  units              tools/units.py --file on a temporary file of a pub f32 field without a suffix, a private f32 field
                     ending in _ms, a pub fn returning f32 without a suffix, an f32 parameter ending in _ms, an f32
                     parameter of a pub fn without a suffix, a pub fn range_m returning (f32, f32), a pub f32 field ending
                     in _m, a pub u32 field ending in _ms, a private fn returning f32 without a suffix, a pub fn x_mps
                     returning f32 and a parameter timeout_ms: u64: exits 1 with a FAIL line for each of the first six
                     and none for the others; a file with a syntax error exits 2; --vocabulary a file with an empty
                     meaning exits 2
  lint-contracts    cargo clippy --release --example lint_negative exits 101 naming allow_attributes_without_reason and
                     disallowed_methods (a suppression without a reason, a flash erase and program outside the guard)
  then (also on failure) the default ELF is built again, so the release ELF is never left a negative-control build
Nothing is flashed. Exit 0 only if every step gave the required result.
USAGE
}

fail() {
    echo "check: FAILED at step: $1" >&2
    exit 1
}

negative=0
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
        res|arch) [ -z "$selector" ] || { usage >&2; exit 2; }; selector="$arg" ;;
        --negative) negative=1 ;;
        -h|--help) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
    esac
done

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

if [ -z "$selector" ]; then
    echo "== step 0: docs"
    tracked_markdown="$(git ls-files '*.md')"
    [ "$tracked_markdown" = "README.md" ] || fail "docs: tracked Markdown other than README.md: $(echo $tracked_markdown)"
    readme_lines="$(wc -l < README.md)"
    [ "$readme_lines" -le "$readme_max_lines" ] || fail "docs: README.md has $readme_lines lines, at most $readme_max_lines"
    for target in $(grep -oE '(\]\(|(src|href)=")[^)"#]+' README.md | sed -E 's/^(\]\(|(src|href)=")//' | grep -vE '^https?://'); do
        [ -n "$(git ls-files "$target")" ] || fail "docs: README.md links to $target, which is not tracked"
    done
    echo "== step 1: comments"
    python3 tools/comments.py || fail "comments"
    python3 tools/units.py || fail "comments: units"
    echo "== step 2: host-clippy"
    cargo host-clippy -p fw-core -p fw-flight -p fw-settings -- -D warnings || fail "host-clippy"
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
    echo "== step 4: host-test"
    cargo host-test -p fw-core -p fw-flight -p fw-settings || fail "host-test"
    cargo host-test -p fw-flight --features restart-bench || fail "host-test restart-bench"
fi
if [ "$selector" != res ]; then
    echo "== step 5: deps"
    python3 tools/deps.py || fail "deps"
fi
echo "== step 6: build (no features)"
build "" || fail "build"
echo "== step 7: ${selector:+$selector }gates"
work="$(mktemp -d)"
gates="tools/${selector:-gates}.sh"
log="$work/check-${selector:-gates}.log"
"$gates" "$elf" "$log" "" || fail "${selector:+$selector }gates"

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
    for feature in ram-negative rodata-negative psram-negative save-irq-negative; do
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
    printf 'pub struct S {\n    pub speed: f32,\n    v_ms: f32,\n    pub alt_m: f32,\n    pub timeout_ms: u32,\n}\npub fn climb() -> f32 {\n    0.0\n}\nfn wait(delay_ms: f32) {}\npub fn hold(level: f32) {}\npub fn range_m() -> (f32, f32) {\n    (0.0, 0.0)\n}\nfn gain() -> f32 {\n    1.0\n}\npub fn x_mps() -> f32 {\n    0.0\n}\npub fn arm_after(timeout_ms: u64) {}\n' >"$work/units-negative.rs"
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
    printf 'pub struct S {\n    pub speed: f32\n' >"$work/units-broken.rs"
    python3 tools/units.py --file "$work/units-broken.rs" >"$work/check-units-broken.log" 2>&1
    broken=$?
    printf '[suffix]\nm = ""\n' >"$work/units-empty.toml"
    python3 tools/units.py --file "$work/units-negative.rs" --vocabulary "$work/units-empty.toml" >"$work/check-units-vocabulary.log" 2>&1
    vocabulary=$?
    echo "negative units: units.py --file exit $status (1 required), FAIL lines $failing (6 required), naming the field without a suffix $no_suffix, the float _ms $forbidden, the pub fn without a suffix $fn_no_suffix, the float parameter _ms $param_forbidden, the pub fn's parameter without a suffix $param_no_suffix and the pub fn returning a tuple $fn_tuple (1 each required); a syntax error: exit $broken (2 required); an empty meaning: exit $vocabulary (2 required)"
    { [ "$status" -eq 1 ] && [ "$failing" -eq 6 ] && [ "$no_suffix" -eq 1 ] && [ "$forbidden" -eq 1 ] && [ "$fn_no_suffix" -eq 1 ] && [ "$param_forbidden" -eq 1 ] && [ "$param_no_suffix" -eq 1 ] && [ "$fn_tuple" -eq 1 ] && [ "$broken" -eq 2 ] && [ "$vocabulary" -eq 2 ]; } || fail "negative control units"
    echo "== negative control: lint-contracts"
    cargo clippy --release --example lint_negative -- -D warnings >"$work/check-lint-contracts.log" 2>&1
    status=$?
    named=0
    for lint in allow-attributes-without-reason disallowed-methods; do
        grep -q "requested on the command line with \`-D clippy::$lint\`" "$work/check-lint-contracts.log" || named=1
    done
    grep -E '^error: (`allow` attribute without|use of a disallowed)' "$work/check-lint-contracts.log"
    echo "negative lint-contracts: clippy on examples/lint_negative.rs exit $status (101 required), names allow_attributes_without_reason and disallowed_methods: $([ "$named" -eq 0 ] && echo yes || echo no)"
    { [ "$status" -eq 101 ] && [ "$named" -eq 0 ]; } || fail "negative control lint-contracts passed clippy"
fi
restore_default || fail "restore build"
echo "check: all steps passed"
