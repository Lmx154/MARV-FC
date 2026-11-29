#!/usr/bin/env bash
# Builds the firmware, flashes it through the debug probe, runs it, and prints its report lines.
# The firmware runs until the timeout ends it: exit status 124 is the normal end; the verdict is in
# the [PASS]/[FAIL] lines. A crash gives another status. The full log is kept under logs/.
#
# Usage: [FEATURES=<cargo features>] [NO_CATCH_HARDFAULT=1] tools/run.sh [timeout_seconds, default 120]
#   NO_CATCH_HARDFAULT=1: probe-rs run gets --no-catch-hardfault, so a HardFault does not halt the run
#   (the watchdog can reset the board, as without a probe); default off.
#   ATTACH=1: `probe-rs attach` instead of `run`: no flash, no reset; reads the RTT log of the image
#   already running (build with the same FEATURES, for its symbols); default off.
#   FEATURES=no-fbeat tools/run.sh 30    # the negative control (see README)
# Before flashing, tools/check-ram-code.py (python3, arm-none-eabi-binutils) checks that nothing the
# flight core runs or reads lies in flash (decision-ram-code-20261115, R1, R3'): it must pass, or with the feature
# ram-negative or rodata-negative (its negative controls) it must fail; otherwise nothing is flashed (exit 3). Without them,
# tools/place.py --check must also pass (every closure function in a line of memory-ram-code.x or sram-keep.x, over-capture
# at most 2 KiB; memory-ram-rodata.x the archive set of the closures); with them, that check is skipped. tools/stack-chain.py --gate must pass on every build (core 1's computed
# chain + 2 KiB within its stack; core 0's computed chain at most memory.x's floor). tools/mem-ledger.py prints the SRAM
# ledger; the default build (no FEATURES) must also keep tools/mem-budget.toml. Any failure flashes nothing (exit 3).
set -u
tmo="${1:-120}"
bin=marv-v2-firmware
cd "$(dirname "$0")/.." || exit 1

# build.rs writes the link map to one path for every feature set, and a cached build would not link again and leave
# another build's map there: the package is relinked each time, so tools/place.py --check reads this build's map.
cargo clean --release -p "$bin" -q || exit $?
cargo build --release --bin "$bin" ${FEATURES:+--features "$FEATURES"} || exit $?

mkdir -p logs
log="logs/${bin}-$(date +%Y%m%d-%H%M%S).log"
# The build folder is wherever cargo puts it: CARGO_TARGET_DIR or a cargo config can move it.
target_dir="$(cargo metadata --format-version 1 --no-deps | sed -n 's/.*"target_directory":"\([^"]*\)".*/\1/p')"
elf="${target_dir:?cargo metadata gave no target directory}/thumbv8m.main-none-eabihf/release/${bin}"

python3 tools/check-ram-code.py "$elf" | tee "$log"
check=${PIPESTATUS[0]}
want=0
features="${FEATURES:-}"
[[ " ${features//,/ } " == *" ram-negative "* ]] && want=1
[[ " ${features//,/ } " == *" rodata-negative "* ]] && want=1
if [ "$check" -ne "$want" ]; then
    echo "check-ram-code: exit $check, $want required: not flashed" | tee -a "$log"
    exit 3
fi
if [ "$want" -eq 0 ]; then
    python3 tools/place.py --check "$elf" --map "$elf.map" | tee -a "$log"
    place=${PIPESTATUS[0]}
    if [ "$place" -ne 0 ]; then
        echo "place: exit $place, 0 required: not flashed" | tee -a "$log"
        exit 3
    fi
fi
python3 tools/stack-chain.py "$elf" --gate | tee -a "$log" | sed -n '/^gates:/,$p'
gates=${PIPESTATUS[0]}
if [ "$gates" -ne 0 ]; then
    echo "stack-chain: exit $gates, 0 required: not flashed" | tee -a "$log"
    exit 3
fi
budget=()
[ -z "$features" ] && budget=(--budget tools/mem-budget.toml)
python3 tools/mem-ledger.py "$elf" "${budget[@]}" | tee -a "$log"
ledger=${PIPESTATUS[0]}
if [ "$ledger" -ne 0 ]; then
    echo "mem-ledger: exit $ledger, 0 required: not flashed" | tee -a "$log"
    exit 3
fi

sub=run
[ -n "${ATTACH:-}" ] && sub=attach
# One probe, one user at a time, across every checkout on this machine.
lock="${XDG_RUNTIME_DIR:-/tmp}/marv-v2-probe.lock"
flock "$lock" timeout "$tmo" probe-rs "$sub" --chip RP235x ${NO_CATCH_HARDFAULT:+--no-catch-hardfault} "$elf" >>"$log" 2>&1
status=$?

grep -E '\[(PASS|FAIL|SKIP|INFO|STAT)\]|RESULT|panicked|ERROR|Error' "$log" | tail -n 80
echo "log: $log"
exit "$status"
