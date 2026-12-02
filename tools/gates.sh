#!/usr/bin/env bash
set -u
elf="${1:?usage: tools/gates.sh <elf> <log> [features]}"
log="${2:?usage: tools/gates.sh <elf> <log> [features]}"
features="${3:-}"
cd "$(dirname "$0")/.." || exit 1

python3 tools/check-ram-code.py "$elf" | tee "$log"
check=${PIPESTATUS[0]}
want=0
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
exit 0
