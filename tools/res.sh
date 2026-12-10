#!/usr/bin/env bash
set -u
elf="${1:?usage: tools/res.sh <elf> <log> [features]}"
log="${2:?usage: tools/res.sh <elf> <log> [features]}"
features="${3:-}"
cd "$(dirname "$0")/.." || exit 1

python3 tools/stack-chain.py "$elf" --gate-res | tee -a "$log" | sed -n '/^gates:/,$p'
gates=${PIPESTATUS[0]}
if [ "$gates" -ne 0 ]; then
    echo "stack-chain: exit $gates, 0 required: not flashed" | tee -a "$log"
    exit 3
fi
est=()
budget=(--budget tools/mem-budget.toml)
for f in ${features//,/ }; do
    if [[ "$f" == est-* ]]; then
        est+=(--est "${f#est-}")
    else
        budget=()
    fi
done
python3 tools/mem-ledger.py "$elf" "${budget[@]}" "${est[@]}" | tee -a "$log"
ledger=${PIPESTATUS[0]}
if [ "$ledger" -ne 0 ]; then
    echo "mem-ledger: exit $ledger, 0 required: not flashed" | tee -a "$log"
    exit 3
fi
exit 0
