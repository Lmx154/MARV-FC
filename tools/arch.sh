#!/usr/bin/env bash
set -u
elf="${1:?usage: tools/arch.sh <elf> <log> [features]}"
log="${2:?usage: tools/arch.sh <elf> <log> [features]}"
features="${3:-}"
cd "$(dirname "$0")/.." || exit 1

ram_out="$(mktemp)"
ratchet=()
[ -z "$features" ] && ratchet=(--panic-ratchet)
est=()
ctl=()
for f in ${features//,/ }; do
    [[ "$f" == est-* ]] && est+=(--est "${f#est-}")
    [[ "$f" == ctl-* ]] && ctl+=(--ctl "${f#ctl-}")
done
hil=()
[[ " ${features//,/ } " == *" hil "* ]] && hil=(--hil)
[[ " ${features//,/ } " == *" hil-motor-negative "* ]] && hil=(--hil)
python3 tools/check-ram-code.py "$elf" "${ratchet[@]}" "${hil[@]}" "${est[@]}" "${ctl[@]}" | tee -a "$log" "$ram_out"
check=${PIPESTATUS[0]}
want=0
[[ " ${features//,/ } " == *" ram-negative "* ]] && want=1
[[ " ${features//,/ } " == *" rodata-negative "* ]] && want=1
if [ "$check" -ne "$want" ]; then
    echo "check-ram-code: exit $check, $want required: not flashed" | tee -a "$log"
    rm -f "$ram_out"
    exit 3
fi
if [ "$want" -eq 1 ] && ! grep -q '^FAIL check-ram-code: core 1 closure | ' "$ram_out"; then
    echo "check-ram-code: exit 1 without the core 1 closure FAIL line: not flashed" | tee -a "$log"
    rm -f "$ram_out"
    exit 3
fi
rm -f "$ram_out"
if [ "$want" -eq 0 ]; then
    python3 tools/place.py --check "$elf" --map "$elf.map" "${est[@]}" | tee -a "$log"
    place=${PIPESTATUS[0]}
    if [ "$place" -ne 0 ]; then
        echo "place: exit $place, 0 required: not flashed" | tee -a "$log"
        exit 3
    fi
fi
python3 tools/stack-chain.py "$elf" --gate-arch | tee -a "$log" | sed -n '/^gates:/,$p'
gates=${PIPESTATUS[0]}
if [ "$gates" -ne 0 ]; then
    echo "stack-chain: exit $gates, 0 required: not flashed" | tee -a "$log"
    exit 3
fi
exit 0
