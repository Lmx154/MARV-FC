#!/usr/bin/env bash
set -u
elf="${1:?usage: tools/gates.sh <elf> <log> [features]}"
log="${2:?usage: tools/gates.sh <elf> <log> [features]}"
features="${3:-}"
cd "$(dirname "$0")/.." || exit 1

: >"$log"
tools/arch.sh "$elf" "$log" "$features" || exit $?
tools/res.sh "$elf" "$log" "$features" || exit $?
exit 0
