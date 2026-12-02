#!/usr/bin/env bash
set -u
bin=marv-v2-firmware
cd "$(dirname "$0")/.." || exit 1

usage() {
    cat <<'USAGE'
Usage: tools/check.sh [--negative]
Every gate that needs no hardware, stopping at the first failing step:
  0. docs         README.md is the only tracked Markdown, at most 60 lines, and links only to tracked files
  1. host-clippy  cargo host-clippy -p fw-core -p fw-flight -p fw-settings -- -D warnings
  2. firmware-clippy  cargo clippy --release --bin marv-v2-firmware -- -D warnings
  3. host-test    cargo host-test -p fw-core -p fw-flight -p fw-settings
  4. build        cargo clean --release -p marv-v2-firmware, then cargo build --release (no features)
  5. gates        tools/gates.sh on that ELF (the gates tools/run.sh applies before flashing)
--negative also builds each static negative control alone and requires its tool to fail:
  ram-negative, rodata-negative, psram-negative  tools/check-ram-code.py exits 1
  save-irq-negative                              tools/stack-chain.py --gate exits nonzero
Nothing is flashed. Exit 0 only if every step gave the required result.
USAGE
}

fail() {
    echo "check: FAILED at step: $1" >&2
    exit 1
}

negative=0
readme_max_lines=60
case "${1:-}" in
    "") ;;
    --negative) negative=1 ;;
    -h|--help) usage; exit 0 ;;
    *) usage >&2; exit 2 ;;
esac

build() {
    cargo clean --release -p "$bin" -q || return $?
    cargo build --release --bin "$bin" ${1:+--features "$1"}
}

target_dir="$(cargo metadata --format-version 1 --no-deps | sed -n 's/.*"target_directory":"\([^"]*\)".*/\1/p')"
elf="${target_dir:?cargo metadata gave no target directory}/thumbv8m.main-none-eabihf/release/${bin}"

echo "== step 0: docs"
tracked_markdown="$(git ls-files '*.md')"
[ "$tracked_markdown" = "README.md" ] || fail "docs: tracked Markdown other than README.md: $(echo $tracked_markdown)"
readme_lines="$(wc -l < README.md)"
[ "$readme_lines" -le "$readme_max_lines" ] || fail "docs: README.md has $readme_lines lines, at most $readme_max_lines"
for target in $(grep -oE '(\]\(|(src|href)=")[^)"#]+' README.md | sed -E 's/^(\]\(|(src|href)=")//' | grep -vE '^https?://'); do
    [ -n "$(git ls-files "$target")" ] || fail "docs: README.md links to $target, which is not tracked"
done
echo "== step 1: host-clippy"
cargo host-clippy -p fw-core -p fw-flight -p fw-settings -- -D warnings || fail "host-clippy"
echo "== step 2: firmware-clippy"
cargo clippy --release --bin "$bin" -- -D warnings || fail "firmware-clippy"
echo "== step 3: host-test"
cargo host-test -p fw-core -p fw-flight -p fw-settings || fail "host-test"
echo "== step 4: build (no features)"
build "" || fail "build"
echo "== step 5: gates"
work="$(mktemp -d)"
tools/gates.sh "$elf" "$work/check-gates.log" "" || fail "gates"

if [ "$negative" -eq 1 ]; then
    for feature in ram-negative rodata-negative psram-negative save-irq-negative; do
        echo "== negative control: $feature"
        build "$feature" || fail "negative build $feature"
        if [ "$feature" = save-irq-negative ]; then
            python3 tools/stack-chain.py "$elf" --gate >"$work/check-$feature.log" 2>&1
            status=$?
            [ "$status" -ne 0 ] && grep -q 'settings::save' "$work/check-$feature.log"
            named=$?
            echo "negative $feature: stack-chain.py --gate exit $status (nonzero required), names settings::save: $([ "$named" -eq 0 ] && echo yes || echo no)"
            { [ "$status" -ne 0 ] && [ "$named" -eq 0 ]; } || fail "negative control $feature passed its tool"
        else
            python3 tools/check-ram-code.py "$elf" >"$work/check-$feature.log" 2>&1
            status=$?
            echo "negative $feature: check-ram-code.py exit $status (1 required)"
            [ "$status" -eq 1 ] || fail "negative control $feature did not fail its tool"
        fi
    done
fi
echo "check: all steps passed"
