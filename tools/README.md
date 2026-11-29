# tools

Part of [MARV V2 firmware](../README.md)

`run.sh` builds, guards, flashes and runs; the Python scripts read the linked ELF: the guard that keeps the flight core's code out of flash, the SRAM ledger and the static stack depth.

| File | What it does |
|---|---|
| `run.sh` | Builds release, runs the guard, flashes through the debug probe with `probe-rs`, runs for a timeout, prints the report lines and keeps the full log under `logs/` |
| `check-ram-code.py` | Static check of the linked ELF: nothing core 1 can reach may lie in flash or PSRAM |
| `mem-ledger.py` | Every byte of the 532 480 B of SRAM in one class (core 1's code and constants, core 0's, `.data`, the task pools, the estimators, stacks, the residual), and the line "closure constants in XIP" (R3': 0); `--budget tools/mem-budget.toml` fails when a class exceeds its budget, the unallocated SRAM falls under the reserve, or that line is above 0; `--audit` prints the placement audit of [docs/memory-audit-20261129.md](../docs/memory-audit-20261129.md) |
| `stack-chain.py` | Static worst-case stack depth per root (thread base and each task, `SWI_IRQ_0`, `SWI_IRQ_1`, every interrupt with its 108 B frame, core 1 from its entry `core1_startup`), with the worst chain and its frames; indirect calls and recursion it cannot bound are listed as UNBOUNDED. `--gate` exits 1 when core 1's chain + 2 048 B exceeds its stack (G3), core 0's computed chain exceeds the floor in `memory.x`'s stack ASSERT (26 204 B), `SWI_IRQ_0` with its frame exceeds 9 400 B, or (S4) `settings::save`, `reload`, `guarded` or `load_from_flash` is reachable from any interrupt (negative control: feature `save-irq-negative`) |
| `place.py` | `--write` generates `memory-ram-code.x` (repository root), one `*(.text.<section>*)` line per function of the core-1 closure and the XIP-off closure, section names from the link map `build.rs` writes next to the ELF (`<elf>.map`); crate hashes written `Cs*_`, the union over `--build <name>:<elf>` builds (positive ones only); and `memory-ram-rodata.x`, one `<archive>(.rodata .rodata.*)` line per archive (rlib, or the binary crate's objects) that owns a function of those closures (data roots included) or a constant they reach, a merged string counted to the archive of what refers to it, plus `fw_settings` (kept in SRAM by I5), the union over the same builds. `--check <elf>` exits 1 when a closure function matches no line of the manifest or of `sram-keep.x`, a `sram-keep.x` line matches nothing, the over-capture passes 2 048 B, an archive of the closures has no rodata line, the rodata lines name archives outside the set holding more than 2 048 B of constants, or a `.rodata` input section of the map lies on the wrong side of `.ram_text`. `memory.x` includes the three in `.ram_text`; the other archives' constants go to `.rodata` in flash (R3', [docs/resources.md](../docs/resources.md) rule 10) |
| `mem-budget.toml` | The SRAM budget `mem-ledger.py --budget` checks (initial, set 2026-11-29 from 5d43f3e; set again at placement I1, I2, I3 and I4) |

```mermaid
flowchart LR
  r["run.sh"] --> b["cargo build --release"] --> c["check-ram-code.py"]
  c -- "ok" --> g["stack-chain.py --gate"]
  g -- "ok" --> f["probe-rs run"]
  g -- "not ok" --> e
  c -- "not ok" --> e["exit 3"]
```

## run.sh

`[FEATURES=<features>] [ATTACH=1] [NO_CATCH_HARDFAULT=1] tools/run.sh [seconds, default 120]`

| Exit | Meaning |
|---|---|
| 124 | Normal end (the firmware runs until the timeout) |
| 3 | Guard result was not the expected one; nothing flashed |
| 1 | Probe lost contact, or a build error |

`ATTACH=1` reads the log of the running image without flashing. `NO_CATCH_HARDFAULT=1` lets the watchdog reset the board on a
HardFault. The script takes a probe lock so two runs wait for each other.

## check-ram-code.py

`python3 tools/check-ram-code.py <elf>`. From the flight core's roots (its entry `core1_startup`, which runs `spawn_core1`'s closure and `core1_main`, and its interrupt handlers) it follows
branches, address constants and the pointers inside constants. Exit 0 pass, 1 a reachable function, data object or constant in
the flash or PSRAM window (printed with its call chain, a data object with its symbol), 2 tool error. With feature `ram-negative`, `rodata-negative` (core 1 reads a constant of an archive whose constants are in flash) or `psram-negative` it must
fail. It also checks the XIP-off closure, from every function in `.data` (the flash and PSRAM-window routines), with no
panic exemption, and the data roots (`flight::STEER_CORE`, `VERT`, `STEER`, `LEARNER`, shared with `mem-ledger.py`);
`--by-archive` prints both closures per archive of the link map. Needs python3 and `arm-none-eabi-readelf`/`objdump`.

Nodes: [build and test](../docs/build-and-test.md), [architecture](../docs/architecture.md). Back to the [README](../README.md).
