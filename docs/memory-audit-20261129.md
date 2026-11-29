# SRAM audit, 2026-11-29: what runs from RAM, and what has to

Part of [MARV V2 firmware](../README.md)

Version 1, 2026-11-29. Measurement only: nothing in the firmware or `memory.x` changed. Answers the owner's question "what actually benefits from running on RAM and what doesn't" for the M5 release ELF (code of `mem-arch` 5d43f3e, `thumbv8m.main-none-eabihf/release/marv-v2-firmware`). Companions: [resources.md](resources.md) R1 to R5 (the rules), `tools/mem-ledger.py` (the table below, and `--budget`), `tools/stack-chain.py` (the stack), `tools/check-ram-code.py` (the closure both use).

Regenerate: `python3 tools/mem-ledger.py <elf> --audit` prints the tables of this page (from "Every byte" down); the rules that classify mutable statics are `DATA_RULES` in that script, written from `src/*.rs` and `src/psram.rs` (P1 to P6).

## Classes

| Class | Meaning |
|---|---|
| MUST-SRAM | Core 1's closure (code and constants it can reach, R1: no XIP access after `core1_main` starts); the XIP-off path (code that runs while the flash is detached: the routines kept in `.data`, and the buffers handed to the boot ROM); data written by an interrupt, accessed on `SWI_IRQ_0` or atomically or across cores (an atomic read-modify-write outside 0x20000000-0x20082000 hangs the core, RP2350 datasheet 2.1.6.2), or a DMA target |
| FLASH-OK | Read-only (code or constant), reached by core 0 only and not on the XIP-off path: it would run correctly from flash through the XIP cache. Cost of moving it: cache-miss latency on core 0 (a `core-0 interrupt path` note marks what also runs in a core-0 interrupt) |
| PSRAM-CANDIDATE | Mutable bulk data, core 0 thread mode only, no atomic, no interrupt, no DMA, optional for arming; meets the PSRAM rules P2 to P6 of `src/psram.rs` once it is a `PsramBuf` |
| UNKNOWN | The evidence is not in the ELF or the source read here; the entry says what decides it |

## Method and limits

- Core 1's closure is `check-ram-code.py`'s `reach` (284 functions, 196 782 B; plus the 11 long-branch thunks to panic and defmt functions that sit in `.ram_text` and that core 1 calls: 196 892 B). Data in the closure is the objects whose address the reached code forms, and the pointers inside them.
- Its blind spot: a pointer handed over at run time. Core 0 builds the estimators' storage (`flight::STEER_CORE`, `VERT`, `STEER`, `LEARNER`, 40 824 B) and core 1 uses it every IMU sample, but no core-1 code forms their address. They are classified by hand (MUST-SRAM) from `src/flight.rs`.
- The XIP-off path is found from the functions whose symbol is in `.data`: `embassy_rp::flash::ram_helpers::write_flash_inner` (68 B), `qmi_psram::rp2350::direct_transfer` (1 418 B) and `write_window` (304 B). The closure from them reaches no other function and no constant. The rest of the flash routines (`flash_range_erase` and `flash_range_program`) stay in flash and call boot-ROM entry points through pointers.
- Mutable statics below 256 B are not classified one by one and count as MUST-SRAM (4 082 B). Constants are classified by the closure's extents; an object with no symbol takes the extent up to the next symbol (at most 4 096 B), so the split of the 64 048 B of constants is exact only as far as that reaches.
- "Core 0 only" for code means: not in core 1's closure. The memory.x globs put such code in SRAM by the name of its module (`fw_flight::imu` also holds `ImuCells::read`, which core 0 runs).
- FLASH-OK assumes core 0's interrupts are masked during every XIP-off window (embassy-rp's blocking flash calls hold a critical section); a handler in flash that ran during one would fault. Not checked here.

## Result



## What this says

1. About four fifths of the SRAM must be SRAM: 422 478 B (79.3 %). Core 1 alone owns 329 338 B (61.9 %): its closure's code 196 892 B and constants 12 086 B, and 120 360 B of data (the estimators 40 824, `imu1` task pool 30 640, `flight::LOG` 16 440, its stack 16 416, `imu2` pool 13 928, `esc` pool 1 448, `fbeat` pool 152, its vector table 512). The core-0 task pools (53 648 B) have an atomic task header each. Nothing else of size is movable by placement alone.
2. FLASH-OK is 71 304 B (13.4 % of the SRAM): 19 342 B of code and 51 962 B of constants that only core 0 reads. The code part is what the `memory.x` globs catch by module name (`fw_flight::imu` 6 602 B, `embassy_rp::pio` 4 398, `fw_flight::eskf` 2 960, `embassy_sync` 1 952); the constants part is bigger but `memory.x` places every `.rodata` by one glob (`*(.rodata .rodata.*)`, with the ASSERT `__erodata == __srodata`), so a split by object needs a different mechanism than a glob. This audit says what a split would free, not how to do it.
3. PSRAM does not help much by placement: 2 008 B is a candidate (`sd::SIZES`), 4 264 B is unknown (`sd::HEADER`, `sd::READ_BUF`, two USB descriptor buffers). The big core-0 statics are task pools, and the bulk is inside the futures (`sd` 19 496 B, `rc` 7 128, `usb_link` 7 000, `gnss` 5 928): locals held across an `await`. Moving that bulk would mean moving the big locals out of the futures into `PsramBuf` statics; what the futures hold is not measured here (needs the DWARF types or `-Zprint-type-sizes`).
4. `memory.x`'s hand-derived stack chains (`:173-177`) do not match this ELF: see `tools/stack-chain.py` (thread base 56 B, not 240; main task 3 072 B, not 4 384; `steer_core` holds 17 592 B, not 16 668). The conclusion holds (the budget is the larger chain, and it fits); the figures in the comment are stale.

## Every byte, by class and by symbol


ELF `/tmp/claude-1000/arch-m5/tx-perf-m1-m5/thumbv8m.main-none-eabihf/release/marv-v2-firmware`; SRAM 532480 B; 223 symbols of 256 B or more, 429092 B.

Symbols of 256 B or more, by placement class:

| Placement class | Symbols | Bytes |
|---|---:|---:|
| MUST-SRAM | 194 | 392442 |
| FLASH-OK | 24 | 30378 |
| PSRAM-CANDIDATE | 1 | 2008 |
| UNKNOWN | 4 | 4264 |
| total | 223 | 429092 |

Every byte of the SRAM, by placement class (the symbols above, and the rest of each region by the same rule; a mutable static below 256 B is counted MUST-SRAM, not audited one by one):

| Placement class | Bytes | Of which |
|---|---:|---|
| MUST-SRAM | 422478 | code in .ram_text 196892 (core 1's closure 196892, the XIP-off path 0), constants 12086 (core 1's 12086, the XIP-off path 0), .data/.bss/.uninit 213500 (the .data routines of the XIP-off path included) (209418 in symbols of 256 B or more, 4082 below) |
| FLASH-OK | 71304 | code 19342, constants 51962 (core 0 only, not on the XIP-off path) |
| PSRAM-CANDIDATE | 2008 | mutable core-0 thread-mode data |
| UNKNOWN | 4264 | mutable data whose DMA or timing use is not verified |
| not a symbol | 32426 | alignment gaps in .ram_text 98, padding between sections 392, core 0 stack 31936 (the residual) |
| total | 532480 | |

### MUST-SRAM: 194 symbols, 392442 B

| Size | Section | Symbol | Who reaches it | Why |
|---:|---|---|---|---|
| 30640 | .bss data | `marv_v2_firmware::imu1::task::POOL` | task pool (core-1 closure) | TaskStorage header: its state word is updated atomically (an atomic RMW outside 0x20000000-0x20082000 hangs, RP2350 2.1.6.2); the futures hold the task's DMA and interrupt-shared buffers |
| 19496 | .bss data | `marv_v2_firmware::sd::task::POOL` | task pool | TaskStorage header: its state word is updated atomically (an atomic RMW outside 0x20000000-0x20082000 hangs, RP2350 2.1.6.2); the futures hold the task's DMA and interrupt-shared buffers |
| 17576 | .bss data | `marv_v2_firmware::flight::STEER_CORE` | core 1 (pointer handed over by core 0) | the estimators' state: built by core 0, then read and written by core 1 at every IMU sample; the closure cannot see a pointer handed over at run time |
| 17576 | .bss data | `marv_v2_firmware::flight::VERT` | core 1 (pointer handed over by core 0) | the estimators' state: built by core 0, then read and written by core 1 at every IMU sample; the closure cannot see a pointer handed over at run time |
| 16440 | .data data | `marv_v2_firmware::flight::LOG` | cross-core ring (core 1 writes, core 0 reads) (core-1 closure) | the flight log ring: head and tail atomics, core 1 the producer |
| 16416 | .bss data | `marv_v2_firmware::CORE1_STACK` | core 1 stack | core 1's stack: core 1 may not touch XIP or PSRAM (R1) |
| 15748 | .ram_text code | `<fw_flight::eskf::EskfN<402> as fw_flight::gnc::Estimator>::update` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 13928 | .bss data | `marv_v2_firmware::imu2::task::POOL` | task pool (core-1 closure) | TaskStorage header: its state word is updated atomically (an atomic RMW outside 0x20000000-0x20082000 hangs, RP2350 2.1.6.2); the futures hold the task's DMA and interrupt-shared buffers |
| 12289 | .bss data | `marv_v2_firmware::settings::BUFS` | XIP-off path: boot-ROM buffer | the three staging sectors handed to the boot ROM's flash erase and program with XIP off; PSRAM is unreachable then (QMI in direct mode, P4) |
| 11608 | .ram_text code | `fw_flight::tagged::<<fw_flight::imu::ImuTask<marv_v2_firmware::imu2::Lsm6dsk320xAdapter, marv_v2_firmware::...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 10826 | .ram_text code | `<fw_flight::imu::ImuTask<marv_v2_firmware::imu1::Icm45686Adapter, marv_v2_firmware::imu1::SpinDelay, marv_v...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 8192 | .uninit data | `defmt_rtt::BUFFER` | debug probe (RTT up-buffer), both cores, interrupts | the probe reads it over SWD by the _SEGGER_RTT control block; written under a critical section from any context |
| 8176 | .ram_text code | `<marv_v2_firmware::flight::Stepper as fw_flight::imu::SampleSink>::sample` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 8016 | .ram_text code | `libm::math::rem_pio2_large::rem_pio2_large` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 7128 | .bss data | `marv_v2_firmware::rc::task::POOL` | task pool | TaskStorage header: its state word is updated atomically (an atomic RMW outside 0x20000000-0x20082000 hangs, RP2350 2.1.6.2); the futures hold the task's DMA and interrupt-shared buffers |
| 7076 | .ram_text code | `<fw_flight::step::Flight<&mut fw_flight::eskf_out::SteerMix<402>, fw_flight::pid::CascadedPid, fw_flight::a...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 7000 | .bss data | `marv_v2_firmware::usb_link::POOL` | task pool | TaskStorage header: its state word is updated atomically (an atomic RMW outside 0x20000000-0x20082000 hangs, RP2350 2.1.6.2); the futures hold the task's DMA and interrupt-shared buffers |
| 5928 | .bss data | `marv_v2_firmware::gnss::task::POOL` | task pool | TaskStorage header: its state word is updated atomically (an atomic RMW outside 0x20000000-0x20082000 hangs, RP2350 2.1.6.2); the futures hold the task's DMA and interrupt-shared buffers |
| 5346 | .ram_text code | `<fw_flight::hands_off::HandsOff>::step` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 4872 | .ram_text code | `<fw_flight::eskf_out::EskfSteer as fw_flight::gnc::Estimator>::update` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 4097 | .bss data | `<marv_v2_firmware::gnss::GnssAdapter>::new::RX_BUF` | IRQ-written (UART1_IRQ) | BufferedUart's receive ring, written by the UART1 interrupt |
| 3580 | .ram_text code | `marv_v2_firmware::esc::driver` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 2976 | .ram_text code | `<fw_flight::pid::CascadedPid as fw_flight::gnc::Controller>::update` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 2904 | .bss data | `marv_v2_firmware::mag::task::POOL` | task pool | TaskStorage header: its state word is updated atomically (an atomic RMW outside 0x20000000-0x20082000 hangs, RP2350 2.1.6.2); the futures hold the task's DMA and interrupt-shared buffers |
| 2888 | .bss data | `marv_v2_firmware::logger::task::POOL` | task pool | TaskStorage header: its state word is updated atomically (an atomic RMW outside 0x20000000-0x20082000 hangs, RP2350 2.1.6.2); the futures hold the task's DMA and interrupt-shared buffers |
| 2848 | .bss data | `marv_v2_firmware::flight::LEARNER` | core 1 (pointer handed over by core 0) | the estimators' state: built by core 0, then read and written by core 1 at every IMU sample; the closure cannot see a pointer handed over at run time |
| 2824 | .bss data | `marv_v2_firmware::flight::STEER` | core 1 (pointer handed over by core 0) | the estimators' state: built by core 0, then read and written by core 1 at every IMU sample; the closure cannot see a pointer handed over at run time |
| 2798 | .ram_text code | `<icm45686::plan::Plan>::with_capacity` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 2768 | .ram_text code | `<embassy_executor::raw::TaskStorage<marv_v2_firmware::esc::__task_task::__task_task_inner_function::{closur...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 2672 | .bss data | `marv_v2_firmware::baro::task::POOL` | task pool | TaskStorage header: its state word is updated atomically (an atomic RMW outside 0x20000000-0x20082000 hangs, RP2350 2.1.6.2); the futures hold the task's DMA and interrupt-shared buffers |
| 2148 | .ram_text code | `<fw_flight::motor_learn::Learner>::update` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 2136 | .ram_text code | `<fw_flight::alloc::CardAllocator as fw_flight::gnc::Allocator>::allocate` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 2086 | .ram_text code | `<fw_flight::esc::Esc>::frames` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 2040 | .ram_text code | `<fw_flight::guidance::LegGuidance>::step` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 1946 | .ram_text code | `<icm45686::Icm45686<embedded_hal_bus::spi::exclusive::ExclusiveDevice<embassy_rp::spi::Spi<embassy_rp::peri...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 1752 | .bss data | `marv_v2_firmware::supervisor::POOL` | task pool | TaskStorage header: its state word is updated atomically (an atomic RMW outside 0x20000000-0x20082000 hangs, RP2350 2.1.6.2); the futures hold the task's DMA and interrupt-shared buffers |
| 1720 | .ram_text code | `libm::math::sinf::sinf` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 1704 | .ram_text code | `<lsm6dsk320x::config::Config>::plan` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 1620 | .ram_text code | `<fw_flight::notch::Notch>::set_rotor_hz` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 1596 | .ram_text code | `fw_flight::eskf_n0::covariance_predict` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 1592 | .ram_text code | `libm::math::cosf::cosf` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 1554 | .ram_text code | `fw_flight::eskf_n0::fuse` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 1508 | .ram_text code | `<fw_flight::notch::Notch>::apply` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 1480 | .ram_text code | `libm::math::powf::powf` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 1448 | .bss data | `marv_v2_firmware::esc::task::POOL` | task pool (core-1 closure) | TaskStorage header: its state word is updated atomically (an atomic RMW outside 0x20000000-0x20082000 hangs, RP2350 2.1.6.2); the futures hold the task's DMA and interrupt-shared buffers |
| 1424 | .data data | `marv_v2_firmware::store::PARAMS` | SWI_IRQ_0 and thread mode | rc.rs reads and writes parameters through store::with on SWI_IRQ_0 (P2) |
| 1422 | .ram_text code | `<embassy_rp::pio::StateMachine<embassy_rp::peripherals::PIO2, 0>>::set_config` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 1418 | .data code | `qmi_psram::rp2350::direct_transfer` | XIP-off routine | runs while XIP is off: flash erase/program, the PSRAM window re-programming |
| 1410 | .ram_text code | `compiler_builtins::mem::memmove` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 1392 | .ram_text code | `libm::math::tanf::tanf` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 1366 | .ram_text code | `<fw_flight::esc::Esc>::record` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 1306 | .ram_text code | `icm45686::owned::owned_registers` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 1272 | .bss data | `marv_v2_firmware::batt::task::POOL` | task pool | TaskStorage header: its state word is updated atomically (an atomic RMW outside 0x20000000-0x20082000 hangs, RP2350 2.1.6.2); the futures hold the task's DMA and interrupt-shared buffers |
| 1262 | .ram_text code | `<embedded_hal_bus::spi::exclusive::ExclusiveDevice<embassy_rp::spi::Spi<embassy_rp::peripherals::SPI0, emba...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 1262 | .ram_text code | `<embedded_hal_bus::spi::exclusive::ExclusiveDevice<embassy_rp::spi::Spi<embassy_rp::peripherals::SPI1, emba...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 1248 | .ram_text code | `lsm6dsk320x::fifo::fifo_words_per_second_mhz` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 1196 | .ram_text code | `<fw_flight::step::StickShaper>::setpoint` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 1172 | .ram_text code | `<fw_flight::imu::ImuTask<marv_v2_firmware::imu1::Icm45686Adapter, marv_v2_firmware::imu1::SpinDelay, marv_v...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 1150 | .ram_text code | `<marv_v2_firmware::imu2::Lsm6dsk320xAdapter>::init::<fw_flight::imu::CountingDelay<marv_v2_firmware::imu1::...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 1116 | .ram_text code | `<fw_flight::gate::Gate>::apply` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 1070 | .ram_text code | `<dshot::pio_dshot::PioDshot<embassy_rp::peripherals::PIO2> as core::ops::drop::Drop>::drop` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 1060 | .ram_text code | `<fw_core::health::Health>::step` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 1056 | .ram_text code | `fw_flight::eskf_n0::fuse_position` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 1012 | .ram_text code | `<fw_flight::imu::ImuTask<marv_v2_firmware::imu2::Lsm6dsk320xAdapter, marv_v2_firmware::imu1::SpinDelay, ()>...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 1008 | .ram_text code | `<icm45686::Icm45686<embedded_hal_bus::spi::exclusive::ExclusiveDevice<embassy_rp::spi::Spi<embassy_rp::peri...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 968 | .ram_text code | `compiler_builtins::float::div::__divdf3` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 962 | .ram_text code | `<lsm6dsk320x::config::Config>::owned_registers` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 952 | .bss data | `marv_v2_firmware::led::task::POOL` | task pool | TaskStorage header: its state word is updated atomically (an atomic RMW outside 0x20000000-0x20082000 hangs, RP2350 2.1.6.2); the futures hold the task's DMA and interrupt-shared buffers |
| 944 | .ram_text code | `<fw_flight::guidance::LegGuidance>::enter` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 940 | .ram_text code | `<fw_flight::step::Flight<&mut fw_flight::eskf_out::SteerMix<402>, fw_flight::pid::CascadedPid, fw_flight::a...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 920 | .ram_text code | `<fw_core::xcore::LogProducer<16384>>::push_with::<<marv_v2_firmware::flight::Stepper>::log_learner::{closur...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 912 | .ram_text code | `<lsm6dsk320x::Lsm6dsk320x<embedded_hal_bus::spi::exclusive::ExclusiveDevice<embassy_rp::spi::Spi<embassy_rp...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 904 | .ram_text code | `compiler_builtins::float::add::__adddf3` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 878 | .ram_text code | `<marv_v2_firmware::imu1::Icm45686Adapter>::init::<fw_flight::imu::CountingDelay<marv_v2_firmware::imu1::Spi...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 872 | .bss data | `marv_v2_firmware::usb_device::POOL` | task pool | TaskStorage header: its state word is updated atomically (an atomic RMW outside 0x20000000-0x20082000 hangs, RP2350 2.1.6.2); the futures hold the task's DMA and interrupt-shared buffers |
| 866 | .ram_text code | `compiler_builtins::int::specialized_div_rem::u64_div_rem` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 844 | .ram_text code | `<lsm6dsk320x::Lsm6dsk320x<embedded_hal_bus::spi::exclusive::ExclusiveDevice<embassy_rp::spi::Spi<embassy_rp...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 842 | .ram_text code | `<core::future::poll_fn::PollFn<marv_v2_firmware::flight_latency::measured<fw_flight::tagged<<fw_flight::imu...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 832 | .ram_text code | `<fw_flight::eskf::EskfN<402>>::integrate` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 828 | .ram_text code | `fw_flight::step::learn_msg` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 824 | .ram_text code | `<icm45686::Icm45686<embedded_hal_bus::spi::exclusive::ExclusiveDevice<embassy_rp::spi::Spi<embassy_rp::peri...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 808 | .ram_text code | `<fw_flight::eskf::EskfN<402>>::fuse_vertical_masked` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 796 | .ram_text code | `<marv_v2_firmware::flight::Stepper>::new` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 790 | .ram_text code | `<fw_core::xcore::LogProducer<16384>>::push_with::<<marv_v2_firmware::flight::Stepper as fw_flight::imu::Sam...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 790 | .ram_text code | `marv_v2_firmware::core1_main` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 784 | .ram_text code | `compiler_builtins::float::mul::__muldf3` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 776 | .data data | `marv_v2_firmware::esc::ESC` | cross-core seqlock (core 1 writes) (core-1 closure) | Seqlock<EscStatus>: the esc task on core 1 publishes |
| 768 | .ram_text rodata | `.Lanon.cd3f3ee022ba7a825d1a3f50fe1da79c.43` | core-1 closure | constant core 1 reads with no XIP access (R1) |
| 758 | .ram_text code | `<fw_core::xcore::LogProducer<16384>>::push_with::<<marv_v2_firmware::flight::Stepper>::log_nav::{closure#1}>` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 752 | .ram_text code | `<fw_flight::imu::ImuTask<marv_v2_firmware::imu2::Lsm6dsk320xAdapter, marv_v2_firmware::imu1::SpinDelay, ()>...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 738 | .ram_text code | `<fw_core::xcore::LogProducer<16384>>::push_with::<<marv_v2_firmware::flight::Stepper>::log_learner::{closur...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 724 | .ram_text code | `<fw_flight::step::Flight<&mut fw_flight::eskf_out::SteerMix<402>, fw_flight::pid::CascadedPid, fw_flight::a...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 722 | .ram_text code | `<fw_core::xcore::LogProducer<16384>>::push_with::<<marv_v2_firmware::flight::Stepper as fw_flight::imu::Sam...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 706 | .ram_text code | `<icm45686::Icm45686<embedded_hal_bus::spi::exclusive::ExclusiveDevice<embassy_rp::spi::Spi<embassy_rp::peri...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 702 | .ram_text code | `<fw_core::xcore::LogProducer<16384>>::push_with::<<marv_v2_firmware::flight::Stepper as fw_flight::imu::Sam...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 700 | .ram_text code | `<fw_core::xcore::LogProducer<16384>>::push_with::<<marv_v2_firmware::flight::Stepper>::log_nav::{closure#5}>` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 700 | .ram_text code | `fw_flight::step::encode_step` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 694 | .ram_text code | `<fw_core::xcore::LogProducer<16384>>::push_with::<<marv_v2_firmware::flight::Stepper>::log_nav::{closure#0}>` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 674 | .ram_text code | `<fw_core::xcore::LogProducer<16384>>::push_with::<<marv_v2_firmware::flight::Stepper>::log_nav::{closure#3}>` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 674 | .ram_text code | `<fw_core::xcore::LogProducer<16384>>::push_with::<<marv_v2_firmware::flight::Stepper>::log_nav::{closure#4}>` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 666 | .ram_text code | `<fw_core::xcore::LogProducer<16384>>::push_with::<<marv_v2_firmware::flight::Stepper>::log_nav::{closure#6}>` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 664 | .ram_text code | `fw_flight::eskf_n0::nominal_step` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 662 | .ram_text code | `<fw_core::xcore::LogProducer<16384>>::push_with::<<marv_v2_firmware::flight::Stepper>::log_nav::{closure#2}>` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 660 | .ram_text code | `compiler_builtins::mem::memcpy` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 652 | .data data | `marv_v2_firmware::TEXTS` | SWI_IRQ_0 and thread mode | rc.rs calls text() and take_text() on SWI_IRQ_0; PSRAM is for thread mode only (P2) |
| 640 | .ram_text code | `<fw_flight::imu::ImuTask<marv_v2_firmware::imu1::Icm45686Adapter, marv_v2_firmware::imu1::SpinDelay, marv_v...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 640 | .data data | `marv_v2_firmware::flight::FLIGHT_GDN` | cross-core triple buffer / seqlock (core-1 closure) | core 0 publishes, core 1 reads (or the reverse) through atomics |
| 636 | .ram_text code | `<fw_core::xcore::LogProducer<16384>>::push_with::<<marv_v2_firmware::flight::Stepper>::push_msg::{closure#0}>` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 624 | .ram_text code | `<fw_flight::eskf::EskfN<402>>::yaw_set` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 618 | .ram_text code | `<fw_core::xcore::LogProducer<16384>>::push_with::<<marv_v2_firmware::flight::Stepper as fw_flight::imu::Sam...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 618 | .ram_text code | `<fw_core::xcore::LogProducer<16384>>::push_with::<<marv_v2_firmware::flight::Stepper as fw_flight::imu::Sam...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 594 | .ram_text code | `<fw_flight::imu::ImuTask<marv_v2_firmware::imu1::Icm45686Adapter, marv_v2_firmware::imu1::SpinDelay, marv_v...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 564 | .ram_text code | `<fw_flight::tuning::Gains>::in_range` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 560 | .bss data | `marv_v2_firmware::flight::LEARN_MAP` | cross-core triple buffer / seqlock (core-1 closure) | core 0 publishes, core 1 reads (or the reverse) through atomics |
| 554 | .ram_text code | `<icm45686::Icm45686<embedded_hal_bus::spi::exclusive::ExclusiveDevice<embassy_rp::spi::Spi<embassy_rp::peri...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 548 | .ram_text code | `core::ptr::drop_glue::<<icm45686::Icm45686<embedded_hal_bus::spi::exclusive::ExclusiveDevice<embassy_rp::sp...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 548 | .ram_text code | `<fw_flight::imu::ImuTask<marv_v2_firmware::imu2::Lsm6dsk320xAdapter, marv_v2_firmware::imu1::SpinDelay, ()>...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 538 | .ram_text code | `lsm6dsk320x::selftest::evaluate` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 538 | .ram_text code | `<embassy_rp::pio::Common<embassy_rp::peripherals::PIO2>>::try_load_program::<15>` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 536 | .ram_text code | `<fw_flight::guidance::LegGuidance>::enter_return` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 530 | .ram_text code | `lsm6dsk320x::reported_odr_mhz` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 520 | .data data | `marv_v2_firmware::mission::STATE` | SWI_IRQ_0 and thread mode | rc.rs calls mission::message and sample on SWI_IRQ_0 (P2) |
| 516 | .ram_text code | `<lsm6dsk320x::config::Config>::validate` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 512 | .ram_text code | `<dshot::frame::FrameImage>::new` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 512 | .bss data | `marv_v2_firmware::CORE1_VECTOR_TABLE` | core 1 NVIC vectors (core-1 closure) | core 1's vector table, fetched by hardware at each interrupt entry; XIP-free (R1) |
| 492 | .ram_text code | `fw_flight::step::mission_facts` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 488 | .bss data | `marv_v2_firmware::__embassy_main::POOL` | task pool | TaskStorage header: its state word is updated atomically (an atomic RMW outside 0x20000000-0x20082000 hangs, RP2350 2.1.6.2); the futures hold the task's DMA and interrupt-shared buffers |
| 474 | .ram_text code | `<core::iter::adapters::chain::Chain<core::iter::adapters::chain::Chain<core::iter::adapters::chain::Chain<c...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 460 | .ram_text code | `<fw_flight::pid::CascadedPid>::new` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 456 | .ram_text code | `<fw_flight::step::StickShaper>::attitude_setpoint` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 424 | .ram_text code | `libm::math::rem_pio2f::rem_pio2f` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 422 | .ram_text code | `dshot::capture::decode_capture` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 418 | .ram_text code | `<icm45686::Icm45686<embedded_hal_bus::spi::exclusive::ExclusiveDevice<embassy_rp::spi::Spi<embassy_rp::peri...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 416 | .data data | `marv_v2_firmware::calibration::CORE0` | SWI_IRQ_0 and thread mode | radio commands call calibration::start and cancel on SWI_IRQ_0 (actions.rs); a critical-section Mutex (P2) |
| 412 | .ram_text code | `<fw_flight::motor_learn::Learner>::highest_covered_level` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 408 | .ram_text code | `<[f32; 4]>::try_map::<core::ops::try_trait::NeverShortCircuit<u16>, <core::ops::try_trait::NeverShortCircui...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 408 | .ram_text code | `<fw_flight::hands_off::HandsOff>::start_check` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 406 | .ram_text code | `<lsm6dsk320x::selftest::SelfTestConfig>::sequence` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 400 | .ram_text code | `<fw_flight::notch::Notch>::new` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 392 | .ram_text code | `<fw_flight::pid::CascadedPid as fw_flight::gnc::Controller>::set_rotor_hz` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 384 | .ram_text code | `<icm45686::config::Config>::validate` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 384 | .bss data | `embassy_rp::gpio::BANK0_WAKERS` | IRQ-written wakers (IO_IRQ_BANK0, DMA_IRQ_0, USBCTRL_IRQ) (core-1 closure) | AtomicWaker slots the interrupt handlers write; BANK0_WAKERS is in core 1's closure |
| 380 | .ram_text code | `<embassy_executor::platform::thread::Executor>::run::<marv_v2_firmware::core1_main::{closure#0}>` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 378 | .ram_text code | `<fw_flight::eskf::EskfN<402>>::inject` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 376 | .ram_text code | `fw_flight::imu::edge_or_kick::<<marv_v2_firmware::imu1::Icm45686Adapter as fw_flight::imu::ImuAdapter>::dat...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 376 | .ram_text code | `fw_flight::imu::edge_or_kick::<<marv_v2_firmware::imu2::Lsm6dsk320xAdapter as fw_flight::imu::ImuAdapter>::...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 368 | .ram_text code | `<fw_flight::imu::ImuTask<marv_v2_firmware::imu1::Icm45686Adapter, marv_v2_firmware::imu1::SpinDelay, marv_v...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 368 | .ram_text code | `<embassy_executor::raw::TaskStorage<marv_v2_firmware::imu1::__task_task::__task_task_inner_function::{closu...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 368 | .data data | `marv_v2_firmware::flight::FLIGHT_GNSS` | cross-core triple buffer / seqlock (core-1 closure) | core 0 publishes, core 1 reads (or the reverse) through atomics |
| 364 | .ram_text code | `<fw_flight::eskf::EskfN<402>>::gnss_arrival::{closure#4}` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 364 | .ram_text code | `<embassy_rp::spi::Spi<embassy_rp::peripherals::SPI1, embassy_rp::spi::Async>>::transfer_inner::{closure#0}` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 360 | .ram_text code | `fw_flight::step::crash_terms` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 360 | .ram_text code | `libm::math::atanf::atanf` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 360 | .ram_text code | `<embassy_rp::spi::Spi<embassy_rp::peripherals::SPI0, embassy_rp::spi::Async>>::transfer_inner::{closure#0}` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 354 | .ram_text code | `fw_core::dflog::encode_lrn` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 352 | .ram_text rodata | `.Lanon.504106026656e5876bea7447f9a98433.11` | core-1 closure | constant core 1 reads with no XIP access (R1) |
| 352 | .data data | `marv_v2_firmware::imu2::CELLS` | cross-core cells (core 1 task, core 0) (core-1 closure) | ImuCells: atomics between core 0 and the IMU task |
| 352 | .data data | `marv_v2_firmware::imu1::CELLS` | cross-core cells (core 1 task, core 0) (core-1 closure) | ImuCells: atomics between core 0 and the IMU task |
| 346 | .ram_text code | `<embassy_futures::join::Join<<embassy_rp::spi::Spi<embassy_rp::peripherals::SPI1, embassy_rp::spi::Async>>:...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 344 | .ram_text code | `<embassy_futures::join::Join<<embassy_rp::spi::Spi<embassy_rp::peripherals::SPI0, embassy_rp::spi::Async>>:...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 342 | .ram_text code | `<embassy_executor::raw::TaskStorage<marv_v2_firmware::__fbeat_task::__fbeat_task_inner_function::{closure#0...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 340 | .ram_text code | `<lsm6dsk320x::Lsm6dsk320x<embedded_hal_bus::spi::exclusive::ExclusiveDevice<embassy_rp::spi::Spi<embassy_rp...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 338 | .ram_text code | `<fw_flight::imu::ImuTask<marv_v2_firmware::imu2::Lsm6dsk320xAdapter, marv_v2_firmware::imu1::SpinDelay, ()>...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 336 | .ram_text code | `<pio_core::InstructionOperands>::operands` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 334 | .ram_text code | `<lsm6dsk320x::Lsm6dsk320x<embedded_hal_bus::spi::exclusive::ExclusiveDevice<embassy_rp::spi::Spi<embassy_rp...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 326 | .ram_text code | `<icm45686::Icm45686<embedded_hal_bus::spi::exclusive::ExclusiveDevice<embassy_rp::spi::Spi<embassy_rp::peri...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 324 | .ram_text code | `<icm45686::Icm45686<embedded_hal_bus::spi::exclusive::ExclusiveDevice<embassy_rp::spi::Spi<embassy_rp::peri...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 320 | .ram_text rodata | `.Lanon.e3d7f08d2540b841e05274d5ee8a7b7e.129` | core-1 closure | constant core 1 reads with no XIP access (R1) |
| 316 | .ram_text code | `<fw_flight::hands_off::HandsOff>::go` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 312 | .ram_text code | `fw_flight::step::put_dec` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 310 | .ram_text code | `__aeabi_d2f` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 304 | .data code | `qmi_psram::rp2350::write_window` | XIP-off routine | runs while XIP is off: flash erase/program, the PSRAM window re-programming |
| 296 | .ram_text code | `<lsm6dsk320x::Lsm6dsk320x<embedded_hal_bus::spi::exclusive::ExclusiveDevice<embassy_rp::spi::Spi<embassy_rp...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 296 | .data data | `marv_v2_firmware::device::SD` | atomics, cross-task (and cross-core for IMU1/2) | Device rows: AtomicU32/AtomicBool/AtomicU8 fields, a Watch and a Signal |
| 296 | .data data | `marv_v2_firmware::device::IMU1` | atomics, cross-task (and cross-core for IMU1/2) | Device rows: AtomicU32/AtomicBool/AtomicU8 fields, a Watch and a Signal |
| 296 | .data data | `marv_v2_firmware::device::IMU2` | atomics, cross-task (and cross-core for IMU1/2) | Device rows: AtomicU32/AtomicBool/AtomicU8 fields, a Watch and a Signal |
| 296 | .data data | `marv_v2_firmware::device::MAG` | atomics, cross-task (and cross-core for IMU1/2) | Device rows: AtomicU32/AtomicBool/AtomicU8 fields, a Watch and a Signal |
| 296 | .data data | `marv_v2_firmware::device::BARO` | atomics, cross-task (and cross-core for IMU1/2) | Device rows: AtomicU32/AtomicBool/AtomicU8 fields, a Watch and a Signal |
| 296 | .data data | `marv_v2_firmware::device::BATT` | atomics, cross-task (and cross-core for IMU1/2) | Device rows: AtomicU32/AtomicBool/AtomicU8 fields, a Watch and a Signal |
| 296 | .data data | `marv_v2_firmware::device::GNSS` | atomics, cross-task (and cross-core for IMU1/2) | Device rows: AtomicU32/AtomicBool/AtomicU8 fields, a Watch and a Signal |
| 292 | .ram_text code | `<fw_flight::gate::Gate>::fall_step` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 288 | .ram_text code | `<icm45686::Icm45686<embedded_hal_bus::spi::exclusive::ExclusiveDevice<embassy_rp::spi::Spi<embassy_rp::peri...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 288 | .ram_text code | `<embassy_executor::raw::TaskStorage<marv_v2_firmware::imu2::__task_task::__task_task_inner_function::{closu...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 288 | .ram_text code | `<core::future::poll_fn::PollFn<marv_v2_firmware::flight_latency::measured<fw_flight::tagged<<fw_flight::imu...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 284 | .ram_text code | `dshot::reply::decode_reply` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 280 | .ram_text code | `<icm45686::Icm45686<embedded_hal_bus::spi::exclusive::ExclusiveDevice<embassy_rp::spi::Spi<embassy_rp::peri...` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 280 | .ram_text code | `fw_flight::eskf::yaw_h` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 266 | .ram_text code | `DMA_IRQ_0` | core-1 closure | core 1 runs it with no XIP access (R1) |
| 264 | .ram_text rodata | `.Lanon.b595215becb4fd4c41c04ca4db6ba067.1` | core-1 closure | constant core 1 reads with no XIP access (R1) |
| 264 | .data data | `marv_v2_firmware::rc::SHARED` | SWI_IRQ_0 (interrupt executor) and thread mode | rc_link runs in the SWI_IRQ_0 handler; PSRAM is for thread mode only (P2) |
| 264 | .bss data | `marv_v2_firmware::rc::SLOTS` | SWI_IRQ_0 (interrupt executor) and thread mode | rc_link runs in the SWI_IRQ_0 handler; PSRAM is for thread mode only (P2) |
| 257 | .bss data | `marv_v2_firmware::rc::RX_BUF` | IRQ-written (UART0_IRQ) | BufferedUart's rings, written by the UART0 interrupt |
| 257 | .bss data | `marv_v2_firmware::rc::TX_BUF` | IRQ-written (UART0_IRQ) | BufferedUart's rings, written by the UART0 interrupt |
| 256 | .ram_text rodata | `libm::math::generic::sqrt::RSQRT_TAB` | core-1 closure | constant core 1 reads with no XIP access (R1) |

### FLASH-OK: 24 symbols, 30378 B

| Size | Section | Symbol | Who reaches it | Why |
|---:|---|---|---|---|
| 6544 | .ram_text code | `<fw_flight::imu::ImuCells>::read` | core 0 only | core 0 only, not on the XIP-off path |
| 5580 | .ram_text rodata | `fw_settings::TABLE` | core 0 only; core-0 interrupt path | read-only, core 0 only, not read on the XIP-off path |
| 2448 | .ram_text code | `<fw_flight::eskf::EskfN<402>>::build` | core 0 only | core 0 only, not on the XIP-off path |
| 1584 | .ram_text rodata | `fw_settings::rc::TABLE` | core 0 only; core-0 interrupt path | read-only, core 0 only, not read on the XIP-off path |
| 1461 | .ram_text rodata | `core::unicode::unicode_data::cn_planes_0_3::OFFSETS` | core 0 only | read-only, core 0 only, not read on the XIP-off path |
| 1422 | .ram_text code | `<embassy_rp::pio::StateMachine<embassy_rp::peripherals::PIO0, 0>>::set_config` | core 0 only; core-0 interrupt path | core 0 only, not on the XIP-off path; runs in a core-0 interrupt, so XIP-cache misses add latency there |
| 1422 | .ram_text code | `<embassy_rp::pio::StateMachine<embassy_rp::peripherals::PIO1, 1>>::set_config` | core 0 only | core 0 only, not on the XIP-off path |
| 1248 | .ram_text code | `<embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex as embassy_sync::blocking_mutex::raw::RawMutex>...` | core 0 only; core-0 interrupt path | core 0 only, not on the XIP-off path; runs in a core-0 interrupt, so XIP-cache misses add latency there |
| 896 | .ram_text rodata | `.Lanon.e3d7f08d2540b841e05274d5ee8a7b7e.95` | core 0 only | read-only, core 0 only, not read on the XIP-off path |
| 896 | .ram_text rodata | `.Lanon.a128925ae2f4d10e9b7de76caa2ad253.97` | core 0 only | read-only, core 0 only, not read on the XIP-off path |
| 768 | .ram_text rodata | `anon.cd41f6084c8174aa5bb701742f91bfa1.57.llvm.6549055309052421428` | core 0 only; core-0 interrupt path | read-only, core 0 only, not read on the XIP-off path |
| 767 | .ram_text rodata | `core::unicode::unicode_data::grapheme_extend::OFFSETS` | core 0 only | read-only, core 0 only, not read on the XIP-off path |
| 730 | .ram_text code | `<fw_flight::eskf_out::EskfSteer>::new` | core 0 only | core 0 only, not on the XIP-off path |
| 648 | .ram_text code | `<embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex as embassy_sync::blocking_mutex::raw::RawMutex>...` | core 0 only | core 0 only, not on the XIP-off path |
| 570 | .ram_text code | `<embassy_rp::pio::Common<embassy_rp::peripherals::PIO0>>::load_program::<32>` | core 0 only | core 0 only, not on the XIP-off path |
| 570 | .ram_text code | `<embassy_rp::pio::Common<embassy_rp::peripherals::PIO1>>::load_program::<32>` | core 0 only | core 0 only, not on the XIP-off path |
| 512 | .ram_text code | `fw_flight::eskf::geo_from_ned` | core 0 only; core-0 interrupt path | core 0 only, not on the XIP-off path; runs in a core-0 interrupt, so XIP-cache misses add latency there |
| 512 | .ram_text rodata | `.Lanon.1cec89c27b55bc62ed4572d74bc3ce0e.3` | core 0 only; core-0 interrupt path | read-only, core 0 only, not read on the XIP-off path |
| 512 | .ram_text rodata | `.Lanon.6102a2cb515c236b413fc75fc6a163dc.6` | core 0 only; core-0 interrupt path | read-only, core 0 only, not read on the XIP-off path |
| 264 | .ram_text code | `embassy_rp::multicore::spawn_core1::<marv_v2_firmware::____embassy_main_task::____embassy_main_task_inner_f...` | core 0 only | core 0 only, not on the XIP-off path |
| 256 | .ram_text rodata | `.L.crctable` | core 0 only; core-0 interrupt path | read-only, core 0 only, not read on the XIP-off path |
| 256 | .ram_text rodata | `.L.crctable` | core 0 only; core-0 interrupt path | read-only, core 0 only, not read on the XIP-off path |
| 256 | .ram_text rodata | `core::unicode::unicode_data::white_space::WHITESPACE_MAP` | core 0 only | read-only, core 0 only, not read on the XIP-off path |
| 256 | .ram_text rodata | `.Lanon.9936f51ac4df645a3cb964dcc6d51ca7.198` | core 0 only; core-0 interrupt path | read-only, core 0 only, not read on the XIP-off path |

### PSRAM-CANDIDATE: 1 symbols, 2008 B

| Size | Section | Symbol | Who reaches it | Why |
|---:|---|---|---|---|
| 2008 | .data data | `marv_v2_firmware::sd::SIZES` | core 0 SD task (thread mode) | the SD task is off without PSRAM already; ConstStaticCell's taken flag is atomic and the initial value u32::MAX is in .data, so it needs a PsramBuf and a runtime fill (P3) |

### UNKNOWN: 4 symbols, 4264 B

| Size | Section | Symbol | Who reaches it | Why |
|---:|---|---|---|---|
| 2849 | .bss data | `marv_v2_firmware::sd::HEADER` | core 0 SD task (thread mode) | CPU-only if embedded-fatfs copies through its own sector buffer; a DMA target (P5) if BufStream reads or writes whole aligned sectors straight into the caller's slice; not verified |
| 901 | .bss data | `marv_v2_firmware::sd::READ_BUF` | core 0 SD task (thread mode) | CPU-only if embedded-fatfs copies through its own sector buffer; a DMA target (P5) if BufStream reads or writes whole aligned sectors straight into the caller's slice; not verified |
| 257 | .bss data | `marv_v2_firmware::____embassy_main_task::____embassy_main_task_inner_function::{closure#0}::CONFIG_DESC` | core 0 USB task (thread mode) | USB descriptor buffers (StaticCell, 257 B each): CPU copies into the USB DPRAM in thread mode; PSRAM only if the USB device may start before PSRAM is ready; 514 B in all |
| 257 | .bss data | `marv_v2_firmware::____embassy_main_task::____embassy_main_task_inner_function::{closure#0}::BOS_DESC` | core 0 USB task (thread mode) | USB descriptor buffers (StaticCell, 257 B each): CPU copies into the USB DPRAM in thread mode; PSRAM only if the USB device may start before PSRAM is ready; 514 B in all |

