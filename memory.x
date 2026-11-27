MEMORY {
    /*
     * 2 MiB is a safe default (a Pico 2 has 4 MiB). The last 8 KB are the SETTINGS region (below), so FLASH ends at 0x101FE000.
     */
    FLASH : ORIGIN = 0x10000000, LENGTH = 2040K
    /*
     * The settings record, the last 8 KB of the 2 MiB flash (two 4 KB erase sectors), 0x101FE000 to 0x10200000. Nothing is placed here by the linker; the firmware reads and writes it by address.
     */
    SETTINGS : ORIGIN = 0x101FE000, LENGTH = 8K
    /*
     * RAM consists of 8 banks, SRAM0-SRAM7, with a striped mapping that distributes load evenly.
     */
    RAM : ORIGIN = 0x20000000, LENGTH = 512K
    /*
     * RAM banks 8 and 9 use a direct mapping, for memory areas dedicated to one job (e.g. separate stacks for core0 and core1).
     */
    SRAM8 : ORIGIN = 0x20080000, LENGTH = 4K
    SRAM9 : ORIGIN = 0x20081000, LENGTH = 4K
    /*
     * The 16 MiB PSRAM in socket U24 (QMI chip select 1), through its UNCACHED alias: the cached alias 0x11000000 would write 2.6 times slower and put lines in the XIP cache shared with core 0's flash code.
     * Only src/psram.rs's `PsramBuf` statics go here, core 0's thread-mode tasks only, and nothing in it is initialised or atomic: the chip may be missing,
     * and an atomic read-modify-write outside 0x20000000-0x20082000 hangs the core (RP2350 datasheet 2.1.6.2).
     */
    PSRAM : ORIGIN = 0x15000000, LENGTH = 16M
}

SECTIONS {
    /* ### Boot ROM info: goes after .vector_table, to keep it in the first 4K of flash where the Boot ROM (and picotool) can find it.
     */
    .start_block : ALIGN(4)
    {
        __start_block_addr = .;
        KEEP(*(.start_block));
        KEEP(*(.boot_info));
    } > FLASH

} INSERT AFTER .vector_table;

/* .text starts after the boot info and the load image of .ram_text: see the end of this file. */

SECTIONS {
    /* ### Picotool 'Binary Info' Entries: picotool looks through this block (pointed to from our header) to find interesting information.
     */
    .bi_entries : ALIGN(4)
    {
        __bi_entries_start = .;
        KEEP(*(.bi_entries));
        /* Keep this block a nice round size */
        . = ALIGN(4);
        __bi_entries_end = .;
    } > FLASH
} INSERT AFTER .text;

SECTIONS {
    /* ### Boot ROM extra info: goes after everything in our program, so it can contain a signature.
     */
    .end_block : ALIGN(4)
    {
        __end_block_addr = .;
        KEEP(*(.end_block));
    } > FLASH

} INSERT AFTER .uninit;

/* The PSRAM statics (src/psram.rs): NOLOAD, so probe-rs never programs 0x15000000 and nothing is copied at start-up;
 * their contents are undefined until core 0 has written them. */
SECTIONS {
    .psram (NOLOAD) : ALIGN(8)
    {
        __spsram = .;
        *(.psram .psram.*);
        . = ALIGN(8);
        __epsram = .;
    } > PSRAM
} INSERT AFTER .uninit;
ASSERT(__spsram >= ORIGIN(PSRAM) && __epsram <= ORIGIN(PSRAM) + LENGTH(PSRAM) && ORIGIN(PSRAM) == 0x15000000, "psram: .psram outside the uncached alias 0x15000000-0x16000000");

PROVIDE(start_to_end = __end_block_addr - __start_block_addr);
PROVIDE(end_to_start = __start_block_addr - __end_block_addr);

/* Flight core in SRAM. INSERT BEFORE .text is load-bearing: an input
 * section goes to the FIRST rule in script order that matches it; after cortex-m-rt's .text/.rodata
 * these rules would match nothing. Patterns are v0-mangled names. They are the mechanism, not the
 * proof: tools/check-ram-code.py is the guard. The copy is `__wrap___pre_init` in src/ram.rs. */
SECTIONS {
    .ram_text : ALIGN(8)
    {
        __sram_text = .;
        *(.text.SIO_IRQ_FIFO .text.DMA_IRQ_0 .text.IO_IRQ_BANK0 .text.PIO2_IRQ_0)
        *(.text._critical_section_1_0_acquire .text._critical_section_1_0_release .text._embassy_time_now)
        *(.text.__aeabi_mem* .text.*17compiler_builtins3mem*)
        /* 64-bit division: dshot's PioDshot::new (core 1's start) divides u64 by u32 in some inlining layouts. */
        *(.text.__aeabi_uldivmod .text.__udivmoddi4 .text.*17compiler_builtins3int19specialized_div_rem*)
        /* Signed 64-bit division and i64-to-float; the Stepper's array compare. */
        *(.text.__aeabi_ldivmod .text.__divmoddi4 .text.__aeabi_l2f .text.memcmp)
        /* The Stepper's target-set compare: the f32 arrays' equality, outlined. */
        *(.text.*4core5slice3cmpfINtB5_14SlicePartialEqfE17equal_same_length*)
        *(.text.*8icm45686* .text.*11lsm6dsk320x* .text.*5dshot*)
        *(.text.*9fw_flight3imu* .text.*9fw_flight8liveness* .text.*9fw_flight3esc*)
        /* The flight step (IMU1's task calls it): fw_flight's step, gnc and gate, and the binary's Stepper; flight::stat (core 0) stays in flash. */
        *(.text.*9fw_flight4step* .text.*9fw_flight3gnc* .text.*9fw_flight4gate* .text.*16marv_v2_firmware6flight*7Stepper*)
        /* What the step runs: the estimator, controller, allocator and their helpers, the gate's handshake
         * calls, libm, and the soft double-precision and integer-to-float routines libm's sinf/cosf and Mahony call. */
        *(.text.*9fw_flight5alloc* .text.*9fw_flight6mahony* .text.*9fw_flight3pid* .text.*9fw_flight4quat* .text.*9fw_flight6tuning*)
        *(.text.*7fw_core9handshake* .text.*4libm4math*)
        *(.text.__aeabi_d* .text.__aeabi_f2d .text.__aeabi_i2d .text.__aeabi_ul2f .text.*17compiler_builtins5float*)
        *(.text.*16marv_v2_firmware4imu1* .text.*16marv_v2_firmware4imu2*)
        /* fw_flight::eskf_n0, the ESKF arithmetic. */
        *(.text.*9fw_flight7eskf_n0*)
        *(.text.*9fw_flight11mahony_baro*)
        /* Eskf: the ESKF3 core and ESKF2 of the steering estimator. */
        *(.text.*9fw_flight4eskf*)
        /* EskfSteer and SteerMix: the steering estimator the flight image runs. */
        *(.text.*9fw_flight8eskf_out*)
        /* The flight log: the dflog encoders the Stepper calls; core 0's stay in flash. */
        *(.text.*7fw_core5dflog10encode_imu* .text.*7fw_core5dflog10encode_nav* .text.*7fw_core5dflog11encode_setp*)
        *(.text.*7fw_core5dflog10encode_dmd* .text.*7fw_core5dflog10encode_mot* .text.*7fw_core5dflog10encode_esc*)
        *(.text.*7fw_core5dflog10encode_rcs*)
        /* The navigation records. */
        *(.text.*7fw_core5dflog11encode_nkf1* .text.*7fw_core5dflog11encode_nkf2* .text.*7fw_core5dflog10encode_nki*)
        *(.text.*7fw_core5dflog11encode_mode* .text.*7fw_core5dflog10encode_spn*)
        /* The hands-off state machine, stepped by Flight::step, and the MSG record
         * the Stepper writes at each change of its state. */
        *(.text.*9fw_flight9hands_off* .text.*7fw_core5dflog10encode_msg*)
        /* The RPM notch and its two records: fw_flight::notch, PIDT and NTCH. sinf and cosf are
         * libm::math (above). */
        *(.text.*9fw_flight5notch* .text.*7fw_core5dflog11encode_pidt* .text.*7fw_core5dflog11encode_ntch*)
        /* The shadow motor learner (perf-learn M3), stepped by Flight::step, and its records LRN and LRNM. */
        *(.text.*9fw_flight11motor_learn* .text.*7fw_core5dflog10encode_lrn* .text.*7fw_core5dflog11encode_lrnm*)
        /* The mission guidance: fw_flight::guidance (LegGuidance), run by the Stepper. */
        *(.text.*9fw_flight8guidance*)
        /* The station's flight commands: the Stepper takes and answers them; decode and exchange (core 0) stay in flash. */
        *(.text.*9fw_flight7station* .text.*7fw_core10flight_cmd*7Mailbox4take* .text.*7fw_core10flight_cmd*7Mailbox6answer*)
        *(.text.*7fw_core10flight_cmd10request_of*)
        /* esc: only its core-1 items (the driver's build, the task); its core-0 readers stay in flash. */
        *(.text.*16marv_v2_firmware3esc6driver* .text.*16marv_v2_firmware3esc4task* .text.*16marv_v2_firmware3esc11___task_task*)
        *(.text.*16marv_v2_firmware10imu_inject* .text.*16marv_v2_firmware14flight_latency*)
        *(.text.*16marv_v2_firmware10core1_main* .text.*16marv_v2_firmware12___fbeat_task* .text.*16marv_v2_firmware6now_us*)
        *(.text.*10embassy_rp3spi* .text.*10embassy_rp3dma* .text.*10embassy_rp4gpio* .text.*10embassy_rp3pio* .text.*8pio_core*)
        *(.text.*10embassy_rp9multicore* .text.*10embassy_rp*6RegExt*)
        *(.text.*16embassy_executor3raw5waker* .text.*16embassy_executor3raw*8Executor* .text.*16embassy_executor8platform6thread*)
        *(.text.*12atomic_waker* .text.*12embassy_time5delay9block_for* .text.*12embassy_time7instant*)
        *(.text.*7fw_core6health* .text.*7fw_core5xcore* .text.*7fw_core8rotation* .text.*16embedded_hal_bus3spi* .text.*15embassy_futures4join*)
        /* rustc merges identical functions into aliases, and the section keeps the name of the one it
         * kept: raw::Executor::spawn is SyncExecutor::spawn's, raw::Executor::poll is
         * InterruptExecutor::on_interrupt's, _critical_section_1_0_* are RpSpinlockCs's Impl. */
        *(.text.*16embassy_executor3raw*12SyncExecutor* .text.*16embassy_executor8platform9interrupt*17InterruptExecutor12on_interrupt)
        *(.text.*10embassy_rp21critical_section_impl*)
        . = ALIGN(4);
        __eram_code = .;
        *(.rodata .rodata.*)
        . = ALIGN(4);
        __eram_text = .;
    } > RAM AT> FLASH
    __siram_text = LOADADDR(.ram_text);
} INSERT BEFORE .text;

_stext = ALIGN(LOADADDR(.ram_text) + SIZEOF(.ram_text), 8);
__vector_table_end = ADDR(.vector_table) + SIZEOF(.vector_table);
ASSERT(SIO_IRQ_FIFO >= ORIGIN(RAM) && SIO_IRQ_FIFO < ORIGIN(RAM) + LENGTH(RAM), "ram-code: SIO_IRQ_FIFO not in RAM: .ram_text rules match nothing");
ASSERT(DMA_IRQ_0 >= ORIGIN(RAM) && DMA_IRQ_0 < ORIGIN(RAM) + LENGTH(RAM), "ram-code: DMA_IRQ_0 not in RAM");
ASSERT(IO_IRQ_BANK0 >= ORIGIN(RAM) && IO_IRQ_BANK0 < ORIGIN(RAM) + LENGTH(RAM), "ram-code: IO_IRQ_BANK0 not in RAM");
ASSERT(__erodata == __srodata, "ram-code: constants left in flash");
ASSERT(__siram_text % 4 == 0 && __eram_text % 4 == 0, "ram-code: .ram_text not word aligned");
/* Core 0's stack: from _stack_start (the top of SRAM9, 0x20082000; SRAM8/9 hold nothing else) down to _stack_end, the end of the statics.
 * cortex-m-rt's own PROVIDE(_stack_end = .) follows .uninit, but .end_block (above) is inserted after
 * .uninit and leaves the location counter in FLASH, so that default is a flash address. Defining the
 * symbol here makes the PROVIDE a no-op. embassy_rp::install_core0_stack_guard (src/main.rs) writes
 * it to MSPLIM; ALIGN(8) because MSPLIM bits 2:0 read as zero. */
_stack_end = ALIGN(__euninit, 8);
_stack_start = ORIGIN(SRAM9) + LENGTH(SRAM9);
ASSERT(_stack_end >= ORIGIN(RAM) && _stack_end < ORIGIN(RAM) + LENGTH(RAM), "stack guard: _stack_end not in RAM");
/* Core 0's stack budget: static call chains of the release ELF (push + sub sp along direct calls and tail calls, thunks resolved; interrupt priorities as set: SWI_IRQ_0 P3, SWI_IRQ_1 P1, the hardware interrupts P0; each nesting level adds a 104 B FP exception frame, counted as 108 B).
 * At boot, before rc::start and the watchdog monitor: the thread base 240 B (main, Executor::run, poll) + the main task's poll 4 384 B + the largest builder flight::steer_core()/vert() 16 668 B (run one after the other) + one P0 interrupt (TIMER0_IRQ_0, 224 + 108 B) = 21 624 B, plus 1 080 B for the difference between the two counting methods: 22 704 B.
 * After start-up: 240 + the deepest other thread task (sd, 13 088 B) + SWI_IRQ_0 (rc, 11 880 + 24 + 108) + SWI_IRQ_1 (monitor, 400 + 24 + 108) + one P0 interrupt (332) = 26 204 B.
 * The budget is the larger chain, 26 204 B, plus the 2 KiB margin for what the analysis cannot bound (calls through vtables and wakers, the boot ROM's flash routines).
 * Redo the figures when a frame grows; the `[STAT] watchdog:` line prints both cores' high-water marks. */
ASSERT(_stack_start - _stack_end >= 26204 + 2048, "stack: core 0's stack under its budget (26 204 B after start-up + 2 KiB)");
