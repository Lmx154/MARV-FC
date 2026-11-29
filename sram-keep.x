/* HAND-WRITTEN: .ram_text code that tools/place.py's closures cannot see but that stays in SRAM (memory.x INCLUDEs it
 * after the generated memory-ram-code.x). One line per input section (names from the link map, crate hashes written Cs*_ as in the manifest), each with its reason.
 * tools/place.py --check fails on a line that matches nothing; tools/mem-ledger.py counts what these lines hold as core-0 code in SRAM. */
/* Core 0's store::with for flight::push_gains, 1 248 B: it runs inside critical_section (spinlock 31, the one core 1's critical sections take), so an XIP miss here stretches core 1's wait. */
*(.text._RINvXs1_NtNtCs*_12embassy_sync14blocking_mutex3rawNtB6_23CriticalSectionRawMutexNtB6_8RawMutex4lockINtNtCs*_4core6option6OptionNtNtCs*_9fw_flight6tuning5GainsENCINvMs0_B8_INtB8_5MutexBW_INtNtB1O_4cell7RefCellIB1K_INtNtCs*_7fw_core6params6ParamsKj9b_EEEE4lockB1J_NCINvNtCs*_16marv_v2_firmware5store4withB2l_NCNvNtB4X_6flight10push_gains0E0E0EB4X_*)
/* Core 0's store::with for store::mag_frame, 648 B: the same spinlock as above. */
*(.text._RINvXs1_NtNtCs*_12embassy_sync14blocking_mutex3rawNtB6_23CriticalSectionRawMutexNtB6_8RawMutex4lockINtNtCs*_4core6option6OptionTNtNtCs*_7fw_core8rotation8RotationNtNtCs*_11fw_settings3mag11CalibrationIB1K_NtNtB2q_6sample11MagExpectedEEENCINvMs0_B8_INtB8_5MutexBW_INtNtB1O_4cell7RefCellIB1K_INtNtB2q_6params6ParamsKj9b_EEEE4lockB1J_NCINvNtCs*_16marv_v2_firmware5store4withB2l_NCNvB62_9mag_frame0E0E0EB64_*)
/* embassy_rp's core1_startup, 116 B: core 1's code before core1_main (the closure's root). It sets IS_CORE1_INIT after spawn_core1 has let core 0 go on, so a flash operation then skips pause_core1 and turns XIP off under it. */
*(.text._RINvNvNtCs*_10embassy_rp9multicore11spawn_core113core1_startupNCNCNvNvCs*_16marv_v2_firmware21_____embassy_main_task36_____embassy_main_task_inner_function00EB1g_*)
/* embassy_rp::gpio::init, 36 B: core1_startup calls it (core 1's GPIO interrupt set-up); the same reason. */
*(.text._RNvNtCs*_10embassy_rp4gpio4init*)
