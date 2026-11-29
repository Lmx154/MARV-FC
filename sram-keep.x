/* HAND-WRITTEN: .ram_text code that tools/place.py's closures cannot see but that stays in SRAM (memory.x INCLUDEs it
 * after the generated memory-ram-code.x). One line per input section (names from the link map, crate hashes written Cs*_ as in the manifest), each with its reason.
 * tools/place.py --check fails on a line that matches nothing; tools/mem-ledger.py counts what these lines hold as core-0 code in SRAM. */
/* Core 0's store::with for flight::push_gains, 1 248 B: it runs inside critical_section (spinlock 31, the one core 1's critical sections take), so an XIP miss here stretches core 1's wait. */
*(.text._RINvXs1_NtNtCs*_12embassy_sync14blocking_mutex3rawNtB6_23CriticalSectionRawMutexNtB6_8RawMutex4lockINtNtCs*_4core6option6OptionNtNtCs*_9fw_flight6tuning5GainsENCINvMs0_B8_INtB8_5MutexBW_INtNtB1O_4cell7RefCellIB1K_INtNtCs*_7fw_core6params6ParamsKj9b_EEEE4lockB1J_NCINvNtCs*_16marv_v2_firmware5store4withB2l_NCNvNtB4X_6flight10push_gains0E0E0EB4X_*)
/* Core 0's store::with for store::mag_frame, 648 B: the same spinlock as above. */
*(.text._RINvXs1_NtNtCs*_12embassy_sync14blocking_mutex3rawNtB6_23CriticalSectionRawMutexNtB6_8RawMutex4lockINtNtCs*_4core6option6OptionTNtNtCs*_7fw_core8rotation8RotationNtNtCs*_11fw_settings3mag11CalibrationIB1K_NtNtB2q_6sample11MagExpectedEEENCINvMs0_B8_INtB8_5MutexBW_INtNtB1O_4cell7RefCellIB1K_INtNtB2q_6params6ParamsKj9b_EEEE4lockB1J_NCINvNtCs*_16marv_v2_firmware5store4withB2l_NCNvB62_9mag_frame0E0E0EB64_*)
/* Not here: core1_startup (core 1's entry), spawn_core1's closure, gpio::init and __aeabi_memcpy4 (core1_startup copies the
 * closure with it): tools/check-ram-code.py roots core 1's closure at core1_startup, so the manifest holds them. */
