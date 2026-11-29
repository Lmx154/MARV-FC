//! Puts the board's `memory.x` (next to this file) on the linker search path and passes the
//! linker scripts every on-target binary needs.

use std::env;
use std::fs;
use std::path::PathBuf;

fn main() {
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    fs::write(out.join("memory.x"), include_bytes!("memory.x")).unwrap();
    // memory.x INCLUDEs these three in .ram_text: the generated code manifest (tools/place.py), the hand-kept lines and
    // the generated constants by archive.
    fs::write(out.join("memory-ram-code.x"), include_bytes!("memory-ram-code.x")).unwrap();
    fs::write(out.join("sram-keep.x"), include_bytes!("sram-keep.x")).unwrap();
    fs::write(out.join("memory-ram-rodata.x"), include_bytes!("memory-ram-rodata.x")).unwrap();
    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rerun-if-changed=memory.x");
    println!("cargo:rerun-if-changed=memory-ram-code.x");
    println!("cargo:rerun-if-changed=sram-keep.x");
    println!("cargo:rerun-if-changed=memory-ram-rodata.x");

    println!("cargo:rustc-link-arg-bins=--nmagic");
    println!("cargo:rustc-link-arg-bins=-Tlink.x");
    println!("cargo:rustc-link-arg-bins=-Tdefmt.x");
    // The flight core's code is copied to SRAM before anything runs (src/ram.rs): embassy-rp already
    // defines `__pre_init`, so cortex-m-rt's call goes to `__wrap___pre_init`, which copies and then
    // continues in embassy-rp's (`__real___pre_init`).
    println!("cargo:rustc-link-arg-bins=--wrap=__pre_init");
    // The link map, next to the ELF (OUT_DIR is <profile dir>/build/<pkg>-<hash>/out): tools/place.py takes each
    // function's input section from it. It changes nothing in the ELF.
    let profile_dir = out.ancestors().nth(3).unwrap();
    println!(
        "cargo:rustc-link-arg-bin=marv-v2-firmware=-Map={}",
        profile_dir.join("marv-v2-firmware.map").display()
    );
}
