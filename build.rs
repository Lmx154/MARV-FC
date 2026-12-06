use std::env;
use std::fs;
use std::path::PathBuf;

fn main() {
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    fs::write(out.join("memory.x"), include_bytes!("memory.x")).unwrap();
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
    println!("cargo:rustc-link-arg-bins=--wrap=__pre_init");
    let profile_dir = out.ancestors().nth(3).unwrap();
    println!(
        "cargo:rustc-link-arg-bin=marv-v2-firmware=-Map={}",
        profile_dir.join("marv-v2-firmware.map").display()
    );
}
