use std::{env, fs, path::Path};

fn fnv(bytes: &[u8]) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for b in bytes {
        h ^= u64::from(*b);
        h = h.wrapping_mul(0x0000_0100_0000_01b3);
    }
    h
}

fn walk(dir: &Path, root: &Path, found: &mut Vec<String>) {
    println!("cargo:rerun-if-changed={}", dir.display());
    let Ok(entries) = fs::read_dir(dir) else { return };
    for entry in entries.flatten() {
        let path = entry.path();
        if path.is_dir() {
            walk(&path, root, found);
        } else if path.extension().is_some_and(|e| e == "rs")
            && let Ok(rel) = path.strip_prefix(root)
        {
            found.push(rel.to_string_lossy().replace('\\', "/"));
        }
    }
}

fn main() {
    let dir = env::var("CARGO_MANIFEST_DIR").unwrap();
    let root = Path::new(&dir);
    println!("cargo:rerun-if-env-changed=FW_FLIGHT_LOCK_OFF");
    if env::var("FW_FLIGHT_LOCK_OFF").is_ok_and(|v| !v.is_empty()) {
        println!("cargo:warning=the flight-critical lock is off for this build (FW_FLIGHT_LOCK_OFF): the build proves nothing about the locked files; tools/check.sh and tools/run.sh refuse to run with the variable set");
        return;
    }
    let lock = root.join("flight-critical.lock");
    println!("cargo:rerun-if-changed={}", lock.display());
    let text = fs::read_to_string(&lock).unwrap_or_default();
    let mut changed = Vec::new();
    let mut listed = Vec::new();
    for line in text.lines() {
        let Some((want, file)) = line.split_once(' ') else { continue };
        listed.push(file.to_string());
        let path = root.join(file);
        println!("cargo:rerun-if-changed={}", path.display());
        let got = fs::read(&path).map(|b| format!("{:016x}", fnv(&b))).unwrap_or_default();
        if got != want {
            changed.push(file.to_string());
        }
    }
    let mut found = Vec::new();
    walk(&root.join("src/flight_critical"), root, &mut found);
    for file in found {
        if !listed.contains(&file) {
            changed.push(file);
        }
    }
    if !changed.is_empty() {
        panic!(
            "\n\nFLIGHT-CRITICAL CODE CHANGED: {}\nThese files are flight-critical estimator, controller, flight-mode or core-loop code, locked by crates/fw-flight/flight-critical.lock.\nStop and report to the owner what would have to change and why; do not edit them.\nOnly the owner re-locks them, with tools/locked.py --accept, after approving the change.\n\n",
            changed.join(", ")
        );
    }
}
