// SPDX-License-Identifier: MIT
//! Puts memory.x where cortex-m-rt's link.x finds it (the linker scripts are
//! named in embassy/.cargo/config.toml), and gives the firmware the
//! versions that "version" shows: embassy-executor's and embassy-rp's from
//! the workspace's Cargo.lock (the versions linked), and the compiler's
//! from `rustc -V`.

use std::env;
use std::fs;
use std::path::PathBuf;
use std::process::Command;

/// The version of the package `name` in Cargo.lock.
fn locked_version(lock: &str, name: &str) -> String {
    let mut in_package = false;
    for line in lock.lines() {
        let line = line.trim();
        if line == "[[package]]" {
            in_package = false;
        } else if line == format!("name = \"{name}\"") {
            in_package = true;
        } else if in_package && let Some(v) = line.strip_prefix("version = \"") {
            return v.trim_end_matches('"').to_string();
        }
    }
    panic!("{name} is not in Cargo.lock");
}

fn main() {
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    for script in ["memory.x", "ram_code.x"] {
        fs::copy(script, out.join(script)).unwrap();
        println!("cargo:rerun-if-changed={script}");
    }
    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rerun-if-changed=build.rs");

    let lock_path =
        PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap()).join("../../Cargo.lock");
    let lock = fs::read_to_string(&lock_path).unwrap();
    for (name, var) in [
        ("embassy-executor", "EMBASSY_EXECUTOR_VERSION"),
        ("embassy-rp", "EMBASSY_RP_VERSION"),
    ] {
        println!("cargo:rustc-env={var}={}", locked_version(&lock, name));
    }
    println!("cargo:rerun-if-changed={}", lock_path.display());

    // "rustc 1.100.1 (hash date)": the version.
    let rustc = env::var_os("RUSTC").unwrap_or_else(|| "rustc".into());
    let text = Command::new(rustc).arg("-V").output().unwrap().stdout;
    let text = String::from_utf8(text).unwrap();
    let version = text
        .split_whitespace()
        .nth(1)
        .expect("rustc -V gives a version");
    println!("cargo:rustc-env=RUSTC_VERSION={version}");
}
