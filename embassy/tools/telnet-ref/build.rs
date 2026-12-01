// SPDX-License-Identifier: MIT
//! Builds the C reference of the differential tests: c/harness.c, which
//! includes the RTOS builds' Telnet shell common/compat/shell_engine/
//! shell_telnet.c (read only) whole, on the stand-in headers of c/include
//! (the kernel, the sockets, the console, the log), compiled by the host's
//! C compiler (`$CC`, else `cc`) into a static library that the tests
//! link. Only this host-only crate builds C; the firmware links none.
//!
//! `char` is unsigned, as on the RP2040.

use std::env;
use std::path::PathBuf;
use std::process::Command;

fn main() {
    let manifest = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap());
    let common = manifest.join("../../../common").canonicalize().unwrap();
    let engine = common.join("compat/shell_engine");
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    let cc = env::var_os("CC").unwrap_or_else(|| "cc".into());
    let ar = env::var_os("AR").unwrap_or_else(|| "ar".into());

    let harness = manifest.join("c/harness.c");
    let include = manifest.join("c/include");
    let obj = out.join("harness.o");
    let status = Command::new(&cc)
        .args([
            "-std=gnu11",
            "-O1",
            "-g",
            "-fPIC",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-Wno-unused-function",
            "-funsigned-char",
        ])
        .arg("-I")
        .arg(&include)
        .arg("-I")
        .arg(&engine)
        .arg("-c")
        .arg(&harness)
        .arg("-o")
        .arg(&obj)
        .status()
        .unwrap_or_else(|e| panic!("cannot run the C compiler {cc:?}: {e}"));
    assert!(status.success(), "the C reference did not compile");

    let lib = out.join("libtelnetref.a");
    let _ = std::fs::remove_file(&lib);
    let status = Command::new(&ar)
        .arg("crs")
        .arg(&lib)
        .arg(&obj)
        .status()
        .unwrap_or_else(|e| panic!("cannot run {ar:?}: {e}"));
    assert!(status.success(), "the C reference's archive did not build");

    println!("cargo:rustc-link-search=native={}", out.display());
    println!("cargo:rustc-link-lib=static=telnetref");
    println!(
        "cargo:rerun-if-changed={}",
        engine.join("shell_telnet.c").display()
    );
    println!("cargo:rerun-if-changed={}", harness.display());
    println!("cargo:rerun-if-changed={}", include.display());
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-env-changed=CC");
    println!("cargo:rerun-if-env-changed=AR");
}
