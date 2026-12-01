// SPDX-License-Identifier: MIT
//! Builds the C reference of the differential tests: the RTOS builds'
//! record of a fatal error, common/compat/log/fault_record.c (read only),
//! as common/tests/run.sh builds it for its fault_record test, compiled by
//! the host's C compiler (`$CC`, else `cc`) into a static library that the
//! tests link. Only this host-only crate builds C; the firmware links
//! none.

use std::env;
use std::path::PathBuf;
use std::process::Command;

fn main() {
    let manifest = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap());
    let common = manifest.join("../../../common").canonicalize().unwrap();
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    let cc = env::var_os("CC").unwrap_or_else(|| "cc".into());
    let ar = env::var_os("AR").unwrap_or_else(|| "ar".into());

    let src = common.join("compat/log/fault_record.c");
    let include = common.join("compat/include");
    let obj = out.join("fault_record.o");
    let status = Command::new(&cc)
        .args([
            "-std=gnu11",
            "-O1",
            "-g",
            "-fPIC",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-funsigned-char",
        ])
        .arg("-I")
        .arg(&include)
        .arg("-c")
        .arg(&src)
        .arg("-o")
        .arg(&obj)
        .status()
        .unwrap_or_else(|e| panic!("cannot run the C compiler {cc:?}: {e}"));
    assert!(status.success(), "{} did not compile", src.display());

    let lib = out.join("libfaultrecordref.a");
    let _ = std::fs::remove_file(&lib);
    let status = Command::new(&ar)
        .arg("crs")
        .arg(&lib)
        .arg(&obj)
        .status()
        .unwrap_or_else(|e| panic!("cannot run {ar:?}: {e}"));
    assert!(status.success(), "the C reference's archive did not build");

    println!("cargo:rustc-link-search=native={}", out.display());
    println!("cargo:rustc-link-lib=static=faultrecordref");
    println!("cargo:rerun-if-changed={}", src.display());
    println!(
        "cargo:rerun-if-changed={}",
        include.join("fault_record.h").display()
    );
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-env-changed=CC");
    println!("cargo:rerun-if-env-changed=AR");
}
