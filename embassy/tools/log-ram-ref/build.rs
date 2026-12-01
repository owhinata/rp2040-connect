// SPDX-License-Identifier: MIT
//! Builds the C reference of the differential tests: c/harness.c with the
//! RTOS builds' RAM log from common/compat/log (log_ring.c, log_ram.c; read
//! only) on the host's part of its boundary (common/tests/log_ram_os_host),
//! as common/tests/run.sh builds them for its log_ring and log_ram tests
//! with the FreeRTOS build's size (4096), compiled by the host's C compiler
//! (`$CC`, else `cc`) into a static library that the tests link. Only this
//! host-only crate builds C; the firmware links none.

use std::env;
use std::path::PathBuf;
use std::process::Command;

fn main() {
    let manifest = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap());
    let common = manifest.join("../../../common").canonicalize().unwrap();
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    let cc = env::var_os("CC").unwrap_or_else(|| "cc".into());
    let ar = env::var_os("AR").unwrap_or_else(|| "ar".into());

    let sources = [
        common.join("compat/log/log_ring.c"),
        common.join("compat/log/log_ram.c"),
        manifest.join("c/harness.c"),
    ];
    let includes = [
        common.join("tests/log_ram_os_host"),
        common.join("compat/include"),
        common.join("compat/internal"),
        common.join("compat/port"),
    ];

    let mut objects = Vec::new();
    for (i, src) in sources.iter().enumerate() {
        let obj = out.join(format!(
            "{i}_{}.o",
            src.file_stem().unwrap().to_string_lossy()
        ));
        let mut cmd = Command::new(&cc);
        cmd.args([
            "-std=gnu11",
            "-O1",
            "-g",
            "-fPIC",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-funsigned-char",
            "-DLOG_RAM_TEST_SIZE=4096",
        ]);
        for dir in &includes {
            cmd.arg("-I").arg(dir);
        }
        cmd.arg("-c").arg(src).arg("-o").arg(&obj);
        let status = cmd
            .status()
            .unwrap_or_else(|e| panic!("cannot run the C compiler {cc:?}: {e}"));
        assert!(status.success(), "{} did not compile", src.display());
        objects.push(obj);
    }

    let lib = out.join("liblogramref.a");
    let _ = std::fs::remove_file(&lib);
    let status = Command::new(&ar)
        .arg("crs")
        .arg(&lib)
        .args(&objects)
        .status()
        .unwrap_or_else(|e| panic!("cannot run {ar:?}: {e}"));
    assert!(status.success(), "the C reference's archive did not build");

    println!("cargo:rustc-link-search=native={}", out.display());
    println!("cargo:rustc-link-lib=static=logramref");
    for path in sources.iter().chain(&includes) {
        println!("cargo:rerun-if-changed={}", path.display());
    }
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-env-changed=CC");
    println!("cargo:rerun-if-env-changed=AR");
}
