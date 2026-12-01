// SPDX-License-Identifier: MIT
//! Builds the C reference of the differential tests: c/harness.c with the
//! RTOS builds' copies of Zephyr's getopt (common/compat/lib/utils/getopt,
//! read only, with CONFIG_GETOPT_LONG=1 as the builds compile them),
//! compiled by the host's C compiler (`$CC`, else `cc`) into one program,
//! whose path the tests get as `GETOPT_REF`. Only this host-only crate
//! builds C; the firmware links none.
//!
//! `char` is unsigned, as on the RP2040, so that bytes over 0x7f are the
//! same option characters there.

use std::env;
use std::path::PathBuf;
use std::process::Command;

fn main() {
    let manifest = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap());
    let common = manifest.join("../../../common").canonicalize().unwrap();
    let getopt = common.join("compat/lib/utils/getopt");
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    let exe = out.join("getopt_ref");

    let sources = [
        manifest.join("c/harness.c"),
        getopt.join("getopt.c"),
        getopt.join("getopt_long.c"),
    ];
    // As common/tests/run.sh builds its test of the copies (sys_getopt).
    let includes = [
        common.join("tests/kv_fakes"),
        common.join("tests/zephyr_fakes"),
        common.join("compat/include"),
        getopt.clone(),
    ];

    let cc = env::var_os("CC").unwrap_or_else(|| "cc".into());
    let mut cmd = Command::new(&cc);
    cmd.args([
        "-std=c17",
        "-O1",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-funsigned-char",
        "-D_DEFAULT_SOURCE",
        "-DCONFIG_GETOPT_LONG=1",
    ]);
    for dir in &includes {
        cmd.arg("-I").arg(dir);
    }
    cmd.args(&sources).arg("-o").arg(&exe);
    let status = cmd
        .status()
        .unwrap_or_else(|e| panic!("cannot run the C compiler {cc:?}: {e}"));
    assert!(status.success(), "the C reference did not build");

    println!("cargo:rustc-env=GETOPT_REF={}", exe.display());
    for path in sources.iter().chain(&includes) {
        println!("cargo:rerun-if-changed={}", path.display());
    }
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-env-changed=CC");
}
