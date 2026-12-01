// SPDX-License-Identifier: MIT
//! Builds the C reference of the differential tests: c/harness.c with the
//! RTOS builds' shell engine from common/compat (read only), compiled by
//! the host's C compiler (`$CC`, else `cc`) into one program, whose path
//! the tests get as `SHELL_REF`. Only this host-only crate builds C; the
//! firmware links none.
//!
//! `char` is unsigned, as on the RP2040, so that bytes over 0x7f compare
//! as they do there.

use std::env;
use std::path::PathBuf;
use std::process::Command;

fn main() {
    let manifest = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap());
    let common = manifest.join("../../../common").canonicalize().unwrap();
    let compat = common.join("compat");
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    let exe = out.join("shell_ref");

    let sources = [
        manifest.join("c/harness.c"),
        compat.join("shell_engine/cli.c"),
        compat.join("shell_engine/shell_argv.c"),
        compat.join("shell_engine/shell_engine.c"),
        compat.join("shell_cmd/zshell.c"),
        compat.join("shell_cmd/subcmd.c"),
        compat.join("subsys/portability/posix/c_lib_ext/fnmatch.c"),
    ];
    // The test's headers first (the backends, the getopt state), then the
    // layer's.
    let includes = [
        manifest.join("c/include"),
        compat.join("include"),
        compat.join("internal"),
        compat.join("port"),
        compat.join("port/generic"),
    ];

    let cc = env::var_os("CC").unwrap_or_else(|| "cc".into());
    let mut cmd = Command::new(&cc);
    cmd.args([
        "-std=gnu11",
        "-O1",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-Wno-unused-function",
        "-funsigned-char",
        "-DZ_SHELL_CMD_ROOT_GLOBAL",
    ]);
    for dir in &includes {
        cmd.arg("-I").arg(dir);
    }
    cmd.args(&sources).arg("-o").arg(&exe);
    let status = cmd
        .status()
        .unwrap_or_else(|e| panic!("cannot run the C compiler {cc:?}: {e}"));
    assert!(status.success(), "the C reference did not build");

    println!("cargo:rustc-env=SHELL_REF={}", exe.display());
    for path in sources.iter().chain(&includes) {
        println!("cargo:rerun-if-changed={}", path.display());
    }
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-env-changed=CC");
}
