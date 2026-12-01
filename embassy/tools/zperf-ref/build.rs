// SPDX-License-Identifier: MIT
//! Builds the C reference of the differential tests: the "zperf" command's
//! iperf3 (common/compat/zperf_iperf3.c, included by c/iperf3_harness.c)
//! and its shell part (common/shell/zperf/zperf_shell.c, included by
//! c/shell_harness.c), read only, on the fake kernel, socket and shell
//! headers of c/include and the simulated network of c/world.c; and the
//! FreeRTOS build's inet_pton() and inet_ntop()
//! (common/compat/libc_net/inet.c) under the names compat_inet_*. Only
//! this host-only crate builds C; the firmware links none.
//!
//! `char` is unsigned, as on the RP2040; c/newlib_errno.h gives the errno
//! numbers the board's values.

use std::env;
use std::path::PathBuf;

fn main() {
    let manifest = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap());
    let common = manifest
        .join("../../../common")
        .canonicalize()
        .expect("common/ next to embassy/");
    let errno = manifest.join("c/newlib_errno.h");

    let sources = [
        manifest.join("c/world.c"),
        manifest.join("c/iperf3_harness.c"),
        manifest.join("c/shell_harness.c"),
    ];
    // The fakes first; the C under test is found through its directory,
    // the layer's <zephyr/net/zperf.h> after the fakes.
    let includes = [
        manifest.join("c/include"),
        manifest.join("c"),
        common.join("compat"),
        common.join("compat/internal"),
        common.join("compat/include"),
        common.join("shell/zperf"),
    ];

    cc::Build::new()
        .files(&sources)
        .includes(&includes)
        .flag("-std=gnu17")
        .flag("-funsigned-char")
        .flag("-pthread")
        .flag("-include")
        .flag(errno.to_str().unwrap())
        .warnings(true)
        .extra_warnings(true)
        .warnings_into_errors(true)
        .opt_level(1)
        .compile("zperf_c");

    let inet = common.join("compat/libc_net/inet.c");
    cc::Build::new()
        .file(&inet)
        .include(common.join("compat/libc_net/include"))
        .flag("-std=gnu17")
        .flag("-funsigned-char")
        .define("inet_pton", "compat_inet_pton")
        .define("inet_ntop", "compat_inet_ntop")
        .warnings(false)
        .opt_level(1)
        .compile("zperf_inet_c");

    println!("cargo:rustc-link-lib=pthread");
    for path in sources.iter().chain(&includes) {
        println!("cargo:rerun-if-changed={}", path.display());
    }
    println!("cargo:rerun-if-changed={}", inet.display());
    println!("cargo:rerun-if-changed={}", errno.display());
    println!("cargo:rerun-if-changed=c");
    println!("cargo:rerun-if-changed=build.rs");
}
