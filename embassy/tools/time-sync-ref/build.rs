// SPDX-License-Identifier: MIT
//! Builds the C reference of the differential tests: the time
//! synchronization's estimate (common/services/time_sync/internal/
//! time_offset.c, read only) and c/harness.c, which includes
//! common/services/time_sync/time_sync.c on the fake kernel, network and
//! clock headers of c/include. Only this host-only crate builds C; the
//! firmware links none.
//!
//! `char` is unsigned, as on the RP2040.

use std::env;
use std::path::PathBuf;

fn main() {
    let manifest = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap());
    let common = manifest
        .join("../../../common")
        .canonicalize()
        .expect("common/ next to embassy/");
    let ts = common.join("services/time_sync");

    let sources = [
        manifest.join("c/harness.c"),
        ts.join("internal/time_offset.c"),
    ];
    // The fakes first; time_sync.c itself is found through its directory.
    let includes = [
        manifest.join("c/include"),
        ts.clone(),
        ts.join("include"),
        ts.join("internal"),
    ];

    cc::Build::new()
        .files(&sources)
        .includes(&includes)
        .flag("-std=c17")
        .flag("-funsigned-char")
        .define("_DEFAULT_SOURCE", None)
        .warnings(true)
        .extra_warnings(true)
        .warnings_into_errors(true)
        .opt_level(1)
        .compile("time_sync_c");

    for path in sources.iter().chain(&includes) {
        println!("cargo:rerun-if-changed={}", path.display());
    }
    println!("cargo:rerun-if-changed=c/include");
    println!("cargo:rerun-if-changed=build.rs");
}
