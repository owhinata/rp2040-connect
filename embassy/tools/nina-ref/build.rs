// SPDX-License-Identifier: MIT
//! Builds the C reference of the differential tests into one static
//! library: c/harness.c, which includes the RTOS builds' NINA core
//! (common/drivers/nina: internal/nina_proto.c, internal/nina_wait.c and
//! nina_wifi.c, read only, as they are) and implements its boundary
//! (port/nina_bus.h, port/nina_os.h) on the test's simulated module, with
//! the cc crate (the library is linked into the test programs, whose Rust
//! side is the simulation). Only this host-only crate builds C; the
//! firmware links none.
//!
//! The flags of common/tests/run.sh (-std=c17, -Wall -Wextra -Werror);
//! -O1.

use std::env;
use std::path::PathBuf;

fn main() {
    let manifest = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap());
    let nina = manifest
        .join("../../../common/drivers/nina")
        .canonicalize()
        .unwrap();
    let c = manifest.join("c");

    cc::Build::new()
        .flag("-std=c17")
        .flag("-Wall")
        .flag("-Wextra")
        .flag("-Werror")
        .flag("-O1")
        .warnings(false)
        .include(&nina)
        .include(nina.join("include"))
        .include(nina.join("internal"))
        .include(nina.join("port"))
        .file(c.join("harness.c"))
        .compile("nina_ref");

    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed={}", c.display());
    for f in [
        "nina_wifi.c",
        "include/nina_wifi.h",
        "internal/nina_proto.c",
        "internal/nina_proto.h",
        "internal/nina_wait.c",
        "internal/nina_wait.h",
        "port/nina_bus.h",
        "port/nina_os.h",
    ] {
        println!("cargo:rerun-if-changed={}", nina.join(f).display());
    }
}
