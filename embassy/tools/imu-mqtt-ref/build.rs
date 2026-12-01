// SPDX-License-Identifier: MIT
//! Builds the C reference of the differential tests into a static library:
//! c/harness.c, which includes common/services/imu/internal/mqtt_min.c
//! (read only) and fakes its socket layer, with the compatibility layer's
//! sources and the fake kernel that common/tests/run.sh links to its
//! mqtt_min test, and the same flags and include directories. Only this
//! host-only crate builds C; the firmware links none.

use std::env;
use std::path::PathBuf;

fn main() {
    let manifest = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap());
    let common = manifest.join("../../../common").canonicalize().unwrap();

    // run.sh: compat=(...) and zinc=(...), and -I"$imu/internal".
    let sources = [
        manifest.join("c/harness.c"),
        common.join("compat/zephyr_work.c"),
        common.join("compat/zephyr_rtio.c"),
        common.join("compat/zephyr_mem_blocks.c"),
        common.join("compat/zephyr_rtio_workq.c"),
        common.join("tests/zephyr_fakes/zephyr_kernel_host.c"),
    ];
    let includes = [
        common.join("tests/zephyr_fakes"),
        common.join("compat/include"),
        common.join("compat/port"),
        common.join("services/imu/internal"),
    ];

    let mut build = cc::Build::new();
    build
        .files(&sources)
        .includes(&includes)
        .define("_DEFAULT_SOURCE", None)
        .flag("-std=c17")
        .flag("-Wall")
        .flag("-Wextra")
        .flag("-Werror")
        .flag("-Wno-sign-compare")
        .flag("-ffunction-sections")
        .flag("-fdata-sections")
        .warnings(false);
    build.compile("mqtt_min_ref");

    for path in sources.iter().chain(&includes) {
        println!("cargo:rerun-if-changed={}", path.display());
    }
    println!(
        "cargo:rerun-if-changed={}",
        common.join("services/imu/internal/mqtt_min.c").display()
    );
    println!("cargo:rerun-if-changed=build.rs");
}
