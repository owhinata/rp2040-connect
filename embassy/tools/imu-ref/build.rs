// SPDX-License-Identifier: MIT
//! Builds the C reference of the differential tests: the IMU service's
//! pure logic from common/services/imu (read only) and the LSM6DSO FIFO
//! parser it uses, with the fake headers of common/tests/fakes as
//! common/tests/run.sh compiles them, and c/harness.c, which wraps them in
//! flat functions. Only this host-only crate builds C; the firmware links
//! none.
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
    let imu = common.join("services/imu");
    let lsm = common.join("drivers/lsm6dso");

    let sources = [
        manifest.join("c/harness.c"),
        imu.join("internal/imu_raw_queue.c"),
        imu.join("internal/imu_raw_packet.c"),
        imu.join("internal/imu_raw_batch.c"),
        imu.join("imu_raw_status.c"),
        imu.join("imu_raw_time.c"),
        imu.join("internal/imu_tick_clock.c"),
        imu.join("imu_cal_codec.c"),
        lsm.join("lsm6dso_fifo.c"),
    ];
    let includes = [
        common.join("tests/fakes"),
        imu.join("include"),
        imu.join("internal"),
        lsm.join("include"),
        lsm.join("internal"),
        lsm.join("port"),
        lsm.join("port/zephyr"),
    ];

    let mut build = cc::Build::new();
    build
        .files(&sources)
        .includes(&includes)
        .flag("-std=c17")
        .flag("-funsigned-char")
        .warnings(true)
        .extra_warnings(true)
        .warnings_into_errors(true)
        .opt_level(1);
    build.compile("imu_c");

    for path in sources.iter().chain(&includes) {
        println!("cargo:rerun-if-changed={}", path.display());
    }
    println!("cargo:rerun-if-changed=build.rs");
}
