// SPDX-License-Identifier: MIT
//! Builds the C reference of the differential tests into one static
//! library: the LSM6DSO driver's files from common/drivers/lsm6dso (read
//! only) and the harnesses of c/, with the flags and fake headers of
//! common/tests/run.sh. Only this host-only crate builds C; the firmware
//! links none.
//!
//! - lsm6dso_fifo.c, lsm6dso_cal.c and c/pure_harness.c: the public
//!   headers alone.
//! - c/core_harness.c (lsm6dso.c included) with ST's lsm6dso_reg.c and
//!   lsm6dso_reg.h (fetched to lsm6dso_STdC/ by lsm6dso_STdC.cmake, as
//!   run.sh's lsm6dso_core_independent uses them; ST's file is compiled
//!   without -Werror) and c/include's lsm6dso_os_impl.h.
//! - c/stream_harness.c (lsm6dso_stream.c included) with run.sh's fake ST
//!   header (common/tests/fakes), c/include's lsm6dso_os_impl.h and the
//!   host's request (common/tests/lsm6dso_os_host).
//! - c/traffic_harness.c (lsm6dso.c and lsm6dso_stream.c included, their
//!   global functions renamed) with ST's lsm6dso_reg.c and lsm6dso_reg.h and
//!   c/traffic's lsm6dso_os_impl.h and lsm6dso_stream_req_impl.h, which
//!   send the bus transfers, waits, clocks, INT1 and the request's
//!   completions to the simulated chip of src/chip.rs through function
//!   pointers set at run time.
//! - c/decoder_harness.c (port/zephyr/lsm6dso_decoder.c included) with the
//!   sensor API's fakes (common/tests/fakes).
//!
//! `char` is signed, as run.sh compiles it; the driver uses no plain
//! `char`. -Os, as the firmware builds compile the driver, so that what
//! GCC makes of the C's few signed overflows (the bias tracker's sums) is
//! what the board runs.

use std::env;
use std::path::{Path, PathBuf};

fn build(files: &[PathBuf], includes: &[PathBuf], werror: bool) -> Vec<PathBuf> {
    let mut build = cc::Build::new();
    build
        .flag("-std=c17")
        .flag("-Wall")
        .flag("-Wextra")
        .flag("-Os")
        .warnings(false)
        .cargo_metadata(false);
    if werror {
        build.flag("-Werror");
    }
    for dir in includes {
        build.include(dir);
    }
    for file in files {
        build.file(file);
    }
    build.compile_intermediates()
}

fn main() {
    let manifest = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap());
    let common = manifest.join("../../../common").canonicalize().unwrap();
    let lsm = common.join("drivers/lsm6dso");
    let tests = common.join("tests");
    let c = manifest.join("c");
    let st = lsm.join("lsm6dso_STdC");
    let st_c = st.join("lsm6dso_reg.c");
    assert!(
        Path::new(&st_c).exists(),
        "{} is missing: run `cmake -P common/drivers/lsm6dso/lsm6dso_STdC.cmake` first",
        st_c.display()
    );

    let mut objects = Vec::new();
    objects.extend(build(
        &[
            lsm.join("lsm6dso_fifo.c"),
            lsm.join("lsm6dso_cal.c"),
            c.join("pure_harness.c"),
        ],
        &[lsm.join("include")],
        true,
    ));
    let core_includes = [
        c.join("include"),
        lsm.clone(),
        lsm.join("include"),
        lsm.join("internal"),
        lsm.join("port"),
        st.clone(),
    ];
    objects.extend(build(&[c.join("core_harness.c")], &core_includes, true));
    objects.extend(build(
        std::slice::from_ref(&st_c),
        std::slice::from_ref(&st),
        false,
    ));
    objects.extend(build(
        &[c.join("stream_harness.c")],
        &[
            c.join("include"),
            tests.join("lsm6dso_os_host"),
            lsm.clone(),
            lsm.join("include"),
            lsm.join("internal"),
            lsm.join("port"),
            tests.join("fakes"),
        ],
        true,
    ));
    objects.extend(build(
        &[c.join("traffic_harness.c")],
        &[
            c.join("traffic"),
            lsm.clone(),
            lsm.join("include"),
            lsm.join("internal"),
            lsm.join("port"),
            st.clone(),
        ],
        true,
    ));
    objects.extend(build(
        &[c.join("decoder_harness.c")],
        &[
            tests.join("fakes"),
            lsm.join("include"),
            lsm.join("internal"),
            lsm.join("port"),
            lsm.join("port/zephyr"),
        ],
        true,
    ));

    cc::Build::new().objects(&objects).compile("lsm6dso_ref");

    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed={}", c.display());
    println!("cargo:rerun-if-changed={}", lsm.display());
    println!("cargo:rerun-if-changed={}", tests.join("fakes").display());
    println!(
        "cargo:rerun-if-changed={}",
        tests.join("lsm6dso_os_host").display()
    );
}
