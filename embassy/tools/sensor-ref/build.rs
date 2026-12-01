// SPDX-License-Identifier: MIT
//! Builds the C reference of the differential tests: c/harness.c with the
//! RTOS builds' "sensor" command (common/shell/sensor/sensor_shell.c,
//! common/compat/sensor_shell_stream.c), the sensor API's default iodev
//! and decoder (common/compat/sensor_default_rtio.c, through
//! c/rtio_harness.c), the LSM6DSO's combined decoder with its FIFO words
//! and conversion (common/drivers/lsm6dso: port/zephyr/lsm6dso_decoder.c,
//! lsm6dso_fifo.c, lsm6dso_cal.c) and the layer's RTIO, memory blocks,
//! RTIO work queue and work queues on the fake kernel of
//! common/tests/zephyr_fakes, all read only, compiled by the host's C
//! compiler (`$CC`, else `cc`) into one program, whose path the tests get
//! as `SENSOR_REF`. Only this host-only crate builds C; the firmware links
//! none.
//!
//! As on the RP2040: 32-bit (`-m32`: the 32-bit `long` of strtol() and
//! strtoul(), the 4-byte pointers of the structures), newlib's error
//! numbers (c/newlib_errno.h). The sources are compiled as the FreeRTOS
//! build compiles them (common/shell/sensor/port/pico_sdk/
//! sensor_shell.cmake): the prelude of the shared sources first, the
//! layer's headers, sensor_shell.c's own warnings off; its command root
//! is a global (Z_SHELL_CMD_ROOT_GLOBAL), as in the FreeRTOS build.

use std::env;
use std::path::PathBuf;
use std::process::Command;

fn main() {
    let manifest = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap());
    let common = manifest.join("../../../common").canonicalize().unwrap();
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    let exe = out.join("sensor_ref");
    let cc = env::var_os("CC").unwrap_or_else(|| "cc".into());

    let lsm = common.join("drivers/lsm6dso");
    // The C of common/ without warnings, as common/tests/run.sh builds
    // the copies of Zephyr's files; the harnesses with them.
    let sources: [(PathBuf, bool); 11] = [
        (manifest.join("c/harness.c"), true),
        (manifest.join("c/rtio_harness.c"), true),
        (common.join("compat/sensor_shell_stream.c"), false),
        (lsm.join("port/zephyr/lsm6dso_decoder.c"), false),
        (lsm.join("lsm6dso_fifo.c"), false),
        (lsm.join("lsm6dso_cal.c"), false),
        (common.join("compat/zephyr_rtio.c"), false),
        (common.join("compat/zephyr_mem_blocks.c"), false),
        (common.join("compat/zephyr_rtio_workq.c"), false),
        (common.join("compat/zephyr_work.c"), false),
        (
            common.join("tests/zephyr_fakes/zephyr_kernel_host.c"),
            false,
        ),
    ];
    let includes = [
        common.join("tests/zephyr_fakes"),
        common.join("compat/include"),
        common.join("compat/port"),
        common.join("compat/port/generic"),
        common.join("shell/sensor/port/generic"),
        common.join("shell/sensor"),
        lsm.join("include"),
        lsm.join("internal"),
        lsm.join("port"),
        lsm.join("port/zephyr"),
        common.join("compat"),
    ];
    let errno = manifest.join("c/newlib_errno.h");
    let prelude = common.join("compat/port/generic/common_prelude.h");

    let mut objects = Vec::new();
    for (i, (src, warnings)) in sources.iter().enumerate() {
        let obj = out.join(format!(
            "{i}_{}.o",
            src.file_stem().unwrap().to_string_lossy()
        ));
        let mut cmd = Command::new(&cc);
        cmd.args([
            "-m32",
            "-std=gnu17",
            "-O1",
            "-g",
            "-ffunction-sections",
            "-fdata-sections",
            "-D_DEFAULT_SOURCE",
            "-DZ_SHELL_CMD_ROOT_GLOBAL",
        ]);
        if *warnings {
            // sensor_shell.c, included by harness.c, compares signed with
            // unsigned and leaves parameters unused (sensor_shell.cmake).
            cmd.args([
                "-Wall",
                "-Wextra",
                "-Werror",
                "-Wno-sign-compare",
                "-Wno-unused-parameter",
            ]);
        } else {
            cmd.arg("-w");
        }
        cmd.arg("-include").arg(&errno);
        cmd.arg("-include").arg(&prelude);
        for dir in &includes {
            cmd.arg("-I").arg(dir);
        }
        cmd.arg("-c").arg(src).arg("-o").arg(&obj);
        let status = cmd
            .status()
            .unwrap_or_else(|e| panic!("cannot run the C compiler {cc:?}: {e}"));
        assert!(
            status.success(),
            "{} did not compile (a 32-bit build needs the host's multilib)",
            src.display()
        );
        objects.push(obj);
    }

    let status = Command::new(&cc)
        .arg("-m32")
        .arg("-Wl,--gc-sections")
        .args(&objects)
        .arg("-o")
        .arg(&exe)
        .status()
        .unwrap_or_else(|e| panic!("cannot run the C compiler {cc:?}: {e}"));
    assert!(status.success(), "the C reference did not link");

    println!("cargo:rustc-env=SENSOR_REF={}", exe.display());
    for (src, _) in &sources {
        println!("cargo:rerun-if-changed={}", src.display());
    }
    for dir in &includes {
        println!("cargo:rerun-if-changed={}", dir.display());
    }
    println!(
        "cargo:rerun-if-changed={}",
        common.join("shell/sensor/sensor_shell.c").display()
    );
    println!(
        "cargo:rerun-if-changed={}",
        common.join("compat/sensor_default_rtio.c").display()
    );
    println!("cargo:rerun-if-changed={}", errno.display());
    println!("cargo:rerun-if-changed={}", prelude.display());
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-env-changed=CC");
}
