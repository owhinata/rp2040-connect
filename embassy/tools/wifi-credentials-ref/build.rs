// SPDX-License-Identifier: MIT
//! Builds the C reference of the differential tests: c/harness.c with the
//! RTOS builds' stored Wi-Fi credentials, Wi-Fi helpers, settings, NVS and
//! the key-value area's flash device from common/ (read only), compiled by
//! the host's C compiler (`$CC`, else `cc`) into one program, whose path
//! the tests get as `WIFI_CREDENTIALS_REF`. Only this host-only crate
//! builds C; the firmware links none.
//!
//! The entry is stored as the C struct is in memory, so the program has
//! the RP2040's layout: 32-bit (`-m32`, a 4-byte `size_t`) with one-byte
//! enums (`-fshort-enums`, as arm-none-eabi), checked by the harness.
//! `char` is unsigned, as on the RP2040. c/newlib_errno.h gives the errno
//! numbers the board's values.

use std::env;
use std::path::PathBuf;
use std::process::Command;

fn main() {
    let manifest = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap());
    let common = manifest.join("../../../common").canonicalize().unwrap();
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    let exe = out.join("wifi_credentials_ref");
    let cc = env::var_os("CC").unwrap_or_else(|| "cc".into());

    // The copies of Zephyr's files, built without warnings as in
    // common/tests/run.sh; the harness with the warnings on.
    let copies = [
        "compat/wifi_credentials.c",
        "compat/wifi_credentials_backend_settings.c",
        "compat/zephyr_wifi_utils.c",
        "compat/zephyr_flash_kv.c",
        "compat/subsys/kvss/nvs/nvs.c",
        "compat/subsys/settings/src/settings.c",
        "compat/subsys/settings/src/settings_store.c",
        "compat/subsys/settings/src/settings_init.c",
        "compat/subsys/settings/src/settings_nvs.c",
        "compat/subsys/crc/crc8_sw.c",
        "tests/zephyr_fakes/zephyr_kernel_host.c",
    ];
    // The harness's headers first (net_if.h), then tools/kv-ref's include
    // path with common/compat/internal for the library's own header.
    let includes = [
        manifest.join("c/include"),
        common.join("tests/kv_fakes"),
        common.join("tests/zephyr_fakes"),
        common.join("compat/include"),
        common.join("compat/port"),
        common.join("compat/internal"),
        common.join("compat/subsys/settings/include"),
        common.join("compat/subsys/settings/src"),
        common.join("compat/subsys/kvss/nvs"),
        common.join("tests"),
        common.join("compat"),
    ];
    let errno = manifest.join("c/newlib_errno.h");
    let config = common.join("compat/include/zephyr_kv_config.h");

    let mut sources: Vec<(PathBuf, bool)> =
        copies.iter().map(|s| (common.join(s), false)).collect();
    sources.push((manifest.join("c/harness.c"), true));

    let mut objects = Vec::new();
    for (i, (src, warnings)) in sources.iter().enumerate() {
        let obj = out.join(format!(
            "{i}_{}.o",
            src.file_stem().unwrap().to_string_lossy()
        ));
        let mut cmd = Command::new(&cc);
        cmd.args([
            "-m32",
            "-fshort-enums",
            "-funsigned-char",
            "-std=gnu17",
            "-O1",
            "-g",
            "-ffunction-sections",
            "-fdata-sections",
            "-D_GNU_SOURCE",
        ]);
        if *warnings {
            cmd.args(["-Wall", "-Wextra", "-Werror"]);
        } else {
            cmd.arg("-w");
        }
        cmd.arg("-include").arg(&errno);
        cmd.arg("-include").arg(&config);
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
        // The fake kernel's work queue is not linked (nothing here uses
        // it).
        .arg("-Wl,--gc-sections")
        .args(&objects)
        .arg("-o")
        .arg(&exe)
        .status()
        .unwrap_or_else(|e| panic!("cannot run the C compiler {cc:?}: {e}"));
    assert!(status.success(), "the C reference did not link");

    println!("cargo:rustc-env=WIFI_CREDENTIALS_REF={}", exe.display());
    for (src, _) in &sources {
        println!("cargo:rerun-if-changed={}", src.display());
    }
    for dir in &includes {
        println!("cargo:rerun-if-changed={}", dir.display());
    }
    println!("cargo:rerun-if-changed={}", errno.display());
    println!("cargo:rerun-if-changed={}", config.display());
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-env-changed=CC");
}
