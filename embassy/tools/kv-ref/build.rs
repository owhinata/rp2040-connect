// SPDX-License-Identifier: MIT
//! Builds the C reference of the differential tests: c/harness.c with the
//! RTOS builds' key-value store, settings and NVS from common/ (read only),
//! compiled by the host's C compiler (`$CC`, else `cc`) as
//! common/tests/run.sh builds them for its kv_settings test, into a static
//! library that the tests link. Only this host-only crate builds C; the
//! firmware links none.

use std::env;
use std::path::PathBuf;
use std::process::Command;

fn main() {
    let manifest = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap());
    let common = manifest.join("../../../common").canonicalize().unwrap();
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    let cc = env::var_os("CC").unwrap_or_else(|| "cc".into());
    let ar = env::var_os("AR").unwrap_or_else(|| "ar".into());

    // The copies of Zephyr's files, unchanged and built without warnings as
    // in run.sh; the store and the harness with the warnings on.
    let zephyr_copies = [
        "compat/subsys/kvss/nvs/nvs.c",
        "compat/subsys/settings/src/settings.c",
        "compat/subsys/settings/src/settings_store.c",
        "compat/subsys/settings/src/settings_init.c",
        "compat/subsys/settings/src/settings_nvs.c",
        "compat/subsys/crc/crc8_sw.c",
    ];
    let checked = [
        "services/kv/kv_store.c",
        "services/kv/port/generic/kv_store_wipe.c",
        "tests/zephyr_fakes/zephyr_kernel_host.c",
    ];
    // run.sh's include path of kv_settings, with common/compat for the
    // harness's #include "zephyr_flash_kv.c".
    let includes = [
        "tests/kv_fakes",
        "tests/zephyr_fakes",
        "compat/include",
        "compat/port",
        "services/kv/include",
        "compat/subsys/settings/include",
        "compat/subsys/settings/src",
        "compat/subsys/kvss/nvs",
        "tests",
        "compat",
    ];
    let config = common.join("compat/include/zephyr_kv_config.h");

    let mut sources: Vec<(PathBuf, bool)> = Vec::new();
    sources.extend(zephyr_copies.iter().map(|s| (common.join(s), false)));
    sources.extend(checked.iter().map(|s| (common.join(s), true)));
    sources.push((manifest.join("c/harness.c"), true));

    let mut objects = Vec::new();
    for (i, (src, warnings)) in sources.iter().enumerate() {
        let obj = out.join(format!(
            "{i}_{}.o",
            src.file_stem().unwrap().to_string_lossy()
        ));
        let mut cmd = Command::new(&cc);
        cmd.args([
            "-std=gnu17",
            "-O1",
            "-g",
            "-fPIC",
            "-ffunction-sections",
            "-fdata-sections",
            "-funsigned-char",
            "-D_GNU_SOURCE",
        ]);
        if *warnings {
            cmd.args(["-Wall", "-Wextra", "-Werror", "-Wno-clobbered"]);
        } else {
            cmd.arg("-w");
        }
        cmd.arg("-include").arg(&config);
        for dir in &includes {
            cmd.arg("-I").arg(common.join(dir));
        }
        cmd.arg("-c").arg(src).arg("-o").arg(&obj);
        let status = cmd
            .status()
            .unwrap_or_else(|e| panic!("cannot run the C compiler {cc:?}: {e}"));
        assert!(status.success(), "{} did not compile", src.display());
        objects.push(obj);
    }

    let lib = out.join("libkvref.a");
    let _ = std::fs::remove_file(&lib);
    let status = Command::new(&ar)
        .arg("crs")
        .arg(&lib)
        .args(&objects)
        .status()
        .unwrap_or_else(|e| panic!("cannot run {ar:?}: {e}"));
    assert!(status.success(), "the C reference's archive did not build");

    println!("cargo:rustc-link-search=native={}", out.display());
    println!("cargo:rustc-link-lib=static=kvref");
    for (src, _) in &sources {
        println!("cargo:rerun-if-changed={}", src.display());
    }
    for dir in &includes {
        println!("cargo:rerun-if-changed={}", common.join(dir).display());
    }
    println!("cargo:rerun-if-changed={}", config.display());
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-env-changed=CC");
    println!("cargo:rerun-if-env-changed=AR");
}
