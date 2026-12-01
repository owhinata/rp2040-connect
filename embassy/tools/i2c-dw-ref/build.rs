// SPDX-License-Identifier: MIT
//! Builds the C reference of the differential tests into one static
//! library: the RTOS builds' I2C core, common/drivers/i2c_dw/i2c_dw.c
//! (read only, as it is), with c/include's host boundary
//! (i2c_dw_os_impl.h, app_log.h, i2c_dw_instance.h) and c/harness.c, with
//! the cc crate (the library is linked into the test programs, whose Rust
//! side gives the C its registers, waits and DMA). Only this host-only
//! crate builds C; the firmware links none.
//!
//! The core's register accesses go to the simulation: the core's
//! internal/i2c_dw_registers.h is copied to OUT_DIR as
//! i2c_dw_registers_hooked.h with its two volatile accesses (in
//! i2c_dw_read32() and i2c_dw_write32()) replaced by calls of
//! harness_read32() and harness_write32(); c/include's i2c_dw_os_impl.h,
//! which the core reads first, includes the copy, whose include guard (the
//! same) then keeps the original out. Nothing else of the core changes.
//!
//! The flags of common/tests/run.sh (-std=c17, -Wall -Wextra -Werror);
//! -O1.

use std::env;
use std::fs;
use std::path::PathBuf;

fn main() {
    let manifest = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap());
    let common = manifest.join("../../../common").canonicalize().unwrap();
    let dw = common.join("drivers/i2c_dw");
    let c = manifest.join("c");
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    let hooked = out.join("hooked");
    fs::create_dir_all(&hooked).unwrap();

    let registers = dw.join("internal/i2c_dw_registers.h");
    let text = fs::read_to_string(&registers).unwrap();
    let read = "return *(volatile uint32_t *)addr;";
    let write = "*(volatile uint32_t *)addr = data;";
    assert_eq!(
        text.matches(read).count(),
        1,
        "{read} in {}",
        registers.display()
    );
    assert_eq!(
        text.matches(write).count(),
        1,
        "{write} in {}",
        registers.display()
    );
    let text = text
        .replace(read, "return harness_read32(addr);")
        .replace(write, "harness_write32(data, addr);")
        .replacen(
            "#include <stdint.h>\n",
            "#include <stdint.h>\n\nuint32_t harness_read32(uintptr_t addr);\n\
             void harness_write32(uint32_t data, uintptr_t addr);\n",
            1,
        );
    fs::write(hooked.join("i2c_dw_registers_hooked.h"), text).unwrap();

    cc::Build::new()
        .flag("-std=c17")
        .flag("-Wall")
        .flag("-Wextra")
        .flag("-Werror")
        .flag("-O1")
        .warnings(false)
        .include(c.join("include"))
        .include(&hooked)
        .include(dw.join("include"))
        .include(dw.join("internal"))
        .include(dw.join("port"))
        .file(dw.join("i2c_dw.c"))
        .file(c.join("harness.c"))
        .compile("i2c_dw_ref");

    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed={}", c.display());
    println!("cargo:rerun-if-changed={}", dw.display());
}
