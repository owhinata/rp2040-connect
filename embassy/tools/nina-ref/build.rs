// SPDX-License-Identifier: MIT
//! Builds the C reference of the differential tests into one static
//! library: c/harness.c, which includes the RTOS builds' NINA core
//! (common/drivers/nina: internal/nina_proto.c, internal/nina_wait.c and
//! nina_wifi.c, read only, as they are) and implements its boundary
//! (port/nina_bus.h, port/nina_os.h) on the test's simulated module; the
//! sockets (c/harness_sock.c: nina_sock.c; c/harness_socket.c:
//! port/zephyr/nina_socket.c on the fakes of c/zephyr and a descriptor
//! table), the resolver (c/harness_dns.c: nina_dns.c, with
//! common/compat/libc_net/inet.c's inet_pton(), c/harness_inet.c) and the
//! passthrough mode (c/harness_passthrough.c: nina_passthrough.c, with
//! common/compat/log/fault_record.c for the fatal error record's words); with
//! the cc crate (the library is linked into the test programs, whose Rust
//! side is the simulation). Only this host-only crate builds C; the
//! firmware links none.
//!
//! The flags of common/tests/run.sh (-Wall -Wextra -Werror), -std=gnu17
//! (the host's socket headers); -O1.

use std::env;
use std::path::PathBuf;

fn main() {
    let manifest = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap());
    let nina = manifest
        .join("../../../common/drivers/nina")
        .canonicalize()
        .unwrap();
    let c = manifest.join("c");
    let compat = manifest
        .join("../../../common/compat")
        .canonicalize()
        .unwrap();

    let libc_net = manifest
        .join("../../../common/compat/libc_net")
        .canonicalize()
        .unwrap();

    cc::Build::new()
        .flag("-std=gnu17")
        .flag("-Wall")
        .flag("-Wextra")
        .flag("-Werror")
        .flag("-O1")
        .warnings(false)
        .include(&c)
        .include(c.join("zephyr"))
        .include(&nina)
        .include(nina.join("include"))
        .include(nina.join("internal"))
        .include(nina.join("port"))
        .include(&libc_net)
        .include(compat.join("include"))
        .file(c.join("harness.c"))
        .file(c.join("harness_sock.c"))
        .file(c.join("harness_socket.c"))
        .file(c.join("harness_dns.c"))
        .file(c.join("harness_inet.c"))
        .file(c.join("harness_passthrough.c"))
        .file(compat.join("log/fault_record.c"))
        .compile("nina_ref");

    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed={}", c.display());
    println!(
        "cargo:rerun-if-changed={}",
        libc_net.join("inet.c").display()
    );
    for f in ["include/fault_record.h", "log/fault_record.c"] {
        println!("cargo:rerun-if-changed={}", compat.join(f).display());
    }
    for f in [
        "nina_passthrough.c",
        "include/nina_passthrough.h",
        "port/nina_passthrough_bus.h",
        "port/nina_passthrough_os.h",
        "nina_wifi.c",
        "nina_sock.c",
        "nina_dns.c",
        "include/nina_dns.h",
        "internal/nina_sock.h",
        "port/zephyr/nina_socket.c",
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
