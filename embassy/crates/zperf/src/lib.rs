// SPDX-License-Identifier: MIT
//! The "zperf" command of the RTOS builds on the Pico SDK: the TCP tests
//! of the iperf3 protocol both ways (the PC runs "iperf3 -s" or "iperf3 -c
//! <board>"), with no allocation and no OS of its own.
//!
//! - [`zperf_iperf3`]: the minimal iperf3 (common/compat/zperf_iperf3.c,
//!   internal/zperf_iperf3.h and the layer's <zephyr/net/zperf.h>): the
//!   JSON of the parameters and results, the client of "zperf tcp upload"
//!   ([`ZperfClient`]) and the server of "zperf tcp download"
//!   ([`ZperfServer`], its thread [`ZperfServer::server_thread`]), on the
//!   sockets, clocks and report of [`ZperfOs`].
//! - [`zperf_shell`]: the command's argument parsing, help texts and
//!   output (common/shell/zperf/zperf_shell.c), as functions that write
//!   the C's text into a [`zperf_shell::Text`].
//!
//! The firmware implements [`ZperfOs`] on the NINA-W102's sockets and
//! embassy-time; the host tests (tools/zperf-ref) on a simulated network
//! shared with the C.
#![no_std]

pub mod zperf_iperf3;
pub mod zperf_shell;

pub use nina::Errno;
pub use zperf_iperf3::{
    SockOpt, ZperfClient, ZperfDownloadParams, ZperfOs, ZperfResults, ZperfServer, ZperfStatus,
    ZperfUploadParams,
};
