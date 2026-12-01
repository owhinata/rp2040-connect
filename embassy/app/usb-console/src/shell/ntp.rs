// SPDX-License-Identifier: Apache-2.0
//! "ntp" (common/shell/ntp/ntp_shell.c): "ntp status" shows the time
//! synchronization (src/time_sync.rs) from one snapshot of its state
//! (time_sync_status_get()) and the server options (CONFIG_NINA_NTP_*),
//! with the same lines.

use shell::{Entry, Subcmds, shell_print};

use super::{Cmd, Sh};
use crate::time_sync::{
    CONFIG_NINA_NTP_INTERVAL_MS, CONFIG_NINA_NTP_PORT, TimeSyncStatus, time_sync_status_get,
};

#[derive(Clone, Copy)]
pub enum Id {
    Status,
}

static SUBCMDS: [Entry<Cmd>; 1] = [Entry::cmd(
    "status",
    Subcmds::None,
    "Show time synchronization status",
    Some(Cmd::Ntp(Id::Status)),
)];

pub const NTP: Entry<Cmd> = Entry::cmd(
    "ntp",
    Subcmds::Static(&SUBCMDS),
    "Network time synchronization",
    None,
);

pub async fn run(id: Id, sh: &mut Sh, _argv: &[&[u8]]) -> i32 {
    match id {
        Id::Status => cmd_ntp_status(sh).await,
    }
}

/// ITEM(): "  %-27s " with the name and its colon, then the value.
macro_rules! item {
    ($sh:expr, $name:literal, $($arg:tt)*) => {
        shell_print!($sh, "  {:<27} {}", concat!($name, ":"), format_args!($($arg)*))
    };
}

/// "a.b.c.d".
struct Dotted([u8; 4]);

impl core::fmt::Display for Dotted {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let a = self.0;
        write!(f, "{}.{}.{}.{}", a[0], a[1], a[2], a[3])
    }
}

/// The server's address, or "none" before the first resolution.
struct Server(Option<[u8; 4]>);

impl core::fmt::Display for Server {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self.0 {
            Some(a) => Dotted(a).fmt(f),
            None => f.write_str("none"),
        }
    }
}

async fn cmd_ntp_status(sh: &mut Sh) -> i32 {
    let st: TimeSyncStatus = time_sync_status_get();
    const USEC_PER_SEC: i64 = 1_000_000;

    shell_print!(
        sh,
        "state: {}",
        if st.ready {
            "synchronized"
        } else {
            "not synchronized"
        }
    );
    item!(
        sh,
        "server",
        "{}:{} (default gateway)",
        Server(st.server),
        CONFIG_NINA_NTP_PORT
    );
    item!(sh, "interval_ms", "{}", CONFIG_NINA_NTP_INTERVAL_MS);
    if st.ready {
        item!(
            sh,
            "unix_time",
            "{}.{:06}",
            st.smoothed_us / USEC_PER_SEC,
            st.smoothed_us % USEC_PER_SEC
        );
        item!(sh, "last_reply_ms_ago", "{}", st.last_reply_age_ms);
    }
    shell_print!(sh, "exchanges:");
    item!(sh, "queries", "{}", st.queries);
    item!(sh, "replies", "{}", st.replies);
    item!(sh, "timeouts", "{}", st.timeouts);
    item!(sh, "rejected", "{}", st.rejected);
    item!(sh, "last_error", "{}", st.last_error);
    if st.replies == 0 {
        return 0;
    }
    // Round trip without the server's processing time. Half of the one in
    // use bounds the error from an asymmetric path.
    shell_print!(sh, "round_trip:");
    item!(sh, "last_us", "{}", st.last_delay_us);
    item!(sh, "min_us", "{}", st.min_delay_us);
    if st.ready {
        item!(sh, "in_use_us", "{}", st.delay_us);
    }
    shell_print!(sh, "clock:");
    item!(sh, "rate_valid", "{}", u8::from(st.rate_valid));
    item!(sh, "rate_ppb", "{}", st.rate_ppb);
    item!(sh, "last_residual_us", "{}", st.last_residual_us);
    item!(sh, "slew_ppb", "{}", st.slew_ppb);
    if st.ready {
        item!(
            sh,
            "smoothed_minus_estimate_us",
            "{}",
            st.smoothed_us - st.unix_us
        );
    }
    item!(sh, "steps", "{}", st.steps);
    item!(sh, "realtime_clock_steps", "{}", st.clock_steps);
    0
}
