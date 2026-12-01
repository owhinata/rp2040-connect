// SPDX-License-Identifier: MIT
//! The shell's commands: the root table (common/app/port/pico_sdk/
//! commands.c), sorted by name as Zephyr's "help" lists them, and the
//! dispatch of the handler ids.
//!
//! One module per directory of common/shell/<command>/ (kernel: "bootsel",
//! "date", "devmem", "fault", "free", "id", "ps", "reboot", "sleep",
//! "uptime", "version"; "dmesg"; "i2c";
//! "i2c_dma"; "imu"; "kv"; net: "ifconfig"; "nina"; "ntp"; "sensor"; "wifi";
//! "zperf");
//! "help" is the shell's own (crates/shell). A module defines its `Id` (the handlers it
//! has), its root entries (naming handlers as `Cmd::<Variant>(Id::...)`)
//! and `run(id, sh, argv)`. Registering a root command is one line of
//! [`root_table!`] below: `Variant => module::ENTRY`, which makes the
//! variant of [`Cmd`], its arm in the dispatch and its place in the table.

mod dmesg;
mod help;
mod i2c;
mod i2c_dma;
mod imu;
pub mod kernel;
mod kv;
mod line;
mod net;
mod nina;
mod ntp;
mod sensor;
pub mod wifi;
mod zperf;

use shell::{Entry, Handler};

use crate::console::{Session, SessionTerm};

/// A command's session handle.
pub type Sh = shell::Shell<SessionTerm, Cmd>;

/// The session a command runs on, for a task that prints on it later
/// ([`crate::console::session_print`]).
pub fn session(sh: &mut Sh) -> Session {
    sh.console().terminal().session()
}

macro_rules! root_table {
    ($($variant:ident => $module:ident :: $entry:ident),* $(,)?) => {
        /// The handler ids: one variant per root command, with the id of
        /// the handler in its module.
        #[derive(Clone, Copy)]
        pub enum Cmd {
            $($variant($module::Id),)*
        }

        impl Handler<SessionTerm> for Cmd {
            async fn run(self, sh: &mut Sh, argv: &[&[u8]]) -> i32 {
                match self {
                    $(Cmd::$variant(id) => $module::run(id, sh, argv).await,)*
                }
            }
        }

        /// The root commands, sorted by name.
        pub static ROOT: [Entry<Cmd>; [$(stringify!($variant)),*].len()] =
            [$($module::$entry),*];
    };
}

root_table! {
    Bootsel => kernel::BOOTSEL,
    Date => kernel::DATE,
    Devmem => kernel::DEVMEM,
    Dmesg => dmesg::DMESG,
    Fault => kernel::FAULT,
    Free => kernel::FREE,
    Help => help::HELP,
    I2c => i2c::I2C,
    I2cDma => i2c_dma::I2C_DMA,
    Id => kernel::ID,
    Ifconfig => net::IFCONFIG,
    Imu => imu::IMU,
    Kv => kv::KV,
    Nina => nina::NINA,
    Ntp => ntp::NTP,
    Ps => kernel::PS,
    Reboot => kernel::REBOOT,
    Sensor => sensor::SENSOR,
    Sleep => kernel::SLEEP,
    Uptime => kernel::UPTIME,
    Version => kernel::VERSION,
    Wifi => wifi::WIFI,
    Zperf => zperf::ZPERF,
}

const _: () = assert!(
    shell::names_sorted(&ROOT),
    "the root table is sorted by name"
);
