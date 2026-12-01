// SPDX-License-Identifier: Apache-2.0
//! "i2c_dma" (common/shell/i2c_dma/i2c_dma_shell.c): "i2c_dma mode
//! [on|off]" and "i2c_dma stats" on I2C0's DMA reads (crates/i2c-dw), with
//! the same syntax, help texts and output. "mode" takes 0 or 1 argument,
//! "stats" none; more is the shell's "wrong parameter count". "i2c_dma"
//! alone prints the help. "mode on|off" only sets the flag: nothing waits
//! for a transfer in progress, so switch while no stream or transfer runs.

use i2c_dw::port::rp2040::I2C0_DMA;
use shell::{Entry, Subcmds, shell_error, shell_print};

use super::{Cmd, Sh};

#[derive(Clone, Copy)]
pub enum Id {
    Mode,
    Stats,
}

const EINVAL: i32 = 22;

static SUBCMDS: [Entry<Cmd>; 2] = [
    Entry::cmd_arg(
        "mode",
        Subcmds::None,
        "Set or show I2C DMA mode: [on|off]",
        Some(Cmd::I2cDma(Id::Mode)),
        1,
        1,
    ),
    Entry::cmd_arg(
        "stats",
        Subcmds::None,
        "Show RP2040 I2C DMA counters",
        Some(Cmd::I2cDma(Id::Stats)),
        1,
        0,
    ),
];

pub const I2C_DMA: Entry<Cmd> = Entry::cmd(
    "i2c_dma",
    Subcmds::Static(&SUBCMDS),
    "RP2040 I2C DMA controls",
    None,
);

pub async fn run(id: Id, sh: &mut Sh, argv: &[&[u8]]) -> i32 {
    match id {
        Id::Mode => i2c_dw_dma_mode(sh, argv).await,
        Id::Stats => i2c_dw_dma_stats(sh).await,
    }
}

async fn i2c_dw_dma_stats(sh: &mut Sh) -> i32 {
    let stats = I2C0_DMA.get_stats();
    shell_print!(
        sh,
        "dma_transfers={} dma_bytes={} dma_errors={} dma_fallbacks={}",
        stats.transfers,
        stats.bytes,
        stats.errors,
        stats.fallbacks
    );
    0
}

async fn i2c_dw_dma_mode(sh: &mut Sh, argv: &[&[u8]]) -> i32 {
    if argv.len() == 2 {
        match argv[1] {
            b"on" => I2C0_DMA.set_enabled(true),
            b"off" => I2C0_DMA.set_enabled(false),
            _ => {
                shell_error!(sh, "Expected on or off");
                return -EINVAL;
            }
        }
    }
    shell_print!(
        sh,
        "i2c_dma={}",
        if I2C0_DMA.enabled() { "on" } else { "off" }
    );
    0
}
