// SPDX-License-Identifier: MIT
//! "kv" (common/shell/kv/kv_shell.c): set, sethex, get and delete on the
//! key-value store (src/kv_store.rs) and "kv wipe confirm", which erases
//! the whole store. The word "confirm" is required, so that a mistyped
//! "kv" line does not erase the calibration and the Wi-Fi credentials; the
//! wipe also empties the credentials' SSID cache (src/wifi_cred.rs). The
//! firmware's keys ("sys.", [`kv_store_key_allowed`]) are refused. Same
//! syntax, help texts, output and return codes.

use kv::{Error, KV_STORE_VALUE_MAX, kv_store_key_allowed};
use shell::hex::{bin2hex, hex2bin};
use shell::{Entry, Subcmds, shell_error, shell_print};

use super::{Cmd, Sh};
use crate::{kv_store, wifi_cred};

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Id {
    Set,
    Sethex,
    Get,
    Delete,
    Wipe,
}

static SUBCMDS: [Entry<Cmd>; 5] = [
    Entry::cmd_arg(
        "set",
        Subcmds::None,
        "Store a text value: <key> <value>",
        Some(Cmd::Kv(Id::Set)),
        3,
        0,
    ),
    Entry::cmd_arg(
        "sethex",
        Subcmds::None,
        "Store hex bytes: <key> <hex>",
        Some(Cmd::Kv(Id::Sethex)),
        3,
        0,
    ),
    Entry::cmd_arg(
        "get",
        Subcmds::None,
        "Print a value as hex: <key>",
        Some(Cmd::Kv(Id::Get)),
        2,
        0,
    ),
    Entry::cmd_arg(
        "delete",
        Subcmds::None,
        "Delete a value: <key>",
        Some(Cmd::Kv(Id::Delete)),
        2,
        0,
    ),
    Entry::cmd_arg(
        "wipe",
        Subcmds::None,
        "Erase the whole store (also Wi-Fi credentials): confirm",
        Some(Cmd::Kv(Id::Wipe)),
        2,
        0,
    ),
];

pub const KV: Entry<Cmd> = Entry::cmd(
    "kv",
    Subcmds::Static(&SUBCMDS),
    "Application key-value storage",
    None,
);

pub async fn run(id: Id, sh: &mut Sh, argv: &[&[u8]]) -> i32 {
    if id != Id::Wipe && !kv_store_key_allowed(argv[1]) {
        shell_error!(sh, "Reserved key");
        return Error::EACCES.errno();
    }
    match id {
        Id::Set => cmd_set(sh, argv[1], argv[2]).await,
        Id::Sethex => cmd_sethex(sh, argv[1], argv[2]).await,
        Id::Get => cmd_get(sh, argv[1]).await,
        Id::Delete => cmd_delete(sh, argv[1]).await,
        Id::Wipe => cmd_wipe(sh, argv[1]).await,
    }
}

/// The text as a C string (up to a NUL, as `strlen()` sees it).
fn cstr(s: &[u8]) -> &[u8] {
    s.iter().position(|&b| b == 0).map_or(s, |n| &s[..n])
}

/// "Saved" or "KV write failed: <errno>", and the return code.
async fn saved(sh: &mut Sh, ret: Result<(), Error>) -> i32 {
    match ret {
        Ok(()) => {
            shell_print!(sh, "Saved");
            0
        }
        Err(e) => {
            shell_error!(sh, "KV write failed: {}", e);
            e.errno()
        }
    }
}

async fn cmd_set(sh: &mut Sh, key: &[u8], value: &[u8]) -> i32 {
    let ret = kv_store::lock().await.set(key, cstr(value));
    saved(sh, ret).await
}

async fn cmd_sethex(sh: &mut Sh, key: &[u8], hex: &[u8]) -> i32 {
    let mut value = [0u8; KV_STORE_VALUE_MAX];
    let hex = cstr(hex);
    let chars = hex.len();
    if chars == 0 || !chars.is_multiple_of(2) || chars > value.len() * 2 {
        shell_error!(sh, "Expected 1-128 bytes as hexadecimal pairs");
        return Error::EINVAL.errno();
    }
    let len = hex2bin(hex, &mut value);
    if len != chars / 2 {
        shell_error!(sh, "Invalid hexadecimal value");
        return Error::EINVAL.errno();
    }
    let ret = kv_store::lock().await.set(key, &value[..len]);
    saved(sh, ret).await
}

async fn cmd_get(sh: &mut Sh, key: &[u8]) -> i32 {
    let mut value = [0u8; KV_STORE_VALUE_MAX];
    let mut hex = [0u8; 2 * KV_STORE_VALUE_MAX + 1];
    let ret = kv_store::lock().await.get(key, &mut value);
    let len = match ret {
        Ok(len) => len,
        Err(e) => {
            shell_error!(sh, "KV read failed: {}", e);
            return e.errno();
        }
    };
    let n = bin2hex(&value[..len], &mut hex);
    // Lower-case hexadecimal digits: ASCII.
    let text = core::str::from_utf8(&hex[..n]).unwrap_or("");
    shell_print!(sh, "{}", text);
    0
}

async fn cmd_delete(sh: &mut Sh, key: &[u8]) -> i32 {
    let ret = kv_store::lock().await.delete(key);
    match ret {
        Ok(()) => {
            shell_print!(sh, "Deleted");
            0
        }
        Err(e) => {
            shell_error!(sh, "KV delete failed: {}", e);
            e.errno()
        }
    }
}

async fn cmd_wipe(sh: &mut Sh, word: &[u8]) -> i32 {
    if cstr(word) != b"confirm" {
        shell_error!(
            sh,
            "Type \"kv wipe confirm\" to erase all keys and Wi-Fi credentials"
        );
        return Error::EINVAL.errno();
    }
    let ret = kv_store::lock().await.wipe().map_err(|e| e.errno());
    // The credentials' SSID cache too: on the erased store each delete
    // finds nothing to write and uncaches the entry.
    let ret = match ret {
        Ok(()) => wifi_cred::delete_all().await,
        Err(e) => e,
    };
    if ret != 0 {
        shell_error!(sh, "KV wipe failed: {}", ret);
        return ret;
    }
    shell_print!(sh, "Erased");
    0
}
