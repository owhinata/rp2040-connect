// SPDX-License-Identifier: Apache-2.0
//! "wifi" (common/shell/wifi/wifi_shell.c, the part of Zephyr's
//! subsys/net/l2/wifi/wifi_shell.c (Zephyr v4.5.0) that the NINA-W102
//! driver serves, and wifi_credentials_shell.c, the copy of Zephyr's
//! subsys/net/lib/wifi_credentials/wifi_credentials_shell.c for "wifi
//! cred"), translated with the same options, messages, return values and
//! event output:
//!
//! - "wifi connect" (-s/--ssid, -p/--passphrase, -k/--key-mgmt 0|1,
//!   -h/--help), "wifi disconnect", "wifi scan", "wifi status";
//! - "wifi cred add|delete|list|auto_connect" ("list" prints the stored
//!   passphrases, as the C does);
//! - the results of a connection, a disconnection and a scan, which
//!   arrive later as network events: printed on the session that ran a
//!   "wifi" command last ([`Session`]), from the network events' task
//!   (src/net/net_mgmt.rs), as the C prints them from the thread
//!   "net_mgmt"; nothing before a "wifi" command has run.
//!
//! The subcommands come from a dynamic set, sorted by name (Zephyr's
//! SHELL_SUBCMD_SET_CREATE(wifi_commands, (wifi))).

/*
 * Copyright (c) 2018 Intel Corporation
 * Copyright 2024 NXP
 * Copyright (c) 2023 Nordic Semiconductor ASA
 * Copyright (c) 2024 Nordic Semiconductor ASA
 */

use core::cell::Cell;

use ::nina::Errno;
use critical_section::Mutex;
use log_ram::log_err;
use shell::getopt::{GetoptState, HasArg, LongOption};
use shell::num::strtol;
use shell::{Entry, Help, Subcmds, shell_error, shell_fprintf, shell_print, shell_warn};
use wifi_credentials::wifi_credentials::*;
use wifi_credentials::wifi_mgmt::*;
use wifi_credentials::wifi_utils::{
    net_bytes_from_str, wifi_band_txt, wifi_security_txt, wifi_utils_validate_chan,
};

use super::line::Line;
use super::{Cmd, Sh};
use crate::console::{Session, session_print};
use crate::net::net_if::net_if_registered;
use crate::net::net_mgmt::{
    Callback, NetEvent, net_mgmt_add_event_callback, net_mgmt_del_event_callback,
};
use crate::net::wifi_mgmt::*;
use crate::wifi_cred;

log_ram::log_module!(net_wifi_shell);

#[derive(Clone, Copy)]
pub enum Id {
    Connect,
    Disconnect,
    Scan,
    Status,
    CredAdd,
    CredDelete,
    CredList,
    CredAutoConnect,
}

// enum wifi_conn_status, enum wifi_disconn_reason (<zephyr/net/wifi_mgmt.h>)
const WIFI_STATUS_CONN_TIMEOUT: i32 = 3;
const WIFI_REASON_DISCONN_SUCCESS: i32 = 0;
const WIFI_REASON_DISCONN_UNSPECIFIED: i32 = 1;
const WIFI_REASON_DISCONN_USER_REQUEST: i32 = 2;

// The commands ----------------------------------------------------------------

/// `SHELL_HELP(description, usage)`.
const fn help(description: &'static str, usage: Option<&'static str>) -> Help {
    Help::Structured {
        description: Some(description),
        usage,
    }
}

static CRED_SUBCMDS: [Entry<Cmd>; 4] = [
    Entry::cmd_arg(
        "add",
        Subcmds::None,
        "Add network to storage.\n\
         <-s --ssid \"<SSID>\">: SSID.\n\
         [-c --channel]: Channel that needs to be scanned for connection. 0:any channel.\n\
         [-b, --band] 0: any band (2:2.4GHz, 5:5GHz, 6:6GHz]\n\
         [-p, --passphrase]: Passphrase (valid only for secure SSIDs)\n\
         [-k, --key-mgmt]: Key Management type (valid only for secure SSIDs)\n\
         0:None, 1:WPA2-PSK, 2:WPA2-PSK-256, 3:SAE-HNP, 4:SAE-H2E, 5:SAE-AUTO, 6:WAPI, \
         7:EAP-TLS, 8:WEP, 9: WPA-PSK, 10: WPA-Auto-Personal, 11: DPP\n\
         12: EAP-PEAP-MSCHAPv2, 13: EAP-PEAP-GTC, 14: EAP-TTLS-MSCHAPv2,\n\
         15: EAP-PEAP-TLS, 20: SAE-EXT-KEY\n\
         [-w, --ieee-80211w]: MFP (optional: needs security type to be specified)\n\
         : 0:Disable, 1:Optional, 2:Required.\n\
         [-m, --bssid]: MAC address of the AP (BSSID).\n\
         [-t, --timeout]: Timeout for the connection attempt (in seconds).\n\
         [-a, --anon-id]: Anonymous identity for enterprise mode.\n\
         [-K, --key1-pwd for eap phase1 or --key2-pwd for eap phase2]:\n\
         Private key passwd for enterprise mode. Default no password for private key.\n\
         [-S, --wpa3-enterprise]: WPA3 enterprise mode:\n\
         Default 0: Not WPA3 enterprise mode.\n\
         1:Suite-b mode, 2:Suite-b-192-bit mode, 3:WPA3-enterprise-only mode.\n\
         [-T, --TLS-cipher]: 0:TLS-NONE, 1:TLS-ECC-P384, 2:TLS-RSA-3K.\n\
         [-V, --eap-version]: 0 or 1. Default 1: eap version 1.\n\
         [-I, --eap-id1]: Client Identity. Default no eap identity.\n\
         [-P, --eap-pwd1]: Client Password.\n\
         Default no password for eap user.\n\
         [-R, --ieee-80211r]: Use IEEE80211R fast BSS transition connect.\
         [-h, --help]: Print out the help for the add network command.\n",
        Some(Cmd::Wifi(Id::CredAdd)),
        2,
        12,
    ),
    Entry::cmd_arg(
        "delete",
        Subcmds::None,
        "Delete network from storage.\n",
        Some(Cmd::Wifi(Id::CredDelete)),
        0,
        0,
    ),
    Entry::cmd_arg(
        "list",
        Subcmds::None,
        "List stored networks.\n",
        Some(Cmd::Wifi(Id::CredList)),
        0,
        0,
    ),
    Entry::cmd_arg(
        "auto_connect",
        Subcmds::None,
        "Connect to any stored network.\n",
        Some(Cmd::Wifi(Id::CredAutoConnect)),
        0,
        0,
    ),
];

/// The subcommands, sorted by name.
static WIFI_SUBCMDS: [Entry<Cmd>; 5] = [
    Entry::cmd_arg(
        "connect",
        Subcmds::None,
        "",
        Some(Cmd::Wifi(Id::Connect)),
        2,
        5,
    )
    .with_help(help(
        "Connect to a Wi-Fi AP",
        Some(
            "<-s --ssid \"<SSID>\">: SSID to connect\n\
             [-p, --passphrase]: Passphrase (valid only for secure SSIDs)\n\
             [-k, --key-mgmt]: Key Management type (valid only for secure SSIDs)\n\
             0:None, 1:WPA2-PSK",
        ),
    )),
    Entry::cmd_arg(
        "cred",
        Subcmds::Static(&CRED_SUBCMDS),
        "Wifi credentials management.\n",
        None,
        0,
        0,
    ),
    Entry::cmd_arg(
        "disconnect",
        Subcmds::None,
        "",
        Some(Cmd::Wifi(Id::Disconnect)),
        1,
        0,
    )
    .with_help(help("Disconnect from the Wi-Fi AP", None)),
    Entry::cmd_arg("scan", Subcmds::None, "", Some(Cmd::Wifi(Id::Scan)), 1, 0)
        .with_help(help("Scan for Wi-Fi APs", None)),
    Entry::cmd_arg(
        "status",
        Subcmds::None,
        "",
        Some(Cmd::Wifi(Id::Status)),
        1,
        0,
    )
    .with_help(help("Status of the Wi-Fi interface", None)),
];

/// wifi_commands_get(): the dynamic set.
fn wifi_commands_get(idx: usize) -> Option<Entry<Cmd>> {
    WIFI_SUBCMDS.get(idx).copied()
}

pub const WIFI: Entry<Cmd> = Entry::cmd(
    "wifi",
    Subcmds::Dynamic(wifi_commands_get),
    "Wi-Fi commands",
    None,
);

pub async fn run(id: Id, sh: &mut Sh, argv: &[&[u8]]) -> i32 {
    match id {
        Id::Connect => cmd_wifi_connect(sh, argv).await,
        Id::Disconnect => cmd_wifi_disconnect(sh).await,
        Id::Scan => cmd_wifi_scan(sh).await,
        Id::Status => cmd_wifi_status(sh).await,
        Id::CredAdd => cmd_add_network(sh, argv).await,
        Id::CredDelete => cmd_delete_network(sh, argv).await,
        Id::CredList => cmd_list_networks(sh).await,
        Id::CredAutoConnect => cmd_auto_connect(sh).await,
    }
}

// The texts of subsys/net/l2/wifi/wifi_mgmt.c --------------------------------

fn wifi_mfp_txt(mfp: u8) -> &'static str {
    match mfp {
        WIFI_MFP_DISABLE => "Disable",
        WIFI_MFP_OPTIONAL => "Optional",
        WIFI_MFP_REQUIRED => "Required",
        _ => "UNKNOWN",
    }
}

fn wifi_state_txt(state: i32) -> &'static str {
    match state {
        0 => "DISCONNECTED",
        1 => "INTERFACE_DISABLED",
        2 => "INACTIVE",
        3 => "SCANNING",
        4 => "AUTHENTICATING",
        5 => "ASSOCIATING",
        6 => "ASSOCIATED",
        7 => "4WAY_HANDSHAKE",
        8 => "GROUP_HANDSHAKE",
        9 => "COMPLETED",
        _ => "UNKNOWN",
    }
}

fn wifi_mode_txt(mode: u8) -> &'static str {
    match mode {
        0 => "STATION",
        1 => "ADHOC",
        2 => "ACCESS POINT",
        3 => "P2P GROUP OWNER",
        4 => "P2P GROUP FORMATION",
        5 => "MESH",
        _ => "UNKNOWN",
    }
}

fn wifi_link_mode_txt(link_mode: u8) -> &'static str {
    match link_mode {
        0 => "WIFI 0 (802.11)",
        1 => "WIFI 1 (802.11b)",
        2 => "WIFI 2 (802.11a)",
        3 => "WIFI 3 (802.11g)",
        4 => "WIFI 4 (802.11n/HT)",
        5 => "WIFI 5 (802.11ac/VHT)",
        6 => "WIFI 6 (802.11ax/HE)",
        7 => "WIFI 6E (802.11ax 6GHz/HE)",
        8 => "WIFI 7 (802.11be/EHT)",
        _ => "UNKNOWN",
    }
}

fn wifi_conn_status_txt(status: i32) -> &'static str {
    match status {
        0 => "Connection successful",
        1 => "Connection failed",
        2 => "Wrong password",
        3 => "Connection timeout",
        4 => "AP not found",
        5 => "Authentication rejected",
        6 => "Association rejected",
        _ => "UNKNOWN",
    }
}

fn wifi_disconn_reason_txt(reason: i32) -> &'static str {
    match reason {
        0 => "Success",
        1 => "Unspecified",
        2 => "User request",
        3 => "AP leaving",
        4 => "Inactivity",
        _ => "UNKNOWN",
    }
}

/// net_sprint_ll_addr_buf() of a 6-byte address: upper-case hex with
/// colons.
fn ll_addr(mac: &[u8; 6]) -> Line<17> {
    let mut l = Line::new();
    for (i, b) in mac.iter().enumerate() {
        if i > 0 {
            l.bytes(b":");
        }
        l.fmt(format_args!("{:02X}", b));
    }
    l
}

// The context and the event output -------------------------------------------

/// The C's `context`: the session of the last command, the scan's count
/// and the requests in progress.
#[derive(Clone, Copy)]
struct Context {
    sh: Option<Session>,
    scan_result: u32,
    connecting: bool,
    disconnecting: bool,
}

static CONTEXT: Mutex<Cell<Context>> = Mutex::new(Cell::new(Context {
    sh: None,
    scan_result: 0,
    connecting: false,
    disconnecting: false,
}));

fn context() -> Context {
    critical_section::with(|cs| CONTEXT.borrow(cs).get())
}

fn context_set(f: impl FnOnce(&mut Context)) {
    critical_section::with(|cs| {
        let c = CONTEXT.borrow(cs);
        let mut v = c.get();
        f(&mut v);
        c.set(v);
    });
}

/// wifi_shell_init(): the context cleared and the connection and
/// disconnection results' callback registered (the scan's is registered
/// by each "wifi scan").
pub fn wifi_shell_init() {
    context_set(|c| {
        *c = Context {
            sh: None,
            scan_result: 0,
            connecting: false,
            disconnecting: false,
        }
    });
    net_mgmt_add_event_callback(Callback::ShellMgmt);
}

/// PR() on the session of the last command.
async fn pr(session: Session, args: core::fmt::Arguments<'_>) {
    let mut line = Line::<192>::new();
    line.fmt(args);
    session_print(session, line.as_bytes()).await;
}

/// The longest text of an SSID: [`WIFI_SSID_MAX_LEN`] bytes as `\xNN`.
const WIFI_SSID_TXT_MAX: usize = WIFI_SSID_MAX_LEN * 4;

/// wifi_ssid_txt(): an SSID as text, printable ASCII as it is, `\` and
/// every other byte as `\xNN`, so that the SSID of a network in range
/// cannot put control characters on the terminal. At most
/// [`WIFI_SSID_MAX_LEN`] bytes of `ssid`; returns the length of the text.
fn wifi_ssid_txt<const N: usize>(line: &mut Line<N>, ssid: &[u8]) -> usize {
    const HEX: &[u8; 16] = b"0123456789abcdef";
    let mut n = 0;
    for &c in &ssid[..ssid.len().min(WIFI_SSID_MAX_LEN)] {
        if (0x20..=0x7e).contains(&c) && c != b'\\' {
            line.bytes(&[c]);
            n += 1;
        } else {
            line.bytes(&[
                b'\\',
                b'x',
                HEX[usize::from(c >> 4)],
                HEX[usize::from(c & 0xf)],
            ]);
            n += 4;
        }
    }
    n
}

async fn handle_wifi_scan_result(sh: Session, entry: &WifiScanResult) {
    let mut n = 0;
    context_set(|c| {
        c.scan_result += 1;
        n = c.scan_result;
    });
    if n == 1 {
        pr(
            sh,
            format_args!(
                "\n{:<4} | {:<32} {:<5} | {:<13} | {:<4} | {:<20} | {:<17} | {:<8}\n",
                "Num", "SSID", "(len)", "Chan (Band)", "RSSI", "Security", "BSSID", "MFP"
            ),
        )
        .await;
    }
    let security = if entry.security == WIFI_SECURITY_TYPE_EAP {
        "WPA2 Enterprise"
    } else {
        wifi_security_txt(entry.security)
    };
    let mac = if entry.mac_length != 0 {
        ll_addr(&entry.mac)
    } else {
        Line::new()
    };
    let mut line = Line::<{ 192 + WIFI_SSID_TXT_MAX }>::new();
    line.fmt(format_args!("{:<4} | ", n));
    let len = usize::from(entry.ssid_length).min(WIFI_SSID_MAX_LEN);
    let width = wifi_ssid_txt(&mut line, &entry.ssid[..len]);
    for _ in width..32 {
        line.bytes(b" ");
    }
    line.fmt(format_args!(
        " {:<5} | {:<4} ({:<6}) | {:<4} | {:<20} | ",
        entry.ssid_length,
        entry.channel,
        wifi_band_txt(entry.band),
        entry.rssi,
        security
    ))
    .cstr_left(mac.as_bytes(), 17)
    .fmt(format_args!(" | {:<8}\n", wifi_mfp_txt(entry.mfp)));
    session_print(sh, line.as_bytes()).await;
}

async fn handle_wifi_scan_done(sh: Session, status: i32) {
    if status != 0 {
        pr(sh, format_args!("Scan request failed ({})\n", status)).await;
    } else {
        pr(sh, format_args!("Scan request done\n")).await;
    }
    net_mgmt_del_event_callback(Callback::ShellScan);
    context_set(|c| c.scan_result = 0);
}

async fn handle_wifi_connect_result(sh: Session, status: i32) {
    let mut st = status;
    if st != 0 {
        // Errno values are negative, try to map to wifi status values.
        if st == Errno::ETIMEDOUT.neg() {
            st = WIFI_STATUS_CONN_TIMEOUT;
        }
        pr(
            sh,
            format_args!(
                "Connection request failed ({}/{})\n",
                wifi_conn_status_txt(st),
                st
            ),
        )
        .await;
    } else {
        pr(sh, format_args!("Connected\n")).await;
    }
    context_set(|c| c.connecting = false);
}

async fn handle_wifi_disconnect_result(sh: Session, st: i32) {
    if context().disconnecting {
        if st == WIFI_REASON_DISCONN_SUCCESS || st == WIFI_REASON_DISCONN_USER_REQUEST {
            pr(sh, format_args!("Disconnection request done\n")).await;
        } else {
            pr(
                sh,
                format_args!(
                    "Disconnection request failed ({}/{})\n",
                    wifi_disconn_reason_txt(st),
                    st
                ),
            )
            .await;
        }
        context_set(|c| c.disconnecting = false);
    } else if st != 0 && st != WIFI_REASON_DISCONN_UNSPECIFIED {
        pr(
            sh,
            format_args!("Disconnected ({}/{})\n", wifi_disconn_reason_txt(st), st),
        )
        .await;
    } else {
        pr(sh, format_args!("Disconnected\n")).await;
    }
}

/// wifi_mgmt_event_handler(): the connection and disconnection results
/// (the IEEE 802.11 codes are 0 from this driver: not printed).
pub async fn wifi_mgmt_event_handler(ev: &NetEvent) {
    let Some(sh) = context().sh else {
        return;
    };
    match *ev {
        NetEvent::ConnectResult(st) => handle_wifi_connect_result(sh, st).await,
        NetEvent::DisconnectResult(st) => handle_wifi_disconnect_result(sh, st).await,
        _ => {}
    }
}

/// wifi_mgmt_scan_event_handler(): the scan's networks and its end.
pub async fn wifi_mgmt_scan_event_handler(ev: &NetEvent) {
    let Some(sh) = context().sh else {
        return;
    };
    match ev {
        NetEvent::ScanResult(entry) => handle_wifi_scan_result(sh, entry).await,
        NetEvent::ScanDone(status) => handle_wifi_scan_done(sh, *status).await,
        _ => {}
    }
}

// wifi connect, disconnect, scan, status --------------------------------------

/// get_iface(): the station, logged when there is none.
fn get_iface() -> bool {
    let ok = net_if_registered();
    if !ok {
        log_err!("No default interface found for type: {}", "STA");
    }
    ok
}

/// shell_strtol() in base 10: `None` for an error (ERANGE, no digits, or
/// more after them).
fn shell_strtol(s: &[u8]) -> Option<i32> {
    let r = strtol(s, 10);
    (!r.overflow && r.end != 0 && r.end == s.len()).then_some(r.value)
}

/// `%.*s` of a refused option's word with `strcspn(word, "=")`: its name
/// without a value after '='.
fn option_name(word: &[u8]) -> &[u8] {
    &word[..word.iter().position(|&c| c == b'=').unwrap_or(word.len())]
}

/// __wifi_args_to_params(): `Err(())` after the message (or for "-h"),
/// when the caller prints the help.
async fn wifi_args_to_params<'a>(
    sh: &mut Sh,
    argv: &mut [&'a [u8]],
    params: &mut WifiConnectReqParams<'a>,
) -> Result<(), ()> {
    static LONG_OPTIONS: [LongOption; 4] = [
        LongOption::new("ssid", HasArg::Required, b's' as i32),
        LongOption::new("passphrase", HasArg::Required, b'p' as i32),
        LongOption::new("key-mgmt", HasArg::Required, b'k' as i32),
        LongOption::new("help", HasArg::No, b'h' as i32),
    ];
    let mut secure_connection = false;
    let mut opt_index = 0;
    let mut state = GetoptState::new();

    // Defaults
    params.band = WIFI_FREQ_BAND_UNKNOWN;
    params.channel = WIFI_CHANNEL_ANY;
    params.security = WIFI_SECURITY_TYPE_NONE;
    params.mfp = WIFI_MFP_OPTIONAL;

    loop {
        let opt = state.getopt_long(argv, b"s:p:k:h", &LONG_OPTIONS, &mut opt_index);
        if opt == -1 {
            break;
        }
        let optarg = state.optarg.unwrap_or(&[]);
        match u8::try_from(opt).unwrap_or(0) {
            b's' => {
                // ssid_length is a uint8_t; a longer SSID is refused below.
                params.ssid = Some(optarg);
                if optarg.len() > WIFI_SSID_MAX_LEN {
                    shell_fprintf!(sh, "SSID too long (max {} characters)\n", WIFI_SSID_MAX_LEN);
                    return Err(());
                }
            }
            b'k' => {
                // The types the driver joins with: 0 and 1.
                match shell_strtol(optarg) {
                    Some(v)
                        if v == WIFI_SECURITY_TYPE_NONE as i32
                            || v == WIFI_SECURITY_TYPE_PSK as i32 =>
                    {
                        params.security = v as u8;
                        if params.security != 0 {
                            secure_connection = true;
                        }
                    }
                    _ => {
                        sh.write(b"Invalid key management type: ").await;
                        sh.write(optarg).await;
                        sh.write(b"\n").await;
                        sh.flush().await;
                        return Err(());
                    }
                }
            }
            b'p' => {
                // psk_length is a uint8_t.
                params.psk = Some(&optarg[..optarg.len() % 256]);
            }
            // The caller prints the help.
            b'h' => return Err(()),
            _ => {
                // optopt is 0 for an unknown long option.
                if state.optopt != 0 {
                    let c = [state.optopt as u8];
                    sh.write(b"Invalid option ").await;
                    sh.write(&c).await;
                } else {
                    // The name, not a value after '='.
                    sh.write(b"Invalid option ").await;
                    sh.write(option_name(argv[state.optind - 1])).await;
                }
                sh.write(b"\n").await;
                sh.flush().await;
                return Err(());
            }
        }
    }

    if params.psk.is_some() && !secure_connection {
        shell_fprintf!(sh, "Passphrase provided without security configuration\n");
    }
    if params.ssid.is_none() {
        shell_fprintf!(sh, "SSID not provided\n");
        return Err(());
    }
    Ok(())
}

async fn cmd_wifi_connect(sh: &mut Sh, argv: &[&[u8]]) -> i32 {
    let _ = get_iface();
    let mut buf: [&[u8]; shell::ARGC_MAX + 1] = [&[]; shell::ARGC_MAX + 1];
    let n = argv.len().min(buf.len());
    buf[..n].copy_from_slice(&argv[..n]);
    let argv = &mut buf[..n];
    let mut params = WifiConnectReqParams::default();

    context_set(|c| c.sh = Some(super::session(sh)));
    if wifi_args_to_params(sh, argv, &mut params).await.is_err() {
        sh.help().await;
        return Errno::ENOEXEC.neg();
    }

    context_set(|c| c.connecting = true);
    if let Err(e) = net_request_wifi_connect(&params).await {
        log_err!("Connection request failed with error: {}", e.neg());
        context_set(|c| c.connecting = false);
        return Errno::ENOEXEC.neg();
    }
    shell_fprintf!(sh, "Connection requested\n");
    0
}

async fn cmd_wifi_disconnect(sh: &mut Sh) -> i32 {
    let _ = get_iface();
    context_set(|c| {
        c.disconnecting = true;
        c.sh = Some(super::session(sh));
    });
    match net_request_wifi_disconnect().await {
        Ok(()) => shell_fprintf!(sh, "Disconnect requested\n"),
        Err(e) => {
            context_set(|c| c.disconnecting = false);
            if e == Errno::EALREADY {
                shell_fprintf!(sh, "Already disconnected\n");
            } else {
                shell_fprintf!(sh, "Disconnect request failed: {}\n", e.neg());
                return Errno::ENOEXEC.neg();
            }
        }
    }
    0
}

async fn cmd_wifi_scan(sh: &mut Sh) -> i32 {
    let _ = get_iface();
    context_set(|c| c.sh = Some(super::session(sh)));
    net_mgmt_add_event_callback(Callback::ShellScan);
    if net_request_wifi_scan().await.is_err() {
        shell_fprintf!(sh, "Scan request failed\n");
        return Errno::ENOEXEC.neg();
    }
    shell_fprintf!(sh, "Scan requested\n");
    0
}

async fn cmd_wifi_status(sh: &mut Sh) -> i32 {
    let _ = get_iface();
    let mut status = WifiIfaceStatus::default();
    context_set(|c| c.sh = Some(super::session(sh)));
    if net_request_wifi_iface_status(&mut status).await.is_err() {
        shell_fprintf!(sh, "Status request failed\n");
        return Errno::ENOEXEC.neg();
    }

    shell_fprintf!(sh, "Status: successful\n");
    shell_fprintf!(sh, "==================\n");
    shell_fprintf!(sh, "State: {}\n", wifi_state_txt(status.state));

    if status.state >= WIFI_STATE_ASSOCIATED {
        shell_fprintf!(sh, "Interface Mode: {}\n", wifi_mode_txt(status.iface_mode));
        shell_fprintf!(sh, "Link Mode: {}\n", wifi_link_mode_txt(status.link_mode));
        let mut line = Line::<{ 48 + WIFI_SSID_TXT_MAX }>::new();
        line.bytes(b"SSID: ");
        let len = (status.ssid_len as usize).min(WIFI_SSID_MAX_LEN);
        wifi_ssid_txt(&mut line, &status.ssid[..len]);
        line.bytes(b"\n");
        sh.write(line.as_bytes()).await;
        sh.flush().await;
        let bssid = ll_addr(&status.bssid);
        line = Line::new();
        line.bytes(b"BSSID: ").bytes(bssid.as_bytes()).bytes(b"\n");
        sh.write(line.as_bytes()).await;
        sh.flush().await;
        shell_fprintf!(sh, "Band: {}\n", wifi_band_txt(status.band));
        shell_fprintf!(sh, "Channel: {}\n", status.channel as i32);
        // Zephyr's "%s %s%s" with the WPA3 enterprise and WEP key types,
        // both "none" here: empty strings.
        shell_fprintf!(
            sh,
            "Security: {} {}{}\n",
            "",
            wifi_security_txt(status.security),
            ""
        );
        shell_fprintf!(sh, "MFP: {}\n", wifi_mfp_txt(status.mfp));
        if status.iface_mode == WIFI_MODE_INFRA {
            shell_fprintf!(sh, "RSSI: {}\n", status.rssi);
        }
        shell_fprintf!(sh, "Beacon Interval: {}\n", status.beacon_interval);
        shell_fprintf!(sh, "DTIM: {}\n", status.dtim_period);
        shell_fprintf!(
            sh,
            "TWT: {}\n",
            if status.twt_capable {
                "Supported"
            } else {
                "Not supported"
            }
        );
        shell_fprintf!(
            sh,
            "Current PHY TX rate (Mbps) : {}.{}\n",
            status.current_phy_tx_rate_x10 / 10,
            status.current_phy_tx_rate_x10 % 10
        );
    }
    0
}

// wifi cred ------------------------------------------------------------------

/// The entry's bytes as the C's `struct wifi_credentials_personal creds`
/// in memory (the offsets of wifi_credentials.h), on which "wifi cred add"
/// writes as the C does, its copies of optarg included.
mod off {
    pub const TYPE: usize = 0;
    pub const SSID: usize = 1;
    pub const SSID_LEN: usize = 36;
    pub const FLAGS: usize = 40;
    pub const TIMEOUT: usize = 44;
    pub const BSSID: usize = 48;
    pub const CHANNEL: usize = 54;
    pub const ANON_ID: usize = 55;
    pub const ANON_ID_SIZE: usize = 16;
    pub const AID_LENGTH: usize = 71;
    pub const KEY_PASSWD: usize = 72;
    pub const KEY_PASSWD_SIZE: usize = 16;
    pub const KEY_PASSWD_LENGTH: usize = 88;
    pub const PASSWORD: usize = 92;
    pub const PASSWORD_LEN: usize = 220;
    pub const SIZE: usize = 224;
}

fn get32(e: &[u8; off::SIZE], at: usize) -> u32 {
    u32::from_le_bytes([e[at], e[at + 1], e[at + 2], e[at + 3]])
}

fn put32(e: &mut [u8; off::SIZE], at: usize, v: u32) {
    e[at..at + 4].copy_from_slice(&v.to_le_bytes());
}

/// atoi() (newlib: strtol() in base 10, the value as an int).
fn atoi(s: &[u8]) -> i32 {
    strtol(s, 10).value
}

/// print_network_info(): one stored network (its passphrase included).
async fn print_network_info(sh: &mut Sh, ssid: &[u8]) {
    let creds = match wifi_cred::get_by_ssid_personal_struct(ssid).await {
        Ok(c) => c,
        Err(e) => {
            let mut line = Line::<{ 128 + WIFI_SSID_TXT_MAX }>::new();
            line.bytes(b"An error occurred when trying to load credentials for network \"");
            wifi_ssid_txt(&mut line, ssid);
            line.fmt(format_args!("\". err: {}\n", e));
            sh.write(line.as_bytes()).await;
            sh.flush().await;
            return;
        }
    };
    let h = &creds.header;
    let mut line = Line::<{ 320 + WIFI_SSID_TXT_MAX }>::new();
    line.bytes(b"  network ssid: \"");
    wifi_ssid_txt(&mut line, ssid);
    line.fmt(format_args!(
        "\", ssid_len: {}, type: {}",
        ssid.len(),
        wifi_security_txt(h.r#type)
    ));
    if matches!(
        h.r#type,
        WIFI_SECURITY_TYPE_PSK
            | WIFI_SECURITY_TYPE_PSK_SHA256
            | WIFI_SECURITY_TYPE_SAE
            | WIFI_SECURITY_TYPE_WPA_PSK
    ) {
        let len = creds.password_len as usize;
        line.bytes(b", password: \"")
            .cstr(&creds.password[..len.min(creds.password.len())])
            .fmt(format_args!("\", password_len: {}", len));
    }
    if h.flags & WIFI_CREDENTIALS_FLAG_BSSID != 0 {
        let b = h.bssid;
        line.fmt(format_args!(
            ", bssid: {:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}",
            b[0], b[1], b[2], b[3], b[4], b[5]
        ));
    }
    if h.flags & WIFI_CREDENTIALS_FLAG_2_4GHZ != 0 {
        line.bytes(b", band: 2.4GHz");
    }
    if h.flags & WIFI_CREDENTIALS_FLAG_5GHZ != 0 {
        line.bytes(b", band: 5GHz");
    }
    if h.channel != 0 {
        line.fmt(format_args!(", channel: {}", h.channel));
    }
    if h.flags & WIFI_CREDENTIALS_FLAG_FAVORITE != 0 {
        line.bytes(b", favorite");
    }
    if h.flags & WIFI_CREDENTIALS_FLAG_MFP_REQUIRED != 0 {
        line.bytes(b", MFP_REQUIRED");
    } else if h.flags & WIFI_CREDENTIALS_FLAG_MFP_DISABLED != 0 {
        line.bytes(b", MFP_DISABLED");
    } else {
        line.bytes(b", MFP_OPTIONAL");
    }
    if h.timeout != 0 {
        line.fmt(format_args!(", timeout: {}", h.timeout as i32));
    }
    line.bytes(b"\n");
    sh.write(line.as_bytes()).await;
    sh.flush().await;
}

/// shell_error() of a text and a word's bytes.
async fn error_word(sh: &mut Sh, before: &[u8], word: &[u8], after: &[u8]) {
    sh.write(before).await;
    sh.write(word).await;
    sh.write(after).await;
    sh.flush().await;
}

async fn cmd_add_network(sh: &mut Sh, argv: &[&[u8]]) -> i32 {
    static LONG_OPTIONS: [LongOption; 11] = [
        LongOption::new("ssid", HasArg::Required, b's' as i32),
        LongOption::new("passphrase", HasArg::Required, b'p' as i32),
        LongOption::new("key-mgmt", HasArg::Required, b'k' as i32),
        LongOption::new("ieee-80211w", HasArg::Required, b'w' as i32),
        LongOption::new("bssid", HasArg::Required, b'm' as i32),
        LongOption::new("band", HasArg::Required, b'b' as i32),
        LongOption::new("channel", HasArg::Required, b'c' as i32),
        LongOption::new("timeout", HasArg::Required, b't' as i32),
        LongOption::new("identity", HasArg::Required, b'a' as i32),
        LongOption::new("key-passwd", HasArg::Required, b'K' as i32),
        LongOption::new("help", HasArg::No, b'h' as i32),
    ];
    const ALL_BANDS: [u8; 3] = [
        WIFI_FREQ_BAND_2_4_GHZ,
        WIFI_FREQ_BAND_5_GHZ,
        WIFI_FREQ_BAND_6_GHZ,
    ];
    let mut buf: [&[u8]; shell::ARGC_MAX + 1] = [&[]; shell::ARGC_MAX + 1];
    let n = argv.len().min(buf.len());
    buf[..n].copy_from_slice(&argv[..n]);
    let argv = &mut buf[..n];
    let mut state = GetoptState::new();
    let mut opt_index = 0;
    let mut secure_connection = false;
    let mut creds = [0u8; off::SIZE];

    loop {
        let opt = state.getopt_long(
            argv,
            b"s:p:k:w:b:c:m:t:a:K:h",
            &LONG_OPTIONS,
            &mut opt_index,
        );
        if opt == -1 {
            break;
        }
        let optarg = state.optarg.unwrap_or(&[]);
        match u8::try_from(opt).unwrap_or(0) {
            b's' => {
                put32(&mut creds, off::SSID_LEN, optarg.len() as u32);
                if optarg.len() > WIFI_SSID_MAX_LEN {
                    shell_warn!(sh, "SSID too long (max {} characters)\n", WIFI_SSID_MAX_LEN);
                    return Errno::EINVAL.neg();
                }
                creds[off::SSID..off::SSID + optarg.len()].copy_from_slice(optarg);
            }
            b'k' => {
                creds[off::TYPE] = atoi(optarg) as u8;
                if creds[off::TYPE] != 0 {
                    secure_connection = true;
                }
            }
            b'p' => {
                put32(&mut creds, off::PASSWORD_LEN, optarg.len() as u32);
                if optarg.len() < WIFI_PSK_MIN_LEN {
                    shell_warn!(
                        sh,
                        "Passphrase should be minimum {} characters\n",
                        WIFI_PSK_MIN_LEN
                    );
                    return Errno::EINVAL.neg();
                }
                if optarg.len() > WIFI_PSK_MAX_LEN {
                    shell_warn!(
                        sh,
                        "Passphrase too long (max {} characters)\n",
                        WIFI_PSK_MAX_LEN
                    );
                    return Errno::EINVAL.neg();
                }
                creds[off::PASSWORD..off::PASSWORD + optarg.len()].copy_from_slice(optarg);
            }
            b'c' => {
                let r = strtol(optarg, 10);
                if r.end < optarg.len() {
                    error_word(sh, b"Invalid channel: ", optarg, b"\n\n").await;
                    return Errno::EINVAL.neg();
                }
                let channel = r.value;
                let mut bands = Line::<64>::new();
                let mut found = false;
                for (i, &band) in ALL_BANDS.iter().enumerate() {
                    if i > 0 {
                        bands.bytes(b",");
                    }
                    bands.bytes(wifi_band_txt(band).as_bytes());
                    if wifi_utils_validate_chan(band, channel as u16) {
                        found = true;
                        break;
                    }
                }
                if !found {
                    let mut line = Line::<128>::new();
                    line.fmt(format_args!(
                        "Invalid channel: {}, checked bands: ",
                        channel
                    ))
                    .bytes(bands.as_bytes())
                    .bytes(b"\n\n");
                    sh.write(line.as_bytes()).await;
                    sh.flush().await;
                    return Errno::EINVAL.neg();
                }
                creds[off::CHANNEL] = channel as u8;
            }
            b'b' => {
                let flag = match atoi(optarg) {
                    2 => WIFI_CREDENTIALS_FLAG_2_4GHZ,
                    5 => WIFI_CREDENTIALS_FLAG_5GHZ,
                    6 => WIFI_CREDENTIALS_FLAG_6GHZ,
                    v => {
                        shell_error!(sh, "Invalid band: {}\n", v);
                        return Errno::EINVAL.neg();
                    }
                };
                let flags = get32(&creds, off::FLAGS) | flag;
                put32(&mut creds, off::FLAGS, flags);
            }
            b'w' => {
                let type_ = creds[off::TYPE];
                if type_ == WIFI_SECURITY_TYPE_NONE || type_ == WIFI_SECURITY_TYPE_WPA_PSK {
                    shell_error!(
                        sh,
                        "MFP not supported for security type {}",
                        wifi_security_txt(type_)
                    );
                    return Errno::ENOTSUP.neg();
                }
                let r = strtol(optarg, 10);
                if r.end < optarg.len() {
                    error_word(sh, b"Invalid IEEE 802.11w value: ", optarg, b"\n").await;
                    return Errno::EINVAL.neg();
                }
                let mfp = r.value;
                let mut flags = get32(&creds, off::FLAGS);
                if mfp == WIFI_MFP_DISABLE as i32 {
                    flags |= WIFI_CREDENTIALS_FLAG_MFP_DISABLED;
                } else if mfp == WIFI_MFP_REQUIRED as i32 {
                    flags |= WIFI_CREDENTIALS_FLAG_MFP_REQUIRED;
                } else if mfp > 2 {
                    error_word(sh, b"Invalid IEEE 802.11w value: ", optarg, b"\n").await;
                    return Errno::EINVAL.neg();
                }
                put32(&mut creds, off::FLAGS, flags);
            }
            b'm' => {
                let mut bssid = [0u8; WIFI_MAC_ADDR_LEN];
                if net_bytes_from_str(&mut bssid, optarg).is_err() {
                    shell_warn!(sh, "Invalid MAC address\n");
                    return Errno::EINVAL.neg();
                }
                creds[off::BSSID..off::BSSID + WIFI_MAC_ADDR_LEN].copy_from_slice(&bssid);
                let flags = get32(&creds, off::FLAGS) | WIFI_CREDENTIALS_FLAG_BSSID;
                put32(&mut creds, off::FLAGS, flags);
            }
            b't' => {
                let r = strtol(optarg, 10);
                if r.end == 0 || r.end < optarg.len() || r.overflow || r.value < 0 {
                    error_word(sh, b"Invalid timeout: ", optarg, b"\n\n").await;
                    return Errno::EINVAL.neg();
                }
                put32(&mut creds, off::TIMEOUT, r.value as u32);
            }
            b'a' => {
                // The stored entry's array, not the Wi-Fi management API's
                // limit (WIFI_ENT_IDENTITY_MAX_LEN).
                if optarg.len() > off::ANON_ID_SIZE {
                    shell_warn!(
                        sh,
                        "anon_id too long (max {} characters)\n",
                        off::ANON_ID_SIZE
                    );
                    return Errno::EINVAL.neg();
                }
                let len = optarg.len();
                creds[off::AID_LENGTH] = len as u8;
                creds[off::ANON_ID..off::ANON_ID + len].copy_from_slice(optarg);
                let flags = get32(&creds, off::FLAGS) | WIFI_CREDENTIALS_FLAG_ANONYMOUS_IDENTITY;
                put32(&mut creds, off::FLAGS, flags);
            }
            b'K' => {
                // The stored entry's array, not the Wi-Fi management API's
                // limit (WIFI_ENT_PSWD_MAX_LEN).
                if optarg.len() > off::KEY_PASSWD_SIZE {
                    shell_warn!(
                        sh,
                        "key_passwd too long (max {} characters)\n",
                        off::KEY_PASSWD_SIZE
                    );
                    return Errno::EINVAL.neg();
                }
                let len = optarg.len();
                creds[off::KEY_PASSWD_LENGTH] = len as u8;
                creds[off::KEY_PASSWD..off::KEY_PASSWD + len].copy_from_slice(optarg);
                let flags = get32(&creds, off::FLAGS) | WIFI_CREDENTIALS_FLAG_KEY_PASSWORD;
                put32(&mut creds, off::FLAGS, flags);
            }
            b'h' => {
                sh.help().await;
                return Errno::ENOEXEC.neg();
            }
            _ => {
                // optopt is 0 for an unknown long option: its name, not a
                // value after '='.
                if state.optopt != 0 {
                    let c = [state.optopt as u8];
                    error_word(sh, b"Invalid option ", &c, b"\n\n").await;
                } else {
                    let name = option_name(argv[state.optind - 1]);
                    error_word(sh, b"Invalid option ", name, b"\n\n").await;
                }
                return Errno::EINVAL.neg();
            }
        }
    }
    if get32(&creds, off::PASSWORD_LEN) > 0 && !secure_connection {
        shell_warn!(sh, "Passphrase provided without security configuration\n");
    }
    if get32(&creds, off::PASSWORD_LEN) > 0 && creds[off::TYPE] == WIFI_SECURITY_TYPE_OWE {
        shell_warn!(sh, "Passphrase is not required for OWE connection\n");
        creds[off::PASSWORD..off::PASSWORD_LEN].fill(0);
        put32(&mut creds, off::PASSWORD_LEN, 0);
    }
    if get32(&creds, off::SSID_LEN) == 0 {
        shell_error!(sh, "SSID not provided\n");
        sh.help().await;
        return Errno::EINVAL.neg();
    }

    let ret = wifi_cred::set_personal_struct_bytes(&creds).await;
    creds.fill(0);
    if ret != 0 {
        shell_error!(sh, "Failed to add network credentials, err: {}", ret);
    }
    ret
}

async fn cmd_delete_network(sh: &mut Sh, argv: &[&[u8]]) -> i32 {
    if argv.len() != 2 {
        shell_print!(sh, "Usage: wifi cred delete \"network name\"");
        return Errno::EINVAL.neg();
    }
    let ssid = argv[1];
    if ssid.len() > WIFI_SSID_MAX_LEN {
        shell_error!(sh, "SSID too long");
        return Errno::EINVAL.neg();
    }
    let mut ssid_print = Line::<WIFI_SSID_TXT_MAX>::new();
    wifi_ssid_txt(&mut ssid_print, ssid);
    let mut line = Line::<{ 64 + WIFI_SSID_TXT_MAX }>::new();
    line.bytes(b"\tDeleting network ssid: \"")
        .bytes(ssid_print.as_bytes())
        .fmt(format_args!("\", ssid_len: {}\n", ssid.len()));
    sh.write(line.as_bytes()).await;
    sh.flush().await;

    let ret = wifi_cred::delete_by_ssid(ssid).await;
    if ret == Errno::ENOENT.neg() {
        error_word(
            sh,
            b"No matching network with SSID: \"",
            ssid_print.as_bytes(),
            b"\" found\n",
        )
        .await;
    } else if ret != 0 {
        shell_error!(sh, "Failed to delete network credentials, err: {}", ret);
    }
    ret
}

async fn cmd_list_networks(sh: &mut Sh) -> i32 {
    for (ssid, len) in wifi_cred::ssids().await.iter().flatten() {
        print_network_info(sh, &ssid[..*len]).await;
    }
    0
}

async fn cmd_auto_connect(sh: &mut Sh) -> i32 {
    if let Err(e) = net_request_wifi_connect_stored(false).await {
        shell_error!(
            sh,
            "An error occurred when trying to auto-connect to a network. err: {}",
            e.neg()
        );
    }
    0
}
