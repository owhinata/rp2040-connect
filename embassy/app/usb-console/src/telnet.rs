// SPDX-License-Identifier: MIT
//! The Telnet shell (common/compat/shell_engine/shell_telnet.c of the RTOS
//! builds, the behaviour of the Zephyr build's Telnet shell backend): the
//! shell of the USB session on TCP port 23 for one client at a time, on
//! the NINA's sockets. The byte handling (the Telnet commands taken out,
//! the line collection with echo off, the output line buffer and its
//! sends) is crates/shell's `telnet`; this is the sockets, the locks and
//! the two tasks.
//!
//! Two tasks, as the C's two threads:
//! - "telnet_service" (the middle executor, with the network's tasks: the
//!   C thread is Zephyr's socket service): polls the listening socket and
//!   the client ([`NINA_SOCKETS`]' poll, which asks the NINA every 20 ms),
//!   accepts and refuses clients, reads the client, ends the connection,
//!   and sends the output that has waited 100 ms;
//! - "shell_telnet" (the ordinary executor, with the USB session: the C
//!   thread is the shell's) is the session: it runs the commands of the
//!   lines it is given; its commands' output is its own ([`Session::Telnet`]
//!   through [`crate::console::SessionTerm`]).
//!
//! As the C:
//! - the listening socket is opened once at the start (any address,
//!   backlog 1) and stays open across Wi-Fi disconnections (the NINA keeps
//!   it); a failure is logged with Zephyr's messages and leaves no Telnet;
//! - a second client is accepted and closed at once without a word, with
//!   "Telnet client already connected." in the log; the first one goes on
//!   (before refusing, the service looks once more whether the connected
//!   one has closed);
//! - nothing is sent when a client connects (the prompt comes after the
//!   first line); output while no client is connected is dropped;
//! - the connection ends when the client closes it, when a read fails,
//!   when poll reports an error on it ("Telnet socket <n> error (0)": the
//!   NINA's sockets have no SO_ERROR), and when a send fails ("Failed to
//!   send <errno>, shutting down", then "Error <-errno>, shutting down" or
//!   "Network disconnected, shutting down"); then the next client is
//!   accepted. An error on the listening socket restarts the server
//!   (closes both, sets it up again; "Telnet fatal error, failed to
//!   restart server" if that fails, then a quiet retry every second);
//! - another task's output to the session (the "wifi" events of a command
//!   run here, the "zperf tcp download" reports: [`telnet_print`]) goes to
//!   the client: tried once, dropped when the client does not take it,
//!   and that task waits at most 100 ms for the console; the session's own
//!   output waits up to 10 s per line for room;
//! - a command that still runs when its client goes keeps running, and
//!   its output goes to the next client, if one connects meanwhile; what
//!   the previous client sent after it is not run once the next client has
//!   come; a new client starts with an empty line;
//! - the clients that come and go are counted ([`telnet_terminal`]), so
//!   that a sensor stream started from the session stops when its client
//!   goes (src/lsm6dso_sensor/rtio_stream.rs);
//! - only the service closes the client (a failed send marks it).
//!
//! The console's lock (the line buffer, [`OUT`]) is taken once for each
//! print of a command, as the C takes it once per printf, and once for
//! each other write of the session; tasks of all three executors wait for
//! it, in order.
//!
//! Different from the C: the descriptors in the log lines are the NINA
//! socket's index (0..9), not a file descriptor.

use core::cell::RefCell;
use core::sync::atomic::{AtomicU32, Ordering};

use embassy_executor::{SendSpawner, Spawner};
use embassy_sync::blocking_mutex::Mutex as BlockingMutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Timer, with_timeout};
use fair_mutex::{FairMutex, FairMutexGuard};
use log_ram::{log_err, log_inf};
use nina::Errno;
use nina::nina_sock::{
    AF_INET, IPPROTO_TCP, MSG_DONTWAIT, POLLERR, POLLIN, POLLNVAL, PollFd, SOCK_STREAM, SockAddrIn,
    Socket,
};
use shell::Console;
use shell::Terminal;
use shell::telnet::{
    RX_BUF_SIZE, SendTry, TELNET_TIMEOUT_MS, TelnetFilter, TelnetInput, TelnetLink, TelnetOut,
    TelnetSession,
};

use crate::console::{PROMPT, Session, SessionTerm};
use crate::net::nina_net::NINA_SOCKETS;
use crate::ps_trace;
use crate::shell::{ROOT, Sh};

log_ram::log_module!(shell_telnet);

/// CONFIG_SHELL_TELNET_PORT
const TELNET_PORT: u16 = 23;
/// How often the service tries to set the server up again after a failed
/// restart.
const RESTART_RETRY_MS: u64 = 1000;
/// How long the session waits for the console (the shell console's lock
/// timeout), and another task (TELNET_TIMEOUT).
const OWN_LOCK_TIMEOUT: Duration = Duration::from_millis(1000);
const OTHER_LOCK_TIMEOUT: Duration = Duration::from_millis(TELNET_TIMEOUT_MS as u64);
/// Bytes read from the socket, and taken by the session, at a time.
const READ_CHUNK: usize = 128;
const SESSION_CHUNK: usize = 64;

/// The client, whether a send of the session failed on it, and the
/// generation (one more for each client): changed under this lock, the
/// socket by the service only; a send holds it for one try. Two tasks
/// take it, the service and the holder of [`OUT`] (whose sends use it):
/// at most one waits.
struct Conn {
    client: Option<Socket>,
    broken: bool,
    generation: u32,
}

static CONN: Mutex<CriticalSectionRawMutex, Conn> = Mutex::new(Conn {
    client: None,
    broken: false,
    generation: 0,
});

/// What the client sent, without the Telnet commands, until the session
/// takes it, and the client it came from.
struct Rx {
    buf: [u8; RX_BUF_SIZE],
    len: usize,
    generation: u32,
}

static RX: BlockingMutex<CriticalSectionRawMutex, RefCell<Rx>> =
    BlockingMutex::new(RefCell::new(Rx {
        buf: [0; RX_BUF_SIZE],
        len: 0,
        generation: 0,
    }));

/// Given by the service when it has added to RX.
static RX_SIGNAL: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// The number of the session's terminal (the C's console's, shell_console_
/// terminal()): one more each time a client comes or its connection ends;
/// the service alone changes it.
static TERMINAL: AtomicU32 = AtomicU32::new(0);

/// A client came or went.
fn terminal_changed() {
    TERMINAL.store(
        TERMINAL.load(Ordering::Relaxed).wrapping_add(1),
        Ordering::Relaxed,
    );
}

/// The number of the Telnet session's terminal, for what a command left
/// running on the session (the sensor stream) to stop when the client it
/// was started from is gone. From any task.
pub fn telnet_terminal() -> u32 {
    TERMINAL.load(Ordering::Relaxed)
}

/// The output line buffer: the console's lock. The session's task, "zperf
/// tcp download"'s server, the network events' ("wifi") and the sensor
/// stream's wait for it; the service only tries it.
static OUT: FairMutex<TelnetOut> = FairMutex::new(TelnetOut::new());

/// The line buffer held for one print of the session's command
/// ([`crate::console::SessionTerm`]).
pub type TelnetOutGuard = FairMutexGuard<'static, TelnetOut>;

/// The connection as the line buffer's sends need it.
struct NinaLink;

impl TelnetLink for NinaLink {
    async fn connected(&mut self) -> (bool, u32) {
        let c = CONN.lock().await;
        (c.client.is_some() && !c.broken, c.generation)
    }

    async fn send_try(
        &mut self,
        generation: u32,
        bytes: &[u8],
        give_up: impl Fn(i64) -> bool,
    ) -> SendTry {
        let mut c = CONN.lock().await;
        let Some(client) = c.client.filter(|_| !c.broken && c.generation == generation) else {
            return SendTry::NotConnected;
        };
        let ret = NINA_SOCKETS.send(client, bytes, MSG_DONTWAIT).await;
        // Nothing taken is no room, as EAGAIN.
        let err = match ret {
            Ok(n) if n > 0 => return SendTry::Sent(n),
            Ok(_) => Errno::EAGAIN,
            Err(e) => e,
        };
        if err == Errno::EAGAIN && !give_up(self.now_ms()) {
            return SendTry::Again;
        }
        c.broken = true;
        SendTry::Failed(err.neg())
    }

    fn now_ms(&self) -> i64 {
        Instant::now().as_millis() as i64
    }

    async fn sleep_ms(&mut self, ms: u64) {
        Timer::after_millis(ms).await;
    }
}

/// The session's own output (`own`, through its [`SessionTerm`]): into the
/// line buffer, waiting for room; dropped when the console cannot be had
/// within its lock's timeout.
pub async fn telnet_write(bytes: &[u8], own: bool) {
    let timeout = if own {
        OWN_LOCK_TIMEOUT
    } else {
        OTHER_LOCK_TIMEOUT
    };
    if let Ok(mut out) = with_timeout(timeout, OUT.lock()).await {
        out.write(&mut NinaLink, bytes, own).await;
    }
}

/// The line buffer for one print of the session's command: `None` after
/// the session's lock timeout (the print is dropped).
pub async fn telnet_own_lock() -> Option<TelnetOutGuard> {
    with_timeout(OWN_LOCK_TIMEOUT, OUT.lock()).await.ok()
}

/// The session's own output into the line buffer it holds
/// ([`telnet_own_lock`]), waiting for room.
pub async fn telnet_write_held(out: &mut TelnetOut, bytes: &[u8]) {
    out.write(&mut NinaLink, bytes, true).await;
}

/// The session's own flush: nothing (the C's Telnet console has no flush:
/// a line goes out at its end, the rest after 100 ms or when the session
/// has handled what the client sent, [`line_flush`]).
pub async fn telnet_flush(_own: bool) {}

/// line_flush(): sends what the line buffer holds; `block` (the session):
/// waits up to 1 s for the console and for room; otherwise (the service)
/// only text that has waited 100 ms, and without waiting for the console.
async fn line_flush(block: bool) {
    let out = if block {
        with_timeout(OWN_LOCK_TIMEOUT, OUT.lock()).await.ok()
    } else {
        OUT.try_lock()
    };
    if let Some(mut out) = out {
        out.flush(&mut NinaLink, block).await;
    }
}

/// The line buffer held for the whole of one print of another task.
struct Held<'a>(&'a mut TelnetOut);

impl Terminal for Held<'_> {
    async fn write(&mut self, bytes: &[u8]) {
        self.0.write(&mut NinaLink, bytes, false).await;
    }

    async fn flush(&mut self) {}
}

/// Another task's print on the Telnet session (shell_fprintf() on the
/// session's `sh` kept by a command): with "\n" as "\r\n", tried once;
/// dropped when the console cannot be had within 100 ms or the client does
/// not take it.
pub async fn telnet_print(bytes: &[u8]) {
    if let Ok(mut out) = with_timeout(OTHER_LOCK_TIMEOUT, OUT.lock()).await {
        Console::new(Held(&mut out)).write(bytes).await;
    }
}

// The service ------------------------------------------------------------------

/// telnet_setup_server(): `quiet` without the error messages (the retries
/// after a failed restart).
async fn telnet_setup_server(quiet: bool) -> Result<Socket, Errno> {
    let addr = SockAddrIn {
        addr: [0; 4],
        port: TELNET_PORT,
    };
    let fd = match NINA_SOCKETS.socket(AF_INET, SOCK_STREAM, IPPROTO_TCP).await {
        Ok(fd) => fd,
        Err(e) => {
            if !quiet {
                log_err!("Failed to create telnet NET_AF_INET socket");
                log_err!("Unable to start telnet on NET_AF_INET ({})", e.neg());
            }
            return Err(e);
        }
    };
    let ret = match NINA_SOCKETS.bind(fd, &addr).await {
        Err(e) => {
            if !quiet {
                log_err!("Cannot bind on family NET_AF_INET ({})", e.neg());
            }
            Err(e)
        }
        Ok(()) => match NINA_SOCKETS.listen(fd, 1).await {
            Err(e) => {
                if !quiet {
                    log_err!("Cannot listen on family NET_AF_INET ({})", e.neg());
                }
                Err(e)
            }
            Ok(()) => return Ok(fd),
        },
    };
    if let Err(e) = ret
        && !quiet
    {
        log_err!("Unable to start telnet on NET_AF_INET ({})", e.neg());
    }
    let _ = NINA_SOCKETS.close(fd).await;
    ret.map(|()| fd)
}

async fn telnet_end_client_connection() {
    let mut c = CONN.lock().await;
    if let Some(client) = c.client.take() {
        let _ = NINA_SOCKETS.close(client).await;
        terminal_changed();
    }
    c.broken = false;
}

/// The service's state (the C's listen_fd and the Telnet commands'
/// place).
struct Service {
    listen: Option<Socket>,
    filter: TelnetFilter,
}

impl Service {
    /// The client, as the service sees it (it alone changes it).
    async fn client(&self) -> Option<Socket> {
        CONN.lock().await.client
    }

    /// An error on the listening socket: close everything and start again.
    /// When that fails, there is no listening socket and the service tries
    /// again.
    async fn telnet_restart_server(&mut self) {
        if let Some(fd) = self.listen.take() {
            let _ = NINA_SOCKETS.close(fd).await;
        }
        telnet_end_client_connection().await;
        match telnet_setup_server(false).await {
            Ok(fd) => {
                self.listen = Some(fd);
                log_inf!("Telnet shell backend initialized");
            }
            Err(e) => log_err!("Telnet fatal error, failed to restart server ({})", e.neg()),
        }
    }

    async fn telnet_accept(&mut self, listen: Socket) {
        let sock = match NINA_SOCKETS.accept(listen).await {
            Ok((sock, _peer)) => sock,
            Err(e) => {
                log_err!("Telnet accept error ({})", e.neg());
                Timer::after_millis(TELNET_TIMEOUT_MS as u64).await;
                return;
            }
        };
        if let Some(client) = self.client().await {
            // The client may have gone since the last poll (one that
            // connects again at once): look before refusing the new one.
            let mut pfd = [PollFd {
                sock: Some(client),
                events: POLLIN,
                revents: 0,
            }];
            if matches!(NINA_SOCKETS.poll(&mut pfd, 0).await, Ok(n) if n > 0) {
                self.client_event(client, pfd[0].revents).await;
            }
        }
        if self.client().await.is_some() {
            // Too many connections.
            log_err!("Telnet client already connected.");
            let _ = NINA_SOCKETS.close(sock).await;
            return;
        }

        let mut c = CONN.lock().await;
        let generation = c.generation.wrapping_add(1);
        RX.lock(|rx| {
            let mut rx = rx.borrow_mut();
            rx.len = 0;
            rx.generation = generation;
        });
        self.filter = TelnetFilter::new();
        c.client = Some(sock);
        c.broken = false;
        c.generation = generation;
        terminal_changed();
    }

    async fn telnet_recv(&mut self, client: Socket) {
        let room = RX.lock(|rx| RX_BUF_SIZE - rx.borrow().len);
        if room == 0 {
            return;
        }
        let mut buf = [0u8; READ_CHUNK];
        let n = room.min(READ_CHUNK);
        let ret = NINA_SOCKETS.recv(client, &mut buf[..n], MSG_DONTWAIT).await;
        let n = match ret {
            Err(Errno::EAGAIN) => return,
            // An error, or the client closed the connection.
            Err(_) | Ok(0) => {
                telnet_end_client_connection().await;
                return;
            }
            Ok(n) => n,
        };
        let Ok(n) = self.filter.filter(&mut buf[..n]) else {
            telnet_end_client_connection().await;
            return;
        };
        if n == 0 {
            return;
        }
        RX.lock(|rx| {
            let mut rx = rx.borrow_mut();
            let len = rx.len;
            rx.buf[len..len + n].copy_from_slice(&buf[..n]);
            rx.len += n;
        });
        RX_SIGNAL.signal(());
    }

    /// Zephyr's telnet_server_cb() for one socket.
    async fn telnet_event(&mut self, pfd: &PollFd) {
        let Some(sock) = pfd.sock else {
            return;
        };
        if Some(sock) == self.client().await {
            self.client_event(sock, pfd.revents).await;
            return;
        }
        if pfd.revents & (POLLERR | POLLNVAL) != 0 {
            // SO_ERROR: the NINA's sockets have none (0).
            log_err!("Telnet socket {} error ({})", sock.0, 0);
            self.telnet_restart_server().await;
            return;
        }
        if pfd.revents & POLLIN != 0 && Some(sock) == self.listen {
            self.telnet_accept(sock).await;
        }
    }

    /// telnet_server_cb() for the client.
    async fn client_event(&mut self, client: Socket, revents: i16) {
        if revents & (POLLERR | POLLNVAL) != 0 {
            log_err!("Telnet socket {} error ({})", client.0, 0);
            telnet_end_client_connection().await;
            return;
        }
        if revents & POLLIN != 0 {
            self.telnet_recv(client).await;
        }
    }
}

/// The service task (the C's "telnet_service").
#[embassy_executor::task]
async fn telnet_service_task(listen: Socket) -> ! {
    let mut s = Service {
        listen: Some(listen),
        filter: TelnetFilter::new(),
    };
    let mut poll_failed = false;
    loop {
        let Some(listen) = s.listen else {
            // A restart failed: set the server up again.
            Timer::after_millis(RESTART_RETRY_MS).await;
            if let Ok(fd) = telnet_setup_server(true).await {
                s.listen = Some(fd);
                log_inf!("Telnet shell backend initialized");
            }
            continue;
        };
        let (broken, client) = {
            let c = CONN.lock().await;
            (c.broken, c.client)
        };
        if broken {
            telnet_end_client_connection().await;
        }
        line_flush(false).await;

        let room = RX.lock(|rx| rx.borrow().len < RX_BUF_SIZE);
        let client = if broken { None } else { client };
        let mut fds = [
            PollFd {
                sock: Some(listen),
                events: POLLIN,
                revents: 0,
            },
            // A full input buffer waits for the session; errors still
            // come.
            PollFd {
                sock: client,
                events: if room { POLLIN } else { 0 },
                revents: 0,
            },
        ];
        match NINA_SOCKETS.poll(&mut fds, TELNET_TIMEOUT_MS as i32).await {
            Err(e) => {
                if !poll_failed {
                    log_err!("Telnet poll failed ({})", e.neg());
                }
                poll_failed = true;
                Timer::after_millis(TELNET_TIMEOUT_MS as u64).await;
                continue;
            }
            Ok(0) => {
                poll_failed = false;
                continue;
            }
            Ok(_) => poll_failed = false,
        }
        if fds[0].revents != 0 {
            s.telnet_event(&fds[0]).await;
        }
        if s.listen != Some(listen) {
            continue; // restarted, or to be set up again: the client is gone
        }
        if fds[1].sock.is_some() && fds[1].sock == s.client().await && fds[1].revents != 0 {
            s.telnet_event(&fds[1]).await;
        }
    }
}

// The session ------------------------------------------------------------------

/// The session task (the C's "shell_telnet"): the lines the service gives
/// it, each run here; the prompt after each line; what is left in the line
/// buffer sent when the input is handled.
#[embassy_executor::task]
async fn shell_telnet_task() -> ! {
    let mut input = TelnetInput::new();
    let mut sh = Sh::new(SessionTerm::new(Session::Telnet), &ROOT);
    loop {
        RX_SIGNAL.wait().await;
        loop {
            let mut buf = [0u8; SESSION_CHUNK];
            let (n, generation) = RX.lock(|rx| {
                let mut rx = rx.borrow_mut();
                let n = rx.len.min(SESSION_CHUNK);
                buf[..n].copy_from_slice(&rx.buf[..n]);
                let len = rx.len;
                rx.buf.copy_within(n..len, 0);
                rx.len -= n;
                (n, rx.generation)
            });
            if n == 0 {
                break;
            }
            input
                .take(
                    &mut TelnetShell(&mut sh),
                    generation,
                    &buf[..n],
                    PROMPT.as_bytes(),
                )
                .await;
        }
        line_flush(true).await;
    }
}

/// The session's shell as the input handling runs it, with the generation
/// of the client the service keeps the input of.
struct TelnetShell<'a>(&'a mut Sh);

impl TelnetSession for TelnetShell<'_> {
    async fn write(&mut self, bytes: &[u8]) {
        self.0.write(bytes).await;
    }

    async fn execute(&mut self, line: &mut [u8]) {
        self.0.execute(line).await;
    }

    fn generation(&self) -> u32 {
        RX.lock(|rx| rx.borrow().generation)
    }
}

/// shell_telnet_init(): the listening socket on port 23 (whether or not
/// Wi-Fi is connected), then the tasks "shell_telnet" (on `ordinary`, the
/// shell's executor) and "telnet_service" (on `middle`, the network's). A
/// failure is logged and leaves no Telnet.
pub async fn shell_telnet_init(ordinary: &Spawner, middle: &SendSpawner) -> Result<(), Errno> {
    let listen = telnet_setup_server(false).await?;
    log_inf!("Telnet shell backend initialized");
    ps_trace::spawn(ordinary, "shell_telnet", shell_telnet_task().unwrap());
    ps_trace::spawn_send(
        middle,
        ps_trace::LEVEL_MIDDLE,
        "telnet_service",
        telnet_service_task(listen).unwrap(),
    );
    Ok(())
}
