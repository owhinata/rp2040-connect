// SPDX-License-Identifier: MIT
//! The shell's session on the USB CDC ACM port, as the RTOS builds' serial
//! session (common/compat/shell_engine/shell_serial.c): one task reads the
//! characters, edits the line and runs each line that ends, itself (the
//! input is not read while a command runs). When a terminal opens the port
//! (DTR rises) it writes "\r\n", the banner (the fatal error that ended
//! the last run, once after the start: common/app/port/pico_sdk/
//! usb_console.c's console_banner()), the prompt and what was typed so
//! far.
//!
//! The terminal ([`UsbTerminal`]) gathers the output into packets of 64
//! bytes, sent when full and when the shell flushes (after the characters
//! of a packet received, before a command runs, after each print of a
//! command). Output is written only while the host has the port open
//! (DTR). A packet the host does not take within WRITE_TIMEOUT is dropped,
//! and so is each following one that the host cannot take at once, until
//! it takes one again, as the Pico SDK's stdio_usb does
//! (PICO_STDIO_USB_STDOUT_TIMEOUT_US): the console never waits long for a
//! host that is not reading.
//!
//! Other tasks print on the session too (the "wifi" command's results,
//! which arrive later from the network events' task, [`session_print`]),
//! as the RTOS builds' other threads print on a session's console
//! (common/compat/shell_engine/shell_console.c): the terminal is shared
//! behind an async mutex whose waiters queue in order (tasks of all three
//! executors wait for it), which each print of a command (the C's lock
//! per printf), each other write of the session and each such print takes
//! for its bytes, waiting at most [`LOCK_TIMEOUT`] (the C's
//! LOCK_TIMEOUT_MS) and dropping the text after that.
//!
//! The shell's sessions are named by [`Session`]: the USB session here
//! and the Telnet session (src/telnet.rs). A command's `sh` writes through
//! [`SessionTerm`], the session's terminal, one type for both, so that the
//! commands are compiled once; a task that prints later on the session of
//! a command keeps its [`Session`] ([`crate::shell::session`]).

use portable_atomic::{AtomicBool, Ordering};

use embassy_futures::select::{Either, select};
use embassy_time::{Duration, Timer, with_timeout};
use embassy_usb::class::cdc_acm::{CdcAcmClass, Sender};
use fair_mutex::{FairMutex, FairMutexGuard};
use shell::{Console, Editor, Terminal};

use crate::shell::{ROOT, Sh};
use crate::usb::{MAX_PACKET_SIZE, UsbDriver};

pub const PROMPT: &str = "embassy:~$ ";
const WRITE_TIMEOUT: Duration = Duration::from_millis(500);
/// The time between the terminal opening the port and the prompt (the
/// RTOS builds' session looks at the port every SHELL_SERIAL_POLL_MS). A
/// host's tty echoes what it receives until the program that opened it
/// has set it to raw mode: a prompt sent at once would come back as input.
const OPEN_DELAY: Duration = Duration::from_millis(50);
const PACKET: usize = MAX_PACKET_SIZE as usize;
/// The longest a writer waits for another one on the terminal.
const LOCK_TIMEOUT: Duration = Duration::from_millis(1000);

/// The USB session's terminal, shared by the session's task and the tasks
/// that print on the session ([`session_print`]: "zperf tcp download"'s
/// server, the network events' ("wifi") and the sensor stream's); set
/// when the session starts.
static USB_TERMINAL: FairMutex<Option<UsbTerminal>> = FairMutex::new(None);

type UsbTerminalGuard = FairMutexGuard<'static, Option<UsbTerminal>>;

/// The shell sessions, as the tasks that print on a session later name
/// it (Zephyr's `const struct shell *`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Session {
    /// The USB CDC ACM port (this module).
    Usb,
    /// The Telnet client (src/telnet.rs).
    Telnet,
}

/// The terminal, for one write: `None` after [`LOCK_TIMEOUT`].
async fn terminal_lock() -> Option<UsbTerminalGuard> {
    with_timeout(LOCK_TIMEOUT, USB_TERMINAL.lock()).await.ok()
}

/// The session's output held for one whole print of a command.
enum Hold {
    /// Not in a print: each write takes the output for itself.
    None,
    Usb(UsbTerminalGuard),
    Telnet(crate::telnet::TelnetOutGuard),
    /// The output could not be had within its timeout: the print is
    /// dropped.
    Dropped,
}

/// A session's own handle on its terminal ([`crate::shell::Sh`]'s
/// terminal): on USB each print of a command, and each other write and
/// flush, takes the shared terminal; on Telnet they are the session's own
/// output (src/telnet.rs: it waits for a client that is slow to take it).
pub struct SessionTerm {
    session: Session,
    hold: Hold,
}

impl SessionTerm {
    pub const fn new(session: Session) -> Self {
        Self {
            session,
            hold: Hold::None,
        }
    }

    /// The session this terminal is.
    pub fn session(&self) -> Session {
        self.session
    }
}

impl Terminal for SessionTerm {
    async fn write(&mut self, bytes: &[u8]) {
        match &mut self.hold {
            Hold::Usb(t) => {
                if let Some(t) = t.as_mut() {
                    t.write(bytes).await;
                }
            }
            Hold::Telnet(out) => crate::telnet::telnet_write_held(out, bytes).await,
            Hold::Dropped => {}
            Hold::None => match self.session {
                Session::Usb => {
                    if let Some(mut t) = terminal_lock().await
                        && let Some(t) = t.as_mut()
                    {
                        t.write(bytes).await;
                    }
                }
                Session::Telnet => crate::telnet::telnet_write(bytes, true).await,
            },
        }
    }

    async fn flush(&mut self) {
        match &mut self.hold {
            Hold::Usb(t) => {
                if let Some(t) = t.as_mut() {
                    t.flush().await;
                }
            }
            Hold::Telnet(_) | Hold::Dropped => {}
            Hold::None => match self.session {
                Session::Usb => {
                    if let Some(mut t) = terminal_lock().await
                        && let Some(t) = t.as_mut()
                    {
                        t.flush().await;
                    }
                }
                Session::Telnet => crate::telnet::telnet_flush(true).await,
            },
        }
    }

    /// Takes the session's output for one print (waiting as one write
    /// does); the print is dropped when it cannot be had.
    async fn hold(&mut self) {
        self.hold = Hold::None;
        self.hold = match self.session {
            Session::Usb => terminal_lock().await.map_or(Hold::Dropped, Hold::Usb),
            Session::Telnet => crate::telnet::telnet_own_lock()
                .await
                .map_or(Hold::Dropped, Hold::Telnet),
        };
    }

    fn release(&mut self) {
        self.hold = Hold::None;
    }
}

/// The terminal held for the whole of one print of another task.
struct Held<'a>(&'a mut UsbTerminal);

impl Terminal for Held<'_> {
    async fn write(&mut self, bytes: &[u8]) {
        self.0.write(bytes).await;
    }

    async fn flush(&mut self) {
        self.0.flush().await;
    }
}

/// Prints `bytes` on `session` from another task (shell_fprintf() on a
/// session's `sh` kept by a command): with "\n" as "\r\n", sent at
/// once; dropped when the terminal cannot be had within [`LOCK_TIMEOUT`].
pub async fn session_print(session: Session, bytes: &[u8]) {
    match session {
        Session::Usb => {
            if let Some(mut t) = terminal_lock().await
                && let Some(t) = t.as_mut()
            {
                let mut con = Console::new(Held(t));
                con.write(bytes).await;
                con.flush().await;
            }
        }
        Session::Telnet => crate::telnet::telnet_print(bytes).await,
    }
}

/// The USB CDC ACM port as the shell's terminal.
pub struct UsbTerminal {
    sender: Sender<'static, UsbDriver>,
    buf: [u8; PACKET],
    len: usize,
    /// The last packet sent was full: the host needs a short packet (a
    /// zero-length one if nothing follows) to pass the data on.
    zlp: bool,
    /// A packet was not taken within WRITE_TIMEOUT: the next ones are
    /// tried once without waiting, until one is taken.
    stalled: bool,
}

// SAFETY: the terminal is used by one task at a time, behind
// USB_TERMINAL's mutex, from the ordinary, middle and upper executors
// ("sensor stream"'s output comes from the upper one). Its
// sender reaches only the IN endpoint (embassy-rp's, whose wake-up is an
// AtomicWaker and whose registers are the endpoint's own) and the DTR
// flag (an AtomicBool) of the class's shared state; the state's RefCell
// (the control lines' waker) is used only by the session's task.
unsafe impl Send for UsbTerminal {}

impl UsbTerminal {
    const fn new(sender: Sender<'static, UsbDriver>) -> Self {
        Self {
            sender,
            buf: [0; PACKET],
            len: 0,
            zlp: false,
            stalled: false,
        }
    }

    async fn send(&mut self) {
        let packet = &self.buf[..self.len];
        if !self.sender.dtr() {
            self.stalled = false;
        } else if self.stalled {
            let sent = embassy_futures::poll_once(self.sender.write_packet(packet));
            self.stalled = !matches!(sent, core::task::Poll::Ready(Ok(())));
        } else {
            let sent = with_timeout(WRITE_TIMEOUT, self.sender.write_packet(packet)).await;
            self.stalled = !matches!(sent, Ok(Ok(())));
        }
        self.zlp = self.len == PACKET;
        self.len = 0;
    }
}

impl Terminal for UsbTerminal {
    async fn write(&mut self, mut bytes: &[u8]) {
        while !bytes.is_empty() {
            let n = bytes.len().min(PACKET - self.len);
            self.buf[self.len..self.len + n].copy_from_slice(&bytes[..n]);
            self.len += n;
            bytes = &bytes[n..];
            if self.len == PACKET {
                self.send().await;
            }
        }
    }

    /// Sends what is gathered, and ends a run of full packets.
    async fn flush(&mut self) {
        if self.len > 0 || self.zlp {
            self.send().await;
        }
        self.zlp = false;
    }
}

/// The record of the fatal error that ended the last run, once, at the
/// first connection of the terminal after the start ("fault" shows it
/// again, and the RAM log has it, "dmesg").
async fn console_banner(sh: &mut Sh) {
    static SHOWN: AtomicBool = AtomicBool::new(false);
    let Some(r) = crate::fault::fault_last() else {
        return;
    };
    if SHOWN.swap(true, Ordering::Relaxed) {
        return;
    }
    sh.write(b"*** The last run ended with a fatal error (\"fault\" shows it again):\n")
        .await;
    crate::shell::kernel::fault_record_print(sh, &r).await;
}

/// The session: runs while the host has the device configured, and waits
/// for the next configuration when it goes away.
#[embassy_executor::task]
pub async fn run(class: CdcAcmClass<'static, UsbDriver>) -> ! {
    let (sender, mut receiver, control) = class.split_with_control();
    *USB_TERMINAL.lock().await = Some(UsbTerminal::new(sender));
    let mut sh = Sh::new(SessionTerm::new(Session::Usb), &ROOT);
    let mut editor = Editor::new(PROMPT, &ROOT);
    let mut rx = [0u8; PACKET];
    let mut connected: bool;

    loop {
        // Not configured: no terminal has the port open (the RTOS builds'
        // stdio_usb_connected() is false while the device is not mounted),
        // so the next one that opens it gets the prompt, also when it has
        // set DTR before this task looks.
        connected = false;
        receiver.wait_connection().await;
        loop {
            // A terminal has opened the line: show the prompt.
            if control.dtr() != connected {
                connected = !connected;
                if connected {
                    Timer::after(OPEN_DELAY).await;
                    sh.write(b"\r\n").await;
                    console_banner(&mut sh).await;
                    editor.prompt(&mut sh).await;
                    sh.flush().await;
                }
            }
            match select(receiver.read_packet(&mut rx), control.control_changed()).await {
                Either::First(Ok(n)) => {
                    for &c in &rx[..n] {
                        editor.input(&mut sh, c).await;
                    }
                    sh.flush().await;
                }
                Either::First(Err(_)) => break,
                Either::Second(()) => {}
            }
        }
    }
}
