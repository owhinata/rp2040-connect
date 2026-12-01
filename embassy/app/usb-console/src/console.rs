// SPDX-License-Identifier: MIT
//! The shell's session on the USB CDC ACM port, as the RTOS builds' serial
//! session (common/compat/shell_engine/shell_serial.c): one task reads the
//! characters, edits the line and runs each line that ends, itself (the
//! input is not read while a command runs). When a terminal opens the port
//! (DTR rises) it writes "\r\n", the prompt and what was typed so far.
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
//! behind an async mutex, which each write of the session and each such
//! print takes for its bytes, waiting at most [`LOCK_TIMEOUT`] (the C's
//! LOCK_TIMEOUT_MS) and dropping the text after that.

use embassy_futures::select::{Either, select};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::{Mutex, MutexGuard};
use embassy_time::{Duration, Timer, with_timeout};
use embassy_usb::class::cdc_acm::{CdcAcmClass, Sender};
use shell::{Console, Editor, Terminal};

use crate::shell::{ROOT, Sh};
use crate::usb::{MAX_PACKET_SIZE, UsbDriver};

const PROMPT: &str = "embassy:~$ ";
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
/// that print on the session ([`session_print`]); set when the session
/// starts.
static USB_TERMINAL: Mutex<CriticalSectionRawMutex, Option<UsbTerminal>> = Mutex::new(None);

/// The shell sessions, as the tasks that print on a session later name
/// it (Zephyr's `const struct shell *`). Only the USB session exists.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Session {
    Usb,
}

/// The terminal, for one write: `None` after [`LOCK_TIMEOUT`].
async fn terminal_lock() -> Option<MutexGuard<'static, CriticalSectionRawMutex, Option<UsbTerminal>>>
{
    with_timeout(LOCK_TIMEOUT, USB_TERMINAL.lock()).await.ok()
}

/// The session's own handle on the shared terminal ([`crate::shell::Sh`]'s
/// terminal): each write and flush takes the terminal.
pub struct UsbTerm;

impl Terminal for UsbTerm {
    async fn write(&mut self, bytes: &[u8]) {
        if let Some(mut t) = terminal_lock().await
            && let Some(t) = t.as_mut()
        {
            t.write(bytes).await;
        }
    }

    async fn flush(&mut self) {
        if let Some(mut t) = terminal_lock().await
            && let Some(t) = t.as_mut()
        {
            t.flush().await;
        }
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
// USB_TERMINAL's mutex, from the ordinary and the middle executors. Its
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

/// The session: runs while the host has the device configured, and waits
/// for the next configuration when it goes away.
#[embassy_executor::task]
pub async fn run(class: CdcAcmClass<'static, UsbDriver>) -> ! {
    let (sender, mut receiver, control) = class.split_with_control();
    *USB_TERMINAL.lock().await = Some(UsbTerminal::new(sender));
    let mut sh = Sh::new(UsbTerm, &ROOT);
    let mut editor = Editor::new(PROMPT, &ROOT);
    let mut rx = [0u8; PACKET];
    let mut connected = false;

    loop {
        receiver.wait_connection().await;
        loop {
            // A terminal has opened the line: show the prompt.
            if control.dtr() != connected {
                connected = !connected;
                if connected {
                    Timer::after(OPEN_DELAY).await;
                    editor.connected(&mut sh).await;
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
