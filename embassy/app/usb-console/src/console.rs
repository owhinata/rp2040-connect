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

use embassy_futures::select::{Either, select};
use embassy_time::{Duration, Timer, with_timeout};
use embassy_usb::class::cdc_acm::{CdcAcmClass, Sender};
use shell::{Editor, Terminal};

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
    let mut sh = Sh::new(UsbTerminal::new(sender), &ROOT);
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
