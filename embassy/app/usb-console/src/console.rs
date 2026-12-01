// SPDX-License-Identifier: MIT
//! The console on the USB CDC ACM port: a prompt, the line reader and the
//! commands "bootsel" and "reboot".
//!
//! Output is written only while the host has the port open (DTR set), and
//! a packet the host does not take within WRITE_TIMEOUT is dropped with
//! the rest of that output, as the Pico SDK's stdio_usb does
//! (PICO_STDIO_USB_STDOUT_TIMEOUT_US), so the console never waits for a
//! host that is not reading.

use console_line::{Event, LineReader};
use embassy_rp::watchdog::Watchdog;
use embassy_time::{Duration, Timer, with_timeout};
use embassy_usb::class::cdc_acm::CdcAcmClass;

use crate::restart;
use crate::usb::{MAX_PACKET_SIZE, UsbDriver};

const PROMPT: &[u8] = b"embassy:~$ ";
/// The longest command line (Zephyr's CONFIG_SHELL_CMD_BUFF_SIZE).
const LINE_MAX: usize = 256;
const WRITE_TIMEOUT: Duration = Duration::from_millis(500);
const PACKET: usize = MAX_PACKET_SIZE as usize;

type Class = CdcAcmClass<'static, UsbDriver>;

/// Collects output into packets of PACKET bytes.
struct Output {
    buf: [u8; PACKET],
    len: usize,
    /// The last packet sent was full: the host needs a short packet (a
    /// zero-length one if nothing follows) to pass the data on.
    zlp: bool,
    /// A packet was dropped: the rest of the output is dropped until
    /// flush().
    dropped: bool,
}

impl Output {
    const fn new() -> Self {
        Self {
            buf: [0; PACKET],
            len: 0,
            zlp: false,
            dropped: false,
        }
    }

    async fn put(&mut self, class: &mut Class, mut bytes: &[u8]) {
        while !bytes.is_empty() {
            let n = bytes.len().min(PACKET - self.len);
            self.buf[self.len..self.len + n].copy_from_slice(&bytes[..n]);
            self.len += n;
            bytes = &bytes[n..];
            if self.len == PACKET {
                self.send(class).await;
            }
        }
    }

    /// Sends what is collected, and ends a run of full packets.
    async fn flush(&mut self, class: &mut Class) {
        if self.len > 0 || self.zlp {
            self.send(class).await;
        }
        self.zlp = false;
        self.dropped = false;
    }

    async fn send(&mut self, class: &mut Class) {
        let packet = &self.buf[..self.len];
        if !self.dropped {
            self.dropped = !class.dtr()
                || !matches!(
                    with_timeout(WRITE_TIMEOUT, class.write_packet(packet)).await,
                    Ok(Ok(()))
                );
        }
        self.zlp = self.len == PACKET;
        self.len = 0;
    }
}

/// Runs the console while the host has the device configured, and waits
/// for the next configuration when it goes away.
#[embassy_executor::task]
pub async fn run(mut class: Class, mut watchdog: Watchdog) -> ! {
    let mut reader = LineReader::<LINE_MAX>::new();
    let mut out = Output::new();
    let mut rx = [0u8; PACKET];

    loop {
        class.wait_connection().await;
        reader.clear();
        out.put(&mut class, PROMPT).await;
        out.flush(&mut class).await;

        while let Ok(n) = class.read_packet(&mut rx).await {
            for &c in &rx[..n] {
                let (echo, event) = reader.push(c);
                out.put(&mut class, echo.as_bytes()).await;
                match event {
                    Event::None => continue,
                    Event::Cancel => {}
                    Event::Line => {
                        execute(&mut class, &mut out, reader.line(), &mut watchdog).await;
                        reader.clear();
                    }
                }
                out.put(&mut class, PROMPT).await;
            }
            out.flush(&mut class).await;
        }
    }
}

/// Runs one command line. The arguments are ignored.
async fn execute(class: &mut Class, out: &mut Output, line: &[u8], watchdog: &mut Watchdog) {
    let Some(name) = line.split(|c| *c == b' ').find(|w| !w.is_empty()) else {
        return;
    };
    match name {
        b"reboot" => {
            out.put(class, b"Rebooting\r\n").await;
            out.flush(class).await;
            restart::reboot(watchdog);
            // The USB device keeps running until the watchdog restarts the
            // board; this task stops here.
            core::future::pending::<()>().await;
        }
        b"bootsel" => {
            out.put(class, b"Entering BOOTSEL (the RPI-RP2 drive)\r\n")
                .await;
            out.flush(class).await;
            Timer::after(restart::RESTART_DELAY).await;
            restart::bootsel();
        }
        _ => {
            out.put(class, name).await;
            out.put(class, b": command not found\r\n").await;
        }
    }
}
