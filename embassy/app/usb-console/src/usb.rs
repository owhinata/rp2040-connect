// SPDX-License-Identifier: MIT
//! The USB device: one CDC ACM port, the console.
//!
//! The descriptors are the Pico SDK's stdio_usb ones that the FreeRTOS
//! build uses (pico_stdio_usb/stdio_usb_descriptors.c): its VID, PID,
//! manufacturer, device release and maximum power, and the flash's unique
//! ID as the serial number. The product string is the name under
//! /dev/serial/by-id that script/flash_uf2.sh looks for.
//!
//! The NINA passthrough mode (src/nina_passthrough.rs) builds the same
//! device with a handler of its own ([`init_with_handler`]).
//!
//! As the Pico SDK's USB reset support (pico_usb_reset/usb_reset.c,
//! PICO_ENABLE_USB_RESET_VIA_BAUD_RATE), a host that sets the port's line
//! coding to 1200 baud restarts the board into BOOTSEL. The request is
//! handled by the device's task ([`run`]) on the ordinary executor, when
//! the task being polled there gives way: a command that runs long
//! without waiting (a key-value write with its garbage collection) delays
//! it, where the builds on the Pico SDK handle it in an interrupt
//! (tud_task(), run from stdio_usb's low-priority interrupt:
//! PICO_STDIO_USB_ENABLE_IRQ_BACKGROUND_TASK). The task cannot move to
//! an interrupt executor: embassy-usb's CDC ACM class shares the control
//! lines' waker (a RefCell) between the device's task and the console's
//! (src/console.rs), which would then preempt each other inside it.

use embassy_rp::peripherals::USB;
use embassy_rp::usb::{Driver, InterruptHandler};
use embassy_rp::{Peri, bind_interrupts};
use embassy_usb::class::cdc_acm::{CdcAcmClass, State};
use embassy_usb::control::{OutResponse, Recipient, Request, RequestType};
use embassy_usb::{Builder, Config, Handler, UsbDevice};
use static_cell::StaticCell;

use crate::restart;

bind_interrupts!(struct Irqs {
    USBCTRL_IRQ => InterruptHandler<USB>;
});

pub type UsbDriver = Driver<'static, USB>;

/// Raspberry Pi; "Raspberry Pi Pico SDK CDC for RP2040".
const VID: u16 = 0x2e8a;
const PID: u16 = 0x000a;
const MANUFACTURER: &str = "Raspberry Pi";
const PRODUCT: &str = "Embassy USB Console";
/// bcdDevice 1.00.
const DEVICE_RELEASE: u16 = 0x0100;
const MAX_POWER_MA: u16 = 250;
/// The size of the bulk packets (full speed).
pub const MAX_PACKET_SIZE: u16 = 64;

/// CDC's SET_LINE_CODING request.
pub const SET_LINE_CODING: u8 = 0x20;
/// PICO_USB_RESET_MAGIC_BAUD_RATE
const MAGIC_BAUD_RATE: u32 = 1200;

/// Watches the CDC class requests: a line coding of 1200 baud restarts
/// into BOOTSEL, as the Pico SDK's tud_cdc_line_coding_cb() does with
/// rom_reset_usb_boot_extra(-1, 0, false) (no activity LED, both of the
/// boot ROM's interfaces), from the request's data stage, before its
/// status stage. It is registered before the CDC ACM class, sees the
/// request first and leaves it to the class otherwise (the device has no
/// other class, so the request is the console's).
struct BaudReset;

impl Handler for BaudReset {
    fn control_out(&mut self, req: Request, data: &[u8]) -> Option<OutResponse> {
        if req.request_type == RequestType::Class
            && req.recipient == Recipient::Interface
            && req.request == SET_LINE_CODING
            && data.len() >= 7
            && u32::from_le_bytes([data[0], data[1], data[2], data[3]]) == MAGIC_BAUD_RATE
        {
            restart::bootsel();
        }
        None
    }
}

/// Builds the device and its CDC ACM class.
pub fn init(
    usb: Peri<'static, USB>,
    serial: &'static str,
) -> (
    UsbDevice<'static, UsbDriver>,
    CdcAcmClass<'static, UsbDriver>,
) {
    init_with_handler(usb, serial, None)
}

/// [`init`] with `handler` seeing the control requests after the 1200-baud
/// reset and before the CDC ACM class (the NINA passthrough mode follows
/// the host's line coding and lines with it). Once per start, as
/// [`init`].
pub fn init_with_handler(
    usb: Peri<'static, USB>,
    serial: &'static str,
    handler: Option<&'static mut dyn Handler>,
) -> (
    UsbDevice<'static, UsbDriver>,
    CdcAcmClass<'static, UsbDriver>,
) {
    static CONFIG_DESCRIPTOR: StaticCell<[u8; 128]> = StaticCell::new();
    static BOS_DESCRIPTOR: StaticCell<[u8; 32]> = StaticCell::new();
    static CONTROL_BUF: StaticCell<[u8; 64]> = StaticCell::new();
    static STATE: StaticCell<State> = StaticCell::new();
    static BAUD_RESET: StaticCell<BaudReset> = StaticCell::new();

    let driver = Driver::new(usb, Irqs);

    let mut config = Config::new(VID, PID);
    config.manufacturer = Some(MANUFACTURER);
    config.product = Some(PRODUCT);
    config.serial_number = Some(serial);
    config.device_release = DEVICE_RELEASE;
    config.max_power = MAX_POWER_MA;

    let mut builder = Builder::new(
        driver,
        config,
        CONFIG_DESCRIPTOR.init([0; 128]),
        BOS_DESCRIPTOR.init([0; 32]),
        &mut [],
        CONTROL_BUF.init([0; 64]),
    );
    builder.handler(BAUD_RESET.init(BaudReset));
    if let Some(handler) = handler {
        builder.handler(handler);
    }
    let class = CdcAcmClass::new(&mut builder, STATE.init(State::new()), MAX_PACKET_SIZE);
    (builder.build(), class)
}

/// Runs the USB device (enumeration, control requests, bus events).
#[embassy_executor::task]
pub async fn run(mut device: UsbDevice<'static, UsbDriver>) -> ! {
    device.run().await
}
