// SPDX-License-Identifier: MIT
//! The USB device: one CDC ACM port, the console.
//!
//! The descriptors are the Pico SDK's stdio_usb ones that the FreeRTOS
//! build uses (pico_stdio_usb/stdio_usb_descriptors.c): its VID, PID,
//! manufacturer, device release and maximum power, and the flash's unique
//! ID as the serial number. The product string is the name under
//! /dev/serial/by-id that script/flash_uf2.sh looks for.

use embassy_rp::flash::{Blocking, Flash};
use embassy_rp::peripherals::{FLASH, USB};
use embassy_rp::usb::{Driver, InterruptHandler};
use embassy_rp::{Peri, bind_interrupts};
use embassy_usb::class::cdc_acm::{CdcAcmClass, State};
use embassy_usb::{Builder, Config, UsbDevice};
use static_cell::StaticCell;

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

const FLASH_SIZE: usize = 16 * 1024 * 1024;
/// The flash's unique ID (command 0x4B): 8 bytes, 16 hexadecimal digits.
const UNIQUE_ID_LEN: usize = 8;

/// The flash's unique ID in upper-case hexadecimal, the first byte first,
/// as the Pico SDK's pico_get_unique_board_id_string().
pub fn serial_number(flash: Peri<'static, FLASH>) -> &'static str {
    static SERIAL: StaticCell<[u8; UNIQUE_ID_LEN * 2]> = StaticCell::new();

    let mut id = [0u8; UNIQUE_ID_LEN];
    let mut flash = Flash::<_, Blocking, FLASH_SIZE>::new_blocking(flash);
    // It fails only off core 0; the serial number is then all zeros.
    let _ = flash.blocking_unique_id(&mut id);

    let text = SERIAL.init([0; UNIQUE_ID_LEN * 2]);
    for (i, b) in id.iter().enumerate() {
        text[2 * i] = hex_digit(b >> 4);
        text[2 * i + 1] = hex_digit(b & 0xf);
    }
    core::str::from_utf8(text).unwrap_or("")
}

fn hex_digit(n: u8) -> u8 {
    match n {
        0..=9 => b'0' + n,
        _ => b'A' + n - 10,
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
    static CONFIG_DESCRIPTOR: StaticCell<[u8; 128]> = StaticCell::new();
    static BOS_DESCRIPTOR: StaticCell<[u8; 32]> = StaticCell::new();
    static CONTROL_BUF: StaticCell<[u8; 64]> = StaticCell::new();
    static STATE: StaticCell<State> = StaticCell::new();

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
    let class = CdcAcmClass::new(&mut builder, STATE.init(State::new()), MAX_PACKET_SIZE);
    (builder.build(), class)
}

/// Runs the USB device (enumeration, control requests, bus events).
#[embassy_executor::task]
pub async fn run(mut device: UsbDevice<'static, UsbDriver>) -> ! {
    device.run().await
}
