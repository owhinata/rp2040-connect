// SPDX-License-Identifier: MIT
//! The second-stage bootloader of the Embassy image is the FreeRTOS
//! build's: the Pico SDK's boot2 for the W25Q080 with the QSPI clock
//! divider 2 (PICO_BOOT_STAGE2_CHOOSE_W25Q080 and PICO_FLASH_SPI_CLKDIV 2
//! in the SDK's board header arduino_nano_rp2040_connect.h). embassy-rp
//! links rp2040-boot2's BOOT_LOADER_W25Q080 (its feature boot2-w25q080),
//! which rp2040-boot2 assembles from the same source with
//! -DPICO_FLASH_SPI_CLKDIV=2. This test compares the 256 bytes with the
//! FreeRTOS build's output when that build exists, and is skipped
//! otherwise.

use std::path::Path;

const FREERTOS_BOOT2: &str = "../../../freertos/build/usb-console/pico-sdk/src/rp2040/\
                              boot_stage2/bs2_default_padded_checksummed.S";

/// The bytes of the ".byte 0x.., ..." lines after ".section .boot2".
fn parse_padded_checksummed(text: &str) -> Vec<u8> {
    let body = text
        .split_once(".section .boot2")
        .expect("no .boot2 section")
        .1;
    body.lines()
        .filter_map(|l| l.trim().strip_prefix(".byte"))
        .flat_map(|l| l.split(','))
        .map(|b| {
            let b = b.trim();
            let hex = b.strip_prefix("0x").expect("byte not in hex");
            u8::from_str_radix(hex, 16).expect("bad byte")
        })
        .collect()
}

#[test]
fn boot2_is_the_freertos_builds() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join(FREERTOS_BOOT2);
    let Ok(text) = std::fs::read_to_string(&path) else {
        eprintln!(
            "skipped: {} not found (build freertos/ first)",
            path.display()
        );
        return;
    };
    let freertos = parse_padded_checksummed(&text);
    assert_eq!(freertos.len(), 256);
    assert_eq!(
        freertos.as_slice(),
        rp2040_boot2::BOOT_LOADER_W25Q080.as_slice()
    );
}
