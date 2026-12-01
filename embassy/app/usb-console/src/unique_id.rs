// SPDX-License-Identifier: MIT
//! The board's unique ID: the flash's 64-bit unique ID (command 0x4B),
//! read once at the start, as the Pico SDK's pico_get_unique_board_id()
//! reads it. It is the USB serial number and what "id" shows.

use embassy_rp::Peri;
use embassy_rp::flash::{Blocking, Flash};
use embassy_rp::peripherals::FLASH;
use embassy_sync::once_lock::OnceLock;

const FLASH_SIZE: usize = 16 * 1024 * 1024;
/// 8 bytes, 16 hexadecimal digits.
pub const LEN: usize = 8;

/// The ID, or `None` when it could not be read.
static ID: OnceLock<Option<[u8; LEN]>> = OnceLock::new();
/// Its text (all zeros when it could not be read).
static TEXT: OnceLock<[u8; 2 * LEN]> = OnceLock::new();

/// Reads the ID (before anything else uses the flash).
pub fn init(flash: Peri<'static, FLASH>) {
    let mut id = [0u8; LEN];
    let mut flash = Flash::<_, Blocking, FLASH_SIZE>::new_blocking(flash);
    // It fails only off core 0.
    let ok = flash.blocking_unique_id(&mut id).is_ok();
    let _ = ID.init(ok.then_some(id));
    let _ = TEXT.init(hex(&id));
}

/// The ID, or `None` when it could not be read (or before `init()`).
pub fn get() -> Option<&'static [u8; LEN]> {
    ID.try_get().and_then(Option::as_ref)
}

/// The ID in upper-case hexadecimal, the first byte first, as the Pico
/// SDK's pico_get_unique_board_id_string() writes it (zeros when it could
/// not be read).
pub fn text() -> &'static str {
    TEXT.try_get()
        .and_then(|t| core::str::from_utf8(t).ok())
        .unwrap_or("0000000000000000")
}

/// The bytes in upper-case hexadecimal.
fn hex(id: &[u8; LEN]) -> [u8; 2 * LEN] {
    const DIGITS: &[u8; 16] = b"0123456789ABCDEF";
    let mut text = [0u8; 2 * LEN];
    for (i, b) in id.iter().enumerate() {
        text[2 * i] = DIGITS[(b >> 4) as usize];
        text[2 * i + 1] = DIGITS[(b & 0xf) as usize];
    }
    text
}
