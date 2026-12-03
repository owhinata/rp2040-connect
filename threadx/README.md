# Pico SDK + ThreadX build

English | [日本語](README_ja.md)

An environment that builds the firmware for the Arduino Nano RP2040 Connect on the Raspberry Pi Pico SDK and
the ThreadX kernel. As `zephyr/`, `nuttx/` and `freertos/` do, it fetches what it needs under `threadx/`.

Like the Zephyr, NuttX and FreeRTOS builds, it reads the LSM6DSOX's raw data at 6667 Hz and sends it to the PC
by MQTT over Wi-Fi. Most of the sources are in `common/`, shared by the four OS builds and the Embassy build, and the part on the Pico
SDK (the start, the console, the KV, the board part of the drivers) is the FreeRTOS build's files.

| Item | Content |
|---|---|
| Pico SDK | 2.3.1 (board `arduino_nano_rp2040_connect`) |
| ThreadX | Eclipse ThreadX v6.5.2.202603b, the kernel only (port `ports/cortex_m0/gnu`; no USBX, NetX Duo or FileX) |
| Compiler | Arm GNU Toolchain 15.2.Rel1 (GCC 15.2) |

## Requirements

The same as the [FreeRTOS build](../freertos/README.md) (a Linux PC, `git`, `python3`, `cmake`, `ninja`, `gcc`
and so on; about 1.5 GB of disk).

## What is fetched

There is no setup step. When a build is configured, CMake fetches what is missing under `threadx/`: the Pico SDK
and the Arm GNU Toolchain (`threadx/pico-sdk.cmake`), ThreadX (`threadx/threadx.cmake`) and ST's register
definitions of the LSM6DSO. `picotool` is fetched at the first build and `clang-format` by the targets `format` and `format-check`. The versions
and hashes are pinned in those files. What is fetched is not tracked by Git, and no environment variable is needed.

## Build

```bash
cd threadx
cmake --preset usb-console
cmake --build --preset usb-console
```

The result is `threadx/build/usb-console/usb-console.uf2`; the build ends with the image's sizes and the UF2's path.
`cmake --workflow --preset usb-console` runs both steps. The presets are in `threadx/CMakePresets.json`.

- An option: `cmake --preset usb-console -DNAME=VALUE`. It stays in the build directory until `--fresh`.
- From nothing: remove `threadx/build/usb-console` first (or `cmake --preset usb-console --fresh`, then
  `cmake --build --preset usb-console --clean-first`).
- `cmake --build --preset usb-console -v` shows the commands.
- The image holds the day of the build (the Pico SDK's binary info). For an image that does not depend on it:
  `SOURCE_DATE_EPOCH=<seconds> cmake --build --preset usb-console`.
- `cmake --preset board_kernel` and `cmake --build --preset board_kernel` build the kernel test firmware
  (`threadx/build/board_kernel/board_kernel.uf2`).

| Option | Default | Content |
|---|---|---|
| `-DI2C_DW_I2C1=ON` | OFF | Makes I2C1 (SDA on GPIO18 = D6, SCL on GPIO19 = D7) usable with the driver of I2C0. Not checked on the board. |

## Host tests

```bash
cd threadx
cmake --workflow --preset host-tests
```

Runs the tests of the shared sources and of the ThreadX part (the kernel part of the compatibility layer, the
waits of I2C and of the NINA) on ThreadX's Linux port, with the host's `cc` and `ctest` (about 25 s; the build directory is
`threadx/build/host-tests`). The tests on the Linux port run one at a time and fail rarely on a loaded host: run them
again to tell. No board is needed. The items are listed in [`design/threadx-port.md`](../design/threadx-port.md#host-tests).

## Flashing

```bash
cd threadx
cmake --build --preset usb-console --target flash
```

The target builds the UF2 first and runs `script/flash_uf2.sh --target threadx` with it (shared with the other builds;
run by hand it also takes `--build`, `--wait seconds`, `--dry-run` and another UF2). With an `RPI-RP2` drive it copies the UF2; without
one it sends `bootsel` to the USB shell of the firmware that is running and waits for the drive (it does not
send when another program has the console open). After the copy it prints the path of the USB console
(`/dev/serial/by-id/usb-*ThreadX_USB_Console*`).

**Before flashing**: flashing replaces the firmware of the other builds. The last 8 KB of the flash (the KV,
shared by the four OS builds and the Embassy build) are not rewritten.

## Console

The USB CDC ACM port is the console. A terminal shows the prompt `threadx:~$ `. The commands are those of the
[FreeRTOS build](../freertos/README.md) (the table under "Console"), with these differences:

- `version` prints ThreadX's version.
- The PRIO column of `ps` is ThreadX's number (0 is the most urgent; the Zephyr priority + 16). The time in
  which nothing runs is the row `(idle)`. Threads that have ended are not listed.

## Directories

| Place | Content |
|---|---|
| `app/usb-console/` | The ThreadX part of the application: the entry `main()` (`src/main.c`), the kernel configuration (`tx_user.h`) |
| `port/` | ThreadX on the RP2040 with the Pico SDK: the kernel's build (`threadx_kernel.cmake`), SysTick, the tick, the tie of the Pico SDK's locks and waits to ThreadX's threads, and the ThreadX parts of the idle pass, the fatal errors and the run time of `ps` (`idle_os.h`, `fault_os.c`, `run_time.[ch]`) |
| `../common/compat/port/threadx/`, `../common/shell/kernel/port/threadx/` | The ThreadX part of the Zephyr compatibility layer (the kernel's basic operations, the priorities and time slices) and of the kernel commands (`ps` in `kernel_shell_pico_sdk_os.c`) |
| `port/pico_sdk/` of the parts of `../common/` | What the builds on the Pico SDK share (the same as the FreeRTOS build) |
| `../common/drivers/<driver>/port/threadx/` | The drivers' waits and locks |
| `tests/` | The host tests and the board test firmware `board_kernel` ([`design/threadx-port.md`](../design/threadx-port.md)) |
| `format.cmake` | The sources the targets `format` and `format-check` cover |
| `CMakeLists.txt`, `CMakePresets.json` | The top of the build (the Pico SDK, then `app/APP`) and its presets |
| `pico-sdk.cmake`, `threadx.cmake` | The versions and hashes of what the build fetches (the Pico SDK, the toolchain, `clang-format`; the kernel) |
