# Pico SDK + Contiki-NG build

English | [日本語](README_ja.md)

The environment that builds the firmware for the Arduino Nano RP2040 Connect with the Raspberry Pi Pico
SDK and the Contiki-NG kernel. As `freertos/` and `threadx/`, it fetches what it needs under `contiki/`.

For now it has the foundation only: Contiki-NG's platform (the clock, the real-time timer, the interrupt
switch, the idle wait), the USB console with a minimal prompt, and `bootsel`, `reboot` and `version`. The
shell, the key-value store, the sensor's acquisition, Wi-Fi and the MQTT transport are not there yet.

| Item | Contents |
|---|---|
| Pico SDK | 2.3.1 (board `arduino_nano_rp2040_connect`) |
| Contiki-NG | release/v5.2, the kernel only (`os/contiki-main.c`, the processes and timers of `os/sys`; the network is turned off with the null parts) |
| Compiler | Arm GNU Toolchain 15.2.Rel1 (GCC 15.2) |

## Requirements

As for the [FreeRTOS build](../freertos/README.md) (a Linux PC, `git`, `python3`, `cmake`, `make`, `gcc`, ...).

## Setup

Source it at the root of the repository. It fetches only what is missing, so it may be sourced again.

```bash
source contiki/script/setup.sh
```

It fetches the Pico SDK, the Arm GNU Toolchain and `clang-format` under `contiki/`. Contiki-NG
(`contiki/contiki-ng`) is fetched by CMake when the first build is configured (`contiki/contiki-ng.cmake`),
and `picotool` at the first build. Each version is fixed in its file. What is fetched is not in Git.

## Build

```bash
contiki/script/build.sh [--clean] [-j N] [-v] [-DNAME=VALUE ...] [APP]
```

It builds `contiki/app/APP` (default `usb-console`) into `contiki/build/APP/`. The result is
`contiki/build/usb-console/usb-console.uf2`.

## Host tests

```bash
contiki/script/host_tests.sh [-v]
```

They build Contiki-NG's kernel and the platform (the clock, the wake-up of the event timers, the idle wait,
the real-time timer) and the console's process (the prompt, the line, the commands) with the host's `cc`, on
fakes of the Pico SDK, and run them (a few seconds). No board is needed.

## Flashing

```bash
contiki/script/flash.sh [--build] [--wait SEC] [--dry-run] [UF2]
```

This is `script/flash_uf2.sh`, shared with the other builds. If an `RPI-RP2` drive is present, it copies the
UF2 to it; otherwise it sends `bootsel` to the USB shell of the running firmware and waits for the drive (not
when another program has the console open). After the copy it prints the USB console's path
(`/dev/serial/by-id/usb-*Contiki-NG_USB_Console*`).

**Before flashing**: the firmware of the other OSes is overwritten. The last 8 KB of the flash (the key-value
store, shared with the other builds) is not.

## Console

The USB CDC ACM port is the console. When a terminal opens it, the prompt `contiki:~$ ` appears. These three
commands are available now; the line editing is Backspace and Ctrl-C (drops the line) only.

| Command | Description |
|---|---|
| `bootsel` | Restart into the USB bootloader (the `RPI-RP2` drive) |
| `reboot` | Restart the board |
| `version` | Show the versions of Contiki-NG, the Pico SDK and GCC |

The other builds' commands (`help`, `kv`, `imu`, `wifi`, ...) are not there yet.

## Directories

| Path | Contents |
|---|---|
| `app/usb-console/` | The application: the build (`CMakeLists.txt`), Contiki-NG's application settings (`project-conf.h`), the console's process and commands (`src/`) |
| `platform/` | What runs Contiki-NG on the RP2040 with the Pico SDK: the kernel's build (`contiki_ng.cmake`), the configuration (`contiki-conf.h`), the start's stages and the idle wait, the clock, the real-time timer, the interrupt switch, the watchdog |
| `contiki-ng.cmake` | Fetches Contiki-NG (version and hash) |
| `tests/` | The host tests and the Pico SDK's fakes |
| `script/` | `setup.sh`, `build.sh`, `flash.sh`, `format.sh`, `host_tests.sh` |
