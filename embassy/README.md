# Embassy build (Rust)

English | [日本語](README_ja.md)

An environment that builds the same firmware for the Arduino Nano RP2040 Connect rewritten in Rust, on Embassy
(embassy-rs: the executors that run Rust's async tasks, and the RP2040's drivers). Like the four OS builds, it reads
the LSM6DSOX's raw data at 6667 Hz and sends it to the PC by MQTT over Wi-Fi. It does not use the C of `common/`;
the commands' syntax and output, the constants and the KV format are those of the four OS builds.

| Item | Content |
|---|---|
| Rust | 1.100.1 (pinned by `embassy/rust-toolchain.toml`), target `thumbv6m-none-eabi` |
| Embassy | embassy-executor 0.10.0, embassy-rp 0.10.0, embassy-time 0.5.1, embassy-sync 0.8.0, embassy-usb 0.6.0 (pinned by `embassy/Cargo.lock`) |

## Requirements

- A Linux PC (x86_64). No sudo is needed.
- rustup. Under `embassy/` the toolchain of `rust-toolchain.toml` is used (1.100.1, target `thumbv6m-none-eabi`,
  `rustfmt`, `clippy` and others). If it is not installed:

  ```bash
  rustup toolchain install 1.100.1 --profile minimal --target thumbv6m-none-eabi --component rustfmt --component clippy
  ```

- The first build fetches the crates' sources from crates.io (a network connection is needed).
- The host tests use the host's C compiler (`cc`; it also builds 32-bit programs, so on Ubuntu `gcc-multilib`)
  and `cmake`.
- The Pico SDK, the Arm GNU Toolchain and picotool are not used. ELF to UF2 is a host tool of the workspace
  (`embassy/tools/elf2uf2`).

## Build

```bash
embassy/script/build.sh [--clean] [-j N] [-v]
```

It can be run from anywhere. The result is `embassy/build/usb-console/usb-console.uf2` (and `.elf`). Cargo's output is
in `embassy/build/target`; `--clean` removes `embassy/build` first. Neither is tracked by Git.

After the link, `embassy/tools/ram-check` checks the image (the hot code is in RAM, the RAM left, the stack's
estimate, boot2, the KV area). If any check fails, the build fails and no UF2 is made. At the end it prints text,
data and bss and the size of the UF2. The build has no options.

## Host tests

```bash
embassy/script/host_tests.sh
```

Runs on the PC, without a board, the crates' own tests and the tests that give the same inputs to the C of
`common/` and to the Rust and compare the results (the "differential tests" below). The C is built with the host's
C compiler. First, ST's LSM6DSO register driver is fetched with `cmake -P` (to the same place as for the four OS
builds' host tests). The items are listed in [`design/embassy-port.md`](../design/embassy-port.md#host-tests).

`embassy/script/format.sh` formats the sources. With `--check` it checks the format and also runs clippy with
`-D warnings` on the firmware and on the host crates.

## Flashing

```bash
embassy/script/flash.sh [--build] [--wait seconds] [--dry-run] [UF2]
```

This runs `script/flash_uf2.sh`, shared with the other builds, with `--target embassy` (the same as
`script/flash_uf2.sh --target embassy`). With an `RPI-RP2` drive it copies the UF2; without one it sends `bootsel` to
the USB shell of the firmware that is running (any of the four OS builds or the Embassy build) and waits for the drive
(it does not send when another program has the console open). After the copy it prints the path of the USB console.

How to enter BOOTSEL:

- While this firmware runs: the `bootsel` command, or opening the USB port at 1200 bps (as with the OS builds on
  the Pico SDK).
- While another OS build runs: its shell's `bootsel` (`flash.sh` sends it). If the shell does not answer, press
  RESET twice quickly.

**Before flashing**: flashing replaces the firmware of the other builds. The last 8 KB of the flash (the KV) are
not rewritten.

## Console

The USB CDC ACM port is the console. It appears as
`/dev/serial/by-id/usb-Raspberry_Pi_Embassy_USB_Console_<serial number>` (the serial number is the flash's unique
ID, as `id` shows it). A terminal shows the prompt `embassy:~$ `. If the last run ended in a fatal error, its record
is shown first.

The commands are the 23 of the [FreeRTOS build](../freertos/README.md), with the same syntax and output. Where one
differs, the column "Difference from the FreeRTOS build" says how.

| Command | Content | Difference from the FreeRTOS build |
|---|---|---|
| `help` | The list of commands | |
| `version` | The versions of the executor, embassy-rp and the compiler | `Embassy executor <ver>, embassy-rp <ver>, rustc <ver>` |
| `id` | The board's unique ID (16 hexadecimal digits) | |
| `uptime` | The time since the start and the count of ticks | The tick is embassy-time's 1/1000000 s |
| `date` | Date and time (UTC) | |
| `sleep <ms>` | Sleep for ms milliseconds | |
| `devmem <address> [<width> [<value>]]` | Read or write memory | |
| `ps` | The tasks (state, executor level, share of the CPU time since the previous `ps`) and the CPU load | Tasks, not threads. PRIO is the executor's level (2 upper, 1 middle, 0 ordinary; the output's legend names the ordinary executor after the CPU's Thread mode, `0 thread mode`). Tasks have no stack of their own (`-`); the free part of the one stack is the row `(stack)`. The time in which nothing runs is the row `IDLE` |
| `free` | The use of the RAM | There is no heap: the parts of the statics, the RAM left, the stack's reserve and the most it has used |
| `fault` | The record of the fatal error that ended the last run | Recorded are HardFaults and panics |
| `dmesg` | The RAM log (4 KB, kept across restarts) | |
| `kv set`, `sethex`, `get`, `delete`, `kv wipe confirm` | The KV store; erasing the whole area (the Wi-Fi credentials too) | |
| `imu start`, `stop`, `status`, `imu cal [reload\|zero]` | IMU acquisition and sending, the calibration | |
| `ntp status` | The time synchronization's state | |
| `wifi connect`, `disconnect`, `scan`, `status` | Wi-Fi connection, disconnection, scan, state | |
| `wifi cred add`, `delete`, `list`, `auto_connect` | Stored credentials. `list` also prints the passphrases | |
| `ifconfig` | MAC address, connection state, IP address, gateway, mask | |
| `nina version`, `nina passthrough confirm` | The NINA-W102's firmware version and capabilities; restart into the passthrough mode | |
| `zperf tcp upload`, `download`, `download stop` | TCP throughput test (`iperf3` on the PC) | |
| `sensor get`, `attr_set`, `attr_get`, `stream` | Sensor values, attributes and stream (device name `lsm6dsox@6a`) | |
| `i2c ...`, `i2c_dma mode`, `stats` | I2C0 reads, writes and speed; the DMA reads switched and counted | |
| `reboot` | Restart | |
| `bootsel` | Restart into BOOTSEL (the `RPI-RP2` drive) | |

- Line editing, Tab completion, the history and Ctrl-C are those of the FreeRTOS build.
- A fatal error (HardFault, panic) leaves a record and restarts the board. The record is shown when a terminal
  next opens the port, by `fault` and in `dmesg`. Reading an address that does not exist with `devmem` is a fatal
  error (for example `devmem 30000000`).
- The KV store is in the last 8 KB of the flash, at the same place and in the same format as in the four OS builds.
  It stays when another build's firmware is written. Backup and restore: `script/kv_transfer.py` at the root
  (`backup --usb`, `restore --usb`).
- `wifi cred list` prints the passphrases.
- `imu start`, the time synchronization, the automatic connection about 4 s after the start and the use of `sensor`
  are as in the FreeRTOS build (the notes under "Console" in the [FreeRTOS build's README](../freertos/README.md)).
- Telnet (port 23) gives the same shell. One connection at a time, with no authentication or encryption. Nothing is
  sent on connection (Enter gives the prompt); echo and line editing are the client's.
- Reading and writing the NINA firmware: after `nina passthrough confirm` the board restarts with the USB port of the
  same name relayed to the NINA's UART. Use `esptool` on the PC as in "Reading and writing the NINA firmware" of the
  root [`README.md`](../README.md); setting the port to 300 bps and closing it starts the normal firmware again.
  `esptool` through the Embassy build has not been checked.

## Directories

| Place | Content |
|---|---|
| `app/usb-console/` | The firmware: `src/` (the start, the executors and interrupts, the idle wait, the console, the commands, the services), the linker scripts (`memory.x`, the list of the code in RAM `ram_code.x`), and the hot path's description for the checks after the link (`hot_path.txt`) |
| `crates/` | Libraries (drivers, the shell, the KV store, the RAM log, the IMU service's logic and so on), matching parts of `common/`, also tested on the host |
| `tools/` | Host tools (`elf2uf2`, `ram-check`) and the crates of the differential tests against the C of `common/` (`*-ref`) |
| `script/` | `build.sh`, `flash.sh`, `host_tests.sh`, `format.sh` |

The internals (the executors and the interrupt priorities, the drivers written here, the code in RAM, the
differences from the four OS builds) are described in [`design/embassy-port.md`](../design/embassy-port.md).
