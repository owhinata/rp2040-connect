# Pico SDK + Contiki-NG build

English | [日本語](README_ja.md)

The environment that builds the firmware for the Arduino Nano RP2040 Connect with the Raspberry Pi Pico
SDK and the Contiki-NG kernel. As `freertos/` and `threadx/`, it fetches what it needs under `contiki/`.

For now it has Contiki-NG's platform (the clock, the real-time timer, the interrupt switch, the idle wait,
two levels above the main loop), the USB shell with the generic commands and the RAM log, the key-value
store, the record of fatal errors, I2C0 (`i2c`, `i2c_dma`), the LSM6DSOX and the IMU acquisition (`imu`), the NINA-W102 and Wi-Fi (`nina`, `wifi`, `ifconfig`), the time synchronization (`ntp`), the MQTT transport, the sensor (`sensor`), `ps`, the Telnet shell and the TCP throughput test (`zperf`). How it is made is in
[`design/contiki-port.md`](../design/contiki-port.md).

| Item | Contents |
|---|---|
| Pico SDK | 2.3.1 (board `arduino_nano_rp2040_connect`) |
| Contiki-NG | release/v5.2, the kernel only (`os/contiki-main.c`, the processes and timers of `os/sys`; the network is turned off with the null parts) |
| Compiler | Arm GNU Toolchain 15.2.Rel1 (GCC 15.2) |

## Requirements

As for the [FreeRTOS build](../freertos/README.md) (a Linux PC, `git`, `python3`, `cmake`, `ninja`, `gcc`, ...),
and `uncrustify` for the formatting (on `PATH`; for example `sudo apt install uncrustify`).

## Setup

None. CMake fetches what is missing under `contiki/` when a build is configured: the Pico SDK and the Arm
GNU Toolchain (`contiki/pico-sdk.cmake`) and Contiki-NG (`contiki/contiki-ng.cmake`); `picotool` is fetched at
the first build. Each version is fixed in its file. What is fetched is not in Git. No environment variable is
needed.

## Build

```bash
cd contiki
cmake --preset usb-console
cmake --build --preset usb-console
```

The result is `contiki/build/usb-console/usb-console.uf2`; the build ends with the image's sizes and the UF2's
path. `cmake --workflow --preset usb-console` runs both steps. The presets are in `contiki/CMakePresets.json`.

- An option: `cmake --preset usb-console -DNAME=VALUE`. It stays in the build directory until `--fresh`.
- From nothing: remove `contiki/build/usb-console` first (or `cmake --preset usb-console --fresh`, then
  `cmake --build --preset usb-console --clean-first`).
- `cmake --build --preset usb-console -v` shows the commands.
- The image holds the day of the build (the Pico SDK's binary info). For an image that does not depend on it:
  `SOURCE_DATE_EPOCH=<seconds> cmake --build --preset usb-console`.
- Formatting (the list is `contiki/format.cmake`), in Contiki-NG's coding style (`uncrustify` with
  `tools/code-style/uncrustify.cfg` of the fetched Contiki-NG): `cmake --build --preset usb-console --target format-check`
  names the files that differ, `--target format` rewrites them. Without a build directory:
  `cmake -DFORMAT=check -P contiki/format.cmake` (and without `-DFORMAT=check` to rewrite); Contiki-NG must have
  been fetched (`cmake -P contiki/contiki-ng.cmake`).

## Host tests

```bash
cd contiki
cmake --workflow --preset host-tests
```

The preset `host-tests` configures `contiki/build/host-tests` with the host's `cc` (no Pico SDK, no Arm
toolchain), builds the test programs and runs them with `ctest` (the three steps one by one:
`cmake --preset host-tests`, `cmake --build --preset host-tests`, `ctest --preset host-tests`; `-V` shows the
tests' output, `-R NAME` runs some). The tests are in `contiki/tests/host_tests.cmake`. They build Contiki-NG's kernel and the platform (the clock, the wake-up of the event timers, the idle wait,
the real-time timer, the levels with their timers and lock), the key-value store (reading and writing an area that another OS's firmware left)
and the shell (the USB session, the commands, the commands that wait, the part of the Zephyr
compatibility layer it uses, this build's part of the record of fatal errors, `imu`), Wi-Fi (the FreeRTOS build's inputs and outputs on a fake module), I2C0 (the same register accesses as the C driver on a
simulated chip) the LSM6DSOX (the same bus traffic as the C driver on a simulated chip) and the NINA-W102 (the same SPI traffic as the C driver on a
simulated module; the board's DMA and line interrupts), the sockets, the time synchronization, the MQTT
transport, Telnet and `zperf` (the same calls and traffic as the C on a simulated module, network and clients; in the shell's test,
`imu start`, `imu stop`, `ntp status` and `date` with a fake broker and NTP server) with the host's `cc`, on
fakes of the Pico SDK and the flash, and run them (about 15 s). No board is needed.

## Flashing

```bash
cd contiki
cmake --build --preset usb-console --target flash
```

The target builds the UF2 first and runs `script/flash_uf2.sh --target contiki` with it (shared with the other
builds; run by hand it also takes `--wait SEC`, `--dry-run` and another UF2). If an `RPI-RP2` drive is present, it copies the
UF2 to it; otherwise it sends `bootsel` to the USB shell of the running firmware and waits for the drive (not
when another program has the console open). After the copy it prints the USB console's path
(`/dev/serial/by-id/usb-*Contiki-NG_USB_Console*`).

**Before flashing**: the firmware of the other OSes is overwritten. The last 8 KB of the flash (the key-value
store, shared with the other builds) is not.

## Console

The USB CDC ACM port is the console. When a terminal opens it, the prompt `contiki:~$ ` appears. The same shell is on Telnet (port 23).

| Command | Description |
|---|---|
| `help` | List the commands |
| `version` | Versions of Contiki-NG, the Pico SDK and the compiler |
| `id` | The board's unique ID (16 hexadecimal digits) |
| `uptime` | Time since the start and the number of ticks |
| `sleep <ms>` | Sleep for ms milliseconds |
| `date` | Date and time (UTC, in the format of the NuttX build; counts from 1970 until the time is synchronized) |
| `devmem <address> [<width> [<value>]]` | Read or write memory. Address and value in hexadecimal, width 8, 16 or 32 bits (default 32). A value writes |
| `dmesg` | The RAM log (4 KB; kept across restarts) |
| `free` | Use of `malloc()`, how much more it could take, and the stack's size and the most it has used |
| `kv set <key> <value>`, `kv sethex <key> <hex>`, `kv get <key>`, `kv delete <key>` | Read and write the key-value store (settings and calibration). `get` prints hexadecimal |
| `kv wipe confirm` | Erase the whole key-value area (the Wi-Fi credentials too) |
| `i2c_dma mode [on\|off]`, `i2c_dma stats` | Switch or show the DMA reads of I2C0; show their counters |
| `i2c read_byte i2c@40044000 6a 0f`, `i2c read`, `i2c write_byte`, `i2c scan`, `i2c speed i2c@40044000 <1-3>` and the rest | Zephyr's `i2c` command. `speed` changes the speed of the sensor's bus (1 = 100 kHz, 2 = 400 kHz, 3 = 1 MHz) |
| `wifi scan`, `wifi connect -s <SSID> -k 1 -p <passphrase>` (`-k 0` for no key), `wifi disconnect`, `wifi status` | Scan, connect, disconnect and show the state of Wi-Fi (the syntax and output of Zephyr's `wifi` command) |
| `wifi cred add -s <SSID> -k 1 -p <passphrase>`, `wifi cred delete <SSID>`, `wifi cred list`, `wifi cred auto_connect` | Store, delete and list Wi-Fi credentials in the key-value store (`list` shows the passphrase too), connect with them. With one stored, the board connects 4 seconds after the start and again after a loss |
| `ifconfig [wlan0]` | The interface's MAC address, state, IPv4 address, default router and netmask |
| `nina version` | The NINA-W102's firmware version and capability bits |
| `nina passthrough confirm` | Restart into the NINA passthrough (USB serial <-> the NINA's UART, for reading and writing the NINA's firmware with `esptool`). Leave it by closing the port at 300 bps, or with RESET |
| `sensor get <device> [channel...]`, `sensor attr_set`, `sensor attr_get`, `sensor stream` | Read and set the sensor's values and attributes, and print its stream (the syntax and output of the FreeRTOS build). The device is `lsm6dsox@6a` |
| `ps` | The levels' tasks and the main loop's processes (state, level, share of the CPU time since the previous `ps`), `IDLE`, the free stack (the `(stack)` row) and the CPU load since the previous `ps`. Type it at the start and at the end of the interval of interest |
| `imu start`, `imu stop`, `imu status`, `imu cal [reload\|zero]` | Start and stop the IMU acquisition, show its counters, show and reload the calibration (as in the Zephyr build) |
| `ntp status` | The state of the time synchronization (the output of the Zephyr build) |
| `zperf tcp upload <IP> [port] [seconds] [size]`, `zperf tcp download [port]`, `zperf tcp download stop` | TCP throughput test. On the PC: `iperf3 -s` / `iperf3 -c <board>`. No UDP |
| `fault` | The record of the fatal error that ended the last run |
| `reboot` | Restart |
| `bootsel` | Restart into BOOTSEL (the `RPI-RP2` drive) |

- Line editing, Tab completion and the history work as in the other builds' shell (Left and Right, Home and
  End, Delete, the up and down arrows, Tab, Ctrl-A, Ctrl-E, Ctrl-K, Ctrl-U, Ctrl-W and the like). Ctrl-C
  drops the line; typed while a command runs (`sleep`, `i2c`, `imu start`), it acts after the command, as in the FreeRTOS build.
  `wifi` typed in two sessions at once runs in one after the other.
- A fatal error (HardFault, `panic()`, an assertion, a stack overflow) leaves a record and restarts the
  board by itself. The record is shown when a terminal connects next, by `fault` and in `dmesg`. Its "In
  task" is the Contiki-NG process that was running (`main` outside the processes). A stack overflow is
  found by a check of the stack's bottom each time the board goes idle.
- The key-value store is in the last 8 KiB of the flash, in the format of the other builds, so it survives
  a change of build, and the values the other builds stored (calibration, `imu.port` and so on) are read as
  they are. If the area holds other data, `kv` fails with `-138` and `dmesg` says what to do;
  `kv wipe confirm` erases it.
- `imu start` reads the settings of the key-value store as the other builds (`imu.host`, `imu.port`,
  `imu.device`, `imu.odr`, `imu.watermark`), acquires at 6667 Hz and sends over MQTT to `imu.host` (the
  default gateway if not set), port `imu.port`. Topics and messages are those of the other builds, so
  `imu-host` on the PC receives them as they are. Without a receiver it waits about 3 s, then only acquires
  and counts the batches as dropped.
- Once Wi-Fi is connected, the board asks the NTP server of the default gateway (the PC, UDP port 123) every
  2 seconds and sets its time.
- After the start, set the sampling frequency before `sensor get` (for example
  `sensor attr_set lsm6dsox@6a accel_xyz sampling_frequency 104 gyro_xyz sampling_frequency 104`). The stream
  is `sensor stream lsm6dsox@6a on fifo_wm incl` and `off`. While it runs, another `on` is refused
  (`A stream is already running`). While the board measures (`imu start`) the reads of `sensor` are refused (-16).
- Reading and writing the NINA's firmware: after `nina passthrough confirm`, use `esptool` on the PC with this
  board's serial port, as with the FreeRTOS build.
- The same shell is on Telnet (port 23): one connection at a time, no authentication, no encryption.
  Nothing is shown on connecting (Enter gives the prompt). Echo and line editing are the client's. A second
  connection is closed at once. As in the other builds, a command that runs when the client disconnects runs
  to its end, and the next connection's lines run after it.

## Directories

| Path | Contents |
|---|---|
| `app/usb-console/` | The application: the build (`CMakeLists.txt`), Contiki-NG's application settings (`project-conf.h`), the USB console's process and the table of commands (`src/`) |
| `lib/compat/` | The part of the Zephyr compatibility layer (`common/compat`) the build uses, with the primitives for an OS without threads and the Contiki-NG part of the record of fatal errors |
| `lib/shell/` | The shell's sessions, the commands that wait (protothreads) and this build's `sleep` and `free` |
| `lib/fair-mutex/` | The first-come lock across the levels |
| `lib/i2c-dw/` | I2C0 (a protothread port of the shared core) and the `i2c` command |
| `lib/lsm6dso/` | The LSM6DSOX (the shared core with protothreads for what waits) |
| `lib/nina/` | The NINA-W102 (a protothread port of the shared core, SPI1's DMA and the lines' interrupts) and the `nina` command |
| `lib/wifi/` | Wi-Fi (the interface, the events, the requests, the connection with the stored credentials, the automatic connection) and the `wifi` command |
| `lib/sock/` | The NINA's sockets (a protothread port of the shared socket offload) |
| `lib/time-sync/` | The time synchronization (a task of the middle level) |
| `lib/mqtt/` | The MQTT transport (a task of the middle level) |
| `lib/imu/` | The IMU acquisition (a task of the upper level) and the `imu` command |
| `lib/sensor/` | The sensor API and the `sensor` command (its stream is a task of the upper level and a process of the main loop) |
| `lib/telnet/` | The Telnet shell (a task of the middle level and a process of the main loop) |
| `lib/zperf/` | The iperf3's client and server (protothreads) and the `zperf` command |
| `platform/` | What runs Contiki-NG on the RP2040 with the Pico SDK: the kernel's build (`contiki_ng.cmake`), the configuration (`contiki-conf.h`), the start's stages and the idle wait, the interrupts' priorities, the levels (interrupt executors) and their timers, the clock, the real-time timer, the interrupt switch, the watchdog |
| `contiki-ng.cmake` | Fetches Contiki-NG (version and hash) and applies the patches of `patches/contiki-ng/` |
| `pico-sdk.cmake` | Fetches the Pico SDK and the Arm GNU Toolchain (versions and hashes) |
| `patches/contiki-ng/` | The local patches of Contiki-NG (the hooks around a process's call, for `ps`) |
| `tests/` | The host tests (`host_tests.cmake`) and the Pico SDK's fakes |
| `CMakeLists.txt`, `CMakePresets.json` | The top of the build (the Pico SDK, then `app/APP`; or the host tests) and its presets |
| `format.cmake` | The sources the targets `format` and `format-check` cover |
