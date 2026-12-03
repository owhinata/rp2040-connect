# Pico SDK + FreeRTOS build

English | [日本語](README_ja.md)

A build environment for firmware on the Raspberry Pi Pico SDK and the FreeRTOS kernel, for the Arduino
Nano RP2040 Connect. Like `zephyr/`, `nuttx/` and `openmv/`, it fetches what it needs under `freertos/`.

Like the Zephyr and NuttX builds, it reads the raw data of the LSM6DSOX at 6667 Hz and sends it to the PC
over MQTT on Wi-Fi. Most of the sources are in `common/`, shared by the four OS builds and the Embassy build.

| Item | Content |
|---|---|
| Pico SDK | 2.3.1 (board `arduino_nano_rp2040_connect`) |
| FreeRTOS kernel | V11.3.3 (the RP2040 port in `portable/ThirdParty/GCC/RP2040`, used on one core) |
| Compiler | Arm GNU Toolchain 15.2.Rel1 (GCC 15.2) |

## Requirements

- A Linux PC (x86_64). No sudo is needed.
- `git`, `python3` (with the `venv` module; `python3-venv` on Ubuntu), `cmake` (3.25 or later), `ninja`, `gcc`, `g++` (the Pico SDK builds `picotool` for the host)
- About 1.5 GB of free disk space (the toolchain takes 1.1 GB)

## What is fetched

There is no setup step. When a build is configured, CMake fetches what is missing under `freertos/`; with
everything in place no network is needed. No environment variable is needed either.

| Place | Content | Version |
|---|---|---|
| `freertos/pico-sdk` | The Raspberry Pi Pico SDK and, of its submodules, TinyUSB (for the USB console) | tag `2.3.1` (shallow clone) |
| `freertos/FreeRTOS-Kernel` | The FreeRTOS kernel | tag `V11.3.3` (shallow clone) |
| `freertos/toolchain/` | Arm GNU Toolchain (arm-none-eabi, for x86_64 Linux) | 15.2.Rel1 (SHA-256 checked) |
| `freertos/.venv` | A Python venv (`clang-format`, used for formatting; made by the targets `format` and `format-check`) | clang-format 18.1.3 (PyPI) |

The versions and hashes are pinned in `freertos/pico-sdk.cmake` (the Pico SDK, the toolchain, `clang-format`) and
`freertos/FreeRTOS-Kernel.cmake` (the kernel). What is fetched is not tracked by Git.

## Build

```bash
cd freertos
cmake --preset usb-console
cmake --build --preset usb-console
```

The result is `freertos/build/usb-console/usb-console.uf2`; the build ends with the image's sizes and the UF2's path.
`cmake --workflow --preset usb-console` runs both steps. The presets are in `freertos/CMakePresets.json`.

- An option: `cmake --preset usb-console -DNAME=VALUE`. It stays in the build directory until `--fresh`.
- From nothing: remove `freertos/build/usb-console` first (or `cmake --preset usb-console --fresh`, then
  `cmake --build --preset usb-console --clean-first`).
- `cmake --build --preset usb-console -v` shows the commands.
- The image holds the day of the build (the Pico SDK's binary info). For an image that does not depend on it:
  `SOURCE_DATE_EPOCH=<seconds> cmake --build --preset usb-console`.

At the first build the Pico SDK fetches the source of `picotool` from GitHub and builds it for the host
(the network is needed).

| Option | Default | Content |
|---|---|---|
| `-DI2C_DW_I2C1=ON` | OFF | Makes I2C1 available (SDA on GPIO18 = D6, SCL on GPIO19 = D7, internal pull-ups) with the same driver as I2C0. Not tried with a real device. |

## Host tests

```bash
cd freertos
cmake --workflow --preset host-tests
```

Runs the tests of the shared sources and of the parts of the FreeRTOS build on the host (about 1.5 minutes). No board is
needed. It configures `freertos/build/host-tests` with the host's `cc` (no Pico SDK, no Arm toolchain), builds the tests and
runs them with `ctest`, 4 at a time. `ctest --preset host-tests -V` shows the output, `-R NAME` runs some of them. The kernel
is fetched at the configuration when missing. Some tests use `python3`, `iperf3` and `host/.venv` and are reported as
skipped without them. The list is in [`design/freertos-port.md`](../design/freertos-port.md#host-tests).

## Flashing

```bash
cd freertos
cmake --build --preset usb-console --target flash
```

The target builds the UF2 first and runs `script/flash_uf2.sh --target freertos` with it.

1. If there is an `RPI-RP2` drive (an RP2040 in BOOTSEL), the UF2 is copied to it.
2. Otherwise, if the USB console of one of the builds (Zephyr, NuttX, FreeRTOS, ThreadX, Embassy) is there, the script
   sends it the `bootsel` command and waits for the drive. Nothing has to be done by hand (nothing is sent
   while another program has the console open).
3. If neither is there, or the shell does not answer, it explains how to enter BOOTSEL and waits for the drive.

`script/flash_uf2.sh --target freertos [--build] [--wait SEC] [--dry-run] [UF2]` run by hand takes the options
(`--dry-run` only prints what would be done). The script is shared with the other builds.

After the copy it prints the path of the USB console (`/dev/serial/by-id/usb-*FreeRTOS_USB_Console*`).

Entering BOOTSEL:

- With this firmware running: the `bootsel` command.
- With the Zephyr or NuttX build running: the `bootsel` command of its shell (the target `flash` sends it). With an image from before
  2026-11-18, press the RESET button twice quickly; if that does not work, connect REC to GND and press RESET.
- With the OpenMV build running: run `import machine; machine.bootloader()` in the REPL.

**Before flashing**: flashing replaces the firmware of the Zephyr, NuttX or OpenMV build. It does not
rewrite the last 8 KiB (the key-value store, shared with the Zephyr and NuttX builds).

## Console

The console is the USB CDC ACM port (UART0 is not used). Opening a terminal shows the prompt
`freertos:~$ `.

| Command | Content |
|---|---|
| `help` | List the commands |
| `version` | Versions of the FreeRTOS kernel, the Pico SDK and the compiler |
| `id` | The board's unique ID (16 hexadecimal digits) |
| `uptime` | Time since the start and the number of ticks |
| `sensor get <device> [channel...]`, `sensor attr_set`, `sensor attr_get`, `sensor stream` | Read and set the sensor's values and attributes, and print its stream (the syntax and output of the Zephyr build). The device is `lsm6dsox@6a` |
| `sleep <ms>` | Sleep for ms milliseconds |
| `date` | Date and time (UTC, in the format of the NuttX build; counts from 1970 until the time is synchronized) |
| `devmem <address> [<width> [<value>]]` | Read or write memory. Address and value in hexadecimal, width 8, 16 or 32 bits (default 32). A value writes |
| `ps` | The tasks (state, priority, least free stack, share of the CPU time since the previous `ps`), the free interrupt stack (the `(interrupts)` row) and the CPU load since the previous `ps`. Type it at the start and at the end of the interval of interest |
| `imu start`, `imu stop`, `imu status`, `imu cal [reload\|zero]` | Start and stop the IMU acquisition, show its counters, show and reload the calibration (as in the Zephyr build) |
| `wifi connect`, `wifi disconnect`, `wifi scan`, `wifi status` | Connect (`connect -s <SSID> -k 1 -p <passphrase>`; `-k 0` for an open network), disconnect, scan, and show the state of Wi-Fi: the part of the Zephyr build's `wifi` that works on this board |
| `wifi cred add`, `wifi cred delete`, `wifi cred list`, `wifi cred auto_connect` | Add, delete and list the stored credentials, and connect to a stored network. `list` shows the passphrases too |
| `zperf tcp upload <IP> [port] [seconds] [size]`, `zperf tcp download [port]`, `zperf tcp download stop` | TCP throughput test. On the PC: `iperf3 -s` / `iperf3 -c <board>`. No UDP |
| `ntp status` | The state of the time synchronization (the output of the Zephyr build) |
| `ifconfig` | MAC address, link state, IP address, gateway and mask (the format of the NuttX build) |
| `dmesg` | The RAM log (4 KB; kept across restarts) |
| `kv set <key> <value>`, `kv sethex <key> <hex>`, `kv get <key>`, `kv delete <key>` | Read and write the key-value store (settings and calibration). `get` prints hexadecimal |
| `kv wipe confirm` | Erase the whole key-value area (the Wi-Fi credentials too) |
| `nina version` | The firmware version of the NINA-W102 and its capabilities (second line; `in use` are those this firmware uses) |
| `nina passthrough confirm` | Restart into the NINA passthrough (USB serial <-> the NINA's UART, for reading and writing the NINA's firmware with `esptool`). Leave it by closing the port at 300 bps, or with RESET |
| `i2c_dma mode [on\|off]`, `i2c_dma stats` | Switch or show the DMA reads of I2C0; show their counters |
| `i2c read_byte i2c@40044000 6a 0f`, `i2c read`, `i2c write_byte`, `i2c speed i2c@40044000 <1-3>` and the rest | Zephyr's `i2c` command. `speed` changes the speed of the sensor's bus (1 = 100 kHz, 2 = 400 kHz, 3 = 1 MHz) |
| `fault` | The record of the fatal error that ended the last run |
| `free` | Use of `malloc()`, and how much more it could take |
| `reboot` | Restart |
| `bootsel` | Restart into BOOTSEL (the `RPI-RP2` drive) |

- Line editing and Tab completion on the USB shell work as in the Zephyr build's shell: Left and Right,
  Home and End, Delete, inserting and deleting inside the line, the up and down arrows (history), Tab
  (commands, subcommands, device names and so on), Ctrl-A, Ctrl-E, Ctrl-K, Ctrl-U, Ctrl-W and the like.
  Ctrl-C drops the line. The terminal is taken to be 80 columns wide. Quotes and `\` work as in the
  Zephyr build's shell too.
- A fatal error (HardFault, `panic()`, an assertion, a stack overflow) leaves a record
  and restarts the board by itself. The record is shown when a terminal connects next, by `fault` and in
  `dmesg`.
- The key-value store is in the last 8 KiB of the flash, in the format of the Zephyr and NuttX builds, so
  it survives a change of build. If the area holds other data, `kv` fails with `-138` and `dmesg` says
  what to do; `kv wipe confirm` erases it.
- `imu start` sends over MQTT to `imu.host` of the key-value store (the default gateway if not set), port
  `imu.port`. Topics and messages are those of the Zephyr and NuttX builds, so `imu-host` on the PC receives
  them as they are. Without a receiver it waits about 3 s, then only acquires and counts the batches as
  dropped.
- Once Wi-Fi is connected, the board asks the NTP server of the default gateway (the PC, UDP port 123) every
  2 s and keeps its time. Run chrony or similar on the PC.
- About 4 s after the start the board connects to a stored network by itself, and it reconnects when the
  connection is lost. After `wifi disconnect` it does not reconnect by itself until the next connection.
  The credentials are in the key-value store, shared with the Zephyr and NuttX builds.
- The same shell is on Telnet (port 23): one connection at a time, no authentication, no encryption.
  Nothing is shown on connecting (Enter gives the prompt). Echo and line editing are the client's. A second
  connection is closed at once.
- After the start, set the sampling frequency before `sensor get` (for example
  `sensor attr_set lsm6dsox@6a accel_xyz sampling_frequency 104 gyro_xyz sampling_frequency 104`). The stream
  is `sensor stream lsm6dsox@6a on fifo_wm incl` and `off`. While it runs, another `on` is refused
  (`A stream is already running`) and the stream goes on; stop it with `off` first. During a measurement
  (`imu start`) the reads of `sensor` are refused (-16).
- Reading an address that does not exist with `devmem` ends in a fatal error (for example
  `devmem 30000000`).

- `wifi scan` while connected keeps the connection (when the NINA's firmware supports it; the second line of
  `nina version` tells). During the scan the radio leaves the AP's channel, so traffic slows down.
- Reading and writing the NINA's firmware: after `nina passthrough confirm`, use `esptool` on the PC with this
  board's serial port. Give `esptool` a configuration file with the two lines `[esptool]` and
  `custom_reset_sequence = R0|D1|W0.2|R1|W0.6` through `ESPTOOL_CFGFILE`, and pass
  `--before default-reset --after no-reset` (for example `read-flash 0 0x200000 <file>`,
  `write-flash 0 NINA_W102.bin`). The passthrough writes nothing to the flash (the key-value store included).
  A file read from the NINA may contain Wi-Fi credentials: keep it private.

## Directories

| Place | Content |
|---|---|
| `app/usb-console/` | The FreeRTOS part of the application: the entry `main()` (`src/main.c`), the kernel configuration (`FreeRTOSConfig.h`) |
| `port/` | The kernel's build (`freertos_kernel.cmake`), the tick hook (`tick.c`), the run-time clock of `ps` (`run_time.[ch]`), and the FreeRTOS parts of the idle pass and the fatal errors (`idle_os.h`, `fault_os.c`) |
| `../common/compat/port/freertos/`, `../common/shell/kernel/port/freertos/` | The FreeRTOS part of the Zephyr compatibility layer (the kernel's basic operations, the priorities) and of the kernel commands (`ps` in `kernel_shell_pico_sdk_os.c`) |
| `port/pico_sdk/` of the parts of `../common/` | What the builds on the Pico SDK share: the USB serial console and the standard output, the KV flash, GPIO, the drivers' SPI, DMA and pins, and the cmake files that bring them into the build. The steps of the start that `main()` calls and the command table are in `../common/app/port/pico_sdk/`; the idle pass, the fatal errors and the interrupt stack in `../common/compat/port/pico_sdk/` |
| `../common/drivers/<driver>/port/freertos/` | The drivers' waits and locks |
| `tests/` | Host tests (listed in `host_tests.cmake`) |
| `format.cmake` | The sources the targets `format` and `format-check` cover |
| `CMakeLists.txt`, `CMakePresets.json` | The top of the build (the Pico SDK, then `app/APP`) and its presets |
| `pico-sdk.cmake`, `FreeRTOS-Kernel.cmake` | The versions and hashes of what the build fetches (the Pico SDK, the toolchain, `clang-format`; the kernel) |

The internals (the tasks, the differences from the Zephyr and NuttX builds) are in
[`design/freertos-port.md`](../design/freertos-port.md), the compatibility layer in [`common/compat/README.md`](../common/compat/README.md). The key-value store is saved and restored with `script/kv_transfer.py`
at the root (`backup --usb`, `restore --usb`).

Sources are formatted with `cmake --build --preset usb-console --target format` (`--target format-check` only checks;
without a build directory `cmake -DFORMAT=check -P freertos/format.cmake`).
