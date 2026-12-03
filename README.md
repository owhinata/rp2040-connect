# rp2040-connect

English | [日本語](README_ja.md)

A Zephyr workspace for the Arduino Nano RP2040 Connect (RP2040, NINA-W102, LSM6DSOX).
The main application, `zephyr/app/usb-console`, reads accelerometer and gyroscope data at 6667 Hz as
raw values, adds the PC's time, and sends it over Wi-Fi with MQTT.

- The IMU FIFO is read over I2C (with DMA) and batched with numbers that make loss detectable.
- Acquisition continues when Wi-Fi drops; what cannot be sent is discarded and counted.
- The board synchronizes with an NTP server on the PC and puts the PC's time (Unix time in
  microseconds) on every batch.
- It is operated from a shell over USB or Telnet.

See the [IMU RAW and MQTT design](design/imu-raw-mqtt-design.md) for the details and
the READMEs of the drivers ([LSM6DSO](common/drivers/lsm6dso/README.md), [I2C](common/drivers/i2c_dw/README.md),
[NINA](common/drivers/nina/README.md)). The same firmware also has a NuttX build (`nuttx/`), a Pico SDK + FreeRTOS build (`freertos/`), a
Pico SDK + ThreadX build (`threadx/`) the Embassy build (`embassy/`), rewritten in Rust and built on Embassy, and a Pico SDK + Contiki-NG build (`contiki/`),
on an event-driven OS ("The four OS
builds, the Embassy build and `common/`" below).

This is experimental. Measurements are started and stopped by hand from the shell, and the
only software on the PC side is a receiver script for verification. The design document lists
what has and has not been verified.

## Setup

These steps are for Ubuntu 24.04. Install the packages needed for the build first.

```bash
sudo apt update
sudo apt install --no-install-recommends \
  git cmake ninja-build gperf ccache dfu-util device-tree-compiler \
  wget python3-dev python3-venv python3-tk xz-utils file make gcc \
  gcc-multilib g++-multilib libsdl2-dev libmagic1
```

Leave out `gcc-multilib` and `g++-multilib` on AArch64. For other systems see the
[Zephyr getting started guide](https://docs.zephyrproject.org/latest/develop/getting_started/).

The Zephyr workspace is under `zephyr/`; run the commands below there. First source the
setup script.

```bash
cd zephyr
source script/setup.sh
```

It prepares, under `zephyr/`, `.venv`, the west workspace (Zephyr v4.5.0 and modules), Python packages and the
Zephyr SDK as needed, applies this repository's local patches to Zephyr and its modules
(`zephyr/manifest/zephyr/patches.yml`), and sets `ZEPHYR_SDK_INSTALL_DIR` and a `west` alias in the
current shell. Source it again in every new terminal. "Local patches of Zephyr" in the
[notes on the Zephyr port](design/zephyr-port.md#local-patches-of-zephyr) describes the patches and how to take them back.

## Build and flash

```bash
west build -b arduino_nano_connect app/usb-console -d build/usb-console
./script/flash.sh            # write build/usb-console/zephyr/zephyr.uf2 (--build: build first)
```

There is one configuration, `zephyr/app/usb-console/prj.conf`. `memcpy` and `memset` use the boot ROM's
routines (`CONFIG_RP2040_ROM_MEM_OPS`), integer division the hardware divider (`CONFIG_RP2040_PICO_DIVIDER`),
and `CONFIG_NINA_PASSTHROUGH` adds `nina passthrough confirm` (all on by default).

The UF2 goes in through the bootloader mode (BOOTSEL), in which a USB drive named `RPI-RP2` appears.
`flash.sh` (shared with the NuttX, FreeRTOS, ThreadX, Embassy and Contiki-NG builds: `script/flash_uf2.sh`) copies the UF2 to that
drive. Without the drive, it sends `bootsel` to the USB shell of whichever of the four OS builds, the Embassy build and the Contiki-NG build is
running (not when the console is open in another program), waits for the drive and its mount, and
after the copy prints the new USB console. When no shell answers, it shows how to enter BOOTSEL by
hand and waits: press RESET twice quickly, or, if that does not do it either, press RESET while `REC`
and `GND` are joined with a jumper wire, and remove the wire once the drive appears. `--dry-run`
only shows what it would do.

`zephyr/app/blink` is a minimal sample that toggles `led0` every 500 ms.

```bash
west build -b arduino_nano_connect app/blink -d build/blink
```

The NINA-W102 is expected to run Arduino NINA firmware 3.0.2 with this repository's patches (0001 to
0007). The driver also works, without those additions, with a firmware that lacks what 0003 to 0007 add (a scan that
keeps the connection, socket events, and so on). See [firmware/nina-fw](firmware/nina-fw/README.md) for
the build and cautions. The first line of `nina version` is the version, the second
(`NINA capabilities: 0x... (in use 0x...)`) the module's capability bits and those in use.

### Reading and writing the NINA firmware

`nina passthrough confirm` restarts the board with its USB serial port relayed to the NINA's UART (all
four OS builds and the Embassy build; the RP2040's firmware and KV store stay; esptool through the Embassy build has
not been checked). esptool on the PC then reads and writes the module (run the example from the repository root).
esptool 5.3.0 gets no answer with `--before no-reset`, so give it a configuration file that leaves RTS set:

```bash
printf '[esptool]\ncustom_reset_sequence = R0|D1|W0.2|R1|W0.6\n' > esptool.cfg
export ESPTOOL_CFGFILE=$PWD/esptool.cfg
esptool --port <port> --baud 921600 --before default-reset --after no-reset \
  read-flash 0 0x200000 firmware/nina-fw/images/backup.bin      # back up (about 26 s)
esptool --port <port> --baud 921600 --before default-reset --after no-reset \
  write-flash 0 firmware/nina-fw/source/NINA_W102.bin           # write (about 20 s)
stty -F <port> 300                                               # leave the passthrough
```

Setting the port to 300 bps and closing it, or RESET, starts the normal firmware again. A backup may hold
credentials; keep it private (`firmware/nina-fw/images/` is not tracked by Git). The Arduino
SerialNINAPassthrough sketch is not needed.

## Usage

### 1. Connect to the shell

Open a terminal on the USB serial port (CDC ACM) and press Enter for a prompt.

```bash
minicom -D /dev/ttyACM0
```

The device name varies; `/dev/serial/by-id/` shows it.

### 2. Connect to Wi-Fi

WPA2-PSK on 2.4 GHz is supported. With stored credentials the board connects at boot and after
an unexpected disconnection.

```text
wifi cred add -s "SSID" -k 1 -p "passphrase"
wifi cred auto_connect
wifi status
net iface
```

- The passphrase is echoed to the terminal, and `wifi cred list` prints it too.
- `wifi connect` only connects; it does not store the settings.
- After `wifi disconnect` the board stays disconnected until the next boot or manual connect.
- `wifi scan` keeps the connection when the NINA firmware has patch 0004. Without it, the scan
  interrupts the connection and reconnects with the stored settings afterwards.

`script/wifi_ap.sh` turns a Wi-Fi adapter on the PC into a temporary access point.

```bash
./script/wifi_ap.sh ap <USB-interface> --ssid rp2040-test --channel 6
./script/wifi_ap.sh station <USB-interface>
```

### 3. Run an NTP server on the PC

By default the board queries the default gateway, the PC providing the access point above,
with NTP every 2 seconds. Install chrony on the PC and allow queries from the access point's
subnet.

```bash
sudo apt install chrony
sudo tee /etc/chrony/conf.d/rp2040-ap.conf >/dev/null <<'CONF'
allow 10.42.0.0/24
local stratum 10
CONF
sudo systemctl restart chrony
```

Open UDP port 123 if a firewall such as ufw is active. `ntp status` shows the board's side.

### 4. Receive on the PC

The PC-side tools are in `host/`. See [`host/README.md`](host/README.md) for installation
and for recording (`record`) and calibration (`calib`). The desktop application that converts
the received data to physical units and shows the attitude is in
[`host/ImuStudio/`](host/ImuStudio/README.md).

`imu-host check` is a receiver for verification. It accepts one MQTT client directly, checks
the format, sequence numbers, sample numbers and times of the RAW batches, and prints a
summary as JSON when it ends. It is not a general MQTT broker and stores nothing.

```bash
host/.venv/bin/imu-host check --port 1883
```

Ctrl-C ends it and prints the result. `--drop-at`, `--stall-at` and `--rcvbuf` reproduce a
stopped or congested receiver.

### 5. Start a measurement

```text
imu start
imu status
imu stop
```

`imu start` takes no arguments. It sets the sensor to 6667 Hz and FIFO watermark 128 (the I2C bus
runs at 1 MHz from the start), and streams until stopped.

- **No MQTT server running**: acquisition starts, and batches are discarded and counted until
  the connection is made. Delivery starts from that point.
- **No NTP synchronization**: batches are sent with their PC time marked invalid. They still
  carry the sensor tick.
- **No Wi-Fi**: acquisition starts alone, and sending begins once Wi-Fi and MQTT are up.

Settings come from the key-value store. All are optional. A missing `imu.port`, `imu.odr` or `imu.watermark`, or one that is not a number in its range (1–65535, 1–6667, 1–256), uses the default.

| Key | Meaning | Default |
|---|---|---|
| `imu.host` | IPv4 address of the MQTT server | the default gateway |
| `imu.port` | Port of the MQTT server | `1883` |
| `imu.device` | Name used in the topic `imu/<device>/raw` | `rp2040` |
| `imu.odr` | Output data rate of both sensors in Hz | `6667` |
| `imu.watermark` | FIFO watermark in words | `128` |

```text
kv set imu.port 18830
kv delete imu.port
```

A session ID is assigned at every start from the chip's unique ID and a stored counter.

## Shell commands

| Command | Purpose |
|---|---|
| `imu start` / `stop` / `status` | Start and stop a measurement, show counters and errors |
| `imu cal` / `imu cal reload` / `imu cal zero` | Show the conversion `sensor get` / `stream` use; read the KV store again; take the gyro bias at rest |
| `ntp status` | State of the synchronization with PC time |
| `wifi ...`, `net ...` | Wi-Fi and IP (Zephyr) |
| `nina version` | NINA firmware version and capability bits |
| `nina passthrough confirm` | Restart with the USB serial port relayed to the NINA's UART (for esptool) |
| `bootsel` | Restart into BOOTSEL (`RPI-RP2`) |
| `kv set` / `sethex` / `get` / `delete` / `wipe confirm` | Key-value store (`wipe confirm` erases the whole area, the Wi-Fi credentials too) |
| `sensor ...` | One-shot reads, streaming and attributes (Zephyr, extended) |
| `i2c_dma mode` / `stats` | DMA for I2C reads: switch and counters |
| `zperf ...` | Throughput test with iperf3 (Zephyr, see below) |
| `dmesg` | Show the log kept in RAM |
| `kernel ps`, `kernel reboot` | Thread CPU and stack use, reboot |
| `gpio ...`, `i2c ...`, `log ...` | Zephyr |

### `imu status`

One item per line, grouped by category. Every item under `errors` and `fifo`, and the items
from `unix_unavailable` to `tick_out_of_range` under `time`, stay at 0 when all is well.

| Category | What to look at |
|---|---|
| top | `state`, the session, `epoch` (advances by one per loss of unknown size), `cpu_active` |
| `acquired` | Samples and batches acquired, counted whether or not they could be sent |
| `errors` | Why the stream ended; a non-zero value means the measurement is over |
| `fifo` | FIFO overruns, I2C errors, number of automatic restarts |
| `time` | Whether PC time is available, batches left without time, deviations from the timestamp layout |
| `mqtt` | Server, connection state, batches sent and discarded, peak queue use |

`state` is `idle` (no measurement yet), `starting` (just started, before the first summary),
`running` or `stopped`. While it is `starting`, the items below still show the previous run.

### Applying a calibration

The physical values (m/s², rad/s) that `sensor get` and `sensor stream` print can use a
calibration kept in the KV store. Compute it on the PC with `imu-host calib` and write it with
`imu-host write` ([`host/README.md`](host/README.md)). **It is not applied to the RAW data
sent over MQTT.**

```text
imu cal
conversion:
  accel: calibrated (244 ug/LSB, key imu.cal.accel.244)
  gyro:  calibrated (70000 udps/LSB, key imu.cal.gyro.70000)
  gyro bias: 7.65 -4.25 -0.81 LSB (tracked at rest, 14 updates, 0 rejected)
```

A calibration is stored under a key per sensor and sensitivity, and is used only while a key
for the current sensitivity exists. Otherwise, for example after changing a range, the nominal
sensitivity is used (`nominal`). After changing the keys with `kv`, run `imu cal reload`; the
keys are also read at boot.

**The gyro bias** changes a little at every power-up, so it is taken again from data recorded
at rest.

- During an `imu start` measurement and during `sensor stream` it is updated automatically
  each time the board has rested for about a second. It is not updated while moving.
- While no measurement is running, `imu cal zero` takes it on request. Put the board down and
  run it; both sensors run at 104 Hz for one to three seconds and then go back to the rate they
  had (off, if they were off). It cannot be used during a measurement, which updates the bias
  itself.
- The value is kept in RAM only. A reboot, `imu cal reload` or a range change returns to the
  bias of the stored calibration.
- A value more than 1 dps from the stored one is not used and counted as `rejected`, because
  turning slowly about the gravity axis cannot be told from rest.

### Sensor attributes

The FIFO settings are available through `sensor attr_set` and `attr_get`. Both apply at the
next stream start and cannot be changed while a stream runs. `imu start` overrides the
watermark with the value from the key-value store (default 128).

```text
sensor attr_set lsm6dsox all fifo_watermark 128
sensor attr_set lsm6dsox all fifo_timestamp_decimation 8
```

`fifo_timestamp_decimation` is the interval between timestamps in the FIFO: 0 (none), 1, 8 or
32, with 8 as the default. With 0 the batches carry no time.

### Throughput test (zperf)

Zephyr's `zperf` is enabled with the iperf3 protocol; use `iperf3` on the PC.

Board to PC (sending): run `iperf3 -s -p 5201` on the PC first. The arguments are the
destination, port, seconds, size of one send and, for UDP, the rate.

```text
zperf tcp upload <PC IPv4 address> 5201 30 1024
zperf udp upload <PC IPv4 address> 5201 30 500 500K
```

PC to board (receiving): start the server on the board, then run
`iperf3 -c <board IPv4 address> -p 5201 -t 30` on the PC.

```text
zperf tcp download 5201
zperf tcp download stop
```

UDP sending at the requested 500 kbit/s had no loss (2026-11-12, 30 s, one run). The TCP rates are
in the last section, "Performance of the four OS builds and the Embassy build". Both were taken with IMU streaming stopped and
depend on the radio environment.

### Shell over Wi-Fi

Once Wi-Fi is connected a Telnet shell is available on TCP port 23, for one client at a time.
It has no authentication or encryption and anyone who can reach it gets the full shell, so use
it on trusted networks only.

### Key-value store

Stored with Zephyr Settings on NVS. Keys are 1 to 32 characters of letters, digits, `_`, `-`
and `.`; values are 1 to 128 bytes. `set` stores text, `sethex` stores bytes given in hex, and
`get` prints hex. Keys starting with `sys.` are reserved. Data is not encrypted. Wi-Fi
credentials share the same 8 KiB area.

### Log

The log is kept in a 4 KiB ring buffer in RAM and shown with `dmesg`. It survives a normal
reset but not a power cycle. Each line starts with the time since the start, `[HH:MM:SS.uuuuuu]`.

On a fatal error (an exception, the stack sentinel and the like) the firmware logs the error report and
then reboots by itself (`CONFIG_RESET_ON_FATAL_ERROR=y`). The report can be read with `dmesg` after the
reboot.

## Tests

```bash
zephyr/script/host_tests.sh
```

This runs, on the PC and without a board, the tests for FIFO word parsing, batches and
payloads, the send queue, time assignment, the NTP estimate, the driver's FIFO setup and stop
handling, and NINA SPI framing. The tests of the sources shared with the NuttX, FreeRTOS and ThreadX builds
and of the OS-independent parts of the Zephyr API compatibility layer, the shell's subcommand handling,
the RAM log's ring and the key-value store (`common/tests/run.sh`) run first.

The Embassy build's host tests are `embassy/script/host_tests.sh`: the Rust crates' tests and the tests that give the
same inputs to the C of `common/` and to the Rust and compare the results ([`embassy/README.md`](embassy/README.md)).
The Contiki-NG build's are `cmake --workflow --preset host-tests` in `contiki/` ([`contiki/README.md`](contiki/README.md)).

To check on hardware, follow the usage steps with the receiver running and look at its
summary (missing batches, valid and reversed times) and at the errors in `imu status`.

## Limitations

- No TLS. MQTT is unencrypted and unauthenticated.
- The build uses Zephyr's non-cryptographic test random generator.
- The board's estimate was verified to stay within a few milliseconds of PC time, but the
  delay inside the sensor has not been measured.
- Zephyr's kernel clock (`kernel uptime` and the like) loses about 480 ppm while streaming at
  6667 Hz. It is not used as a time reference.

## Repository layout

| Path | Content |
|---|---|
| `zephyr/app/usb-console/src/` | The Zephyr build's entry (`main()`, `kernel ps`, `bootsel`) |
| `zephyr/app/usb-console/tests/` | Host tests of the Zephyr build only |
| `zephyr/app/blink/` | LED blink sample |
| `zephyr/script/` | Setup, host tests |
| `zephyr/manifest/west.yml` | Versions of Zephyr and its modules |
| `zephyr/manifest/zephyr/` | Local patches of Zephyr and its modules |
| `common/` | Sources shared by the four OS builds, with their host tests (layout in section 9.1 of the [design](design/imu-raw-mqtt-design.md)); the Embassy build does not compile them and reads them as its reference |
| `nuttx/` | The NuttX build |
| `freertos/` | The Pico SDK + FreeRTOS build |
| `threadx/` | The Pico SDK + ThreadX build |
| `embassy/` | The Embassy build (Rust) |
| `contiki/` | The Pico SDK + Contiki-NG build |
| `openmv/` | Build environment for the OpenMV MicroPython firmware ([`openmv/README.md`](openmv/README.md)) |
| `design/` | Design and investigation notes |
| `firmware/nina-fw/` | Fixes and build for the NINA firmware |
| `host/` | PC-side tools and the display application `ImuStudio` |
| `script/` | Temporary access point on the PC, backup and restore of the key-value store, the UF2 writing shared by the four OS builds, the Embassy build and the Contiki-NG build |

## The four OS builds, the Embassy build and `common/`

The same firmware comes in four builds: Zephyr (`zephyr/`), NuttX (`nuttx/`, NuttX 13.1.0), Pico SDK + FreeRTOS
(`freertos/`, Pico SDK 2.3.1 and the FreeRTOS kernel V11.3.3) and Pico SDK + ThreadX (`threadx/`, Pico SDK 2.3.1 and the
ThreadX 6.5.2 kernel). Most sources are the same files in `common/`; the NuttX, FreeRTOS and ThreadX builds compile them on a compatibility layer that reproduces Zephyr's API under Zephyr's names. Acquisition, MQTT
delivery, time synchronization, the key-value store (same place and format, so it stays when you switch builds),
calibration, Wi-Fi and the Telnet shell behave the same, and the commands of this project (`imu`, `kv`, `ntp`, `nina`,
`dmesg`, `i2c_dma`, `sensor`, `wifi cred`) have the same syntax and output in the four builds.

The Embassy build (`embassy/`) is the same firmware rewritten in Rust and built on Embassy (the executors that run
Rust's async tasks, and the RP2040's drivers, embassy-rp 0.10.0). It does not use the C of `common/`; with `common/` as
its reference, it has the same behaviour as above, the same commands (the FreeRTOS build's 23) with the same syntax and
output, and the KV store at the same place in the same format. Host tests that give the same inputs to the C of
`common/` and to the Rust and compare the results check that they are the same. Its internals are described in
[`design/embassy-port.md`](design/embassy-port.md).

The Contiki-NG build (`contiki/`) is the same firmware built on Pico SDK 2.3.1 and Contiki-NG release/v5.2. Contiki-NG is
an event-driven OS without threads, with one stack. What waits is written again inside `contiki/` as protothreads
(functions that remember where they wait and come back there), and the parts of `common/` that do not wait (the drivers'
cores, the KV store, the line editing, the commands that do not wait and so on) are compiled unchanged. The behaviour
above, the commands (the FreeRTOS build's 23) with their syntax and output, and the place and format of the KV store are
the same. Its internals are described in [`design/contiki-port.md`](design/contiki-port.md).

| Build | Usage | What differs for the user |
|---|---|---|
| Zephyr | this README | The other commands are Zephyr's standard ones (`wifi`, `net`, `kernel`, `zperf` and so on) |
| NuttX | [`nuttx/README.md`](nuttx/README.md) | The other commands are NuttX's standard ones (`wapi`, `ifconfig`, `iperf`, `ps`, `reboot` and so on) |
| FreeRTOS | [`freertos/README.md`](freertos/README.md) | The other commands have short names (`version`, `reboot`, `ps`, `ifconfig` and so on); `zperf` is TCP only |
| ThreadX | [`threadx/README.md`](threadx/README.md) | The FreeRTOS build's commands; the priority numbers and the rows of `ps` differ slightly |
| Embassy | [`embassy/README.md`](embassy/README.md) | The FreeRTOS build's commands; what `version`, `ps` (tasks and executor levels, not threads) and `free` (no heap) show differs |
| Contiki-NG | [`contiki/README.md`](contiki/README.md) | The FreeRTOS build's commands; what `version`, `ps` (tasks and processes, not threads) and `free` (one stack) show differs |

The PC tools work with every build, the Embassy and Contiki-NG builds included ("Board firmware" in [`host/README.md`](host/README.md)). Section 9.1 of the
[design](design/imu-raw-mqtt-design.md) describes the layout of `common/`, sections 9.2 to 9.5 the design differences of each
build. What a port to
another OS writes on its own side (the kernel part, the console, the log, the key-value flash, the start, and each
driver's binding) is listed in [The boundary between the shared code and an OS](design/os-boundary.md).

## Performance of the four OS builds and the Embassy build

Measured on the same board, PC, access point and receiver (`imu-host check`), flashing one firmware after the other. `cpu_active`
while sending was measured on all six on the same day (2026-12-03) in the same way: flash, wait for the Wi-Fi connection and the
time synchronization, `imu-host check`, `imu start`, 70 seconds, `imu stop`, then `cpu_active` of `imu status` (the share of the
time from start to stop; no `ps` in between). Two runs each (the first right after flashing, then one more); no run had missing
batches, a FIFO overrun or an error in `dmesg`. The other rows are from 2026-11-18 for the four OS builds (2026-11-24 for ThreadX)
and from 2026-12-01 for the Embassy build. The TCP rates were taken with IMU streaming stopped, for about 10 seconds, the board
sending 1024 bytes at a time. The NINA runs the firmware with patches 0001 to 0007 (0001 to 0006 when the TCP rates of the four
OS builds were taken).

| Item | Zephyr build | NuttX build | FreeRTOS build | ThreadX build | Embassy build | Contiki-NG build |
|---|---|---|---|---|---|---|
| `cpu_active` while sending (2026-12-03) | 13.7%, 13.7% | 15.5%, 15.5% | 11.9%, 11.9% | 10.8%, 10.8% | 9.2%, 9.2% | 9.7%, 9.7% |
| `cpu_active` at rest | not measured | not measured | 0.7% (30 seconds, 3 runs) | 0.5% (17 seconds, 1 run) | 0.4 to 0.5% (32 seconds, 3 runs) | not measured |
| TCP send (board to PC) | 3.36 and 3.47 Mbit/s (`zperf`) | 3.34 Mbit/s (`iperf`, 1 run) | 3.47 to 3.84 Mbit/s (`zperf`, 3 runs) | 3.62 Mbit/s (`zperf`, 1 run) | 3.44 to 3.59 Mbit/s (`zperf`, 3 runs) | 3.51 Mbit/s (`zperf`, 1 run) |
| TCP receive (PC to board) | 1.89 and 1.99 Mbit/s (`zperf`) | 1.22 Mbit/s (`iperf`, 1 run) | 2.41 to 2.52 Mbit/s (`zperf`, 3 runs) | 2.52 Mbit/s (`zperf`, 1 run) | 2.26 to 2.32 Mbit/s (`zperf`, 3 runs) | 2.43 Mbit/s (`zperf`, 1 run) |
| Image size (`.bin`, 2026-11-23) | 378,392 bytes | 287,224 bytes | 240,968 bytes | 248,580 bytes (2026-11-24) | 371,288 bytes (2026-12-01; the range written to the flash) | 261,964 bytes (2026-12-02) |

- The values while sending are from images that keep the run times for `ps`, in all six builds.
- The values while sending are from after the buffers of two copies (the sensor's bytes and the batches to send) were aligned
  so that both copies run by words. Before that the layout of the image decided whether they ran by bytes, which cost about
  0.9 points (the values of 2026-12-02 before it were 14.4%, 17.0%, 12.9%, 11.6%, 10.1% and 9.6%).
- The Contiki-NG build's TCP rates and image size are from the image of 2026-12-02 (the NINA with patches 0001 to 0007).
- The four OS builds' values while sending are from after the work per FIFO word was made lighter (the images of 2026-12-01
  measured 21.5%, 27.2 to 27.3%, 19.6% and 18.4%). The NuttX build's value is from after its hot kernel code was placed
  together in the flash.
- The TCP rates come from different commands (`zperf` in the Zephyr and FreeRTOS builds speaks the iperf 3
  protocol, `iperf` in the NuttX build the iperf 2 protocol), so they are a rough comparison.
- The image sizes of the four OS builds are from the images of 2026-11-23 (after the NINA's SPI transfers
  of 64 bytes or more went to DMA and the hot code went to RAM).
- Each OS's firmware keeps its hot code (the sensor reading and send paths: about 56 kB in the Zephyr build, 46 kB
  in the NuttX build, 49 kB in the FreeRTOS build and the same list in the ThreadX build) in RAM. The cache for code executed from flash (16 kB) then
  misses far less, and `cpu_active` went from 35.8% to 21.4% (Zephyr), from 36.1% to 23.8% (NuttX) and from 33.1%
  to 19.7% (FreeRTOS); the misses went from about 390,000 to about 5,000 a second in the Zephyr build and from
  about 340,000 to about 6,000 in the FreeRTOS build.
- With the DMA switched off, in the images before the code went to RAM, it was 44.1% (Zephyr), 47.4% (NuttX) and
  42.4% (FreeRTOS). With the images of 2026-11-18 (everything polled) it was 49.4%, 50.8% and 40.3%.
- `cpu_active` moves when only the layout of the image changes, with the same functions (by one or two points
  while the code was executed from flash, by about half a point now).
- The `cpu_active` of the FreeRTOS and ThreadX builds includes the time of the tick interrupt every 1 ms (the Zephyr, NuttX and
  Embassy builds have no such interrupt).
- With the images of 2026-11-14 (boot2 at clock divider 4, the C library's `memcpy`, `memset` and division,
  the NINA firmware with patches 0001 and 0002), the `cpu_active` while sending was 62.6 to 63.3% in the
  Zephyr build and 67.7 to 67.9% in the NuttX build.
- `sensor stream` ran without stopping up to 6667 Hz in the FreeRTOS, NuttX and ThreadX builds and up to 3333 Hz in the
  Zephyr build (the images of 2026-11-23, straight after a restart, watermark 32, USB console, one run of 30
  seconds each). When the output does not keep up, the batches grow (up to the whole FIFO); in the Zephyr build
  at 6667 Hz the FIFO overruns and the stream stops with `Read failed: -139`.

### RAM (2026-12-01)

Counted from the sections of each build's ELF, in bytes (the RAM is 270,336 bytes). The Embassy build is the image of 2026-12-01,
the four OS builds are those built on 2026-11-30.

| Item | Zephyr build | NuttX build | FreeRTOS build | ThreadX build | Embassy build | Contiki-NG build |
|---|---|---|---|---|---|---|
| Code in RAM | 56,136 | in `.data` | in `.data` | in `.data` | 96,572 | in `.data` |
| Initialized data (`.data` and the like) | 5,688 | 48,896 | 56,492 | 57,244 | 2,368 | 57,796 |
| Zero-initialized data (`.bss`) | 90,119 | 98,772 | 108,328 | 107,084 | 80,744 | 81,724 |
| Areas kept across a restart and the like | 52,672 (`noinit`, with the thread stacks) | 8,400 | 4,504 | 4,504 | 4,312 | 4,504 |
| Reserve of the interrupt and start-up stacks | included above | in `.bss` and others | 6,144 | 4,368 | 24,576 (the one stack) | 8,192 (one stack) |
| Minimum reserve of the heap | included above | all of the free RAM below | 2,048 | 2,048 | none | 2,048 |
| Free | 65,464 | 114,268 (the heap; thread stacks are taken from it) | 90,760 | 91,252 | 61,632 | 116,060 |

- The `.data` of the NuttX, FreeRTOS and ThreadX builds includes the code placed in RAM (about 46 to 49 kB).
- The free RAM of the FreeRTOS and ThreadX builds is what `malloc()` can still take.
- The Embassy build has no stack per thread. What a task keeps across a wait is in fixed areas inside `.bss` (23,776 bytes for
  13 tasks), and the depth of the calls shares one stack (24,576 bytes reserved; 4,932 bytes used at most after two streaming
  runs). The FreeRTOS build has 32,624 bytes of stacks for its 17 threads (with their TCBs) and 2,048 bytes of interrupt stack.
- The Contiki-NG build (the image of 2026-12-02) has no stack per thread either. What a protothread keeps across a wait is in
  `.bss`, and the depth of the calls shares one stack (8,192 bytes reserved; 1,568 bytes used at most after streaming, Telnet
  and `zperf`). Its `.data` includes the code placed in RAM; its free RAM is what `malloc()` can still take.
- The Embassy build places the code of the hot path in RAM by whole crates, which is why it has more code in RAM.

## License

The code written in this repository is under the MIT License (`LICENSE`). Files copied or derived from Zephyr, NuttX and
other upstream projects keep the upstream license (Apache-2.0 or BSD-3-Clause) and copyright lines. The
`SPDX-License-Identifier` line of each file says which; the license texts are in `LICENSES/`.
