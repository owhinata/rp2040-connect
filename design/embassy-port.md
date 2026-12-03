# The Embassy port

English | [日本語](embassy-port-ja.md)

The firmware of this repository is built, as the same firmware, on four OSes, Zephyr, NuttX, Pico SDK + FreeRTOS and
Pico SDK + ThreadX (the Zephyr, NuttX, FreeRTOS and ThreadX builds; together "the RTOS builds" below), and, rewritten in
Rust, on Embassy (embassy-rs: the executors that run Rust's async tasks, and embassy-rp, the RP2040's drivers): the
Embassy build, `embassy/`. This document describes the Embassy build's internals. Its use is described in
[`embassy/README.md`](../embassy/README.md). The details are in the comments at the top of each file (the module
documentation), which also name the C files of `common/` that each one follows.

## Purpose and policy

The purpose is to compare performance (`cpu_active`, RAM, image size, losses) with the RTOS builds for the same
functions and the same behaviour on the buses. "The same functions" means the commands' syntax and output, the
constants, intervals and orders, the KV store's place and format, the MQTT topics and payloads, and that the PC's
`imu-host` and `script/kv_transfer.py` work unchanged (but for finding the USB name).

The policy the user decided:

- **Everything in Rust.** The C cores of `common/` are written with blocking waits, so they are not used through
  FFI. `common/` is a reference that is only read: the protocols, constants, intervals, orders and the commands'
  syntax and output are the same. Host differential tests check that they are the same as the C ("Differential
  tests" below).
- **embassy-rp and embassy-usb as they are for the RP2040's peripherals.** Only where the behaviour on the bus would
  differ from the RTOS builds (I2C, SPI transfers below 64 bytes, the passthrough mode's UART) is the driver written
  here, for the same transfers ("Drivers" below). embassy-rp is not patched.
- **Three executors** ("Executors and interrupt priorities" below).
- **Only rustup's toolchain and the crates' sources from crates.io are fetched.** No prebuilt binaries. The versions
  are pinned by `embassy/rust-toolchain.toml` (rustc 1.100.1) and `embassy/Cargo.lock`.

| Crate | Version | Features used |
|---|---|---|
| embassy-executor | 0.10.0 | `platform-cortex-m`, `executor-interrupt`, `trace` |
| embassy-rp | 0.10.0 | `rp2040`, `time-driver`, `critical-section-impl`, `boot2-w25q080`, `intrinsics`, `rom-func-cache` |
| embassy-time / embassy-sync / embassy-usb / embassy-futures | 0.5.1 / 0.8.0 / 0.6.0 / 0.1.2 | |
| rp-pac | 7.0.0 | `rp2040`, `rt` (the version embassy-rp uses) |
| cortex-m / cortex-m-rt | 0.7.10 / 0.7.7 | |
| portable-atomic | 1.15.0 | `critical-section` (the Cortex-M0+ has no compare-and-swap) |

The firmware is built in release: `opt-level = "s"` (as the RTOS builds' `-Os`), fat LTO, `codegen-units = 1`,
`panic = "abort"`, with the debug information kept in the ELF.

The Embassy build does not compile `common/`, so it is outside the boundary of [`os-boundary.md`](os-boundary.md)
(the compatibility layer, which provides Zephyr's API under Zephyr's names).

## Directories

| Place | Content |
|---|---|
| `embassy/Cargo.toml` | The workspace (`app/usb-console`, `crates/*`, `tools/*`), the dependencies' versions and the release profile. A plain `cargo build` builds the firmware |
| `embassy/.cargo/config.toml` | The target `thumbv6m-none-eabi` and the linker scripts (cortex-m-rt's `link.x`, embassy-rp's `link-rp.x`) |
| `embassy/app/usb-console/` | The firmware. `memory.x` (flash, RAM, the KV area, the stack, `ASSERT`s), `ram_code.x` (the list of the code in RAM), `hot_path.txt` (the hot path and the stack's levels for the checks after the link), `build.rs` (where the linker scripts are found, the versions of `version`), `src/` |
| `embassy/crates/` | Libraries. They match parts of `common/` as the table below shows, and are also tested on the host |
| `embassy/tools/` | Host tools (`elf2uf2`: ELF to UF2 and text, data and bss; `ram-check`: the checks after the link) and the differential tests' crates (`*-ref`) |
| `embassy/script/` | `build.sh`, `flash.sh` (`script/flash_uf2.sh --target embassy`), `host_tests.sh`, `format.sh` |

`embassy/build/` (cargo's output `build/target` and the results `build/usb-console/usb-console.{elf,uf2}`) is not
tracked by Git.

The main files of `src/` (`src/` is `embassy/app/usb-console/src/`):

| File | Content | The C it follows |
|---|---|---|
| `main.rs` | The start ("Start" below) and the start task | `common/app/port/pico_sdk/usb_console.c`, `common/app/app_main.c` |
| `irq.rs` | The interrupt priorities, the two interrupt executors, the shared `DMA_IRQ_1` | the Pico SDK's default priorities |
| `idle.rs` | The ordinary executor's loop, the idle wait and `cpu_load_get()` | `common/compat/port/pico_sdk/idle.c` |
| `ps_trace.rs` | The table of tasks for `ps` and the fatal error's record | `common/shell/kernel/port/freertos/kernel_shell_pico_sdk_os.c` |
| `ram_code.rs`, `stack.rs` | The copy of the code to RAM, the vector table, the stack's paint and high-water mark | `common/app/port/pico_sdk/ram_code.cmake`, `irq_stack.c` |
| `fault.rs`, `restart.rs` | The exit and record of a fatal error, restarts and BOOTSEL | `common/compat/port/pico_sdk/fault.c` |
| `usb.rs`, `console.rs`, `telnet.rs` | The USB CDC ACM device, the USB shell session, the Telnet shell | `pico_stdio_usb`, `shell_serial.c`, `shell_telnet.c` |
| `flash_kv.rs`, `kv_store.rs` | The KV area's flash operations and the shared store | `rp2040_flash_kv.c`, `common/services/kv` |
| `lsm6dsox.rs`, `lsm6dso_sensor/` | The board's LSM6DSOX (I2C0 and INT1), the sensor API and `sensor stream` | `common/drivers/lsm6dso/port/` |
| `imu/` | The acquisition task, the MQTT sender, the calibration | `common/services/imu` |
| `net/`, `wifi_cred.rs`, `wifi_profile.rs` | The network interface and its events, the credentials, the automatic connection | `common/compat/net_offload`, `nina_net.c`, `wifi_profile.c` |
| `time_sync.rs`, `zperf.rs`, `nina_passthrough.rs` | The time synchronization, the OS part of `zperf`, the passthrough mode | `common/services/time_sync`, `zperf_iperf3.c`, `nina_passthrough_os.c` |
| `shell/` | The commands (modules named as `common/shell/<command>/`) and the root table | `common/app/port/pico_sdk/commands.c` |

### Crates and `common/`

| Crate | Content | The C it follows |
|---|---|---|
| `shell` | Line editing, the split into words, the command tree, `help`, Tab completion, history, getopt, the Telnet byte handling | `common/compat/shell_engine`, `shell_cmd/zshell.c`, `lib/utils/getopt` |
| `kv` | Zephyr's NVS and settings, `kv_store_*` | `common/compat/subsys`, `common/services/kv`, `zephyr_flash_kv.c` |
| `log-ram` | The RAM log's ring and lines, the `log_err!` macros and the like | `common/compat/log` |
| `fault-record` | The fatal error record's format and lines | `common/compat/log/fault_record.c` |
| `cpu-load` | The CPU load, the idle LED's blink, the share in `ps` | `cpu_load.h`, `idle.c` |
| `fair-mutex` | An async mutex whose waiters queue in order (embassy-sync's `FairSemaphore` with one permit), for values that tasks of several executors wait for | `k_mutex` of the RTOS builds |
| `i2c-dw` | The DesignWare I2C core, I2C0's DMA reads, Zephyr's I2C API; the board part with the feature `rp2040` | `common/drivers/i2c_dw` |
| `lsm6dso` | The FIFO words, the calibration, the bias tracker, ST's register functions, the core, the FIFO stream | `common/drivers/lsm6dso`, ST's `lsm6dso_reg.c` |
| `imu` | Batches, payload, queue, tick clock, the status and info JSON, `mqtt_min` (async) | `common/services/imu` |
| `time-sync` | The SNTP packets, `time_offset` | `common/services/time_sync` |
| `nina` | The NINA-W102's protocol, Wi-Fi, sockets, name resolution, passthrough mode; the board part with the feature `rp2040` | `common/drivers/nina` |
| `wifi-credentials` | The stored credentials (224-byte entries) | `wifi_credentials*.c` of `common/compat` |
| `sensor` | The `sensor` command and part of the sensor API | `common/shell/sensor`, `sensor_shell_stream.c` |
| `zperf` | The iperf3 of `zperf`, the command's parsing and output | `common/compat/zperf_iperf3.c`, `common/shell/zperf` |

The crates are `no_std` and use no heap. What touches the hardware is behind the crate's boundary (traits): the
firmware implements it on embassy-rp, the host tests on fakes or simulators (as the C's `port/` boundaries).

### Differential tests (`tools/*-ref`)

A differential test is a host test that gives the same inputs to the C of `common/` and to the Rust and compares
the results. The C is built from the files of `common/` (most of them unchanged) with the host's C compiler (each
crate's `build.rs`), with harnesses (`c/harness.c` and the like) in place of the hardware and the OS. The C keeps
its state in statics, so one side runs at a time. What "the same" means, crate by crate (every time is the
simulation's clock):

| Crate | What is compared |
|---|---|
| `shell-ref` | The bytes written to the terminal for the same keys (line editing, history, Tab, `help`, errors, wildcards, random keys) |
| `getopt-ref` | Each call's results, the words after the permutation, the log lines |
| `telnet-ref` | The lines run and the writes for the client's reads; the sends, log lines and connection state |
| `fault-record-ref` | The CRC, the sealed bytes, the checks, the scratch words, the lines shown |
| `kv-ref` | Each operation's result, the 8 KiB image, the sequence of flash operations, the log lines (random operations, garbage collections, power cuts at every point, failures, corrupted areas, each other's images) |
| `log-ram-ref` | The ring's contents, the time stamps, the lines, the output of `dmesg` |
| `i2c-dw-ref` | On one simulated I2C0 and DMA: every register access in order and with its time, the bus traffic, results, DMA counters, quarantine, log lines |
| `lsm6dso-ref` | The computed values; on a fake chip, the bus transactions, waits, results and batches (also with a failure at each transfer) |
| `imu-ref`, `imu-mqtt-ref`, `time-sync-ref` | Values and bytes; the MQTT client's socket calls, bytes sent, events and state on the same fake socket |
| `nina-ref` | On one simulated module: every SPI byte and the transfers' split, the line operations, the waits and their times, results, the Wi-Fi callbacks; for the passthrough mode, the boundary's calls in order and at the same times |
| `wifi-credentials-ref` | Results, output, log lines, the flash area (the C is a 32-bit program with the RP2040's layout) |
| `sensor-ref` | The output and results on a fake sensor (the C is a 32-bit program) |
| `zperf-ref` | The JSON, the command's output and results, the socket calls, bytes and times on a simulated network |

The limits of the differential tests: they compare on the host (x86_64), not on thumbv6m (the pure crates `lsm6dso`,
`imu` and `time-sync` have never been compared with the C on the RP2040). The simulators are models of the hardware,
not the real chips' timing.

## Start

`main()` of `src/main.rs` follows the RTOS builds' start (`usb_console.c`):

1. `ram_code_init()`: copies the hot code to RAM, moves the vector table to RAM and paints the free RAM below the
   stack ("Code in RAM" below).
2. `embassy_rp::init()`: the clocks (12 MHz crystal, clk_sys and clk_peri 125 MHz, clk_usb 48 MHz) and the TIMER
   (1 MHz, embassy-time's clock).
3. The RAM log (kept across restarts), the passthrough mode's request (with one, that mode runs instead of what
   follows), the record of the last fatal error.
4. The flash (the unique ID, the KV area's bounds; no flash access), USB, I2C0 (a failure does not stop the start),
   the NINA's SPI1 and lines (untouched until the first request).
5. The interrupt priorities, the two interrupt executors and the ordinary executor. The tasks "main" (the start
   task), "usb" and "console" on the ordinary executor.
6. The LED (GPIO6), then the ordinary executor's loop (`idle::run()`).

The start task "main", in the order of the RTOS builds' thread "main", starts the LSM6DSOX, the acquisition task,
the network interface (the NINA's first command resets the module), the credentials, Telnet, the Wi-Fi, automatic
connection, time synchronization and MQTT tasks and the `zperf` server's task, logs `USB console started`, starts
the KV store, the calibration and the automatic connection (about 4 s later), and ends.

## Executors and interrupt priorities

An executor polls async tasks (Rust futures) to make them progress. A task returns to its executor where it waits,
and continues at the next poll after it is woken. The tasks of one executor run in turn, cooperatively: none
preempts another.

The Embassy build has three executors.

- **The ordinary executor** runs outside any interrupt handler, in `main()`'s loop. The Cortex-M CPU calls this
  state Thread mode; it is not an OS thread. It runs the USB and Telnet shell sessions, the start task, USB and the
  `zperf` server.
- **The interrupt executors (upper and middle)** poll their tasks inside the handler of a software interrupt that
  nothing else uses (`SWI_IRQ_0`, `SWI_IRQ_1`; embassy-executor's `InterruptExecutor`), and so preempt the tasks of
  the levels below. The upper one runs the acquisition and the watcher of the NINA's IRQ line, the middle one the
  network services (Wi-Fi, the network events, the automatic connection, the time synchronization, the MQTT sender,
  the Telnet service).

This keeps the RTOS builds' order of priorities, "acquisition (the FIFO reads and the batches) > network (MQTT, time
synchronization, Wi-Fi) > shells", and "every device interrupt above every thread". While a long shell command or a
KV call holds the ordinary executor, acquisition and sending go on.

The Cortex-M0+ has four levels (P0 is the highest); the table of `src/irq.rs`:

| Interrupt | Level | Set by | Why |
|---|---|---|---|
| `TIMER_IRQ_0` | P0 | reset value (embassy-rp enables it) | embassy-time's alarm: ends the timers of every executor (the stream's poll, I2C timeouts, sleeps); short |
| `USBCTRL_IRQ` | P0 | reset value | The USB device; its handler only masks the events and wakes the USB tasks |
| `I2C0_IRQ` | P0 | `DEVICE_IRQ_PRIORITY` (`i2c0_initialize()`) | Moves the bytes of I2C0's transfers and ends each message; the acquisition's transfers wait for it |
| `DMA_IRQ_1` | P0 | the same | The end of I2C0's DMA reads (the FIFO's burst). Shared as in the RTOS builds: each user looks at its own channels only |
| `DMA_IRQ_0` | P0 | `irq::init()` (embassy-rp sets P3) | embassy-rp's DMA of SPI1 (the NINA's transfers of 64 bytes or more); at P3 it would wait behind both executors |
| `IO_IRQ_BANK0` | P0 | `irq::init()` (embassy-rp sets P3) | GPIO24 (the LSM6DSOX's INT1: wakes the acquisition), GPIO10 and GPIO2 (the NINA's READY and IRQ lines) |
| `SWI_IRQ_0` | P1 | `irq::init()` | The upper executor: acquisition |
| `SWI_IRQ_1` | P2 | `irq::init()` | The middle executor: network services, time synchronization, MQTT sender |
| `SWI_IRQ_2` | never enabled | - | Its pending bit is the ordinary executor's "work pending" flag |
| outside interrupts | lowest | - | The ordinary executor and the idle wait |

The device interrupts share one level, as the RTOS builds leave them all at the Pico SDK's one default level (they do
not interrupt each other). Each handler only moves data and wakes tasks.

The ordinary executor's flag: the ordinary executor also uses embassy-executor's pender for interrupt executors (the
function that tells an executor a task has been woken: `NVIC::pend`), with `SWI_IRQ_2`, which is never enabled, as
its interrupt. The loop clears that pending bit before each poll and looks at it before the idle wait.

What the executors share is guarded by critical sections (embassy-rp's: PRIMASK and the SIO spin lock 31) or by
embassy-sync's parts on `CriticalSectionRawMutex` (the RAM log, the KV store, the credentials, the I2C bus, the
LSM6DSOX's three locks, the IMU state and send queue, the time synchronization's state, the NINA, Wi-Fi and socket
table locks, the network interface and its events, the USB terminal, Telnet's output). The locks that tasks of
several executors wait for have a queue of waiters (one permit, first come first served, up to 8 waiters):
embassy-sync's `FairSemaphore` for the I2C bus and the NINA, Wi-Fi and socket table locks, and `crates/fair-mutex`
(a `FairSemaphore` with the value behind it) for the USB terminal, Telnet's output (`OUT`), the KV store and the
credentials. embassy-sync's `Mutex` is not used for them: it keeps one waker, so two waiters on two interrupt
executors wake each other in turn and the level below, which may hold the lock, does not run. The LSM6DSOX's
`fifo_lock` and `zero_lock` keep embassy-sync's `Mutex` (a queue there would add about 2.7 kB to the RAM code of the
6667 Hz path): of the interrupt executors only the acquisition task waits for them, so at most one waiter is above
the ordinary executor. Its waiters may still wake each other in turn while the lock is held, which keeps the ordinary
executor busy for that time, but each poll lets the next task in the queue run, so the holder goes on. There is no
priority inheritance.

A command's print (`shell_print!` and the like) takes its session's output (the USB terminal, or Telnet's output) once
for its whole length, as the RTOS builds' console takes its lock once per `printf`, so another task's print does not
come in the middle of it.

### Tasks

| Task | Executor (`ps` PRIO) | Content | RTOS builds' thread |
|---|---|---|---|
| `imu_stream_tid` | upper (2) | Acquisition: INT1, FIFO status and burst, decoding, numbering and time, the send queue; between runs it also serves `sensor stream` | `imu_fifo_worker`, `imu_stream_tid`, `sensor_shell_tid` |
| `nina_irq` | upper (2) | The watcher of the NINA's IRQ line ("GPIO waits" below) | the NINA's `IO_IRQ_BANK0` handler |
| `net_mgmt` | middle (1) | The network events (queue of 5, 10 ms of waiting for room) and their callbacks | `net_mgmt` |
| `nina_wifi_tid` | middle (1) | Wi-Fi scan, connection, monitor | `nina_wifi_tid` |
| `wifi_reconnect_tid` | middle (1) | Automatic connection (4 s after a request, every 32 s while there is no address) | `wifi_reconnect_tid` |
| `time_sync_tid` | middle (1) | NTP (every 2 s) | `time_sync_tid` |
| `imu_raw_mqtt_tid` | middle (1) | The MQTT sender | `imu_raw_mqtt_tid` |
| `telnet_service` | middle (1) | Telnet: accepting, reading, sending the waiting output | `telnet_service` |
| `main` | ordinary (0) | The start task; not listed by `ps` once it has ended | `main` |
| `usb` | ordinary (0) | embassy-usb's device | TinyUSB |
| `console` | ordinary (0) | The USB shell session | `console` |
| `shell_telnet` | ordinary (0) | The Telnet shell session | `shell_telnet` |
| `zperf_server_tid` | ordinary (0) | The server of `zperf tcp download` | `zperf_server_tid` |

One acquisition task is both the RTOS builds' FIFO worker and their stream thread. Each step's batch is handed on
before the next step reads the FIFO, so "the receiver returns the buffer before the next read" holds by construction
(the RTOS builds keep it by the order of priorities).

## Drivers: written here and embassy-rp's

### I2C (`crates/i2c-dw`)

embassy-rp 0.10's `i2c::I2c` cannot give the RTOS builds' behaviour on the bus:

- It refuses a frequency above 1 MHz. At 1 MHz it sets HCNT 50, LCNT 75, SPKLEN 4 (a period of 137 clocks), about
  twice the RTOS builds' period with 31, 31 and 1 (71 clocks, about 1.4 MHz).
- It uses no DMA. An async read queues READ commands for the free TX FIFO entries (up to 16) and the task queues the
  next ones after it has received, so SCL stops every 16 bytes.
- It has no timeout (it waits for STOP_DET forever). An async write of zero bytes sends nothing and waits forever.
- It never writes `IC_CON` (no `TX_EMPTY_CTRL`, `BUS_CLEAR` or the bit the DMA reads need).

So the core is a translation of `common/drivers/i2c_dw/i2c_dw.c` on rp-pac's registers: the same register writes in
the same order, HCNT and LCNT 31 and SPKLEN 1, the bytes moved by the `I2C0_IRQ` handler, the last read of 32 to
3584 bytes on two DMA channels (CH0 the TX command words, CH1 RX) with its own `DMA_IRQ_1` handler, the same clean-up
after a failure (abort, CHAN_ABORT, RP2040-E13, quarantine), the 1 s deadline, `-ENOTSUP` for a message of length 0,
and the C's error values. The DMA command words (7168 bytes) and the receive buffer (3587 bytes, aligned to 4) are
statics as in the C; the RX channel writes 0 to 3 bytes into the buffer, at the low two address bits of the caller's
buffer, which gets the bytes at the end with the bootrom's `memcpy()` (embassy-rp's `intrinsics`: words only between
addresses with the same two low bits). The two DMA channels are held from the start. When a transfer's future is
dropped while it runs, its Drop stops the controller (abort, interrupt mask 0, the DMA's CHAN_ABORT), and the rest of
the clean-up that needs waits is done at the start of the next transfer or configuration. The bus lock is a
`FairSemaphore`. The functions that take the caller's buffers (`i2c_dw_transfer()`, `i2c_transfer()`, `i2c_write()`,
`i2c_read()`, `i2c_write_read()`, `i2c_burst_read()`) are `unsafe fn`: the interrupt handler and the DMA reach the
buffers while the future waits, so the caller keeps them valid until the future has completed or been dropped (it
does not forget a future in progress). `i2c0_initialize()` is `unsafe` too: its priority must be above that of every
executor that transfers on I2C0 (`main()` gives P0). The optional I2C1 of the C builds (`-DI2C_DW_I2C1=ON`) is not built.

### SPI to the NINA (`port/rp2040.rs` of `crates/nina`)

embassy-rp's `spi::Spi` sets the same dividers and mode as the RTOS builds, down to the register values (CR0 0x707,
CPSR 2, 7.8125 MHz, mode 0, 8 bits), so the transfers of 64 bytes or more use embassy-rp's async `Spi::transfer()`
(read and write) and `Spi::write()` (send only), on DMA CH2 (TX) and CH3 (RX) with `DMA_IRQ_0`. The limit is
(3 + length/256) ms, and the overrun is checked as in the C. SSPDMACR is set for the transfer only.

embassy-rp's async transfers always use DMA whatever the length, and its blocking ones move one byte at a time, so
below 64 bytes the loops of the Pico SDK's `spi_write_read_blocking()` and `spi_write_blocking()` (up to 8 bytes in
flight) are written on rp-pac's SPI1 registers. After `Spi::new()` the pins' pads are set back to the Pico SDK's
values (no pulls, 4 mA, slow slew, no Schmitt trigger, input on RX only).

A NINA request (`nina_proto_request()`) and a socket call are polled to completion once they have started on the
module. Dropped while they wait for a lock or between two passes, they leave the tables consistent and no lock held
(a send call gives its send turn back). Dropped in the middle of an exchange, CS goes inactive and the locks are
freed, but the module is left with the reply unread, or a socket between two commands of a pass. The firmware never
drops them: no socket call is raced against a timeout or another future, and tasks are never cancelled.

### GPIO waits

embassy-rp owns the `IO_IRQ_BANK0` handler (it looks at all 30 pins) and allows one waiter per pin. Its edge wait
clears the pin's edge latch when the wait begins, so an edge between two waits is lost. Every line is therefore
waited for by level.

- INT1 (GPIO24): `wait_for_high()`. When INT1 stays active through a whole step (the FIFO refilled to the watermark
  during the burst), the next step runs at once where the RTOS builds wait for the next edge or the 20 ms poll.
- READY (GPIO10): no wait when it is already ready; otherwise `wait_for_low()` for the time left.
- The IRQ line (GPIO2): the upper executor's watcher task `nina_irq` waits for the line to be high, counts one edge
  and wakes every waiting loop, then waits for it to be low, and again. The line falls only when a task below the
  watcher sends the next command, so the watcher is waiting again by then. A high period the watcher misses costs
  the waiters the C's fallback of asking again after at most 100 ms.

### UART1 in the passthrough mode

embassy-rp's UART does not give the counts of breaks, overruns and framing errors, and owns its interrupt and ring,
so UART1 is driven directly on rp-pac's registers. `UART1_IRQ` (the highest level; USB's interrupt is set one level
below, P1) moves the receive FIFO into a 16 KiB buffer, taken from the RAM left between the end of the statics and
the stack's reserve (the same RAM as the C's `malloc()`). The passthrough mode uses no executor and no task: one loop
polls the USB device and the core (`src/nina_passthrough.rs`).

### What embassy-rp and embassy-usb provide as they are

The clocks and the TIMER (embassy-time's clock and alarm), the USB device (one CDC ACM port; the descriptors have the
Pico SDK `stdio_usb`'s VID, PID and manufacturer, the product "Embassy USB Console", the flash's unique ID as the
serial number), the flash's writes and erases, GPIO outputs and waits, SPI1's DMA transfers, the critical section,
the hardware divider (`intrinsics`), the boot ROM's `memcpy` and `memset` (`rom-func-cache`), boot2
(`boot2-w25q080`: byte for byte the FreeRTOS build's 256 bytes, which a test of `tools/elf2uf2` compares) and
`reset_to_usb_boot()`.

embassy-usb 0.6.0 does not report the line coding, so an `embassy_usb::Handler` (`src/usb.rs`) looks at
SET_LINE_CODING and restarts into BOOTSEL at 1200 bps (as the Pico SDK's `PICO_ENABLE_USB_RESET_VIA_BAUD_RATE`).

## The idle wait and `cpu_active`

`src/idle.rs` waits in the order of `common/compat/port/pico_sdk/idle.c`: mask the interrupts (PRIMASK), check that the
ordinary executor has no work, open the window (read the TIMER; toggle the LED every 500 ms), `dsb; wfi`, close the
window, unmask the interrupts. The arithmetic is `crates/cpu-load` (as `cpu_load.h`).

- No wake-up is lost between the check and `wfi`. The ordinary executor's flag is set by a task of the ordinary
  executor during its poll (the check sees it) or by an interrupt handler or an interrupt executor (which cannot run
  while PRIMASK masks the interrupts). An interrupt that arrives in between stays pending, and the ARMv6-M WFI returns
  on a pending interrupt even while PRIMASK masks it.
- The handler of the interrupt that ended the wait, and the interrupt executor it pends, run after the window has
  closed, so they count as load (as the RTOS builds count interrupt handlers).
- Two windows: that of `cpu_load_get()` (reset by `imu start`, shown as `cpu_active` by `imu status`) and that of `ps`
  (reset by each `ps`).
- Embassy has no periodic tick: the CPU sleeps until the next interrupt (embassy-time's alarm or a device). The
  FreeRTOS and ThreadX builds wake every 1 ms for SysTick, whose time counts as load there. In the Embassy build a
  `TIMER_IRQ_0` comes for each timer that is waited for instead.
- The run time of each task in `ps` (feature `ps-cpu`, on by default) reads the TIMER around every poll, which counts
  as load too. The RTOS builds keep their run times as well, so comparisons use an image with `ps-cpu`.

## Code in RAM, ROM routines and the checks after the link

### Code in RAM

The flash runs through a 16 KiB XIP cache, and the code of the 6667 Hz path and of the sending path does not stay in
it together with the rest. The same parts as in the RTOS builds (`common/app/port/pico_sdk/ram_code.cmake`) run from
RAM.

- `ram_code.x` (included by `memory.x`) makes the output section `.ram_text`. It runs at the start of RAM (before
  `.data`) and is loaded in the flash right after the vector table. It is inserted before cortex-m-rt's `.text`
  (`INSERT BEFORE .text`), so its input section patterns match first. Fat LTO keeps one section per function
  (`.text.<symbol>`), so the patterns select by symbol name. `.text` starts after it (`_stext`).
- The names are Rust's v0 mangling (`_R...`): a crate appears as `_<length><name>`, a module or item as
  `<length><name>` (for example `*_6i2c_dw*`, `*_11usb_console3imu*`). A crate's pattern also matches the instances of
  generic functions that have one of its types in their names (a future of the crate polled elsewhere and the like).
  An async function is the `{closure#0}` of its path.
- The list: the acquisition's interrupt handlers, the executors' poll and wakers, the polls of the acquisition task
  and of the MQTT sender's task, the trace callbacks, embassy-sync, embassy-time and embassy-futures, the critical
  section, the division and memory functions, all of `i2c-dw`, `lsm6dso` and `imu`, the time synchronization's
  conversions, the NINA's sockets, waits, protocol and board part with embassy-rp's SPI, DMA and GPIO wait,
  `DMA_IRQ_0`, the passthrough mode's `UART1_IRQ`, and `main()`'s loop (`src/idle.rs`).
- Left in the flash: the start, the ordinary executor's tasks (USB, the console and the shell, the start task), the
  KV store, the RAM log and `core::fmt` (the error path), the panic path, USB's interrupt, the read-only data (the RTOS
  builds keep their constants in the flash too).
- The copy: cortex-m-rt's reset handler copies only `.data`, and embassy-rp owns the `pre_init` hook, so the first call
  of `main()`, `ram_code_init()` (`src/ram_code.rs`: in the flash, calling nothing), copies `.ram_text` with assembly
  loops, copies the vector table to RAM and points VTOR at it, and paints the free RAM below the stack (a compiled
  loop could become a call to `memcpy` or `memset`, which are in RAM). The reset handler and embassy-rp's `pre_init`
  reach no RAM code, and no interrupt is enabled yet.
- Calls between RAM and the flash go through the long-branch thunks lld adds in the caller's section.

### ROM routines and the divider

- 32-bit integer division is embassy-rp's `intrinsics` (the SIO's hardware divider). At its entry it looks at DIRTY
  and saves and restores a division in progress, so it is safe with nested interrupts and interrupt executors. 64-bit
  division is compiler-builtins' on top of it.
- `memcpy` and `memset` (and `__aeabi_memcpy*`, `__aeabi_memset*`, `__aeabi_memclr*`) are embassy-rp's functions that
  call the boot ROM's routines, whose table lookup `rom-func-cache` keeps (the same routines as the RTOS builds'
  `pico_mem_ops`). `memmove` and `memcmp` are compiler-builtins'. These wrappers are in RAM.

### The checks after the link (`tools/ram-check`)

`build.sh` runs them on every build, reading the ELF directly (no objdump); on a violation it fails without a UF2.

1. **The RAM list**: every pattern of `ram_code.x` matches at least one function, and every function it matches is in
   RAM (a pattern that a renamed crate or function no longer matches stops the build).
2. **The hot path**: every function reached from the entries of `hot_path.txt` (`root`: the acquisition's interrupts,
   the upper executor's poll of the acquisition task, the middle executor's poll of the MQTT task, `DMA_IRQ_0`,
   `main()`'s loop, `UART1_IRQ`) through calls, tail calls, thunks, addresses loaded from literal pools and the vtables
   they point to, up to the `cold` functions (reached only on an error or once a second, which may stay in the flash:
   the panic path, the RAM log and `core::fmt`, the interface's addresses, `sensor stream` and so on), is in RAM.
   `indirect` lines narrow what an indirect call reaches (the wakers' vtables, `core::fmt`, the ROM). No RAM code runs
   before the copy (`copy`: the reset handler, embassy-rp's `pre_init`, `ram_code_init()` itself). The division and
   memory functions are the hardware divider's and the ROM's (`alias`, `rom-wrapper`).
3. **The RAM left and the stack**: the RAM between the end of `.bss` and `.uninit` and the stack's reserve is at least
   `__ram_left_min` (18 KiB), and the static estimate of the stack fits the reserve (`__stack_size`, 28 KiB; "Stack"
   below). Every indirect call reached on the hot path or before the copy must have an `indirect` line.
4. **boot2 and the KV area**: boot2 is embassy-rp's W25Q080 one, and no loaded byte reaches the KV area.

What the checks do not show: timing or the number of XIP misses (measured on the board), where the read-only data
are (in the flash), and whether the claims of `hot_path.txt` are right: the `indirect` lines' targets, the `tasks`
lines (a task's poll that no `tasks` line names is not in the stack's estimate), the `recursion` counts, the `exit`
lines and the `frame` lines are taken as written (each `recursion`, `exit` and `frame` line must carry a comment that
justifies it). Also assumed: 128 bytes for a call into the boot ROM (12 bytes for its memory routines, read from the
ROM's source), the frames of code outside the image, that every address-taken function is found (computed addresses
are not), and that the jump tables are read whole.

## RAM

How the present image (2026-12-01) uses the RAM (264 KiB). The figures come from the ELF's symbols; `free` shows the
same parts.

| Part | Bytes |
|---|---|
| Code in RAM (`.ram_text`) | 97,776 |
| `.data` | 2,840 |
| `.bss` | 80,760 |
| `.uninit` (the RAM log, the fatal error record) | 4,312 |
| RAM left (from the end of the statics to the stack's reserve) | 55,728 |
| Stack reserve | 28,672 (static estimate 25,716) |

The tasks' state (the futures of 13 tasks) is static, 23,880 bytes in all; the largest are the USB shell session
(6,160 bytes) and the Telnet shell session (5,016 bytes). There is no heap.

## Stack

There is one stack (MSP), at the top of RAM. `main()`'s loop and the ordinary executor's tasks run on it, and the
interrupt handlers and the interrupt executors' tasks nest above them. Tasks have no stacks of their own (an async
task's state is in its static future).

- The reserve: `__stack_size` = 28 KiB in `memory.x` (from `__stack_limit` to the end of RAM). From the end of the
  statics (`_stack_end`) to `__stack_limit` is the RAM left, which an `ASSERT` requires to be at least
  `__ram_left_min` = 18 KiB (the passthrough mode's 16 KiB buffer, and room for a stack beyond its estimate).
- The static estimate (`tools/ram-check`): each function's frame comes from its control flow (every path through its
  basic blocks and jump tables with the stack pointer's offset, and the offset at each call); for each level (the
  `level` lines of `hot_path.txt`: outside interrupts, P3, P2, P1, P0, HardFault) its deepest chain of calls, all
  levels stacked with an exception frame (36 bytes) between them. The fault level is counted whole; at the other
  levels the panic handler (an `exit` line: it masks the interrupts in its first call and does not return) counts
  only its first calls, plus the most its whole depth adds at one level. The estimate fails the build when an
  indirect call has no `indirect` line and may reach any address-taken function, a cycle of calls has no `recursion`
  line that bounds it (the shell's `fnmatchx()` at most 65 deep, `core::fmt::write()` 4 deep, ...), or a function's
  frame cannot be found and no `frame` line bounds it (the HardFault entry, whose `MOV SP` the analysis cannot
  follow). For the present image (2026-12-01) it is 25,716 bytes: outside interrupts 10,408 (a command's wildcard
  match, `fnmatchx()` 65 deep), P2 6,048 and P1 5,736 (a log line or a panic's text through `core::fmt`), P0 3,472,
  P3 44, HardFault 2,752. The 28 KiB reserve is chosen from it (all levels at their deepest at once: a conservative
  count).
- The high-water mark: at the start `ram_code_init()` paints from the end of the statics to a little below the
  current SP with `0xcccccccc`, and `stack::high_water()` finds the lowest word that is no longer painted (reading it
  takes about 1 ms). `free` and the `(stack)` row of `ps` show it.
- An overflow at run time is not detected (the Cortex-M0+ has no stack limit register); a stack beyond its reserve
  grows into the RAM left. A HardFault taken with the stack pointer outside the reserve continues at the reserve's
  top.

## The KV store and the RAM log

- The KV store (`crates/kv`): Zephyr's NVS and settings, byte for byte in the RTOS builds' format, in the last 8 KiB of
  the flash (from `0xffe000`, two 4 KiB sectors). `src/flash_kv.rs` does the flash operations with embassy-rp's
  blocking driver, one page program or one sector erase per call. embassy-rp's `in_ram()` masks the interrupts, waits
  for any DMA reading the flash and for the XIP stream, runs the operation from a RAM function and restarts XIP with
  boot2's RAM copy. Every request is checked three times (the crate, `flash_kv.rs`, inside the masked section) to be in
  the area. The bounds come from the linker script's `__kv_start`, `__kv_end` and `__kv_image_end`, and programs and
  erases are refused until they agree. Reads use the XIP alias that bypasses the cache (`0x13000000`).
- There is one store, shared behind an async mutex (`src/kv_store.rs`). One call (a read, a mount, a write with its
  garbage collection) is synchronous, so the ordinary executor's other tasks do not run meanwhile. The interrupt
  executors' tasks do, except during the flash operations, which mask the interrupts.
- The RAM log (`crates/log-ram`): a ring of 4096 bytes in RAM that the start-up code leaves alone (`.uninit`). It
  survives a watchdog restart and RESET and is emptied after power-on (its header is not intact); a firmware of another
  build has it at another address, so after a switch it is empty. A line is formatted at once in the caller's
  context (up to 192 bytes, time from the TIMER), and the lock is a critical section, so interrupt handlers may log.
  The levels are filtered at compile time (default `inf`).

## The streaming path

1. When INT1 (GPIO24) rises, `IO_IRQ_BANK0` (P0) wakes the upper executor's acquisition task `imu_stream_tid` (it pends
   `SWI_IRQ_0`, which polls at P1).
2. The task reads the FIFO status (2 bytes) over I2C0, then the burst (`words × 7` bytes). `I2C0_IRQ` (P0) moves the
   bytes; a read of 32 bytes or more goes by DMA (CH0 and CH1, `DMA_IRQ_1`) into the static buffer and is then copied.
3. The same task decodes the words (`crates/lsm6dso`), applies the calibration and tracks the bias, numbers and batches
   them into a payload (`crates/imu`), converts the times with the time synchronization's estimate, and puts the batch
   in the send queue (8 batches). A put has two steps: the index (in a critical section, a few dozen instructions)
   reserves a slot, the payload (about 2.4 KiB) is copied outside it, and the put is committed. The put runs on the
   upper executor without an `await`, so no other user of the queue runs between its halves. The acquisition never
   waits for the sender.
4. The middle executor's `imu_raw_mqtt_tid` (P2) begins a take of the oldest slot, copies it into the outgoing item and
   releases it (a put may write another slot meanwhile). The status goes every second, the info with QoS 1 and
   retained, the broker's input and the keep-alive every 100 ms, and the task sleeps 5 ms when the queue is empty.
5. For a PUBLISH, `mqtt_min` encodes the fixed header and the topic into its 512-byte TX buffer and sends them with the
   payload as two vectors of one `sendmsg()`. The NINA's socket layer joins them into its send buffer (the second
   copy, as in the C: 3,587 bytes aligned to 4, the payload at the low two bits of its own address, so that the
   bootrom's `memcpy()` copies it by words) and sends them as one NINA send command.
6. The NINA's protocol sends over SPI1 with CS and READY (the level wait on GPIO10) around it; 64 bytes or more go by
   embassy-rp's DMA (CH2, `DMA_IRQ_0`, P0). The NINA lock is held meanwhile.
7. The upper executor's `nina_irq` counts the IRQ line and wakes the sockets' waits. The middle executor's
   `time_sync_tid` asks the NTP server every 2 s and publishes its estimate whole (the acquisition task only reads it
   in a critical section).

## `ps`, `free` and `fault`

- `ps`: the RTOS builds read their thread lists from the kernel; the Embassy build has no such list. Each task is
  registered when it is spawned (`ps_trace::spawn()`, `spawn_send()`) with a name (that of the RTOS builds' thread that
  does the same work) and its executor's level, and embassy-executor's trace callbacks (feature `trace`:
  `_embassy_trace_*`, called around each poll and at each wake) keep the state and "the task running now".
  - STATE: X (being polled), R (woken, waiting for its poll), B (waiting). A task that has ended (the start task
    "main") is not listed. Time run by an unregistered task is the row `(other)`.
  - PRIO: the executor's level (2 upper, 1 middle, 0 ordinary: `LEVEL_UPPER`, `LEVEL_MIDDLE` and `LEVEL_THREAD` of
    `src/ps_trace.rs`). The output's legend names the ordinary executor after the CPU state it runs in (Thread mode;
    "Executors and interrupt priorities" above): `0 thread mode`.
  - CPU (`ps-cpu`): at each change of the task running now, the TIMER's time since the last change goes to the task
    that ran. A poll on a higher level saves the lower level's task and restores it at its end, so nesting is followed.
    The time of device interrupts goes to the task they interrupted (as in the RTOS builds). `main()`'s loop outside
    the polls (the executor's own work and the idle wait) is the row `IDLE`. The shares are of the whole interval, so
    the rows add up to about 100%.
  - STACK FREE: `-` for each task; the last row, `(stack)`, is the one stack's reserve minus its high-water mark.
  - At the end, the `cpu_active` of the same interval (the load measured from the idle windows).
  - The table is changed with the interrupts masked (a few microseconds at most); the callbacks run in RAM (on the
    6667 Hz path: two per poll and one per wake).
- `free`: there is no heap, so it shows the parts of the statics (the code in RAM, `.data`, `.bss`, `.uninit`), the RAM
  left, the stack's reserve and its high-water mark.
- `fault`: a panic and the HardFault handler end in one exit, which masks the interrupts, arms the watchdog (100 ms:
  a fatal error inside the exit still restarts the board; the HardFault entry does it before it uses the stack, and
  moves to the top of the stack's reserve when the stack pointer is outside it), keeps a record (reason, PC,
  LR, SP, the HardFault's exception frame, the task that ran, the time, a text) in `.uninit` and the reason, PC and LR
  in the watchdog's scratch registers 0 to 3, and restarts with the watchdog at once (nothing is written to the
  console). The record's format and lines are `crates/fault-record` (as `fault_record.c`). At the next start the
  record goes into the RAM log, and `fault` and the USB session's banner (when the port opens, once after the start)
  show it.
  - A panic's text is `<file>:<line>: <message>` (the file's base name, up to 95 bytes), the form of the C's
    `__assert_func()`.
  - The task: the one being polled at the innermost level (for an error in a device interrupt, the task it
    interrupted), `IDLE` in the loop outside the polls, "Before the scheduler started" before the loop. The exception
    numbers are 42 for the upper executor (`SWI_IRQ_0`) and 43 for the middle one (`SWI_IRQ_1`).
  - Rust has no separate entries for assertions, stack overflows and `_exit()`, so the entries are panic and
    HardFault.
  - The passthrough mode's request uses the same scratch registers with another mark; `main()` checks for that
    request first.

## Differences from the RTOS builds

The commands' syntax and output are those of the FreeRTOS build. The differences (with the FreeRTOS build unless
another one is named):

| Point | FreeRTOS build | Embassy build |
|---|---|---|
| Prompt, USB product | `freertos:~$ `, "FreeRTOS USB Console" | `embassy:~$ `, "Embassy USB Console" |
| `version` | `FreeRTOS kernel <version>, Pico SDK <version>, GCC <version>` | `Embassy executor <version>, embassy-rp <version>, rustc <version>` |
| The tick of `uptime` | FreeRTOS's 1 ms tick | embassy-time's 1 MHz 64-bit tick |
| `ps` | Threads, priorities, each thread's free stack, the row `(interrupts)` | Tasks, the executor's level, `-` for a task's stack, the row `(stack)` ("`ps`, `free` and `fault`" above) |
| `free` | `malloc()`'s use and what can still be taken | The parts of the statics, the RAM left, the stack |
| Fatal error entries | HardFault, `panic()`, assertions, stack overflow, `_exit()` | HardFault and panic |
| Periodic tick | SysTick every 1 ms (counted as load) | None |
| Wait times | In ticks (rounded up, plus one tick) | Exact, in microseconds (the I2C deadline is exactly 1000 ms, the NINA's waits exact milliseconds, the NTP reply polled every 1 ms where the FreeRTOS build takes about 2 ms) |
| Locks | Priority order and priority inheritance | First come first served (`FairSemaphore`, `crates/fair-mutex`), no inheritance |
| During one KV call | Other threads run outside the flash operations | The ordinary executor's other tasks do not run (the interrupt executors' tasks do) |
| INT1 | The edge interrupt, and the level when the stream starts | The level wait (while INT1 stays active, the next step runs at once instead of waiting for the next edge or the 20 ms poll) |
| The send queue's copy | 2,448 bytes copied inside the mutex | Two steps (reserve and commit); the copy is outside the lock |
| RTIO | A completion queue and a memory pool | None (handed over directly; `dropped_completions` and `bufferless_completions` stay 0) |
| I2C's DMA channels | Claimed free for each read and returned | CH0 and CH1 held |
| I2C1 (`-DI2C_DW_I2C1=ON`) | Can be built | None |
| The NINA SPI DMA's interrupts | The thread sleeps until the RX channel's one completion interrupt | Read and write: two (TX and RX). Send only: one (TX), then a busy wait on BSY (about 8 µs) |
| A bus error of the NINA SPI DMA | `-EIO` | embassy-rp's handler panics (restart) |
| The NINA's IRQ line | The handler counts edges | The upper executor's watcher counts levels |
| The flash driver's error texts | Those of the Pico SDK part | Those of `src/flash_kv.rs` |
| USB output | Split as the SDK's `stdio_usb` splits it | Gathered per received packet; long output is not cut; output the host does not read is dropped per packet |
| Telnet | The log lines' numbers are file descriptors | The log lines' numbers are the NINA's socket numbers (0 to 9) |
| `zperf` buffers | `malloc()` while in use (-12 when there is none) | Statics (client 2093 bytes, server 2529 bytes); no `-ENOMEM` |
| `sensor get` | Gives up when the terminal is congested | Does not give up |
| Wrappers of the division and memory functions | In the flash | In RAM |
| Clocks | The Pico SDK's (USB PLL VCO 1200 MHz, ROSC stopped) | embassy-rp's (USB PLL VCO 1440 MHz, ROSC left running); clk_sys, clk_peri and clk_usb are the same |
| USB reset interface (for picotool) | Present | None (the 1200 bps BOOTSEL is there) |
| Stack | One per thread, plus one for interrupts (MSP, 2048 bytes) | One (MSP, 28 KiB reserve) |

## What depends on the crates' internals

The firmware relies on these, which are not stable public API or depend on how the crates are written. When a crate
or the toolchain is updated, check that they have not changed (`tools/ram-check` detects some of them).

| What | Where | Why |
|---|---|---|
| The names, arguments and call points of embassy-executor's `trace` callbacks (`_embassy_trace_poll_start`, `_executor_idle`, `_task_new`, `_task_end`, `_task_ready_begin`, `_task_exec_begin`, `_task_exec_end`) | `src/ps_trace.rs` | `ps`'s states and run times, the task in a fatal error's record |
| embassy-executor's `raw::Executor`, and that the `platform-cortex-m` pender passes its context to `NVIC::pend` as an interrupt number | `src/main.rs`, `src/idle.rs` | The ordinary executor's own loop, with `SWI_IRQ_2`'s pending bit as its flag |
| `InterruptExecutor::start()` and `on_interrupt()` | `src/irq.rs` | The interrupt executors |
| That embassy-rp's `flash::blocking_write()` and `blocking_erase()` run in `in_ram()`, which masks the interrupts, waits for DMA and XIP and runs the operation from RAM | `src/flash_kv.rs` | One page or sector per call; the section with the interrupts masked |
| The DMA order and the BSY wait of embassy-rp's `Spi::transfer()` and `write()`, and that they are inlined into the NINA bus's functions | `crates/nina/src/port/rp2040.rs`, the patterns `*_10embassy_rp3spi*` and `*_10embassy_rp3dma*` of `ram_code.x` | Transfers of 64 bytes or more; the RAM list's patterns |
| That embassy-rp's `Spi::new()` sets SSPDMACR | `crates/nina/src/port/rp2040.rs` | It is cleared after the construction and set for each transfer only |
| embassy-rp's `gpio::InputFuture` (the wait's future, not inlined) and its `IO_IRQ_BANK0` handler (all pins looked at, one waiter per pin, the edge latch cleared at the start of a wait) | the pattern `*_10embassy_rp4gpio*11InputFuture*` of `ram_code.x`, `src/lsm6dsox.rs`, `crates/nina/src/port/rp2040.rs` | The level waits. INT1's interrupt is disabled by a write to the clear alias of `PROC0_INTE`, as embassy-rp's handler does |
| That embassy-rp's `init()` sets `DMA_IRQ_0` and `IO_IRQ_BANK0` to P3 and leaves `TIMER_IRQ_0` and `USBCTRL_IRQ` at their reset value | `src/irq.rs` | The priority table |
| That embassy-rp's DMA interrupt handler panics on a bus error | `src/irq.rs` | The table of differences |
| embassy-rp's `critical_section_impl`, the `_erphal_*` functions of `intrinsics`, the ROM functions of `rom_data` | `ram_code.x`, the `alias` and `rom-wrapper` lines of `hot_path.txt` | The RAM list and the checks |
| That embassy-rp's `boot2-w25q080` is the FreeRTOS build's 256 bytes | the test of `tools/elf2uf2` | boot2 at clock divider 2 |
| That embassy-rp owns `pre_init` and cortex-m-rt's `link.x` sets `_stext` with `PROVIDE` | `ram_code.x`, `src/ram_code.rs` | The placement and copy of `.ram_text` |
| That embassy-usb 0.6.0 does not report the line coding | `src/usb.rs`, `src/nina_passthrough.rs` | 1200 bps and the passthrough mode's line settings are seen by a `Handler` |
| The shape of rustc's v0-mangled names (crates, modules, `TaskStorage`, `{closure#0}`, `drop_glue`) | `ram_code.x`, `hot_path.txt` | The patterns; `tools/ram-check` stops when one no longer matches |
| rp-pac's registers used next to embassy-rp (rp-pac 7.0.0, embassy-rp's version) | `crates/i2c-dw/src/port/rp2040.rs` (I2C0, DMA, RESETS), `crates/nina/src/port/rp2040.rs` (the SPI1 loops, SSPDMACR, pads), `crates/nina/src/port/nina_passthrough_bus_rp2040.rs` (UART1), `src/fault.rs` (WATCHDOG scratch, LOAD and CTRL, PSM WDSEL; the HardFault entry writes them by address), `src/ps_trace.rs` (TIMER), `src/lsm6dsox.rs` (IO_BANK0) | What embassy-rp does not provide, or cannot do the same way |

## How to add

### A command

1. In `src/shell/<command>.rs` (named as `common/shell/<command>/`), write the handlers' `Id`, the root `Entry`
   (`Entry::cmd()`, `cmd_arg()`, subcommands as `Subcmds`) and `run(id, sh, argv)`. Output goes to `sh` with
   `shell_print!` and `shell_error!`.
2. Add one line `Variant => module::ENTRY` to `root_table!` in `src/shell/mod.rs`. It makes the variant of `Cmd`, its
   arm of the dispatch's `match` and its place in the table. The table is sorted by name; a const assert checks it.
3. A command only calls the functions (drivers, services), which own no command. When the C has the same command,
   compare the output in a differential test (`tools/shell-ref` or the crate's `*-ref`).

### A task

1. Write an `#[embassy_executor::task]` function and spawn it with a name through `ps_trace::spawn()` (ordinary
   executor) or `ps_trace::spawn_send()` (an interrupt executor, with its level). The name is that of the RTOS builds'
   thread that does the same work.
2. Choose the level in the RTOS builds' order of priorities (acquisition: upper; network: middle; shells: ordinary).
   What it shares with another executor is guarded by a critical section or by parts on `CriticalSectionRawMutex`.
3. Add its poll to `hot_path.txt` with `tasks <level> <pattern>` (otherwise it is not in the stack's estimate). For a
   hot task, also add a pattern to `ram_code.x` and a `root` to `hot_path.txt`.
4. There can be at most as many tasks as `ps`'s table holds (`PS_TASKS_MAX` = 24).

### A crate with its differential tests

1. Make a `no_std` crate in `embassy/crates/<name>/` and add it to `members` and `[workspace.dependencies]` of
   `embassy/Cargo.toml`. Put the hardware and OS parts behind traits, with the firmware's implementation behind a
   feature (such as `rp2040`) or in `src/`.
2. In `embassy/tools/<name>-ref/`, build the reference C with the host's C compiler from `build.rs` (the `cc` crate
   or the `cc` command), and write tests that give both sides the same inputs and compare. The C keeps its state in
   statics: run one side at a time (a global lock). When the C structs' layout matters, build a 32-bit program
   (`-m32`). Once it is in `members`, `host_tests.sh` runs it (the whole workspace but `usb-console`).
3. For hot code, add the crate's pattern to `ram_code.x`.
4. Update the comment at the top of `script/host_tests.sh` (the list of items) and "Host tests" in this document.

## Host tests

`embassy/script/host_tests.sh` fetches ST's LSM6DSO register driver with `cmake -P`
(`common/drivers/lsm6dso/lsm6dso_STdC.cmake`) and runs `cargo test --workspace --exclude usb-console` for the host's
target. The firmware (`app/usb-console`) is built only for the RP2040 and has no host tests. The host's C compiler
also builds 32-bit programs (`gcc-multilib`).

| What | Content |
|---|---|
| `crates/shell`, `tools/shell-ref`, `tools/getopt-ref`, `tools/telnet-ref` | The shell's parts, and the differences from the C shell engine, getopt and Telnet |
| `crates/fault-record`, `tools/fault-record-ref` | The fatal error record (the checks of `common/tests/fault_record.c`) and against the C |
| `crates/kv`, `tools/kv-ref` | The KV store's parts, and against the C NVS, settings and store |
| `crates/wifi-credentials`, `tools/wifi-credentials-ref` | The credentials, and against the C |
| `crates/log-ram`, `tools/log-ram-ref` | The RAM log, and against the C |
| `crates/i2c-dw`, `tools/i2c-dw-ref` | The I2C core's definitions, and against the C core (transfers, faults, random scenarios, a cancellation in Rust only, the DMA part's register writes) |
| `crates/nina`, `tools/nina-ref` | The NINA core (protocol, waits, Wi-Fi, sockets, names, passthrough mode), and against the C |
| `crates/cpu-load` | The CPU load, the LED's blink, the share in `ps` (the checks of `common/tests/cpu_load.c`, `idle_blink.c`, `ps_interval.c`) |
| `crates/fair-mutex` | The shared locks' waiters: queued, each woken once, in order |
| `crates/lsm6dso`, `imu`, `time-sync`, `tools/lsm6dso-ref`, `imu-ref`, `imu-mqtt-ref`, `time-sync-ref` | The streaming path's logic, and the LSM6DSO's device part (bus transfers on a fake chip) |
| `crates/sensor`, `tools/sensor-ref` | The `sensor` command, and against the C |
| `crates/zperf`, `tools/zperf-ref` | `zperf`, and against the C |
| `tools/elf2uf2` | The UF2 blocks and sizes; that boot2 is the FreeRTOS build's (skipped without `freertos/build/usb-console`) |
| `tools/ram-check` | The checks on small synthetic images (the Thumb decoder, the lists' formats, an image that passes and each violation) |

## Not verified

In order of importance:

1. Reading and writing the NINA's flash with `esptool` through the passthrough mode (`nina passthrough confirm`).
   Entering and leaving the mode, the port's name and the return to the normal start have been checked.
2. `sensor stream` (`sensor get` and `attr_get` have been checked).
3. A panic's record (no panic has been caused on the board; the HardFault record was checked with
   `devmem 30000000`).
4. Detecting a disconnection when the access point goes down, and the reconnection (disconnecting and reconnecting
   with `wifi disconnect` and `wifi cred auto_connect` has been checked).
5. Long runs (the sending runs checked were 70 s).
6. Two reports of unstable host tests: three tests of `tools/i2c-dw-ref` that each failed once, and a differential
   test of `tools/imu-mqtt-ref` that once stopped for more than 20 minutes (neither has been reproduced).

Also not verified: Telnet's refusal of a second connection, where the output goes after a disconnection and the end
of a `sensor stream` started from a client that has gone, the `cpu_active` of an image without `ps-cpu`, the
receiver's `--drop-at` and `--stall-at`, XIP misses while sending, I2C's actual SCL frequency and its timeout and
cancellation paths, `kv wipe confirm` and `script/kv_transfer.py restore`, and comparing the pure crates (`lsm6dso`, `imu`, `time-sync`) with the C on thumbv6m.
