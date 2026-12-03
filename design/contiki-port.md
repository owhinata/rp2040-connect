# The Contiki-NG port

English | [日本語](contiki-port-ja.md)

The firmware of this repository is the same firmware built on several OSes (Zephyr, NuttX, Pico SDK +
FreeRTOS, Pico SDK + ThreadX, and a Rust rewrite on Embassy). This document describes the inside of the
build on the Pico SDK and Contiki-NG (`contiki/`). Its use is in [`contiki/README.md`](../contiki/README.md),
the details in the comment at the top of each file.

The build uses Contiki-NG release/v5.2's kernel only: `os/contiki-main.c` as it is, and the processes and
timers of `os/sys`; the network is turned off with Contiki-NG's null parts (nullnet, nullmac, nullrouting).
The start, clocks and USB are the Pico SDK 2.3.1's. It has the USB shell with the generic commands
and the RAM log, the key-value store, the record of fatal errors, two levels above the main loop (interrupt
executors), I2C0 (`i2c`, `i2c_dma`), the LSM6DSOX and the IMU acquisition with `imu`, the NINA-W102's
driver and Wi-Fi (`nina`, `wifi`, `ifconfig`, the stored credentials and the automatic connection) with
the NINA passthrough mode, the NINA's sockets, the time synchronization (`ntp`), the MQTT transport, `ps`,
the sensor API with `sensor`, the Telnet shell and `zperf` (the iperf3's client and server). The shared sources of `common/` are written on Zephyr's API; the other builds on the Pico
SDK run them on a layer that provides that API under Zephyr's names (the "compatibility layer",
`common/compat`). Contiki-NG has no threads, so this build takes only the parts of the layer that need no
thread of their own, and writes the shell's sessions itself.

## Directories

| Where | Holds |
|---|---|
| `contiki/CMakeLists.txt`, `contiki/CMakePresets.json` | the top of the build and its preset `usb-console`, with the targets `flash`, `format` and `format-check`, as in the FreeRTOS build ([`freertos-port.md`](freertos-port.md), "The build") |
| `contiki/app/usb-console/` | the firmware's build (`CMakeLists.txt`), the list of the code in RAM (`ram_code.cmake`), Contiki-NG's application settings (`project-conf.h`), `src/`: the process "console" (`console.c`: the USB session), the table of commands (`commands.c`), the prompt (`console.h`) |
| `contiki/platform/` | Contiki-NG on the RP2040 with the Pico SDK: the kernel's build (`contiki_ng.cmake`), the configuration (`contiki-conf.h`), the start's stages and the idle wait (`platform.c`, `idle-arch.h`, `idle_os.h`), the interrupts' priorities (`irq-priorities.h`), the interrupt executors and the wakers (`executor.c`, `executor.h`, `waker.h`), the microsecond timers (`wtimer.c`), the clock (`clock.c`), the real-time timer (`rtimer-arch.c`), the interrupt switch (`int-master.c`), the watchdog (`watchdog.c`) |
| `contiki/lib/compat/` | the part of the compatibility layer the build uses (`compat.cmake`, with `contiki_common()`, which adds a part of `common/` with its shared cmake function), the primitives of the layer's generic kernel part for an OS without threads (`zephyr_kernel_os_impl.h`, `zephyr_kernel_os.c`, `priorities_os.h`), and the Contiki-NG part of the fatal error exit (`fault_os.c`, `fault_os_stack.h`) |
| `contiki/lib/shell/` | the shell (`shell.cmake`): the sessions and the commands that wait (`shell_session.c`, `include/shell_session.h`, `include/shell_pt.h`), this build's `sleep`, `free`, `reboot` and `bootsel` (`contiki_kernel_shell.c`; the restart's call is in `kernel_shell_restart.c`, as Contiki-NG's `dev/watchdog.h` and the Pico SDK's declarations clash), the OS parts of the generic commands (`kernel_shell_os_impl.h`, `kernel_shell_pico_sdk_os.c`) |
| `contiki/lib/fair-mutex/` | the FIFO lock across the levels (`fair_mutex.c`, `fair_mutex.h`) |
| `contiki/lib/i2c-dw/` | I2C0 (`i2c_dw.cmake`): the shared core's OS boundary (`i2c_dw_os_impl.h`), the protothread transfer and the instance (`i2c_dw_instance.h`, `include/i2c_dw_contiki.h`), the reset and pins (`i2c_dw_board.c`), the `i2c` command (`shell/i2c_shell.c`) |
| `contiki/lib/lsm6dso/` | the LSM6DSOX (`lsm6dso.cmake`): the shared core's OS boundary (`lsm6dso_os_impl.h`, `lsm6dso_stream_req_impl.h`), the bus that replays ST's functions (`lsm6dso_bus.c`), the protothread copies of what waits (`lsm6dso_pt.c`, `lsm6dso_fifo_pt.c`, `lsm6dso_stream_pt.c`, `lsm6dso_pt.h`), the instance, start and INT1 (`lsm6dso_board.c`, `include/lsm6dso_contiki.h`) |
| `contiki/lib/nina/` | the NINA-W102 (`nina.cmake`): the protothread copies of what waits in the shared core (`nina_proto_pt.c`, `nina_wait_pt.c`, `nina_wifi_pt.c`, `nina_cmd.c`, `include/nina_contiki.h`), the kernel services (`nina_os_contiki.c`, `nina_os_contiki.h`), the board part (`nina_bus_board.c`: the DMA, the interrupts of the READY and IRQ lines; `nina_bus_contiki.h`), `nina` (`shell/nina_shell.c`) |
| `contiki/lib/wifi/` | Wi-Fi (`wifi.cmake`): the network events' process (`net_mgmt.c`), the NINA's interface and its level task (`nina_net.c`), the requests' protothreads and the connection with the stored credentials (`wifi_mgmt.c`, `include/wifi_contiki.h`), the automatic connection (`wifi_profile.c`), `wifi` (`shell/wifi_shell.c`) |
| `contiki/lib/sock/` | the NINA's sockets (`sock.cmake`): the socket calls' protothreads (`nina_socket_pt.c`), the name resolution (`nina_dns_pt.c`), the API (`include/nina_socket_contiki.h`) |
| `contiki/lib/time-sync/` | the time synchronization (`time_sync.cmake`): the middle level's task (`time_sync.c`), the Wi-Fi events and the gateway (`time_sync_net.c`, `time_sync_net.h`), the API (`include/time_sync_contiki.h`) |
| `contiki/lib/mqtt/` | the MQTT transport (`mqtt.cmake`): the middle level's task (`imu_raw_mqtt.c`), `mqtt_min.c`'s socket layer and the replay (`mqtt_min_contiki.c`), the API (`include/imu_raw_mqtt_contiki.h`, `include/mqtt_min_contiki.h`) |
| `contiki/lib/imu/` | the IMU service (`imu.cmake`): the acquisition's task (`imu_stream.c`), the calibration (`imu_cal.c`), `imu` (`shell/imu_shell.c`), the API (`include/imu_contiki.h`) |
| `contiki/lib/sensor/` | the sensor API and `sensor` (`sensor.cmake`): the LSM6DSOX's binding and the devices (`lsm6dso_sensor_contiki.c`), the single read (`sensor_read_contiki.c`), the API (`include/sensor_contiki.h`), `sensor` (`shell/sensor_shell.c`) and `sensor stream` (`shell/sensor_shell_stream.c`) with its settings (`shell/sensor_shell_os.h`) |
| `contiki/lib/telnet/` | the Telnet shell (`telnet.cmake`): the middle level's task and the process (`telnet.c`, with `shell_telnet_init()` of `common/compat/include/shell_telnet.h`) |
| `contiki/lib/zperf/` | `zperf` (`zperf.cmake`): the iperf3's client and server as protothreads (`zperf_iperf3_pt.c`), the API (`include/zperf_contiki.h`), `zperf` (`shell/zperf_shell.c`) |
| `contiki/patches/contiki-ng/` | the local patches of Contiki-NG (section "The patches of Contiki-NG") |
| `contiki/tests/` | host tests (their definitions for CTest, `host_tests.cmake`; `platform/`, `executor/`, `kv/`, `console/`, `wifi/`, `i2c_dw/`, `lsm6dso/`, `nina/`, `sock/`, `time_sync/`, `mqtt/`, `telnet/`, `zperf/`) and the fakes of the Pico SDK and the flash (`pico_fake/`) |
| `contiki/format.cmake` | the sources the targets `format` and `format-check` cover (`app/`, `lib/`, `platform/`, `tests/`; not Contiki-NG's or the Pico SDK's), in Contiki-NG's coding style (below) |

`contiki/contiki-ng` (fetched at the configuration by `contiki/contiki-ng.cmake`, which applies the patches
of `contiki/patches/contiki-ng/`), `contiki/pico-sdk` and `contiki/toolchain` (fetched at the configuration by
`contiki/pico-sdk.cmake`, which `contiki/CMakeLists.txt` includes before `project()` and which also sets `PICO_SDK_PATH` and `PICO_TOOLCHAIN_PATH`)
and `contiki/picotool` are not in Git. The fetching is shared with the FreeRTOS and ThreadX builds
(`common/chip/rp2040/port/pico_sdk/pico_sdk_fetch.cmake`); the versions are this build's.

All the C sources under `contiki/` (`app/`, `lib/`, `platform/`, `tests/`, the protothread copies of
`common/`'s waiting functions included) follow Contiki-NG's coding style (Contiki-NG's
`doc/project/Code-style.md`): `contiki/format.cmake` runs the host's `uncrustify` with Contiki-NG's
`tools/code-style/uncrustify.cfg` from the fetched tree, as Contiki-NG's `uncrustify-fix-style.sh` and
`uncrustify-check-style.sh` do (the shared `common/app/port/pico_sdk/pico_sdk_format.cmake` lists the files;
the FreeRTOS and ThreadX builds format with clang-format in the Zephyr project's style). As that document
asks, a divider line (`/*---…---*/`) follows each function, except where a section heading
(`/* Name ---…*/`) follows. uncrustify takes a pointer to a type it does not know (`uint8_t *buf`,
`socklen_t *addrlen`) inside the parentheses of `PT_THREAD()` for a multiplication: those declarations are
kept between `/* *INDENT-OFF* */` and `/* *INDENT-ON* */`.

## The patches of Contiki-NG

After the fetch, `contiki/contiki-ng.cmake` applies `contiki/patches/contiki-ng/*.patch` in the order of
their names (the form of the NuttX build's `nuttx/patches`). The names and sha256 of the applied patches are
recorded in the tree's `.git/local-patches/applied`; only when the set changes are the recorded ones
reverted, in reverse order, and the set applied again. A tree changed without a record stops the
configuration.

| Patch | What |
|---|---|
| `0001-process-call-hooks.patch` | `call_process()` and `exit_process()` of `os/sys/process.c` call `process_call_begin()` and `process_call_end()` around the call of the process's protothread (with `PROCESS_CONF_CALL_HOOKS` 1, which `contiki-conf.h` sets), for the processes' time in `ps`; Contiki-NG's energest and `PROCESS_CONF_STATS` keep no time per process |

## The platform

- The clock is the TIMER in milliseconds (`CLOCK_SECOND` 1000); the event timers are woken by one of the
  TIMER's alarms, the real-time timer has another.
- The idle wait (`platform_idle()`) is WFI with the interrupts masked, so that a poll from an interrupt
  between the main loop's check and the WFI is not lost. Around the WFI it calls `idle_os_enter()` and
  `idle_os_exit()` of `common/compat/port/pico_sdk/idle.c`, which count the idle time with the FreeRTOS
  build's arithmetic (`cpu_load_get()`, `idle_ps_window()` for `ps`, the idle LED). The levels' handlers run
  outside the WFI, so their time counts as busy.
- The start (`platform_init_stage_one()`) first starts the RAM log (`log_ram_initialize()`, the ring kept in
  the Pico SDK's uninitialized RAM across a restart), checks for a request of the NINA passthrough mode
  (`nina_passthrough_check()`, section "The NINA-W102"), then takes the record of the fatal error that ended
  the last run (`fault_boot()`), as the other builds on the Pico SDK start `main()`. On a request it runs
  the relay only, there (it does not return). The stdio comes in the second stage.
- The one stack (the processes and the interrupt handlers) is 8 KiB at the top of the scratch RAM
  (`PICO_STACK_SIZE` 0x2000, SCRATCH_Y from 0x20040000). Contiki-NG's stack check
  (`os/sys/stack-check.c`) fills it with a pattern at the start; `_stack` and `_stack_origin` are the Pico
  SDK's `__StackBottom` and `__StackTop` (`--defsym` in `contiki_ng.cmake`). Its periodic process is off
  (`STACK_CHECK_CONF_PERIODIC_CHECKS 0`); `free` reads the result, and the idle wait and each level's
  handler at its exit check the stack's bottom (see "Fatal errors"). Every interrupt nests on this stack: on
  top of the main loop (a shell command, about 2.4 KiB on the paths of the store's write and printf) one
  handler of each level, 0xc0 (`tud_task()`, about 0.3 KiB), 0x80, 0x40 and 0x00. A level runs its tasks one
  after the other, so the middle level stacks one task's chain of protothreads only (estimated with GCC's
  `-fstack-usage`: about 1.1 KiB for the middle level on the path of the MQTT transport, the sockets and the
  NINA's commands, about 0.9 KiB for the upper level on the I2C path, about 0.3 KiB for a device handler,
  each about 0.4 KiB more when it writes an error to the log, 32 bytes per exception frame; about 6.9 KiB
  with every one of them logging at once). Telnet and `zperf` do not make it deeper: the Telnet session's
  process and the `zperf` server's process are other processes of the main loop (never stacked on the USB
  session), their commands' paths are the USB session's or shallower (about 1.4 KiB on `zperf tcp upload`'s),
  and the middle level's task `telnet_service` takes about 1.2 KiB.
- The code in RAM: the other builds' mechanism (`common/app/port/pico_sdk/ram_code.cmake`, checked after the
  link) with this build's list (`contiki/app/usb-console/ram_code.cmake`: the levels, their timers, the lock,
  the Pico SDK's interrupt pend and alarms, I2C0 and its DMA, the GPIO interrupt, the LSM6DSOX's stream step and
  FIFO reads with the core's FIFO parts, the stack check (`fault_os.c`), the layer's clock, waits and
  `k_mutex` (`zephyr_kernel_os.c`, `zephyr_kernel.c`, `zephyr_mutex.c`), the acquisition's task with the
  batches and their time (`time_offset.c` and the readers of `time_sync.c` marked `__not_in_flash_func()`),
  the transport (`imu_raw_mqtt.c`, `mqtt_min_contiki.c`, `imu_raw_packet.c`, `mqtt_min.c`), the sockets
  (`nina_socket_pt.c`), the NINA's commands, requests and transfers (`nina_cmd.c`, `nina_proto_pt.c`,
  `nina_wait_pt.c`, `nina_os_contiki.c`, `nina_bus_board.c`, `nina_bus_rp2040.c`, the Pico SDK's `spi.c`);
  not ST's register functions and their protothreads, which only configure, nor the time synchronization's
  task or the name resolution).

## The compatibility layer on one thread

Contiki-NG's processes are protothreads that the main loop runs one after another on the one stack; a process
that runs cannot be left until it returns. To the layer, the main loop with every process in it is its one
thread, and the interrupt handlers are its ISRs. The primitives (`contiki/lib/compat/zephyr_kernel_os_impl.h`):

| Primitive | Here |
|---|---|
| the thread, its priority | one handle (`z_os_contiki_main`, name "main"), priority 0 |
| `z_os_thread_start()`, `z_os_thread_exit()` | `-ENOSYS`; `panic()` |
| `z_os_task_lock()`, `z_os_isr_lock()` | PRIMASK (`save_and_disable_interrupts()`), the first with a nesting count |
| the wake flag, `z_os_wait()`, `z_os_sleep()` | one flag; until it is set or the time has come, a check with the interrupts masked, then WFI (`idle_arch_wait()` in `platform.c`; the time is a level timer's wake-up), counted as idle. The interrupt handlers and the levels run meanwhile, the other processes do not |
| `z_os_wake_from_isr()` | sets the flag (an interrupt ends the WFI) |
| thread-local storage | one pointer, which a session sets to its console while it runs |
| `k_mutex` | a nesting count: no other holder can exist, so a lock never waits |
| clock | the TIMER (`rp2040_timer_us()`); ticks of 1 ms |
| `Z_OS_ASSERT()` | `app_assert_failed()` of the fatal error exit (file and line), as the FreeRTOS build's `configASSERT()` |

Of `common/`, the build adds the files that need no thread of their own, unchanged
(`contiki/lib/compat/compat.cmake`, `contiki/lib/shell/shell.cmake`):

| Added | Not added (why) |
|---|---|
| `compat/kernel_generic/zephyr_kernel.c`, `zephyr_mutex.c` | `compat/zephyr_init.c` (its `k_uptime_get()` is in `contiki/lib/compat/zephyr_kernel_os.c`), `zephyr_work.c`, `zephyr_rtio_workq.c` (work queue threads) |
| `compat/port/pico_sdk/zephyr_sys_clock.c`, `zephyr_hwinfo.c`, `shell_stdio.c`, `stdio_wrap.c`, `fault.c`, `idle.c` (the idle time and the LED), `compat/log/fault_record.c` | `irq_stack.c` (the interrupt stack for the FreeRTOS build's `ps`; the one stack is the stack check's) |
| `compat/shell_engine/cli.c`, `getopt_state.c`, `shell_console.c`, `shell_engine.c`, `shell_argv.c` | `compat/shell_engine/shell_serial.c` (the session's thread; replaced by `contiki/lib/shell`), `shell_telnet.c` (two threads; replaced by the copy in `contiki/lib/telnet`) |
| `compat/shell_cmd/zshell.c`, `subcmd.c`, `fnmatch.c`, `getopt.c`, `getopt_long.c` | `compat/sensor_shell_stream.c` (a thread; replaced by the copy in `contiki/lib/sensor`) |
| `compat/zperf_iperf3.c` (for its JSON only: its client and server are called by nobody and the linker drops them (`--gc-sections`, checked in the map)) | `shell/zperf/zperf_shell.c` (it waits in the handlers; replaced by the copy in `contiki/lib/zperf`) |
| `compat/log/log_ram.c`, `log_ring.c` | |
| `shell/kernel/kernel_shell.c` (its `sleep`, `free`, `reboot` and `bootsel` are not in the table), `shell/kernel/port/pico_sdk/kernel_shell_pico_sdk.c` (`ps` and `version`; `ps`'s OS part is `contiki/lib/shell/kernel_shell_pico_sdk_os.c`), `shell/dmesg/dmesg_shell.c` | |
| the sensor (`contiki/lib/sensor/sensor.cmake`): `compat/zephyr_device.c` (the devices `i2c0` and `lsm6dsox`), `compat/sensor_default_rtio.c` (the default decoder; its iodev and fallback are not referenced and the linker drops them), `compat/zephyr_sensor_clock.c`, `drivers/lsm6dso/port/zephyr/lsm6dso_decoder.c` | `shell/sensor/sensor_shell.c`, `port/generic/sensor_shell_os.c` (they wait in the handler; replaced by the copies in `contiki/lib/sensor`), `drivers/lsm6dso/port/zephyr/lsm6dso_sensor.c`, `lsm6dso_rtio.c`, `lsm6dso_rtio_stream.c` (they wait; the same) |
| `app/app_main.c` (its first log line, the store's mount, the calibration's lookup (`CONFIG_APP_IMU`), the time synchronization's init and the automatic connection (`CONFIG_WIFI_PROFILE`); the other modules it starts are not built) | `app/app_init.c` (it starts the threads; `console.c` calls its start of the Wi-Fi credentials and of `wifi` in the same order) |
| the key-value store with the functions of `compat/port/pico_sdk/kv.cmake` (`zephyr_flash_kv.c`, the copies of Zephyr's settings, NVS and CRC-8, `chip/rp2040/rp2040_flash_kv.c`, `chip/rp2040/port/pico_sdk/rp2040_flash_kv_os.c`, the linker script parts), `services/kv/port/pico_sdk/kv_store.cmake` (`kv_store.c`, `port/generic/kv_store_wipe.c`) and `shell/kv/port/pico_sdk/kv_shell.cmake` (`kv_shell.c`, `compat/lib/utils/hex.c`) | |
| Wi-Fi (`contiki/lib/wifi/wifi.cmake`, with the options of the other builds' `compat/port/pico_sdk/wifi.cmake` and `shell/wifi/port/pico_sdk/wifi_shell.cmake`): `compat/net_offload/zephyr_net_if.c`, `compat/zephyr_wifi_utils.c`, `compat/wifi_credentials.c`, `wifi_credentials_backend_settings.c`, `shell/wifi/wifi_credentials_shell.c` (`wifi cred`), `shell/net/ifconfig_shell.c` | `compat/zephyr_net_mgmt.c`, `zephyr_wifi_mgmt.c`, `net_offload/zephyr_net_init.c`, `drivers/nina/port/zephyr/nina_net.c`, `services/wifi_profile/wifi_profile.c`, `shell/wifi/wifi_shell.c` (threads, or waits in a handler: replaced by the copies of `contiki/lib/wifi`) |

The sessions read `common/compat/internal/cli.h` (the line editor), through `contiki/lib/shell/include/shell_session.h`.

## The levels (interrupt executors above the main loop)

The order of the other builds (acquisition > network > shells, every device interrupt above them all) is made
without threads, as the Embassy build's `InterruptExecutor` makes it (`embassy/app/usb-console/src/irq.rs`):
the acquisition (the upper level) and the network (the middle level) run protothreads inside the handlers of
two of the RP2040's spare interrupts, the shells run in processes of the main loop.

The interrupts and their priorities (`contiki/platform/irq-priorities.h`; the Cortex-M0+ has four levels,
0x00 the highest):

| Interrupt | Priority | What |
|---|---|---|
| `TIMER_IRQ_0` | 0x00 | alarm 0: the event timers' wake-up (`clock.c`) |
| `TIMER_IRQ_1` | 0x00 | alarm 1: the real-time timer |
| `TIMER_IRQ_2` | 0x00 | alarm 2: the levels' timers (`wtimer.c`) |
| `TIMER_IRQ_3` | 0x00 | alarm 3: the Pico SDK's alarm pool |
| `USBCTRL_IRQ` | 0x00 | TinyUSB's handler (takes the events and pends stdio_usb's interrupt, below) |
| `I2C0_IRQ` | 0x00 | moves the bytes of I2C0's transfers |
| `DMA_IRQ_1` | 0x00 | the end of I2C0's DMA reads and of SPI1's (the NINA's) DMA receive (shared handlers) |
| `IO_IRQ_BANK0` | 0x00 | the GPIOs' edges: the LSM6DSOX's INT1 (GPIO24), the NINA's READY (GPIO10) and IRQ line (GPIO2) |
| 26 (`SPARE_IRQ_0`) | 0x40 | the upper executor |
| 27 (`SPARE_IRQ_1`) | 0x80 | the middle executor |
| 31 (`SPARE_IRQ_5`) | 0xc0 | stdio_usb's worker (TinyUSB's `tud_task()`; `PICO_STDIO_USB_LOW_PRIORITY_IRQ=31`, set to 0xc0 by `platform_init_stage_two()`) |
| thread mode | below | Contiki-NG's main loop and the idle wait |

Every device interrupt is at 0x00 (`PICO_DEFAULT_IRQ_PRIORITY=0x00`), one level as in the RTOS builds: they
do not interrupt each other, and each only moves data and wakes.

The tasks and processes (and the other builds' threads they stand for):

| Level | Name | What | Other builds |
|---|---|---|---|
| upper (0x40) | `imu_stream` | the IMU acquisition (`contiki/lib/imu/imu_stream.c`) | the stream thread and the FIFO worker |
| upper (0x40) | `sensor_stream` | the request and the steps of `sensor stream` (`contiki/lib/sensor/shell/sensor_shell_stream.c`) | the FIFO worker |
| middle (0x80) | `nina_wifi` | the NINA's start, then the Wi-Fi task (connection requests, scans, the link's check every 2 s) (`contiki/lib/wifi/nina_net.c`) | `nina_wifi_tid` and `iface_init()` |
| middle (0x80) | `imu_raw_mqtt` | the MQTT transport (`contiki/lib/mqtt/imu_raw_mqtt.c`) | the `imu_raw_mqtt` thread |
| middle (0x80) | `time_sync` | the time synchronization (`contiki/lib/time-sync/time_sync.c`) | the `time_sync` thread |
| middle (0x80) | `telnet_service` | Telnet's listening, the clients' accept, refusal and reads, the connection's end (`contiki/lib/telnet/telnet.c`) | the `telnet_service` thread |
| main loop | `console` | the USB session, the start (`console.c`) | the shell's thread, the thread "main" |
| main loop | `net_mgmt` | calls the network events' callbacks (`contiki/lib/wifi/net_mgmt.c`) | `net_mgmt` |
| main loop | `wifi_stored` | the connection with the stored credentials (`wifi cred auto_connect`, the automatic connection) (`contiki/lib/wifi/wifi_mgmt.c`) | in the calling thread |
| main loop | `wifi_reconnect` | the automatic connection (`contiki/lib/wifi/wifi_profile.c`) | `wifi_reconnect_tid` |
| main loop | `sensor_shell` | prints the batches of `sensor stream` (`contiki/lib/sensor/shell/sensor_shell_stream.c`) | `sensor_shell_tid` |
| main loop | `shell_telnet` | the Telnet session (`contiki/lib/telnet/telnet.c`) | the `shell_telnet` thread |
| main loop | `zperf_server` | the iperf3 server of `zperf tcp download` (`contiki/lib/zperf/zperf_iperf3_pt.c`) | `zperf_server_tid` |

### The executors (`contiki/platform/executor.h`)

- A static table of tasks per level (`EXECUTOR_TASKS_MAX` 8); a task is a protothread and one wake bit.
- A wake (`executor_task_wake()`) sets the bit and pends the level's interrupt; it may be called from
  anywhere (a device handler, another level, the main loop).
- The handler (`executor_run()`) takes the word of wake bits and clears it with the interrupts masked, runs
  the woken tasks in the table's order, and does it again until no bit is set. A wake while it runs (by the
  task itself, by an earlier task, from a level above) is run in the next round, so none is lost: the idea
  of TSCH's `tsch-slot-operation.c` (protothreads in an interrupt) and of Embassy's `InterruptExecutor`.
- An ended task (`PT_ENDED`) is not run until `executor_task_start()` starts it again;
  `executor_current()` is the innermost running task (NULL in the main loop).
- At its exit the handler checks the stack's bottom 32 bytes (`fault_os_stack_check()`, as the idle wait).
- `executor_lock()` and `executor_unlock(key)` (nested by the key) hold the levels off for a short section of
  the main loop that a level's task shares: while the flag is set a level's handler runs no task, and the
  wakes that come meanwhile stay and run at the unlock, which pends the levels that have any. The device
  interrupts go on. Used for the IMU's counters, the transport's queue and the sensor core's state. The
  NVIC's enable bits are not used for it: the Pico SDK's `irq_set_enabled()` clears a pending interrupt
  when it enables one, which would lose a wake.

### The wakers (`contiki/platform/waker.h`)

One form for whoever waits: `waker_current()` is the level's task inside one, else the running process;
`waker_wake()` wakes the task (bit and pend) or polls the process (`process_poll()`, safe from an
interrupt). The I2C semaphores, the level timers and the lock all keep the waiter's waker and wake it, so the
same protothread can be waited on from any level and from the main loop. Outside a process (the main loop
between the processes, the start before they run) it is nobody: Contiki-NG leaves the last process in
`PROCESS_CURRENT()` after it returns, so the context of `ps`'s accounting (`IDLE` outside the processes)
tells them apart. Nothing waits there.

### The level timers (`contiki/platform/wtimer.h`)

Microsecond timers on the TIMER's alarm 2. Unlike the event timers (milliseconds, events to processes) a
level's task can wait on them.

- `wtimer_set(t, at_us)` wakes the current waker at `at_us`; `wtimer_set_waker()` names the waker;
  `wtimer_stop()` takes it off.
- One list in the order of expiry and one alarm. The alarm's handler marks and wakes the timers that are
  due and sets the next alarm, again at once when that time has passed. A timer already due when it is set
  is marked expired without a wake.
- The waiter: `PT_WAIT_UNTIL(pt, done || wtimer_expired(&t))`.

### The lock (`contiki/lib/fair-mutex/fair_mutex.h`)

The first-come lock for one driver (I2C0, for one) used from several levels. It has no owner to boost (no
priority inheritance); a waiter queues its own `struct fair_mutex_waiter` (an intrusive list).

- `FAIR_MUTEX_LOCK(pt, m, w)` takes it when it is free, else queues at the tail and waits until it is handed
  over.
- `fair_mutex_unlock(m)` hands it to the head of the queue (sets its `owner`) and wakes its waker: an upper
  level that comes later does not take it before those queued first.
- `fair_mutex_try_lock(m)`.
- No limit of waiters (each waiter brings its element): a task of an interrupt level could not wait for room
  in a full queue without spinning its level and stopping those below.

The caller runs the driver's protothread itself (`PT_SPAWN()`) and the lock gives the exclusion: no thread
and no level of the driver's own.

### The run time (`ps`)

`ps` has the Embassy build's form with the FreeRTOS build's columns (NAME, STATE, PRIO, STACK FREE, CPU).
The rows are the upper level's tasks, the middle level's, the main loop's processes (in the order of their
first call), `IDLE`, and `(stack)` for the one stack (the value of `free`'s stack line; the other rows'
STACK FREE is `-`). PRIO is the level (2 the upper, 1 the middle, 0 the main loop), STATE is X (what called
`ps`), R (woken or polled) or B (waiting). The legends of STATE and PRIO and the FreeRTOS build's
`cpu_active` line follow.

- `executor.c` counts the time: it keeps the current context (a task, a process, or the main loop outside
  both) and at each change adds the TIMER's microseconds since the previous change to the context that ran.
  A level's handler changes it around each task's run, a process's call changes it in the hooks of the
  patch of Contiki-NG (`process_call_begin()`, `process_call_end()`). What preempts (the upper level over
  the middle one, a level over the main loop) counts its own time and gives the context it found back, so
  that time is not in the preempted one's (as FreeRTOS's run time counts). The device interrupts' handlers
  count in the context they interrupted (as in the FreeRTOS and Embassy builds). The main loop outside the
  processes (the kernel's work and the idle WFI) is `IDLE`.
- `executor_ps_list()` takes the counts and starts them again, so each row is the time since the previous
  `ps` (since the start for the first). All the rows are taken at once with the interrupts masked, and their
  sum is the CPU share's denominator (as the FreeRTOS and ThreadX builds' run-time total). Up to 16 processes are counted apart; the ones past them, and the
  tasks and processes that have ended since the previous list, are the row `(other)` (not shown when 0).
  The rows' CPU adds up to 100 %, but for the rounding down.
- Always counted (as in the FreeRTOS and Embassy builds). Each change is a TIMER read and an addition with
  the interrupts masked; the whole of `executor.c` is in RAM. Estimate (not measured): under 1 µs a change,
  two for each run of a level's task and each call of a process (a process also looks up a table of up to
  16).

## I2C0

`contiki/lib/i2c-dw`. I2C0 is on GPIO12/13 (no pulls), Fast-mode Plus (about 1.4 MHz) by default, with DMA
reads (`DMA_IRQ_1`). The shared core (`common/drivers/i2c_dw/i2c_dw.c`) is built as it is, and only the parts
that wait are copied as protothreads.

| From `common/`, as it is | Written for this build |
|---|---|
| `drivers/i2c_dw/i2c_dw.c` (the core: timing values, message assembly, STOP and RESTART, errors and abort, recovery, zero-length messages, the DMA threshold, the speeds, on the `i2c_dw_os.h` boundary), `internal/`, `include/` | `i2c_dw_os_impl.h` (the boundary: a semaphore is a count that keeps a waker, time in microseconds; the primitives that would wait stop the build if used) |
| `drivers/i2c_dw/port/pico_sdk/i2c_dw_dma_os_rp2040.c` (the DMA boundary) | `i2c_dw_instance.h` (the I2C0 instance; protothread copies of the core's waiting functions: `transfer`, the DMA read, the DMA stop; the transfer and configure entries) |
| `shell/i2c_dma/i2c_dma_shell.c` (`i2c_dma`, which does not wait) | `include/i2c_dw_contiki.h` (the API), `i2c_dw_board.c` (reset and pins) |
| | `shell/i2c_shell.c` (a protothread copy of `common/shell/i2c/i2c_shell.c`) |

- A transfer: `PT_SPAWN(pt, &xfer->pt, i2c_dw_i2c0_transfer(xfer, msgs, num, addr))`; the caller keeps the
  `struct i2c_dw_xfer` (104 bytes) across the wait. The entry checks (NULL, none, STOP on the last message,
  ready, the address, 10-bit, a length without a buffer) are the C's, in its order. The result is
  `xfer->ret`; `i2c_dw_i2c0_configure()` sets the speed.
- The waits: 1,000,000 µs for a transfer, 1000 µs for an abort, 1 s for a DMA read, 1 ms steps up to 100 ms
  while a DMA stop or an abort is watched: exact microseconds, as in the Embassy build, not ticks.
- The exclusion is the `fair_mutex` (in place of the core's `bus_lock`); a transfer may be called from the
  upper level, the middle level and the main loop.
- The host tests check that the bus behaves as the C (the order and values of the register accesses, the
  results, the bytes read, the DMA counters, the quarantine): see "Host tests".
- The commands `i2c` (scan, read, read_byte, direct_read, write, write_byte, recover, speed) and `i2c_dma`
  (mode, stats), with the FreeRTOS build's syntax and output. What waits is a protothread, its state in the
  session's `SHELL_PT_STATE` (240 bytes; `SHELL_PT_STATE_SIZE` is 256).

## The LSM6DSOX

`contiki/lib/lsm6dso`. The sensor is on I2C0 at 0x6a with INT1 on GPIO24 (rising edge, `IO_IRQ_BANK0`), with
the board's devicetree values (8 g, 2000 dps, high-performance modes, both sensors off until a start). The
shared core is built as it is; the functions that wait are copied as protothreads.

| From `common/`, as it is | Written for this build |
|---|---|
| `drivers/lsm6dso/lsm6dso.c` (the core: the rates' and gains' tables, the calibration in use, the FIFO's state and counters, the gyro bias's tracking; only what does not wait is called), `lsm6dso_fifo.c` (the FIFO words), `lsm6dso_cal.c`, `lsm6dso_stream.c` (the request, the stop's request, the watermark, INT1's handler; not `lsm6dso_stream_run()`), `internal/`, `include/`, `port/` | `lsm6dso_os_impl.h` (the boundary: the core's mutexes are `executor_lock()`, the spinlock is PRIMASK, the work item a flag and the task to wake; the core's own waits stop the link if used), `lsm6dso_stream_req_impl.h` (a request is the user's `struct lsm6dso_stream_live`: the buffer and the step's outcome) |
| ST's `lsm6dso_reg.c` (fetched by `lsm6dso_STdC.cmake`, `-w` as in the other builds) | `lsm6dso_bus.c` (ST's `read_reg` and `write_reg` on the replaying bus) |
| `compat/port/pico_sdk/gpio_os_rp2040.c` (the GPIO interrupt) | `lsm6dso_pt.c` (the start, the rates, the ranges, the single read, the gyro bias at rest, the FIFO's start, pause and stop, INT1's route), `lsm6dso_fifo_pt.c` (the FIFO's status and read, the timestamp's read: from RAM), `lsm6dso_stream_pt.c` (`lsm6dso_stream_run()` as one step) |
| | `lsm6dso_board.c` (the instance, its start, INT1), `include/lsm6dso_contiki.h` (the API) |

- ST's functions run on a bus that replays: the function (`lsm6dso_xl_data_rate_set()`, a read, a change and
  a write, for one) is called, and the first transfer it asks for that has not been made is made by the
  caller's protothread on I2C0; then the function is called again from the start, and the transfers made so
  far are replayed from the log (32 entries, writes of up to 15 bytes as the other builds' bus), until it
  asks for none. ST's functions depend only on their arguments and the bytes read, so they take the same
  decisions each time. A function of n transfers runs n + 1 times; only the configuration uses them (the
  FIFO's reads go to I2C0 directly). The Embassy build rewrote ST's functions instead; here
  `lsm6dso_reg.c` stays as it is.
- The device's lock (`fair_mutex`) is held across an operation's transfers, where the C holds its
  `fifo_lock` across the call; the core's state is changed under `executor_lock()`, so the shared functions
  that read it (`lsm6dso_get_fifo_stats()` and the like) see each change whole. The gyro bias's reading at
  rest takes the bias's lock around each change only, not across its sleeps (the C holds it through the
  measurement, so an `imu cal reload` waits for its end). A reload meanwhile restarts the tracking's counts
  from the new calibration, so the measurement keeps whether it saw an update or a refusal at all, for the C's
  results (success, `-ERANGE`, `-EAGAIN`).
- Sleeps are level timers (exact microseconds).
- The start (`lsm6dso_contiki_initialize()`) runs in the process "console" after I2C0's, before
  `app_main()`: "Initialize device lsm6dsox@6a" and "chip id 0x6c" in `dmesg`, as in the other builds. The
  process waits for it (about 1 ms on the board). A failure is logged ("failed to initialize chip") and
  leaves the device not ready; `imu` then says so.
- INT1's rising edge calls `lsm6dso_stream_int1()`, which marks the stream's work pending and wakes the task
  that submitted the request.

## The IMU acquisition

`contiki/lib/imu`, with the command `imu` (`start`, `stop`, `status`, `cal [reload|zero]`).

| From `common/`, as it is | Written for this build |
|---|---|
| `services/imu`: `internal/imu_raw_batch.c`, `internal/imu_raw_packet.c`, `imu_raw_time.c`, `internal/imu_tick_clock.c`, `internal/imu_raw_queue.c`, `imu_cal_codec.c`; `compat/libc_net/inet.c` (`inet_pton()`, `inet_ntop()`) | `imu_stream.c` (a copy of `services/imu/imu_stream.c`: the same constants, settings, counters, checks and order, its waits as protothreads), `imu_cal.c` (`imu_cal.c` on this build's device), `shell/imu_shell.c` (a copy of `shell/imu/imu_shell.c`; `start` and `cal zero` as protothreads), `include/imu_contiki.h` |

- One task on the upper level does what the other builds' stream thread and FIFO worker do, as the Embassy
  build: it waits for whichever comes first of the stream's work (INT1, the submit), the stream's poll (20 ms
  after a step that has not ended it), the stop, or the next report, time point or flush; it runs the
  stream's step itself and consumes its batch at once. So there is no completion queue
  (`dropped_completions` and `bufferless_completions` stay 0) and one buffer (a FIFO's worth, 3.6 KiB).
- The start (`imu_stream_start_pt()`) runs in the shell's process: the settings from the key-value store,
  the sensor's rates and watermark, the session's counter written back, the transport's start; then it hands
  the run to the task with a flag and a wake. The task never calls the store. The counters are copied by
  the main loop under `executor_lock()`; `cpu_active` is `cpu_load_get()`, as in the other builds on the
  Pico SDK.
- The stop: the stop's request, then the steps (the batching paused, the rest read, the end) at the stream's
  poll, as the C's worker reschedules itself, 2 s at most; a stream that has not ended by then is cancelled and no start is taken until a restart.
- An overrun or an I2C error ends the stream; the task starts it again in a new epoch (`recoveries`), as in
  the other builds.
- The batches go into the transport's queue through `imu_raw_mqtt_submit()`, called in the task by
  `imu_raw_batch.c` (see "The MQTT transport"). Before it starts the FIFO, the task looks at the transport's
  connection every 20 ms for up to 3 s, as the C does. The transport's stop (`imu_raw_mqtt_stop_pt()`) is
  waited for with `PT_SPAWN()` at the task's end and in a cancelled start; its state is in the task's and the
  start's state structures.
- The key-value store may be written while a measurement runs, as in the FreeRTOS and Embassy builds. A
  sector's erase holds the interrupts off for 34-40 ms, and the FIFO (512 words, about 13,300 words a second
  at 6667 Hz) is full after about 38 ms: an erase can cause an overrun, which starts a new epoch.

## The NINA-W102

`contiki/lib/nina`. SPI1 (SCK GPIO14, TX GPIO11, RX GPIO8, 8 MHz, mode 0), CS GPIO9, READY GPIO10 (input,
pull-up, 0 when ready), RESET GPIO3, the IRQ line GPIO2 (the module's events, rising). The shared core's
headers (`common/drivers/nina`), what does not wait, and the board part (`port/pico_sdk/nina_bus_rp2040.c`:
SPI1 and the pins) are used as they are; the functions that wait are copied as protothreads.

| From `common/` as it is | Written for this build |
|---|---|
| `drivers/nina/include/`, `internal/` (the types and constants of `nina_proto.h`, `nina_wait.h`, `nina_wifi.h`, `nina_sock.h`), `port/nina_bus.h`, `port/pico_sdk/nina_bus_rp2040.c` (SPI1, CS, READY, RESET, the IRQ line), `port/pico_sdk/nina_board_rp2040.h`, `nina_bus_dma_rp2040.h` | `nina_proto_pt.c` (a command and its reply, the READY waits, the reset at the first request, the capability probe), `nina_wait_pt.c`, `nina_wifi_pt.c` (the Wi-Fi operations and the Wi-Fi task), `nina_cmd.c` (the socket and resolver commands), `include/nina_contiki.h` (the API) |
| | `nina_os_contiki.c` (the kernel services: each wait split into its start and its end, so that a protothread of any level waits; the sleeps on the microsecond level timers) |
| | `nina_bus_board.c` (`nina_bus_dma_rp2040.h`: SPI1's DMA with a shared `DMA_IRQ_1` handler; the `IO_IRQ_BANK0` interrupts of the READY and IRQ lines) |
| | `shell/nina_shell.c` (a copy of `common/shell/nina/nina_shell.c`; `nina version` is a protothread) |

- A request is a protothread on the caller's state (`struct nina_request`, `struct nina_wifi_call`), run with
  `PT_SPAWN()` from any level or the main loop. The module's commands queue in order on the NINA lock
  (`fair_mutex`).
- Transfers: below 64 bytes the CPU reads and writes; from 64 bytes the DMA does both, and the end of the
  receive channel (`DMA_IRQ_1`) wakes the waiter. The limit is (3 + length / 256) ms from the
  transmit's start (a higher level that runs before the start does not shorten the transfer's time); past it the channels
  are aborted and the transfer fails with `-EIO` ("SPI1 DMA did not end in N ms" in the log). Without DMA
  channels, or with channels that do not stop, every later transfer is polled. The channels are claimed
  after I2C0's.
- The READY waits: the interrupt of the wanted edge (falling for ready, rising for busy) is enabled before
  the wait (an edge left from before is dropped); the edge or the time wakes the waiter, and the interrupt
  is turned off after it. The IRQ line's rising edges are counted and wake every event waiter (for the
  sockets' events).
- The middle level's task `nina_wifi` starts the module (its reset at the first request, about 760 ms, the
  MAC address, the capability probe); the process "console" goes on without waiting for it. A module that
  does not answer only fails that request, and nothing is logged (as in the other builds; the MAC address
  stays 00:00:00:00:00:00).
- `nina version` and `nina passthrough` have the FreeRTOS build's syntax and output.
- The passthrough mode (`common/drivers/nina/include/nina_passthrough.h`): `nina passthrough confirm`
  prints two lines, waits 100 ms (an event timer in a protothread; the USB interrupt sends the last line),
  and `nina_passthrough_request()` leaves the request in the watchdog's scratch registers and restarts the
  board. When the next start's `platform_init_stage_one()` finds it (`nina_passthrough_check()`), it runs
  `nina_passthrough_run()` after `fault_boot()` and starts neither the kernel, the processes, the levels
  nor the other devices. The relay is the shared files of the other builds on the Pico SDK, unchanged
  (`nina_passthrough.c`, `port/pico_sdk/nina_passthrough_os.c`, `nina_passthrough_bus_rp2040.c`).
  `nina_passthrough_os.c`'s TinyUSB callback `tud_cdc_line_state_cb()` is compiled as
  `nina_passthrough_os_line_state_cb` by `nina.cmake`, and `console.c`'s `tud_cdc_line_state_cb()` calls
  it first (it does nothing outside the mode). `tinyusb_device` is not linked (stdio_usb's TinyUSB is
  used; linking it turns stdio_usb's `tusb_config.h` off).

## Wi-Fi

`contiki/lib/wifi`. The commands are `wifi` (`scan`, `connect`, `disconnect`, `status`,
`cred add|delete|list|auto_connect`) and `ifconfig`, with the FreeRTOS build's syntax and output. The other
builds use Zephyr's net_mgmt and Wi-Fi management (the layer's threads and waits in the handlers); here the
same checks and results come in the same order from protothreads.

- The interface is the layer's (`zephyr_net_if.c`, under the interrupts' lock, so any level may change it),
  registered at the start with the MTU 1500 and dormant. The core's operations (the address, dormant, the
  connection's result, the disconnection) change it and raise the events as the Zephyr binding
  (`drivers/nina/port/zephyr/nina_net.c`) does.
- The requests (`wifi_mgmt_scan_pt()`, `_connect_pt()`, `_disconnect_pt()`, `_iface_status_pt()`): the layer
  handler's checks, `nina_net.c`'s checks, then the core's protothread, in the C's order and with its
  results (one difference: only a NULL interface gets `-ENOTSUP`).
- Events: the process `net_mgmt` calls the callbacks from a queue of 5 that anything may fill; a full queue
  drops the event (the C waits 10 ms before it drops).
- The stored credentials: `wifi_cred/<n>` in the key-value store (the Zephyr build's format;
  `wifi_credentials.c` and its settings backend as they are). The start's order is the FreeRTOS build's:
  `wifi_credentials_init()` mounts the store, so the `fs_nvs` lines of `dmesg` come before "USB console
  started". `kv wipe confirm` also empties the credentials' cache (`CONFIG_WIFI_CREDENTIALS`). Only the
  processes call the store (the level tasks never do).
- `wifi cred auto_connect` (`NET_REQUEST_WIFI_CONNECT_STORED`): the shared `wifi_credentials_shell.c` calls it
  in its handler, so the request goes to the process `wifi_stored` and 0 comes back (as the C returns 0
  whatever the result). The process asks for a connection with each stored network in turn until one is
  accepted; the credentials are cleared after use. The C reads the stored list at the request; here the
  process reads it as it asks for each network (it keeps no copy of the list), so a `wifi cred add|delete`
  just after the request takes effect in the connection.
- The automatic connection (`wifi_profile.c`, a copy of `common/services/wifi_profile/wifi_profile.c`),
  started by `app_main()`: after a reconnect request (at the start, when the driver finds the link lost, `wifi cred auto_connect`) it waits 4 s, connects with the
  stored credentials, and while there is no address tries again every 32 s (a check each second).
  `wifi disconnect` stops it until the next connection request. The C's semaphore (a count of at most 1)
  is a flag that the middle executor's Wi-Fi task raises; the process reads and lowers it at once with the
  interrupts off (a request between the two is not lost).
- What starts after a connection (the time synchronization, the automatic connection) adds a callback of
  `NET_EVENT_WIFI_CONNECT_RESULT` to `net_mgmt`. As in Zephyr, a callback is added in front and the last added
  is called first (the time synchronization is added in `app_main()` before the automatic connection, so it
  is called after it: the FreeRTOS build's order). The MQTT transport takes no events; it reads the gateway
  at each connection.
- What `wifi` waits for runs in protothreads. The request's state (about 290 bytes) does not fit in a
  session's state (256 bytes), so one is static and taken in turn with a `fair_mutex` (two sessions' `wifi`
  run one after the other).

## The sockets

`contiki/lib/sock`: the other builds' socket offload (the table and one pass of
`common/drivers/nina/nina_sock.c`, the loops and waits of `port/zephyr/nina_socket.c`, and `nina_dns.c`) as
one layer of protothreads, run with `PT_SPAWN()` on the caller's `struct nina_socket_call` from any level or
the main loop (`include/nina_socket_contiki.h`). The module's commands are `contiki/lib/nina`'s
`nina_cmd_*_pt()`. The commands, parameters, checks, order, constants, deadlines, clock reads and errors are
the C's.

- A socket is an index of the module's table (`g_nina_sockets`, 10 entries); there is no descriptor table.
  A call on a closed socket fails with `EBADF`, as `zsock_*()` fails before the offload.
- The table lock (`contiki/lib/fair-mutex`) is held for one pass only, never across a wait; the order is
  "table, then NINA". Each pass checks under it that the socket was not closed since the call found it (its
  generation): `EBADF` before the call's first wait, `EINTR` after one. Another task's close does not end a
  wait early. The send turn is also looked at and taken under it.
- `sendmsg` joins the iovecs into one buffer (`NINA_TCP_MAX_IO` + 3 bytes, aligned to 4) and sends them
  with one command, as the C does: the copy starts 0 to 3 bytes in, where the largest iovec keeps the low two
  bits of its address, because the bootrom's `memcpy()` copies words only between addresses with the same
  two low bits.
- The layer does not watch the Wi-Fi (as in the C, the module's commands report the loss). The name
  resolution (`nina_dns_getaddrinfo_pt()`) puts its result in the caller's structure.

## The time synchronization

`contiki/lib/time-sync`, with `ntp status` and `date` (both from `common/shell`, as they are): a copy of
`common/services/time_sync/time_sync.c` whose thread is the middle level's task `time_sync`, with the C's
constants, order, checks and results.

| From `common/`, as it is | Written for this build |
|---|---|
| `services/time_sync/internal/time_offset.c`, `shell/ntp/ntp_shell.c` (`pico_sdk_ntp_shell()` through `contiki_common()`) | `time_sync.c` (a copy of `time_sync.c`), `time_sync_net.c` and `time_sync_net.h` (the Wi-Fi's connect and disconnect results, the default gateway), `include/time_sync_contiki.h` (the task's start) |

- The task waits for a request (the C's `sync_request`, a flag here) that the Wi-Fi's connect result (a
  `net_mgmt` callback) gives. While connected: the server (the default gateway, or the name of
  `CONFIG_NINA_NTP_SERVER` resolved by the module), a UDP socket, a new estimate, then one exchange every
  `CONFIG_NINA_NTP_INTERVAL_MS` (2 s) until the connection's generation changes. An error closes the socket
  and tries again 5 s later or at the next event.
- The exchange: the request, then the reply read without waiting (`MSG_DONTWAIT`) every 1 ms until it
  matches, for at most 250 ms of uptime. The waits are the level timers (exact microseconds; the C's
  `k_sleep()` waits one tick more). A request sent short is `-EIO` (as the Embassy build).
- The lock (the C's `sync_lock`) is `executor_lock()`. Only the task writes; the upper level's acquisition
  task and the main loop (`ntp status`) read. Neither level runs a task while it is held, so a read on the
  upper level never sees half an update and never waits. The readers the acquisition calls for each batch
  and time point (`time_sync_mono_us()`, `time_sync_unix_us()`, `time_sync_estimate_us()`) are in RAM.
- The start: `app_main()` calls `time_sync_init()` (the callback's registration), then the process "console"
  starts the task. `net_mgmt` delivers events only after the process "console" returns, and a request stays
  in its flag, so none is lost.

## The MQTT transport

`contiki/lib/mqtt`: a copy of `common/services/imu/imu_raw_mqtt.c` as protothreads, whose sending thread is
the middle level's task `imu_raw_mqtt`, with the C's constants, topics, packets, order, counters and log
lines.

| From `common/`, as it is | Written for this build |
|---|---|
| `services/imu/internal/mqtt_min.c` (the MQTT client), `imu_raw_status.c` (the JSON) | `imu_raw_mqtt.c` (a copy of `imu_raw_mqtt.c`), `mqtt_min_contiki.c` (`mqtt_min.c`'s socket layer and the replay of the API's calls), `include/imu_raw_mqtt_contiki.h`, `include/mqtt_min_contiki.h` |

- The task waits for a start, connects (the address of `imu.host`, or the default gateway read again for
  each attempt: `-ENETUNREACH` while there is none), then loops: the info when pending, the status every
  second or at once on a change of state, one batch from the queue, the broker's input and the keep-alive
  every 100 ms, 5 ms of sleep when the queue was empty. A failure aborts the connection and is counted,
  logged once for each kind in a row, and the next attempt follows 1 s later. The waits are exact on the
  level timers (the C's `k_sleep()` waits one tick more).
- `mqtt_min.c` is used unchanged. Its socket layer is a set of blocking calls (`socket`, `connect`, `send`,
  `sendmsg`, `recv`, `close`), so `mqtt_min_contiki.c` makes each API call (connect, publish, input,
  keep-alive, abort) a protothread that runs the call again from its beginning: at a socket call with no
  result yet it notes the call and returns, completes it with `contiki/lib/sock`'s protothread, notes the
  result and runs the API call again; a noted call returns its noted result. An API call is run until it
  needs no further socket call. There are 24 records besides a close; a send taken in more pieces fails with
  `-ENOBUFS` without reaching the sockets (a failed send: the client closes and connects again).
- The locks: the queue, the acquisition's reports and the publish counters are shared by the acquisition's
  task (upper level: `imu_raw_mqtt_submit()`, the reports, the stop), the sender (middle level) and the main
  loop (the start, the counters), all with `executor_lock()`. As in the C, a put and a take copy the batch
  (2.4 KiB) inside it.
- The start (`imu_raw_mqtt_start()`) gets `imu.host` and `imu.port`, which `imu start` reads from the store in
  the main loop. The acquisition's task waits up to 3 s for the connection (as the FreeRTOS build). The stop
  is `imu_raw_mqtt_stop_pt()`: it waits for the rest of the queue and the status "stopped" to be sent,
  looking every 10 ms for up to 500 ms, and the connection is closed.
- One batch's publish is `mqtt_min.c`'s `sendmsg` (two iovecs: the header and the payload), joined by the
  socket layer into one NINA send command (two SPI exchanges, the request and the reply; the payload by
  DMA): as many as the C (the sockets' and the NINA's differential tests compare the SPI bytes and how the
  transfers are split).

## The key-value store

The store is the other builds': the last 8 KiB of the flash, in the Zephyr build's format (NVS with the
settings' entries), added with the shared cmake functions as they are, so the values another build stored
(calibration, `imu.port`, `imu.session`, the Wi-Fi credentials) are read as they are and stay. The
linker script keeps the image out of the area (the parts of `common/chip/rp2040/port/pico_sdk/ld` that
`kv.cmake` adds).

- The start: the process "console" finds the area's bounds in the linker script
  (`flash_kv_os_initialize()`, no flash access) and then runs `app_main()`, which mounts the store
  (`kv_store_init()`), as the other builds' thread "main". An area that holds data that is neither NVS nor
  erased is not used and not touched: the `flash_kv` lines of `dmesg` say so, and every call fails with
  `-EILSEQ` (-138) until `kv wipe confirm`.
- A program or erase runs in `flash_safe_execute()` of the Pico SDK with this core's interrupts off
  (`PICO_FLASH_ASSUME_CORE1_SAFE=1`; core 1 is never started and `pico_multicore` is not linked), one
  256-byte page (about 0.4-0.5 ms) or one 4 KiB sector (34-40 ms) at a time, as on FreeRTOS. Meanwhile
  every interrupt (the USB's, the TIMER's alarms) is held pending and runs after it; the clock is the TIMER,
  so no time is lost, and the event timers that came due fire then. The SDK's `flash_range_program()` and
  `flash_range_erase()` are in RAM.
- The store, NVS and the settings lock `k_mutex`, which is a nesting count here: they are called from
  processes only (the shell's commands, the start), never from an interrupt handler, and never across a
  protothread's wait.

## Fatal errors

The exit is the other builds' on the Pico SDK (`common/compat/port/pico_sdk/fault.c`): HardFault, `panic()`,
the layer's assertion, `assert()` and `_exit()` fill a record, keep it in RAM that the start leaves alone
and in the watchdog's scratch registers, and restart the board with the watchdog; the next start takes it
(`fault_boot()`), puts it into the RAM log, shows it once when a terminal connects and with `fault`. Its
HardFault handler replaces crt0's; its `panic()` replaces the Pico SDK's (`PICO_PANIC_FUNCTION` empty).
Contiki-NG's watchdog functions stay empty, and nothing else uses the RP2040's watchdog.

The Contiki-NG part (`contiki/lib/compat/fault_os.c`):

- The name in the record ("In task") is the process that runs: `process_current` while its state is
  "called" (`os/sys/process.c` keeps `process_current` after a process has returned). An interrupt handler
  that fails names the process it interrupted, and the record's exception number tells the interrupt.
  Outside every process it is `main` (the main loop, the layer's one thread); before the processes start
  it is empty ("Before the scheduler started"). The process and its name are read only inside the RAM and
  the flash.
- A stack overflow: the one stack has nothing below it that faults (past its bottom is the top of the
  heap). The idle wait (`platform_idle()`) first checks that the lowest 32 bytes still hold the stack
  check's fill (`fault_os_stack_check()`) and enters the exit with the reason "stack overflow" if not, as
  FreeRTOS checks a task's stack end at each switch. The record's name is then `main`: the check runs
  between processes; each level's handler checks the same at its exit. An overflow is found at the next
  idle wait or level handler's exit, unless it has made the firmware fail before. The RP2040's MPU (the Pico SDK's `PICO_USE_STACK_GUARDS`) is not used: on the Cortex-M0+ a write
  into the guard would lock the core up, since the HardFault's own exception frame goes into the guard too,
  and nothing would restart the board.

## The sensor (`sensor`)

`contiki/lib/sensor`. The command is `sensor` (`get`, `attr_set`, `attr_get`, `trig`, `stream`) with the
FreeRTOS build's syntax, help, Tab completion, output and errors (no `sensor info`).

| From `common/`, as it is | Written for this build |
|---|---|
| `compat/zephyr_device.c` (the devices `i2c@40044000` and `lsm6dsox@6a`; no `gpio0`, `CONFIG_LSM6DSO_STREAM` is not set), `compat/sensor_default_rtio.c` (the default decoder), `compat/zephyr_sensor_clock.c` (the sensor clock), `drivers/lsm6dso/port/zephyr/lsm6dso_decoder.c` (the LSM6DSO's decoder and the reader of a batch's header, `lsm6dso_fifo_buffer_words()`) | `lsm6dso_sensor_contiki.c` (a copy of `port/zephyr/lsm6dso_sensor.c`: the calls that do not wait (`attr_get`, `channel_get`, `get_decoder`) are the device's API, the ones that wait (the fetch, `attr_set`) protothreads on `lsm6dso_pt.c`, with the same checks, results and log lines in the same order; no `trigger_set`, `-ENOSYS` as in the other builds) |
| | `sensor_read_contiki.c` (the single read: a copy of `lsm6dso_rtio.c`'s fallback, Zephyr's `default_rtio_sensor.c`, with the same steps, frame and log lines; the fetch is a protothread, the frame from `malloc()`) |
| | `shell/sensor_shell.c` (a copy of `shell/sensor/sensor_shell.c`; `get` and `attr_set` are protothreads), `shell/sensor_shell_stream.c` (a copy of `compat/sensor_shell_stream.c` with its task and process), `shell/sensor_shell_os.h` (the Zephyr build's settings) |

- `sensor get`: the handler checks the device and the channels and copies the channels (`malloc()`); the
  protothread reads them and prints with the processing callback (`sensor_shell_processing_callback()`)
  before the prompt (what the FreeRTOS build's wait of up to 2 s shows). While a stream has the FIFO it is
  `Read failed: -16`.
- `sensor attr_set`: the handler copies the words (they are freed when it returns); the protothread sets
  the attributes one by one, each parsed after the previous one is set (the C's loop's order).
- `sensor stream`: the upper level's task `sensor_stream` submits the request (with the trigger's check of
  the driver's submit: anything but `fifo_wm incl` is `-ENOTSUP`) and runs the stream's steps
  (`lsm6dso_stream_step_run()`) at INT1 or 20 ms after a step. A batch or the end goes to the main loop's
  process `sensor_shell`, which prints it and gives it back (one buffer, 3.6 KiB from `malloc()` while the
  stream runs); nothing is printed from the interrupt levels. The end is printed as the read's error
  (`Read failed: -75`, ...), except a cancellation's (`off`, the loss of the terminal). `on` makes the
  C's checks (a running stream, the trigger, the operation) in the handler, then waits for the submit in a
  protothread, so that a refused submit (the IMU acquisition has the FIFO: `Read failed: -16`) is printed
  before the prompt. It excludes `imu start` (the driver takes one request). When the session that started
  it loses its terminal (its Telnet client disconnects or another client comes: the console's terminal number
  `shell_console_terminal()` changes), the next batch cancels the stream and is not printed.

## Telnet

`contiki/lib/telnet` (`telnet.c`): the other builds' Telnet shell (`common/compat/shell_engine/shell_telnet.c`,
the behaviour of the Zephyr build's Telnet backend) with its two threads as a task of the middle level and a
process of the main loop. The constants (port 23, the line buffer of 80 bytes, 100 ms, the input of 512
bytes, the longest line of 511 characters, up to 10 s of waiting for room per line retried every 10 ms, the
restart every 1 s), checks, order, results and log lines are the C's, and the functions keep the C's names.
`shell_telnet_init()` (`common/compat/include/shell_telnet.h`) starts it after `wifi_shell_init()`; a
failure does not stop the start.

- The middle level's task `telnet_service` (the C's thread `telnet_service`) opens the listening socket (any
  address, port 23, backlog 1), polls it and the client with the NINA's poll every 20 ms, accepts and refuses
  clients (a second one is closed at once), reads the client, takes out the Telnet commands (IAC ...; none is
  answered, IAC SB ends the connection), ends the connection and restarts the server (the C's
  `service_main()`). What it reads goes to the input buffer, and it polls the process. It opens the listening
  socket after the NINA's start, so `Telnet shell backend initialized` comes in the RAM log after the start's
  lines.
- The process `shell_telnet` (the C's thread `shell_telnet`) is the session: it takes the input in pieces of
  64 bytes, collects the lines with echo off as the C's `session_take()` (CR, LF, CR LF, LF CR and CR NUL end
  a line; printable characters are collected, the rest is dropped), runs each line with
  `shell_session_execute()`, runs the protothread of a command that waits with
  `shell_session_command_step()` until it ends, then writes the prompt. The next line waits for the command,
  and the USB session's process runs meanwhile.
- The output: what is written to the session's console goes to an output queue (large enough for `dmesg`'s
  4 KiB with its line ends: `dmesg` stops at the log's end at its start, so lines logged meanwhile do not add
  to it), which the process sends in order through the 80-byte line buffer, at a line end
  or when it is full. The session's own text waits up to 10 s per line for room (every 10 ms; then
  `Failed to send 11, shutting down` and the connection ends), other processes' text is tried once. The queue
  is sent after a line end the session writes, after the handler, after each run of the protothread and
  after the prompt, so the sends come in the C's order and at the C's times. A partial line goes when the
  session has taken all the input, or 100 ms after its first byte. A level task's writes are dropped.
- Disconnection: as in the other builds, a command whose client disconnects runs to its end. Its text goes to
  the next client if one has come meanwhile (the line buffer is the client's that is connected when the text
  is sent), and no prompt follows it then. The rest of what the disconnected client had sent is dropped. The
  console's terminal number (`shell_console_terminal()`) goes up where the C's does, when a client is accepted
  and when its connection ends, so a `sensor stream` of the disconnected client stops.

## zperf

`contiki/lib/zperf`: the other builds' minimal iperf3 (`common/compat/zperf_iperf3.c`) with its waits as
protothreads (`zperf_iperf3_pt.c`), and the `zperf` command (`shell/zperf_shell.c`, a copy of
`common/shell/zperf/zperf_shell.c`). The protocol, the messages with their bytes and order, the limits, the
timeouts, the results, the subcommands, help texts, syntax, output and errors are the C's. The JSON of the
parameters and results is `zperf_iperf3.c`'s, built as it is (its client and server are called by nobody;
the linker drops them).

- `zperf tcp upload`: the handler checks the words and prints `Starting...` and the rest, then the command's
  protothread spawns the client in the session's process. One test at a time (`-EBUSY`); it yields after
  each block (the C's `k_sleep(K_NO_WAIT)`), so the other processes run during a long test even when the
  module takes the blocks without waiting.
- `zperf tcp download [port]`, `download stop`: the server runs in the main loop's process `zperf_server`
  (the C's thread `zperf_server_tid`); the command's protothread starts and stops it under the server's lock
  (`fair_mutex`). Each test's report is printed on the session that started it, from the server's process.
  The C's semaphore `srv_stopped` is the number of stops answered: a stop compares it with the number when it
  asked, so it does not take an earlier stop's answer, and a later stop does not overwrite its own.
- The buffers and the socket calls' states are static (as the Embassy build; the C takes them from
  `malloc()` while in use). `-ENOMEM` never comes.
- The caller can cancel a test (`shell_pt_cancelled()`), but no terminal cancels a session's command, so the
  firmware does not take that path.

## The shell

The engine is the other builds' (`common/compat/shell_engine`: the line editor, the command table and its
execution, the consoles). The sessions are `contiki/lib/shell`'s, and behave as the other builds' serial
session (`shell_serial.c`).

- A session (`struct shell_session`) is the line editor, a console and a protothread
  (`shell_session_input()`) that a process spawns for each read: it feeds the characters to the editor
  bound to its console, and runs the command's protothread when a command has started one. Each process may
  have one session; the USB session is the process "console" (`src/console.c`). A terminal without the line
  editor (Telnet) collects its lines itself, runs each with `shell_session_execute()` and the command's
  protothread with `shell_session_command_step()` (`shell_session_input()` uses the same two).
- The process "console" waits for a poll: stdio_usb's callbacks (characters arrived, DTR changed) poll it.
  50 ms after a terminal opens the port it writes `"\r\n"`, the prompt and the line typed so far, as the
  other builds' session.
- The session's console is the default console: what a process prints with `printf()` goes to the USB.

### The commands that wait

A command that waits (`sleep`, `i2c`, `imu start`, `wifi`, `nina version`, `sensor get`, `zperf` and others) cannot block in its handler: the whole main loop would stop. Its
handler checks the arguments, keeps what the rest needs in the session's state and starts a protothread
(`shell_pt_start()`, `contiki/lib/shell/include/shell_pt.h`):

```c
struct sleep_state {
	struct etimer timer;
	clock_time_t ticks;
};

static PT_THREAD(sleep_thread(struct pt *pt, const struct shell *sh))
{
	struct sleep_state *st = SHELL_PT_STATE(sh, struct sleep_state);

	PT_BEGIN(pt);
	etimer_set(&st->timer, st->ticks);
	PT_WAIT_UNTIL(pt, etimer_expired(&st->timer) || shell_pt_cancelled(sh));
	etimer_stop(&st->timer);
	PT_END(pt);
}
```

The command is registered as every other (`SHELL_CMD_ARG()`), so its matching, argument count check, help
and Tab completion are the engine's. When the handler returns, the line editor writes the prompt at once
(`cli.c`); the session drops it while a protothread is started, runs the protothread in its process until it
ends, then writes the prompt and takes the next character. As in the FreeRTOS build, the characters typed
meanwhile (Ctrl-C included) wait in the USB's buffer and act after the command. Another session's process
runs meanwhile. `reboot` and `bootsel` are commands that wait: they print their line, then wait 100 ms on a
level timer and restart, so a Telnet session gets the last line too (the C's order). Without a session they
wait the 100 ms in the handler.

The rules for a command's protothread:

1. **What lives across a wait is in the state**, `SHELL_PT_STATE(sh, type)` (`SHELL_PT_STATE_SIZE` bytes per
   session, checked at compile time), never in local variables. The handler fills it.
2. **argv is not kept**: the command handling frees its copy of the words when the handler returns. The
   handler parses and copies what it needs.
3. **Every wait's condition includes `shell_pt_cancelled(sh)`**, and after the wait the protothread stops
   what it started (`etimer_stop()`) and ends. `shell_session_cancel()` cancels a session's command. No terminal
   calls it now (as in the other builds, a command runs to its end when the USB terminal closes and when the
   Telnet client disconnects); it is kept, unused, as the one place to switch to stopping on a disconnection.
4. **Print with `shell_print(sh, ...)`** (or `printf()`): the session binds its console while the
   protothread runs.
5. **No `k_mutex` and no lock across a wait**, and no layer wait (`k_sleep()`, `k_sem_take()`) inside: those
   would stop the main loop.
6. **One run is short**: a long loop yields (`PT_YIELD()`) every few hundred microseconds so the other
   processes and sessions run.
7. **A nested wait is a child protothread** (`PT_SPAWN()` with its `struct pt` in the state). Waiting inside a
   `switch` is allowed: Contiki-NG's protothreads use GCC's label addresses (`LC_CONF_INCLUDE` in
   `contiki-conf.h`); include `contiki.h` before `sys/pt.h` so this is the one in use.
8. **Name** the protothread `<command>_thread` and its state `struct <command>_state`, next to the handler.
9. A handler that runs on no session (`shell_pt_state()` is NULL: a caller of `shell_engine_execute()` of its
   own) does the rest itself or fails; `sleep` waits there with `k_sleep()`, `i2c` fails (`-EINVAL`).
10. **A level's protothread follows 1, 5, 6 and 7 too.** Besides, a level's task waits only for conditions
   that something wakes (an I2C semaphore, a `wtimer`, the lock): a task that returns with `PT_YIELD()` does
   not run again until it is woken (a level runs only its woken tasks). No layer wait, `etimer` or
   `process_post()` in a level (`process_poll()` is the processes' only API safe from an interrupt).
11. **The caller keeps the driver protothread's state** (`struct i2c_dw_xfer`); one state is never used from
   two levels at once. A command is not cancelled while it holds the lock (the cancel is seen after the
   driver's protothread has ended).
12. **The handler of a waiting command returns 0 once its protothread has started.** A failure found later
    is printed by the protothread (the C's handler returns the failure, but this shell uses a handler's
    return value neither for output nor for the next command, so what is seen is the same).

## Differences from the FreeRTOS build

The commands' syntax and the form of their output are the FreeRTOS build's. What differs:

| Point | FreeRTOS build | Contiki-NG build |
|---|---|---|
| Prompt, USB product name | `freertos:~$ `, "FreeRTOS USB Console" | `contiki:~$ `, "Contiki-NG USB Console" |
| `version` | `FreeRTOS kernel <version>, …` | `Contiki-NG release/v5.2, …` |
| `free` | one line (malloc) | the malloc line and `stack: reserve 8192 bytes, used at most N` (one stack, as the Embassy build) |
| `ps` | FreeRTOS's tasks (PRIO the task's priority, STACK FREE per task, an `(interrupts)` row) | the levels' tasks, the main loop's processes and `IDLE` (PRIO the level, STACK FREE `-` with a `(stack)` row for the one stack, the legends of STATE and PRIO); the Embassy build's form |
| `sensor get`, `sensor attr_set` outside a session | wait in the handler | `-EINVAL`, as `i2c` |
| `sensor stream`'s printing | the processing thread `sensor_shell_tid` (RTIO's completions) | the process `sensor_shell` (the upper level's task `sensor_stream` hands over); one buffer, the next step waits for the printing |
| `on` right after `sensor stream ... off` | submits before the previous stream has ended; the driver may refuse it | waits for the previous stream's end, then submits |
| The 100 ms of `nina passthrough confirm` | `k_msleep()` | an event timer in a protothread |
| `i2c` outside a session | waits in the handler | `-EINVAL` (a wait in the main loop could lose a wake that comes before its WFI) |
| `fault` | "In task" is the task | "In task" is the Contiki-NG process (`main` between processes); a stack overflow is found at the next idle wait, named `main` |
| `sleep` | the session's task waits in `k_sleep()` | a protothread on an event timer; the same wait (ms to ms + 1) |
| The wait from DTR to the prompt | the session's thread polls every 50 ms | a 50 ms event timer |
| The sensor's start | in the thread "main"; the console's thread may run meanwhile | in the process "console", which waits for it (about 1 ms) |
| `imu start`, `imu cal zero` outside a session | wait in the handler | `-EINVAL`, as `i2c` |
| The acquisition | a stream thread, the FIFO worker on the work queue, a queue of completions | one task on the upper level, as the Embassy build (`dropped_completions`, `bufferless_completions` always 0) |
| The NINA's start | in the thread "main", which waits for it (about 760 ms) | in the middle level's task `nina_wifi`; the start does not wait |
| `wifi cred auto_connect` | asks for the stored networks in turn in the handler | hands the request to the process `wifi_stored` and returns at once (the same output) |
| A full queue of network events (5) | dropped after 10 ms | dropped at once |
| SPI1's DMA limit | (3 + length / 256) ticks | (3 + length / 256) ms |
| `wifi` in two sessions | runs at once | one after the other (one request state) |
| The waits of the time synchronization and the MQTT transport (the reply's 1 ms, the 5 ms between batches, the 1 s before a reconnection, ...) | `k_sleep()` (one tick longer) | exact on the level timers (as the Embassy build) |
| An NTP request sent short | `-errno` | `-EIO` (as the Embassy build) |
| Telnet's output | the writing thread sends each write | queued on the session's output and sent by the session's process; a handler's output (which cannot wait) is sent whole after the handler (what does not fit is dropped); another process's text that has waited 100 ms in the queue is dropped (as the C's other thread gives up after 100 ms for the console) |
| Telnet's listening socket | opened by the start thread after the module's start | opened by the middle level's task after the NINA's start (its RAM log line after the start's lines) |
| `zperf`'s buffers | `malloc()` while in use | static (as the Embassy build; `-ENOMEM` never comes) |
| `zperf tcp upload`, `download`, `download stop` outside a session | wait in the handler | `-EINVAL` after what they print first, as `i2c` |

## Host tests

`cmake --workflow --preset host-tests` in `contiki/` (the preset's three steps: configure `contiki/build/host-tests`
with the host's `cc`, build, `ctest`; `contiki/CMakeLists.txt` reads `contiki/tests/host_tests.cmake` in place of
the firmware, before the Pico SDK and its toolchain) builds with the host's `cc`, on fakes of the Pico SDK
(`contiki/tests/pico_fake`: the TIMER and its alarms, the NVIC (priorities, pending, user IRQs), PRIMASK, WFI and WFE, the stdio; the key-value area
at the address the firmware reads it, with the SDK's program, erase and `flash_safe_execute()`, each
operation checked to come with the interrupts off, inside the area and aligned), and runs the programs below
as the tests of CTest of the same names, but those of the six `run.sh` (`nina`, `sock`, `time_sync`, `mqtt`,
`telnet`, `zperf`), which are one test each; `i2c_same` and `lsm6dso_same` compare the transcripts of
`i2c_ref` and `i2c_contiki`, and of `lsm6dso_ref` and `lsm6dso_contiki` (CTest runs those first):

| Test | Covers |
|---|---|
| `platform` | the kernel on the platform: the start's stages with the RAM log's start and the last fault's record, the NINA passthrough mode's request (the shared core's request and check; the start after the restart runs the relay after the RAM log and the record, and clears the request), the clock, polls and events, the idle wait with the stack check, the event timers' wake-up, the callback and real-time timers, the critical sections |
| `executor` | the levels: the priorities after the start; the executors' lock (the wakes held and run at the unlock); the table's order, rounds until no wake is left and no wake lost (one while running included), an ended task, the table's limit; the upper level preempting the middle one and a device interrupt both; the wakers (task and process); the level timers (order of expiry, microseconds, due at once, stop, set again); the lock (first come across three levels, handed over on unlock, no limit); the idle time (the WFI idle, the levels' handlers busy); `ps`'s times (the tasks' and the processes', the upper level's time not in the middle task it preempted, the rest idle, the sum equal to the interval, the counts started again by a list); the stack check at a handler's exit |
| `kv` | the store as the firmware builds it, on the layer's primitives for one thread: an area another OS's firmware left (Zephyr's NVS, written byte by byte in the test) mounted and read without a write; a new key and a changed value appended in Zephyr's format with the rest untouched; delete; garbage collection that keeps the other entries (a Wi-Fi credential); data of another format not used, not touched, reported; the wipe |
| `console` | the shell, built as the firmware builds it: the USB session's open; the same transcript as the other builds' serial session for the same keys (editing, Tab completion, history, Ctrl-C, the longest line, the commands' errors); each command's output with the FreeRTOS shell and key-value tests' inputs (`fault`, `kv` on the fake flash with the store mounted at the start, `dmesg` with the mount's lines); the banner of the last fault; `nina`, `wifi`, `ifconfig` and the help's table on a module that does not answer; `sleep` (no prompt and no input while it waits, Ctrl-C and a line after it, 0 and the longest); two sessions that sleep without holding each other up; cancel; `i2c` and `i2c_dma` on the simulated chip of the I2C tests, with the FreeRTOS I2C test's inputs and outputs (speed, read_byte, write_byte, a DMA read's hexdump, no device, a scan with one-byte reads, recover), the device's name in the help of a wrong argument count, the node label, a NACK, the limit of read's count, `i2c_dma mode` and `stats`; the LSM6DSOX's start on that chip (its `dmesg` lines) and `imu` with the FreeRTOS sensor test's inputs and outputs (`status`, `stop`, `cal`, an `imu.host` that is not an address, the start's message, `Already running` and `cal zero` in another session, the counters while the FIFO is read at each poll, `i2c read_byte` meanwhile, an overrun's new epoch, the stop, a session counter that is not 4 bytes, the 3 s wait while the broker refuses the connection); the time synchronization and the MQTT transport (`lib/time-sync`, `lib/mqtt` as the firmware builds them) on the test's sockets (`tests/console/fake_sock.c`: a broker and an NTP server over calls that answer at once; the socket layer is the `sock` test's): `ntp status` before Wi-Fi (the FreeRTOS time synchronization test's expected text), the exchanges after the connection's event, `ntp status`, `date` at the server's time, the next query 2 s later, the socket closed and the queries stopped at the disconnection; `imu start` connecting at once and sending CONNECT, the info (QoS 1, retained), the status and the batches, `imu stop` sending the rest and "stopped" and closing, the mqtt and time items of `imu status`, `published` equal to what the broker received, the `dmesg` line of a refused connection (once while the broker refuses); `sensor` with the FreeRTOS sensor test's inputs and outputs (the help, `get` from two sessions with the node label, all channels and Tab, `attr_set` in order with its errors, `attr_get`; `sensor stream`: the batches on the session that started it only, `get`, `attr_set`, `imu start`, `imu cal zero` and a second `on` refused meanwhile, `off` from another session, the loss of the terminal, an overrun, the refusal before the prompt while the IMU acquisition has the FIFO); Telnet's start (its `dmesg` line) on test sockets that listen and accept; `zperf` in the help; `ps` (the columns, a row per task and process, `IDLE`, `(stack)`, the legends, the CPU's sum); the layer's primitives on one thread; `fault_os.c` (the running process's name, `main` outside, nothing for what is outside the RAM and the flash; the stack's bottom overwritten ends in the exit, also from the idle wait); `nina passthrough` (refused without `confirm`, the messages, the request and the restart after 100 ms, the next start's check finding the request); `reboot` and `bootsel` (the line, then the restart 100 ms later; without a session, 100 ms in the handler) |
| `wifi` | Wi-Fi built as the firmware builds it (`contiki/lib/wifi`, the NINA's Wi-Fi operations with `nina`, the shared files `wifi.cmake` adds), on the store over the fake flash, the levels and timers, a shell session and a fake module (`nina_proto_request_pt()` and the rest answering at once), with the FreeRTOS Wi-Fi test's inputs and outputs: the start with a module that does not answer; the help of `wifi` and the options it refuses; the stored credentials (the settings' name and layout, `list`, `delete`, the refused options); `connect` (the event, the address, `-EALREADY`); `status` (the SSID as text); `disconnect`; `scan` with each set of capability bits (the link kept, asynchronous with its state every 100 ms, the failures, one that never ends, the link lost during it, 3.0.2); an open network; `auto_connect` and the automatic connection (the loss seen twice by the check every 2 s, a connection 4 s after the disconnection); `nina version`; `ifconfig`; the credentials after the store's garbage collection |
| `i2c_ref`, `i2c_contiki` | I2C0's differential test: on the same simulated chip (`contiki/tests/i2c_dw/sim.c`, a C copy of the Embassy build's `embassy/tools/i2c-dw-ref/src/sim.rs`), the shared core with blocking waits (the Embassy build's differential test harness `embassy/tools/i2c-dw-ref/c`, as it is) and this build's I2C0 (the core and protothreads built as the firmware builds them, on the levels, timers, wakers and lock, its operations run on the upper level and in the main loop in turn) run the same scenarios (those of the Embassy build's `diff.rs`, the 150 random ones included); their transcripts (every register access and DMA call with its time, the results, the bytes read, the DMA counters, the quarantine, the log) must match byte for byte, and each side's DMA read must land in the DMA buffer at the low two address bits of the message's buffer (a read into a buffer at each of them) |
| `lsm6dso_ref`, `lsm6dso_contiki` | the LSM6DSOX's differential test: on the same simulated chip (`contiki/tests/lsm6dso/chip.c`, a C copy of the Embassy build's `embassy/tools/lsm6dso-ref/src/chip.rs`), the shared core and stream with blocking waits (the Embassy build's `embassy/tools/lsm6dso-ref/c/traffic_harness.c` with its boundary, as they are) and this build's driver (the core, the protothreads and the replaying bus as the firmware builds them, with an I2C0 that does each transfer at once) run the same scenarios (those of the Embassy build's `lsm6dso_traffic.rs` but the ranges and the single reads: the start in its variants and on random registers, the rates, the FIFO, INT1's route, the timestamp, the gyro bias at rest, the stream with its failures of INT1 and of the clock), each again with a failure at each of its bus transfers (`-EIO`, `-EAGAIN`); their transcripts (every transfer with its bank, register, bytes and result, the waits, the clocks, INT1, the calibration's lookups, the batches and ends, the results) must match (40,809 runs). `lsm6dso_contiki` also: a calibration reload during the gyro bias's measurement at rest (success, `-EAGAIN` without an update) |
| `nina_ref`, `nina_contiki` | the NINA's differential test (`contiki/tests/nina/run.sh`): on the same simulated module (`contiki/tests/nina/sim.c`, a C copy of `sim.rs` and `module.rs` of the Embassy build's `embassy/tools/nina-ref`), the shared core with blocking waits (the Embassy build's differential test harness) and this build's protothreads (on the levels and in the main loop in turn) run the same scenarios; their transcripts (every SPI byte, line operation, sleep and wait with its time, the callbacks, the results) must match. Requests from three levels at once |
| `sock_ref`, `sock_contiki` | the sockets' differential test (`contiki/tests/sock/run.sh`): the other builds' socket offload (`nina_socket.c` on `nina_sock.c`, and `nina_dns.c`, as the Embassy build's differential test harness `embassy/tools/nina-ref/c` builds them) and this build's protothreads (on the upper and middle levels and in a process in turn; another task's calls on the next level) on the same simulated module (`tests/nina`'s with a model of lwIP's sockets) with the same scenarios (the Embassy build's `tests/sock.rs` and the Wi-Fi's loss; a close of the socket that a receive, a send, a connect or a poll waits on, with a new socket that takes its index before the call resumes; a receive's and a poll's time limits across the clock's wraps of 2^32 us and 2^32 ms); every SPI byte, line operation, clock read, sleep and wait with its time, and each call's result and output must match, and the results and outputs must be those the scenarios want. `sock_contiki` also: calls from three levels at once, a close from a level above, a close and a new socket between the two reads of a call's start (the generation and the open flag; a poll's too; 256, 65,535 and 65,536 of them: the generation has 16 bits, as in the C), and while an accept and a receive wait for the table lock |
| `ts_ref`, `ts_contiki`, `ts_ref_name`, `ts_contiki_name` | the time synchronization's differential test (`contiki/tests/time_sync/run.sh`): the other builds' `time_sync.c` (its blocking thread, on the fake headers of the Embassy build's differential test, in virtual time) and this build's task (on the levels and their timers) on the same model of the network and the NTP server (replies in time, lost, late, malformed, from other senders, duplicated; sends and sockets that fail; the server's clock fast, slow, stepped and in the era of 2036; the gateway missing or changing; the Wi-Fi lost and back, within an exchange too; hundreds of queries in a row); every socket call with its time and bytes, the network's events, and the whole state `time_sync.h` gives at each call and every 1.3 s must match. Among the scenarios, two start just before the wraps of 2^32 us and 2^32 ms, with a lost request's wait and its retries across them. Each scenario ends with the task still waiting (with a time limit unless the Wi-Fi is lost) after at least its count of requests, and the reference's thread never returns. `_name`: a server name (`CONFIG_NINA_NTP_SERVER`) and the resolver |
| `mqtt_ref`, `mqtt_contiki` | the MQTT transport's differential test (`contiki/tests/mqtt/run.sh`): the other builds' transport (`imu_raw_mqtt.c` with `mqtt_min.c` and its socket layer, the queue and the JSON, as they are, on a kernel of Zephyr's API made of coroutines in simulated time) and this build's (on the levels, their timers and the wakers) on the same simulated network (the link and its gateway, the sockets, a broker that decodes the packets) with the same scenarios (batches, the status every second, congestion, the broker's close, CONNACK refused, in two reads or missing, TCP refused, Wi-Fi lost and back, no network at the start, a fixed server, the start's checks, a stop while the module takes nothing, sends taken in pieces, starts and stops in a row, also before the CONNACK); every socket call with its arguments and time, the bytes the broker decodes, the log lines and the results must match; a socket is made only with none open, and each scenario ends with none open. `mqtt_contiki` also: a publish taken in more pieces than the records (it fails with `-ENOBUFS` without reaching the sockets, closes, and connects again 1 s later) |
| `telnet_ref`, `telnet_contiki` | Telnet's differential test (`contiki/tests/telnet/run.sh`): the other builds' `shell_telnet.c` (as it is, its two threads on a kernel of coroutines) and this build's task and process (built as the firmware builds them, on the levels, the level timers, the wakers and the lock), on the same model of sockets and Telnet clients with the same scenarios (a line, the Telnet commands and a subnegotiation, the line ends, the keys that echo off ignores, the longest line, long output, a second client, a client that connects again at once, clients that do not read or read slowly, a failing send, Wi-Fi's loss, the listening socket's error and restart, failures of `socket()`, `bind()`, `accept()` and `poll()`, a full input buffer, other contexts' text and partial lines, and 400 random ones including clients that disconnect while their commands run): the socket calls with their times, arguments, bytes and results, the log lines and the lines run must be the same in order |
| `telnet_shell` | `lib/telnet` on `contiki/lib/shell`'s sessions and the engine (built as the firmware builds them): the `sleep` of a client that disconnects runs to its end and the next client's line runs after it; the USB and Telnet sessions do not hold each other up; Tab and the Telnet commands do nothing; the session's terminal number changes as clients come and go; a Telnet `reboot` restarts 100 ms after its line arrived |
| `zperf_ref`, `zperf_contiki` | the iperf3's differential test (`contiki/tests/zperf/run.sh`): the other builds' `zperf_iperf3.c` (as it is, with the Embassy build's harness: the server and a stop as pthreads) and this build's protothreads (built as the firmware builds them, with the same JSON, on Contiki-NG's processes and the levels' wakers and timers), on the same simulated network with the same scenarios (the Embassy build's `zperf-ref`: servers that follow the protocol, refuse, end early, answer late, in pieces or wrongly, sockets that fail or take little, 300 random ones; the server's whole tests, rejected parameters, wrong cookies, a second client, idle tests, stops, failed sockets, the limit of the reads at a test's end on a socket that gives one byte at a time, 150 random ones): the socket calls with their times and bytes, the yields, the reports, results and errors must be the same. `zperf_contiki` also checks that other processes run between a test's blocks, a second test refused meanwhile, the command end to end, a cancel, the log line of a failed listening socket, a second start and stop before the first stop's process runs (both 0) |
| `zperf_contiki_shell` | the `zperf` command's differential test: `common/shell/zperf/zperf_shell.c` (on the Embassy build's fake shell) and `lib/zperf/shell`'s copy (on the tests' session), on the same fake iperf3 with the words of the Embassy build's tests (fixed ones, 20000 random uploads, 10000 random downloads, 5000 reports): the same output, parameters, return values, command tree and help texts; the commands without a session and a cancelled test |
| `nina_os` | `nina_os_contiki.c`: the sleeps' times, READY's edge (one before the wait too), the IRQ line's events (every waiter woken), the Wi-Fi task's post |
| `nina_board` | the board part (`nina_bus_board.c` with `nina_bus_rp2040.c`) on fakes of the GPIO, SPI, DMA and resets: the start of SPI1 and the lines, the channels after I2C0's, the DMA threshold (63 bytes by the CPU, 64 by DMA, the waiter woken by `DMA_IRQ_1`), the limit (counted from the transmit's start; the channels aborted, `-EIO`) and an overrun, the waiters woken by the READY and IRQ lines' edges |

The differential tests' `run.sh` (`nina`, `sock`, `time_sync`, `mqtt`, `telnet`, `zperf`) also check, with `contiki/tests/check_scenarios.sh`, that the
transcripts hold the expected count of scenarios (for `zperf`: uploads, the server's scripts and commands), each with its end (`time_sync`'s `done`,
`mqtt`'s and `telnet`'s `end`; `nina` and `sock` write a scenario's line when it has run to its end): both sides stopping at the same place would give
the same transcript.
