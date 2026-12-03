# Inside the Zephyr port

English | [日本語](zephyr-port-ja.md)

The firmware of this repository is the same function built on four OSes, Zephyr, NuttX, the Pico SDK with FreeRTOS
and the Pico SDK with ThreadX: the Zephyr, NuttX, FreeRTOS and ThreadX builds. This document describes the inside of
the Zephyr build's port (`zephyr/app/usb-console`), that is, what only the Zephyr build has outside the sources shared
by the four OSes (`common/`). The shared drivers are described in their own documents and not here. Usage is in the
top-level [README](../README.md); the sources the four builds share and the OS boundary are in §9 of the
[design](imu-raw-mqtt-design.md) and in [The OS boundary](os-boundary.md).

## Drivers

`zephyr/app/usb-console` uses some of Zephyr's drivers with local patches of Zephyr's tree, which
carry the changes needed to read the IMU FIFO at a high rate, and two drivers shared with the NuttX,
FreeRTOS and ThreadX builds, for the LSM6DSOX and the NINA-W102.

| Driver | Content | Origin | Described in |
|---|---|---|---|
| LSM6DSO (`lsm6dso`) | FIFO streaming, conversion with a calibration, gyro bias at rest | `common/drivers/lsm6dso/` (in place of Zephyr's `drivers/sensor/st/lsm6dso`) | [The LSM6DSO driver](../common/drivers/lsm6dso/README.md) |
| Sensor shell (`drivers/sensor/sensor_shell.c`) | Fixes and the LSM6DSO's FIFO attributes | Zephyr v4.5.0 with `zephyr/0006-sensor-shell-fifo-attributes.patch` (and `0021` for the values of `attr_set`) | [The LSM6DSO driver](../common/drivers/lsm6dso/README.md) |
| DesignWare I2C (`drivers/i2c/i2c_dw.c`) | The RP2040's FIFO depth, I2C0's DMA reads | Zephyr v4.5.0 with `zephyr/0003-i2c-dw-rp2040-fifo-and-dma.patch` (and `0004` and `0024` for the `i2c` command) | [The DesignWare I2C core](../common/drivers/i2c_dw/README.md) |
| NINA-W102 (`nina`) | Wi-Fi and sockets over SPI | `common/drivers/nina/` | [The NINA-W102 driver](../common/drivers/nina/README.md) |
| PL022 SPI (`drivers/spi/spi_pl022.c`) | The DMA mode's threshold, for the NINA's SPI1 | Zephyr v4.5.0 with `zephyr/0007-spi-pl022-dma-min-len.patch` | "The PL022 SPI's DMA mode" below |

Zephyr v4.5.0 is commit `41d10b59730406bbab4ca9f1fbbe9e96aafb4966`. Each patch holds everything its driver
needs, in Zephyr's tree (see "Local patches of Zephyr" below): the application's `CMakeLists.txt` adds no
source or include path to the patched drivers' libraries.

What is written on Zephyr's APIs (the shell, the sockets, the kernel) uses Zephyr's own, so the Zephyr build does not
use the compatibility layer (the layer that provides Zephyr's APIs on the other OSes, `common/compat/`), except its
OS-independent RAM log (see "The RAM log" below).

## The application's directory

| File | Content |
|---|---|
| `CMakeLists.txt` | Lists the parts' Zephyr modules in `ZEPHYR_EXTRA_MODULES` (see "The parts' Zephyr modules" below), builds `src/main.c`, and includes the parts that only add sources (the RAM log's `common/compat/port/zephyr/log_ram.cmake`, see "The RAM log" below, the key-value store's `common/services/kv/port/zephyr/kv_store.cmake`, and the shell commands' `common/shell/<command>/port/zephyr/*.cmake`: `i2c_dma`, `dmesg`, `nina`, `kv`) and `ram_code.cmake` |
| `prj.conf` | The configuration (only one). The patches' symbols (`CONFIG_RP2040_ROM_MEM_OPS`, `CONFIG_I2C_DW_RP2040_DMA`, `CONFIG_SPI_PL022_DMA_MIN_LEN`), `CONFIG_CODE_DATA_RELOCATION`, `CONFIG_LSM6DSO=n` with `CONFIG_LSM6DSO_LOCAL=y`, `CONFIG_USBD_CDC_ACM_WORKQUEUE` (see "The CDC ACM work queue" below), `CONFIG_LOG_OUTPUT_FORMAT_CUSTOM_TIMESTAMP` (see "The RAM log" below) |
| `app.overlay` | Additions to the devicetree (see "Devicetree" below) |
| `ram_code.cmake`, `ram_code_check.py` | The list of the code in RAM and the check after the link (see "Code in RAM" below) |
| `src/main.c` | The entry `main()` (calls `app_main()` of the shared start, `common/app/app_main.c`), `kernel ps`, `bootsel` |
| `tests/` | The fakes and tests of the host tests of the Zephyr build only (see "Tests" below) |

The application has no `Kconfig` of its own: the options are those of the parts' modules.

### The parts' Zephyr modules

Each part of `common/` that the Zephyr build links and that has options or a devicetree binding of its own is a
Zephyr module next to the part (`zephyr/module.yml`, `CMakeLists.txt` and `Kconfig` in the part's
`port/zephyr/`). Zephyr sources each module's `Kconfig` in the menu of the module and builds its `CMakeLists.txt`
as a library of its own, linked whole like Zephyr's libraries; the application only lists the directories.

| Module (library) | Directory | Sources | Options |
|---|---|---|---|
| `rp2040` (`rp2040_divider`) | `common/chip/rp2040/port/zephyr/` | hal_rpi_pico's `divider_hardware.S` and the `--wrap` link options (see "The divider" below) | `CONFIG_RP2040_PICO_DIVIDER` |
| `wifi_nina_local` (`wifi_nina_local`) | `common/drivers/nina/port/zephyr/` | The NINA core and its Zephyr binding and the passthrough mode; the devicetree binding `arduino,nina-spi` (`dts/bindings/`, `dts_root` of `module.yml`) | `CONFIG_WIFI_NINA_LOCAL`, `CONFIG_NINA_TCP_MAX_IO`, `CONFIG_NINA_SEND_RETRY_MS`, `CONFIG_NINA_PASSTHROUGH` |
| `lsm6dso_local` (`lsm6dso_local`) | `common/drivers/lsm6dso/port/zephyr/` | The LSM6DSO core and its Zephyr binding ([The LSM6DSO driver](../common/drivers/lsm6dso/README.md)) | `CONFIG_LSM6DSO_LOCAL` |
| `usb_console_app` (`usb_console_app`; after the application `usb-console`, Zephyr's own application library being `app`) | `common/app/port/zephyr/` | The application's start of `common/app/` (`app_main.c`) and the options of the services the application has (the key-value store, the IMU acquisition service, the time synchronization, the Wi-Fi profile, and their commands, are the cmake files below, under these options) | `CONFIG_KV_STORE`, `CONFIG_APP_IMU`, `CONFIG_TIME_SYNC`, `CONFIG_WIFI_PROFILE`, `CONFIG_NINA_NTP_SERVER`, `CONFIG_NINA_NTP_PORT`, `CONFIG_NINA_NTP_INTERVAL_MS` |

The parts that only add sources to the application are cmake files the application includes:
`common/compat/port/zephyr/log_ram.cmake`, the key-value store's `common/services/kv/port/zephyr/kv_store.cmake`
(`common/services/kv/kv_store.c` on Zephyr's settings and `kv_store_wipe()` of `kv_store_wipe.c`, with
`CONFIG_KV_STORE`; `kv_store_wipe.c` chooses the settings' partition by the same expression as the NVS backend,
erases it through the flash map and starts the settings again with Zephyr internals: the lock of the settings' private
header `subsys/settings/src/settings_priv.h` (`settings_lock_take()`, `_release()`) and `settings_subsys_initialized`
of `settings_init.c`. When Zephyr is updated, check these names and their meaning, and that `settings_subsys_init()`
can run again (`settings_init()` empties the lists, NVS mounts again)), the IMU acquisition service's `common/services/imu/port/zephyr/imu.cmake` (`imu_stream.c`, the
batches, the calibration and the MQTT transport on Zephyr's MQTT library, with `CONFIG_APP_IMU`), the time synchronization's `common/services/time_sync/port/zephyr/time_sync.cmake`
(`time_sync.c` with its estimate `internal/time_offset.c`, with `CONFIG_TIME_SYNC`), the Wi-Fi profile's
`common/services/wifi_profile/port/zephyr/wifi_profile.cmake` (`wifi_profile.c` with `CONFIG_WIFI_PROFILE`; the
Zephyr build's `wifi_profile_os.h` is in that directory) and the shell commands' build rules, each in its command's directory of `common/shell`
(`port/zephyr/`): `i2c_dma/port/zephyr/i2c_dma_shell.cmake` (the `i2c_dma` command, with
`CONFIG_I2C_DW_RP2040_DMA` and `CONFIG_SHELL`), `dmesg/port/zephyr/dmesg_shell.cmake` (`dmesg`, with the RAM log's
`-iquote` directories), `nina/port/zephyr/nina_shell.cmake` (`nina version` and `nina passthrough`, with
`CONFIG_WIFI_NINA_LOCAL` and `CONFIG_SHELL`, on the NINA driver's `include/`) and `kv/port/zephyr/kv_shell.cmake`
(`kv set`, `sethex`, `get`, `delete` and `wipe`, with `CONFIG_KV_STORE` and `CONFIG_SHELL`, on the store's
`include/`), `imu/port/zephyr/imu_shell.cmake` (`imu start`, `stop`, `status` and `cal`,
with `CONFIG_APP_IMU` and `CONFIG_SHELL`, on the service's `include/`) and `ntp/port/zephyr/ntp_shell.cmake` (`ntp status`, with `CONFIG_TIME_SYNC`
and `CONFIG_SHELL`, on the time synchronization's `include/`). The other commands in `common/shell` (`wifi`,
`zperf`, the kernel commands, `ifconfig`, `sensor`, `i2c`) are built only by the other builds: the Zephyr build has
Zephyr's own (`sensor_shell.c` and `i2c_shell.c` of the patched tree are the same files). Each library has the include paths of what its
sources read; the NINA's socket sources and `nina_net.c` also have `port/zephyr/posix/`, and its socket sources
`NINA_OS_DNS_OFFLOAD`. `main.c` reads `common/app/app_main.h` and `nina_passthrough.h` of the NINA driver's
`include/`, which the application puts on its own include path.

The `SYS_INIT()` functions of a module run, within the same level and priority, in the order of the link, which puts
the modules' libraries after Zephyr's: the passthrough mode's `pt_check()` (`POST_KERNEL` 0) runs after the
logging's and RTIO's functions of that priority, and its `pt_start()` (`POST_KERNEL` 99) after
`sensor_decoders_init()`. Neither depends on them.

### Devicetree

`app.overlay` adds the following.

- The console and the shell are on the USB CDC ACM (`cdc_acm_uart0`, a 2048-byte receive FIFO).
- `dma` is enabled.
- I2C0 runs at 1 MHz from the start (the board's file has 100 kHz).
- `spi1`'s `dmas` are DMA channels 10 (TX) and 11 (RX) (see "The PL022 SPI's DMA mode" below).
- The LSM6DSOX's ranges (8 g for the accelerometer, 2000 dps for the gyroscope).
- The NINA-W102's node is `arduino,nina-spi` (the NINA binding's binding).
- The last two erase sectors of the flash (8 KiB from 0xffe000) are the key-value area `storage_partition`, kept out of
  the image's partition.

## The PL022 SPI's DMA mode

The PL022 driver of the NINA's SPI1 runs in its DMA mode (`CONFIG_SPI_PL022_DMA` in `prj.conf`, with `spi1`'s `dmas`
in `app.overlay`: channels 10 and 11). A transfer shorter than `CONFIG_SPI_PL022_DMA_MIN_LEN` of the local patch
`zephyr/0007` (64 in `prj.conf`) takes the polled path (the NuttX, FreeRTOS and ThreadX builds draw the same line).
The transfers' flow, the bus lock, and how DMA errors and timeouts are handled are in "Zephyr" of
[The NINA-W102 driver](../common/drivers/nina/README.md).

## The CDC ACM work queue

`CONFIG_USBD_CDC_ACM_WORKQUEUE=y` in `prj.conf` moves the CDC ACM class (the USB shell's transmit
completions) from the system work queue to its own. Zephyr 4.5.0's zperf iperf3 server prints to the
shell while it holds `srv_lock` on `zperf tcp download stop`, and its `idle_work_handler()` on the
system work queue waits for `srv_lock`, so without the setting the shell (`shell_uart`) and the system work
queue wait for each other (both pending at priority -1).

## The RAM log

The log is kept in the RAM log that the four builds share: the ring of `common/compat/log/log_ring.c` with
the front end `common/compat/log/log_ram.c`, and the `dmesg` command `common/shell/dmesg/dmesg_shell.c` (built by
`common/shell/dmesg/port/zephyr/dmesg_shell.cmake`, with the same `-iquote` directories). The
Zephyr part is in `common/compat/port/zephyr/`, built by `log_ram.cmake` there:

| File | Content |
|---|---|
| `log_ram_backend.c` | A Zephyr log backend (`LOG_BACKEND_DEFINE`, the build's only one): each message is formatted by Zephyr's `log_output_msg_process()` (time stamp, level, LF line ends; printk strings as they are, `CONFIG_LOG_PRINTK`) and stored with `log_ram_store()`. Its init sets the clock of the time stamps (1 MHz) and Zephyr's custom time stamp, and calls `log_ram_initialize()` |
| `log_ram_os_impl.h` | The OS part of the RAM log (`common/compat/port/log_ram_os.h`): the ring in `__noinit`, the lock `irq_lock()`, the clock (the cycle counter in microseconds), nothing to attach |
| `app_log_os.h` | The ring's size, 4096 bytes |
| `log_ram.cmake` | The three sources, with the layer's directories for `""` includes only (`-iquote`), so that the layer's substitutes of Zephyr's headers (`common/compat/include/zephyr/`) never replace Zephyr's |

The time stamp is the one of the other OSes, `[HH:MM:SS.uuuuuu]` (`log_ring_timestamp()`), given to log_output
through `CONFIG_LOG_OUTPUT_FORMAT_CUSTOM_TIMESTAMP` in place of Zephyr's `[HH:MM:SS.mmm,uuu]`. The option applies to
every log_output of the build; the RAM log's backend is the only one (`CONFIG_SHELL_LOG_BACKEND=n`,
`CONFIG_LOG_BACKEND_UART=n`), so the time stamp appears only in `dmesg`.

`log_ram.c` also defines the functions of the other OSes' `LOG_*()` macros (`app_log.h`); nothing calls them in the
Zephyr build, whose `LOG_*()` are Zephyr's, and the linker leaves them out.

After a fatal error, Zephyr's `k_sys_fatal_error_handler()` calls `LOG_PANIC()`, and the logging core processes
the pending messages and the later ones in the faulting context through the backend. The ring's lock only disables
interrupts, so the report is stored whatever the interrupted thread held; then the board reboots
(`CONFIG_RESET_ON_FATAL_ERROR=y`) and the ring, in `.noinit`, is kept. A power cycle empties it. After flashing another
OS's firmware the Zephyr build's ring is not read: its header is that of the FreeRTOS and ThreadX builds' 4096-byte
ring, but Zephyr's linker places it elsewhere (and the NuttX build's ring is 8192 bytes), so the check at the start
finds no valid header and empties it.

## Code in RAM

The flash is executed through the RP2040's 16 KiB XIP cache, and the code on the 6667 Hz path of the
sensor and on the send path does not fit in it. The code (`.text.*`; the read-only data stays in the
flash) of the sources listed in `app/usb-console/ram_code.cmake` runs from RAM:

- the kernel objects that the drivers and the application wait on and signal (`kernel/sem.c`, `mutex.c`,
  `poll.c`, `work.c`, `timeout.c`, `queue.c`, `mem_slab.c`), the atomic operations (`lib/os/atomic_c.c`:
  functions on the Cortex-M0+), the memory blocks of the FIFO's buffers with their bit array, RTIO's
  executor and work queue, the sensor clock, and `gpio0`'s driver with hal_rpi_pico's `hardware_gpio`;
- I2C0 (`drivers/i2c/i2c_dw.c` with patch 0003's DMA part) and the DMA driver (`dma_rpi_pico.c`);
- the LSM6DSOX driver (the core's `lsm6dso.c`, `lsm6dso_stream.c`, `lsm6dso_fifo.c`, `lsm6dso_cal.c` and
  the binding's `lsm6dso_sensor.c`, `lsm6dso_rtio.c`, `lsm6dso_rtio_stream.c`, `lsm6dso_os.c`) and the
  stmemsc I2C glue; not ST's `lsm6dso_reg.c`, which only configures, nor the decoder;
- the IMU service's stream, batches, queue and time stamps (not the NTP exchange nor the calibration);
- the send: `imu_raw_mqtt.c`, `imu_raw_packet.c` and Zephyr's MQTT library, the sockets' dispatch
  (`sockets.c`, `socket_offload.c`, the `zvfs` descriptor table and `poll()`), the NINA's sockets,
  protocol, waits and Zephyr binding (`nina_socket.c`, `nina_os.c`, `nina_bus.c`), and the PL022 SPI
  driver.

The scheduler (`kernel/sched.c`), the thread switch (`swap_helper.S`), the interrupt entry and exit, the
SysTick driver and the idle loop stay in the flash. The other builds' lists have the same roles
(`common/app/port/pico_sdk/ram_code.cmake`, which moves the compatibility layer's kernel part where this
list moves Zephyr's kernel objects; "Code in RAM" in [The FreeRTOS port](freertos-port.md)). To check a placement,
clear the cache's counters while sending (`devmem 0x1400000c 32 0`, `devmem 0x14000010 32 0`; they
saturate) and read them about 15 s later (the hits and the accesses).

- **How**: Zephyr's code relocation, `CONFIG_CODE_DATA_RELOCATION` (`prj.conf`) and
  `zephyr_code_relocate(FILES ... LOCATION RAM_TEXT NOKEEP)`. Its generator
  (`scripts/build/gen_relocate_app.py`) lists the objects' `.text.*` sections in an output section
  `.ram_text_reloc` that the Cortex-M linker script places before the flash's `.text`: at the start of
  RAM, loaded from the flash. `arch_data_copy()` copies it with `.data` in `z_prep_c()`, before the
  interrupts are set up and the kernel starts; what runs before (`z_arm_reset`, `relocate_vector_table()`,
  `arch_bss_zero()`, the copy with `arch_early_memcpy()`) is not in the list. With `NOKEEP` the functions
  that nothing calls are still left out. Patch 0008 lets the generator find the objects of the sources
  in the directories of the NINA and LSM6DSO modules (libraries `wifi_nina_local` and `lsm6dso_local`, whose
  names are not their directories'). The list is in one place for all the build's libraries.
- **Cost**: 57,936 bytes of RAM (`.ram_text_reloc`): 56,172 bytes of code in 51 objects and 105
  long-branch stubs from RAM to the flash (16 bytes each). The flash's `.text` has 130 stubs to RAM (4 of
  them for the flash's write routines). The RAM comes from what is left after
  the image (`_image_ram_end`), which is picolibc's `malloc()` arena
  (`CONFIG_COMMON_LIBC_MALLOC_ARENA_SIZE=-1`); its one user is the NINA passthrough mode's 16 KiB buffer,
  taken in the mode only (the stacks and the other buffers are static). 63,928 bytes are left.
- **Check**: `ram_code.cmake` stops the configuration when a listed source does not exist. After the link,
  `ram_code_check.py` (the target `ram_code_check`, on `compile_commands.json`, the objects and the map)
  stops the build when a listed object's code is not in RAM or part of it is in the flash (a source no
  longer built, or one the generator did not find), when the code of an object not listed is in RAM, or
  when less than 18,432 bytes of RAM are left (the passthrough mode's 16 KiB buffer and 2 KiB for
  `malloc()` itself); it prints what is in RAM.
- **What stays in the flash**: the vector table and the interrupt entry `_isr_wrapper`, which calls the
  handlers in RAM (`i2c_dw_isr()`, `dma_rpi_pico_isr()`, `gpio_rpi_isr()`) through the software ISR table,
  the start-up code, the key-value store's flash part (the flash's write and erase are hal_rpi_pico's
  `.time_critical` functions, in `.data`; while XIP is off only they run, with interrupts
  locked), the NINA passthrough's UART interrupt, and the fatal error path (`fault.c`, the kernel's
  `fatal.c`, the logging core). That path calls moved code: the atomic operations always, and through the
  logging core `k_sem_give()`, `k_sem_take()`, the timeouts and `k_work` when they are needed.

## Local patches of Zephyr

Some changes to Zephyr and its modules are local patches for Zephyr's `west patch`. They are listed in
`zephyr/manifest/zephyr/patches.yml`; the files are in `zephyr/manifest/zephyr/patches/<module>/`.

| Patch | Module | Change |
|---|---|---|
| `hal_rpi_pico/0001-boot2-at25sf128a-clkdiv-2.patch` | hal_rpi_pico | The board's boot2 (`boot2_at25sf128a.S`) runs the flash at clk_sys / 2 (62.5 MHz) instead of clk_sys / 4 (31.25 MHz). hal_rpi_pico has no way to pass the value, so the default changes |
| `zephyr/0001-arm-cortex-m-rp2040-divider-save.patch` | zephyr | `CONFIG_ARM_RP2040_DIVIDER_SAVE`: the thread switches (PendSV, `swap_helper.S`) save and restore the SIO divider |
| `zephyr/0002-soc-rp2040-rom-mem-ops.patch` | zephyr | `CONFIG_RP2040_ROM_MEM_OPS`: `memcpy` and `memset` through the boot ROM's routines |
| `zephyr/0003-i2c-dw-rp2040-fifo-and-dma.patch` | zephyr | The DesignWare I2C driver (`drivers/i2c/i2c_dw.c`): the RP2040's FIFO depth and RX threshold, and I2C0's DMA reads with `CONFIG_I2C_DW_RP2040_DMA` ([The DesignWare I2C core](../common/drivers/i2c_dw/README.md)). The constants are in a new file `drivers/i2c/i2c_dw_rp2040.h`, the DMA code with the read commands in `i2c_dw_rp2040_dma_priv.h`, and the declarations of the `i2c_dma` command's functions in `include/zephyr/drivers/i2c/i2c_dw_rp2040_dma.h`; 20 places go into the upstream files (`i2c_dw.c` 18, `i2c_dw.h` 1, `Kconfig.dw` 1); on every controller, a message of no bytes is refused (`-ENOTSUP`) and `i2c_recover_bus()` returns `-ENOTSUP` without a wrapper's callback; an RP2040 controller is reset, with a bus clear on its pins, before the next transfer after the driver aborted one or after a stuck SCL or SDA, and at once by `i2c_recover_bus()` |
| `zephyr/0004-i2c-shell-scan-read-probe.patch` | zephyr | The shell's `i2c scan` (`drivers/i2c/i2c_shell.c`): when a probe (a write of no bytes) returns `-ENOTSUP`, that address and the rest are probed with a read of one byte, and a line after the table says so, instead of showing `--` everywhere and "0 devices found". Any error of a probe shows `--` |
| `zephyr/0006-sensor-shell-fifo-attributes.patch` | zephyr | The sensor shell (`drivers/sensor/sensor_shell.c`): the LSM6DSO's FIFO attributes and the fixes ([The LSM6DSO driver](../common/drivers/lsm6dso/README.md)), with `drivers/sensor/sensor_shell_os.h`. Needs the LSM6DSO driver of `common/drivers/lsm6dso/` (its `<zephyr/drivers/sensor/lsm6dso.h>`) |
| `zephyr/0007-spi-pl022-dma-min-len.patch` | zephyr | The PL022 SPI driver (`drivers/spi/spi_pl022.c`, `Kconfig.pl022`): `CONFIG_SPI_PL022_DMA_MIN_LEN` (default 0, as upstream): in the DMA mode a transfer shorter than that many bytes takes the polled path (a transfer of no bytes takes the context lock and moves nothing); after a DMA transfer SSPDMACR's request enables are cleared, and after one that failed or timed out its channels are stopped ("The PL022 SPI's DMA mode") |
| `zephyr/0008-code-relocation-module-objects.patch` | zephyr | The code relocation's generator (`scripts/build/gen_relocate_app.py`): when its two searches for a source's object find nothing, it takes the object of the source's name if no other object has that name. A library whose name is not its directory's (the NINA and LSM6DSO modules' `wifi_nina_local` and `lsm6dso_local`) names the object of a source in that directory `<library>.dir/<name>.obj`, which the searches do not find without the patch; the source then stays in the flash without a message ("Code in RAM") |
| `zephyr/0009-wifi-credentials-entry-checks.patch` | zephyr | The stored Wi-Fi credentials (`subsys/net/lib/wifi_credentials/`): loading the SSID cache skips (logs) an entry whose key has a negative index or whose SSID is longer than 32 bytes, which would be written outside the cache; an entry read back with a length larger than its array is refused as corrupted (`-EPROTO`), and a password longer than the caller's buffer with `-ENOBUFS`. The copies in `common/compat` have the same checks |
| `zephyr/0010-zperf-iperf3-client-timeouts.patch` | zephyr | zperf's iperf3 client (`subsys/net/lib/zperf/zperf_iperf3_client.c`): a TCP block still going out when the test's time is up is left unfinished (its bytes are counted, the block is not), a send that the socket layer gives up on (`EAGAIN`; the NINA's after 10 s without progress) ends the test with `-ETIMEDOUT`, and each message of the server on the control connection has to arrive within 10 s as a whole, instead of a timeout that every partial read restarts. `common/compat/zperf_iperf3.c` does the same |
| `zephyr/0011-zvfs-sockets-lock-before-lookup.patch` | zephyr | The descriptor table and the socket layer (`lib/os/zvfs/zvfs_fdtable.c`, `zvfs_poll.c`, `include/zephyr/sys/fdtable.h`, `subsys/net/lib/sockets/sockets.c`): a call (the socket calls, `shutdown`, `fcntl`, `ioctl`, `poll`, `close`) looks the descriptor up with its lock taken (`zvfs_lock_fd_obj_and_vtable()`), and one that another thread's close overtook gets `EBADF`, also when a new socket has taken the same number and object (each entry counts its opens); a close frees the entry under its lock; the entries' locks and condition variables are initialized once at `PRE_KERNEL_1` instead of at each reserve. The copies in `common/compat/net_offload` are the same text (checked by `zephyr_copies`) |
| `zephyr/0012-settings-nvs-name-id-range.patch` | zephyr | The settings on NVS (`subsys/settings/src/settings_nvs.c`): a stored largest name ID in use that is not 2 bytes or not a name ID is not used (every name ID is read instead), and a load writes the counter once, after its loop |
| `zephyr/0013-getopt-wifi-unknown-option-name-only.patch` | zephyr | An unknown long option is named without the value after its `=`: in `sys_getopt_long()`'s log message (`lib/utils/getopt/getopt_long.c`) and in the "Invalid option" messages of `wifi connect`, `wifi scan` (`subsys/net/l2/wifi/wifi_shell.c`; `wifi scan` printed a word chosen by the index into the table of long options) and `wifi cred add` (`subsys/net/lib/wifi_credentials/wifi_credentials_shell.c`), so that a value typed after a misspelled option stays out of the log and the terminal. The copies `common/compat/lib/utils/getopt/getopt_long.c` and `common/shell/wifi/wifi_credentials_shell.c` are the patched files (`zephyr_wifi_shell_patched`) |
| `zephyr/0014-wifi-credentials-shell-field-lengths.patch` | zephyr | `wifi cred add` (`wifi_credentials_shell.c`): the anonymous identity (`-a`) and the key password (`-K`) are checked against the stored entry's 16-byte arrays instead of the Wi-Fi management API's limits (64, 128), which let them run on into the following fields, the PSK among them; `-t/--timeout`, listed in the options and the help, sets the entry's timeout (seconds, 0 to `INT32_MAX`; anything else is "Invalid timeout" and `-EINVAL`) |
| `zephyr/0015-wifi-shell-printable-ssid.patch` | zephyr | SSIDs are printed as text: printable ASCII (0x20 to 0x7e) as it is, `\` and every other byte as `\xNN`, by `wifi scan`, `wifi status`, `wifi ap status` (`wifi_shell.c`, from the SSID's length, so a NUL byte shows too), `wifi cred list` and `wifi cred delete` (`wifi_credentials_shell.c`), so that the SSID of an access point in range cannot send control sequences to the terminal; the scan table keeps its 32 columns for a printable SSID. `common/shell/wifi/wifi_shell.c` has the same function |
| `zephyr/0016-zperf-iperf3-server-listen-failure.patch` | zephyr | zperf's iperf3 server (`subsys/net/lib/zperf/zperf_iperf3_server.c`): when the last listening socket fails, the server is stopped (the test ended, `enabled` cleared), so the next `zperf tcp download` opens a new socket |
| `zephyr/0017-zperf-shell-attached-option-values.patch` | zephyr | `zperf ... upload` and `upload2` (`subsys/net/lib/zperf/zperf_shell.c`): an option counts the words it took, so a value attached to it (`-S5`) does not shift the positional arguments |
| `zephyr/0018-sensor-shell-stream-running-request.patch` | zephyr | `sensor stream` (`drivers/sensor/sensor_shell_stream.c`): one command at a time has the stream, from the check of the existing stream to the submission, so the stored handle and session are those of the running request; `on` while the stream runs (its handle names an allocated submission) leaves it running and fails with `A stream is already running` (`-EBUSY`), and after `off` or an error that ended the stream, `on` starts one |
| `zephyr/0019-shell-telnet-sensor-stream-client.patch` | zephyr | A stream started from the Telnet shell ends when its client goes: the Telnet backend counts its clients (`shell_telnet_terminal()`), and the stream's processing compares the number at each completion |
| `zephyr/0020-sensor-shell-stream-on-argument-count.patch` | zephyr | `sensor stream <device> on` without its trigger and operation fails with `Wrong number of arguments (3)` (`-EINVAL`) instead of comparing the null pointer after the last word with the trigger names. `common/compat/sensor_shell_stream.c` does the same |
| `zephyr/0021-sensor-shell-value-range.patch` | zephyr | The value of `sensor attr_set` (`parse_sensor_value()` of `drivers/sensor/sensor_shell.c`): an integer part out of the 32-bit `long`'s range (`strtol()`'s `ERANGE`) is invalid (`Sensor value '...' invalid`) instead of being taken as `LONG_MAX` or `LONG_MIN` |
| `zephyr/0022-shell-completion-insert-fit.patch` | zephyr | Tab completion (`subsys/shell/shell.c`, `shell_ops.[ch]`): when the rest of the one candidate's name does not fit in the command buffer, neither it nor the space after it is inserted. The shell engine's line editor (`common/compat/shell_engine/cli.c`) does the same |
| `zephyr/0023-wifi-shell-passphrase-warning-last-type.patch` | zephyr | `wifi connect` (`wifi_shell.c`) and `wifi cred add` (`wifi_credentials_shell.c`) warn `Passphrase provided without security configuration` by the type the options leave, so that `-k 1 -k 0` is warned about. `common/shell/wifi/wifi_shell.c` does the same |
| `zephyr/0024-i2c-shell-read-count-check.patch` | zephyr | `i2c read` and `i2c direct_read` (`drivers/i2c/i2c_shell.c`, after 0004) refuse a byte count below 1 or that is not a number (`Invalid number of bytes: <count>`, `-EINVAL`), instead of reading the `uint8_t` length of a negative count into the 64-byte buffer. `common/shell/i2c/i2c_shell.c` is the patched file |

- **Applying**: `source script/setup.sh` applies them to the modules' working trees with `west patch apply`
  (no commits; `git -C zephyr/zephyr status` shows them as changes). Patches already applied are skipped,
  so sourcing it again changes nothing. A copy of the set applied is kept in `zephyr/.west/local-patches/`;
  when `patches.yml` or a patch changes, that set is taken back first and the current one applied (a patch
  removed from the list does not stay in a tree). When applying fails, the patches applied are taken back.
- **After changing a patch**: set its `sha256sum` in `patches.yml` to the value of `sha256sum <file>`, then
  source `script/setup.sh` again.
- **Taking them back**: run `west patch reverse` in `zephyr/` and remove `zephyr/.west/local-patches/`. If
  that fails, restore each tree with `git -C <tree> checkout -- .` as `setup.sh` says, remove the copy and
  source it again. The application does not build on trees without the patches (`prj.conf` sets the
  patches' `CONFIG_RP2040_ROM_MEM_OPS`, `CONFIG_I2C_DW_RP2040_DMA` and `CONFIG_SPI_PL022_DMA_MIN_LEN`, and `CONFIG_RP2040_PICO_DIVIDER` stops in CMake without
  `CONFIG_ARM_RP2040_DIVIDER_SAVE`; without 0008 the check of the code in RAM stops the build).
- **Moving to a newer Zephyr**: take the patches back first as above, change the versions in
  `manifest/west.yml` and run `west update`. Remake each patch on the new trees, put it in `patches/`,
  update its `sha256sum`, apply them with `source script/setup.sh` and build. After remaking 0003, run
  `script/host_tests.sh`: bring the upstream changes that `i2c_dw_sync` shows into the shared core
  (`common/drivers/i2c_dw/`), or add the reason not to to the list at the top of `i2c_dw.c`, then
  rewrite the expected differences with `common/tests/i2c_dw_sync.py ... --update` (the tests of
  [The DesignWare I2C core](../common/drivers/i2c_dw/README.md)).
  0006 is made from `common/shell/sensor/sensor_shell.c` (with the new tree's upstream file
  merged into it first), so that `zephyr_sensor_shell_patched` passes.

### boot2 at clock divider 2

The read boot2 uses (EBh) is rated for 108 MHz or more by the AT25SF128A's data sheet. With clk_sys at
125 MHz the divider is even, so 62.5 MHz is the most (the same divider as the FreeRTOS and ThreadX builds' Pico SDK
boot2). On the board, `devmem 0x18000014` (the SSI's BAUDR) reads 2.

### The divider (`CONFIG_RP2040_PICO_DIVIDER`)

`CONFIG_RP2040_PICO_DIVIDER` (on by default) of the RP2040 part's module (`common/chip/rp2040/port/zephyr/`) builds
the Pico SDK's `divider_hardware.S` from hal_rpi_pico and wraps `__aeabi_idiv`, `__aeabi_idivmod`, `__aeabi_uidiv`,
`__aeabi_uidivmod`, `__aeabi_ldivmod` and `__aeabi_uldivmod` to it (the linker's `--wrap`, the module's
`CMakeLists.txt`). Without it they
are libgcc's shift-and-subtract loops.

- The routines do not lock interrupts (`PICO_DIVIDER_DISABLE_INTERRUPTS=0`). When an interrupt handler
  divides in the middle of a division, the routine sees DIRTY and saves the divider itself. When a thread
  is switched out in the middle of one, the patch's `CONFIG_ARM_RP2040_DIVIDER_SAVE` (selected by
  `CONFIG_RP2040_PICO_DIVIDER`) saves it in PendSV: only when DIRTY is set, the four registers go to 20 bytes
  of `struct _thread_arch`, and a thread that was not dividing comes back with DIRTY clear (the Pico SDK's
  FreeRTOS port of the FreeRTOS build saves the four words at every switch; ThreadX's Cortex-M0 port of the ThreadX
  build does not save them at a switch).
- A division by zero gives the Pico SDK routines' results (the same in the four builds): for 32 bits a
  saturated quotient (0 for 0 / 0) and a remainder of 0; for 64 bits the same as libgcc's.

### The boot ROM's `memcpy` and `memset` (`CONFIG_RP2040_ROM_MEM_OPS`)

With the patch's `CONFIG_RP2040_ROM_MEM_OPS` (set in `prj.conf`), the SoC's CMake wraps `memcpy`,
`memset`, `__aeabi_memcpy*` and `__aeabi_memset*` (the linker's `--wrap`) to the RP2040 boot ROM's
routines, split as the Pico SDK's `pico_mem_ops` does. This covers the calls from inside picolibc and
those GCC emits for struct copies and loops. Without it they are picolibc's byte loops. The routines are
looked up in the ROM's function table on first use and kept in `.bss`, so `arch_early_memset` and
`arch_early_memcpy`, which clear `.bss` and copy `.data`, call picolibc's. The NuttX build has the same
routines as a patch of NuttX (`nuttx/patches/nuttx/0010`; "The C library's `memcpy` and `memset`" in
[the NuttX build's design](nuttx-porting.md)).

## Tests

`zephyr/script/host_tests.sh` first runs the tests shared with the NuttX, FreeRTOS and ThreadX builds
(`common/tests/`, run by `common/tests/run.sh`). They are described in the tests sections of the drivers' documents
([NINA-W102](../common/drivers/nina/README.md), [DesignWare I2C](../common/drivers/i2c_dw/README.md),
[LSM6DSO](../common/drivers/lsm6dso/README.md), [the compatibility layer](../common/compat/README.md)). It then
tests the NINA's Zephyr binding on the PC with fake Zephyr headers (`nina_boundary`, `nina_boundary_passthrough`,
`nina_boundary_spi_dma`, `nina_bus_spi_dma_threshold`, `passthrough`, `nina_socket`, `nina_net`; the fakes are in
`zephyr/app/usb-console/tests/`), described in the tests section of [The NINA-W102 driver](../common/drivers/nina/README.md).
Last it checks the following.

| Test | Covers |
|---|---|
| `log_ram_backend` | The RAM log's Zephyr part (`common/compat/port/zephyr/`) with the shared ring, front end and `dmesg`, on fake Zephyr headers (`tests/log_fakes`, whose `log_output_msg_process()` writes a line as Zephyr's does, with the custom time stamp): the init (clock, custom time stamp, ring check, `No logs.`), lines with `[HH:MM:SS.uuuuuu]`, printk strings, a line longer than the output's buffer, a fatal error's message with interrupts already disabled, the ring kept across a restart |
| `log_ram_zephyr_headers` | The three sources of the RAM log and `dmesg`, compiled as `log_ram.cmake` and `dmesg_shell.cmake` compile them, read no header of the compatibility layer outside the RAM log's, and none of its substitutes of Zephyr's headers |
| local patches | `patches.yml` lists each patch file exactly once, and the `sha256sum` of each entry is that of its file (`west patch` refuses the patch otherwise) |
| `host/imu_host` (syntax) | The PC side's `host/imu_host/*.py` parse as Python |
