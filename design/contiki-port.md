# The Contiki-NG port

English | [日本語](contiki-port-ja.md)

The firmware of this repository is the same firmware built on several OSes (Zephyr, NuttX, Pico SDK +
FreeRTOS, Pico SDK + ThreadX, and a Rust rewrite on Embassy). This document describes the inside of the
build on the Pico SDK and Contiki-NG (`contiki/`). Its use is in [`contiki/README.md`](../contiki/README.md),
the details in the comment at the top of each file.

The build uses Contiki-NG release/v5.2's kernel only: `os/contiki-main.c` as it is, and the processes and
timers of `os/sys`; the network is turned off with Contiki-NG's null parts (nullnet, nullmac, nullrouting).
The start, clocks and USB are the Pico SDK 2.3.1's. For now it has the USB shell with the generic commands
and the RAM log, the key-value store and the record of fatal errors. The shared sources of `common/` are written on Zephyr's API; the other builds on the Pico
SDK run them on a layer that provides that API under Zephyr's names (the "compatibility layer",
`common/compat`). Contiki-NG has no threads, so this build takes only the parts of the layer that need no
thread of their own, and writes the shell's sessions itself.

## Directories

| Where | Holds |
|---|---|
| `contiki/app/usb-console/` | the build (`CMakeLists.txt`), Contiki-NG's application settings (`project-conf.h`), `src/`: the process "console" (`console.c`: the USB session), the table of commands (`commands.c`), the prompt (`console.h`) |
| `contiki/platform/` | Contiki-NG on the RP2040 with the Pico SDK: the kernel's build (`contiki_ng.cmake`), the configuration (`contiki-conf.h`), the start's stages and the idle wait (`platform.c`), the clock (`clock.c`), the real-time timer (`rtimer-arch.c`), the interrupt switch (`int-master.c`), the watchdog (`watchdog.c`) |
| `contiki/lib/compat/` | the part of the compatibility layer the build uses (`compat.cmake`, with `contiki_common()`, which adds a part of `common/` with its shared cmake function), the primitives of the layer's generic kernel part for an OS without threads (`zephyr_kernel_os_impl.h`, `zephyr_kernel_os.c`, `priorities_os.h`), and the Contiki-NG part of the fatal error exit (`fault_os.c`, `fault_os_stack.h`) |
| `contiki/lib/shell/` | the shell (`shell.cmake`): the sessions and the commands that wait (`shell_session.c`, `include/shell_session.h`, `include/shell_pt.h`), this build's `sleep` and `free` (`contiki_kernel_shell.c`), the OS parts of the generic commands (`kernel_shell_os_impl.h`, `kernel_shell_pico_sdk_os.c`) |
| `contiki/tests/` | host tests (`platform/`, `kv/`, `console/`) and the fakes of the Pico SDK and the flash (`pico_fake/`) |
| `contiki/script/` | `setup.sh`, `build.sh`, `flash.sh`, `format.sh`, `host_tests.sh` |

`contiki/contiki-ng` (fetched at the configuration by `contiki/contiki-ng.cmake`), `contiki/pico-sdk`,
`contiki/toolchain` and `contiki/picotool` are not in Git. Contiki-NG's sources are built unchanged.

## The platform

- The clock is the TIMER in milliseconds (`CLOCK_SECOND` 1000); the event timers are woken by one of the
  TIMER's alarms, the real-time timer has another.
- The idle wait (`platform_idle()`) is WFI with the interrupts masked, so that a poll from an interrupt
  between the main loop's check and the WFI is not lost.
- The start (`platform_init_stage_one()`) first starts the RAM log (`log_ram_initialize()`, the ring kept in
  the Pico SDK's uninitialized RAM across a restart), then takes the record of the fatal error that ended
  the last run (`fault_boot()`), as the other builds on the Pico SDK start `main()`; the stdio comes in the
  second stage.
- The one stack (the processes and the interrupt handlers) is 8 KiB at the top of the scratch RAM
  (`PICO_STACK_SIZE` 0x2000, SCRATCH_Y from 0x20040000). Contiki-NG's stack check
  (`os/sys/stack-check.c`) fills it with a pattern at the start; `_stack` and `_stack_origin` are the Pico
  SDK's `__StackBottom` and `__StackTop` (`--defsym` in `contiki_ng.cmake`). Its periodic process is off
  (`STACK_CHECK_CONF_PERIODIC_CHECKS 0`); `free` reads the result, and the idle wait checks the stack's
  bottom (see "Fatal errors").

## The compatibility layer on one thread

Contiki-NG's processes are protothreads that the main loop runs one after another on the one stack; a process
that runs cannot be left until it returns. To the layer, the main loop with every process in it is its one
thread, and the interrupt handlers are its ISRs. The primitives (`contiki/lib/compat/zephyr_kernel_os_impl.h`):

| Primitive | Here |
|---|---|
| the thread, its priority | one handle (`z_os_contiki_main`, name "main"), priority 0 |
| `z_os_thread_start()`, `z_os_thread_exit()` | `-ENOSYS`; `panic()` |
| `z_os_task_lock()`, `z_os_isr_lock()` | PRIMASK (`save_and_disable_interrupts()`), the first with a nesting count |
| the wake flag, `z_os_wait()`, `z_os_sleep()` | one flag; WFE until it is set or the time has come (`best_effort_wfe_or_timeout()`). The interrupt handlers run meanwhile, the other processes do not |
| `z_os_wake_from_isr()` | sets the flag and `__sev()` |
| thread-local storage | one pointer, which a session sets to its console while it runs |
| `k_mutex` | a nesting count: no other holder can exist, so a lock never waits |
| clock | the TIMER (`rp2040_timer_us()`); ticks of 1 ms |
| `Z_OS_ASSERT()` | `app_assert_failed()` of the fatal error exit (file and line), as the FreeRTOS build's `configASSERT()` |

Of `common/`, the build adds the files that need no thread of their own, unchanged
(`contiki/lib/compat/compat.cmake`, `contiki/lib/shell/shell.cmake`):

| Added | Not added (why) |
|---|---|
| `compat/kernel_generic/zephyr_kernel.c`, `zephyr_mutex.c` | `compat/zephyr_init.c`, `zephyr_work.c`, `zephyr_rtio_workq.c` (work queue threads) |
| `compat/port/pico_sdk/zephyr_sys_clock.c`, `zephyr_hwinfo.c`, `shell_stdio.c`, `stdio_wrap.c`, `fault.c`, `compat/log/fault_record.c` | `compat/port/pico_sdk/idle.c` (the idle pass's `cpu_active` and LED), `irq_stack.c` (the interrupt stack for `ps`; the one stack is the stack check's) |
| `compat/shell_engine/cli.c`, `getopt_state.c`, `shell_console.c`, `shell_engine.c`, `shell_argv.c` | `compat/shell_engine/shell_serial.c`, `shell_telnet.c` (each session is a thread; replaced by `contiki/lib/shell`) |
| `compat/shell_cmd/zshell.c`, `subcmd.c`, `fnmatch.c`, `getopt.c`, `getopt_long.c` | `compat/sensor_shell_stream.c`, `zephyr_net_mgmt.c`, the `zperf` server (threads) |
| `compat/log/log_ram.c`, `log_ring.c` | |
| `shell/kernel/kernel_shell.c` (its `sleep` and `free` are not in the table), `shell/kernel/port/pico_sdk/kernel_shell_pico_sdk.c` (`version`), `shell/dmesg/dmesg_shell.c` | `ps` |
| `app/app_main.c` (its first log line and the store's mount; the other modules it starts are not built) | `app/app_init.c` (the Wi-Fi credentials and the threads) |
| the key-value store with the functions of `compat/port/pico_sdk/kv.cmake` (`zephyr_flash_kv.c`, the copies of Zephyr's settings, NVS and CRC-8, `chip/rp2040/rp2040_flash_kv.c`, `chip/rp2040/port/pico_sdk/rp2040_flash_kv_os.c`, the linker script parts), `services/kv/port/pico_sdk/kv_store.cmake` (`kv_store.c`, `port/generic/kv_store_wipe.c`) and `shell/kv/port/pico_sdk/kv_shell.cmake` (`kv_shell.c`, `compat/lib/utils/hex.c`) | the Wi-Fi credentials (`compat/wifi_credentials*.c`: added with Wi-Fi, as `compat/port/pico_sdk/wifi.cmake` adds them on the other builds) |

The sessions read `common/compat/internal/cli.h` (the line editor), through `contiki/lib/shell/include/shell_session.h`.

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
  between processes. An overflow is found at the next idle wait, unless it has made the firmware fail
  before. The RP2040's MPU (the Pico SDK's `PICO_USE_STACK_GUARDS`) is not used: on the Cortex-M0+ a write
  into the guard would lock the core up, since the HardFault's own exception frame goes into the guard too,
  and nothing would restart the board.

## The shell

The engine is the other builds' (`common/compat/shell_engine`: the line editor, the command table and its
execution, the consoles). The sessions are `contiki/lib/shell`'s, and behave as the other builds' serial
session (`shell_serial.c`).

- A session (`struct shell_session`) is the line editor, a console and a protothread
  (`shell_session_input()`) that a process spawns for each read: it feeds the characters to the editor
  bound to its console, and runs the command's protothread when a command has started one. Each process may
  have one session; the USB session is the process "console" (`src/console.c`), and a second session is a
  second process of the same form (the host test runs two).
- The process "console" waits for a poll: stdio_usb's callbacks (characters arrived, DTR changed) poll it.
  50 ms after a terminal opens the port it writes `"\r\n"`, the prompt and the line typed so far, as the
  other builds' session.
- The session's console is the default console: what a process prints with `printf()` goes to the USB.

### The commands that wait

A command that waits (for now `sleep`) cannot block in its handler: the whole main loop would stop. Its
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
runs meanwhile. `reboot` and `bootsel` stay in their handler (100 ms with the main loop stopped; the USB's
interrupt sends the last line).

The rules for a command's protothread:

1. **What lives across a wait is in the state**, `SHELL_PT_STATE(sh, type)` (`SHELL_PT_STATE_SIZE` bytes per
   session, checked at compile time), never in local variables. The handler fills it.
2. **argv is not kept**: the command handling frees its copy of the words when the handler returns. The
   handler parses and copies what it needs.
3. **Every wait's condition includes `shell_pt_cancelled(sh)`**, and after the wait the protothread stops
   what it started (`etimer_stop()`) and ends. `shell_session_cancel()` cancels a session's command; the USB
   session does not use it (its command runs to the end after the terminal closes, as in the other builds).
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
   own) does the rest itself or fails; `sleep` waits there with `k_sleep()`.

## Differences from the FreeRTOS build

The commands' syntax and the form of their output are the FreeRTOS build's. What differs:

| Point | FreeRTOS build | Contiki-NG build |
|---|---|---|
| Prompt, USB product name | `freertos:~$ `, "FreeRTOS USB Console" | `contiki:~$ `, "Contiki-NG USB Console" |
| `version` | `FreeRTOS kernel <version>, …` | `Contiki-NG release/v5.2, …` |
| `free` | one line (malloc) | the malloc line and `stack: reserve 8192 bytes, used at most N` (one stack, as the Embassy build) |
| `ps` | present | not yet |
| `fault` | "In task" is the task | "In task" is the Contiki-NG process (`main` between processes); a stack overflow is found at the next idle wait, named `main` |
| `dmesg` after the start | the settings' `fs_nvs` lines before "USB console started" (the Wi-Fi credentials mount them first) | after it (no Wi-Fi credentials yet: `app_main()` mounts the store) |
| `sleep` | the session's task waits in `k_sleep()` | a protothread on an event timer; the same wait (ms to ms + 1) |
| The wait from DTR to the prompt | the session's thread polls every 50 ms | a 50 ms event timer |

## Host tests

`contiki/script/host_tests.sh [-v]` builds with the host's `cc`, on fakes of the Pico SDK
(`contiki/tests/pico_fake`: the TIMER and its alarms, PRIMASK, WFI and WFE, the stdio; the key-value area
at the address the firmware reads it, with the SDK's program, erase and `flash_safe_execute()`, each
operation checked to come with the interrupts off, inside the area and aligned), and runs:

| Test | Covers |
|---|---|
| `platform` | the kernel on the platform: the start's stages with the RAM log's start and the last fault's record, the clock, polls and events, the idle wait with the stack check, the event timers' wake-up, the callback and real-time timers, the critical sections |
| `kv` | the store as the firmware builds it, on the layer's primitives for one thread: an area another OS's firmware left (Zephyr's NVS, written byte by byte in the test) mounted and read without a write; a new key and a changed value appended in Zephyr's format with the rest untouched; delete; garbage collection that keeps the other entries (a Wi-Fi credential); data of another format not used, not touched, reported; the wipe |
| `console` | the shell, built as the firmware builds it: the USB session's open; the same transcript as the other builds' serial session for the same keys (editing, Tab completion, history, Ctrl-C, the longest line, the commands' errors); each command's output with the FreeRTOS shell and key-value tests' inputs (`fault`, `kv` on the fake flash with the store mounted at the start, `dmesg` with the mount's lines); the banner of the last fault; `sleep` (no prompt and no input while it waits, Ctrl-C and a line after it, 0 and the longest); two sessions that sleep without holding each other up; cancel; the layer's primitives on one thread; `fault_os.c` (the running process's name, `main` outside, nothing for what is outside the RAM and the flash; the stack's bottom overwritten ends in the exit, also from the idle wait) |
