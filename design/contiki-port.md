# The Contiki-NG port

English | [日本語](contiki-port-ja.md)

The firmware of this repository is the same firmware built on several OSes (Zephyr, NuttX, Pico SDK +
FreeRTOS, Pico SDK + ThreadX, and a Rust rewrite on Embassy). This document describes the inside of the
build on the Pico SDK and Contiki-NG (`contiki/`). Its use is in [`contiki/README.md`](../contiki/README.md),
the details in the comment at the top of each file.

The build uses Contiki-NG release/v5.2's kernel only: `os/contiki-main.c` as it is, and the processes and
timers of `os/sys`; the network is turned off with Contiki-NG's null parts (nullnet, nullmac, nullrouting).
The start, clocks and USB are the Pico SDK 2.3.1's. For now it has the USB shell with the generic commands
and the RAM log. The shared sources of `common/` are written on Zephyr's API; the other builds on the Pico
SDK run them on a layer that provides that API under Zephyr's names (the "compatibility layer",
`common/compat`). Contiki-NG has no threads, so this build takes only the parts of the layer that need no
thread of their own, and writes the shell's sessions itself.

## Directories

| Where | Holds |
|---|---|
| `contiki/app/usb-console/` | the build (`CMakeLists.txt`), Contiki-NG's application settings (`project-conf.h`), `src/`: the process "console" (`console.c`: the USB session), the table of commands (`commands.c`), the prompt (`console.h`) |
| `contiki/platform/` | Contiki-NG on the RP2040 with the Pico SDK: the kernel's build (`contiki_ng.cmake`), the configuration (`contiki-conf.h`), the start's stages and the idle wait (`platform.c`), the clock (`clock.c`), the real-time timer (`rtimer-arch.c`), the interrupt switch (`int-master.c`), the watchdog (`watchdog.c`) |
| `contiki/lib/compat/` | the part of the compatibility layer the build uses (`compat.cmake`), and the primitives of the layer's generic kernel part for an OS without threads (`zephyr_kernel_os_impl.h`, `zephyr_kernel_os.c`, `priorities_os.h`) |
| `contiki/lib/shell/` | the shell (`shell.cmake`): the sessions and the commands that wait (`shell_session.c`, `include/shell_session.h`, `include/shell_pt.h`), this build's `sleep` and `free` (`contiki_kernel_shell.c`), the OS parts of the generic commands (`kernel_shell_os_impl.h`, `kernel_shell_pico_sdk_os.c`) |
| `contiki/tests/` | host tests (`platform/`, `console/`) and the fakes of the Pico SDK (`pico_fake/`) |
| `contiki/script/` | `setup.sh`, `build.sh`, `flash.sh`, `format.sh`, `host_tests.sh` |

`contiki/contiki-ng` (fetched at the configuration by `contiki/contiki-ng.cmake`), `contiki/pico-sdk`,
`contiki/toolchain` and `contiki/picotool` are not in Git. Contiki-NG's sources are built unchanged.

## The platform

- The clock is the TIMER in milliseconds (`CLOCK_SECOND` 1000); the event timers are woken by one of the
  TIMER's alarms, the real-time timer has another.
- The idle wait (`platform_idle()`) is WFI with the interrupts masked, so that a poll from an interrupt
  between the main loop's check and the WFI is not lost.
- The start (`platform_init_stage_one()`) first starts the RAM log (`log_ram_initialize()`, the ring kept in
  the Pico SDK's uninitialized RAM across a restart), then the stdio.
- The one stack (the processes and the interrupt handlers) is 8 KiB at the top of the scratch RAM
  (`PICO_STACK_SIZE` 0x2000, SCRATCH_Y from 0x20040000). Contiki-NG's stack check
  (`os/sys/stack-check.c`) fills it with a pattern at the start; `_stack` and `_stack_origin` are the Pico
  SDK's `__StackBottom` and `__StackTop` (`--defsym` in `contiki_ng.cmake`). Its periodic process is off
  (`STACK_CHECK_CONF_PERIODIC_CHECKS 0`); `free` reads the result.
- The image keeps out of the key-value area (the last 8 KiB of the flash), with the linker script parts of
  the builds on the Pico SDK (`common/chip/rp2040/port/pico_sdk/ld`).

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
| `Z_OS_ASSERT()` | `panic()` |

Of `common/`, the build adds the files that need no thread of their own, unchanged
(`contiki/lib/compat/compat.cmake`, `contiki/lib/shell/shell.cmake`):

| Added | Not added (why) |
|---|---|
| `compat/kernel_generic/zephyr_kernel.c`, `zephyr_mutex.c` | `compat/zephyr_init.c`, `zephyr_work.c`, `zephyr_rtio_workq.c` (work queue threads) |
| `compat/port/pico_sdk/zephyr_sys_clock.c`, `zephyr_hwinfo.c`, `shell_stdio.c`, `stdio_wrap.c` | `compat/port/pico_sdk/fault.c`, `idle.c`, `irq_stack.c` (the OS foundation of the builds on the Pico SDK: `fault`, `cpu_active`) |
| `compat/shell_engine/cli.c`, `getopt_state.c`, `shell_console.c`, `shell_engine.c`, `shell_argv.c` | `compat/shell_engine/shell_serial.c`, `shell_telnet.c` (each session is a thread; replaced by `contiki/lib/shell`) |
| `compat/shell_cmd/zshell.c`, `subcmd.c`, `fnmatch.c`, `getopt.c`, `getopt_long.c` | `compat/sensor_shell_stream.c`, `zephyr_net_mgmt.c`, the `zperf` server (threads) |
| `compat/log/log_ram.c`, `log_ring.c` | |
| `shell/kernel/kernel_shell.c` (its `sleep` and `free` are not in the table), `shell/kernel/port/pico_sdk/kernel_shell_pico_sdk.c` (`version`), `shell/dmesg/dmesg_shell.c` | `ps` |
| `app/app_main.c` (its first log line; the modules it starts are not built) | |

The sessions read `common/compat/internal/cli.h` (the line editor), through `contiki/lib/shell/include/shell_session.h`.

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
| `ps`, `fault` | present | not yet |
| `sleep` | the session's task waits in `k_sleep()` | a protothread on an event timer; the same wait (ms to ms + 1) |
| The wait from DTR to the prompt | the session's thread polls every 50 ms | a 50 ms event timer |

## Host tests

`contiki/script/host_tests.sh [-v]` builds with the host's `cc`, on fakes of the Pico SDK
(`contiki/tests/pico_fake`: the TIMER and its alarms, PRIMASK, WFI and WFE, the stdio), and runs:

| Test | Covers |
|---|---|
| `platform` | the kernel on the platform: the start's stages and the RAM log's start, the clock, polls and events, the idle wait, the event timers' wake-up, the callback and real-time timers, the critical sections |
| `console` | the shell, built as the firmware builds it: the USB session's open; the same transcript as the other builds' serial session for the same keys (editing, Tab completion, history, Ctrl-C, the longest line, the commands' errors); each command's output with the FreeRTOS shell test's inputs; `sleep` (no prompt and no input while it waits, Ctrl-C and a line after it, 0 and the longest); two sessions that sleep without holding each other up; cancel; the layer's primitives on one thread |
