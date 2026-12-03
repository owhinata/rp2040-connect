/* SPDX-License-Identifier: Apache-2.0 */
/* The Contiki-NG part of the kernel commands of the builds on the Pico SDK
 * (common/shell/kernel/port/kernel_shell_pico_sdk_os.h, which describes
 * each item; common/shell/kernel/port/pico_sdk/kernel_shell_pico_sdk.c
 * registers the commands): the kernel's name and version for "version",
 * and "ps" on the run time that the platform keeps of the executors' tasks
 * and of the processes (contiki/platform/executor.h).  The version is
 * Contiki-NG's release tag (contiki/contiki-ng.cmake, given by the build
 * as CONTIKI_NG_RELEASE).  kernel_shell_pico_sdk.c's "free" is not in the
 * table of commands (contiki/app/usb-console/src/commands.c): the build's
 * own is contiki_kernel_shell.c's.
 */

#include <stddef.h>
#include <stdint.h>

#include "contiki.h"
#include "sys/stack-check.h"

#include <zephyr/shell/shell.h>

#include "executor.h"
#include "idle.h"
#include "kernel_shell_pico_sdk_os.h"
#include "ps_interval.h"

const char *
kernel_shell_pico_sdk_os_kernel_name(void)
{
  return "Contiki-NG";
}
/*---------------------------------------------------------------------------*/
const char *
kernel_shell_pico_sdk_os_kernel_version(void)
{
  return CONTIKI_NG_RELEASE;
}
/*---------------------------------------------------------------------------*/
/* The rows as the Embassy build's "ps" shows its tasks
 * (embassy/app/usb-console/src/shell/kernel.rs), in the FreeRTOS build's
 * columns: the upper executor's tasks (PRIO 2), the middle one's (1), the
 * processes of the main loop (0), "IDLE" (the main loop outside the
 * processes: the kernel's own work and the idle wait), "(other)" when a
 * process past the platform's table has run.  The share of the CPU is of
 * the interval since the previous "ps" (since the start for the first),
 * the idle wait's included: the rows' times add up to that interval (they
 * are all taken at once), which is the share's denominator, as the
 * FreeRTOS and ThreadX builds' run-time total; the devices' interrupt
 * handlers count in the context they interrupted.  The tasks and
 * the processes share one stack: their STACK FREE is "-", and the row
 * "(stack)" shows the stack's free part at its deepest use so far, as the
 * line "stack:" of "free" (contiki_kernel_shell.c).  Then the CPU load over
 * the same interval as the IMU service's "cpu_active" measures it (idle
 * windows; the handlers count as load: common/compat/port/pico_sdk/idle.c).
 * The shell's sessions run in the main loop, one command at a time each,
 * so the static rows are used by one "ps" at a time.
 */
int
kernel_shell_pico_sdk_os_ps(const struct shell *sh, size_t argc, char **argv)
{
  static struct executor_ps_row rows[EXECUTOR_PS_ROWS_MAX];
  size_t reserve = stack_check_get_reserved_size();
  size_t used = stack_check_get_usage();
  uint64_t elapsed = 0;
  uint64_t window_us;
  int permille_window;
  size_t count;

  (void)argc;
  (void)argv;

  count = executor_ps_list(rows);
  permille_window = idle_ps_window(&window_us);
  for(size_t i = 0; i < count; i++) {
    elapsed += rows[i].run_us;
  }

  shell_print(sh, "%-20s %-5s %4s %10s %6s", "NAME", "STATE", "PRIO", "STACK FREE", "CPU");
  for(size_t i = 0; i < count; i++) {
    const struct executor_ps_row *row = &rows[i];
    unsigned int permille = ps_interval_permille(row->run_us, elapsed);

    shell_print(sh, "%-20s %-5c %4u %10c %4u.%u%%", row->name, row->state,
                (unsigned int)row->prio, '-', permille / 10, permille % 10);
  }
  shell_print(sh, "%-20s %-5c %4c %10lu %6c", "(stack)", '-', '-',
              (unsigned long)(used < reserve ? reserve - used : 0), '-');
  shell_print(sh, "STATE: X running, R ready, B blocked");
  shell_print(sh, "PRIO: 2 upper executor (SPARE_IRQ_0), 1 middle executor (SPARE_IRQ_1), "
                  "0 main loop");
  shell_print(sh, "cpu_active: %d.%d%% in the %llu.%03llu s since the previous \"ps\"",
              permille_window / 10, permille_window % 10,
              (unsigned long long)(window_us / 1000000u),
              (unsigned long long)(window_us / 1000u % 1000u));
  return 0;
}
/*---------------------------------------------------------------------------*/
