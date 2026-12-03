/* SPDX-License-Identifier: Apache-2.0 */
/* "nina" of the Contiki-NG build: common/shell/nina/nina_shell.c with the
 * same subcommand, help, output and errors.  "nina version" asks the module
 * for its firmware's version (nina_wifi_fw_version_pt(), which waits) as
 * the command's protothread (contiki/lib/shell/include/shell_pt.h), then
 * prints it with the capability bits.  "nina passthrough confirm" prints
 * the shared file's two lines, waits PASSTHROUGH_RESTART_DELAY_MS (the
 * shared file's k_msleep(), here an event timer in the command's
 * protothread) and restarts the board into the NINA passthrough mode
 * (nina_passthrough_request(), common/drivers/nina/include/
 * nina_passthrough.h; contiki/platform/platform.c runs the mode at the
 * next start).  On no session (shell_pt.h) both fail (-EINVAL) before they
 * print.
 */

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "contiki.h"

#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>

#include "nina_contiki.h"
#include "nina_passthrough.h"
#include "nina_wifi.h"
#include "shell_pt.h"

/* Time for the USB code to send the command's last message before the
 * restart.
 */
#define PASSTHROUGH_RESTART_DELAY_MS 100

struct nina_shell_state {
  struct nina_wifi_call call;
  char version[NINA_WIFI_FW_VERSION_SIZE];
};

struct nina_passthrough_state {
  struct etimer timer;
};

static PT_THREAD(version_thread(struct pt *pt, const struct shell *sh))
{
  struct nina_shell_state *st = SHELL_PT_STATE(sh, struct nina_shell_state);
  uint32_t module, in_use;

  PT_BEGIN(pt);
  PT_SPAWN(pt, &st->call.pt, nina_wifi_fw_version_pt(&st->call, st->version));
  if(st->call.ret) {
    shell_error(sh, "NINA version request failed: %d", st->call.ret);
    PT_EXIT(pt);
  }
  nina_wifi_capabilities(&module, &in_use);
  shell_print(sh, "NINA firmware: %s", st->version);
  shell_print(sh, "NINA capabilities: 0x%08x (in use 0x%08x)", (unsigned int)module,
              (unsigned int)in_use);
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static int
cmd_nina_version(const struct shell *sh, size_t argc, char **argv)
{
  ARG_UNUSED(argc);
  ARG_UNUSED(argv);
  if(shell_pt_state(sh) == NULL) {
    return -EINVAL;
  }
  return shell_pt_start(sh, version_thread);
}
/*---------------------------------------------------------------------------*/
/* "nina passthrough confirm": the request, then the restart.  A session
 * that goes away meanwhile does not stop it.
 */
static PT_THREAD(passthrough_thread(struct pt *pt, const struct shell *sh))
{
  struct nina_passthrough_state *st = SHELL_PT_STATE(sh, struct nina_passthrough_state);

  PT_BEGIN(pt);
  etimer_set(&st->timer, PASSTHROUGH_RESTART_DELAY_MS * CLOCK_SECOND / 1000);
  PT_WAIT_UNTIL(pt, etimer_expired(&st->timer));
  nina_passthrough_request();
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static int
cmd_nina_passthrough(const struct shell *sh, size_t argc, char **argv)
{
  ARG_UNUSED(argc);
  if(strcmp(argv[1], "confirm") != 0) {
    shell_error(sh, "Type \"nina passthrough confirm\" to restart into the NINA "
                    "passthrough");
    return -EINVAL;
  }
  if(shell_pt_state(sh) == NULL) {
    return -EINVAL;
  }
  shell_print(sh, "Restarting into the NINA passthrough: the USB port relays to the "
                  "NINA's UART (for esptool).");
  shell_print(sh, "To leave it: close the port at %u bps, or press RESET.",
              NINA_PASSTHROUGH_EXIT_BAUD);
  return shell_pt_start(sh, passthrough_thread);
}
/*---------------------------------------------------------------------------*/
/* The shared file's order: "passthrough", then "version". */
SHELL_STATIC_SUBCMD_SET_CREATE(
  nina_commands,
  SHELL_CMD_ARG(passthrough, NULL,
                "Restart into the NINA passthrough for esptool: passthrough confirm\n"
                "(USB <-> the NINA's UART; leave it by closing the port at 300 bps, "
                "or with RESET)",
                cmd_nina_passthrough, 2, 0),
  SHELL_CMD(version, NULL, "Show NINA firmware version", cmd_nina_version),
  SHELL_SUBCMD_SET_END);
SHELL_CMD_REGISTER(nina, &nina_commands, "NINA Wi-Fi module", NULL);
