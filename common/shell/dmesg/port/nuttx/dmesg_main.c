/* SPDX-License-Identifier: Apache-2.0 */
/* "dmesg": print the RAM log.  cmd_dmesg() of the other builds'
 * common/shell/dmesg/dmesg_shell.c: the log is printed in pieces of up
 * to 96 bytes so that no second copy of it is needed, the position counts
 * bytes from boot (log_ram_piece()), which keeps it valid when new messages
 * push old ones out while printing, and printing stops at the end the log
 * had when the command started (log_ram_end()), so what is logged
 * meanwhile waits for the next "dmesg".  Arguments are ignored.
 */

#include <nuttx/config.h>

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "log_ram.h"

int main(int argc, FAR char *argv[])
{
  char piece[97];
  uint64_t position = 0;
  uint64_t end = log_ram_end();
  bool first = true;
  bool any = false;

  (void)argc;
  (void)argv;

  for (; ; )
    {
      size_t n = log_ram_piece(&position, &first, piece, sizeof(piece) - 1);

      if (n == 0 || position >= end)
        {
          break;
        }

      if (n > end - position)
        {
          n = (size_t)(end - position);
        }

      piece[n] = '\0';
      fputs(piece, stdout);
      position += n;
      any = true;
    }

  if (!any)
    {
      puts("No logs.");
    }

  fflush(stdout);
  return 0;
}
