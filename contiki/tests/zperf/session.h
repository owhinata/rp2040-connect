/* SPDX-License-Identifier: Apache-2.0 */
/* A shell session for the "zperf" command of contiki/lib/zperf/shell in the
 * tests (session.c): contiki/lib/shell's calls for a command's protothread
 * (shell_pt.h) and the backend's output (z_shell_backend_vfprintf()), with
 * shell_help() writing "<help>\n" as the reference's fake shell does
 * (embassy/tools/zperf-ref/c/shell_harness.c).  The test runs the
 * protothread that a handler started.
 */

#ifndef TESTS_ZPERF_SESSION_H
#define TESTS_ZPERF_SESSION_H

#include <stdbool.h>
#include <stddef.h>

#include <zephyr/shell/shell.h>

#include "shell_pt.h"

extern struct shell session_shell;
/* Whether the commands run on a session (else shell_pt_state() is NULL and
 * shell_pt_start() fails), and whether it has cancelled its command.
 */
extern bool session_present;
extern bool session_cancel;
/* The protothread a handler started (NULL: none), and its state. */
extern shell_pt_thread_t session_thread;
extern struct pt session_pt;
/* The output since session_reset(). */
extern char session_out[65536];
extern size_t session_out_len;

/* The output emptied, no protothread, not cancelled. */
void session_reset(void);
/* The handler of the entry PATH ("tcp upload", ...) under "zperf". */
shell_cmd_handler session_handler(const char *path);
/* Writes the tree of "zperf" with tr_tree(). */
void session_tree(void);

#endif /* TESTS_ZPERF_SESSION_H */
