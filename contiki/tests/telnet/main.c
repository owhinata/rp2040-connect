/* SPDX-License-Identifier: Apache-2.0 */
/* The Telnet shell with the firmware's shell (telnet_shell in run.sh):
 * lib/telnet on contiki/lib/shell's sessions, the shell engine, the consoles and "sleep"
 * (contiki/lib/shell/contiki_kernel_shell.c) as the firmware compiles
 * them, a USB session that captures (as tests/wifi's), on the platform's
 * executors, timers and wakers, Contiki-NG's processes and event timers,
 * and the model's sockets and clients (model.c, sock_model.c).  The clock
 * is the fakes' TIMER, moved to each next alarm.
 *
 * - "sleep 300" holds the Telnet prompt for 300 ms; "sleep 3000" of a
 *   client that goes runs to its end, as in the other builds: the next
 *   client's line runs after it, without the prompt of the one that went.
 * - The USB session's "sleep" does not hold up the Telnet session, nor the
 *   Telnet session's the USB one.
 * - Tab, Backspace and the Telnet commands do nothing on Telnet (echo off):
 *   the client gets the line end, the output and the prompt only.
 * - The session's terminal number (shell_console_terminal(), which ends a
 *   "sensor stream" of a client that has gone) goes up when a client is
 *   accepted and when its connection ends, not for a refused one.
 * - "reboot": the client gets "Rebooting" before the restart, 100 ms after
 *   the line (the test's restart, tests/console/kernel_shell_os_impl.h,
 *   returns: then the prompt comes).
 */

#include <fcntl.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "contiki.h"

#include <zephyr/shell/shell.h>

#include "clock-arch.h"
#include "contiki_kernel_shell.h"
#include "executor.h"
#include "fake_pico.h"
#include "model.h"
#include "shell_console.h"
#include "shell_engine.h"
#include "shell_session.h"
#include "shell_telnet.h"
#include "test.h"
#include "wtimer.h"

#define PROMPT  "usb$ "
#define TPROMPT "t$ "

extern uint64_t fake_now_us;

/* The fatal error exit's stack check (lib/compat), which the executors
 * call.
 */
void fault_os_stack_check(void);

void
fault_os_stack_check(void)
{
}
/* The log ------------------------------------------------------------------*/

static char log_buf[4096];

void
app_log_vprintf(int level, const char *module, const char *func, const char *fmt, va_list ap)
{
  size_t len = strlen(log_buf);

  (void)module;
  (void)func;
  snprintf(log_buf + len, sizeof(log_buf) - len, "<%s> ", level == 1 ? "err" : "inf");
  len = strlen(log_buf);
  vsnprintf(log_buf + len, sizeof(log_buf) - len, fmt, ap);
  len = strlen(log_buf);
  snprintf(log_buf + len, sizeof(log_buf) - len, "\n");
}
/*---------------------------------------------------------------------------*/
void
app_log_printf(int level, const char *module, const char *func, const char *fmt, ...)
{
  va_list ap;

  va_start(ap, fmt);
  app_log_vprintf(level, module, func, fmt, ap);
  va_end(ap);
}
/* The commands -------------------------------------------------------------*/

static int
cmd_hello(const struct shell *sh, size_t argc, char **argv)
{
  (void)argc;
  (void)argv;
  shell_print(sh, "hello world");
  return 0;
}
/*---------------------------------------------------------------------------*/
SHELL_CMD_REGISTER(hello, NULL, "Say hello", cmd_hello);

/* The Telnet session's backend, from "term". */
static const struct shell *term_sh;

static int
cmd_term(const struct shell *sh, size_t argc, char **argv)
{
  (void)argc;
  (void)argv;
  term_sh = sh;
  shell_print(sh, "terminal %u", (unsigned int)shell_console_terminal(sh->console));
  return 0;
}
/*---------------------------------------------------------------------------*/
SHELL_CMD_REGISTER(term, NULL, "The terminal's number", cmd_term);

SHELL_ENGINE_CMD_DECLARE(hello);
SHELL_ENGINE_CMD_DECLARE(term);

const struct shell_engine_cmd shell_engine_cmds[] = {
  SHELL_ENGINE_CMD(hello),
  SHELL_ENGINE_CMD(term),
  CONTIKI_SHELL_CMD(reboot),
  CONTIKI_SHELL_CMD(sleep),
};

/* The restarts (tests/console/kernel_shell_os_impl.h). */
unsigned int test_reboots;
unsigned int test_bootsels;
uint32_t test_restart_delay_ms;

const size_t shell_engine_cmd_count = sizeof(shell_engine_cmds) / sizeof(shell_engine_cmds[0]);

/* The clock ----------------------------------------------------------------*/

static void
drain(void)
{
  while(process_run() > 0) {
  }
}
/*---------------------------------------------------------------------------*/
/* Moves the clock on to MS on the scenario's clock (after MODEL_T0). */
static void
run_to(int64_t ms)
{
  uint64_t end = (uint64_t)(MODEL_T0 + ms) * 1000u;

  for(;;) {
    uint64_t next;

    drain();
    (void)clock_arch_wake_set();
    next = fake_next_alarm();
    if(next > end) {
      break;
    }
    fake_time_set(next);
  }
  fake_time_set(end);
  drain();
}
/* The USB session: a shell session that captures -----------------------------*/

PROCESS(usb_process, "usb");

static struct shell_session usb;
static struct {
  char text[4096];
  size_t len;
} cap;
static char input[64];
static size_t input_len, input_pos;

static void
capture_out(struct shell_console *c, const char *buf, size_t len)
{
  (void)c;
  CHECK(cap.len + len < sizeof(cap.text));
  memcpy(cap.text + cap.len, buf, len);
  cap.len += len;
  cap.text[cap.len] = '\0';
}
/*---------------------------------------------------------------------------*/
PROCESS_THREAD(usb_process, ev, data)
{
  static size_t n;

  (void)data;
  PROCESS_BEGIN();
  shell_session_init(&usb, "usb", PROMPT, capture_out, NULL);
  for(;;) {
    PROCESS_WAIT_EVENT_UNTIL(ev == PROCESS_EVENT_POLL);
    while(input_pos < input_len) {
      n = input_len - input_pos;
      n = n < SHELL_SESSION_READ_SIZE ? n : SHELL_SESSION_READ_SIZE;
      memcpy(shell_session_buf(&usb), input + input_pos, n);
      input_pos += n;
      shell_session_received(&usb, n);
      PROCESS_PT_SPAWN(&usb.pt, shell_session_input(&usb));
    }
  }
  PROCESS_END();
}
/*---------------------------------------------------------------------------*/
static void
usb_type(const char *line)
{
  size_t len = strlen(line);

  CHECK(len + 1 <= sizeof(input));
  memcpy(input, line, len);
  input[len] = '\r';
  input_pos = 0;
  input_len = len + 1;
  cap.len = 0;
  cap.text[0] = '\0';
  process_poll(&usb_process);
  drain();
}
/* The tests: one scenario of the clients (model.h) ----------------------------*/

static const char keys[] = "\xff\xfd\x01\xff\xfb\x03he\tl\x08l\x7fo\x03\xff\xf1\r\n";

static const struct model_ev events[] = {
  { .at = 100, .kind = EV_CONNECT },
  { .at = 200, .kind = EV_DATA, .peer = 0, .text = "sleep 300\r\n", .len = 11 },
  { .at = 700, .kind = EV_DATA, .peer = 0, .text = "sleep 3000\r\n", .len = 12 },
  { .at = 1000, .kind = EV_CLOSE, .peer = 0 },
  { .at = 1100, .kind = EV_CONNECT },
  { .at = 1200, .kind = EV_DATA, .peer = 1, .text = "hello\r\n", .len = 7 },
  { .at = 4000, .kind = EV_DATA, .peer = 1, .text = "hello\r\n", .len = 7 },
  { .at = 6500, .kind = EV_DATA, .peer = 1, .text = "sleep 2000\r\n", .len = 12 },
  { .at = 9000, .kind = EV_CLOSE, .peer = 1 },
  { .at = 9100, .kind = EV_CONNECT },
  { .at = 9200, .kind = EV_DATA, .peer = 2, .text = keys, .len = sizeof(keys) - 1 },
  { .at = 9500, .kind = EV_CONNECT },
  { .at = 9600, .kind = EV_DATA, .peer = 2, .text = "term\r\n", .len = 6 },
  { .at = 10000, .kind = EV_CLOSE, .peer = 2 },
  { .at = 10300, .kind = EV_CONNECT },
  { .at = 11000, .kind = EV_DATA, .peer = 4, .text = "reboot\r\n", .len = 8 },
  { .at = 12500, .kind = EV_END },
};

static const struct scenario scenario = { "telnet shell", events,
                                          sizeof(events) / sizeof(events[0]) };

static void
expect_got(int peer, const char *want)
{
  if(strcmp(model_peer_got(peer), want) != 0) {
    dprintf(2, "client %d got \"%s\", want \"%s\"\n", peer, model_peer_got(peer), want);
    CHECK(false);
  }
}
/*---------------------------------------------------------------------------*/
/* The first millisecond from FROM_MS to TO_MS at which TEXT is in what
 * client PEER has got (or the USB session's output: -1), or -1.
 */
static int64_t
first(const char *text, int64_t from_ms, int64_t to_ms, int peer)
{
  for(int64_t t = from_ms; t <= to_ms; t++) {
    run_to(t);
    if(peer < 0 ? strstr(cap.text, text) != NULL
           : strstr(model_peer_got(peer), text) != NULL) {
      return t;
    }
  }
  return -1;
}
/*---------------------------------------------------------------------------*/
static void
test_sleep_disconnect(void)
{
  int64_t t;

  /* The server is up at once (the model's calls end at once). */
  CHECK(shell_telnet_init(TPROMPT) == 0);
  run_to(450);
  expect_got(0, "\r\n");
  t = first("\r\n" TPROMPT, 450, 600, 0);
  CHECK(t >= 500 && t <= 521);
  run_to(990);
  expect_got(0, "\r\n" TPROMPT "\r\n");
  /* The client goes: its "sleep" runs to its end (3700), without a
   * prompt; the next client's line waits for it.
   */
  run_to(3650);
  expect_got(0, "\r\n" TPROMPT "\r\n");
  expect_got(1, "");
  t = first("hello world\r\n", 3650, 3800, 1);
  CHECK(t >= 3700 && t <= 3720);
  expect_got(0, "\r\n" TPROMPT "\r\n");
  expect_got(1, "\r\nhello world\r\n" TPROMPT);
  CHECK(strstr(log_buf, "Telnet shell backend initialized") != NULL);
  CHECK(strstr(log_buf, "<err>") == NULL);
  test_ok("telnet: sleep holds the prompt, and runs to its end when its client goes");
}
/*---------------------------------------------------------------------------*/
static void
test_concurrent(void)
{
  int64_t t;

  /* The USB session sleeps; the Telnet client's line runs meanwhile. */
  run_to(3900);
  usb_type("sleep 2000");
  CHECK(strcmp(cap.text, "sleep 2000\r\n") == 0);
  t = first("hello world\r\n" TPROMPT "\r\nhello world\r\n" TPROMPT, 3900, 4100, 1);
  CHECK(t >= 4000 && t <= 4020);
  CHECK(strcmp(cap.text, "sleep 2000\r\n") == 0);
  t = first(PROMPT, 4100, 6100, -1);
  CHECK(t >= 5900 && t <= 5902);
  /* The Telnet session sleeps; the USB session's line runs meanwhile. */
#define HELLO2 "\r\nhello world\r\n" TPROMPT "\r\nhello world\r\n" TPROMPT
  t = first(HELLO2 "\r\n", 6490, 6600, 1);
  CHECK(t >= 6500 && t <= 6520);
  usb_type("hello");
  CHECK(strcmp(cap.text, "hello\r\nhello world\r\n" PROMPT) == 0);
  t = first(HELLO2 "\r\n" TPROMPT, t, 8900, 1);
  CHECK(t >= 8500 && t <= 8522);
  CHECK(strstr(log_buf, "<err>") == NULL);
  test_ok("telnet: the USB and Telnet sessions do not hold each other up");
}
/*---------------------------------------------------------------------------*/
static void
test_keys(void)
{
  run_to(9400);
  expect_got(2, "\r\nhello world\r\n" TPROMPT);
  CHECK(strstr(log_buf, "<err>") == NULL);
  test_ok("telnet: Tab, Backspace, Ctrl-C and the Telnet commands do nothing");
}
/*---------------------------------------------------------------------------*/
static void
test_terminal(void)
{
  /* Three clients accepted, two gone, one refused (9500). */
  run_to(9900);
  expect_got(2, "\r\nhello world\r\n" TPROMPT "\r\nterminal 5\r\n" TPROMPT);
  CHECK(term_sh != NULL);
  CHECK(shell_console_terminal(term_sh->console) == 5);
  run_to(10200);
  CHECK(shell_console_terminal(term_sh->console) == 6);
  CHECK(strstr(log_buf, "Telnet client already connected.") != NULL);
  test_ok("telnet: the terminal's number changes as clients come and go");
}
/*---------------------------------------------------------------------------*/
static void
test_reboot(void)
{
  int64_t t;

  run_to(10990);
  expect_got(4, "");
  t = first("\r\nRebooting\r\n", 10990, 11100, 4);
  CHECK(t >= 11000 && t < 11100 && test_reboots == 0);
  run_to(11099);
  CHECK(test_reboots == 0);
  t = first("\r\nRebooting\r\n" TPROMPT, 11099, 11200, 4);
  CHECK(t >= 11100 && t <= 11121);
  CHECK(test_reboots == 1 && test_restart_delay_ms == 0);
  test_ok("telnet: reboot's line reaches the client before the restart");
}
/*---------------------------------------------------------------------------*/
int
main(void)
{
  int null_fd;

  fake_reset((uint64_t)MODEL_T0 * 1000u);
  clock_init();
  process_init();
  process_start(&etimer_process, NULL);
  wtimer_init();
  executor_init();
  process_start(&usb_process, NULL);
  drain();
  /* The transcript is the differential test's. */
  null_fd = open("/dev/null", O_WRONLY);
  CHECK(null_fd >= 0);
  model_start(&scenario, null_fd);

  test_sleep_disconnect();
  test_concurrent();
  test_keys();
  test_terminal();
  test_reboot();
  run_to(12500);
  return test_done();
}
/*---------------------------------------------------------------------------*/
