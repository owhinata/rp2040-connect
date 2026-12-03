/* SPDX-License-Identifier: Apache-2.0 */
/* The host test of the Contiki-NG build's shell: the process "console"
 * (contiki/app/usb-console/src: the USB session and the table of commands),
 * the sessions and the commands that wait (contiki/lib/shell), the commands
 * of common/shell it builds and the part of the Zephyr compatibility layer
 * it uses (contiki/lib/compat with common/compat: the shell engine, the
 * consoles, the RAM log), on Contiki-NG's kernel and the platform, with the
 * fakes of the Pico SDK (tests/pico_fake: the TIMER, the alarms, the stdio)
 * and of stdio_usb (fake_usb.c):
 *
 * - the USB session: nothing before the terminal opens the port, "\r\n"
 *   and the prompt 50 ms after it does, again when it opens it again;
 * - the same transcript as the other builds' serial session for the same
 *   keys: a reference session made as common/compat/shell_engine/
 *   shell_serial.c makes it (the line editor and the engine on a console of
 *   its own, run in the caller) gets every key the terminal sends, and the
 *   two outputs must be equal byte for byte (editing, Tab completion,
 *   history, Ctrl-C, the longest line, the commands' output and errors);
 * - the record of the fatal error that ended the last run, once, after the
 *   "\r\n" of the first connection, as the other builds' banner;
 * - the output of each command, with the inputs and the expected text of
 *   the FreeRTOS build's shell test (freertos/tests/shell: "id", "date",
 *   "devmem", "sleep 3x", "fault", "reboot", "bootsel") and key-value test
 *   (freertos/tests/kv: "kv wipe"), and this build's "version", "free",
 *   "dmesg" (the log's first lines: the application's start and the
 *   store's mount) and "kv" on the fake flash (tests/pico_fake/
 *   fake_flash.c, where the store is mounted at the start);
 * - the commands that wait ("sleep"): no prompt and no input taken until
 *   the time has passed, then the prompt and the characters typed
 *   meanwhile; a second session (a process of this test on a console that
 *   captures) that sleeps does not hold the USB session up, and the other
 *   way round; a session that cancels its command;
 * - "i2c" and "i2c_dma" on the firmware's I2C0 (contiki/lib/i2c-dw) and
 *   the simulated chip of the I2C tests (tests/i2c_dw/sim.c: the
 *   LSM6DSOX's address 0x6a with WHO_AM_I 0x6c), with the inputs and the
 *   expected text of the FreeRTOS build's I2C test (freertos/tests/i2c_dw:
 *   "speed", "read_byte", "write_byte", "read" of 0x20 bytes by DMA in
 *   Zephyr's hexdump, no such device, "scan" with one-byte reads,
 *   "recover"), the help of a wrong argument count with the device's name,
 *   the node label, a NACK, the count of "read" and "direct_read" refused
 *   below 1 or when not a number and limited to 64, "i2c_dma mode" and
 *   "stats";
 * - the LSM6DSOX's start on that chip (its lines in "dmesg", in the
 *   FreeRTOS build's order) and "imu" on it, with the inputs and the
 *   expected text of the FreeRTOS build's sensor test
 *   (freertos/tests/sensor_shell: "status", "stop", "cal", imu.host that
 *   is not an address, the start's message, "Already running" and "cal
 *   zero" in another session, the counters while running, the stop, an
 *   imu.watermark out of range (the default of 128 words), a session's
 *   counter that is not 4 bytes): the acquisition reads the
 *   chip's FIFO at each poll, "i2c read_byte" goes through meanwhile, and
 *   an overrun starts a new epoch;
 * - the layer's primitives for one thread (contiki/lib/compat): k_mutex,
 *   k_sem with a timeout and given from an interrupt handler, k_sleep(), no
 *   thread start;
 * - "sensor" (contiki/lib/sensor) on the simulated chip, with the inputs
 *   and the expected text of the FreeRTOS build's sensor test: the help,
 *   "get" from both sessions, "attr_set", "attr_get", and "sensor stream"
 *   (the batches on the session that started it, the refusals meanwhile,
 *   "off" from the other session, the loss of the terminal, an overrun,
 *   the refusal before the prompt while "imu start" has the FIFO);
 * - "ps": the columns, a row for each task and process, IDLE, the stack,
 *   the legends, the rows' CPU adding up;
 * - "nina passthrough": the refusal without "confirm", then the messages,
 *   the request after 100 ms and the restart (the core's request on the
 *   test's watchdog words), last;
 * - the fatal error exit's part of this build (contiki/lib/compat/
 *   fault_os.c): the name of the running process (a process placed in
 *   memory mapped at the RP2040's RAM, its name at the flash's address),
 *   "main" outside the processes, nothing before they start or for a
 *   process or name outside the RAM and the flash; the check of the stack's
 *   bottom, also from the idle wait.  The exit's common part
 *   (common/compat/port/pico_sdk/fault.c: fault_boot(), fault_last(),
 *   fault_begin(), fault_finish()) is the test's: its HardFault handler is
 *   the board's assembly.
 *
 * Built and run by contiki/tests/host_tests.cmake, with printf(), puts(),
 * putchar() and newlib's stream functions wrapped as on the board
 * (tests/pico_fake/fake_stdio.c, common/compat/port/pico_sdk/stdio_wrap.c).
 */

#define _GNU_SOURCE

#include <errno.h>
#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>

#include "contiki.h"
#include "sys/platform.h"

#include <arpa/inet.h>

#include <zephyr/kernel.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_mgmt.h>
#include <zephyr/net/wifi_mgmt.h>
#include <zephyr/sys/clock.h>

#include "cli.h"
#include "fake_flash.h"
#include "fake_pico.h"
#include "fake_sock.h"
#include "fake_usb.h"
#include "fault.h"
#include "fault_os_stack.h"
#include "flash_kv.h"
#include "hardware/irq.h"
#include "hardware/sync.h"
#include "hardware/timer.h"
#include "gpio_os.h"
#include "i2c_dw_contiki_board.h"
#include "lsm6dso_contiki.h"
#include "nina_passthrough.h"
#include "nina_passthrough_bus.h"
#include "shell_console.h"
#include "shell_engine.h"
#include "shell_session.h"
#include "sim.h"
#include "test.h"
#include "time_sync.h"

PROCESS_NAME(console_process);

#define PROMPT      "contiki:~$ "
#define TERM_PROMPT "term$ "
#define CAPTURE     8192

/* The record of the last run's fatal error (main()), as "fault" prints it
 * (the FreeRTOS build's shell test's).
 */
#define FAULT_LINES \
        "Fatal error: panic: test\r\n" \
        "In task console, 12.640000 s after the start\r\n" \
        "pc 0x10001234 lr 0x00000000 sp 0x00000000\r\n"
#define BANNER \
        "*** The last run ended with a fatal error (\"fault\" shows it again):\r\n" FAULT_LINES

/* kernel_shell_os_impl.h of this directory */
unsigned int test_reboots;
unsigned int test_bootsels;
uint32_t test_restart_delay_ms;

/* The board's linker symbols that "free" reads, on memory of the test's
 * (contiki/tests/host_tests.cmake: -Wl,--defsym): malloc()'s bound
 * __StackLimit, 1000 bytes above the break, and the stack check's stack
 * (os/sys/stack-check.c: _stack, _stack_origin).
 */
char test_heap[1000];
_Alignas(8) uint8_t test_stack[256];
void *_sbrk(int incr);

void *
_sbrk(int incr)
{
  (void)incr;
  return test_heap;
}
/* The fatal error exit's common part (fault.h), the test's --------------------*/

/* The record fault_boot() took, which fault_last() returns. */
static const struct fault_record *test_fault;
static unsigned int fault_boots;

/* fault_begin() and fault_finish(): the record of the entry, and the
 * test's way back from fault_finish() (armed by the test before an entry).
 */
static struct fault_record entry;
static jmp_buf entry_return;
static bool entry_armed;

void
fault_boot(void)
{
  fault_boots++;
}
/*---------------------------------------------------------------------------*/
const struct fault_record *
fault_last(void)
{
  return test_fault;
}
/*---------------------------------------------------------------------------*/
struct fault_record *
fault_begin(uint32_t reason, uint32_t pc)
{
  memset(&entry, 0, sizeof(entry));
  entry.reason = reason;
  entry.pc = pc;
  return &entry;
}
/*---------------------------------------------------------------------------*/
void
fault_finish(struct fault_record *r)
{
  CHECK(r == &entry && entry_armed);
  if(r->task[0] == '\0') {
    fault_os_thread_name(r->task, sizeof(r->task));
  }
  entry_armed = false;
  longjmp(entry_return, 1);
}
/*---------------------------------------------------------------------------*/
/* The NINA passthrough mode's request (the core's,
 * common/drivers/nina/nina_passthrough.c): the watchdog's scratch
 * registers, and the restart, which returns to the test (armed before
 * "nina passthrough confirm").  No request at the start: the relay
 * (nina_passthrough_run()) never runs.
 */
static uint32_t scratch[NINA_PASSTHROUGH_BUS_MARK_WORDS];
static jmp_buf restart_return;
static bool restart_armed;

void
nina_passthrough_bus_mark_get(uint32_t s[NINA_PASSTHROUGH_BUS_MARK_WORDS])
{
  memcpy(s, scratch, sizeof(scratch));
}
/*---------------------------------------------------------------------------*/
void
nina_passthrough_bus_mark_set(const uint32_t s[NINA_PASSTHROUGH_BUS_MARK_WORDS])
{
  memcpy(scratch, s, sizeof(scratch));
}
/*---------------------------------------------------------------------------*/
void
nina_passthrough_bus_restart(void)
{
  CHECK(restart_armed);
  restart_armed = false;
  longjmp(restart_return, 1);
}
/*---------------------------------------------------------------------------*/
void
nina_passthrough_run(void)
{
  CHECK(false);
  for(;;) {
  }
}
/*---------------------------------------------------------------------------*/
/* The layer's assertion (Z_OS_ASSERT(), contiki/lib/compat). */
void app_assert_failed(const char *file, int line);

void
app_assert_failed(const char *file, int line)
{
  dprintf(2, "assertion failed: %s:%d\n", file, line);
  CHECK(false);
}
/*---------------------------------------------------------------------------*/
struct capture {
  char text[CAPTURE];
  size_t len;
};

static void
capture_add(struct capture *c, const char *buf, size_t len)
{
  CHECK(c->len + len < sizeof(c->text));
  memcpy(c->text + c->len, buf, len);
  c->len += len;
  c->text[c->len] = '\0';
}
/*---------------------------------------------------------------------------*/
static void
capture_clear(struct capture *c)
{
  c->len = 0;
  c->text[0] = '\0';
}
/*---------------------------------------------------------------------------*/
/* The processes, until none has anything left to do. */
static void
drain(void)
{
  while(process_run() > 0) {
  }
}
/*---------------------------------------------------------------------------*/
/* The processes, then one idle wait (to the next event timer), then the
 * processes again.
 */
static void
run_idle(void)
{
  drain();
  platform_idle();
  drain();
}
/*---------------------------------------------------------------------------*/
/* run_idle() until the USB session has written more: the idle waits also
 * end at the timers of the NINA's Wi-Fi task (its 2 s monitor).
 */
static void
run_idle_until_output(void)
{
  size_t len = fake_usb_output_len;

  do {
    run_idle();
  } while(fake_usb_output_len == len);
}
/*---------------------------------------------------------------------------*/
static void
expect_text(const char *what, const char *got, const char *want)
{
  if(strcmp(got, want) != 0) {
    dprintf(2, "%s:\n--- got ---\n%s\n--- want ---\n%s\n", what, got, want);
  }
  CHECK(strcmp(got, want) == 0);
}
/*---------------------------------------------------------------------------*/
static void
expect(const char *want)
{
  expect_text("USB", fake_usb_output, want);
  fake_usb_output_clear();
}
/* The reference: the other builds' serial session --------------------------*/

static struct shell_console ref_console;
static struct capture ref_out;
static struct cli ref_cli;

static void
ref_console_out(struct shell_console *con, const char *buf, size_t len)
{
  (void)con;
  capture_add(&ref_out, buf, len);
}
/*---------------------------------------------------------------------------*/
static void
ref_write(void *ctx, const char *text, size_t len)
{
  shell_console_write(ctx, text, len);
}
/*---------------------------------------------------------------------------*/
static void
ref_execute(void *ctx, char *line)
{
  (void)ctx;
  (void)shell_engine_execute(line);
}
/*---------------------------------------------------------------------------*/
static const struct cli_completion ref_completion = {
  .begin = shell_engine_complete_begin,
  .get = shell_engine_complete_get,
  .end = shell_engine_complete_end,
};

static void
ref_type(const char *text)
{
  shell_console_bind(&ref_console);
  for(const char *p = text; *p != '\0'; p++) {
    cli_input(&ref_cli, *p);
  }
  shell_console_bind(NULL);
}
/*---------------------------------------------------------------------------*/
/* The terminal sends TEXT to the USB session and to the reference. */
static void
type(const char *text)
{
  fake_usb_type(text);
  drain();
  ref_type(text);
}
/*---------------------------------------------------------------------------*/
/* The terminal sends TEXT to the USB session only. */
static void
usb_type(const char *text)
{
  fake_usb_type(text);
  drain();
}
/*---------------------------------------------------------------------------*/
/* The USB session's output since the last check is the reference's. */
static void
expect_same(const char *what)
{
  expect_text(what, fake_usb_output, ref_out.text);
  fake_usb_output_clear();
  capture_clear(&ref_out);
}
/* The second session -------------------------------------------------------*/

PROCESS(term_process, "term");

static struct shell_session term;
static struct capture term_out;
static char term_input[256];
static size_t term_input_len;
static size_t term_input_pos;

static void
term_console_out(struct shell_console *con, const char *buf, size_t len)
{
  (void)con;
  capture_add(&term_out, buf, len);
}
/*---------------------------------------------------------------------------*/
PROCESS_THREAD(term_process, ev, data)
{
  static size_t n;

  (void)data;
  PROCESS_BEGIN();
  shell_session_init(&term, "term", TERM_PROMPT, term_console_out, NULL);
  for(;;) {
    PROCESS_WAIT_EVENT_UNTIL(ev == PROCESS_EVENT_POLL);
    while(term_input_pos < term_input_len) {
      n = term_input_len - term_input_pos;
      n = n < SHELL_SESSION_READ_SIZE ? n : SHELL_SESSION_READ_SIZE;
      memcpy(shell_session_buf(&term), term_input + term_input_pos, n);
      term_input_pos += n;
      shell_session_received(&term, n);
      PROCESS_PT_SPAWN(&term.pt, shell_session_input(&term));
    }
  }
  PROCESS_END();
}
/*---------------------------------------------------------------------------*/
static void
term_type(const char *text)
{
  size_t len = strlen(text);

  if(term_input_pos == term_input_len) {
    term_input_pos = 0;
    term_input_len = 0;
  }
  CHECK(term_input_len + len <= sizeof(term_input));
  memcpy(term_input + term_input_len, text, len);
  term_input_len += len;
  process_poll(&term_process);
  drain();
}
/*---------------------------------------------------------------------------*/
static void
term_expect(const char *want)
{
  expect_text("term", term_out.text, want);
  capture_clear(&term_out);
}
/* The tests ------------------------------------------------------------------*/

static void
test_open(void)
{
  uint64_t start = time_us_64();

  fake_usb_type("x");
  drain();
  CHECK(fake_usb_output_len == 0);
  fake_usb_dtr(true);
  drain();
  /* The prompt CONSOLE_OPEN_DELAY_MS after the terminal opened the port. */
  CHECK(fake_usb_output_len == 0);
  run_idle();
  CHECK(time_us_64() - start == 50000);
  /* The last run's fatal error, then what arrived before, after the
   * prompt.
   */
  expect("\r\n" BANNER PROMPT "x");
  fake_usb_type("\x03");
  drain();
  expect("^C\r\n" PROMPT);
  /* The reference starts from here. */
  ref_type("");
  test_ok("open: \"\\r\\n\", the last fault's banner and the prompt 50 ms after DTR; no "
          "output before");
}
/*---------------------------------------------------------------------------*/
static void
test_same_as_serial(void)
{
  char line[700];

  /* Editing: Backspace, DEL, the cursor keys, Ctrl-A, Ctrl-E, Ctrl-W,
   * Ctrl-U, Ctrl-K, Insert.
   */
  type("verx\bsx\x7fion\r");
  type("  foo bar\r\n");
  type("\r");
  type("abc\x03");
  type("ide\x1b[D\x1b[D\x01\x05\x7f\r");
  type("one two\x17\x15"
       "dmes\x1b[Dg\x1b[2~x\r");
  type("uptime\x0b\r");
  expect_same("editing");

  /* Tab: one candidate, several, a subcommand-less command, none. */
  type("he\t\r");
  type("d\t\x15");
  type("ver\t\r");
  type("x\t\x15");
  type("sl\t\t\x15");
  expect_same("Tab completion");

  /* History: Up, Down, Ctrl-P, Ctrl-N. */
  type("id\r");
  type("\x1b[A\r");
  type("\x10\x10\x0e\r");
  type("\x1b[A\x1b[A\x1b[B\x1b[B\x15");
  expect_same("history");

  /* The commands and their errors; the help of a wrong argument count;
   * an unterminated quote; too many words.
   */
  type("help\r");
  type("id\r");
  type("uptime\r");
  type("date\r");
  type("devmem 0 7\r");
  type("sleep 3x\r");
  type("sleep\r");
  type("sleep 1 2\r");
  type("version x\r");
  type("dmesg\r");
  type("kv\r");
  type("kv get absent\r");
  type("kv get sys.x\r");
  type("kv set a\r");
  type("id 'a\r");
  type("devmem 1 2 3 4 5\r");
  expect_same("commands");

  /* The longest line (511 characters) over several rows, Ctrl-L. */
  memset(line, 'a', 600);
  line[600] = '\0';
  type(line);
  type("\x0c\r");
  expect_same("long line");

  test_ok("the same transcript as the serial session of the other builds");
}
/*---------------------------------------------------------------------------*/
static void
test_commands(void)
{
  static volatile uint32_t word = 0x12345678u;
  struct timespec ts = { .tv_sec = 1795350896 };
  char line[96];
  uint64_t start;

  type("help\r");
  CHECK(strncmp(fake_usb_output, "help\r\nAvailable commands:\r\n", 27) == 0);
  CHECK(strstr(fake_usb_output,
               "  bootsel   : Restart into the USB bootloader (BOOTSEL)\r\n") != NULL);
  CHECK(strstr(fake_usb_output,
               "  free      : Show the use of malloc() and of the stack\r\n") != NULL);
  CHECK(strstr(fake_usb_output,
               "  sleep     : Sleep for <ms> milliseconds (Zephyr's kernel sleep)\r\n") !=
        NULL);
  CHECK(strstr(fake_usb_output, "  version   : Show the versions of the kernel, SDK and "
                                "compiler\r\n") != NULL);
  CHECK(strstr(fake_usb_output, "  ifconfig  : Show the network interface: ifconfig "
                                "[wlan0]\r\n") != NULL);
  CHECK(strstr(fake_usb_output, "  nina      : NINA Wi-Fi module\r\n") != NULL);
  CHECK(strstr(fake_usb_output, "  wifi      : Wi-Fi commands\r\n"
                                "  zperf     : Zperf commands\r\n" PROMPT) != NULL);
  CHECK(strstr(fake_usb_output,
               "  fault     : Show the fatal error that ended the last run\r\n") != NULL);
  CHECK(strstr(fake_usb_output, "  kv        : Application key-value storage\r\n") != NULL);
  CHECK(strstr(fake_usb_output, "  ntp       : ") != NULL &&
        strstr(fake_usb_output, "\r\n  ps        : List the tasks and show the CPU load\r\n"
                                "  reboot    : ") != NULL);
  CHECK(strstr(fake_usb_output, "\r\n  sensor    : Sensor commands\r\n  sleep     : ") !=
        NULL);
  expect_same("help");

  type("version\r");
  expect("version\r\nContiki-NG test, Pico SDK 2.3.1, GCC " __VERSION__ "\r\n" PROMPT);

  type("id\r");
  expect("id\r\nE6614104035A9B2C\r\n" PROMPT);

  type("uptime\r");
  expect("uptime\r\n4295.018000 s (TIMER), 4295018 ticks of 1/1000 s\r\n" PROMPT);

  type("date\r");
  expect("date\r\nThu, Jan 01 01:11:35 1970\r\n" PROMPT);
  CHECK(sys_clock_settime(SYS_CLOCK_REALTIME, &ts) == 0);
  type("date\r");
  expect("date\r\nSun, Nov 22 12:34:56 2026\r\n" PROMPT);

  snprintf(line, sizeof(line), "devmem %lx\r", (unsigned long)(uintptr_t)&word);
  type(line);
  CHECK(strstr(fake_usb_output,
               "\r\nUsing data width 32\r\nRead value 0x12345678\r\n" PROMPT));
  fake_usb_output_clear();
  snprintf(line, sizeof(line), "devmem %lx 8 ab\r", (unsigned long)(uintptr_t)&word);
  type(line);
  CHECK(strstr(fake_usb_output, "\r\nUsing data width 8\r\nWriting value 0xab\r\n" PROMPT));
  CHECK(word == 0x123456abu);
  fake_usb_output_clear();
  type("devmem 0 7\r");
  expect("devmem 0 7\r\nUsing data width 7\r\nIncorrect data width\r\n" PROMPT);

  type("sleep 3x\r");
  expect("sleep 3x\r\nUnable to parse input (err -22)\r\n" PROMPT);

  memset(test_stack, 0xcd, sizeof(test_stack));
  memset(test_stack + 200, 0, 56);
  type("free\r");
  CHECK(strncmp(fake_usb_output, "free\r\nmalloc: ", 14) == 0);
  CHECK(strstr(fake_usb_output,
               ", more to take 1000\r\n"
               "stack: reserve 256 bytes, used at most 56\r\n" PROMPT) != NULL);
  fake_usb_output_clear();
  memset(test_stack, 0, sizeof(test_stack));
  type("free\r");
  CHECK(strstr(fake_usb_output, "\r\nstack: reserve 256 bytes, all of it used\r\n" PROMPT));
  fake_usb_output_clear();
  memset(test_stack, 0xcd, sizeof(test_stack));

  /* The RAM log from the start, in the FreeRTOS build's lines and
   * order: the LSM6DSOX's start on the simulated chip, the store's
   * mount on the empty area by the Wi-Fi credentials, the Telnet
   * shell's listening socket (the test's sockets answer at once; on the
   * board the line comes when the NINA has started), then app_main()'s
   * first line.  Nothing of the module that does not answer.
   */
  type("dmesg\r");
  expect("dmesg\r\n"
         "[01:11:34.968000] <inf> LSM6DSO: Initialize device lsm6dsox@6a\r\n"
         "[01:11:34.968028] <inf> LSM6DSO: chip id 0x6c\r\n"
         "[01:11:34.969044] <inf> fs_nvs: 2 Sectors of 4096 bytes\r\n"
         "[01:11:34.969044] <inf> fs_nvs: alloc wra: 0, fe8\r\n"
         "[01:11:34.969044] <inf> fs_nvs: data wra: 0, 0\r\n"
         "[01:11:34.969044] <inf> shell_telnet: Telnet shell backend initialized\r\n"
         "[01:11:34.969044] <inf> usb_console: USB console started\r\n" PROMPT);

  /* The last run's fatal error, then none. */
  type("fault\r");
  expect("fault\r\n" FAULT_LINES PROMPT);
  test_fault = NULL;
  type("fault\r");
  expect("fault\r\nNo fatal error before this start\r\n" PROMPT);

  /* The line, then the restart 100 ms later from a protothread (the
   * test's restart returns: then the prompt comes).  On no session, the
   * handler restarts with the delay.
   */
  start = time_us_64();
  usb_type("reboot now\r");
  CHECK(strcmp(fake_usb_output, "reboot now\r\nRebooting\r\n") == 0 && test_reboots == 0);
  run_idle_until_output();
  CHECK(time_us_64() - start >= 100000 && time_us_64() - start <= 101000);
  expect("reboot now\r\nRebooting\r\n" PROMPT);
  CHECK(test_reboots == 1 && test_restart_delay_ms == 0);
  start = time_us_64();
  usb_type("bootsel\r");
  CHECK(strcmp(fake_usb_output, "bootsel\r\nEntering BOOTSEL (the RPI-RP2 drive)\r\n") == 0 &&
        test_bootsels == 0);
  run_idle_until_output();
  CHECK(time_us_64() - start >= 100000 && time_us_64() - start <= 101000);
  expect("bootsel\r\nEntering BOOTSEL (the RPI-RP2 drive)\r\n" PROMPT);
  CHECK(test_bootsels == 1 && test_restart_delay_ms == 0);
  ref_type("reboot\r");
  CHECK(test_reboots == 2 && test_restart_delay_ms == 100);
  ref_type("bootsel\r");
  CHECK(test_bootsels == 2 && test_restart_delay_ms == 100);
  capture_clear(&ref_out);

  /* What a process bound to no session prints goes to the default
   * console, the USB session's.
   */
  printf("default\n");
  fprintf(stderr, "err\n");
  expect("default\r\nerr\r\n");

  capture_clear(&ref_out);
  test_ok("commands: help, version, id, uptime, date, devmem, sleep's error, free, dmesg, "
          "fault, reboot, bootsel, the default console");
}
/*---------------------------------------------------------------------------*/
static void
test_sleep(void)
{
  uint64_t start;

  start = time_us_64();
  usb_type("sleep 30\r");
  CHECK(strcmp(fake_usb_output, "sleep 30\r\n") == 0);
  /* The command runs: what comes is not taken. */
  usb_type("id\r");
  CHECK(strcmp(fake_usb_output, "sleep 30\r\n") == 0);
  run_idle_until_output();
  CHECK(time_us_64() - start >= 30000 && time_us_64() - start <= 31000);
  CHECK(strcmp(fake_usb_output, "sleep 30\r\n" PROMPT "id\r\nE6614104035A9B2C\r\n" PROMPT) ==
        0);
  /* On no session (the reference), the handler waits with k_sleep(). */
  start = time_us_64();
  ref_type("sleep 30\rid\r");
  CHECK(time_us_64() - start >= 30000 && time_us_64() - start <= 31000);
  expect_same("sleep and a line typed meanwhile");

  /* Ctrl-C while it runs comes after it, as in the other builds. */
  usb_type("sleep 10\r\x03");
  CHECK(strcmp(fake_usb_output, "sleep 10\r\n") == 0);
  run_idle_until_output();
  ref_type("sleep 10\r\x03");
  expect_same("sleep and Ctrl-C");

  /* A line after the command in the same read. */
  usb_type("sleep 5\rid\r");
  CHECK(strcmp(fake_usb_output, "sleep 5\r\n") == 0);
  run_idle_until_output();
  ref_type("sleep 5\rid\r");
  expect_same("sleep and a line after it");

  /* 0 does not wait. */
  start = time_us_64();
  type("sleep 0\r");
  CHECK(time_us_64() == start);
  expect_same("sleep 0");

  /* The longest. */
  start = time_us_64();
  usb_type("sleep 4294967295\r");
  CHECK(strcmp(fake_usb_output, "sleep 4294967295\r\n") == 0);
  run_idle_until_output();
  CHECK(time_us_64() - start >= UINT64_C(4294967295000) &&
        time_us_64() - start <= UINT64_C(4294967296000));
  expect("sleep 4294967295\r\n" PROMPT);
  test_ok("sleep: no prompt and no input taken while it waits, between ms and ms + 1");
}
/*---------------------------------------------------------------------------*/
static void
test_two_sessions(void)
{
  uint64_t start = time_us_64();

  process_start(&term_process, NULL);
  drain();
  shell_session_prompt(&term);
  term_expect(TERM_PROMPT);

  /* The second session sleeps; the USB session goes on. */
  term_type("sleep 100\r");
  term_expect("sleep 100\r\n");
  usb_type("id\r");
  expect("id\r\nE6614104035A9B2C\r\n" PROMPT);
  term_type("x");
  CHECK(term_out.len == 0);
  while(term_out.len == 0) {
    run_idle();
  }
  CHECK(time_us_64() - start >= 100000 && time_us_64() - start <= 101000);
  term_expect(TERM_PROMPT "x");
  term_type("\x15");
  capture_clear(&term_out);

  /* Both sleep; each prompt comes at its time. */
  start = time_us_64();
  usb_type("sleep 20\r");
  term_type("sleep 10\r");
  expect("sleep 20\r\n");
  term_expect("sleep 10\r\n");
  while(term_out.len == 0) {
    run_idle();
  }
  CHECK(time_us_64() - start >= 10000 && time_us_64() - start <= 11000);
  CHECK(fake_usb_output_len == 0);
  term_expect(TERM_PROMPT);
  while(fake_usb_output_len == 0) {
    run_idle();
  }
  CHECK(time_us_64() - start >= 20000 && time_us_64() - start <= 21000);
  expect(PROMPT);

  /* Each session's command prints on its session. */
  term_type("id\r");
  term_expect("id\r\nE6614104035A9B2C\r\n" TERM_PROMPT);
  CHECK(fake_usb_output_len == 0);
  test_ok("two sessions: one's command that waits does not hold the other up");
}
/*---------------------------------------------------------------------------*/
static void
test_cancel(void)
{
  uint64_t start = time_us_64();

  term_type("sleep 1000\ry");
  term_expect("sleep 1000\r\n");
  CHECK(etimer_pending());
  shell_session_cancel(&term);
  process_poll(&term_process);
  drain();
  CHECK(time_us_64() == start);
  /* The prompt; the character after the line is dropped. */
  term_expect(TERM_PROMPT);
  CHECK(!etimer_pending());
  term_type("id\r");
  term_expect("id\r\nE6614104035A9B2C\r\n" TERM_PROMPT);
  test_ok("cancel: the command's protothread stops its timer and ends at once");
}
/*---------------------------------------------------------------------------*/
static void
test_reopen(void)
{
  usb_type("ve");
  expect("ve");
  fake_usb_dtr(false);
  drain();
  fake_usb_dtr(true);
  run_idle_until_output();
  expect("\r\n" PROMPT "ve");
  usb_type("\x15");
  fake_usb_output_clear();
  test_ok("open again: the prompt with the line typed so far");
}
/*---------------------------------------------------------------------------*/
/* "kv" on the store the start mounted (the fake flash), with the outputs of
 * the FreeRTOS build's tests.
 */
static void
test_kv(void)
{
  unsigned long erases;

  usb_type("kv set imu.port 18830\r");
  expect("kv set imu.port 18830\r\nSaved\r\n" PROMPT);
  usb_type("kv get imu.port\r");
  expect("kv get imu.port\r\n3138383330\r\n" PROMPT);
  usb_type("kv sethex imu.cal.gyro.6667 0102ab\r");
  expect("kv sethex imu.cal.gyro.6667 0102ab\r\nSaved\r\n" PROMPT);
  usb_type("kv get imu.cal.gyro.6667\r");
  expect("kv get imu.cal.gyro.6667\r\n0102ab\r\n" PROMPT);
  usb_type("kv sethex k 0g\r");
  expect("kv sethex k 0g\r\nInvalid hexadecimal value\r\n" PROMPT);
  usb_type("kv sethex k 012\r");
  expect("kv sethex k 012\r\nExpected 1-128 bytes as hexadecimal pairs\r\n" PROMPT);
  usb_type("kv set sys.x 1\r");
  expect("kv set sys.x 1\r\nReserved key\r\n" PROMPT);
  usb_type("kv set a/b 1\r");
  expect("kv set a/b 1\r\nKV write failed: -22\r\n" PROMPT);
  usb_type("kv delete imu.cal.gyro.6667\r");
  expect("kv delete imu.cal.gyro.6667\r\nDeleted\r\n" PROMPT);
  usb_type("kv get imu.cal.gyro.6667\r");
  expect("kv get imu.cal.gyro.6667\r\nKV read failed: -2\r\n" PROMPT);
  CHECK(memmem(fake_flash_area, FLASH_KV_SIZE, "app_kv/imu.port", 15) != NULL);

  erases = fake_flash->erases;
  usb_type("kv wipe no\r");
  expect("kv wipe no\r\nType \"kv wipe confirm\" to erase all keys and Wi-Fi "
         "credentials\r\n" PROMPT);
  CHECK(fake_flash->erases == erases);
  usb_type("kv wipe confirm\r");
  expect("kv wipe confirm\r\nErased\r\n" PROMPT);
  CHECK(fake_flash->erases >= erases + FLASH_KV_SECTORS);
  CHECK(memmem(fake_flash_area, FLASH_KV_SIZE, "app_kv/", 7) == NULL);
  usb_type("kv get imu.port\r");
  expect("kv get imu.port\r\nKV read failed: -2\r\n" PROMPT);
  CHECK(fake_flash->safe_calls == fake_flash->programs + fake_flash->erases);
  CHECK(fake_primask == 0);
  test_ok("kv: set, sethex, get, delete, the reserved keys and wipe on the store mounted at "
          "the start");
}
/* "i2c" and "i2c_dma" ------------------------------------------------------*/

/* The simulated chip's transcript (unused here: the I2C tests compare it). */
static char i2c_transcript[16 << 20];

/* I2C0's reset and pins (i2c_dw_contiki_board.h): the simulation's block
 * reset (sim.c), no pins.
 */
void harness_i2c_reset(void);

void
i2c_dw_contiki_board_reset(void)
{
  harness_i2c_reset();
}
/*---------------------------------------------------------------------------*/
void
i2c_dw_contiki_board_prepare(void)
{
  i2c_dw_contiki_board_reset();
}
/*---------------------------------------------------------------------------*/
/* The bus clear's pins: the simulation's (sim.c). */
void harness_bus_gpio(bool on);
bool harness_bus_get(bool scl);
void harness_bus_low(bool scl, bool low);

void
i2c_dw_contiki_board_bus_gpio(bool on)
{
  harness_bus_gpio(on);
}
/*---------------------------------------------------------------------------*/
bool
i2c_dw_contiki_board_bus_get(bool scl)
{
  return harness_bus_get(scl);
}
/*---------------------------------------------------------------------------*/
void
i2c_dw_contiki_board_bus_low(bool scl, bool low)
{
  harness_bus_low(scl, low);
}
/*---------------------------------------------------------------------------*/
/* The LSM6DSOX's INT1 (gpio_os.h): low, and its interrupt never comes. */
static unsigned int int1_configures;

int
gpio_os_configure_input(unsigned int pin, bool pull_up, bool pull_down)
{
  (void)pull_up;
  (void)pull_down;
  CHECK(pin == 24);
  return 0;
}
/*---------------------------------------------------------------------------*/
uint32_t
gpio_os_get_all(void)
{
  return 0;
}
/*---------------------------------------------------------------------------*/
int
gpio_os_irq_configure(unsigned int pin, uint32_t events)
{
  (void)events;
  CHECK(pin == 24);
  int1_configures++;
  return 0;
}
/*---------------------------------------------------------------------------*/
/* The chip's progress while the CPU waits (the fakes' WFI): until it
 * raises an interrupt, or has nothing to do.
 */
static bool
i2c_wfi_hook(void)
{
  for(;;) {
    switch(sim_next_tick()) {
    case SIM_TICK_I2C_IRQ:
      fake_irq_raise(I2C0_IRQ);
      return true;
    case SIM_TICK_DMA_IRQ:
      fake_irq_raise(DMA_IRQ_1);
      return true;
    case SIM_TICK_PROGRESS:
      sim_step();
      break;
    case SIM_TICK_IDLE:
      return false;
    }
  }
}
/*---------------------------------------------------------------------------*/
/* The USB session's line, run until its prompt is back. */
static void
i2c_type(const char *text)
{
  size_t len;

  usb_type(text);
  for(int i = 0; i < 100000; i++) {
    len = strlen(fake_usb_output);
    if(len >= strlen(PROMPT) &&
       strcmp(fake_usb_output + len - strlen(PROMPT), PROMPT) == 0) {
      return;
    }
    run_idle();
  }
  CHECK(false);
}
/*---------------------------------------------------------------------------*/
static void
test_i2c(void)
{
  char want[4096];
  int n;

  /* The help of a wrong argument count names the ready device. */
  i2c_type("i2c read_byte i2c@40044000\r");
  CHECK(strstr(fake_usb_output, "read_byte: wrong parameter count\r\n") != NULL);
  CHECK(strstr(fake_usb_output, "Usage: read_byte <device> <addr> <reg>\r\n") != NULL);
  CHECK(strstr(fake_usb_output, "Subcommands:\r\n  i2c@40044000\r\n") != NULL);
  fake_usb_output_clear();

  /* "i2c speed": the class of the next transfer; "i2c read_byte" is
   * WHO_AM_I's read.  Classes the controller does not have: refused.
   */
  i2c_type("i2c speed i2c@40044000 3\r");
  expect("i2c speed i2c@40044000 3\r\n" PROMPT);
  i2c_type("i2c read_byte i2c@40044000 6a 0f\r");
  expect("i2c read_byte i2c@40044000 6a 0f\r\nOutput: 0x6c\r\n" PROMPT);
  i2c_type("i2c speed i2c@40044000 1\r");
  expect("i2c speed i2c@40044000 1\r\n" PROMPT);
  i2c_type("i2c read_byte i2c0 6a 0f\r");
  expect("i2c read_byte i2c0 6a 0f\r\nOutput: 0x6c\r\n" PROMPT);
  i2c_type("i2c speed i2c@40044000 4\r");
  expect("i2c speed i2c@40044000 4\r\nI2C: Failed to configure device: "
         "i2c@40044000\r\n" PROMPT);
  i2c_type("i2c speed i2c0 0\r");
  expect("i2c speed i2c0 0\r\nI2C: Failed to configure device: i2c0\r\n" PROMPT);
  i2c_type("i2c speed i2c@40044000 3\r");
  expect("i2c speed i2c@40044000 3\r\n" PROMPT);

  /* "i2c write_byte": the register and the value in one write. */
  i2c_type("i2c write_byte i2c@40044000 6a 12 44\r");
  expect("i2c write_byte i2c@40044000 6a 12 44\r\n" PROMPT);
  i2c_type("i2c read_byte i2c@40044000 6a 12\r");
  expect("i2c read_byte i2c@40044000 6a 12\r\nOutput: 0x44\r\n" PROMPT);

  /* "i2c read" of 0x20 bytes (the DMA read) in Zephyr's hexdump. */
  i2c_type("i2c write i2c@40044000 6a 78 a0 a1 a2 a3 a4 a5 a6 a7 a8 a9 aa ab ac ad ae af\r");
  CHECK(strstr(fake_usb_output, " af\r\n" PROMPT) != NULL);
  fake_usb_output_clear();
  i2c_type("i2c write i2c@40044000 6a 88 b0 b1 b2 b3 b4 b5 b6 b7 b8 b9 ba bb bc bd be bf\r");
  CHECK(strstr(fake_usb_output, " bf\r\n" PROMPT) != NULL);
  fake_usb_output_clear();
  i2c_type("i2c read i2c@40044000 6a 78 20\r");
  expect("i2c read i2c@40044000 6a 78 20\r\n"
         "00000000: a0 a1 a2 a3 a4 a5 a6 a7  a8 a9 aa ab ac ad ae af |........ ........|\r\n"
         "00000010: b0 b1 b2 b3 b4 b5 b6 b7  b8 b9 ba bb bc bd be bf |........ "
         "........|\r\n" PROMPT);
  i2c_type("i2c_dma stats\r");
  expect("i2c_dma stats\r\ndma_transfers=1 dma_bytes=32 dma_errors=0 "
         "dma_fallbacks=0\r\n" PROMPT);
  i2c_type("i2c_dma mode off\r");
  expect("i2c_dma mode off\r\ni2c_dma=off\r\n" PROMPT);
  /* The target's register pointer at 0x78 (a write of the register
   * only), then a read without the register.
   */
  i2c_type("i2c write i2c@40044000 6a 78\r");
  expect("i2c write i2c@40044000 6a 78\r\n" PROMPT);
  i2c_type("i2c direct_read i2c@40044000 6a 2\r");
  expect("i2c direct_read i2c@40044000 6a 2\r\n"
         "00000000: a0 a1                                            |..               "
         "|\r\n" PROMPT);
  i2c_type("i2c_dma mode on\r");
  expect("i2c_dma mode on\r\ni2c_dma=on\r\n" PROMPT);
  i2c_type("i2c_dma mode x\r");
  expect("i2c_dma mode x\r\nExpected on or off\r\n" PROMPT);

  /* A count below 1, or one that is not a number: refused, nothing
   * read; a count above the buffer: the buffer's 64 bytes.
   */
  {
    static const char *const bad[] = { "-1", "0", "zz", "4z", "0x" };

    for(size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
      char line[64];

      sim_transcript_clear();
      snprintf(line, sizeof(line), "i2c read i2c@40044000 6a 78 %s\r", bad[i]);
      i2c_type(line);
      snprintf(want, sizeof(want),
               "i2c read i2c@40044000 6a 78 %s\r\nInvalid number of bytes: "
               "%s\r\n" PROMPT,
               bad[i], bad[i]);
      expect(want);
      snprintf(line, sizeof(line), "i2c direct_read i2c@40044000 6a %s\r",
               bad[i]);
      i2c_type(line);
      snprintf(want, sizeof(want),
               "i2c direct_read i2c@40044000 6a %s\r\nInvalid number of bytes: "
               "%s\r\n" PROMPT,
               bad[i], bad[i]);
      expect(want);
      CHECK(sim_transcript()[0] == '\0');
    }
  }
  i2c_type("i2c read i2c@40044000 6a 78 41\r");
  CHECK(strncmp(fake_usb_output, "i2c read i2c@40044000 6a 78 41\r\n00000000: a0 a1", 45) ==
        0);
  CHECK(strstr(fake_usb_output, "\r\n00000030: ") != NULL);
  CHECK(strstr(fake_usb_output, "\r\n00000040: ") == NULL);
  fake_usb_output_clear();

  /* No such device; no device at the address. */
  i2c_type("i2c read_byte i2c9 6a 0f\r");
  expect("i2c read_byte i2c9 6a 0f\r\nI2C: Device driver i2c9 not found.\r\n" PROMPT);
  i2c_type("i2c write_byte i2c@40044000 6b 12 44\r");
  expect("i2c write_byte i2c@40044000 6b 12 44\r\nFailed to write to device: 6b\r\n" PROMPT);
  i2c_type("i2c read_byte i2c@40044000 0x6b 0f\r");
  expect("i2c read_byte i2c@40044000 0x6b 0f\r\nFailed to read from device: 0x6b\r\n" PROMPT);

  /* "i2c scan": the core refuses the write of no bytes to the first
   * address, so every address is probed with a read of one byte.
   */
  i2c_type("i2c scan i2c@40044000\r");
  n = snprintf(want, sizeof(want),
               "i2c scan i2c@40044000\r\n"
               "     0  1  2  3  4  5  6  7  8  9  a  b  c  d  e  f\r\n");
  for(int a = 0; a <= 0x77; a++) {
    if(a % 16 == 0) {
      n += snprintf(want + n, sizeof(want) - n, "%02x: ", a);
    }
    if(a < 0x04) {
      n += snprintf(want + n, sizeof(want) - n, "   ");
    } else if(a == 0x6a) {
      n += snprintf(want + n, sizeof(want) - n, "%02x ", a);
    } else {
      n += snprintf(want + n, sizeof(want) - n, "-- ");
    }
    if(a % 16 == 15) {
      n += snprintf(want + n, sizeof(want) - n, "\r\n");
    }
  }
  snprintf(want + n, sizeof(want) - n,
           "                        \r\n"
           "Probed with one-byte reads (no zero-length writes)\r\n"
           "1 devices found on i2c@40044000\r\n" PROMPT);
  expect(want);
  i2c_type("i2c read_byte i2c@40044000 6a 0f\r");
  expect("i2c read_byte i2c@40044000 6a 0f\r\nOutput: 0x6c\r\n" PROMPT);

  /* "i2c recover": the controller's reset with the bus clear (a free
   * bus here): nothing printed.
   */
  i2c_type("i2c recover i2c@40044000\r");
  expect("i2c recover i2c@40044000\r\n" PROMPT);

  test_ok("i2c: speed, read_byte, write_byte, write, read by DMA, direct_read, i2c_dma, no "
          "device, NACK, scan, recover, the node label, the help's device");
}
/* "imu" ----------------------------------------------------------------------*/

/* A counter of "imu status"'s output: its value after "  NAME: ". */
static unsigned long
imu_counter(const char *name)
{
  char key[64];
  const char *at;

  snprintf(key, sizeof(key), "  %s:", name);
  at = strstr(fake_usb_output, key);
  CHECK(at != NULL);
  return strtoul(at + strlen(key), NULL, 10);
}
/*---------------------------------------------------------------------------*/
/* "imu status" until it shows WHAT and fifo_packets reaches PACKETS (at
 * most MS); its output stays.
 */
static bool
imu_status_shows(const char *what, unsigned long packets, unsigned int ms)
{
  uint64_t end = time_us_64() + (uint64_t)ms * 1000U;

  do {
    sim_transcript_clear();
    fake_usb_output_clear();
    i2c_type("imu status\r");
    if(strstr(fake_usb_output, what) != NULL &&
       imu_counter("fifo_packets") >= packets) {
      return true;
    }
    run_idle();
  } while(time_us_64() < end);
  return false;
}
/*---------------------------------------------------------------------------*/
static void
test_imu(void)
{
  static const uint8_t word[7] = { 2 << 3, 0x10, 0x00, 0xf0, 0xff, 0x00, 0x10 };
  char want[160];

  usb_type("imu status\r");
  expect("imu status\r\nstate: idle\r\n" PROMPT);
  usb_type("imu stop\r");
  expect("imu stop\r\nNot running\r\n" PROMPT);
  usb_type("imu cal\r");
  expect("imu cal\r\n"
         "conversion:\r\n"
         "  accel: nominal (244 ug/LSB, key imu.cal.accel.244)\r\n"
         "  gyro:  nominal (70000 udps/LSB, key imu.cal.gyro.70000)\r\n"
         "  gyro bias: 0.00 0.00 0.00 LSB (none, 0 rejected)\r\n" PROMPT);

  /* imu.host that is not an address: refused, nothing stored. */
  usb_type("kv set imu.host 10.42.0\r");
  fake_usb_output_clear();
  i2c_type("imu start\r");
  expect("imu start\r\nimu.host is not an IPv4 address\r\n" PROMPT);
  usb_type("kv get imu.session\r");
  expect("kv get imu.session\r\nKV read failed: -2\r\n" PROMPT);

  /* The simulated chip's FIFO: one word (an accelerometer sample) and
   * the watermark's flag at each read, so that each poll of the stream
   * reads one.
   */
  sim_set_reg(0x3a, 1);
  sim_set_reg(0x3b, 0x80);
  for(unsigned int i = 0; i < sizeof(word); i++) {
    sim_set_reg((uint8_t)(0x78 + i), word[i]);
  }
  usb_type("kv set imu.host 10.42.0.1\r");
  usb_type("kv set imu.port 18831\r");
  usb_type("kv set imu.device test-1\r");
  usb_type("kv set imu.watermark 1\r");
  fake_usb_output_clear();
  i2c_type("imu start\r");
  expect("imu start\r\nStreaming 6667 Hz to 10.42.0.1, port 18831, as "
         "imu/test-1/raw\r\n" PROMPT);
  usb_type("kv get imu.session\r");
  expect("kv get imu.session\r\n00000001\r\n" PROMPT);

  /* Another session: refused while it runs. */
  term_type("imu start\r");
  term_expect("imu start\r\nAlready running\r\n" TERM_PROMPT);
  term_type("imu cal zero\r");
  term_expect("imu cal zero\r\nA measurement is running; it tracks the gyro bias "
              "itself\r\n" TERM_PROMPT);

  /* After the transport's wait (3 s: the broker refuses the
   * connection), the stream; then the counters.
   */
  CHECK(imu_status_shows("imu status\r\nstate: running\r\n", 3, 5000));
  CHECK(imu_counter("accel") == imu_counter("fifo_packets"));
  CHECK(imu_counter("gyro") == 0 && imu_counter("dropped_accel") > 0);
  snprintf(want, sizeof(want),
           "  session:                %s\r\n  epoch:                  0\r\n",
           "e6614104035a9b2c0000000100000000");
  CHECK(strstr(fake_usb_output, want) != NULL);
  CHECK(strstr(fake_usb_output, "errors:\r\n  stream:                 0\r\n") != NULL);
  CHECK(strstr(fake_usb_output, "time:\r\n  synchronized:           0\r\n") != NULL);
  CHECK(strstr(fake_usb_output, "mqtt:\r\n  server:                 10.42.0.1:18831\r\n"
                                "  connected:              0\r\n") != NULL);
  CHECK(strstr(fake_usb_output, "  cpu_active:             ") != NULL);
  fake_usb_output_clear();

  /* The shell's I2C reads go through while the stream reads the FIFO:
   * the device's queued lock and I2C0's take turns.
   */
  for(int i = 0; i < 5; i++) {
    i2c_type("i2c read_byte i2c@40044000 6a 0f\r");
    expect("i2c read_byte i2c@40044000 6a 0f\r\nOutput: 0x6c\r\n" PROMPT);
    run_idle();
  }

  /* An overrun: the driver ends the stream and stops the FIFO; the
   * acquisition starts it again in a new epoch.
   */
  sim_set_reg(0x3b, 0x80 | 0x40);
  for(int i = 0; i < 3; i++) {
    sim_transcript_clear();
    run_idle();
  }
  sim_set_reg(0x3b, 0x80);
  CHECK(imu_status_shows("  recoveries:             1\r\n", 0, 2000));
  snprintf(want, sizeof(want), "  last_recovery_error:    %d\r\n", -EOVERFLOW);
  CHECK(strstr(fake_usb_output, want) != NULL);
  CHECK(strstr(fake_usb_output, "  epoch:                  1\r\n") != NULL);
  CHECK(strstr(fake_usb_output, "errors:\r\n  stream:                 0\r\n") != NULL);
  snprintf(want, sizeof(want),
           "  session:                %s\r\n  epoch:                  1\r\n",
           "e6614104035a9b2c0000000100000000");
  fake_usb_output_clear();

  /* The stop: no message; the run ends with the counters of its end.
   * The FIFO is empty by then, so that the drain ends.
   */
  sim_set_reg(0x3a, 0);
  usb_type("imu stop\r");
  expect("imu stop\r\n" PROMPT);
  CHECK(imu_status_shows("state: stopped\r\n", 0, 5000));
  CHECK(strstr(fake_usb_output, want) != NULL);
  CHECK(strstr(fake_usb_output,
               "  stream:                 0\r\n  batch:                  0\r\n"
               "  stop:                   0\r\n  stop_timeout:           0\r\n") != NULL);
  fake_usb_output_clear();
  usb_type("imu stop\r");
  expect("imu stop\r\nNot running\r\n" PROMPT);

  /* imu.watermark out of range (0, above LSM6DSO_FIFO_MAX_WATERMARK, or
   * above the 16 bits the driver takes): the default of 128 FIFO words.
   * The device name that the transport refuses ends each start after the
   * sensor's setup, before any connection.
   */
  {
    static const char *const bad[] = { "0", "257", "65537" };

    usb_type("kv set imu.device a.b\r");
    for(size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
      snprintf(want, sizeof(want), "kv set imu.watermark %s\r", bad[i]);
      usb_type(want);
      /* Until the transport of the run before has ended. */
      for(uint64_t end = time_us_64() + 10000000U;;) {
        fake_usb_output_clear();
        i2c_type("imu start\r");
        if(strstr(fake_usb_output, "Transport not ready (-16)") == NULL) {
          break;
        }
        CHECK(time_us_64() < end);
        run_idle();
      }
      snprintf(want, sizeof(want),
               "imu start\r\nTransport not ready (%d)\r\n" PROMPT, -EINVAL);
      expect(want);
      CHECK(lsm6dso_stream_get_watermark(&lsm6dso_contiki_lsm6dsox.stream) ==
            128);
    }
    usb_type("kv set imu.device test-1\r");
    usb_type("kv set imu.watermark 1\r");
    fake_usb_output_clear();
  }

  /* imu.session that is not 4 bytes: refused, the value kept. */
  usb_type("kv sethex imu.session 000001\r");
  fake_usb_output_clear();
  i2c_type("imu start\r");
  expect("imu start\r\nCannot assign a session ID (-22)\r\n" PROMPT);
  usb_type("kv get imu.session\r");
  expect("kv get imu.session\r\n000001\r\n" PROMPT);
  usb_type("kv delete imu.session\r");
  fake_usb_output_clear();
  test_ok("imu: status, stop, cal, start's errors, the start in another session, the "
          "counters while running, I2C reads meanwhile, an overrun's recovery, the stop, "
          "imu.watermark out of range, the session's check");
}
/* "sensor" ---------------------------------------------------------------------*/

static bool starts_with(const char *text, const char *prefix);

/* run_idle() until the USB session's output has WHAT (at most MS). */
static bool
usb_wait_for(const char *what, unsigned int ms)
{
  uint64_t end = time_us_64() + (uint64_t)ms * 1000U;

  while(strstr(fake_usb_output, what) == NULL) {
    if(time_us_64() >= end) {
      return false;
    }
    run_idle();
  }
  return true;
}
/*---------------------------------------------------------------------------*/
/* The second session's line, run until its prompt is back. */
static void
term_line(const char *text)
{
  size_t len;

  term_type(text);
  for(int i = 0; i < 100000; i++) {
    len = term_out.len;
    if(len >= strlen(TERM_PROMPT) &&
       strcmp(term_out.text + len - strlen(TERM_PROMPT), TERM_PROMPT) == 0) {
      return;
    }
    run_idle();
  }
  CHECK(false);
}
/*---------------------------------------------------------------------------*/
/* Whether the LSM6DSOX's stream serves a request, after at most MS. */
static bool
stream_requested_is(bool requested, unsigned int ms)
{
  uint64_t end = time_us_64() + (uint64_t)ms * 1000U;

  while(lsm6dso_contiki_stream_requested(&lsm6dso_contiki_lsm6dsox) != requested) {
    if(time_us_64() >= end) {
      return false;
    }
    run_idle();
  }
  return true;
}
/*---------------------------------------------------------------------------*/
/* The simulated chip's registers of a sample: X, Y, Z from REG. */
static void
set_raw(uint8_t reg, int16_t x, int16_t y, int16_t z)
{
  const int16_t v[3] = { x, y, z };

  for(int i = 0; i < 3; i++) {
    sim_set_reg((uint8_t)(reg + 2 * i), (uint8_t)((uint16_t)v[i] & 0xff));
    sim_set_reg((uint8_t)(reg + 2 * i + 1), (uint8_t)((uint16_t)v[i] >> 8));
  }
}
/*---------------------------------------------------------------------------*/
/* The simulated chip's FIFO: WORDS words (each read gives the same
 * accelerometer sample) and the watermark's flag, and OVERRUN's flag.
 */
static void
set_fifo(uint8_t words, bool overrun)
{
  static const uint8_t word[7] = { 2 << 3, 0x10, 0x00, 0xf0, 0xff, 0x00, 0x10 };

  for(unsigned int i = 0; i < sizeof(word); i++) {
    sim_set_reg((uint8_t)(0x78 + i), word[i]);
  }
  sim_set_reg(0x3a, words);
  sim_set_reg(0x3b, (uint8_t)((words != 0 ? 0x80 : 0) | (overrun ? 0x40 : 0)));
}
/*---------------------------------------------------------------------------*/
static const char sensor_help_head[] = "sensor - Sensor commands\r\n"
                                       "Subcommands:\r\n"
                                       "  get       : Get sensor data.\r\n";

/* With the inputs and the expected text of the FreeRTOS build's sensor
 * test (freertos/tests/sensor_shell): the help, "get" (with the device's
 * node label, all channels, Tab), "attr_set" and "attr_get".
 */
static void
test_sensor(void)
{
  char want[256];

  fake_usb_output_clear();
  i2c_type("sensor info\r");
  CHECK(starts_with(fake_usb_output, "sensor info\r\nsensor - Sensor commands\r\n"));
  CHECK(strstr(fake_usb_output, sensor_help_head) != NULL);
  CHECK(strstr(fake_usb_output, "  info") == NULL &&
        strstr(fake_usb_output, "  stream    : ") != NULL);
  CHECK(strstr(fake_usb_output, "  trig      : ") != NULL);
  fake_usb_output_clear();
  i2c_type("sensor get\r");
  CHECK(strstr(fake_usb_output, "get: wrong parameter count\r\n") != NULL);
  CHECK(strstr(fake_usb_output, "Subcommands:\r\n  lsm6dsox@6a\r\n" PROMPT) != NULL);
  fake_usb_output_clear();

  /* The result, then the prompt; nothing on the other session. */
  set_raw(0x28, 0, 0, 4100);
  set_raw(0x22, 10, -5, 2);
  capture_clear(&term_out);
  i2c_type("sensor get lsm6dsox@6a accel_xyz\r");
  CHECK(starts_with(fake_usb_output, "sensor get lsm6dsox@6a accel_xyz\r\n"
                                     "channel type=0(accel_x) index=0 shift=4 num_samples=1 "
                                     "value="));
  CHECK(strstr(fake_usb_output, "ns, (0.000000, 0.000000, 9.810572)\r\n" PROMPT) != NULL);
  CHECK(term_out.len == 0);
  fake_usb_output_clear();
  term_line("sensor get lsm6dsox gyro_xyz\r");
  CHECK(starts_with(term_out.text,
                    "sensor get lsm6dsox gyro_xyz\r\nchannel type=4(gyro_x) "));
  CHECK(strstr(term_out.text, "channel type=7(gyro_xyz) index=0 shift=") != NULL);
  /* 10 LSB at 70 mdps/LSB = 0.7 dps = 0.012217 rad/s (in q31, 0.012216). */
  CHECK(strstr(term_out.text, ", (0.012216, -0.006108, 0.002443)\r\n" TERM_PROMPT) != NULL);
  CHECK(fake_usb_output_len == 0);
  capture_clear(&term_out);
  i2c_type("sensor get lsm6dsox@6a\r");
  CHECK(strstr(fake_usb_output, "(accel_xyz)") != NULL &&
        strstr(fake_usb_output, "(gyro_xyz)") != NULL);
  CHECK(strstr(fake_usb_output, "Read failed") == NULL);
  fake_usb_output_clear();
  i2c_type("sensor g\tl\tacc\txyz\r");
  CHECK(starts_with(fake_usb_output,
                    "sensor get lsm6dsox@6a acc\r\n"
                    "  accel_x\x1b[4Caccel_y\x1b[4Caccel_z\x1b[4Caccel_xyz\x1b[2C\r\n" PROMPT
                    "sensor get lsm6dsox@6a accel_xyz\r\n"
                    "channel type=0(accel_x) index=0 shift=4 num_samples=1 value="));
  fake_usb_output_clear();

  /* The attributes, set one after the other; the FIFO's settings. */
  i2c_type("sensor attr_set lsm6dsox@6a accel_xyz sampling_frequency 6667 gyro_xyz "
           "sampling_frequency 6667\r");
  /* The echo wraps at the terminal's 80 columns. */
  CHECK(strstr(fake_usb_output,
               " 6667\r\n"
               "lsm6dsox@6a channel=accel_xyz, attr=sampling_frequency set to value=6667\r\n"
               "lsm6dsox@6a channel=gyro_xyz, attr=sampling_frequency set to "
               "value=6667\r\n" PROMPT) != NULL);
  fake_usb_output_clear();
  i2c_type("sensor attr_set lsm6dsox@6a accel_xyz full_scale 78.4532 gyro_xyz offset 1 all "
           "fifo_watermark 0 all fifo_watermark 32\r");
  snprintf(want, sizeof(want),
           "Failed to set channel(gyro_xyz) attribute(offset): %d\r\n"
           "Failed to set channel(all) attribute(fifo_watermark): %d\r\n"
           "lsm6dsox@6a channel=all, attr=fifo_watermark set to value=32\r\n" PROMPT,
           -ENOTSUP, -EINVAL);
  CHECK(strstr(fake_usb_output, "lsm6dsox@6a channel=accel_xyz, attr=full_scale set to "
                                "value=78.4532\r\n") != NULL);
  CHECK(strstr(fake_usb_output, want) != NULL);
  fake_usb_output_clear();
  i2c_type("sensor attr_set lsm6dsox@6a accel_xyz sampling_frequency\r");
  expect("sensor attr_set lsm6dsox@6a accel_xyz sampling_frequency\r\n"
         "Wrong number of args\r\n" PROMPT);
  /* A gyro range of 0 dps and a rate above 16 bits: refused. */
  i2c_type("sensor attr_set lsm6dsox@6a gyro_xyz full_scale 0\r");
  snprintf(want, sizeof(want),
           "sensor attr_set lsm6dsox@6a gyro_xyz full_scale 0\r\n"
           "Failed to set channel(gyro_xyz) attribute(full_scale): %d\r\n" PROMPT,
           -EINVAL);
  expect(want);
  i2c_type("sensor attr_set lsm6dsox@6a accel_xyz sampling_frequency 65536\r");
  snprintf(want, sizeof(want),
           "sensor attr_set lsm6dsox@6a accel_xyz sampling_frequency 65536\r\n"
           "Failed to set channel(accel_xyz) attribute(sampling_frequency): %d\r\n" PROMPT,
           -EINVAL);
  expect(want);
  i2c_type("sensor attr_get lsm6dsox@6a all fifo_watermark\r");
  CHECK(strstr(fake_usb_output, "fifo_watermark") != NULL);
  CHECK(strstr(fake_usb_output, "32") != NULL);
  fake_usb_output_clear();
  test_ok("sensor: the help, \"get\" in two sessions (the node label, all channels, Tab), "
          "\"attr_set\" in order with its errors, \"attr_get\"");
}
/*---------------------------------------------------------------------------*/
/* "sensor stream": the batches on the terminal of the session that
 * started it, "get", "attr_set" and "imu start" refused meanwhile, "on"
 * again refused, "off" from another session, the loss of the terminal, an
 * overrun, a stream refused while the IMU acquisition has the FIFO.
 */
static void
test_sensor_stream(void)
{
  struct executor_task *imu_task;
  char want[160];

  /* On, from the USB session: the batches there only. */
  capture_clear(&term_out);
  set_fifo(1, false);
  i2c_type("sensor stream lsm6dsox@6a on fifo_wm incl\r");
  expect("sensor stream lsm6dsox@6a on fifo_wm incl\r\nEnabling stream...\r\n" PROMPT);
  CHECK(stream_requested_is(true, 1000));
  CHECK(usb_wait_for("(accel_xyz) index=0 shift=", 2000));
  CHECK(starts_with(fake_usb_output, "Trigger (10 / fifo_wm) detected\r\n"
                                     "channel type=3(accel_xyz) index=0 shift="));
  CHECK(strstr(fake_usb_output, "num_samples=1 value=") != NULL);
  CHECK(term_out.len == 0);

  /* The other session meanwhile: the FIFO is the stream's. */
  term_line("sensor get lsm6dsox@6a accel_xyz\r");
  snprintf(want, sizeof(want),
           "sensor get lsm6dsox@6a accel_xyz\r\nRead failed: %d\r\n" TERM_PROMPT, -EBUSY);
  term_expect(want);
  term_line("sensor attr_set lsm6dsox@6a all fifo_watermark 64\r");
  snprintf(want, sizeof(want), "Failed to set channel(all) attribute(fifo_watermark): %d\r\n",
           -EBUSY);
  CHECK(strstr(term_out.text, want) != NULL);
  capture_clear(&term_out);
  term_line("imu start\r");
  term_expect("imu start\r\nThe IMU FIFO is in use (sensor stream?)\r\n" TERM_PROMPT);
  term_line("imu cal zero\r");
  CHECK(strstr(term_out.text,
               "The sensor is streaming; the bias is tracked from the stream\r\n") != NULL);
  capture_clear(&term_out);

  /* "on" again, before the check of its trigger: refused. */
  term_line("sensor stream lsm6dsox@6a on fifo_wm incl\r");
  term_expect("sensor stream lsm6dsox@6a on fifo_wm incl\r\n"
              "A stream is already running\r\n" TERM_PROMPT);
  term_line("sensor stream lsm6dsox@6a on bad incl\r");
  term_expect("sensor stream lsm6dsox@6a on bad incl\r\n"
              "A stream is already running\r\n" TERM_PROMPT);
  term_line("sensor stream lsm6dsox@6a maybe\r");
  term_expect("sensor stream lsm6dsox@6a maybe\r\n"
              "Unknown streaming operation (maybe)\r\n" TERM_PROMPT);
  term_line("sensor stream lsm6dsox@6a on\r");
  term_expect("sensor stream lsm6dsox@6a on\r\n"
              "Wrong number of arguments (3)\r\n" TERM_PROMPT);
  fake_usb_output_clear();
  CHECK(usb_wait_for("(accel_xyz) index=0 shift=", 2000));

  /* Off from the other session: no more batches. */
  term_line("sensor stream lsm6dsox@6a off\r");
  term_expect("sensor stream lsm6dsox@6a off\r\nDisabling existing stream\r\n" TERM_PROMPT);
  CHECK(stream_requested_is(false, 1000));
  for(int i = 0; i < 20; i++) {
    run_idle();
  }
  fake_usb_output_clear();
  for(int i = 0; i < 20; i++) {
    run_idle();
  }
  CHECK(fake_usb_output_len == 0);
  term_line("sensor stream lsm6dsox@6a off\r");
  term_expect("sensor stream lsm6dsox@6a off\r\n" TERM_PROMPT);

  /* The terminal of the session that started it goes: the next batch
   * cancels the stream and is not printed; "off" has nothing to stop.
   */
  term_line("sensor stream lsm6dsox@6a on fifo_wm incl\r");
  term_expect(
    "sensor stream lsm6dsox@6a on fifo_wm incl\r\nEnabling stream...\r\n" TERM_PROMPT);
  CHECK(stream_requested_is(true, 1000));
  shell_console_terminal_changed(&term.console);
  CHECK(stream_requested_is(false, 1000));
  CHECK(term_out.len == 0);
  i2c_type("sensor stream lsm6dsox@6a off\r");
  expect("sensor stream lsm6dsox@6a off\r\n" PROMPT);

  /* An overrun ends the stream with its error; "on" starts a new one. */
  i2c_type("sensor stream lsm6dsox@6a on fifo_wm incl\r");
  expect("sensor stream lsm6dsox@6a on fifo_wm incl\r\nEnabling stream...\r\n" PROMPT);
  CHECK(stream_requested_is(true, 1000));
  set_fifo(1, true);
  snprintf(want, sizeof(want), "Read failed: %d\r\n", -EOVERFLOW);
  CHECK(usb_wait_for(want, 2000));
  CHECK(stream_requested_is(false, 1000));
  set_fifo(1, false);
  fake_usb_output_clear();
  i2c_type("sensor stream lsm6dsox@6a on fifo_wm incl\r");
  expect("sensor stream lsm6dsox@6a on fifo_wm incl\r\nEnabling stream...\r\n" PROMPT);
  CHECK(usb_wait_for("(accel_xyz) index=0 shift=", 2000));
  fake_usb_output_clear();
  i2c_type("sensor stream lsm6dsox@6a off\r");
  CHECK(starts_with(fake_usb_output,
                    "sensor stream lsm6dsox@6a off\r\nDisabling existing stream\r\n"));

  /* "on" at once from the other session, before the stream has ended:
   * it waits for the end, then submits; the batches of the new stream
   * go to its session and none to the USB session.
   */
  fake_usb_output_clear();
  capture_clear(&term_out);
  term_line("sensor stream lsm6dsox@6a on fifo_wm incl\r");
  term_expect(
    "sensor stream lsm6dsox@6a on fifo_wm incl\r\nEnabling stream...\r\n" TERM_PROMPT);
  CHECK(stream_requested_is(true, 1000));
  for(int i = 0; i < 2000 && strstr(term_out.text, "(accel_xyz) index=0 shift=") == NULL;
      i++) {
    run_idle();
  }
  CHECK(strstr(term_out.text, "(accel_xyz) index=0 shift=") != NULL);
  CHECK(strstr(fake_usb_output, "Trigger") == NULL);
  capture_clear(&term_out);
  term_line("sensor stream lsm6dsox@6a off\r");
  CHECK(strstr(term_out.text, "Disabling existing stream\r\n") != NULL);
  capture_clear(&term_out);

  /* "on" from that session while the stream ends, then "off" and "on"
   * from the USB session before it has ended: the first "on" gives its
   * wait up (its prompt, no stream), the second one gets the stream.
   */
  term_type("sensor stream lsm6dsox@6a on fifo_wm incl\r");
  term_expect("sensor stream lsm6dsox@6a on fifo_wm incl\r\nEnabling stream...\r\n");
  fake_usb_output_clear();
  i2c_type("sensor stream lsm6dsox@6a off\r"
           "sensor stream lsm6dsox@6a on fifo_wm incl\r");
  CHECK(usb_wait_for("(accel_xyz) index=0 shift=", 2000));
  CHECK(strstr(term_out.text, "(accel_xyz)") == NULL);
  term_expect(TERM_PROMPT);
  capture_clear(&term_out);
  i2c_type("sensor stream lsm6dsox@6a off\r");
  CHECK(strstr(fake_usb_output, "Disabling existing stream\r\n") != NULL);
  CHECK(stream_requested_is(false, 1000));
  set_fifo(0, false);
  for(int i = 0; i < 5; i++) {
    run_idle();
  }
  fake_usb_output_clear();

  /* After the stream, "get" works again. */
  i2c_type("sensor get lsm6dsox@6a accel_xyz\r");
  CHECK(strstr(fake_usb_output, "(accel_xyz) index=0 shift=4 num_samples=1 value=") != NULL);
  fake_usb_output_clear();

  /* The IMU acquisition has the FIFO: the refusal before the prompt,
   * and nothing for "off".
   */
  set_fifo(1, false);
  i2c_type("imu start\r");
  CHECK(starts_with(fake_usb_output, "imu start\r\nStreaming 6667 Hz to "));
  CHECK(imu_status_shows("imu status\r\nstate: running\r\n", 1, 5000));
  fake_usb_output_clear();
  imu_task = lsm6dso_contiki_lsm6dsox.stream.work.task;
  CHECK(imu_task != NULL);
  i2c_type("sensor stream lsm6dsox@6a on fifo_wm incl\r");
  snprintf(want, sizeof(want),
           "sensor stream lsm6dsox@6a on fifo_wm incl\r\nEnabling stream...\r\n"
           "Read failed: %d\r\n" PROMPT,
           -EBUSY);
  expect(want);
  /* INT1 still wakes the acquisition's task, not the refused one. */
  CHECK(lsm6dso_contiki_lsm6dsox.stream.work.task == imu_task);
  i2c_type("sensor stream lsm6dsox@6a off\r");
  expect("sensor stream lsm6dsox@6a off\r\n" PROMPT);
  i2c_type("sensor get lsm6dsox@6a accel_xyz\r");
  snprintf(want, sizeof(want), "Read failed: %d\r\n" PROMPT, -EBUSY);
  CHECK(strstr(fake_usb_output, want) != NULL);
  fake_usb_output_clear();
  set_fifo(0, false);
  usb_type("imu stop\r");
  expect("imu stop\r\n" PROMPT);
  CHECK(imu_status_shows("state: stopped\r\n", 0, 5000));
  fake_usb_output_clear();
  test_ok("sensor stream: the batches on its session, \"get\", \"attr_set\", \"imu start\" "
          "and \"on\" refused meanwhile, \"off\" from another session, the loss of the "
          "terminal, an overrun, a refusal before the prompt");
}
/* "ps" ---------------------------------------------------------------------------*/

/* The tenths of a percent of the row NAME of "ps"'s output, or -1. */
static int
ps_permille(const char *name)
{
  char key[32];
  const char *at, *end;
  unsigned int whole, tenth;

  snprintf(key, sizeof(key), "\r\n%-20s ", name);
  at = strstr(fake_usb_output, key);
  if(at == NULL) {
    return -1;
  }
  at += 2;
  end = strstr(at, "\r\n");
  CHECK(end != NULL && end - at > 8);
  CHECK(sscanf(end - 7, "%u.%u%%", &whole, &tenth) == 2 ||
        sscanf(end - 6, "%u.%u%%", &whole, &tenth) == 2);
  return (int)(whole * 10 + tenth);
}
/*---------------------------------------------------------------------------*/
/* "ps": the FreeRTOS build's columns, a row for each task of the
 * executors (upper, then middle), each process of the main loop, IDLE and
 * the one stack, the legends and cpu_active; the rows' CPU adds up.
 */
static void
test_ps(void)
{
  static const char *const rows[] = {
    "sensor_stream", "imu_stream", "nina_wifi", "imu_raw_mqtt",
    "time_sync", "console", "sensor_shell", "IDLE",
  };
  const char *at;
  int sum = 0, n = 0;
  char *line, *save;

  usb_type("ps\r");
  for(int i = 0; i < 10; i++) {
    run_idle();
  }
  fake_usb_output_clear();
  usb_type("ps\r");
  CHECK(starts_with(fake_usb_output,
                    "ps\r\nNAME                 STATE PRIO STACK FREE    CPU\r\n"));
  for(size_t i = 0; i < sizeof(rows) / sizeof(rows[0]); i++) {
    if(ps_permille(rows[i]) < 0) {
      dprintf(2, "no row %s in:\n%s\n", rows[i], fake_usb_output);
    }
    CHECK(ps_permille(rows[i]) >= 0);
  }
  CHECK(strstr(fake_usb_output, "\r\nconsole              X        0          -") != NULL);
  CHECK(strstr(fake_usb_output, "\r\nimu_stream           B        2          -") != NULL);
  CHECK(strstr(fake_usb_output, "\r\nnina_wifi            ") != NULL);
  CHECK(strstr(fake_usb_output, "\r\nIDLE                 -        0          -") != NULL);
  at = strstr(fake_usb_output, "\r\n(stack)              -        -");
  CHECK(at != NULL);
  CHECK(strstr(fake_usb_output, "STATE: X running, R ready, B blocked\r\n"
                                "PRIO: 2 upper executor (SPARE_IRQ_0), 1 middle executor "
                                "(SPARE_IRQ_1), 0 main loop\r\ncpu_active: ") != NULL);
  CHECK(strstr(fake_usb_output, " s since the previous \"ps\"\r\n" PROMPT) != NULL);
  /* The rows' CPU: each rounded down, so up to a tenth less each. */
  line = strtok_r(fake_usb_output, "\r\n", &save);
  while(line != NULL) {
    size_t len = strlen(line);
    unsigned int whole, tenth;

    if(len > 30 && line[len - 1] == '%' && strncmp(line, "cpu_active", 10) != 0 &&
       sscanf(line + len - 7, "%u.%u%%", &whole, &tenth) == 2) {
      sum += (int)(whole * 10 + tenth);
      n++;
    }
    line = strtok_r(NULL, "\r\n", &save);
  }
  if(sum > 1000 || sum < 1000 - n) {
    dprintf(2, "ps: the rows add up to %d permille (%d rows)\n", sum, n);
  }
  CHECK(sum <= 1000 && sum >= 1000 - n);
  fake_usb_output_clear();
  test_ok("ps: the columns, a row per task and process, IDLE, the stack, the legends; the "
          "CPU adds up");
}
/* "ntp" and "date" -------------------------------------------------------------*/

static bool
starts_with(const char *text, const char *prefix)
{
  return strncmp(text, prefix, strlen(prefix)) == 0;
}
/*---------------------------------------------------------------------------*/
/* One line of "ntp status": "  <name>:" padded to 27, a space, the value. */
static const char *
ntp_item(const char *name, const char *value)
{
  static char line[96];
  char item[32];

  snprintf(item, sizeof(item), "%s:", name);
  snprintf(line, sizeof(line), "\r\n  %-27s %s\r\n", item, value);
  return line;
}
/*---------------------------------------------------------------------------*/
static void
wifi_event(uint64_t event)
{
  struct wifi_status status = { .status = 0 };

  net_mgmt_event_notify_with_info(event, net_if_get_default(), &status, sizeof(status));
}
/*---------------------------------------------------------------------------*/
/* 2027-01-01 00:00:00 UTC */
#define NTP_SERVER_UNIX 1798761600LL

static void
test_ntp(void)
{
  struct net_in_addr gw = { .s_addr = htonl(0x0a2a0001) };
  struct timespec behind = { .tv_sec = 1795350896 };
  unsigned int requests;
  uint64_t until;

  /* Before Wi-Fi: nothing sent, the FreeRTOS build's lines. */
  usb_type("ntp status\r");
  expect("ntp status\r\n"
         "state: not synchronized\r\n"
         "  server:                     none:123 (default gateway)\r\n"
         "  interval_ms:                2000\r\n"
         "exchanges:\r\n"
         "  queries:                    0\r\n"
         "  replies:                    0\r\n"
         "  timeouts:                   0\r\n"
         "  rejected:                   0\r\n"
         "  last_error:                 0\r\n" PROMPT);
  usb_type("ntp\r");
  CHECK(strstr(fake_usb_output, "ntp - Network time synchronization\r\n") != NULL);
  CHECK(strstr(fake_usb_output, "  status  : Show time synchronization status\r\n") != NULL);
  fake_usb_output_clear();
  CHECK(fake_sock_seen.udp_sockets == 0 && fake_sock_seen.ntp_requests == 0);

  /* A connection (the event as the NINA's interface raises it, through
   * the process "net_mgmt"), the default gateway 10.42.0.1: a request
   * to its port 123 at once, the reply, the estimate, the realtime
   * clock (behind) stepped to the server's time.
   */
  CHECK(sys_clock_settime(SYS_CLOCK_REALTIME, &behind) == 0);
  net_if_ipv4_set_gw(net_if_get_default(), &gw);
  fake_sock_ntp = true;
  fake_sock_ntp_offset_us = NTP_SERVER_UNIX * 1000000 - (int64_t)time_us_64();
  wifi_event(NET_EVENT_WIFI_CONNECT_RESULT);
  for(int i = 0; i < 10 && !time_sync_is_ready(); i++) {
    run_idle();
  }
  CHECK(time_sync_is_ready());
  CHECK(fake_sock_seen.udp_sockets == 1 && fake_sock_seen.ntp_requests == 1 &&
        fake_sock_seen.ntp_port == 123 && fake_sock_seen.ntp_host == 1);
  usb_type("date\r");
  CHECK(starts_with(fake_usb_output, "date\r\nFri, Jan 01 00:00:0"));
  CHECK(strcmp(fake_usb_output + 26, " 2027\r\n" PROMPT) == 0);
  fake_usb_output_clear();
  usb_type("ntp status\r");
  CHECK(starts_with(fake_usb_output, "ntp status\r\nstate: synchronized\r\n"));
  CHECK(strstr(fake_usb_output, ntp_item("server", "10.42.0.1:123 (default gateway)")));
  CHECK(strstr(fake_usb_output, "  unix_time:                  17987616"));
  CHECK(strstr(fake_usb_output, ntp_item("queries", "1")));
  CHECK(strstr(fake_usb_output, ntp_item("replies", "1")));
  CHECK(strstr(fake_usb_output, ntp_item("timeouts", "0")));
  CHECK(strstr(fake_usb_output, ntp_item("rejected", "0")));
  CHECK(strstr(fake_usb_output, ntp_item("last_error", "0")));
  CHECK(strstr(fake_usb_output, "\r\nround_trip:\r\n"));
  CHECK(strstr(fake_usb_output, ntp_item("rate_valid", "0")));
  CHECK(strstr(fake_usb_output, ntp_item("steps", "0")));
  CHECK(strstr(fake_usb_output, ntp_item("realtime_clock_steps", "1")));
  fake_usb_output_clear();

  /* The next request CONFIG_NINA_NTP_INTERVAL_MS (2 s) later, on the
   * same socket.
   */
  until = time_us_64() + 2500000;
  while(fake_sock_seen.ntp_requests < 2 && time_us_64() < until) {
    run_idle();
  }
  CHECK(fake_sock_seen.ntp_requests == 2 && fake_sock_seen.udp_sockets == 1);

  /* A disconnection: the socket closed, no more requests; the estimate
   * is kept.
   */
  wifi_event(NET_EVENT_WIFI_DISCONNECT_RESULT);
  drain();
  CHECK(fake_sock_seen.udp_closes == 1);
  requests = fake_sock_seen.ntp_requests;
  until = time_us_64() + 3000000;
  while(time_us_64() < until) {
    run_idle();
  }
  CHECK(fake_sock_seen.ntp_requests == requests);
  usb_type("ntp status\r");
  CHECK(starts_with(fake_usb_output, "ntp status\r\nstate: synchronized\r\n"));
  CHECK(strstr(fake_usb_output, ntp_item("replies", "2")));
  fake_usb_output_clear();
  test_ok("ntp: status before Wi-Fi, the connection's exchanges, date, the disconnection");
}
/* The sending: "imu start", the batches to the broker, "imu stop" ----------*/

static void
test_send(void)
{
  unsigned long published;
  uint64_t until;

  /* The FIFO: one word at each read again. */
  sim_set_reg(0x3a, 1);
  sim_set_reg(0x3b, 0x80);
  fake_sock_broker = true;
  memset(&fake_sock_seen, 0, sizeof(fake_sock_seen));
  fake_usb_output_clear();
  i2c_type("imu start\r");
  expect("imu start\r\nStreaming 6667 Hz to 10.42.0.1, port 18831, as "
         "imu/test-1/raw\r\n" PROMPT);

  /* The connection at once (the acquisition does not wait the 3 s), the
   * CONNECT of "imu-test-1", the info (QoS 1, retained), the status,
   * the batches.
   */
  CHECK(imu_status_shows("  connected:              1\r\n", 3, 1000));
  until = time_us_64() + 2000000;
  while((fake_sock_seen.raw < 5 || fake_sock_seen.status < 2) && time_us_64() < until) {
    run_idle();
  }
  CHECK(fake_sock_seen.tcp_connects == 1 && fake_sock_seen.mqtt_connects == 1);
  CHECK(strcmp(fake_sock_seen.client_id, "imu-test-1") == 0);
  CHECK(fake_sock_seen.info == 1 && fake_sock_seen.info_flags == 0x03);
  CHECK(fake_sock_seen.raw >= 5 && fake_sock_seen.status >= 2 && fake_sock_seen.other == 0);
  CHECK(strstr(fake_sock_seen.status_json, "\"state\":\"measuring\"") != NULL);
  CHECK(imu_status_shows("time:\r\n  synchronized:           1\r\n", 0, 1000));
  CHECK(strstr(fake_usb_output, "  connects:               1\r\n"
                                "  failures:               0\r\n") != NULL);
  fake_usb_output_clear();

  /* The stop: the rest of the queue and the status "stopped" go first,
   * then the connection is closed.
   */
  sim_set_reg(0x3a, 0);
  usb_type("imu stop\r");
  expect("imu stop\r\n" PROMPT);
  CHECK(imu_status_shows("state: stopped\r\n", 0, 5000));
  for(int i = 0; i < 10 && fake_sock_seen.closes == 0; i++) {
    run_idle();
  }
  CHECK(fake_sock_seen.closes == 1);
  CHECK(strstr(fake_sock_seen.status_json, "\"state\":\"stopped\"") != NULL);
  CHECK(strstr(fake_usb_output,
               "mqtt:\r\n  server:                 10.42.0.1:18831\r\n"
               "  connected:              0\r\n  connects:               1\r\n"
               "  failures:               0\r\n") != NULL);
  published = imu_counter("published");
  CHECK(published == fake_sock_seen.raw && published == imu_counter("batches"));
  CHECK(imu_counter("dropped_batches") == 0 && imu_counter("queued") == 0);
  CHECK(fake_sock_seen.raw_bytes > 0);
  fake_usb_output_clear();

  /* The refused connections of the "imu" test are in the log, once. */
  usb_type("dmesg\r");
  CHECK(strstr(fake_usb_output, "<wrn> imu_raw_mqtt: MQTT connect failed: -111\r\n") != NULL);
  CHECK(strstr(strstr(fake_usb_output, "MQTT connect failed") + 1, "MQTT connect failed") ==
        NULL);
  fake_usb_output_clear();
  usb_type("kv delete imu.session\r");
  fake_usb_output_clear();
  test_ok("send: \"imu start\" connects at once, CONNECT, info, status, batches, \"imu "
          "stop\" sends the rest and closes, the counters, the log");
}
/* The layer's primitives (contiki/lib/compat) --------------------------------*/

static struct k_sem isr_sem;

static void
give_from_isr(uint alarm_num)
{
  (void)alarm_num;
  CHECK(k_is_in_isr());
  k_sem_give(&isr_sem);
}
/*---------------------------------------------------------------------------*/
static void
test_compat(void)
{
  static struct k_mutex mutex;
  static struct k_sem sem;
  static const struct z_thread_static thread = { .name = "x" };
  uint64_t start;

  CHECK(!k_is_in_isr() && !k_is_pre_kernel());
  CHECK(k_mutex_lock(&mutex, K_FOREVER) == 0 && k_mutex_lock(&mutex, K_NO_WAIT) == 0);
  CHECK(k_mutex_unlock(&mutex) == 0 && k_mutex_unlock(&mutex) == 0);
  CHECK(k_mutex_unlock(&mutex) == -EINVAL);

  CHECK(k_sem_init(&sem, 0, 1) == 0);
  k_sem_give(&sem);
  CHECK(k_sem_take(&sem, K_NO_WAIT) == 0);
  CHECK(k_sem_take(&sem, K_NO_WAIT) == -EBUSY);
  start = time_us_64();
  CHECK(k_sem_take(&sem, K_MSEC(5)) == -EAGAIN);
  CHECK(time_us_64() - start >= 5000 && time_us_64() - start <= 6000);

  /* Given by an interrupt handler (the TIMER's alarm 3, the Pico SDK's
   * alarm pool's on the board) while waiting.
   */
  CHECK(k_sem_init(&isr_sem, 0, 1) == 0);
  hardware_alarm_claim(3);
  hardware_alarm_set_callback(3, give_from_isr);
  start = time_us_64();
  CHECK(!hardware_alarm_set_target(3, start + 3000));
  CHECK(k_sem_take(&isr_sem, K_FOREVER) == 0);
  CHECK(time_us_64() - start == 3000);

  start = time_us_64();
  CHECK(k_sleep(K_MSEC(3)) == 0);
  CHECK(time_us_64() - start >= 3000 && time_us_64() - start <= 4000);

  CHECK(z_thread_static_start(&thread) == -ENOSYS);
  test_ok("compat: k_mutex, k_sem (timeout, from an interrupt), k_sleep, no thread start");
}
/*---------------------------------------------------------------------------*/
/* The fatal error exit's part of this build (contiki/lib/compat/fault_os.c) -*/

/* Memory where the board's RAM and flash are, for a process the exit may
 * read and its name.
 */
#define TEST_RAM   ((void *)(uintptr_t)FAULT_RAM_START)
#define TEST_FLASH ((void *)(uintptr_t)0x10000000u)

static char probe_name[FAULT_RECORD_TASK_LEN];

static PT_THREAD(probe_thread(struct pt *pt, process_event_t ev, process_data_t data))
{
  (void)ev;
  (void)data;
  PT_BEGIN(pt);
  memset(probe_name, 0, sizeof(probe_name));
  fault_os_thread_name(probe_name, sizeof(probe_name));
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* Starts a process at the RAM's address with NAME, which runs the probe
 * once and ends.
 */
static void
probe(const char *name)
{
  struct process *p = (struct process *)((uint8_t *)TEST_RAM + 0x100);

  memset(p, 0, sizeof(*p));
  p->name = name;
  p->thread = probe_thread;
  process_start(p, NULL);
  drain();
  CHECK(!process_is_running(p));
}
/*---------------------------------------------------------------------------*/
static void
map_fixed(void *at)
{
  CHECK(mmap(at, 4096, PROT_READ | PROT_WRITE,
             MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0) == at);
}
/*---------------------------------------------------------------------------*/
static void
test_fault_os(void)
{
  char *flash_name = TEST_FLASH;
  char name[FAULT_RECORD_TASK_LEN];
  struct process *idle_process;
  struct process *list = process_list;
  struct process *current = process_current;

  map_fixed(TEST_RAM);
  map_fixed(TEST_FLASH);

  /* A process that runs: its name (where the board has it), cut to the
   * record's room.
   */
  strcpy(flash_name, "probe");
  probe(flash_name);
  CHECK(strcmp(probe_name, "probe") == 0);
  memset(flash_name, 'n', 40);
  flash_name[40] = '\0';
  probe(flash_name);
  CHECK(strlen(probe_name) == FAULT_RECORD_TASK_LEN - 1 &&
        strncmp(probe_name, flash_name, FAULT_RECORD_TASK_LEN - 1) == 0);
  /* A name outside the flash and the RAM: none. */
  probe("host");
  CHECK(probe_name[0] == '\0');

  /* Outside the processes: the main loop.  process_current is the last
   * process called (on the board in the RAM), which has returned.
   */
  idle_process = (struct process *)((uint8_t *)TEST_RAM + 0x200);
  memset(idle_process, 0, sizeof(*idle_process));
  idle_process->name = flash_name;
  idle_process->state = 1;
  process_current = idle_process;
  memset(name, 0, sizeof(name));
  fault_os_thread_name(name, sizeof(name));
  CHECK(strcmp(name, "main") == 0);
  process_current = (struct process *)((uint8_t *)TEST_RAM + 0x100);
  memset(name, 0, sizeof(name));
  fault_os_thread_name(name, sizeof(name));
  CHECK(strcmp(name, "main") == 0);
  /* A process outside the RAM, and before any process: none. */
  memset(name, 0, sizeof(name));
  process_current = &term_process;
  fault_os_thread_name(name, sizeof(name));
  CHECK(name[0] == '\0');
  process_current = current;
  process_list = NULL;
  fault_os_thread_name(name, sizeof(name));
  CHECK(name[0] == '\0');
  process_list = list;
  test_ok("fault_os: the running process's name, \"main\" outside, none outside the memory");

  /* The stack's bottom: the stack check's fill, then a byte of its
   * guard overwritten, from the check and from the idle wait.
   */
  process_current = idle_process;
  memset(test_stack, 0xcd, sizeof(test_stack));
  fault_os_stack_check();
  test_stack[FAULT_OS_STACK_GUARD] = 0;
  fault_os_stack_check();
  test_stack[FAULT_OS_STACK_GUARD - 1] = 0;
  entry_armed = true;
  if(setjmp(entry_return) == 0) {
    fault_os_stack_check();
    CHECK(false);
  }
  CHECK(entry.reason == FAULT_REASON_STACK_OVERFLOW && strcmp(entry.task, "main") == 0);
  test_stack[FAULT_OS_STACK_GUARD - 1] = 0xcd;
  test_stack[0] = 0x00;
  memset(&entry, 0, sizeof(entry));
  entry_armed = true;
  if(setjmp(entry_return) == 0) {
    platform_idle();
    CHECK(false);
  }
  CHECK(entry.reason == FAULT_REASON_STACK_OVERFLOW);
  memset(test_stack, 0xcd, sizeof(test_stack));
  process_current = current;
  CHECK(fault_boots == 1);
  test_ok("fault_os: the stack's bottom overwritten ends in the exit, from the idle wait "
          "too");
}
/*---------------------------------------------------------------------------*/
/* "nina passthrough": refused without "confirm"; with it, the messages,
 * then (after 100 ms) the request in the watchdog's words and the restart,
 * so that the next start's check finds it.  Last: the restart leaves the
 * console's process where it was.
 */
static void
test_nina_passthrough(void)
{
  static const uint32_t zero[NINA_PASSTHROUGH_BUS_MARK_WORDS];
  uint64_t start;

  CHECK(fake_usb_passthrough_line_states > 0);
  usb_type("nina passthrough\r");
  expect("nina passthrough\r\npassthrough: wrong parameter count\r\n"
         "passthrough - Restart into the NINA passthrough for esptool: passthrough "
         "confirm\r\n"
         "              (USB <-> the NINA's UART; leave it by closing the port at 300 "
         "bps,\r\n"
         "              or with RESET)\r\n" PROMPT);
  usb_type("nina passthrough now\r");
  expect("nina passthrough now\r\n"
         "Type \"nina passthrough confirm\" to restart into the NINA passthrough\r\n" PROMPT);
  CHECK(memcmp(scratch, zero, sizeof(zero)) == 0);
  restart_armed = true;
  start = time_us_64();
  if(setjmp(restart_return) == 0) {
    usb_type("nina passthrough confirm\r");
    for(;;) {
      run_idle();
    }
  }
  CHECK(time_us_64() - start >= 100000);
  expect("nina passthrough confirm\r\n"
         "Restarting into the NINA passthrough: the USB port relays to the NINA's UART "
         "(for esptool).\r\n"
         "To leave it: close the port at 300 bps, or press RESET.\r\n");
  CHECK(memcmp(scratch, zero, sizeof(zero)) != 0);
  CHECK(nina_passthrough_check());
  CHECK(memcmp(scratch, zero, sizeof(zero)) == 0);
  test_ok("nina passthrough: refused without confirm; the messages, the request after "
          "100 ms and the restart; the next start's check finds the request");
}
/*---------------------------------------------------------------------------*/
int
main(void)
{
  static struct fault_record record;

  /* Past the wrap of the TIMER's low 32 bits, on a millisecond. */
  fake_reset(UINT64_C(4294968000));

  /* The flash, erased; the record the last run left (fault_boot()'s). */
  fake_flash_init();
  record.reason = FAULT_REASON_PANIC;
  record.pc = 0x10001234u;
  record.uptime_us = 12640000u;
  strcpy(record.task, "console");
  strcpy(record.text, "test");
  fault_record_seal(&record);
  test_fault = &record;

  /* The I2C chip, on its own clock's interrupts (DMA_IRQ_1 in the NVIC). */
  sim_reset(&SIM_SCRIPT_DEFAULT, i2c_transcript, sizeof(i2c_transcript));
  sim_set_dma_irq(true);
  fake_wfi_hook = i2c_wfi_hook;

  /* os/contiki-main.c's order (without the stack check's fill, which
   * would fill the host's stack: the test's stack is filled here).
   */
  memset(test_stack, 0xcd, sizeof(test_stack));
  platform_init_stage_one();
  clock_init();
  rtimer_init();
  process_init();
  process_start(&etimer_process, NULL);
  ctimer_init();
  platform_init_stage_two();
  platform_init_stage_three();
  autostart_start(autostart_processes);
  drain();
  /* The LSM6DSOX's start, on the simulated chip, before the console's. */
  for(int i = 0; i < 1000 && !lsm6dso_contiki_ready(); i++) {
    run_idle();
  }
  CHECK(lsm6dso_contiki_ready());
  /* The tests count from a millisecond (the event timers' clock). */
  fake_time_set((time_us_64() + 999) / 1000 * 1000);

  shell_console_init(&ref_console, "ref", ref_console_out, NULL);
  cli_init(&ref_cli, PROMPT, ref_write, ref_execute, &ref_completion, &ref_console);

  test_open();
  fake_time_set(UINT64_C(4295018000));
  test_same_as_serial();
  test_commands();
  test_sleep();
  test_two_sessions();
  test_cancel();
  test_reopen();
  test_kv();
  test_i2c();
  test_imu();
  test_ntp();
  test_send();
  test_sensor();
  test_sensor_stream();
  test_ps();
  test_compat();
  test_fault_os();
  test_nina_passthrough();
  return test_done();
}
/*---------------------------------------------------------------------------*/
