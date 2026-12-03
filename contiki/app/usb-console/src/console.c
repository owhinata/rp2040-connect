/* SPDX-License-Identifier: Apache-2.0 */
/* The shell on the USB CDC ACM port (console.h): Contiki-NG's process
 * "console", the application's only process (AUTOSTART_PROCESSES).  It
 * behaves as the other builds' serial session
 * (common/compat/shell_engine/shell_serial.c with the console transport of
 * the builds on the Pico SDK, common/compat/port/pico_sdk/
 * shell_serial_os_impl.h).
 *
 * The Pico SDK's stdio_usb runs TinyUSB in an interrupt of its own and
 * calls back from there: when characters have arrived (the driver's
 * set_chars_available_callback()) and when the terminal opens or closes the
 * port (TinyUSB's tud_cdc_line_state_cb(), DTR).  Both only poll the
 * process, which reads the characters and the port's state itself.  When a
 * terminal opens the port, the process waits CONSOLE_OPEN_DELAY_MS (a
 * host's tty echoes what it receives until the program that opened it has
 * set it to raw mode, as the other builds' serial session waits for it),
 * then writes "\r\n", the record of the fatal error that ended the last
 * run (the first time only, as the other builds' banner,
 * common/app/port/pico_sdk/usb_console.c), the prompt and the line typed
 * so far.  The characters
 * go to the session (shell_session.h), which runs the lines and their
 * commands in this process.  The output goes to stdio_usb, which drops it
 * while no terminal has the port open and waits up to 500 ms for one that
 * has stopped reading (PICO_STDIO_USB_STDOUT_TIMEOUT_US).
 *
 * At the start the process finds the key-value area's bounds in the linker
 * script (common/compat/port/flash_kv_os.h: flash_kv_os_initialize(), no
 * flash access; until they are found right, the store neither erases nor
 * programs the flash), starts I2C0 (contiki/lib/i2c-dw: the DMA
 * interrupt's handler, reset, pins, the controller's registers, its
 * interrupt; no transfer; a failure leaves it not ready, as in the other
 * builds' start, common/app/port/pico_sdk/usb_console.c), starts the
 * LSM6DSOX (contiki/lib/lsm6dso: "Initialize device lsm6dsox@6a" and
 * "chip id 0x6c" in the RAM log, the chip's reset and the board's settings
 * over I2C0; the process waits for it, about a millisecond; a failure is
 * logged and leaves the device not ready), starts the network
 * (contiki/lib/wifi: the event process, the NINA's interface and the
 * middle executor's task that starts the module, 760 ms, without waiting
 * for it), the stored Wi-Fi credentials (the settings and NVS: the
 * "fs_nvs" lines of "dmesg") and the "wifi" command's event callback, as
 * the other builds' start does in this order
 * (common/app/port/pico_sdk/usb_console.c), the Telnet shell (contiki/lib/
 * telnet: its process and the middle executor's task, which opens the
 * listening socket on port 23 when the NINA has started; a failure is
 * logged and the start goes on), starts the IMU acquisition's task
 * (contiki/lib/imu, which waits for "imu start"), its MQTT sender's
 * (contiki/lib/mqtt, which waits for the acquisition's start), the sensor
 * stream's (contiki/lib/sensor) and the process of the iperf3 server of
 * "zperf tcp download" (contiki/lib/zperf, which waits for its start), as
 * the other builds' app_threads_start() starts their threads, runs the
 * application's start (common/app/app_main.h: app_main(), which writes its
 * first line to the RAM log, mounts the key-value store, sets the
 * calibration's lookup, asks for the Wi-Fi events of the time
 * synchronization and starts the automatic Wi-Fi connection, as the other
 * builds' thread "main" does), then starts the time synchronization's task
 * (contiki/lib/time-sync, which waits for a Wi-Fi connection: the events
 * come from the process "net_mgmt", which runs only after this process
 * returns, so none is missed).
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#include "pico/stdio/driver.h"
#include "pico/stdio_usb.h"

#include "contiki.h"

#include <zephyr/net/wifi_credentials.h>

#include "app_log.h"
#include "app_main.h"
#include "console.h"
#include "fault.h"
#include "flash_kv_os.h"
#include "i2c_dw_contiki.h"
#include "imu_contiki.h"
#include "imu_raw_mqtt_contiki.h"
#include "lsm6dso_contiki.h"
#include "sensor_contiki.h"
#include "shell_console.h"
#include "shell_session.h"
#include "shell_stdio.h"
#include "shell_telnet.h"
#include "time_sync_contiki.h"
#include "wifi_contiki.h"
#include "zperf_contiki.h"

/* SHELL_SERIAL_POLL_MS of common/compat/include/shell_serial.h, the other
 * builds' delay from the terminal's open to the prompt.
 */
#define CONSOLE_OPEN_DELAY_MS 50

/* TinyUSB's callback (class/cdc/cdc_device.h, weak there), which stdio_usb
 * leaves to the application.
 */
void tud_cdc_line_state_cb(uint8_t itf, bool dtr, bool rts);

/* The NINA passthrough mode's callback (common/drivers/nina/port/pico_sdk/
 * nina_passthrough_os.c's tud_cdc_line_state_cb(), compiled under this name
 * by contiki/lib/nina/nina.cmake), which does nothing outside the mode.
 */
void nina_passthrough_os_line_state_cb(uint8_t itf, bool dtr, bool rts);

/* "wifi"'s start (contiki/lib/wifi/shell/wifi_shell.c): its event
 * callback.
 */
int wifi_shell_init(void);

LOG_MODULE_DECLARE(usb_console, LOG_LEVEL_INF);

PROCESS(console_process, "console");
AUTOSTART_PROCESSES(&console_process);

static struct shell_session session;
static struct lsm6dso_start sensor_start;

static void
usb_out(struct shell_console *con, const char *buf, size_t len)
{
  (void)con;
  stdio_usb.out_chars(buf, (int)len);
}
/*---------------------------------------------------------------------------*/
/* The record of the fatal error that ended the last run, once, at the first
 * connection of the terminal after the start ("fault" shows it again, and
 * the RAM log has it, "dmesg").
 */
static void
console_banner(void)
{
  static bool shown;

  if(shown || fault_last() == NULL) {
    return;
  }
  shown = true;
  printf("*** The last run ended with a fatal error (\"fault\" shows it again):\n");
  fault_record_print(fault_last());
}
/*---------------------------------------------------------------------------*/
static void
console_chars_available(void *param)
{
  (void)param;
  process_poll(&console_process);
}
/*---------------------------------------------------------------------------*/
/* In the passthrough mode the kernel has not started (the process is not
 * running): the poll does nothing.
 */
void
tud_cdc_line_state_cb(uint8_t itf, bool dtr, bool rts)
{
  nina_passthrough_os_line_state_cb(itf, dtr, rts);
  process_poll(&console_process);
}
/*---------------------------------------------------------------------------*/
PROCESS_THREAD(console_process, ev, data)
{
  static struct etimer timer;
  static bool connected;
  static bool again;
  static int n;

  (void)data;

  PROCESS_BEGIN();

  shell_session_init(&session, "usb", CONSOLE_PROMPT, usb_out, NULL);
  shell_console_set_default(&session.console);
  shell_stdio_init(&stdio_usb);
  stdio_usb.set_chars_available_callback(console_chars_available, NULL);

  (void)flash_kv_os_initialize();
  n = i2c_dw_i2c0_initialize();
  if(n != 0) {
    LOG_ERR("Could not set up I2C0: %d", n);
  }
  PROCESS_PT_SPAWN(&sensor_start.pt, lsm6dso_contiki_initialize(&sensor_start));
  sensor_contiki_init();
  n = nina_net_initialize();
  if(n) {
    LOG_ERR("Could not set up the NINA's network interface: %d", n);
  }
  (void)wifi_credentials_init();
  (void)wifi_shell_init();
  if(shell_telnet_init(CONSOLE_PROMPT) != 0) {
    LOG_ERR("Could not start the Telnet shell");
  }
  if(imu_stream_task_start() != 0) {
    LOG_ERR("Could not start the IMU acquisition");
  }
  if(imu_raw_mqtt_task_start() != 0) {
    LOG_ERR("Could not start the IMU's MQTT transport");
  }
  if(sensor_shell_stream_start() != 0) {
    LOG_ERR("Could not start the sensor stream's task");
  }
  zperf_server_process_start();
  app_main();
  if(time_sync_task_start() != 0) {
    LOG_ERR("Could not start the time synchronization");
  }

  for(;;) {
    /* Before the first wait too: a terminal that opened the port
     * during the start above has had its poll taken there.  Again
     * after any input and after the open delay, for the same reason:
     * a terminal that opened or closed the port while a command ran
     * or during the delay.
     */
    do {
      again = false;
      if(stdio_usb_connected() != connected) {
        connected = !connected;
        if(connected) {
          etimer_set(&timer,
                     CONSOLE_OPEN_DELAY_MS * CLOCK_SECOND / 1000);
          PROCESS_WAIT_EVENT_UNTIL(etimer_expired(&timer));
          again = true;
          shell_console_write(&session.console, "\r\n", 2);
          console_banner();
          shell_session_prompt(&session);
        }
      }
      while((n = stdio_usb.in_chars(shell_session_buf(&session),
                                    SHELL_SESSION_READ_SIZE)) > 0) {
        shell_session_received(&session, (size_t)n);
        PROCESS_PT_SPAWN(&session.pt, shell_session_input(&session));
        again = true;
      }
    } while(again);
    PROCESS_WAIT_EVENT_UNTIL(ev == PROCESS_EVENT_POLL);
  }

  PROCESS_END();
}
/*---------------------------------------------------------------------------*/
