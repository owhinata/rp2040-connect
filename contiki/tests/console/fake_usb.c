/* SPDX-License-Identifier: Apache-2.0 */
/* The fake of the Pico SDK's stdio_usb for the console's host test
 * (fake_usb.h): the terminal's DTR and input, and the output written to it.
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "pico/stdio/driver.h"
#include "pico/stdio_usb.h"

#include "fake_usb.h"
#include "test.h"

char fake_usb_output[FAKE_USB_OUTPUT_SIZE];
size_t fake_usb_output_len;

void tud_cdc_line_state_cb(uint8_t itf, bool dtr, bool rts);

/* The NINA passthrough mode's callback of the port's state
 * (common/drivers/nina/port/pico_sdk/nina_passthrough_os.c's, which does
 * nothing outside the mode), which the console's calls first: the calls
 * are counted.
 */
void nina_passthrough_os_line_state_cb(uint8_t itf, bool dtr, bool rts);

unsigned int fake_usb_passthrough_line_states;

void
nina_passthrough_os_line_state_cb(uint8_t itf, bool dtr, bool rts)
{
  (void)itf;
  (void)dtr;
  (void)rts;
  fake_usb_passthrough_line_states++;
}
/*---------------------------------------------------------------------------*/
static bool dtr;
static char input[1024];
static size_t input_len;
static size_t input_pos;
static void (*chars_callback)(void *);
static void *chars_param;

static void
out_chars(const char *buf, int len)
{
  if(!dtr) {
    return;
  }
  CHECK(fake_usb_output_len + (size_t)len < sizeof(fake_usb_output));
  memcpy(fake_usb_output + fake_usb_output_len, buf, (size_t)len);
  fake_usb_output_len += (size_t)len;
  fake_usb_output[fake_usb_output_len] = '\0';
}
/*---------------------------------------------------------------------------*/
/* At most 5 characters at a time: the console reads until none is left. */
static int
in_chars(char *buf, int len)
{
  int n = 0;

  if(!dtr) {
    return PICO_ERROR_NO_DATA;
  }
  while(n < len && n < 5 && input_pos < input_len) {
    buf[n++] = input[input_pos++];
  }
  return n > 0 ? n : PICO_ERROR_NO_DATA;
}
/*---------------------------------------------------------------------------*/
static void
set_chars_available_callback(void (*fn)(void *), void *param)
{
  chars_callback = fn;
  chars_param = param;
}
/*---------------------------------------------------------------------------*/
stdio_driver_t stdio_usb = {
  .out_chars = out_chars,
  .in_chars = in_chars,
  .set_chars_available_callback = set_chars_available_callback,
};

bool
stdio_usb_connected(void)
{
  return dtr;
}
/*---------------------------------------------------------------------------*/
void
fake_usb_dtr(bool on)
{
  dtr = on;
  tud_cdc_line_state_cb(0, on, on);
}
/*---------------------------------------------------------------------------*/
void
fake_usb_type(const char *text)
{
  size_t len = strlen(text);

  if(input_pos == input_len) {
    input_pos = 0;
    input_len = 0;
  }
  CHECK(input_len + len <= sizeof(input));
  memcpy(input + input_len, text, len);
  input_len += len;
  if(chars_callback != NULL) {
    chars_callback(chars_param);
  }
}
/*---------------------------------------------------------------------------*/
void
fake_usb_output_clear(void)
{
  fake_usb_output_len = 0;
  fake_usb_output[0] = '\0';
}
/*---------------------------------------------------------------------------*/
