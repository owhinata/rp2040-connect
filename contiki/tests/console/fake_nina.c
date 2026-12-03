/* SPDX-License-Identifier: Apache-2.0 */
/* The board's side of the NINA-W102 (contiki/lib/nina/nina_bus_contiki.h)
 * in the shell's test: a board whose SPI1 cannot be set up, so the module
 * never answers (every request fails at once with -ENODEV, as a module
 * that is not there).  The driver and Wi-Fi run as in the firmware on it:
 * the interface without a MAC address, "nina version" and "wifi status"
 * failing.  The Wi-Fi itself is tested on a simulated module in
 * contiki/tests/wifi.
 */

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "nina_bus_contiki.h"

/* The times SPI1's set-up was asked for. */
unsigned int fake_nina_initializes;

int
nina_bus_initialize(void)
{
  fake_nina_initializes++;
  return -ENODEV;
}
/*---------------------------------------------------------------------------*/
int
nina_bus_pin_configure(enum nina_bus_pin pin, enum nina_bus_pin_mode mode)
{
  (void)pin;
  (void)mode;
  return -ENODEV;
}
/*---------------------------------------------------------------------------*/
int
nina_bus_pin_set(enum nina_bus_pin pin, int value)
{
  (void)pin;
  (void)value;
  return -ENODEV;
}
/*---------------------------------------------------------------------------*/
int
nina_bus_pin_get(enum nina_bus_pin pin)
{
  (void)pin;
  return -ENODEV;
}
/*---------------------------------------------------------------------------*/
int
nina_bus_select(void)
{
  return -ENODEV;
}
/*---------------------------------------------------------------------------*/
void
nina_bus_deselect(void)
{
}
/*---------------------------------------------------------------------------*/
int
nina_bus_transceive(const uint8_t *tx, uint8_t *rx, size_t len)
{
  (void)tx;
  (void)rx;
  (void)len;
  return -ENODEV;
}
/*---------------------------------------------------------------------------*/
int
nina_bus_transceive_start(const uint8_t *tx, uint8_t *rx, size_t len)
{
  (void)tx;
  (void)rx;
  (void)len;
  return -ENODEV;
}
/*---------------------------------------------------------------------------*/
bool
nina_bus_transceive_done(void)
{
  return true;
}
/*---------------------------------------------------------------------------*/
int
nina_bus_transceive_end(void)
{
  return -ENODEV;
}
/*---------------------------------------------------------------------------*/
int
nina_bus_ready_irq_start(void)
{
  return -ENODEV;
}
/*---------------------------------------------------------------------------*/
void
nina_bus_ready_irq_arm(int desired)
{
  (void)desired;
}
/*---------------------------------------------------------------------------*/
void
nina_bus_ready_irq_disarm(void)
{
}
/*---------------------------------------------------------------------------*/
int
nina_bus_event_irq_start(void)
{
  return -ENODEV;
}
/*---------------------------------------------------------------------------*/
