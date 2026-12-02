/* SPDX-License-Identifier: Apache-2.0 */
/* The RP2040's part of Contiki-NG's clock (clock.c) that the platform's idle
 * wait uses (platform.c): the wake-up of the event timers.
 *
 * Contiki-NG's clock (os/sys/clock.h) is read from the TIMER, 1 MHz and 64
 * bits, as milliseconds (CLOCK_SECOND 1000): there is no tick interrupt.
 * Instead, the clock's TIMER alarm is set at the earliest expiry of the
 * event timers right before the idle wait, and its interrupt polls the
 * event timers' process (etimer_request_poll()).
 */

#ifndef CLOCK_ARCH_H
#define CLOCK_ARCH_H

#include <stdbool.h>

/* The TIMER's alarms: the event timers' wake-up (clock.c), Contiki-NG's
 * real-time timer (rtimer-arch.c).  The Pico SDK's default alarm pool
 * (sleep_ms(), add_alarm_in_us(): stdio_usb's one-shot retry) has alarm 3
 * (PICO_TIME_DEFAULT_ALARM_POOL_HARDWARE_ALARM_NUM); alarm 2 is free.
 */
#define CLOCK_ARCH_ETIMER_ALARM 0
#define CLOCK_ARCH_RTIMER_ALARM 1

/* Sets the clock's alarm at the earliest expiry of the event timers, if
 * there is one.  Called with the interrupts disabled, right before the idle
 * wait, after the last change of the event timers.  Returns false, and
 * polls the event timers' process, when that expiry has come already: the
 * idle wait must not begin.
 */
bool clock_arch_wake_set(void);

#endif /* CLOCK_ARCH_H */
