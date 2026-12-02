/* SPDX-License-Identifier: Apache-2.0 */
/* A fake of the Pico SDK's pico/platform.h for the host tests: the
 * exception number is fake_exception (0 in a thread, the fake's interrupts
 * set it while they run: fake_pico.c), and panic() ends the test.
 */

#ifndef FAKE_PICO_PLATFORM_H
#define FAKE_PICO_PLATFORM_H

extern unsigned int fake_exception;

static inline unsigned int __get_current_exception(void)
{
	return fake_exception;
}

void panic(const char *fmt, ...) __attribute__((noreturn, format(printf, 1, 2)));

#endif /* FAKE_PICO_PLATFORM_H */
