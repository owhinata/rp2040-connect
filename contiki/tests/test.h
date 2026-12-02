/* SPDX-License-Identifier: Apache-2.0 */
/* The host tests' checks: a failed one ends the test with its line; each
 * test that passes prints "ok N <name>" and the last line is the count.
 * They write with dprintf(), which no test wraps (the console's test puts
 * printf() and fprintf() on the shell's consoles, as the Pico SDK's stdio).
 */

#ifndef TEST_H
#define TEST_H

#include <stdio.h>
#include <stdlib.h>

static unsigned int test_count;

#define CHECK(cond)                                                                                \
	do {                                                                                       \
		if (!(cond)) {                                                                     \
			dprintf(2, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                 \
			exit(1);                                                                   \
		}                                                                                  \
	} while (0)

static inline void test_ok(const char *name)
{
	dprintf(1, "ok %u %s\n", ++test_count, name);
}

static inline int test_done(void)
{
	dprintf(1, "%u tests passed\n", test_count);
	return 0;
}

#endif /* TEST_H */
