/* SPDX-License-Identifier: MIT */
/* Fatal errors: the common exit, its own entries and the record (fault.h).
 * The OS's entries and the running thread's name are the OS's fault_os.c.
 */

#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "pico.h"
#include "hardware/structs/psm.h"
#include "hardware/structs/watchdog.h"
#include "hardware/sync.h"
#include "hardware/watchdog.h"
#include "app_log.h"
#include "fault.h"
#include "rp2040_timer_us.h"

LOG_MODULE_REGISTER(fault);

/* Left alone by the start-up code (crt0 only copies .data and zeroes .bss),
 * so it survives the watchdog's restart.  Power-on leaves random contents,
 * which fail the record's check.
 */
static struct fault_record __uninitialized_ram(fault_ram);

/* This start's copy of the record the last run left. */
static struct fault_record last;
static bool last_valid;

/* Set by the first entry; a fatal error inside the exit only restarts. */
static volatile bool exiting;

/* The time the exit has before the watchdog restarts the board anyway: a
 * fatal error inside the exit, which on the Cortex-M0+ locks the core up
 * when it happens in the HardFault handler, still restarts the board.
 * Plain numbers, without the Pico SDK's "u", for isr_hardfault()'s
 * assembly; checked against the SDK's below.
 */
#define FAULT_WATCHDOG_US              100000
/* The watchdog's LOAD for it (the RP2040's counter goes down by 2 each
 * microsecond: erratum RP2040-E1).
 */
#define FAULT_WATCHDOG_LOAD            200000
/* PSM WDSEL: the watchdog resets everything but the oscillators, as the
 * Pico SDK's watchdog_reboot() sets it.
 */
#define FAULT_PSM_WDSEL_ADDR           0x40010008
#define FAULT_PSM_WDSEL_VALUE          0x0001fffc
/* WATCHDOG, its CTRL (ENABLE, not paused by the debugger) and the offsets
 * of LOAD and SCRATCH4 (0: the boot ROM boots normally).
 */
#define FAULT_WATCHDOG_BASE            0x40058000
#define FAULT_WATCHDOG_CTRL_ENABLE     0x40000000
#define FAULT_WATCHDOG_LOAD_OFFSET     0x04
#define FAULT_WATCHDOG_SCRATCH4_OFFSET 0x1c

_Static_assert(FAULT_WATCHDOG_LOAD == FAULT_WATCHDOG_US * 2 &&
		       FAULT_WATCHDOG_LOAD <= WATCHDOG_LOAD_BITS,
	       "FAULT_WATCHDOG_LOAD");
_Static_assert(FAULT_PSM_WDSEL_ADDR == PSM_BASE + PSM_WDSEL_OFFSET &&
		       FAULT_PSM_WDSEL_VALUE ==
			       (PSM_WDSEL_BITS & ~(PSM_WDSEL_ROSC_BITS | PSM_WDSEL_XOSC_BITS)),
	       "FAULT_PSM_WDSEL");
_Static_assert(FAULT_WATCHDOG_BASE == WATCHDOG_BASE &&
		       FAULT_WATCHDOG_CTRL_ENABLE == WATCHDOG_CTRL_ENABLE_BITS &&
		       FAULT_WATCHDOG_LOAD_OFFSET == WATCHDOG_LOAD_OFFSET &&
		       FAULT_WATCHDOG_SCRATCH4_OFFSET == WATCHDOG_SCRATCH4_OFFSET,
	       "FAULT_WATCHDOG");

#define FAULT_STR_(x) #x
#define FAULT_STR(x)  FAULT_STR_(x)

static uint32_t current_exception(void)
{
	uint32_t ipsr;

	__asm volatile("mrs %0, ipsr" : "=r"(ipsr));
	return ipsr & FAULT_RECORD_EXCEPTION_MASK;
}

static uint32_t current_sp(void)
{
	uint32_t sp;

	__asm volatile("mov %0, sp" : "=r"(sp));
	return sp;
}

static const char *base_name(const char *path)
{
	const char *slash = path != NULL ? strrchr(path, '/') : NULL;

	if (path == NULL) {
		return "?";
	}
	return slash != NULL ? slash + 1 : path;
}

static void __attribute__((noreturn)) restart(void)
{
	/* Immediately (no delay): the watchdog resets everything but the
	 * oscillators (watchdog.c), as "reboot" does after its delay.
	 */
	watchdog_reboot(0, 0, 0);
	for (;;) {
		__asm volatile("wfi");
	}
}

/* Arms the watchdog to restart the board FAULT_WATCHDOG_US from now, as
 * isr_hardfault() does: the exit's restart is then certain even if the
 * exit itself fails.
 */
static void watchdog_arm(void)
{
	psm_hw->wdsel = FAULT_PSM_WDSEL_VALUE;
	watchdog_hw->scratch[4] = 0;
	watchdog_hw->load = FAULT_WATCHDOG_LOAD;
	watchdog_hw->ctrl = FAULT_WATCHDOG_CTRL_ENABLE;
}

/* The common exit (fault.h) ---------------------------------------------*/

struct fault_record *fault_begin(uint32_t reason, uint32_t pc)
{
	struct fault_record *r = &fault_ram;

	(void)save_and_disable_interrupts();
	watchdog_arm();
	if (exiting) {
		return NULL;
	}
	exiting = true;

	memset(r, 0, sizeof(*r));
	r->reason = reason;
	r->exception = current_exception();
	r->pc = pc & ~1u; /* a return address has the Thumb bit */
	r->sp = current_sp();
	return r;
}

void fault_finish(struct fault_record *r)
{
	uint32_t s[FAULT_SCRATCH_WORDS];

	if (r == NULL) {
		restart();
	}
	if (r->task[0] == '\0') {
		fault_os_thread_name(r->task, sizeof(r->task));
	}
	r->uptime_us = rp2040_timer_us();
	fault_record_seal(r);

	fault_record_to_scratch(r, s);
	for (int i = 0; i < FAULT_SCRATCH_WORDS; i++) {
		watchdog_hw->scratch[i] = s[i];
	}
	restart();
}

/* Its own entries --------------------------------------------------------*/

/* The Pico SDK's panic() (pico/platform/panic.h).  PICO_PANIC_FUNCTION is
 * defined empty (compat.cmake), which leaves the SDK's own panic() out
 * (pico_platform_panic/panic.c) and its weak stand-in
 * (custom_panic_function.S) for this one.  panic_unsupported(),
 * hard_assertion_failure() and, on FreeRTOS, a task function that returns
 * (the port's prvTaskExitError()) call it; the SDK's malloc() does not when
 * out of memory (PICO_MALLOC_PANIC=0, the application's
 * usb-console.cmake).
 */
void __attribute__((noreturn)) panic(const char *fmt, ...)
{
	struct fault_record *r =
		fault_begin(FAULT_REASON_PANIC, (uint32_t)__builtin_return_address(0));

	if (r != NULL && fmt != NULL) {
		va_list args;

		va_start(args, fmt);
		vsnprintf(r->text, sizeof(r->text), fmt, args);
		va_end(args);
	}
	fault_finish(r);
}

/* The OS's assertion (FreeRTOS: configASSERT(); ThreadX: Z_TX_ASSERT()). */
void app_assert_failed(const char *file, int line)
{
	struct fault_record *r =
		fault_begin(FAULT_REASON_ASSERT, (uint32_t)__builtin_return_address(0));

	if (r != NULL) {
		snprintf(r->text, sizeof(r->text), "%s:%d", base_name(file), line);
	}
	fault_finish(r);
}

/* newlib's assert() (the SDK's weak one prints and calls _exit()).  Release
 * builds (NDEBUG) leave assert() out; the SDK's code may still call this.
 */
void __assert_func(const char *file, int line, const char *func, const char *expr)
{
	struct fault_record *r =
		fault_begin(FAULT_REASON_ASSERT, (uint32_t)__builtin_return_address(0));

	(void)func;
	if (r != NULL) {
		snprintf(r->text, sizeof(r->text), "%s:%d: %s", base_name(file), line,
			 expr != NULL ? expr : "");
	}
	fault_finish(r);
}

/* exit() and abort() (the SDK's weak one waits at a breakpoint). */
void __attribute__((noreturn)) _exit(int status)
{
	struct fault_record *r =
		fault_begin(FAULT_REASON_EXIT, (uint32_t)__builtin_return_address(0));

	if (r != NULL) {
		snprintf(r->text, sizeof(r->text), "status %d", status);
	}
	fault_finish(r);
}

/* Called by isr_hardfault() with the stack that holds the exception frame
 * and EXC_RETURN.
 */
static void __attribute__((used, noreturn)) hardfault(const uint32_t *frame, uint32_t exc_return)
{
	struct fault_record *r = fault_begin(FAULT_REASON_HARDFAULT, 0);

	/* The frame is read only inside the RAM (fault_record.h). */
	if (r != NULL) {
		fault_record_set_frame(r, (uintptr_t)frame, exc_return, FAULT_RAM_START,
				       FAULT_RAM_END);
	}
	fault_finish(r);
}

/* The HardFault exception (crt0's weak isr_hardfault waits at a
 * breakpoint): without using the stack, masks the interrupts and arms the
 * watchdog (watchdog_arm(): PSM WDSEL, SCRATCH4, LOAD, CTRL); picks the
 * stack the processor saved the frame on, from bit 2 of EXC_RETURN in LR;
 * and continues in hardfault() on the main stack.
 */
/* clang-format off */
void __attribute__((naked, noreturn)) isr_hardfault(void)
{
	__asm volatile("cpsid i\n\t"
		       "ldr r2, =" FAULT_STR(FAULT_PSM_WDSEL_ADDR) "\n\t"
		       "ldr r3, =" FAULT_STR(FAULT_PSM_WDSEL_VALUE) "\n\t"
		       "str r3, [r2]\n\t"
		       "ldr r2, =" FAULT_STR(FAULT_WATCHDOG_BASE) "\n\t"
		       "movs r3, #0\n\t"
		       "str r3, [r2, #" FAULT_STR(FAULT_WATCHDOG_SCRATCH4_OFFSET) "]\n\t"
		       "ldr r3, =" FAULT_STR(FAULT_WATCHDOG_LOAD) "\n\t"
		       "str r3, [r2, #" FAULT_STR(FAULT_WATCHDOG_LOAD_OFFSET) "]\n\t"
		       "ldr r3, =" FAULT_STR(FAULT_WATCHDOG_CTRL_ENABLE) "\n\t"
		       "str r3, [r2]\n\t"
		       "movs r0, #4\n\t"
		       "mov r1, lr\n\t"
		       "tst r0, r1\n\t"
		       "beq 1f\n\t"
		       "mrs r0, psp\n\t"
		       "b 2f\n"
		       "1:\n\t"
		       "mrs r0, msp\n"
		       "2:\n\t"
		       "ldr r2, =hardfault\n\t"
		       "bx r2\n\t"
		       ".ltorg");
}
/* clang-format on */

/* The record ----------------------------------------------------------------*/

/* The record of the last run into the RAM log, once, at the start (the
 * Zephyr and NuttX builds write their report there when the error happens;
 * this build cannot, see fault.h): <err> lines of the module "fault" with
 * this start's time, the record's lines as "fault" prints them.
 */
static void fault_log(void)
{
	char line[128];

	if (!last_valid) {
		return;
	}
	LOG_ERR("The last run ended with a fatal error:");
	for (unsigned int i = 0; fault_record_line(&last, i, line, sizeof(line)) > 0; i++) {
		LOG_ERR("%s", line);
	}
}

void fault_boot(void)
{
	uint32_t s[FAULT_SCRATCH_WORDS];

	for (int i = 0; i < FAULT_SCRATCH_WORDS; i++) {
		s[i] = watchdog_hw->scratch[i];
	}
	last_valid = fault_record_take(&fault_ram, s, &last);
	memset(&fault_ram, 0, sizeof(fault_ram));
	for (int i = 0; i < FAULT_SCRATCH_WORDS; i++) {
		watchdog_hw->scratch[i] = 0;
	}
	fault_log();
}

const struct fault_record *fault_last(void)
{
	return last_valid ? &last : NULL;
}
