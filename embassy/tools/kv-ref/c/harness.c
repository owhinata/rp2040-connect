/* SPDX-License-Identifier: MIT */
/* The C reference of the differential tests of crates/kv: the RTOS builds'
 * key-value store (common/services/kv: kv_store.c,
 * port/generic/kv_store_wipe.c) on the copies of Zephyr's settings and NVS
 * (common/compat/subsys) and the flash device of the area
 * (common/compat/zephyr_flash_kv.c, included here so that a reboot can
 * clear its statics), as common/tests/run.sh builds them for kv_settings,
 * on a fake flash in this file, called from Rust (tools/kv-ref/src).
 *
 * The fake flash: 8 KiB of RAM for flash offsets 0xffe000-0xffffff with
 * the flash's rules (a page program ANDs, an erase sets a sector to 0xff);
 * a request outside the area or not aligned aborts.  Every program and
 * erase counts as an operation; at the operation `fail_at` it fails with
 * `fail_errno` and changes nothing, at `cut_at` the power is lost: a
 * program ANDs the page's first half, an erase erases the sector's first
 * half (as common/tests/kv_flash_fake.c), and the call in progress is left
 * with longjmp() (the fake kernel's mutexes only count, so a lost lock is
 * harmless).  Reads are counted apart: the read `read_fail_at` fails with
 * -EIO and fills nothing.  Every read, program and erase is folded into a trace hash
 * (FNV-1a over the kind, offset, length and, for a program, the page),
 * which the Rust fake computes alike.
 *
 * A reboot clears the statics that a real start leaves zero: the area's
 * check (zephyr_flash_kv.c), settings_subsys_initialized, the settings'
 * sources and destination.
 *
 * The return codes are converted from the host's errno numbers to newlib's
 * (the RP2040 builds'), which crates/kv uses.
 */

#include <assert.h>
#include <errno.h>
#include <setjmp.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/types.h>

#include <zephyr/settings/settings.h>

#include "kv_store.h"
#include "settings_priv.h"

/* The flash device and map of the area, with its statics. */
#include "zephyr_flash_kv.c"

extern bool settings_subsys_initialized;

#define KVREF_CUT 0x7fff0001L

/* The log ----------------------------------------------------------------*/

static char log_buf[1 << 16];
static size_t log_len;

void app_log_vprintf(int level, const char *module, const char *func, const char *fmt,
		     va_list ap)
{
	static const char *const names[] = {"", "err", "wrn", "inf", "dbg"};
	size_t room = sizeof(log_buf) - log_len;
	int n;

	(void)func;
	n = snprintf(log_buf + log_len, room, "<%s> %s: ", names[level], module);
	assert(n >= 0 && (size_t)n < room);
	log_len += (size_t)n;
	room -= (size_t)n;
	n = vsnprintf(log_buf + log_len, room, fmt, ap);
	assert(n >= 0 && (size_t)n < room);
	log_len += (size_t)n;
	room -= (size_t)n;
	assert(room > 1);
	log_buf[log_len++] = '\n';
	log_buf[log_len] = '\0';
}

void app_log_printf(int level, const char *module, const char *func, const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	app_log_vprintf(level, module, func, fmt, ap);
	va_end(ap);
}

bool app_log_ratelimit_pass(uint32_t *last_ms, uint32_t *skipped, uint32_t rate_ms,
			    uint32_t *skipped_out)
{
	(void)last_ms;
	(void)skipped;
	(void)rate_ms;
	*skipped_out = 0;
	return true;
}

/* The fake flash ---------------------------------------------------------*/

static uint8_t flash[FLASH_KV_SIZE];
static bool ready = true;
static unsigned long ops, cut_at, fail_at;
static unsigned long reads, read_fail_at;
static int fail_errno = -EIO;
static uint64_t trace_hash;
static unsigned long trace_count;
static jmp_buf cut_jb;
static bool armed;

static void trace_bytes(const void *p, size_t n)
{
	const uint8_t *b = p;

	for (size_t i = 0; i < n; i++) {
		trace_hash ^= b[i];
		trace_hash *= 0x100000001b3ull;
	}
}

static void trace_op(uint8_t kind, uint32_t offset, uint32_t len, const uint8_t *page)
{
	uint8_t rec[9] = {kind,
			  (uint8_t)offset, (uint8_t)(offset >> 8), (uint8_t)(offset >> 16),
			  (uint8_t)(offset >> 24),
			  (uint8_t)len, (uint8_t)(len >> 8), (uint8_t)(len >> 16),
			  (uint8_t)(len >> 24)};

	trace_bytes(rec, sizeof(rec));
	if (page) {
		trace_bytes(page, FLASH_KV_PAGE_SIZE);
	}
	trace_count++;
}

bool flash_kv_os_ready(void)
{
	return ready;
}

int flash_kv_os_read(uint32_t offset, void *buf, uint32_t len)
{
	assert(flash_kv_range_ok(offset, len, FLASH_KV_OFFSET, FLASH_KV_END, 1));
	trace_op('r', offset, len, NULL);
	reads++;
	if (reads == read_fail_at) {
		return -EIO;
	}
	memcpy(buf, &flash[offset - FLASH_KV_OFFSET], len);
	return 0;
}

static void cut(void)
{
	assert(armed);
	longjmp(cut_jb, 1);
}

int flash_kv_os_program(uint32_t page_offset, const uint8_t page[FLASH_KV_PAGE_SIZE])
{
	uint8_t *p = &flash[page_offset - FLASH_KV_OFFSET];
	bool is_cut;

	assert(flash_kv_range_ok(page_offset, FLASH_KV_PAGE_SIZE, FLASH_KV_OFFSET, FLASH_KV_END,
				 FLASH_KV_PAGE_SIZE));
	trace_op('p', page_offset, FLASH_KV_PAGE_SIZE, page);
	ops++;
	if (ops == fail_at) {
		return fail_errno;
	}
	is_cut = ops == cut_at;
	for (uint32_t i = 0; i < (is_cut ? FLASH_KV_PAGE_SIZE / 2 : FLASH_KV_PAGE_SIZE); i++) {
		p[i] &= page[i];
	}
	if (is_cut) {
		cut();
	}
	return 0;
}

int flash_kv_os_erase(uint32_t sector_offset)
{
	uint8_t *p = &flash[sector_offset - FLASH_KV_OFFSET];
	bool is_cut;

	assert(flash_kv_range_ok(sector_offset, FLASH_KV_SECTOR_SIZE, FLASH_KV_OFFSET,
				 FLASH_KV_END, FLASH_KV_SECTOR_SIZE));
	trace_op('e', sector_offset, FLASH_KV_SECTOR_SIZE, NULL);
	ops++;
	if (ops == fail_at) {
		return fail_errno;
	}
	is_cut = ops == cut_at;
	memset(p, 0xff, is_cut ? FLASH_KV_SECTOR_SIZE / 2 : FLASH_KV_SECTOR_SIZE);
	if (is_cut) {
		cut();
	}
	return 0;
}

/* Return codes -----------------------------------------------------------*/

/* The host's errno numbers as newlib's. */
static long to_newlib(long rc)
{
	static const struct {
		int host, newlib;
	} map[] = {
		{ENOENT, 2},   {EIO, 5},       {ENXIO, 6},         {ENOMEM, 12},
		{EACCES, 13},  {EFAULT, 14},   {ENODEV, 19},       {EINVAL, 22},
		{ENOSPC, 28},  {ESPIPE, 29},   {EDOM, 33},         {EDEADLK, 45},
		{ENODATA, 61}, {ENAMETOOLONG, 91}, {ENOBUFS, 105}, {EILSEQ, 138},
	};

	if (rc >= 0) {
		return rc;
	}
	for (size_t i = 0; i < sizeof(map) / sizeof(map[0]); i++) {
		if (-rc == map[i].host) {
			return -map[i].newlib;
		}
	}
	/* Unknown: far outside, so that the test sees it. */
	return rc - 100000;
}

/* Run EXPR with the power cut armed: its result, or KVREF_CUT. */
#define GUARDED(expr)                                                                              \
	do {                                                                                       \
		if (setjmp(cut_jb)) {                                                              \
			armed = false;                                                             \
			return KVREF_CUT;                                                          \
		}                                                                                  \
		armed = true;                                                                      \
		long r_ = (long)(expr);                                                            \
		armed = false;                                                                     \
		return to_newlib(r_);                                                              \
	} while (0)

/* The calls from Rust ----------------------------------------------------*/

void kvref_load(const uint8_t image[FLASH_KV_SIZE])
{
	memcpy(flash, image, FLASH_KV_SIZE);
}

void kvref_image(uint8_t image[FLASH_KV_SIZE])
{
	memcpy(image, flash, FLASH_KV_SIZE);
}

void kvref_reboot(void)
{
	kv_checked = false;
	kv_layout = FLASH_KV_LAYOUT_NVS;
	settings_subsys_initialized = false;
	settings_save_dst = NULL;
	sys_slist_init(&settings_load_srcs);
}

void kvref_set_ready(bool r)
{
	ready = r;
}

void kvref_arm(unsigned long cut, unsigned long fail, int fail_rc)
{
	cut_at = cut;
	fail_at = fail;
	fail_errno = fail_rc;
}

void kvref_arm_read(unsigned long fail)
{
	read_fail_at = fail;
}

unsigned long kvref_reads(void)
{
	return reads;
}

unsigned long kvref_ops(void)
{
	return ops;
}

void kvref_trace(uint64_t *hash, unsigned long *count)
{
	*hash = trace_hash;
	*count = trace_count;
}

void kvref_reset_counters(void)
{
	ops = 0;
	reads = 0;
	trace_hash = 0xcbf29ce484222325ull;
	trace_count = 0;
}

/* The log since the last call, NUL-terminated. */
const char *kvref_log(void)
{
	static char out[sizeof(log_buf)];

	memcpy(out, log_buf, log_len + 1);
	log_len = 0;
	log_buf[0] = '\0';
	return out;
}

long kvref_init(void)
{
	GUARDED(kv_store_init());
}

long kvref_set(const char *key, const uint8_t *value, size_t len)
{
	GUARDED(kv_store_set(key, len ? value : NULL, len));
}

long kvref_get(const char *key, uint8_t *buf, size_t cap)
{
	GUARDED(kv_store_get(key, cap ? buf : NULL, cap));
}

long kvref_delete(const char *key)
{
	GUARDED(kv_store_delete(key));
}

long kvref_wipe(void)
{
	GUARDED(kv_store_wipe());
}

bool kvref_key_allowed(const char *key)
{
	return kv_store_key_allowed(key);
}

long kvref_settings_init(void)
{
	GUARDED(settings_subsys_init());
}

long kvref_save_one(const char *name, const uint8_t *value, size_t len)
{
	GUARDED(settings_save_one(name, len ? value : NULL, len));
}

long kvref_settings_delete(const char *name)
{
	GUARDED(settings_delete(name));
}

long kvref_load_one(const char *name, uint8_t *buf, size_t cap)
{
	GUARDED(settings_load_one(name, buf, cap));
}

long kvref_get_val_len(const char *name)
{
	GUARDED(settings_get_val_len(name));
}

long kvref_layout(void)
{
	enum flash_kv_layout_e l;
	int rc = flash_kv_layout(&l);

	return rc ? to_newlib(rc) : (long)l;
}

/* settings_load_subtree_direct() with a callback that records each call as
 * a line "key=<key or (null)> len=<len> rc=<read rc> data=<hex>": it reads
 * at most read_cap bytes, and returns 1 (stop) at the stop-th call (0:
 * never).
 */
struct load_rec {
	char *out;
	size_t out_cap, out_len;
	size_t read_cap;
	unsigned stop, calls;
};

static int load_rec_cb(const char *key, size_t len, settings_read_cb read_cb, void *cb_arg,
		       void *param)
{
	struct load_rec *r = param;
	uint8_t buf[4096];
	ssize_t rc;
	int n;

	assert(r->read_cap <= sizeof(buf));
	rc = read_cb(cb_arg, buf, r->read_cap);
	n = snprintf(r->out + r->out_len, r->out_cap - r->out_len, "key=%s len=%zu rc=%ld data=",
		     key ? key : "(null)", len, to_newlib(rc));
	assert(n >= 0 && (size_t)n < r->out_cap - r->out_len);
	r->out_len += (size_t)n;
	for (ssize_t i = 0; i < rc; i++) {
		n = snprintf(r->out + r->out_len, r->out_cap - r->out_len, "%02x", buf[i]);
		assert(n == 2);
		r->out_len += 2;
	}
	assert(r->out_len + 1 < r->out_cap);
	r->out[r->out_len++] = '\n';
	r->out[r->out_len] = '\0';
	r->calls++;
	return r->stop && r->calls == r->stop;
}

long kvref_load_subtree_direct(const char *subtree, size_t read_cap, unsigned stop, char *out,
			       size_t out_cap)
{
	struct load_rec r = {
		.out = out, .out_cap = out_cap, .read_cap = read_cap, .stop = stop,
	};

	out[0] = '\0';
	GUARDED(settings_load_subtree_direct(subtree, load_rec_cb, &r));
}
