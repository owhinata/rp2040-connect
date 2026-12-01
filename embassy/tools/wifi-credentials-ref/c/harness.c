/* SPDX-License-Identifier: MIT */
/* The C reference of the differential tests of crates/wifi-credentials:
 * the RTOS builds' stored Wi-Fi credentials (common/compat:
 * wifi_credentials.c, wifi_credentials_backend_settings.c) and Zephyr's
 * Wi-Fi helpers (zephyr_wifi_utils.c) on the copies of Zephyr's settings
 * and NVS (common/compat/subsys) and the flash device of the key-value
 * area (common/compat/zephyr_flash_kv.c), on a fake flash in this file.
 *
 * It is built as a 32-bit program with short enums, so that the entry
 * (struct wifi_credentials_personal, stored as it is in memory) has the
 * RP2040's layout; the checks below fail the build otherwise.
 *
 * One run is one start of the board: it reads commands from stdin, one per
 * line, and writes for each a result line and the log lines that the
 * command produced ("L <line>"). Byte strings are hex, "-" for NULL, "."
 * for an empty string:
 *
 *   image <hex>             the flash area (8 KiB) before the start
 *   fail <n> <errno>        the n-th program or erase from now fails
 *                           with -errno
 *   readfail <n>            the n-th flash read from now fails with -EIO
 *   init                    wifi_credentials_init()
 *   save <name> <value>     settings_save_one()
 *   set_struct <entry>      wifi_credentials_set_personal_struct()
 *   set <ssid> <type> <bssid> <password> <flags> <channel> <timeout>
 *   get_struct <ssid> <entry>   with the buffer holding <entry> first
 *   get <ssid> <bssid cap> <password cap>   (caps: a number or "-")
 *   delete <ssid>, delete_all, for_each, is_empty
 *   dump                    the flash area
 *   sec_txt <n>, band_txt <n>, chan <band> <chan>
 *   bytes <len> <src>       net_bytes_from_str() (NULs after <src>)
 *
 * Numbers are decimal. The flash: 8 KiB of RAM for the offsets
 * 0xffe000-0xffffff with the flash's rules (a page program ANDs, an erase
 * sets a sector to 0xff).
 */

#include <assert.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>

#include <zephyr/net/wifi_credentials.h>
#include <zephyr/net/wifi_mgmt.h>
#include <zephyr/net/wifi_utils.h>
#include <zephyr/settings/settings.h>

#include "flash_kv.h"
#include "flash_kv_os.h"

/* The RP2040's layout of the stored entry. */
_Static_assert(sizeof(void *) == 4, "build as a 32-bit program");
_Static_assert(sizeof(enum wifi_security_type) == 1, "enum size differs from the board's");
_Static_assert(sizeof(struct wifi_credentials_header) == 92, "header size differs");
_Static_assert(sizeof(struct wifi_credentials_personal) == 224, "entry size differs");
_Static_assert(offsetof(struct wifi_credentials_header, ssid) == 1, "layout differs");
_Static_assert(offsetof(struct wifi_credentials_header, ssid_len) == 36, "layout differs");
_Static_assert(offsetof(struct wifi_credentials_header, flags) == 40, "layout differs");
_Static_assert(offsetof(struct wifi_credentials_header, timeout) == 44, "layout differs");
_Static_assert(offsetof(struct wifi_credentials_header, bssid) == 48, "layout differs");
_Static_assert(offsetof(struct wifi_credentials_header, channel) == 54, "layout differs");
_Static_assert(offsetof(struct wifi_credentials_header, anon_id) == 55, "layout differs");
_Static_assert(offsetof(struct wifi_credentials_header, aid_length) == 71, "layout differs");
_Static_assert(offsetof(struct wifi_credentials_header, key_passwd) == 72, "layout differs");
_Static_assert(offsetof(struct wifi_credentials_header, key_passwd_length) == 88,
	       "layout differs");
_Static_assert(offsetof(struct wifi_credentials_personal, password) == 92, "layout differs");
_Static_assert(offsetof(struct wifi_credentials_personal, password_len) == 220,
	       "layout differs");
_Static_assert(WIFI_SECURITY_TYPE_MAX == 25, "enum values differ");
_Static_assert(WIFI_SECURITY_TYPE_OWE == 23, "enum values differ");

/* The log ----------------------------------------------------------------*/

static char log_buf[1 << 16];
static size_t log_len;

void app_log_vprintf(int level, const char *module, const char *func, const char *fmt,
		     va_list ap)
{
	static const char *const names[] = {"", "err", "wrn", "inf", "dbg"};
	size_t room = sizeof(log_buf) - log_len;
	int n;

	n = func ? snprintf(log_buf + log_len, room, "L <%s> %s.%s: ", names[level], module, func)
		 : snprintf(log_buf + log_len, room, "L <%s> %s: ", names[level], module);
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

static void flush_log(void)
{
	fwrite(log_buf, 1, log_len, stdout);
	log_len = 0;
}

/* The fake flash ---------------------------------------------------------*/

static uint8_t flash[FLASH_KV_SIZE];
static unsigned long ops, fail_at, reads, read_fail_at;
static int fail_rc;

bool flash_kv_os_ready(void)
{
	return true;
}

int flash_kv_os_read(uint32_t offset, void *buf, uint32_t len)
{
	assert(flash_kv_range_ok(offset, len, FLASH_KV_OFFSET, FLASH_KV_END, 1));
	reads++;
	if (reads == read_fail_at) {
		return -EIO;
	}
	memcpy(buf, &flash[offset - FLASH_KV_OFFSET], len);
	return 0;
}

int flash_kv_os_program(uint32_t page_offset, const uint8_t page[FLASH_KV_PAGE_SIZE])
{
	uint8_t *p = &flash[page_offset - FLASH_KV_OFFSET];

	assert(flash_kv_range_ok(page_offset, FLASH_KV_PAGE_SIZE, FLASH_KV_OFFSET, FLASH_KV_END,
				 FLASH_KV_PAGE_SIZE));
	ops++;
	if (ops == fail_at) {
		return fail_rc;
	}
	for (uint32_t i = 0; i < FLASH_KV_PAGE_SIZE; i++) {
		p[i] &= page[i];
	}
	return 0;
}

int flash_kv_os_erase(uint32_t sector_offset)
{
	assert(flash_kv_range_ok(sector_offset, FLASH_KV_SECTOR_SIZE, FLASH_KV_OFFSET,
				 FLASH_KV_END, FLASH_KV_SECTOR_SIZE));
	ops++;
	if (ops == fail_at) {
		return fail_rc;
	}
	memset(&flash[sector_offset - FLASH_KV_OFFSET], 0xff, FLASH_KV_SECTOR_SIZE);
	return 0;
}

/* The commands -----------------------------------------------------------*/

static char line[1 << 16];

static char *next_token(void)
{
	char *t = strtok(NULL, " \n");

	assert(t);
	return t;
}

static unsigned long number(void)
{
	return strtoul(next_token(), NULL, 10);
}

/* A byte string into buf (with NULs after it): its pointer (NULL for "-")
 * and length.
 */
static uint8_t *bytes(uint8_t *buf, size_t cap, size_t *len)
{
	const char *t = next_token();
	size_t n;

	memset(buf, 0, cap);
	*len = 0;
	if (strcmp(t, "-") == 0) {
		return NULL;
	}
	if (strcmp(t, ".") == 0) {
		return buf;
	}
	n = strlen(t);
	assert(n % 2 == 0 && n / 2 < cap);
	for (size_t i = 0; i < n / 2; i++) {
		unsigned int v;

		assert(sscanf(t + 2 * i, "%2x", &v) == 1);
		buf[i] = (uint8_t)v;
	}
	*len = n / 2;
	return buf;
}

static void hex(const void *p, size_t n)
{
	const uint8_t *b = p;

	for (size_t i = 0; i < n; i++) {
		printf("%02x", b[i]);
	}
}

static void for_each_cb(void *cb_arg, const char *ssid, size_t ssid_len)
{
	(void)cb_arg;
	printf(" ");
	hex(ssid, ssid_len);
}

static void command(char *cmd)
{
	static uint8_t a[4096], b[4096], c[4096];
	size_t alen, blen, clen;

	if (strcmp(cmd, "fail") == 0) {
		unsigned long n = number();

		fail_at = ops + n;
		fail_rc = -(int)number();
		printf("fail\n");
	} else if (strcmp(cmd, "readfail") == 0) {
		read_fail_at = reads + number();
		printf("readfail\n");
	} else if (strcmp(cmd, "init") == 0) {
		printf("init %d\n", wifi_credentials_init());
	} else if (strcmp(cmd, "save") == 0) {
		bytes(a, sizeof(a), &alen);
		uint8_t *v = bytes(b, sizeof(b), &blen);

		printf("save %d\n", settings_save_one((const char *)a, v, blen));
	} else if (strcmp(cmd, "set_struct") == 0) {
		struct wifi_credentials_personal creds;

		bytes(a, sizeof(a), &alen);
		assert(alen == sizeof(creds));
		memcpy(&creds, a, sizeof(creds));
		printf("set_struct %d\n", wifi_credentials_set_personal_struct(&creds));
	} else if (strcmp(cmd, "set") == 0) {
		const char *ssid = (const char *)bytes(a, sizeof(a), &alen);
		enum wifi_security_type type = (enum wifi_security_type)number();
		const uint8_t *bssid = bytes(b, sizeof(b), &blen);
		const char *password = (const char *)bytes(c, sizeof(c), &clen);
		uint32_t flags = (uint32_t)number();
		uint8_t channel = (uint8_t)number();
		uint32_t timeout = (uint32_t)number();

		printf("set %d\n", wifi_credentials_set_personal(ssid, alen, type, bssid, blen,
								 password, clen, flags, channel,
								 timeout));
	} else if (strcmp(cmd, "get_struct") == 0) {
		struct wifi_credentials_personal creds;
		const char *ssid = (const char *)bytes(a, sizeof(a), &alen);
		int rc;

		bytes(b, sizeof(b), &blen);
		assert(blen == sizeof(creds));
		memcpy(&creds, b, sizeof(creds));
		rc = wifi_credentials_get_by_ssid_personal_struct(ssid, alen, &creds);
		printf("get_struct %d ", rc);
		hex(&creds, sizeof(creds));
		printf("\n");
	} else if (strcmp(cmd, "get") == 0) {
		const char *ssid = (const char *)bytes(a, sizeof(a), &alen);
		const char *t;
		size_t bssid_cap = 0, pw_cap = 0;
		bool bssid_null, pw_null;
		uint8_t bssid[256];
		char pw[256];
		enum wifi_security_type type = (enum wifi_security_type)0xa5;
		size_t pw_len = 0xdead;
		uint32_t flags = 0x5a5a5a5a, timeout = 0x12345678;
		uint8_t channel = 0x77;
		int rc;

		t = next_token();
		bssid_null = strcmp(t, "-") == 0;
		if (!bssid_null) {
			bssid_cap = strtoul(t, NULL, 10);
		}
		t = next_token();
		pw_null = strcmp(t, "-") == 0;
		if (!pw_null) {
			pw_cap = strtoul(t, NULL, 10);
		}
		assert(bssid_cap <= sizeof(bssid) && pw_cap <= sizeof(pw));
		memset(bssid, 0xee, sizeof(bssid));
		memset(pw, 0xdd, sizeof(pw));
		rc = wifi_credentials_get_by_ssid_personal(
			ssid, alen, &type, bssid_null ? NULL : bssid, bssid_cap,
			pw_null ? NULL : pw, pw_cap, &pw_len, &flags, &channel, &timeout);
		printf("get %d type=%u bssid=", rc, (unsigned int)type);
		hex(bssid, bssid_cap);
		printf(" password=");
		hex(pw, pw_cap);
		printf(" password_len=%zu flags=%lu channel=%u timeout=%lu\n", pw_len,
		       (unsigned long)flags, channel, (unsigned long)timeout);
	} else if (strcmp(cmd, "delete") == 0) {
		const char *ssid = (const char *)bytes(a, sizeof(a), &alen);

		printf("delete %d\n", wifi_credentials_delete_by_ssid(ssid, alen));
	} else if (strcmp(cmd, "delete_all") == 0) {
		printf("delete_all %d\n", wifi_credentials_delete_all());
	} else if (strcmp(cmd, "for_each") == 0) {
		printf("for_each");
		wifi_credentials_for_each_ssid(for_each_cb, NULL);
		printf("\n");
	} else if (strcmp(cmd, "is_empty") == 0) {
		printf("is_empty %d\n", wifi_credentials_is_empty());
	} else if (strcmp(cmd, "dump") == 0) {
		printf("image ");
		hex(flash, sizeof(flash));
		printf("\n");
	} else if (strcmp(cmd, "sec_txt") == 0) {
		printf("sec_txt %s\n", wifi_security_txt((enum wifi_security_type)number()));
	} else if (strcmp(cmd, "band_txt") == 0) {
		printf("band_txt %s\n", wifi_band_txt((enum wifi_frequency_bands)number()));
	} else if (strcmp(cmd, "chan") == 0) {
		uint8_t band = (uint8_t)number();
		uint16_t chan = (uint16_t)number();

		printf("chan %d %d %d %d\n", wifi_utils_validate_chan(band, chan),
		       wifi_utils_validate_chan_2g(chan), wifi_utils_validate_chan_5g(chan),
		       wifi_utils_validate_chan_6g(chan));
	} else if (strcmp(cmd, "bytes") == 0) {
		int len = (int)number();
		uint8_t out[64];
		int rc;

		bytes(a, sizeof(a), &alen);
		assert(len >= 0 && (size_t)len <= sizeof(out));
		memset(out, 0xcc, sizeof(out));
		/* The parts past the string read the NULs after it in a. */
		rc = net_bytes_from_str(out, len, (const char *)a);
		printf("bytes %d ", rc);
		hex(out, (size_t)len);
		printf("\n");
	} else {
		fprintf(stderr, "unknown command %s\n", cmd);
		exit(2);
	}
}

int main(void)
{
	memset(flash, 0xff, sizeof(flash));
	while (fgets(line, sizeof(line), stdin)) {
		char *cmd = strtok(line, " \n");

		if (!cmd) {
			continue;
		}
		if (strcmp(cmd, "image") == 0) {
			const char *t = next_token();

			assert(strlen(t) == 2 * sizeof(flash));
			for (size_t i = 0; i < sizeof(flash); i++) {
				unsigned int v;

				assert(sscanf(t + 2 * i, "%2x", &v) == 1);
				flash[i] = (uint8_t)v;
			}
			printf("image\n");
		} else {
			command(cmd);
		}
		flush_log();
		fflush(stdout);
	}
	return 0;
}
