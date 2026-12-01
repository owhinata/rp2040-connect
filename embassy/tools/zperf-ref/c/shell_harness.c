/* SPDX-License-Identifier: MIT */
/* The "zperf" command (common/shell/zperf/zperf_shell.c), included here so
 * that its handlers and tables can be reached, on the fake shell of
 * c/include: its output goes to a buffer, shell_help() writes "<help>\n",
 * and the iperf3's calls (zperf_tcp_upload(), zperf_tcp_download(),
 * zperf_tcp_download_stop()) are fakes that keep their parameters and
 * return what the test gives.
 *
 * strtoul() and strtol() are the board's (newlib's, with a 32-bit long),
 * so that the numbers read are those of the board; the rest of the C runs
 * with the host's 64-bit long (the tests keep to values where that does
 * not matter).
 */
#include <ctype.h>
#include <errno.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#define B_ULONG_MAX 0xffffffffUL
#define B_LONG_MAX  0x7fffffffL
#define B_LONG_MIN  (-0x7fffffffL - 1)

/* newlib's _strtoul_l() with a 32-bit unsigned long. */
static unsigned long board_strtoul(const char *nptr, char **endptr, int base)
{
	const char *s = nptr;
	unsigned long acc;
	int c;
	unsigned long cutoff;
	int neg = 0, any, cutlim;

	do {
		c = (unsigned char)*s++;
	} while (isspace(c));
	if (c == '-') {
		neg = 1;
		c = (unsigned char)*s++;
	} else if (c == '+') {
		c = (unsigned char)*s++;
	}
	if ((base == 0 || base == 16) && c == '0' && (*s == 'x' || *s == 'X')) {
		c = (unsigned char)s[1];
		s += 2;
		base = 16;
	}
	if (base == 0) {
		base = c == '0' ? 8 : 10;
	}
	cutoff = B_ULONG_MAX / (unsigned long)base;
	cutlim = (int)(B_ULONG_MAX % (unsigned long)base);
	for (acc = 0, any = 0;; c = (unsigned char)*s++) {
		if (isdigit(c)) {
			c -= '0';
		} else if (isalpha(c)) {
			c -= isupper(c) ? 'A' - 10 : 'a' - 10;
		} else {
			break;
		}
		if (c >= base) {
			break;
		}
		if (any < 0 || acc > cutoff || (acc == cutoff && c > cutlim)) {
			any = -1;
		} else {
			any = 1;
			acc *= (unsigned long)base;
			acc += (unsigned long)c;
		}
	}
	if (any < 0) {
		acc = B_ULONG_MAX;
		errno = ERANGE;
	} else if (neg) {
		acc = (0 - acc) & B_ULONG_MAX;
	}
	if (endptr != NULL) {
		*endptr = (char *)(any ? s - 1 : nptr);
	}
	return acc;
}

/* newlib's _strtol_l() with a 32-bit long. */
static long board_strtol(const char *nptr, char **endptr, int base)
{
	const char *s = nptr;
	unsigned long acc;
	int c;
	unsigned long cutoff;
	int neg = 0, any, cutlim;

	do {
		c = (unsigned char)*s++;
	} while (isspace(c));
	if (c == '-') {
		neg = 1;
		c = (unsigned char)*s++;
	} else if (c == '+') {
		c = (unsigned char)*s++;
	}
	if ((base == 0 || base == 16) && c == '0' && (*s == 'x' || *s == 'X')) {
		c = (unsigned char)s[1];
		s += 2;
		base = 16;
	}
	if (base == 0) {
		base = c == '0' ? 8 : 10;
	}
	cutoff = neg ? (unsigned long)B_LONG_MAX + 1 : (unsigned long)B_LONG_MAX;
	cutlim = (int)(cutoff % (unsigned long)base);
	cutoff /= (unsigned long)base;
	for (acc = 0, any = 0;; c = (unsigned char)*s++) {
		if (isdigit(c)) {
			c -= '0';
		} else if (isalpha(c)) {
			c -= isupper(c) ? 'A' - 10 : 'a' - 10;
		} else {
			break;
		}
		if (c >= base) {
			break;
		}
		if (any < 0 || acc > cutoff || (acc == cutoff && c > cutlim)) {
			any = -1;
		} else {
			any = 1;
			acc *= (unsigned long)base;
			acc += (unsigned long)c;
		}
	}
	if (endptr != NULL) {
		*endptr = (char *)(any ? s - 1 : nptr);
	}
	if (any < 0) {
		errno = ERANGE;
		return neg ? B_LONG_MIN : B_LONG_MAX;
	}
	return neg ? -(long)acc : (long)acc;
}

#define strtoul board_strtoul
#define strtol  board_strtol

#define zperf_tcp_upload        h_fake_tcp_upload
#define zperf_tcp_download      h_fake_tcp_download
#define zperf_tcp_download_stop h_fake_tcp_download_stop

#include "zperf_shell.c"

/* ---- the fake shell ---- */

static char out_buf[8192];
static size_t out_len;

void shell_fprintf(const struct shell *sh, enum shell_vt100_color color, const char *fmt, ...)
{
	va_list ap;
	int n;

	(void)sh;
	(void)color;
	va_start(ap, fmt);
	n = vsnprintf(out_buf + out_len, sizeof(out_buf) - out_len, fmt, ap);
	va_end(ap);
	if (n > 0) {
		out_len += (size_t)n;
		if (out_len >= sizeof(out_buf)) {
			out_len = sizeof(out_buf) - 1;
		}
	}
}

void shell_help(const struct shell *sh)
{
	shell_fprintf(sh, SHELL_NORMAL, "<help>\n");
}

/* ---- the fake iperf3 ---- */

static int fake_ret;
static struct zperf_results fake_results;
static int fake_called;
static struct zperf_upload_params got_upload;
static struct zperf_download_params got_download;
static void *got_user_data;
static zperf_callback got_cb;

int h_fake_tcp_upload(const struct zperf_upload_params *param, struct zperf_results *result)
{
	fake_called++;
	got_upload = *param;
	if (fake_ret == 0) {
		*result = fake_results;
	}
	return fake_ret;
}

int h_fake_tcp_download(const struct zperf_download_params *param, zperf_callback callback,
			void *user_data)
{
	fake_called++;
	got_download = *param;
	got_cb = callback;
	got_user_data = user_data;
	return fake_ret;
}

int h_fake_tcp_download_stop(void)
{
	fake_called++;
	return fake_ret;
}

/* ---- the tests' entry points ---- */

static const struct shell the_shell;

/* The results given to the fake: nb_packets_sent, nb_packets_errors,
 * client_time_in_us, packet_size, time_in_us, total_len.
 */
static void results_set(const uint64_t r[6])
{
	memset(&fake_results, 0, sizeof(fake_results));
	fake_results.nb_packets_sent = (uint32_t)r[0];
	fake_results.nb_packets_errors = (uint32_t)r[1];
	fake_results.client_time_in_us = r[2];
	fake_results.packet_size = (uint32_t)r[3];
	fake_results.time_in_us = r[4];
	fake_results.total_len = r[5];
}

static int run(shell_cmd_handler handler, int argc, const char **argv, int ret,
	       const uint64_t results[6])
{
	char *words[40];

	for (int i = 0; i < argc; i++) {
		words[i] = (char *)argv[i];
	}
	words[argc] = NULL;
	out_len = 0;
	out_buf[0] = '\0';
	fake_ret = ret;
	fake_called = 0;
	memset(&got_upload, 0x5a, sizeof(got_upload));
	memset(&got_download, 0x5a, sizeof(got_download));
	if (results != NULL) {
		results_set(results);
	}
	return handler(&the_shell, (size_t)argc, words);
}

/* The output of the last command. */
const char *h_out(size_t *len)
{
	*len = out_len;
	return out_buf;
}

/* "zperf tcp upload": the result; got: called, the address (4 bytes,
 * network order, as a little-endian 32-bit word), port, duration_ms,
 * rate_kbps, packet_size, tos, tcp_nodelay.
 */
int h_shell_upload(int argc, const char **argv, int ret, const uint64_t results[6],
		   int64_t got[8])
{
	int r = run(cmd_tcp_upload, argc, argv, ret, results);
	uint32_t a;

	memcpy(&a, &got_upload.peer_addr.sin_addr, 4);
	got[0] = fake_called;
	got[1] = a;
	got[2] = ntohs(got_upload.peer_addr.sin_port);
	got[3] = got_upload.duration_ms;
	got[4] = got_upload.rate_kbps;
	got[5] = got_upload.packet_size;
	got[6] = got_upload.options.tos;
	got[7] = got_upload.options.tcp_nodelay;
	return r;
}

/* "zperf tcp download": the result; got: called, port, has address,
 * address (as above), whether the callback and session were given.
 */
int h_shell_download(int argc, const char **argv, int ret, int64_t got[5])
{
	int r = run(cmd_tcp_download, argc, argv, ret, NULL);
	uint32_t a;

	memcpy(&a, &got_download.addr.sin_addr, 4);
	got[0] = fake_called;
	got[1] = got_download.port;
	got[2] = got_download.addr.sin_family == AF_INET;
	got[3] = got[2] ? a : 0;
	got[4] = got_cb == tcp_session_cb && got_user_data == &the_shell;
	return r;
}

int h_shell_stop(int argc, const char **argv, int ret)
{
	return run(cmd_tcp_download_stop, argc, argv, ret, NULL);
}

int h_shell_version(int argc, const char **argv)
{
	return run(cmd_version, argc, argv, 0, NULL);
}

int h_shell_tcp(int argc, const char **argv)
{
	return run(cmd_tcp, argc, argv, 0, NULL);
}

/* tcp_session_cb() with the results (as h_shell_upload()'s) or none. */
void h_shell_session_cb(int status, const uint64_t results[6])
{
	out_len = 0;
	out_buf[0] = '\0';
	if (results != NULL) {
		results_set(results);
	}
	tcp_session_cb((enum zperf_status)status, results != NULL ? &fake_results : NULL,
		       (void *)&the_shell);
}

/* The command tree: the root entry. */
const struct shell_static_entry *h_shell_root(void)
{
	return &h_root_zperf;
}
