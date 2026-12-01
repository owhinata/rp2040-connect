/* SPDX-License-Identifier: MIT */
/* The C side of the differential tests of crates/nina: the RTOS builds'
 * NINA core (common/drivers/nina: internal/nina_proto.c,
 * internal/nina_wait.c and nina_wifi.c, included here as they are, as
 * common/tests/nina_proto.c and nina_wifi.c include them, so that their
 * statics can be reset and the Wi-Fi thread's static wifi_once() run one
 * pass at a time) on the boundary of port/nina_bus.h and port/nina_os.h,
 * which calls the test's simulated module (harness_*(), in Rust).
 *
 * The core is compiled with the host's <errno.h>; the simulation speaks
 * the board's numbers (newlib's): errors are translated at the boundary,
 * in both directions, and the results of the harness_c_*() entries are
 * the board's.  The locks do nothing: one thread runs the scenario.  The
 * sockets and the resolver are the other files' (harness_socket.c).
 */

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "harness.h"

#include "nina_proto.c"
#include "nina_wait.c"
#include "nina_wifi.c"

/* The test's side (Rust): board error numbers. */
int harness_bus_initialize(void);
int harness_pin_configure(int pin, int mode);
int harness_pin_set(int pin, int value);
int harness_pin_get(int pin);
int harness_select(void);
void harness_deselect(void);
int harness_transceive(const uint8_t *tx, uint8_t *rx, size_t len);
void harness_sleep_us(uint32_t us);
void harness_sleep_ms(uint32_t ms);
int64_t harness_uptime_ms(void);
int harness_ready_start(void);
void harness_ready_arm(int desired);
void harness_ready_wait(uint32_t ms);
void harness_ready_disarm(void);
int harness_event_start(void);
uint32_t harness_event_seq(void);
void harness_event_wait(uint32_t seq, uint32_t ms);
void harness_wifi_post(void);
void harness_wifi_wait(uint32_t ms);
int harness_ip_set(const uint8_t *addr, const uint8_t *netmask, const uint8_t *gateway);
void harness_link_up(void);
void harness_link_down(const uint8_t *addr);
void harness_connect_result(int status);
void harness_disconnected(int reason);
void harness_scan_result(int status, bool has, const uint8_t *ssid, uint8_t ssid_len,
			 int32_t rssi, uint8_t enc_type, const uint8_t *bssid, uint8_t channel);
bool harness_hook_allowed(void);
void harness_hook_pause(void);
void harness_hook_request(void);

/* The host's and the board's error numbers. */
static const struct {
	int host, board;
} errnos[] = {
	{EIO, 5},           {EAGAIN, 11},        {ENOMEM, 12},       {EBUSY, 16},
	{ENODEV, 19},       {EINVAL, 22},        {EPROTO, 71},       {ETIMEDOUT, 116},
	{EALREADY, 120},    {EMSGSIZE, 122},     {ENOTSUP, 134},     {ECANCELED, 140},
	/* The sockets'. */
	{EPERM, 1},         {ENOENT, 2},        {EINTR, 4},          {EBADF, 9},         {EFAULT, 14},
	{ENFILE, 23},       {EMFILE, 24},        {EPIPE, 32},        {EDOM, 33},
	{HARNESS_EOPNOTSUPP, 95},                {ECONNRESET, 104},  {ENOBUFS, 105},
	{EAFNOSUPPORT, 106}, {ENOPROTOOPT, 109}, {ECONNREFUSED, 111}, {EADDRINUSE, 112},
	{ECONNABORTED, 113}, {ENETUNREACH, 114}, {EHOSTUNREACH, 118}, {EDESTADDRREQ, 121},
	{EADDRNOTAVAIL, 125}, {EISCONN, 127},    {ENOTCONN, 128},
};

static int to_host(int r)
{
	if (r >= 0) {
		return r;
	}
	for (size_t i = 0; i < sizeof(errnos) / sizeof(errnos[0]); i++) {
		if (errnos[i].board == -r) {
			return -errnos[i].host;
		}
	}
	abort();
}

int harness_c_to_board(int r)
{
	if (r >= 0) {
		return r;
	}
	for (size_t i = 0; i < sizeof(errnos) / sizeof(errnos[0]); i++) {
		if (errnos[i].host == -r) {
			return -errnos[i].board;
		}
	}
	abort();
}

/* nina_bus.h -------------------------------------------------------------- */

int nina_bus_initialize(void)
{
	return to_host(harness_bus_initialize());
}

int nina_bus_pin_configure(enum nina_bus_pin pin, enum nina_bus_pin_mode mode)
{
	return to_host(harness_pin_configure((int)pin, (int)mode));
}

int nina_bus_pin_set(enum nina_bus_pin pin, int value)
{
	return to_host(harness_pin_set((int)pin, value));
}

int nina_bus_pin_get(enum nina_bus_pin pin)
{
	return to_host(harness_pin_get((int)pin));
}

int nina_bus_select(void)
{
	return to_host(harness_select());
}

void nina_bus_deselect(void)
{
	harness_deselect();
}

int nina_bus_transceive(const uint8_t *tx, uint8_t *rx, size_t len)
{
	return to_host(harness_transceive(tx, rx, len));
}

/* nina_os.h --------------------------------------------------------------- */

int nina_os_lock(void)
{
	return 0;
}

void nina_os_unlock(void)
{
}

void nina_os_dns_lock(void)
{
}

void nina_os_dns_unlock(void)
{
}

void nina_os_wifi_lock(void)
{
}

void nina_os_wifi_unlock(void)
{
}

void nina_os_wifi_post(void)
{
	harness_wifi_post();
}

void nina_os_wifi_wait(uint32_t ms)
{
	harness_wifi_wait(ms);
}

void nina_os_sleep_us(uint32_t us)
{
	harness_sleep_us(us);
}

void nina_os_sleep_ms(uint32_t ms)
{
	harness_sleep_ms(ms);
}

int64_t nina_os_uptime_ms(void)
{
	return harness_uptime_ms();
}

int nina_os_ready_start(void)
{
	return to_host(harness_ready_start());
}

void nina_os_ready_arm(int desired)
{
	harness_ready_arm(desired);
}

void nina_os_ready_wait(uint32_t ms)
{
	harness_ready_wait(ms);
}

void nina_os_ready_disarm(void)
{
	harness_ready_disarm();
}

int nina_os_event_start(void)
{
	return to_host(harness_event_start());
}

uint32_t nina_os_event_seq(void)
{
	return harness_event_seq();
}

void nina_os_event_wait(uint32_t seq, uint32_t ms)
{
	harness_event_wait(seq, ms);
}

/* The Wi-Fi operations' callbacks and hooks -------------------------------- */

static int c_ip_set(const uint8_t *addr, const uint8_t *netmask, const uint8_t *gateway)
{
	return to_host(harness_ip_set(addr, netmask, gateway));
}

static void c_link_up(void)
{
	harness_link_up();
}

static void c_link_down(const uint8_t *addr)
{
	harness_link_down(addr);
}

static void c_connect_result(int status)
{
	harness_connect_result(harness_c_to_board(status));
}

static void c_disconnected(enum nina_wifi_disconnect_reason reason)
{
	harness_disconnected((int)reason);
}

static const struct nina_wifi_ops c_ops = {
	.ip_set = c_ip_set,
	.link_up = c_link_up,
	.link_down = c_link_down,
	.connect_result = c_connect_result,
	.disconnected = c_disconnected,
};

static void c_scan_cb(void *arg, int status, const struct nina_wifi_scan_result *r)
{
	(void)arg;
	if (r) {
		harness_scan_result(harness_c_to_board(status), true, r->ssid, r->ssid_len, r->rssi,
				    r->enc_type, r->bssid, r->channel);
	} else {
		harness_scan_result(harness_c_to_board(status), false, NULL, 0, 0, 0, NULL, 0);
	}
}

static const struct nina_wifi_reconnect_ops c_hooks = {
	.connection_allowed = harness_hook_allowed,
	.pause = harness_hook_pause,
	.request = harness_hook_request,
};

/* The entries of the test ------------------------------------------------- */

/* The statics of a fresh start (the three files' and the hooks). */
void harness_c_reset(bool hooks)
{
	initialized = false;
	ready_irq = false;
	caps_probed = false;
	caps_module = 0;
	caps_used = 0;
	events = false;
	ops = NULL;
	atomic_store(&reconnect_ops, NULL);
	memset(assigned_ip, 0, sizeof(assigned_ip));
	connected = false;
	connecting = false;
	atomic_store(&generation, 0);
	atomic_store(&request_generation, 0);
	atomic_store(&scanning, false);
	scan_cb = NULL;
	scan_arg = NULL;
	scan_reconnect = false;
	disconnected_checks = 0;
	requests = 0;
	monitor_deadline = 0;
	if (hooks) {
		nina_wifi_set_reconnect_ops(&c_hooks);
	}
}

int harness_c_request(uint8_t cmd, const uint8_t *const *data, const size_t *lens, size_t n,
		      bool wide_params, bool wide_response, uint8_t *out, size_t cap,
		      size_t *out_len)
{
	struct nina_proto_param params[8];

	if (n > 8) {
		abort();
	}
	for (size_t i = 0; i < n; i++) {
		params[i].data = data[i];
		params[i].len = lens[i];
	}
	return harness_c_to_board(nina_proto_request(cmd, n ? params : NULL, n, wide_params,
						     wide_response, out, cap, out_len));
}

int harness_c_ip_config(uint8_t data[12])
{
	return harness_c_to_board(nina_proto_ip_config(data));
}

uint32_t harness_c_probe(void)
{
	return nina_proto_probe_capabilities();
}

void harness_c_caps(uint32_t *module, uint32_t *used)
{
	*module = nina_proto_module_capabilities();
	*used = nina_proto_capabilities();
}

void harness_c_wait_mark(uint32_t *mark, uint8_t *woken)
{
	struct nina_wait w = {*mark, *woken};

	nina_wait_mark(&w);
	*mark = w.mark;
	*woken = w.woken;
}

void harness_c_wait(uint32_t *mark, uint8_t *woken, uint32_t poll_ms, int64_t deadline)
{
	struct nina_wait w = {*mark, *woken};

	nina_wait(&w, poll_ms, deadline);
	*mark = w.mark;
	*woken = w.woken;
}

bool harness_c_wait_events(void)
{
	return nina_wait_events();
}

int harness_c_wifi_init(uint8_t mac[NINA_WIFI_MAC_LEN])
{
	return harness_c_to_board(nina_wifi_init(&c_ops, mac));
}

int harness_c_wifi_connect(const uint8_t *ssid, size_t ssid_len, int security, const uint8_t *psk,
			   size_t psk_len, bool pbkdf2)
{
	struct nina_wifi_connect_params p = {
		.ssid = ssid,
		.ssid_len = ssid_len,
		.security = (enum nina_wifi_security)security,
		.psk = psk,
		.psk_len = psk_len,
		.psk_is_pbkdf2 = pbkdf2,
	};

	return harness_c_to_board(nina_wifi_connect(&p));
}

int harness_c_wifi_disconnect(void)
{
	return harness_c_to_board(nina_wifi_disconnect());
}

int harness_c_wifi_scan(void)
{
	return harness_c_to_board(nina_wifi_scan(c_scan_cb, NULL));
}

int harness_c_wifi_status(bool *is_connected, uint8_t ssid[NINA_WIFI_SSID_MAX_LEN + 1],
			  size_t *ssid_len, uint8_t bssid[NINA_WIFI_MAC_LEN], int32_t *rssi)
{
	struct nina_wifi_status st;
	int ret;

	memset(&st, 0, sizeof(st));
	ret = nina_wifi_status(&st);
	*is_connected = st.connected;
	memcpy(ssid, st.ssid, sizeof(st.ssid));
	*ssid_len = st.ssid_len;
	memcpy(bssid, st.bssid, sizeof(st.bssid));
	*rssi = st.rssi;
	return harness_c_to_board(ret);
}

int harness_c_wifi_fw_version(char version[NINA_WIFI_FW_VERSION_SIZE])
{
	return harness_c_to_board(nina_wifi_fw_version(version));
}

void harness_c_wifi_capabilities(uint32_t *module, uint32_t *in_use)
{
	nina_wifi_capabilities(module, in_use);
}

/* One pass of the Wi-Fi thread (nina_wifi_thread()'s loop body). */
void harness_c_wifi_once(void)
{
	static uint8_t records[NINA_WIFI_SCAN_MAX * (NINA_WIFI_SSID_MAX_LEN + 1)];

	wifi_once(records, sizeof(records));
}
