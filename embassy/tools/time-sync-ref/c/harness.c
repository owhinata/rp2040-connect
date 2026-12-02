// SPDX-License-Identifier: MIT
/* The time synchronization's C for the differential tests: time_offset.c
 * through flat functions, and time_sync.c itself, included here so that
 * its static functions (exchange(), record(), follow_realtime_clock(),
 * estimate_recent()) can be called, on the fake headers of c/include: the
 * board clock, the uptime, the realtime clock and the socket are scripted
 * by the tests. time_sync.c's state is global: the tests that use it run
 * one at a time.
 */
#define CONFIG_NINA_NTP_PORT 123
#define CONFIG_NINA_NTP_SERVER ""
#define CONFIG_NINA_NTP_INTERVAL_MS 2000

#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include "time_sync.c"

/* ---- the fakes ---- */

#define SCRIPT_MAX 64

static int64_t mono_script[SCRIPT_MAX];
static size_t mono_count, mono_next;
static int64_t mono_last;
static int64_t uptime_ms;

/* Each scripted datagram: its length, or -1 for EAGAIN, -2 for
 * ECONNREFUSED; and its sender (the address in network order, the port in
 * host order). */
static int recv_len[SCRIPT_MAX];
static uint8_t recv_data[SCRIPT_MAX][NTP_PACKET_SIZE + 8];
static uint8_t recv_addr[SCRIPT_MAX][4];
static uint16_t recv_port[SCRIPT_MAX];
static size_t recv_count, recv_next;
static uint8_t sent[NTP_PACKET_SIZE];
static int send_result;

static bool realtime_ok;
static struct timespec realtime;
static int settime_result;

uint64_t rp2040_timer_us(void)
{
	if (mono_next < mono_count) {
		mono_last = mono_script[mono_next++];
	} else {
		mono_last++;
	}
	return (uint64_t)mono_last;
}

int64_t k_uptime_get(void)
{
	return uptime_ms;
}

int32_t k_sleep(k_timeout_t timeout)
{
	uptime_ms += timeout.ms;
	return 0;
}

int k_sem_take(struct k_sem *sem, k_timeout_t timeout)
{
	(void)timeout;
	if (sem->count) {
		sem->count--;
		return 0;
	}
	return -EAGAIN;
}

void k_sem_give(struct k_sem *sem)
{
	sem->count = 1;
}

int sys_clock_gettime(int clock_id, struct timespec *ts)
{
	(void)clock_id;
	if (!realtime_ok) {
		return -EINVAL;
	}
	*ts = realtime;
	return 0;
}

int sys_clock_settime(int clock_id, const struct timespec *ts)
{
	(void)clock_id;
	if (!settime_result) {
		realtime = *ts;
	}
	return settime_result;
}

int zsock_getaddrinfo(const char *host, const char *service, const struct zsock_addrinfo *hints,
		      struct zsock_addrinfo **res)
{
	(void)host;
	(void)service;
	(void)hints;
	*res = NULL;
	return -1;
}

void zsock_freeaddrinfo(struct zsock_addrinfo *ai)
{
	(void)ai;
}

int zsock_socket(int family, int type, int proto)
{
	(void)family;
	(void)type;
	(void)proto;
	return 3;
}

int zsock_close(int sock)
{
	(void)sock;
	return 0;
}

ssize_t zsock_sendto(int sock, const void *buf, size_t len, int flags,
		     const struct sockaddr *dest_addr, socklen_t addrlen)
{
	(void)sock;
	(void)flags;
	(void)dest_addr;
	(void)addrlen;
	memcpy(sent, buf, len < sizeof(sent) ? len : sizeof(sent));
	if (send_result < 0) {
		errno = ENETUNREACH;
		return -1;
	}
	return (ssize_t)len;
}

ssize_t zsock_recvfrom(int sock, void *buf, size_t max_len, int flags, struct sockaddr *src_addr,
		       socklen_t *addrlen)
{
	struct sockaddr_in from = {.sin_family = AF_INET};
	int n;

	(void)sock;
	(void)flags;
	if (recv_next >= recv_count) {
		errno = EAGAIN;
		return -1;
	}
	n = recv_len[recv_next];
	if (n == -1) {
		recv_next++;
		errno = EAGAIN;
		return -1;
	}
	if (n == -2) {
		recv_next++;
		errno = ECONNREFUSED;
		return -1;
	}
	if ((size_t)n > max_len) {
		n = (int)max_len;
	}
	memcpy(buf, recv_data[recv_next], (size_t)n);
	memcpy(&from.sin_addr, recv_addr[recv_next], 4);
	from.sin_port = htons(recv_port[recv_next]);
	if (src_addr && addrlen) {
		memcpy(src_addr, &from, *addrlen < sizeof(from) ? *addrlen : sizeof(from));
		*addrlen = sizeof(from);
	}
	recv_next++;
	return n;
}

char *zsock_inet_ntop(int family, const void *src, char *dst, size_t size)
{
	return (char *)inet_ntop(family, src, dst, (socklen_t)size);
}

struct net_if *net_if_get_default(void)
{
	return NULL;
}

struct in_addr net_if_ipv4_get_gw(struct net_if *iface)
{
	(void)iface;
	return (struct in_addr){0};
}

void net_mgmt_init_event_callback(struct net_mgmt_event_callback *cb,
				  net_mgmt_event_handler_t handler, uint64_t mask)
{
	cb->handler = handler;
	cb->event_mask = mask;
}

void net_mgmt_add_event_callback(struct net_mgmt_event_callback *cb)
{
	(void)cb;
}

/* ---- the tests' controls ---- */

int h_errno_value(int which)
{
	static const int values[] = {EAGAIN, EPROTO, ETIMEDOUT, ECONNREFUSED, ENETUNREACH};

	return values[which];
}

void h_ts_init(void)
{
	time_sync_init();
	last_sample_uptime = 0;
	memset(&server, 0, sizeof(server));
	clock_steps = 0;
}

void h_set_uptime(int64_t ms)
{
	uptime_ms = ms;
}

int64_t h_get_uptime(void)
{
	return uptime_ms;
}

void h_set_mono(const int64_t *values, size_t n)
{
	mono_count = n < SCRIPT_MAX ? n : SCRIPT_MAX;
	memcpy(mono_script, values, mono_count * sizeof(values[0]));
	mono_next = 0;
}

/* The board clock reads taken since h_set_mono(). */
size_t h_mono_reads(void)
{
	return mono_next;
}

/* ADDRS: 4 bytes per datagram; PORTS: one per datagram. */
void h_set_recv(const int *lengths, const uint8_t *data, const uint8_t *addrs,
		const uint16_t *ports, size_t n)
{
	recv_count = n < SCRIPT_MAX ? n : SCRIPT_MAX;
	for (size_t i = 0; i < recv_count; i++) {
		recv_len[i] = lengths[i];
		memcpy(recv_data[i], data + i * NTP_PACKET_SIZE, NTP_PACKET_SIZE);
		memcpy(recv_addr[i], addrs + i * 4, 4);
		recv_port[i] = ports[i];
	}
	recv_next = 0;
}

/* exchange()'s server: the address in network order, the port in host
 * order. */
void h_set_server(const uint8_t addr[4], uint16_t port)
{
	memset(&server, 0, sizeof(server));
	server.sin_family = AF_INET;
	memcpy(&server.sin_addr, addr, 4);
	server.sin_port = htons(port);
}

void h_set_send_result(int rc)
{
	send_result = rc;
}

void h_set_realtime(bool ok, int64_t sec, int64_t nsec, int settime_rc)
{
	realtime_ok = ok;
	realtime.tv_sec = (time_t)sec;
	realtime.tv_nsec = (long)nsec;
	settime_result = settime_rc;
}

void h_get_realtime(int64_t out[2])
{
	out[0] = realtime.tv_sec;
	out[1] = realtime.tv_nsec;
}

long h_clock_steps(void)
{
	return atomic_get(&clock_steps);
}

/* exchange(): out is mono_us, offset_us, delay_us; sent the request. */
int h_exchange(int64_t out[3], uint8_t sent_out[NTP_PACKET_SIZE])
{
	struct time_offset_sample sample = {0};
	int rc = exchange(3, &sample);

	out[0] = sample.mono_us;
	out[1] = sample.offset_us;
	out[2] = sample.delay_us;
	memcpy(sent_out, sent, NTP_PACKET_SIZE);
	return rc;
}

void h_record(int64_t mono_us, int64_t offset_us, uint32_t delay_us)
{
	struct time_offset_sample sample = {mono_us, offset_us, delay_us};

	record(&sample);
}

void h_reset_estimate(void)
{
	time_offset_init(&estimate);
}

bool h_is_ready(void)
{
	return time_sync_is_ready();
}

bool h_unix_us(int64_t mono_us, int64_t *unix_us, uint32_t *delay_us)
{
	return time_sync_unix_us(mono_us, unix_us, delay_us);
}

bool h_estimate_us(int64_t mono_us, int64_t *unix_us, uint32_t *delay_us)
{
	return time_sync_estimate_us(mono_us, unix_us, delay_us);
}

/* ---- time_offset.c ---- */

#define H_OFFSET_FIELDS (3 * (TIME_OFFSET_WINDOW + TIME_OFFSET_ANCHORS) + 10)
#define H_SLEW_FIELDS 12

static void offset_dump(const struct time_offset *t, int64_t *o)
{
	size_t k = 0;

	for (int i = 0; i < TIME_OFFSET_WINDOW; i++) {
		o[k++] = t->window[i].mono_us;
		o[k++] = t->window[i].offset_us;
		o[k++] = t->window[i].delay_us;
	}
	for (int i = 0; i < TIME_OFFSET_ANCHORS; i++) {
		o[k++] = t->anchors[i].mono_us;
		o[k++] = t->anchors[i].offset_us;
		o[k++] = t->anchors[i].delay_us;
	}
	o[k++] = t->count;
	o[k++] = t->next;
	o[k++] = t->anchor_count;
	o[k++] = t->since_anchor;
	o[k++] = t->rate_ppb;
	o[k++] = t->rate_valid;
	o[k++] = t->samples;
	o[k++] = t->min_delay_us;
	o[k++] = t->last_delay_us;
	o[k++] = t->last_residual_us;
}

static void slew_dump(const struct time_slew *s, int64_t *o)
{
	const int64_t v[H_SLEW_FIELDS] = {
		s->valid, s->previous_valid, s->now.ref_mono_us, s->now.ref_time_us,
		s->now.rate_ppb, s->now.slew_ppb, s->previous.ref_mono_us,
		s->previous.ref_time_us, s->previous.rate_ppb, s->previous.slew_ppb, s->steps, 0,
	};

	memcpy(o, v, sizeof(v));
}

struct time_offset *h_offset_new(void)
{
	struct time_offset *t = malloc(sizeof(*t));

	memset(t, 0x5a, sizeof(*t));
	time_offset_init(t);
	return t;
}

void h_offset_free(struct time_offset *t)
{
	free(t);
}

void h_offset_add(struct time_offset *t, int64_t mono_us, int64_t offset_us, uint32_t delay_us)
{
	struct time_offset_sample sample = {mono_us, offset_us, delay_us};

	time_offset_add(t, &sample);
}

bool h_offset_get(const struct time_offset *t, int64_t mono_us, int64_t *server_us,
		  uint32_t *delay_us)
{
	return time_offset_get(t, mono_us, server_us, delay_us);
}

void h_offset_dump(const struct time_offset *t, int64_t out[H_OFFSET_FIELDS])
{
	offset_dump(t, out);
}

struct time_slew *h_slew_new(void)
{
	struct time_slew *s = malloc(sizeof(*s));

	memset(s, 0x5a, sizeof(*s));
	time_slew_init(s);
	return s;
}

void h_slew_free(struct time_slew *s)
{
	free(s);
}

void h_slew_update(struct time_slew *s, int64_t mono_us, int64_t target_us, int64_t rate_ppb)
{
	time_slew_update(s, mono_us, target_us, rate_ppb);
}

bool h_slew_get(const struct time_slew *s, int64_t mono_us, int64_t *time_us)
{
	return time_slew_get(s, mono_us, time_us);
}

void h_slew_dump(const struct time_slew *s, int64_t out[H_SLEW_FIELDS])
{
	slew_dump(s, out);
}

/* time_sync.c's state: the estimate, the smoothed clock, then
 * last_sample_uptime. */
void h_ts_dump(int64_t out[H_OFFSET_FIELDS + H_SLEW_FIELDS + 1])
{
	offset_dump(&estimate, out);
	slew_dump(&slewed, out + H_OFFSET_FIELDS);
	out[H_OFFSET_FIELDS + H_SLEW_FIELDS] = last_sample_uptime;
}
