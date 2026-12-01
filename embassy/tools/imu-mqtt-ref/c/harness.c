// SPDX-License-Identifier: MIT
/* The C reference of the differential tests of imu::mqtt_min: the minimal
 * MQTT client of common/services/imu/internal/mqtt_min.c, included here so
 * that its static encoders and decoders can be called too, on a scripted
 * fake socket layer (mqtt_min_sock_*()) and the fake kernel's clock
 * (k_uptime_get() of common/tests/zephyr_fakes/zephyr_kernel_host.c, set
 * with test_time_set_us()).
 *
 * The fake socket (the same rules as the Rust one in src/lib.rs):
 * - socket(), connect(), close() fail with the errno set for them (0: ok);
 * - send() and sendmsg() take at most send_max bytes (0: all); the
 *   fail_call-th of them (counted together from 1) fails with fail_errno;
 *   the bytes taken are captured (the first TX_CAP) and hashed (FNV-1a);
 * - recv() takes the next item of the receive script: data (as much as is
 *   asked for, the rest stays), EAGAIN, an error, or the peer's close
 *   (0, and it stays); with no item left, EAGAIN.
 * Every call is logged with its sizes and result.
 *
 * Errors cross to Rust in the board's numbers (Zephyr's minimal libc):
 * the host's errno values are mapped both ways here.
 */

#include "mqtt_min.c"

#include <stdlib.h>

#include "zephyr_kernel_host.h"

/* The client of the tests (set up by h_setup()). */
static struct mqtt_client client_;

/* Errno: board <-> host -----------------------------------------------------*/

static const struct {
	int board, host;
} errmap[] = {
	{5, EIO},           {9, EBADF},         {11, EAGAIN},        {12, ENOMEM},
	{16, EBUSY},        {22, EINVAL},       {24, EMFILE},        {32, EPIPE},
	{104, ECONNRESET},  {105, ENOBUFS},     {111, ECONNREFUSED}, {113, ECONNABORTED},
	{116, ETIMEDOUT},   {122, EMSGSIZE},    {128, ENOTCONN},     {134, ENOTSUP},
};

static int to_host(int board)
{
	for (size_t i = 0; i < ARRAY_SIZE(errmap); i++) {
		if (errmap[i].board == board) {
			return errmap[i].host;
		}
	}
	abort();
}

static int to_board(int host)
{
	for (size_t i = 0; i < ARRAY_SIZE(errmap); i++) {
		if (errmap[i].host == host) {
			return errmap[i].board;
		}
	}
	abort();
}

/* A result: 0, a count, or a negative errno in the board's numbers. */
static int result(int r)
{
	return r < 0 ? -to_board(-r) : r;
}

/* The fake socket -----------------------------------------------------------*/

#define FAKE_FD 7
#define TX_CAP (8u << 20)
#define RX_DATA_MAX (8u << 20)
#define RXQ_MAX 65536
#define LOG_MAX 65536

enum { ITEM_DATA, ITEM_EAGAIN, ITEM_ERR, ITEM_CLOSED };
enum { CALL_SOCKET, CALL_CONNECT, CALL_SEND, CALL_SENDMSG, CALL_RECV, CALL_CLOSE };

struct h_call {
	int32_t kind;
	uint32_t a;        /* send: len; sendmsg: iov[0] len; recv: len */
	uint32_t b;        /* sendmsg: iov[1] len; recv: MSG_DONTWAIT given */
	int32_t ret;       /* the result, a negative errno (board) on failure */
};

struct item {
	int kind;
	uint32_t off, len;
	int err;
};

static struct {
	int socket_errno, connect_errno, close_errno; /* board numbers */
	uint32_t send_max;
	uint32_t fail_call;
	int fail_errno;
	uint32_t send_calls;
	uint8_t tx[TX_CAP];
	uint64_t tx_total;
	uint64_t tx_hash;
	uint8_t rx_data[RX_DATA_MAX];
	uint32_t rx_data_len;
	struct item rxq[RXQ_MAX];
	uint32_t rxq_head, rxq_tail;
	struct h_call log[LOG_MAX];
	uint32_t log_len;
} fk;

#define FNV_OFFSET 0xcbf29ce484222325ull
#define FNV_PRIME 0x100000001b3ull

static void log_call(int kind, uint32_t a, uint32_t b, int32_t ret)
{
	if (fk.log_len >= LOG_MAX) {
		abort();
	}
	fk.log[fk.log_len++] = (struct h_call){kind, a, b, ret};
}

static void capture(const uint8_t *p, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		if (fk.tx_total < TX_CAP) {
			fk.tx[fk.tx_total] = p[i];
		}
		fk.tx_total++;
		fk.tx_hash = (fk.tx_hash ^ p[i]) * FNV_PRIME;
	}
}

static int fail(int board)
{
	errno = to_host(board);
	return -1;
}

int mqtt_min_sock_socket(int family, int type, int protocol)
{
	if (family != AF_INET || type != SOCK_STREAM || protocol != IPPROTO_TCP) {
		abort();
	}
	log_call(CALL_SOCKET, 0, 0, fk.socket_errno ? -fk.socket_errno : 0);
	if (fk.socket_errno) {
		return fail(fk.socket_errno);
	}
	return FAKE_FD;
}

int mqtt_min_sock_connect(int sock, const struct sockaddr *addr, socklen_t addrlen)
{
	if (sock != FAKE_FD || addr->sa_family != AF_INET ||
	    addrlen != sizeof(struct sockaddr_in)) {
		abort();
	}
	log_call(CALL_CONNECT, 0, 0, fk.connect_errno ? -fk.connect_errno : 0);
	if (fk.connect_errno) {
		return fail(fk.connect_errno);
	}
	return 0;
}

ssize_t mqtt_min_sock_send(int sock, const void *buf, size_t len, int flags)
{
	if (sock != FAKE_FD || flags != 0) {
		abort();
	}
	fk.send_calls++;
	if (fk.fail_call && fk.send_calls == fk.fail_call) {
		log_call(CALL_SEND, len, 0, -fk.fail_errno);
		return fail(fk.fail_errno);
	}
	if (fk.send_max && len > fk.send_max) {
		len = fk.send_max;
	}
	capture(buf, len);
	log_call(CALL_SEND, len, 0, len);
	return len;
}

ssize_t mqtt_min_sock_sendmsg(int sock, const struct msghdr *msg, int flags)
{
	size_t taken = 0;
	uint32_t a, b;

	if (sock != FAKE_FD || flags != 0 || msg->msg_iovlen != 2) {
		abort();
	}
	a = msg->msg_iov[0].iov_len;
	b = msg->msg_iov[1].iov_len;
	fk.send_calls++;
	if (fk.fail_call && fk.send_calls == fk.fail_call) {
		log_call(CALL_SENDMSG, a, b, -fk.fail_errno);
		return fail(fk.fail_errno);
	}
	for (size_t i = 0; i < 2; i++) {
		size_t n = msg->msg_iov[i].iov_len;

		if (fk.send_max && taken + n > fk.send_max) {
			n = fk.send_max - taken;
		}
		capture(msg->msg_iov[i].iov_base, n);
		taken += n;
	}
	log_call(CALL_SENDMSG, a, b, taken);
	return taken;
}

ssize_t mqtt_min_sock_recv(int sock, void *buf, size_t len, int flags)
{
	uint32_t dontwait = (flags & MSG_DONTWAIT) != 0;
	struct item *it;
	size_t n;

	if (sock != FAKE_FD || (flags & ~MSG_DONTWAIT) != 0) {
		abort();
	}
	if (fk.rxq_head == fk.rxq_tail) {
		log_call(CALL_RECV, len, dontwait, -11);
		return fail(11);
	}
	it = &fk.rxq[fk.rxq_head];
	switch (it->kind) {
	case ITEM_DATA:
		n = len < it->len ? len : it->len;
		memcpy(buf, &fk.rx_data[it->off], n);
		it->off += n;
		it->len -= n;
		if (it->len == 0) {
			fk.rxq_head++;
		}
		log_call(CALL_RECV, len, dontwait, n);
		return n;
	case ITEM_EAGAIN:
	case ITEM_ERR: {
		int e = it->kind == ITEM_EAGAIN ? 11 : it->err;

		fk.rxq_head++;
		log_call(CALL_RECV, len, dontwait, -e);
		return fail(e);
	}
	default:
		log_call(CALL_RECV, len, dontwait, 0);
		return 0;
	}
}

int mqtt_min_sock_close(int sock)
{
	if (sock != FAKE_FD) {
		abort();
	}
	log_call(CALL_CLOSE, 0, 0, fk.close_errno ? -fk.close_errno : 0);
	if (fk.close_errno) {
		return fail(fk.close_errno);
	}
	return 0;
}

static void rxq_add(struct item it)
{
	if (fk.rxq_tail >= RXQ_MAX) {
		abort();
	}
	fk.rxq[fk.rxq_tail++] = it;
}

void h_fake_reset(void)
{
	memset(&fk, 0, offsetof(__typeof__(fk), tx));
	fk.tx_total = 0;
	fk.tx_hash = FNV_OFFSET;
	fk.rx_data_len = 0;
	fk.rxq_head = fk.rxq_tail = 0;
	fk.log_len = 0;
}

void h_rx_data(const uint8_t *data, uint32_t len)
{
	if (len == 0) {
		return; /* an empty item would read as the peer's close */
	}
	if (fk.rx_data_len + len > RX_DATA_MAX) {
		abort();
	}
	memcpy(&fk.rx_data[fk.rx_data_len], data, len);
	rxq_add((struct item){ITEM_DATA, fk.rx_data_len, len, 0});
	fk.rx_data_len += len;
}

void h_rx_eagain(void)
{
	rxq_add((struct item){ITEM_EAGAIN, 0, 0, 0});
}

void h_rx_err(int board_errno)
{
	rxq_add((struct item){ITEM_ERR, 0, 0, board_errno});
}

void h_rx_close(void)
{
	rxq_add((struct item){ITEM_CLOSED, 0, 0, 0});
}

void h_set_send(uint32_t send_max, uint32_t fail_call, int fail_errno)
{
	fk.send_max = send_max;
	fk.fail_call = fail_call;
	fk.fail_errno = fail_errno;
}

uint32_t h_send_calls(void)
{
	return fk.send_calls;
}

void h_set_errors(int socket_errno, int connect_errno, int close_errno)
{
	fk.socket_errno = socket_errno;
	fk.connect_errno = connect_errno;
	fk.close_errno = close_errno;
}

/* The calls logged since the last take, and the bytes captured. */
uint32_t h_log(const struct h_call **calls)
{
	*calls = fk.log;
	return fk.log_len;
}

void h_log_clear(void)
{
	fk.log_len = 0;
}

void h_tx(const uint8_t **bytes, uint64_t *total, uint64_t *hash)
{
	*bytes = fk.tx;
	*total = fk.tx_total;
	*hash = fk.tx_hash;
}

void h_tx_clear(void)
{
	fk.tx_total = 0;
	fk.tx_hash = FNV_OFFSET;
}

void h_time_set_ms(uint64_t ms)
{
	test_time_set_us(ms * 1000);
}

/* The events ----------------------------------------------------------------*/

#define EVT_MAX 64
#define EVT_BYTES 65536

struct h_evt {
	int32_t type, result;
	uint32_t session_present, return_code, message_id, qos, dup, retain;
	uint32_t topic_len, payload_len, rc_len;
	uint32_t topic_null, payload_null, rc_null;
	uint8_t topic[EVT_BYTES];
	uint8_t rc[EVT_BYTES];
};

static struct h_evt events[EVT_MAX];
static uint32_t event_count;

static void on_event(struct mqtt_client *c, const struct mqtt_evt *evt)
{
	struct h_evt *e;

	if (c != &client_ || event_count >= EVT_MAX) {
		abort();
	}
	e = &events[event_count++];
	memset(e, 0, offsetof(struct h_evt, topic));
	e->type = evt->type;
	e->result = result(evt->result);
	switch (evt->type) {
	case MQTT_EVT_CONNACK:
		e->session_present = evt->param.connack.session_present_flag;
		e->return_code = evt->param.connack.return_code;
		break;
	case MQTT_EVT_PUBLISH: {
		const struct mqtt_publish_param *p = &evt->param.publish;

		e->message_id = p->message_id;
		e->qos = p->message.topic.qos;
		e->dup = p->dup_flag;
		e->retain = p->retain_flag;
		e->topic_len = p->message.topic.topic.size;
		e->topic_null = p->message.topic.topic.utf8 == NULL;
		if (e->topic_len > EVT_BYTES) {
			abort();
		}
		if (e->topic_len) {
			memcpy(e->topic, p->message.topic.topic.utf8, e->topic_len);
		}
		e->payload_len = p->message.payload.len;
		e->payload_null = p->message.payload.data == NULL;
		break;
	}
	case MQTT_EVT_PUBACK:
		e->message_id = evt->param.puback.message_id;
		break;
	case MQTT_EVT_PUBREC:
		e->message_id = evt->param.pubrec.message_id;
		break;
	case MQTT_EVT_PUBREL:
		e->message_id = evt->param.pubrel.message_id;
		break;
	case MQTT_EVT_PUBCOMP:
		e->message_id = evt->param.pubcomp.message_id;
		break;
	case MQTT_EVT_SUBACK:
		e->message_id = evt->param.suback.message_id;
		e->rc_len = evt->param.suback.return_codes.len;
		e->rc_null = evt->param.suback.return_codes.data == NULL;
		if (e->rc_len > EVT_BYTES) {
			abort();
		}
		if (e->rc_len) {
			memcpy(e->rc, evt->param.suback.return_codes.data, e->rc_len);
		}
		break;
	case MQTT_EVT_UNSUBACK:
		e->message_id = evt->param.unsuback.message_id;
		break;
	default:
		break;
	}
}

uint32_t h_events(const struct h_evt **evts)
{
	*evts = events;
	return event_count;
}

void h_events_clear(void)
{
	event_count = 0;
}

/* The client as imu_raw_mqtt.c sets it up -----------------------------------*/

#define BUF_MAX 65536

static struct sockaddr_in broker;
static uint8_t rx_buf[BUF_MAX], tx_buf[BUF_MAX];
static uint8_t s_client_id[BUF_MAX], s_user[BUF_MAX], s_pass[BUF_MAX];
static uint8_t s_will_topic[BUF_MAX], s_will_msg[BUF_MAX];
static struct mqtt_utf8 user, pass, will_msg;
static struct mqtt_topic will;

static void set_utf8(struct mqtt_utf8 *s, uint8_t *store, const uint8_t *p, uint32_t len)
{
	if (len > BUF_MAX) {
		abort();
	}
	if (len) {
		memcpy(store, p, len);
	}
	s->utf8 = store;
	s->size = len;
}

void h_setup(const uint8_t *client_id, uint32_t len, uint32_t rx_size, uint32_t tx_size)
{
	if (rx_size > BUF_MAX || tx_size > BUF_MAX) {
		abort();
	}
	h_events_clear();
	broker.sin_family = AF_INET;
	broker.sin_port = htons(18830);
	broker.sin_addr.s_addr = htonl(0x0a2a0001);
	mqtt_client_init(&client_);
	client_.broker = (struct sockaddr *)&broker;
	client_.evt_cb = on_event;
	set_utf8(&client_.client_id, s_client_id, client_id, len);
	client_.protocol_version = MQTT_VERSION_3_1_1;
	client_.transport.type = MQTT_TRANSPORT_NON_SECURE;
	memset(rx_buf, 0, sizeof(rx_buf));
	memset(tx_buf, 0, sizeof(tx_buf));
	client_.rx_buf = rx_buf;
	client_.rx_buf_size = rx_size;
	client_.tx_buf = tx_buf;
	client_.tx_buf_size = tx_size;
}

void h_set_param(uint16_t keepalive, uint8_t protocol_version, uint8_t clean_session,
		 uint8_t will_retain)
{
	client_.keepalive = keepalive;
	client_.protocol_version = protocol_version;
	client_.clean_session = clean_session;
	client_.will_retain = will_retain;
}

/* present 0: NULL. */
void h_set_user(int present, const uint8_t *p, uint32_t len)
{
	set_utf8(&user, s_user, p, len);
	client_.user_name = present ? &user : NULL;
}

void h_set_password(int present, const uint8_t *p, uint32_t len)
{
	set_utf8(&pass, s_pass, p, len);
	client_.password = present ? &pass : NULL;
}

void h_set_will(int present, const uint8_t *p, uint32_t len, uint8_t qos)
{
	set_utf8(&will.topic, s_will_topic, p, len);
	will.qos = qos;
	client_.will_topic = present ? &will : NULL;
}

void h_set_will_message(int present, const uint8_t *p, uint32_t len)
{
	set_utf8(&will_msg, s_will_msg, p, len);
	client_.will_message = present ? &will_msg : NULL;
}

void h_set_unacked_ping(int8_t n)
{
	client_.unacked_ping = n;
}

struct h_state {
	uint32_t last_activity, state, rx_buf_datalen, remaining_payload;
	int32_t unacked_ping;
	int32_t mutex_depth;
};

void h_state(struct h_state *s)
{
	s->last_activity = client_.internal.last_activity;
	s->state = client_.internal.state;
	s->rx_buf_datalen = client_.internal.rx_buf_datalen;
	s->remaining_payload = client_.internal.remaining_payload;
	s->unacked_ping = client_.unacked_ping;
	s->mutex_depth = client_.internal.mutex.depth;
}

const uint8_t *h_rx_buf(void)
{
	return rx_buf;
}

const uint8_t *h_tx_buf(void)
{
	return tx_buf;
}

/* The API -------------------------------------------------------------------*/

int h_connect(void)
{
	return result(mqtt_connect(&client_));
}

int h_publish(const uint8_t *topic, uint32_t topic_len, uint8_t qos, uint16_t message_id,
	      uint8_t dup, uint8_t retain, const uint8_t *payload, uint32_t payload_len)
{
	struct mqtt_publish_param p = {0};

	p.message.topic.topic.utf8 = topic;
	p.message.topic.topic.size = topic_len;
	p.message.topic.qos = qos;
	p.message.payload.data = (uint8_t *)payload;
	p.message.payload.len = payload_len;
	p.message_id = message_id;
	p.dup_flag = dup;
	p.retain_flag = retain;
	return result(mqtt_publish(&client_, &p));
}

int h_input(void)
{
	return result(mqtt_input(&client_));
}

int h_live(void)
{
	return result(mqtt_live(&client_));
}

int h_ping(void)
{
	return result(mqtt_ping(&client_));
}

int h_disconnect(void)
{
	return result(mqtt_disconnect(&client_, NULL));
}

int h_abort(void)
{
	return result(mqtt_abort(&client_));
}

int h_keepalive_time_left(void)
{
	return mqtt_keepalive_time_left(&client_);
}

int h_read_payload(uint8_t *buf, uint32_t len, int blocking)
{
	return result(blocking ? mqtt_read_publish_payload_blocking(&client_, buf, len)
			       : mqtt_read_publish_payload(&client_, buf, len));
}

int h_readall(uint8_t *buf, uint32_t len)
{
	return result(mqtt_readall_publish_payload(&client_, buf, len));
}

/* The static encoders and decoders ------------------------------------------*/

/* pack_variable_int() into out (NULL: count only); *used: bytes written. */
int h_pack_variable_int(uint32_t value, uint8_t *out, uint32_t size, uint32_t *used)
{
	struct buf_ctx b = {out, out + size};
	int r = pack_variable_int(value, out ? &b : NULL);

	*used = out ? (uint32_t)(b.cur - out) : 0;
	return result(r);
}

/* unpack_variable_int(): *consumed: bytes read. */
int h_unpack_variable_int(const uint8_t *in, uint32_t len, uint32_t *val, uint32_t *consumed)
{
	struct buf_ctx b = {(uint8_t *)in, (uint8_t *)in + len};
	int r = unpack_variable_int(&b, val);

	*consumed = b.cur - in;
	return result(r);
}

/* The CONNECT of the client set up by h_setup() and h_set_*(), into buf. */
int h_connect_encode(uint8_t *buf, uint32_t size, uint32_t *cur, uint32_t *end)
{
	struct buf_ctx b = {buf, buf + size};
	int r = connect_request_encode(&client_, &b);

	*cur = b.cur - buf;
	*end = b.end - buf;
	return result(r);
}

/* publish_encode() with a payload of payload_len bytes that is not read. */
int h_publish_encode(const uint8_t *topic, uint32_t topic_len, uint8_t qos, uint16_t message_id,
		     uint8_t dup, uint8_t retain, uint32_t payload_len, uint8_t *buf,
		     uint32_t size, uint32_t *cur, uint32_t *end)
{
	struct mqtt_publish_param p = {0};
	struct buf_ctx b = {buf, buf + size};
	int r;

	p.message.topic.topic.utf8 = topic;
	p.message.topic.topic.size = topic_len;
	p.message.topic.qos = qos;
	p.message.payload.len = payload_len;
	p.message_id = message_id;
	p.dup_flag = dup;
	p.retain_flag = retain;
	r = publish_encode(&client_, &p, &b);
	*cur = b.cur - buf;
	*end = b.end - buf;
	return result(r);
}

/* A decoder of the received packets on in[0..len]: the event's parameters
 * as on_event() records them (type and result as mqtt_handle_packet()
 * would have them), *consumed: bytes read.
 */
int h_decode(uint8_t type_and_flags, uint32_t var_length, uint8_t protocol_version,
	     const uint8_t *in, uint32_t len, struct h_evt *out, uint32_t *consumed)
{
	struct buf_ctx b = {(uint8_t *)in, (uint8_t *)in + len};
	struct mqtt_evt evt = {0};
	struct h_evt *saved;
	uint32_t n;
	int r;

	client_.protocol_version = protocol_version;
	switch (type_and_flags & 0xF0) {
	case MQTT_PKT_TYPE_CONNACK:
		evt.type = MQTT_EVT_CONNACK;
		r = connect_ack_decode(&client_, &b, &evt.param.connack);
		break;
	case MQTT_PKT_TYPE_PUBLISH:
		evt.type = MQTT_EVT_PUBLISH;
		r = publish_decode(&client_, type_and_flags, var_length, &b, &evt.param.publish);
		break;
	case MQTT_PKT_TYPE_PUBACK:
		evt.type = MQTT_EVT_PUBACK;
		r = publish_ack_decode(&client_, &b, &evt.param.puback);
		break;
	case MQTT_PKT_TYPE_PUBREC:
		evt.type = MQTT_EVT_PUBREC;
		r = publish_receive_decode(&client_, &b, &evt.param.pubrec);
		break;
	case MQTT_PKT_TYPE_PUBREL:
		evt.type = MQTT_EVT_PUBREL;
		r = publish_release_decode(&client_, &b, &evt.param.pubrel);
		break;
	case MQTT_PKT_TYPE_PUBCOMP:
		evt.type = MQTT_EVT_PUBCOMP;
		r = publish_complete_decode(&client_, &b, &evt.param.pubcomp);
		break;
	case MQTT_PKT_TYPE_SUBACK:
		evt.type = MQTT_EVT_SUBACK;
		r = subscribe_ack_decode(&client_, &b, &evt.param.suback);
		break;
	case MQTT_PKT_TYPE_UNSUBACK:
		evt.type = MQTT_EVT_UNSUBACK;
		r = unsubscribe_ack_decode(&client_, &b, &evt.param.unsuback);
		break;
	default:
		abort();
	}
	evt.result = r;
	*consumed = b.cur - in;
	/* Record it with on_event() and move it out. */
	n = event_count;
	on_event(&client_, &evt);
	saved = &events[n];
	memcpy(out, saved, sizeof(*out));
	event_count = n;
	return result(r);
}
