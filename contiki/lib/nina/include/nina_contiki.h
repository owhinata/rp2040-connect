/* SPDX-License-Identifier: Apache-2.0 */
/* The NINA-W102 driver of the Contiki-NG build: the other builds' core
 * (common/drivers/nina) with its waits as protothreads, from any level
 * (contiki/platform/waker.h: the tasks of the two interrupt executors and
 * the processes of the main loop).
 *
 * Every operation that waits is a protothread whose state is the caller's
 * (struct nina_request, struct nina_wifi_call, struct nina_cmd), valid and
 * not used by anything else until the operation ends; the caller runs it
 * with PT_SPAWN() on the state's pt:
 *
 *   PT_SPAWN(pt, &st->call.pt, nina_wifi_status_pt(&st->call, &st->status));
 *   if (st->call.ret) ...
 *
 * The arguments are read when the protothread starts and must stay valid
 * (the buffers in particular) until it ends; the result is in the state's
 * ret.  The module's commands are serialised by the NINA lock (the other
 * builds' nina_os_lock(): a queued lock of contiki/lib/fair-mutex here,
 * first come, first served, whatever the level); a protothread that waits
 * for it gives up nothing else.  A started operation runs to its end
 * (there is no cancel): its waits are bounded by the module's time limits.
 *
 *   other builds (blocking)           here
 *   nina_proto_request()              nina_proto_request_pt()
 *   nina_proto_ip_config()            nina_proto_ip_config_pt()
 *   nina_proto_probe_capabilities()   nina_proto_probe_capabilities_pt()
 *   nina_wait()                       nina_wait_pt()
 *   nina_wifi_init(), _scan(),        nina_wifi_init_pt(), _scan_pt(),
 *   _connect(), _disconnect(),        _connect_pt(), _disconnect_pt(),
 *   _status(), _fw_version()          _status_pt(), _fw_version_pt()
 *   nina_wifi_thread()                nina_wifi_thread_pt() (one task),
 *                                     one pass nina_wifi_once_pt()
 *   the socket commands of            nina_cmd_*() (below)
 *   nina_sock.c, the resolver's of
 *   nina_dns.c
 *
 * What does not wait keeps its name and its declaration in the other
 * builds' headers: nina_proto_capabilities(), nina_proto_module_
 * capabilities() (internal/nina_proto.h), nina_wait_start_events(),
 * nina_wait_events(), nina_wait_mark(), nina_wait_backoff_ms()
 * (internal/nina_wait.h), nina_wifi_capabilities(), nina_wifi_set_
 * reconnect_ops() (include/nina_wifi.h); so do the types and the
 * constants of those headers.  Their blocking functions are not built
 * here.
 */

#ifndef NINA_CONTIKI_H_
#define NINA_CONTIKI_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "contiki.h"

#include "fair_mutex.h"
#include "nina_os_contiki.h"
#include "nina_proto.h"
#include "nina_wait.h"
#include "nina_wifi.h"

/* The module's commands -------------------------------------------------- */

/* One command and its reply (nina_proto.c): the caller's state. */
struct nina_request {
  struct pt pt;
  /* The waits and transfers within it. */
  struct pt sub;
  struct fair_mutex_waiter waiter;
  struct nina_os_wait wait;
  /* The arguments. */
  const struct nina_proto_param *params;
  uint8_t *out;
  size_t cap;
  uint8_t cmd;
  uint8_t nparams;
  bool wide_params;
  bool wide_response;
  /* Kept across the waits. */
  const uint8_t *data;
  uint8_t *rx;
  size_t i, j, sent, len, total, left, chunk;
  int64_t deadline;
  uint32_t timeout_ms;
  int value;
  uint8_t desired;
  uint8_t response_count;
  uint8_t c;
  /* The results: 0 or a negative errno, and the reply's length. */
  int ret;
  size_t out_len;
};

/* nina_proto_request(): the command CMD with NPARAMS parameters (at most
 * 6; 16-bit lengths with WIDE_PARAMS) and its reply into OUT (CAP bytes;
 * 16-bit lengths with WIDE_RESPONSE).  R->ret: 0 with R->out_len, or a
 * negative errno.  The first request resets the module (760 ms).
 */
/* *INDENT-OFF* */
PT_THREAD(nina_proto_request_pt(struct nina_request *r, uint8_t cmd,
                                const struct nina_proto_param *params, size_t nparams,
                                bool wide_params, bool wide_response, uint8_t *out, size_t cap));
/* *INDENT-ON* */

/* nina_proto_ip_config(): the address, netmask and gateway (12 bytes)
 * into DATA.  R->ret.
 */
PT_THREAD(nina_proto_ip_config_pt(struct nina_request *r, uint8_t data[12]));

/* nina_proto_probe_capabilities() in the protothread PT (the caller's,
 * apart from R's): asks the module once (later calls return the first
 * answer) and starts the socket events' waits when it has them; *CAPS:
 * the bits in use.
 */
/* *INDENT-OFF* */
PT_THREAD(nina_proto_probe_capabilities_pt(struct pt *pt, struct nina_request *r, uint32_t *caps));
/* *INDENT-ON* */

/* The waits of the socket loops (nina_wait.h) ------------------------------ */

/* nina_wait(): the caller's state of the wait. */
struct nina_wait_call {
  struct pt pt;
  struct nina_os_wait wait;
  int64_t end;
  uint32_t ms;
};

/* nina_wait(W, POLL_MS, DEADLINE) as a protothread on C's state. */
PT_THREAD(nina_wait_pt(struct nina_wait_call *c, struct nina_wait *w, uint32_t poll_ms,
                       int64_t deadline));

/* The Wi-Fi operations (nina_wifi.h) --------------------------------------- */

/* A call of nina_wifi_*_pt(): the caller's state. */
struct nina_wifi_call {
  struct pt pt;
  struct pt sub;
  struct nina_request req;
  struct fair_mutex_waiter waiter;
  struct nina_proto_param args[2];
  uint8_t value[NINA_WIFI_MAC_LEN];
  uint8_t answer;
  bool flag;
  /* The result: 0 or a negative errno. */
  int ret;
};

/* nina_wifi_init(OPS, MAC): the ops kept, the MAC address read, the
 * capabilities asked.  C->ret.
 */
PT_THREAD(nina_wifi_init_pt(struct nina_wifi_call *c, const struct nina_wifi_ops *ops,
                            uint8_t mac[NINA_WIFI_MAC_LEN]));

/* nina_wifi_scan(CB, ARG): the scan requested from the Wi-Fi task.  C->ret. */
PT_THREAD(nina_wifi_scan_pt(struct nina_wifi_call *c, nina_wifi_scan_cb_t cb, void *arg));

/* nina_wifi_connect(PARAMS): the network given to the module, the
 * attempt left to the Wi-Fi task.  C->ret.
 */
PT_THREAD(nina_wifi_connect_pt(struct nina_wifi_call *c,
                               const struct nina_wifi_connect_params *params));

/* nina_wifi_disconnect().  C->ret. */
PT_THREAD(nina_wifi_disconnect_pt(struct nina_wifi_call *c));

/* nina_wifi_status(STATUS).  C->ret. */
PT_THREAD(nina_wifi_status_pt(struct nina_wifi_call *c, struct nina_wifi_status *status));

/* nina_wifi_fw_version(VERSION).  C->ret. */
PT_THREAD(nina_wifi_fw_version_pt(struct nina_wifi_call *c,
                                  char version[NINA_WIFI_FW_VERSION_SIZE]));

/* The Wi-Fi task (nina_wifi_thread()): never ends.  Its state is static
 * (one task): one protothread runs it, on PT.
 */
PT_THREAD(nina_wifi_thread_pt(struct pt *pt));

/* One pass of the Wi-Fi task (wifi_once()), on PT; the task's state. */
PT_THREAD(nina_wifi_once_pt(struct pt *pt));

/* The socket commands (nina_sock.c) and the resolver's (nina_dns.c) ------- */

/* A command's state.  The socket is the module's number of it (the
 * answer of nina_cmd_socket_pt()); the addresses and ports are in network
 * order, as struct sockaddr_in has them.
 */
struct nina_cmd {
  struct pt pt;
  struct pt sub;
  struct nina_request req;
  struct fair_mutex_waiter waiter;
  struct nina_proto_param p[4];
  uint8_t arg[13];
  uint8_t reply[8];
  uint8_t i;
  int value;
  /* The result: what each command says, or a negative errno. */
  int ret;
};

/* 0x70 (open_locked()): a TCP or UDP socket.  ret: its number, or -ENFILE
 * when the module has none left.
 */
PT_THREAD(nina_cmd_socket_pt(struct nina_cmd *c, bool udp));

/* open_locked(): 0x70, then 0x7B; 0x71 when 0x7B fails.  ret: the
 * socket's number, or the first error.
 */
PT_THREAD(nina_cmd_open_pt(struct nina_cmd *c, bool udp));

/* 0x7B with lwIP's FIONBIO (set_nonblocking()).  ret: 0, or -EIO. */
PT_THREAD(nina_cmd_nonblocking_pt(struct nina_cmd *c, uint8_t id));

/* 0x7D (set_option()): an option of the module's lwIP (NINA_SOL_SOCKET,
 * NINA_IPPROTO_TCP; nina_proto.h) set to an int.  ret: 0, or -EIO.
 */
PT_THREAD(nina_cmd_setsockopt_pt(struct nina_cmd *c, uint8_t id, uint32_t level, uint32_t name,
                                 uint32_t value));

/* set_keepalive(): the four options of an accepted connection's keepalive
 * (nina_sock.h), the first failure ending it.  ret: 0 or the error.
 */
PT_THREAD(nina_cmd_keepalive_pt(struct nina_cmd *c, uint8_t id));

/* 0x7E with SO_ERROR (socket_error()).  ret: lwIP's error (0 or more), or
 * a negative errno.
 */
PT_THREAD(nina_cmd_socket_error_pt(struct nina_cmd *c, uint8_t id));

/* 0x71.  ret: 0, or -EIO when the module did not answer 1 (close_id()
 * drops that answer, nina_sock_close() returns it).
 */
PT_THREAD(nina_cmd_close_pt(struct nina_cmd *c, uint8_t id));

/* 0x73 with PORT.  ret: 0, or -EADDRINUSE. */
PT_THREAD(nina_cmd_bind_pt(struct nina_cmd *c, uint8_t id, const uint8_t port[2]));

/* 0x74 with BACKLOG (1 to 255).  ret: 0, or -EIO. */
PT_THREAD(nina_cmd_listen_pt(struct nina_cmd *c, uint8_t id, uint8_t backlog));

/* 0x75.  ret: the new connection's number with the peer's ADDR and PORT,
 * or -EAGAIN when none is waiting.
 */
PT_THREAD(nina_cmd_accept_pt(struct nina_cmd *c, uint8_t id, uint8_t addr[4], uint8_t port[2]));

/* 0x76 to ADDR and PORT.  ret: 0 (the handshake runs on; nina_cmd_poll_pt()
 * tells its end), or -EPROTO.
 */
PT_THREAD(nina_cmd_connect_pt(struct nina_cmd *c, uint8_t id, const uint8_t addr[4],
                              const uint8_t port[2]));

/* 0x7C (poll_state()).  ret: the state byte (NINA_POLL_READ, _WRITE,
 * _ERROR of nina_sock.h), or -EIO when the module failed the poll.
 */
PT_THREAD(nina_cmd_poll_pt(struct nina_cmd *c, uint8_t id));

/* The buffers of the four commands below (BUF, ADDR, PORT) are read or
 * written while the protothread runs, across its waits (the C's requests
 * use them within one blocking call): they stay the caller's, unchanged
 * and in place, until the protothread ends.
 */

/* 0x77: LEN bytes of BUF (at most NINA_TCP_MAX_IO).  ret: the bytes the
 * module took (0: none, a full buffer or a failed connection), or -EPROTO.
 */
PT_THREAD(nina_cmd_send_pt(struct nina_cmd *c, uint8_t id, const void *buf, size_t len));

/* 0x79: a datagram of LEN bytes (at most NINA_MAX_IO) to ADDR and PORT.
 * ret: LEN, -EAGAIN when the module did not take it all, or -EPROTO.
 */
PT_THREAD(nina_cmd_sendto_pt(struct nina_cmd *c, uint8_t id, const uint8_t addr[4],
                             const uint8_t port[2], const void *buf, size_t len));

/* 0x78: at most LEN bytes (1 to NINA_MAX_IO) into BUF.  ret: the bytes
 * received (0: the peer closed, or the connection failed).
 */
PT_THREAD(nina_cmd_recv_pt(struct nina_cmd *c, uint8_t id, void *buf, size_t len));

/* 0x7A: a datagram of at most SIZE bytes (1 to NINA_MAX_IO) into BUF:
 * its sender's address (4 bytes), port (2, as the module gives it: the
 * low byte first, the reverse of the network order, as in accept's
 * answer) and data (BUF holds 6 + SIZE bytes).  ret: the bytes of BUF, or -EPROTO when
 * fewer than 6.
 */
/* *INDENT-OFF* */
PT_THREAD(nina_cmd_recvfrom_pt(struct nina_cmd *c, uint8_t id, uint16_t size, uint8_t *buf));
/* *INDENT-ON* */

/* 0x34 with the NAME of LEN bytes, then 0x35, under the resolver's lock
 * (nina_dns.c).  ret: 0 with the address in IP, -EINVAL for more than 253
 * bytes, -ENOENT when the module found none, -EBADMSG when its answer
 * is not 4 bytes (nina_dns.c's EAI_FAIL), or a command's error.
 */
PT_THREAD(nina_cmd_host_by_name_pt(struct nina_cmd *c, const char *name, size_t len,
                                   uint8_t ip[4]));

#endif /* NINA_CONTIKI_H_ */
