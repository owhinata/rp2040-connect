/* SPDX-License-Identifier: Apache-2.0 */
/* The Contiki-NG side of the NINA differential tests: the firmware's
 * driver (contiki/lib/nina: the protothreads, compiled as the firmware
 * compiles them) on the platform's interrupt executors, level timers and
 * wakers (contiki/platform) and the queued lock (contiki/lib/fair-mutex),
 * on the fakes' NVIC and TIMER.  Its two boundaries are the simulated
 * module here (sim.h):
 *
 *   nina_bus_contiki.h   SPI1 and the lines: the module's; a transfer of
 *                        64 bytes or more runs "by DMA": the protothread
 *                        waits on a level timer for the transfer's end
 *   nina_os_contiki.h    each wait's start records the call (as the
 *                        reference's blocking call does) and sets a level
 *                        timer at the time the module says it ends; the
 *                        protothread waits for it
 *
 * The errors of the module (the board's numbers) are the host's here, as
 * harness.c translates them for the reference.
 *
 * Each operation runs as a protothread that spawns the driver's, in turn
 * on the upper executor, the middle one and in a process of the main
 * loop; while it waits, the test moves the TIMER to the next level timer:
 * the transcript must be the reference's (ref.c).  After the scenarios,
 * requests from three levels at once (the queued lock).
 *
 *   contiki TRANSCRIPT   runs the scenarios (scenarios.c), then the rest
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#include "contiki.h"

#include "executor.h"
#include "fake_pico.h"
#include "nina_bus_contiki.h"
#include "nina_contiki.h"
#include "nina_os_contiki.h"
#include "scenarios.h"
#include "sim.h"
#include "test.h"
#include "wtimer.h"

extern uint64_t fake_now_us;

/* The executors' check of the stack's bottom (fault_os_stack.h). */
void fault_os_stack_check(void);

void
fault_os_stack_check(void)
{
}
/*---------------------------------------------------------------------------*/
/* The host's and the board's error numbers (harness.c's table). */
static const struct {
  int host, board;
} errnos[] = {
  { EIO, 5 }, { EAGAIN, 11 }, { ENOMEM, 12 }, { EBUSY, 16 },
  { ENODEV, 19 }, { EINVAL, 22 }, { EPROTO, 71 }, { ETIMEDOUT, 116 },
  { EALREADY, 120 }, { EMSGSIZE, 122 }, { ENOTSUP, 134 }, { ECANCELED, 140 },
  { EPERM, 1 }, { ENOENT, 2 }, { EINTR, 4 }, { EBADF, 9 },
  { EFAULT, 14 }, { ENFILE, 23 }, { EMFILE, 24 }, { EPIPE, 32 },
  { EDOM, 33 }, { ECONNRESET, 104 }, { ENOBUFS, 105 }, { EAFNOSUPPORT, 106 },
  { ENOPROTOOPT, 109 }, { ECONNREFUSED, 111 }, { EADDRINUSE, 112 }, { ECONNABORTED, 113 },
  { ENETUNREACH, 114 }, { EHOSTUNREACH, 118 }, { EDESTADDRREQ, 121 }, { EADDRNOTAVAIL, 125 },
  { EISCONN, 127 }, { ENOTCONN, 128 },
};

static int
to_host(int r)
{
  if(r >= 0) {
    return r;
  }
  for(size_t i = 0; i < sizeof(errnos) / sizeof(errnos[0]); i++) {
    if(errnos[i].board == -r) {
      return -errnos[i].host;
    }
  }
  abort();
}
/*---------------------------------------------------------------------------*/
static long
to_board(long r)
{
  if(r >= 0) {
    return r;
  }
  for(size_t i = 0; i < sizeof(errnos) / sizeof(errnos[0]); i++) {
    if(errnos[i].host == -r) {
      return -errnos[i].board;
    }
  }
  abort();
}
/* nina_bus_contiki.h --------------------------------------------------------- */

int
nina_bus_initialize(void)
{
  return to_host(sim_bus_initialize());
}
/*---------------------------------------------------------------------------*/
int
nina_bus_pin_configure(enum nina_bus_pin pin, enum nina_bus_pin_mode mode)
{
  return to_host(sim_pin_configure((int)pin, (int)mode));
}
/*---------------------------------------------------------------------------*/
int
nina_bus_pin_set(enum nina_bus_pin pin, int value)
{
  return to_host(sim_pin_set((int)pin, value));
}
/*---------------------------------------------------------------------------*/
int
nina_bus_pin_get(enum nina_bus_pin pin)
{
  return to_host(sim_pin_get((int)pin));
}
/*---------------------------------------------------------------------------*/
int
nina_bus_select(void)
{
  return to_host(sim_select());
}
/*---------------------------------------------------------------------------*/
void
nina_bus_deselect(void)
{
  sim_deselect();
}
/*---------------------------------------------------------------------------*/
int
nina_bus_transceive(const uint8_t *tx, uint8_t *rx, size_t len)
{
  return to_host(sim_transceive(tx, rx, len));
}
/*---------------------------------------------------------------------------*/
/* The "DMA": the transfer's end on a level timer. */
static struct wtimer dma_timer;
static bool dma_pending;
/* Transfers that went "by DMA" (the threshold's check). */
static unsigned long dma_count;

int
nina_bus_transceive_start(const uint8_t *tx, uint8_t *rx, size_t len)
{
  uint64_t end;
  int ret;

  if(len < 64) {
    return nina_bus_transceive(tx, rx, len);
  }
  CHECK(!dma_pending);
  ret = sim_transceive_begin(tx, rx, len, &end);
  if(ret) {
    return to_host(ret);
  }
  dma_count++;
  dma_pending = true;
  wtimer_set(&dma_timer, end);
  return NINA_BUS_PENDING;
}
/*---------------------------------------------------------------------------*/
bool
nina_bus_transceive_done(void)
{
  return wtimer_expired(&dma_timer);
}
/*---------------------------------------------------------------------------*/
int
nina_bus_transceive_end(void)
{
  CHECK(dma_pending);
  wtimer_stop(&dma_timer);
  dma_pending = false;
  return 0;
}
/* nina_os_contiki.h ---------------------------------------------------------- */

int64_t
nina_os_uptime_ms(void)
{
  return sim_uptime_ms();
}
/*---------------------------------------------------------------------------*/
static void
wait_at(struct nina_os_wait *w, uint64_t at)
{
  wtimer_set(&w->timer, at);
}
/*---------------------------------------------------------------------------*/
void
nina_os_sleep_us_start(struct nina_os_wait *w, uint32_t us)
{
  wait_at(w, sim_sleep_us_begin(us));
}
/*---------------------------------------------------------------------------*/
void
nina_os_sleep_ms_start(struct nina_os_wait *w, uint32_t ms)
{
  wait_at(w, sim_sleep_ms_begin(ms));
}
/*---------------------------------------------------------------------------*/
int
nina_os_ready_start(void)
{
  return to_host(sim_ready_start());
}
/*---------------------------------------------------------------------------*/
void
nina_os_ready_arm(int desired)
{
  sim_ready_arm(desired);
}
/*---------------------------------------------------------------------------*/
void
nina_os_ready_wait_start(struct nina_os_wait *w, uint32_t ms)
{
  wait_at(w, sim_ready_wait_begin(ms));
}
/*---------------------------------------------------------------------------*/
void
nina_os_ready_disarm(void)
{
  sim_ready_disarm();
}
/*---------------------------------------------------------------------------*/
int
nina_os_event_start(void)
{
  return to_host(sim_event_start());
}
/*---------------------------------------------------------------------------*/
uint32_t
nina_os_event_seq(void)
{
  return sim_event_seq();
}
/*---------------------------------------------------------------------------*/
void
nina_os_event_wait_start(struct nina_os_wait *w, uint32_t seq, uint32_t ms)
{
  wait_at(w, sim_event_wait_begin(seq, ms));
}
/*---------------------------------------------------------------------------*/
void
nina_os_wifi_post(void)
{
  sim_wifi_post();
}
/*---------------------------------------------------------------------------*/
void
nina_os_wifi_wait_start(struct nina_os_wait *w, uint32_t ms)
{
  wait_at(w, sim_wifi_wait_begin(ms));
}
/*---------------------------------------------------------------------------*/
bool
nina_os_wait_done(struct nina_os_wait *w)
{
  return wtimer_expired(&w->timer);
}
/*---------------------------------------------------------------------------*/
void
nina_os_wait_end(struct nina_os_wait *w)
{
  wtimer_stop(&w->timer);
  CHECK(fake_now_us == w->timer.at_us || w->timer.at_us < fake_now_us);
}
/* The Wi-Fi operations' callbacks and hooks ---------------------------------- */

static int
c_ip_set(const uint8_t *addr, const uint8_t *netmask, const uint8_t *gateway)
{
  return to_host(sim_ip_set(addr, netmask, gateway));
}
/*---------------------------------------------------------------------------*/
static void
c_link_up(void)
{
  sim_link_up();
}
/*---------------------------------------------------------------------------*/
static void
c_link_down(const uint8_t *addr)
{
  sim_link_down(addr);
}
/*---------------------------------------------------------------------------*/
static void
c_connect_result(int status)
{
  sim_connect_result((int)to_board(status));
}
/*---------------------------------------------------------------------------*/
static void
c_disconnected(enum nina_wifi_disconnect_reason reason)
{
  sim_disconnected((int)reason);
}
/*---------------------------------------------------------------------------*/
static const struct nina_wifi_ops c_ops = {
  .ip_set = c_ip_set,
  .link_up = c_link_up,
  .link_down = c_link_down,
  .connect_result = c_connect_result,
  .disconnected = c_disconnected,
};

static void
c_scan_cb(void *arg, int status, const struct nina_wifi_scan_result *r)
{
  (void)arg;
  if(r) {
    sim_scan_result((int)to_board(status), true, r->ssid, r->ssid_len, r->rssi,
                    r->enc_type, r->bssid, r->channel);
  } else {
    sim_scan_result((int)to_board(status), false, NULL, 0, 0, 0, NULL, 0);
  }
}
/*---------------------------------------------------------------------------*/
static const struct nina_wifi_reconnect_ops c_hooks = {
  .connection_allowed = sim_hook_allowed,
  .pause = sim_hook_pause,
  .request = sim_hook_request,
};

/* The operations ------------------------------------------------------------- */

/* The state of one operation (the protothreads' states). */
static struct {
  const struct op *op;
  struct side_slot *slot;
  uint8_t *out;
  size_t *out_len;
  long ret;
  struct nina_request req;
  struct pt sub;
  struct nina_wait_call wait;
  struct nina_wait w;
  struct nina_wifi_call wifi;
  struct nina_wifi_status status;
  struct nina_wifi_connect_params params;
  struct nina_cmd cmd;
  struct nina_proto_param p[8];
  uint8_t datagram[6 + 512];
  uint32_t caps;
  uint8_t id;
  int64_t deadline, now;
  int state;
  volatile bool done;
} st;

/* nina_sock.c's connect_errno(). */
static int
connect_errno(int lwip_error)
{
  switch(lwip_error) {
  case 104:
    return ECONNRESET;
  case 113:
    return ECONNABORTED;
  case 116:
    return ETIMEDOUT;
  case 118:
    return EHOSTUNREACH;
  default:
    return ECONNREFUSED;
  }
}
/*---------------------------------------------------------------------------*/
#define CMD(pt, call) PT_SPAWN((pt), &st.cmd.pt, call)

/* The socket operations: the commands in the order of nina_sock.c's
 * functions (ref_sock.c), the sockets' own state left out (the next
 * stage's).
 */
static PT_THREAD(sock_thread(struct pt *pt))
{
  const struct op *o = st.op;
  size_t n;

  PT_BEGIN(pt);
  switch(o->kind) {
  case OP_SOCK_OPEN:
    CMD(pt, nina_cmd_open_pt(&st.cmd, o->udp));
    st.ret = st.cmd.ret;
    break;
  case OP_SOCK_POLL:
    CMD(pt, nina_cmd_poll_pt(&st.cmd, o->id));
    st.ret = st.cmd.ret;
    break;
  case OP_SOCK_ERROR:
    CMD(pt, nina_cmd_socket_error_pt(&st.cmd, o->id));
    st.ret = st.cmd.ret;
    break;
  case OP_SOCK_KEEPALIVE:
    CMD(pt, nina_cmd_keepalive_pt(&st.cmd, o->id));
    st.ret = st.cmd.ret;
    break;
  case OP_SOCK_CLOSE:
    CMD(pt, nina_cmd_close_pt(&st.cmd, o->id));
    st.ret = st.cmd.ret;
    break;
  case OP_SOCK_BIND:
    CMD(pt, nina_cmd_bind_pt(&st.cmd, o->id, o->port));
    st.ret = st.cmd.ret;
    break;
  case OP_SOCK_LISTEN:
    CMD(pt, nina_cmd_listen_pt(&st.cmd, o->id,
                               (uint8_t)(o->backlog < 1 ? 1
                 : o->backlog > 255 ? 255
                  : o->backlog)));
    st.ret = st.cmd.ret;
    break;
  case OP_SOCK_ACCEPT:
    CMD(pt, nina_cmd_accept_pt(&st.cmd, o->id, st.out, st.out + 4));
    st.ret = st.cmd.ret;
    if(st.ret < 0) {
      break;
    }
    st.id = (uint8_t)st.ret;
    CMD(pt, nina_cmd_nonblocking_pt(&st.cmd, st.id));
    if(st.cmd.ret) {
      st.ret = st.cmd.ret;
      CMD(pt, nina_cmd_close_pt(&st.cmd, st.id));
      break;
    }
    if(nina_proto_capabilities() & NINA_CAP_SOCKOPT_LEVEL) {
      CMD(pt, nina_cmd_keepalive_pt(&st.cmd, st.id));
    }
    *st.out_len = 6;
    st.ret = st.id;
    break;
  case OP_SOCK_CONNECT:
    CMD(pt, nina_cmd_connect_pt(&st.cmd, o->id, o->addr, o->port));
    st.ret = st.cmd.ret;
    if(st.ret) {
      goto failed;
    }
    /* nina_sock_connect()'s deadline, then connect_pass()'s now. */
    st.deadline = nina_os_uptime_ms() + 10000;
    st.now = nina_os_uptime_ms();
    CMD(pt, nina_cmd_poll_pt(&st.cmd, o->id));
    st.ret = st.cmd.ret;
    if(st.ret < 0) {
      goto failed;
    }
    st.state = (int)st.ret;
    if(st.state & 0x06) {  /* NINA_POLL_WRITE | NINA_POLL_ERROR */
      CMD(pt, nina_cmd_socket_error_pt(&st.cmd, o->id));
      st.ret = st.cmd.ret;
      if(st.ret < 0) {
        goto failed;
      }
      if(st.ret > 0 || (st.state & 0x04)) {
        st.ret = -connect_errno((int)st.ret);
        goto failed;
      }
      st.ret = 0;
      break;
    }
    if(st.now >= st.deadline) {
      st.ret = -ETIMEDOUT;
      goto failed;
    }
    st.ret = 1;
    break;
failed:
    CMD(pt, nina_cmd_close_pt(&st.cmd, o->id));
    break;
  case OP_SOCK_SEND:
    (void)nina_os_uptime_ms(); /* the send's deadline */
    CMD(pt, nina_cmd_send_pt(&st.cmd, o->id, o->data, o->len < 3584 ? o->len : 3584));
    st.ret = st.cmd.ret == 0 ? -EAGAIN : st.cmd.ret;
    break;
  case OP_SOCK_SENDTO:
    CMD(pt, nina_cmd_sendto_pt(&st.cmd, o->id, o->addr, o->port, o->data, o->len));
    st.ret = st.cmd.ret;
    break;
  case OP_SOCK_RECV:
    if(o->len == 0) {
      st.ret = 0;
      break;
    }
    CMD(pt, nina_cmd_recv_pt(&st.cmd, o->id, st.out, o->len < 512 ? o->len : 512));
    st.ret = st.cmd.ret;
    if(st.ret > 0) {
      *st.out_len = (size_t)st.ret;
    }
    break;
  case OP_SOCK_RECVFROM:
    CMD(pt, nina_cmd_recvfrom_pt(&st.cmd, o->id,
                                 (uint16_t)(o->len < 1 ? 1
              : o->len > 512 ? 512
                       : o->len),
                                 st.datagram));
    st.ret = st.cmd.ret;
    if(st.ret < 0) {
      break;
    }
    /* udp_recv(): the sender and what fits of the data. */
    n = (size_t)st.ret - 6 < o->len ? (size_t)st.ret - 6 : o->len;
    memcpy(st.out, st.datagram, 4);
    st.out[4] = st.datagram[5];
    st.out[5] = st.datagram[4];
    memcpy(st.out + 6, st.datagram + 6, n);
    *st.out_len = 6 + n;
    st.ret = (long)n;
    break;
  default:
    CHECK(0);
    break;
  }
  st.ret = to_board(st.ret);
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* The resolver's commands as nina_dns.c's caller sees them (ref_dns.c). */
static PT_THREAD(dns_thread(struct pt *pt))
{
  PT_BEGIN(pt);
  CMD(pt, nina_cmd_host_by_name_pt(&st.cmd, st.op->name, strlen(st.op->name), st.out));
  switch(st.cmd.ret) {
  case 0:
    *st.out_len = 4;
    st.ret = 0;
    break;
  case -ENOENT:
  case -EINVAL:
    st.ret = 1;
    break;
  case -EBADMSG:
    st.ret = 3;
    break;
  default:
    st.ret = 2;
    break;
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static void
put32(uint8_t *out, uint32_t v)
{
  memcpy(out, &v, 4);
}
/*---------------------------------------------------------------------------*/
/* One operation (side_run()'s), on the level that runs it. */
static PT_THREAD(op_thread(struct pt *pt))
{
  const struct op *o = st.op;
  uint32_t a, b;

  PT_BEGIN(pt);
  switch(o->kind) {
  case OP_REQUEST:
    for(size_t i = 0; i < o->nparams; i++) {
      st.p[i] = (struct nina_proto_param){ o->pdata[i], o->plen[i] };
    }
    PT_SPAWN(pt, &st.req.pt,
             nina_proto_request_pt(&st.req, o->cmd, o->nparams ? st.p : NULL,
                                   o->nparams, o->wide_params, o->wide_response, st.out,
                                   o->cap));
    *st.out_len = o->cap;
    st.ret = st.req.ret ? to_board(st.req.ret) : (long)st.req.out_len;
    break;
  case OP_IP_CONFIG:
    PT_SPAWN(pt, &st.req.pt, nina_proto_ip_config_pt(&st.req, st.out));
    *st.out_len = 12;
    st.ret = to_board(st.req.ret);
    break;
  case OP_PROBE:
    PT_SPAWN(pt, &st.sub, nina_proto_probe_capabilities_pt(&st.sub, &st.req, &st.caps));
    st.ret = st.caps;
    break;
  case OP_CAPS:
  case OP_WIFI_CAPS:
    if(o->kind == OP_CAPS) {
      a = nina_proto_module_capabilities();
      b = nina_proto_capabilities();
    } else {
      nina_wifi_capabilities(&a, &b);
    }
    put32(st.out, a);
    put32(st.out + 4, b);
    *st.out_len = 8;
    st.ret = 0;
    break;
  case OP_WAIT_MARK:
  case OP_WAIT:
    st.w = (struct nina_wait){ st.slot->mark, st.slot->woken };
    if(o->kind == OP_WAIT_MARK) {
      nina_wait_mark(&st.w);
    } else {
      PT_SPAWN(pt, &st.wait.pt,
               nina_wait_pt(&st.wait, &st.w, o->poll_ms,
                            o->has_deadline ? (int64_t)(SIM_START_US / 1000) +
                            o->deadline_ms
                    : INT64_MAX));
    }
    st.slot->mark = st.w.mark;
    st.slot->woken = st.w.woken;
    put32(st.out, st.slot->mark);
    st.out[4] = st.slot->woken;
    *st.out_len = 5;
    st.ret = 0;
    break;
  case OP_WAIT_EVENTS:
    st.ret = nina_wait_events();
    break;
  case OP_WIFI_INIT:
    PT_SPAWN(pt, &st.wifi.pt, nina_wifi_init_pt(&st.wifi, &c_ops, st.out));
    *st.out_len = NINA_WIFI_MAC_LEN;
    st.ret = to_board(st.wifi.ret);
    break;
  case OP_WIFI_CONNECT:
    st.params = (struct nina_wifi_connect_params){
      .ssid = o->ssid,
      .ssid_len = o->ssid_len,
      .security = (enum nina_wifi_security)o->security,
      .psk = o->psk,
      .psk_len = o->psk_len,
      .psk_is_pbkdf2 = o->pbkdf2,
    };
    PT_SPAWN(pt, &st.wifi.pt, nina_wifi_connect_pt(&st.wifi, &st.params));
    st.ret = to_board(st.wifi.ret);
    break;
  case OP_WIFI_DISCONNECT:
    PT_SPAWN(pt, &st.wifi.pt, nina_wifi_disconnect_pt(&st.wifi));
    st.ret = to_board(st.wifi.ret);
    break;
  case OP_WIFI_SCAN:
    PT_SPAWN(pt, &st.wifi.pt, nina_wifi_scan_pt(&st.wifi, c_scan_cb, NULL));
    st.ret = to_board(st.wifi.ret);
    break;
  case OP_WIFI_STATUS:
    memset(&st.status, 0, sizeof(st.status));
    PT_SPAWN(pt, &st.wifi.pt, nina_wifi_status_pt(&st.wifi, &st.status));
    scenarios_status_bytes(st.out, st.out_len, st.status.connected, st.status.ssid,
                           st.status.ssid_len, st.status.bssid, st.status.rssi);
    st.ret = to_board(st.wifi.ret);
    break;
  case OP_WIFI_FW_VERSION:
    PT_SPAWN(pt, &st.wifi.pt, nina_wifi_fw_version_pt(&st.wifi, (char *)st.out));
    *st.out_len = NINA_WIFI_FW_VERSION_SIZE;
    st.ret = to_board(st.wifi.ret);
    break;
  case OP_WIFI_ONCE:
    PT_SPAWN(pt, &st.sub, nina_wifi_once_pt(&st.sub));
    st.ret = 0;
    break;
  case OP_DNS:
    PT_SPAWN(pt, &st.sub, dns_thread(&st.sub));
    break;
  default:
    PT_SPAWN(pt, &st.sub, sock_thread(&st.sub));
    break;
  }
  st.done = true;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static EXECUTOR_TASK(upper_task, "op upper", EXECUTOR_UPPER, op_thread);
static EXECUTOR_TASK(middle_task, "op middle", EXECUTOR_MIDDLE, op_thread);

PROCESS(op_process, "op");

PROCESS_THREAD(op_process, ev, data)
{
  static struct pt pt;

  (void)ev;
  (void)data;
  PROCESS_BEGIN();
  PROCESS_PT_SPAWN(&pt, op_thread(&pt));
  PROCESS_END();
}
/*---------------------------------------------------------------------------*/
/* The main loop's processes, then the TIMER to the next level timer
 * while DONE is false.
 */
static void
run_until(volatile bool *done)
{
  for(;;) {
    uint64_t next;

    while(process_run() > 0) {
    }
    if(*done) {
      return;
    }
    next = fake_next_alarm();
    CHECK(next != UINT64_MAX);
    sim_advance_to(next);
  }
}
/*---------------------------------------------------------------------------*/
void
side_init(bool hooks)
{
  process_init();
  wtimer_init();
  executor_init();
  if(hooks) {
    nina_wifi_set_reconnect_ops(&c_hooks);
  }
}
/*---------------------------------------------------------------------------*/
long
side_run(int i, const struct op *o, struct side_slot *slot, uint8_t *out, size_t *out_len)
{
  *out_len = 0;
  st.op = o;
  st.slot = slot;
  st.out = out;
  st.out_len = out_len;
  st.ret = 0;
  st.done = false;
  switch(i % 3) {
  case 0:
    CHECK(executor_task_start(&upper_task) == 0);
    break;
  case 1:
    CHECK(executor_task_start(&middle_task) == 0);
    break;
  default:
    process_start(&op_process, NULL);
    break;
  }
  run_until(&st.done);
  while(process_run() > 0) {
  }
  CHECK(!process_is_running(&op_process));
  CHECK(!upper_task.running && !middle_task.running);
  return st.ret;
}
/* Requests from three levels at once ----------------------------------------- */

/* One requester: its request and its result. */
struct requester {
  struct nina_request req;
  uint8_t cmd;
  bool dummy;
  uint8_t out[16];
  volatile bool done;
  uint64_t done_at;
};

static struct requester rq[3];
static const uint8_t dummy_byte = NINA_DUMMY;
static const struct nina_proto_param dummy_param = { &dummy_byte, 1 };

static PT_THREAD(request_thread(struct pt *pt, struct requester *r))
{
  PT_BEGIN(pt);
  PT_SPAWN(pt, &r->req.pt,
           nina_proto_request_pt(&r->req, r->cmd, r->dummy ? &dummy_param : NULL,
                                 r->dummy ? 1 : 0, false, false, r->out, sizeof(r->out)));
  r->done = true;
  r->done_at = fake_now_us;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static PT_THREAD(rq_upper(struct pt *pt))
{
  return request_thread(pt, &rq[0]);
}
/*---------------------------------------------------------------------------*/
static PT_THREAD(rq_middle(struct pt *pt))
{
  return request_thread(pt, &rq[1]);
}
/*---------------------------------------------------------------------------*/
static EXECUTOR_TASK(rq_upper_task, "rq upper", EXECUTOR_UPPER, rq_upper);
static EXECUTOR_TASK(rq_middle_task, "rq middle", EXECUTOR_MIDDLE, rq_middle);

PROCESS(rq_process, "rq");

PROCESS_THREAD(rq_process, ev, data)
{
  static struct pt pt;

  (void)ev;
  (void)data;
  PROCESS_BEGIN();
  PROCESS_PT_SPAWN(&pt, request_thread(&pt, &rq[2]));
  PROCESS_END();
}
/*---------------------------------------------------------------------------*/
static volatile bool all_done;

/* Starts the process's request, then (while it holds the lock) the
 * middle and the upper task's: the module takes them whole, in the order
 * they came, whatever their levels.  NEVER: the module never answers the
 * process's command.
 */
static void
three_levels(bool never)
{
  pid_t pid;
  int status;

  fflush(NULL);
  pid = fork();
  CHECK(pid >= 0);
  if(pid == 0) {
    struct sim_config c;
    struct sim_module *m = malloc(sizeof(*m));
    uint8_t cmds[16];

    sim_config_default(&c);
    sim_module_default(m);
    if(never) {
      static const uint8_t x = 1;
      struct sim_reply r = sim_reply_ok1(NINA_CMD_GET_FW_VERSION, &x, 1);

      r.busy_us = SIM_NEVER;
      sim_module_override(m, NINA_CMD_GET_FW_VERSION, 0, r);
    }
    sim_install(&c, sim_module_responder, m);
    side_init(false);
    rq[2] = (struct requester){ .cmd = NINA_CMD_GET_FW_VERSION };
    rq[1] = (struct requester){ .cmd = NINA_CMD_GET_MACADDR, .dummy = true };
    rq[0] = (struct requester){ .cmd = NINA_CMD_GET_CONN_STATUS };
    process_start(&rq_process, NULL);
    while(process_run() > 0) {
    }
    CHECK(!rq[2].done);
    CHECK(executor_task_start(&rq_middle_task) == 0);
    CHECK(!rq[1].done);
    CHECK(executor_task_start(&rq_upper_task) == 0);
    CHECK(!rq[0].done);
    for(;;) {
      uint64_t next;

      while(process_run() > 0) {
      }
      if(rq[0].done && rq[1].done && rq[2].done) {
        break;
      }
      next = fake_next_alarm();
      CHECK(next != UINT64_MAX);
      sim_advance_to(next);
    }
    CHECK(rq[2].done_at <= rq[1].done_at && rq[1].done_at <= rq[0].done_at);
    if(never) {
      /* 10 s for the reply, then 2 s of READY inactive each. */
      CHECK(rq[2].req.ret == -ETIMEDOUT);
      CHECK(rq[1].req.ret == -ETIMEDOUT && rq[0].req.ret == -ETIMEDOUT);
      CHECK(rq[0].done_at - SIM_START_US >= 760000 + 10000000 + 4000000);
      CHECK(sim_commands(cmds, sizeof(cmds)) == 1 && cmds[0] == 0x37);
    } else {
      CHECK(rq[2].req.ret == 0 && rq[2].req.out_len == 8);
      CHECK(memcmp(rq[2].out, "3.0.2-p7", 8) == 0);
      CHECK(rq[1].req.ret == 0 && rq[1].req.out_len == 6);
      CHECK(rq[1].out[0] == 0x24 && rq[1].out[5] == 0x33);
      CHECK(rq[0].req.ret == 0 && rq[0].req.out_len == 1);
      CHECK(rq[0].out[0] == NINA_WL_CONNECTED);
      CHECK(sim_commands(cmds, sizeof(cmds)) == 3);
      CHECK(cmds[0] == 0x37 && cmds[1] == 0x22 && cmds[2] == 0x20);
    }
    exit(0);
  }
  CHECK(waitpid(pid, &status, 0) == pid);
  CHECK(WIFEXITED(status) && WEXITSTATUS(status) == 0);
}
/*---------------------------------------------------------------------------*/
/* A transfer of 64 bytes or more goes "by DMA", a shorter one polled. */
static void
dma_threshold(void)
{
  pid_t pid;
  int status;

  fflush(NULL);
  pid = fork();
  CHECK(pid >= 0);
  if(pid == 0) {
    static uint8_t out[4200];
    static const uint8_t three = 3;
    static uint8_t data[200];
    struct sim_config c;
    struct sim_module *m = malloc(sizeof(*m));
    struct side_slot slot = { 0 };
    struct op o = { .kind = OP_REQUEST,
                    .cmd = NINA_CMD_SOCKET_SEND,
                    .nparams = 2,
                    .pdata = { &three, data },
                    .wide_params = true,
                    .cap = 2 };
    size_t len;

    sim_config_default(&c);
    sim_module_default(m);
    sim_install(&c, sim_module_responder, m);
    side_init(false);
    o.plen[0] = 1;
    o.plen[1] = 63;
    (void)side_run(0, &o, &slot, out, &len);
    CHECK(dma_count == 0);
    o.plen[1] = 64;
    (void)side_run(1, &o, &slot, out, &len);
    CHECK(dma_count == 1);
    o.plen[1] = 200;
    (void)side_run(2, &o, &slot, out, &len);
    CHECK(dma_count == 2);
    exit(0);
  }
  CHECK(waitpid(pid, &status, 0) == pid);
  CHECK(WIFEXITED(status) && WEXITSTATUS(status) == 0);
}
/*---------------------------------------------------------------------------*/
int
main(int argc, char **argv)
{
  CHECK(argc == 2);
  scenarios_run(argv[1]);
  three_levels(false);
  three_levels(true);
  scenarios_ok("nina contiki: requests from three levels at once");
  dma_threshold();
  scenarios_ok("nina contiki: the transfers by DMA");
  return scenarios_done();
}
/*---------------------------------------------------------------------------*/
