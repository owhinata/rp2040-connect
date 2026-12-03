/* SPDX-License-Identifier: Apache-2.0 */
/* The NINA-W102 SPI protocol of the other builds
 * (common/drivers/nina/internal/nina_proto.c) with its waits as
 * protothreads (include/nina_contiki.h): the same framing, checks, limits,
 * order of the bus and line calls and results, step by step.
 *
 *   nina_proto.c                    here
 *   nina_os_lock()                  nina_lock, a queued lock (contiki/lib/
 *                                   fair-mutex): the requests of every
 *                                   level in the order they came
 *   wait_ready(), wait_ready_irq()  wait_ready_pt() on the request's state
 *                                   (nina_os_ready_wait_start() for the
 *                                   time left, or nina_os_sleep_us_start()
 *                                   of 100 us)
 *   init_nina()                     init_nina_pt() (its sleeps)
 *   transfer()                      the same: one byte, polled
 *                                   (nina_bus_transceive())
 *   transfer_write(),               xfer_pt(): nina_bus_transceive_start()
 *   transfer_read()                 and, when the board's DMA runs, the
 *                                   wait for its end
 *   find_start()                    the same (single bytes)
 *   nina_proto_request()            nina_proto_request_pt()
 *   command(), nina_proto_ip_config nina_proto_ip_config_pt() (command()'s
 *                                   one use: 0x21 with the dummy byte)
 *   nina_proto_probe_capabilities() nina_proto_probe_capabilities_pt()
 *
 * The state across the waits is the caller's struct nina_request; the
 * module's state (reset done, READY's interrupt, capabilities) is static,
 * changed by the lock's holder only, as in the other builds.
 */

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "contiki.h"

#include "fair_mutex.h"
#include "nina_bus_contiki.h"
#include "nina_contiki.h"
#include "nina_os_contiki.h"
#include "nina_proto.h"
#include "nina_wait.h"

#ifndef MIN
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#endif

/* How often the module's ready line is sampled while waiting for it. */
#define NINA_READY_POLL_US 100

static struct fair_mutex nina_lock = FAIR_MUTEX_INIT;

static bool initialized;

/* nina_os_ready_start() succeeded (init_nina_pt()). */
static bool ready_irq;

/* transfer_read()'s bytes clocked out. */
static const uint8_t dummy_bytes[128] = {[0 ... 127] = NINA_DUMMY };

/* wait_ready(R->desired, R->timeout_ms) on R->sub: R->value 0 or a
 * negative errno.  With READY's interrupt (wait_ready_irq()): the same
 * deadline and results as the sampling; READY is read once more after the
 * last wait, so a module that gets ready at the deadline is not missed.
 */
static PT_THREAD(wait_ready_pt(struct nina_request *r))
{
  struct pt *pt = &r->sub;
  int64_t now;

  PT_BEGIN(pt);
  if(ready_irq) {
    r->deadline = nina_os_uptime_ms() + r->timeout_ms;
    nina_os_ready_arm(r->desired);
    for(;;) {
      r->value = nina_bus_pin_get(NINA_BUS_PIN_READY);
      if(r->value < 0 || r->value == r->desired) {
        break;
      }
      now = nina_os_uptime_ms();
      if(now >= r->deadline) {
        r->value = -ETIMEDOUT;
        break;
      }
      NINA_OS_WAIT(
        pt, &r->wait,
        nina_os_ready_wait_start(&r->wait, (uint32_t)(r->deadline - now)));
    }
    nina_os_ready_disarm();
    if(r->value > 0) {
      r->value = 0;
    }
    PT_EXIT(pt);
  }
  r->deadline = nina_os_uptime_ms() + r->timeout_ms;
  do {
    r->value = nina_bus_pin_get(NINA_BUS_PIN_READY);
    if(r->value < 0) {
      PT_EXIT(pt);
    }
    if(r->value == r->desired) {
      r->value = 0;
      PT_EXIT(pt);
    }
    NINA_OS_WAIT(pt, &r->wait, nina_os_sleep_us_start(&r->wait, NINA_READY_POLL_US));
  } while(nina_os_uptime_ms() < r->deadline);
  r->value = -ETIMEDOUT;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* Waits in PT for READY at DESIRED, at most MS: R->value. */
#define WAIT_READY(pt, r, d, ms) \
        do { \
          (r)->desired = (d); \
          (r)->timeout_ms = (ms); \
          PT_SPAWN((pt), &(r)->sub, wait_ready_pt(r)); \
        } while(0)

/* init_nina() on R->sub: R->value. */
static PT_THREAD(init_nina_pt(struct nina_request *r))
{
  struct pt *pt = &r->sub;
  int ret;

  PT_BEGIN(pt);
  r->value = 0;
  if(initialized) {
    PT_EXIT(pt);
  }
  ret = nina_bus_initialize();
  if(ret) {
    r->value = ret;
    PT_EXIT(pt);
  }
  if((ret = nina_bus_pin_configure(NINA_BUS_PIN_CS, NINA_BUS_PIN_OUTPUT_INACTIVE)) ||
     (ret = nina_bus_pin_configure(NINA_BUS_PIN_READY, NINA_BUS_PIN_INPUT)) ||
     (ret = nina_bus_pin_configure(NINA_BUS_PIN_IRQ, NINA_BUS_PIN_OUTPUT_HIGH)) ||
     (ret = nina_bus_pin_configure(NINA_BUS_PIN_RESET, NINA_BUS_PIN_OUTPUT_ACTIVE))) {
    r->value = ret;
    PT_EXIT(pt);
  }
  NINA_OS_WAIT(pt, &r->wait, nina_os_sleep_ms_start(&r->wait, 10));
  if((ret = nina_bus_pin_set(NINA_BUS_PIN_RESET, 0))) {
    r->value = ret;
    PT_EXIT(pt);
  }
  NINA_OS_WAIT(pt, &r->wait, nina_os_sleep_ms_start(&r->wait, 750));
  if((ret = nina_bus_pin_set(NINA_BUS_PIN_IRQ, 0)) ||
     (ret = nina_bus_pin_configure(NINA_BUS_PIN_IRQ, NINA_BUS_PIN_INPUT))) {
    r->value = ret;
    PT_EXIT(pt);
  }
  /* Once: initialized stays true from here on. */
  ready_irq = nina_os_ready_start() == 0;
  initialized = true;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static int
transfer(uint8_t tx, uint8_t *rx)
{
  return nina_bus_transceive(&tx, rx, 1);
}
/*---------------------------------------------------------------------------*/
/* transfer_write(R->data, R->left) when R->data, else transfer_read(R->rx,
 * R->left) in chunks of 128 bytes, on R->sub: R->value.  The caller keeps
 * NINA's chip select asserted across them.
 */
static PT_THREAD(xfer_pt(struct nina_request *r))
{
  struct pt *pt = &r->sub;
  int ret;

  PT_BEGIN(pt);
  r->value = 0;
  while(r->left) {
    r->chunk = r->data ? r->left : MIN(r->left, sizeof(dummy_bytes));
    ret = nina_bus_transceive_start(r->data ? r->data : dummy_bytes, r->rx, r->chunk);
    if(ret == NINA_BUS_PENDING) {
      PT_WAIT_UNTIL(pt, nina_bus_transceive_done());
      ret = nina_bus_transceive_end();
    }
    if(ret) {
      r->value = ret;
      break;
    }
    if(r->rx) {
      r->rx += r->chunk;
    }
    r->left -= r->chunk;
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* transfer_write(DATA, LEN) in PT: R->value. */
#define TRANSFER_WRITE(pt, r, d, n) \
        do { \
          (r)->data = (d); \
          (r)->rx = NULL; \
          (r)->left = (n); \
          PT_SPAWN((pt), &(r)->sub, xfer_pt(r)); \
        } while(0)

/* transfer_read(BUF, LEN) in PT: R->value. */
#define TRANSFER_READ(pt, r, buf, n) \
        do { \
          (r)->data = NULL; \
          (r)->rx = (buf); \
          (r)->left = (n); \
          PT_SPAWN((pt), &(r)->sub, xfer_pt(r)); \
        } while(0)

/* The START search of an answer, CS asserted: up to 1000 bytes until START
 * (0).  The firmware's error reply, 0xEF 0x00 0xEE (padded to 4 bytes),
 * answers a command it does not have: -ENOTSUP once its two other bytes
 * are read, -EPROTO if they are not those.  -EPROTO when START never
 * comes, or the transfer's error.
 */
static int
find_start(void)
{
  uint8_t c = 0, rest[2];
  int ret;

  for(size_t i = 0; i < 1000; i++) {
    ret = transfer(NINA_DUMMY, &c);
    if(ret) {
      return ret;
    }
    if(c == NINA_START) {
      return 0;
    }
    if(c == NINA_ERR) {
      if((ret = transfer(NINA_DUMMY, &rest[0])) ||
         (ret = transfer(NINA_DUMMY, &rest[1]))) {
        return ret;
      }
      return rest[0] == 0x00 && rest[1] == NINA_END ? -ENOTSUP : -EPROTO;
    }
  }
  return -EPROTO;
}
/*---------------------------------------------------------------------------*/
/* One byte out if the request has no error yet (nina_proto_request()'s
 * SEND_BYTE()).
 */
#define SEND_BYTE(r, v) \
        do { \
          if(!(r)->ret) { \
            (r)->ret = transfer((v), &(r)->c); \
            (r)->sent++; \
          } \
        } while(0)

/* Socket commands use 16-bit parameter lengths; regular commands use 8-bit. */
/* *INDENT-OFF* */
PT_THREAD(nina_proto_request_pt(struct nina_request *r, uint8_t cmd,
                                const struct nina_proto_param *params, size_t nparams,
                                bool wide_params, bool wide_response, uint8_t *out, size_t cap))
/* *INDENT-ON* */
{
  struct pt *pt = &r->pt;
  size_t i;

  PT_BEGIN(pt);
  r->cmd = cmd;
  r->params = params;
  r->nparams = (uint8_t)nparams;
  r->wide_params = wide_params;
  r->wide_response = wide_response;
  r->out = out;
  r->cap = cap;
  r->c = 0;
  r->sent = 0;
  r->len = 0;
  r->total = 0;
  /* accept and recvfrom answer with three parameters. */
  r->response_count =
    cmd == NINA_CMD_SOCKET_ACCEPT || cmd == NINA_CMD_SOCKET_RECVFROM ? 3 : 1;
  r->ret = 0;
  if(nparams > 6 || !out) {
    r->ret = -EINVAL;
    PT_EXIT(pt);
  }
  for(i = 0; i < nparams; i++) {
    if((!params[i].data && params[i].len) ||
       params[i].len > (wide_params ? 65535 : 255)) {
      r->ret = -EINVAL;
      PT_EXIT(pt);
    }
  }
  FAIR_MUTEX_LOCK(pt, &nina_lock, &r->waiter);
  PT_SPAWN(pt, &r->sub, init_nina_pt(r));
  r->ret = r->value;
  if(!r->ret) {
    WAIT_READY(pt, r, 1, 2000);
    r->ret = r->value;
  }
  if(!r->ret) {
    r->ret = nina_bus_select();
  }
  if(!r->ret) {
    WAIT_READY(pt, r, 0, 20);
    r->ret = r->value;
    SEND_BYTE(r, NINA_START);
    SEND_BYTE(r, r->cmd);
    SEND_BYTE(r, r->nparams);
    for(r->i = 0; !r->ret && r->i < r->nparams; r->i++) {
      if(r->wide_params) {
        SEND_BYTE(r, r->params[r->i].len >> 8);
      }
      SEND_BYTE(r, r->params[r->i].len & 0xff);
      if(!r->ret) {
        TRANSFER_WRITE(pt, r, r->params[r->i].data, r->params[r->i].len);
        r->ret = r->value;
        r->sent += r->params[r->i].len;
      }
    }
    SEND_BYTE(r, NINA_END);
    while(!r->ret && r->sent % 4) {
      SEND_BYTE(r, NINA_DUMMY);
    }
    nina_bus_deselect();
  }
  if(!r->ret) {
    WAIT_READY(pt, r, 1, 10000);
    r->ret = r->value;
  }
  if(!r->ret) {
    r->ret = nina_bus_select();
  }
  if(!r->ret) {
    WAIT_READY(pt, r, 0, 20);
    r->ret = r->value;
    if(!r->ret) {
      r->ret = find_start();
    }
    if(!r->ret) {
      r->ret = transfer(NINA_DUMMY, &r->c);
      if(!r->ret && r->c != (r->cmd | NINA_REPLY)) {
        r->ret = -EPROTO;
      }
    }
    if(!r->ret) {
      r->ret = transfer(NINA_DUMMY, &r->c);
      if(!r->ret && r->cmd == NINA_CMD_SCAN_NETWORKS) {
        r->response_count = r->c;
      } else if(!r->ret && r->c != r->response_count) {
        r->ret = -EPROTO;
      }
    }
    for(r->j = 0; !r->ret && r->j < r->response_count; r->j++) {
      r->len = 0;
      if(r->wide_response) {
        r->ret = transfer(NINA_DUMMY, &r->c);
        r->len = (size_t)r->c << 8;
      }
      if(!r->ret) {
        r->ret = transfer(NINA_DUMMY, &r->c);
        r->len |= r->c;
        if(r->cmd == NINA_CMD_SCAN_NETWORKS &&
           (r->len > 32 || r->total == r->cap)) {
          r->ret = -EMSGSIZE;
        }
        if(!r->ret && r->cmd == NINA_CMD_SCAN_NETWORKS) {
          r->out[r->total++] = r->len;
        }
        if(r->len > r->cap - r->total ||
           (r->cmd == NINA_CMD_SOCKET_ACCEPT &&
            r->len != (r->j == 0 ? 1 : (r->j == 1 ? 4 : 2))) ||
           (r->cmd == NINA_CMD_SOCKET_RECVFROM && r->j < 2 &&
            r->len != (r->j == 0 ? 4 : 2))) {
          r->ret = -EMSGSIZE;
        }
      }
      if(!r->ret) {
        TRANSFER_READ(pt, r, r->out + r->total, r->len);
        r->ret = r->value;
        r->total += r->len;
      }
    }
    if(!r->ret) {
      r->ret = transfer(NINA_DUMMY, &r->c);
      if(!r->ret && r->c != NINA_END) {
        r->ret = -EPROTO;
      }
    }
    nina_bus_deselect();
  }
  if(!r->ret) {
    r->out_len = r->total;
  }
  fair_mutex_unlock(&nina_lock);
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* command()'s bytes for its one use: 0x21 with one parameter, the dummy
 * byte, padded to 4 bytes.
 */
static const uint8_t ip_config_command[8] = {
  NINA_START, NINA_CMD_GET_IPADDR, 1, 1, NINA_DUMMY, NINA_END, NINA_DUMMY, NINA_DUMMY,
};

/* nina_proto_ip_config() with command(NINA_CMD_GET_IPADDR, &dummy, 1, NULL,
 * 0, data, 12, &len): its reply is three parameters of 4 bytes, and the
 * module gets 2 s for it.
 */
PT_THREAD(nina_proto_ip_config_pt(struct nina_request *r, uint8_t data[12]))
{
  struct pt *pt = &r->pt;

  PT_BEGIN(pt);
  r->out = data;
  r->cap = 12;
  r->len = 0;
  FAIR_MUTEX_LOCK(pt, &nina_lock, &r->waiter);
  PT_SPAWN(pt, &r->sub, init_nina_pt(r));
  r->ret = r->value;
  if(r->ret) {
    goto unlock;
  }
  WAIT_READY(pt, r, 1, 2000); /* active-low ready */
  r->ret = r->value;
  if(r->ret) {
    goto unlock;
  }
  r->ret = nina_bus_select();
  if(r->ret) {
    goto unlock;
  }
  WAIT_READY(pt, r, 0, 20);
  r->ret = r->value;
  if(!r->ret) {
    TRANSFER_WRITE(pt, r, ip_config_command, sizeof(ip_config_command));
    r->ret = r->value;
  }
  nina_bus_deselect();
  if(r->ret) {
    goto unlock;
  }
  WAIT_READY(pt, r, 1, 2000);
  r->ret = r->value;
  if(r->ret) {
    goto unlock;
  }
  r->ret = nina_bus_select();
  if(r->ret) {
    goto unlock;
  }
  WAIT_READY(pt, r, 0, 20);
  r->ret = r->value;
  if(!r->ret) {
    r->ret = find_start();
  }
  if(!r->ret) {
    r->ret = transfer(NINA_DUMMY, &r->c);
    if(!r->ret && r->c != (NINA_CMD_GET_IPADDR | NINA_REPLY)) {
      r->ret = -EPROTO;
    }
  }
  if(!r->ret) {
    r->ret = transfer(NINA_DUMMY, &r->c);
    if(!r->ret && r->c != 3) {
      r->ret = -EPROTO;
    }
  }
  for(r->j = 0; !r->ret && r->j < 3; r->j++) {
    r->ret = transfer(NINA_DUMMY, &r->c);
    if(!r->ret && (r->len + r->c > r->cap || r->c != 4)) {
      r->ret = -EMSGSIZE;
    }
    if(!r->ret) {
      TRANSFER_READ(pt, r, r->out + r->len, r->c);
      r->ret = r->value;
      r->len += r->c;
    }
  }
  if(!r->ret) {
    r->ret = transfer(NINA_DUMMY, &r->c);
    if(!r->ret && r->c != NINA_END) {
      r->ret = -EPROTO;
    }
  }
  nina_bus_deselect();
  if(!r->ret && r->len != 12) {
    r->ret = -EPROTO;
  }
unlock:
  fair_mutex_unlock(&nina_lock);
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* The answer of 0x6A (nina_proto.h).  Written once by the probe; a 32-bit
 * store, read without a lock (0 until then: the 3.0.2 behaviour).
 */
static bool caps_probed;
static volatile uint32_t caps_module, caps_used;
/* The probe's answer (one probe asks the module). */
static uint8_t caps_value[4];

/* *INDENT-OFF* */
PT_THREAD(nina_proto_probe_capabilities_pt(struct pt *pt, struct nina_request *r, uint32_t *caps))
/* *INDENT-ON* */
{
  uint32_t bits = 0;

  PT_BEGIN(pt);
  if(caps_probed) {
    *caps = caps_used;
    PT_EXIT(pt);
  }
  caps_probed = true;
  /* One parameter of 4 bytes, little endian.  An older firmware answers
   * 0xEF (-ENOTSUP): no capabilities.
   */
  PT_SPAWN(pt, &r->pt,
           nina_proto_request_pt(r, NINA_CMD_GET_CAPABILITIES, NULL, 0, false, false,
                                 caps_value, sizeof(caps_value)));
  if(!r->ret && r->out_len == sizeof(caps_value)) {
    bits = (uint32_t)caps_value[0] | ((uint32_t)caps_value[1] << 8) |
      ((uint32_t)caps_value[2] << 16) | ((uint32_t)caps_value[3] << 24);
  }
  caps_module = bits;
  bits &= NINA_CAP_KNOWN;
  if((bits & NINA_CAP_SOCKET_EVENTS) && nina_wait_start_events() != 0) {
    bits &= ~NINA_CAP_SOCKET_EVENTS;
  }
  caps_used = bits;
  *caps = bits;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
uint32_t
nina_proto_capabilities(void)
{
  return caps_used;
}
/*---------------------------------------------------------------------------*/
uint32_t
nina_proto_module_capabilities(void)
{
  return caps_module;
}
/*---------------------------------------------------------------------------*/
