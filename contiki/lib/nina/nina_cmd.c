/* SPDX-License-Identifier: Apache-2.0 */
/* The module's socket commands and the resolver's (include/nina_contiki.h),
 * one protothread each: the parameters, the reply's checks and the
 * results of common/drivers/nina/nina_sock.c (cmd1(), open_locked(),
 * set_nonblocking(), set_option(), set_keepalive(), socket_error(),
 * close_id() and nina_sock_close(), nina_sock_bind(), _listen(),
 * _accept(), _connect(), poll_state(), do_send(), udp_send(),
 * nina_sock_recv(), udp_recv()) and of nina_dns.c (its two commands
 * under nina_os_dns_lock()).  The socket table and its loops, which use
 * them, are the callers'.
 *
 * Each command is a static protothread on an explicit pt (the public
 * function's c->pt, or c->sub within nina_cmd_open_pt() and
 * nina_cmd_keepalive_pt()) and C's request c->req.
 */

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "contiki.h"

#include "fair_mutex.h"
#include "nina_contiki.h"
#include "nina_proto.h"
#include "nina_sock.h"

/* nina_dns.c's lock: the module's one result between 0x34 and 0x35. */
static struct fair_mutex dns_lock = FAIR_MUTEX_INIT;

/* set_nonblocking()'s lwIP FIONBIO and its value. */
static const uint8_t fionbio[4] = { 0x7e, 0x66, 0x04, 0x80 };
static const uint8_t fionbio_on[4] = { 1, 0, 0, 0 };

/* socket_error()'s SO_ERROR and its length. */
static const uint8_t so_error[4] = { 0x07, 0x10, 0, 0 };
static const uint8_t so_error_len = 4;

/* The request of C with NPARAMS of c->p, in PT: c->req.ret, .out_len. */
#define CMD_REQUEST(pt_, c, cmd, nparams, wide_params, wide_response, out, cap) \
        PT_SPAWN((pt_), &(c)->req.pt, \
                 nina_proto_request_pt(&(c)->req, (cmd), (c)->p, (nparams), (wide_params), \
                                       (wide_response), (out), (cap)))

/* cmd1(CMD, ID, ...): ID kept in c->arg[0]. */
static void
param_id(struct nina_cmd *c, uint8_t id)
{
  c->arg[0] = id;
  c->p[0] = (struct nina_proto_param){ &c->arg[0], 1 };
}
/*---------------------------------------------------------------------------*/
static void
put_le32(uint8_t *p, uint32_t v)
{
  for(int j = 0; j < 4; j++) {
    p[j] = (uint8_t)(v >> (8 * j));
  }
}
/*---------------------------------------------------------------------------*/
static PT_THREAD(socket_cmd(struct pt *pt, struct nina_cmd *c, bool udp))
{
  PT_BEGIN(pt);
  c->arg[0] = udp ? 2 : 1;
  c->arg[1] = udp ? 17 : 6;
  c->p[0] = (struct nina_proto_param){ &c->arg[0], 1 };
  c->p[1] = (struct nina_proto_param){ &c->arg[1], 1 };
  CMD_REQUEST(pt, c, NINA_CMD_SOCKET_SOCKET, 2, false, false, c->reply, 1);
  if(c->req.ret || c->req.out_len != 1 || c->reply[0] == NINA_NO_SOCKET) {
    c->ret = c->req.ret ? c->req.ret : -ENFILE;
    PT_EXIT(pt);
  }
  c->ret = c->reply[0];
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static PT_THREAD(nonblocking_cmd(struct pt *pt, struct nina_cmd *c, uint8_t id))
{
  PT_BEGIN(pt);
  param_id(c, id);
  c->p[1] = (struct nina_proto_param){ fionbio, sizeof(fionbio) };
  c->p[2] = (struct nina_proto_param){ fionbio_on, sizeof(fionbio_on) };
  CMD_REQUEST(pt, c, NINA_CMD_SOCKET_IOCTL, 3, false, false, c->reply, 4);
  c->ret = c->req.ret ? c->req.ret : (c->req.out_len == 4 ? 0 : -EIO);
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static PT_THREAD(setsockopt_cmd(struct pt *pt, struct nina_cmd *c, uint8_t id, uint32_t level,
                                uint32_t name, uint32_t value))
{
  PT_BEGIN(pt);
  param_id(c, id);
  put_le32(&c->arg[1], name);
  put_le32(&c->arg[5], value);
  put_le32(&c->arg[9], level);
  c->p[1] = (struct nina_proto_param){ &c->arg[1], 4 };
  c->p[2] = (struct nina_proto_param){ &c->arg[5], 4 };
  c->p[3] = (struct nina_proto_param){ &c->arg[9], 4 };
  CMD_REQUEST(pt, c, NINA_CMD_SOCKET_SETSOCKOPT, 4, false, false, c->reply, 1);
  c->ret = c->req.ret ? c->req.ret : (c->req.out_len == 1 && c->reply[0] == 1 ? 0 : -EIO);
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static PT_THREAD(close_cmd(struct pt *pt, struct nina_cmd *c, uint8_t id))
{
  PT_BEGIN(pt);
  param_id(c, id);
  CMD_REQUEST(pt, c, NINA_CMD_SOCKET_CLOSE, 1, false, false, c->reply, 1);
  c->ret = c->req.ret;
  if(!c->ret && (c->req.out_len != 1 || c->reply[0] != 1)) {
    c->ret = -EIO;
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_cmd_socket_pt(struct nina_cmd *c, bool udp))
{
  return socket_cmd(&c->pt, c, udp);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_cmd_nonblocking_pt(struct nina_cmd *c, uint8_t id))
{
  return nonblocking_cmd(&c->pt, c, id);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_cmd_open_pt(struct nina_cmd *c, bool udp))
{
  struct pt *pt = &c->pt;

  PT_BEGIN(pt);
  PT_SPAWN(pt, &c->sub, socket_cmd(&c->sub, c, udp));
  if(c->ret < 0) {
    PT_EXIT(pt);
  }
  c->i = (uint8_t)c->ret;
  PT_SPAWN(pt, &c->sub, nonblocking_cmd(&c->sub, c, c->i));
  if(c->ret) {
    /* close_id(): its answer dropped. */
    c->value = c->ret;
    PT_SPAWN(pt, &c->sub, close_cmd(&c->sub, c, c->i));
    c->ret = c->value;
    PT_EXIT(pt);
  }
  c->ret = c->i;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_cmd_setsockopt_pt(struct nina_cmd *c, uint8_t id, uint32_t level, uint32_t name,
                                 uint32_t value))
{
  return setsockopt_cmd(&c->pt, c, id, level, name, value);
}
/*---------------------------------------------------------------------------*/
/* set_keepalive()'s options in their order: the times first, so that it
 * is not turned on with lwIP's (7200 s, 75 s, 9).
 */
static const struct {
  uint32_t level, name, value;
} keepalive[4] = {
  { NINA_IPPROTO_TCP, NINA_TCP_KEEPIDLE, NINA_KEEPALIVE_IDLE_S },
  { NINA_IPPROTO_TCP, NINA_TCP_KEEPINTVL, NINA_KEEPALIVE_INTERVAL_S },
  { NINA_IPPROTO_TCP, NINA_TCP_KEEPCNT, NINA_KEEPALIVE_COUNT },
  { NINA_SOL_SOCKET, NINA_SO_KEEPALIVE, 1 },
};

PT_THREAD(nina_cmd_keepalive_pt(struct nina_cmd *c, uint8_t id))
{
  struct pt *pt = &c->pt;

  PT_BEGIN(pt);
  c->ret = 0;
  for(c->i = 0; !c->ret && c->i < 4; c->i++) {
    PT_SPAWN(pt, &c->sub,
             setsockopt_cmd(&c->sub, c, id, keepalive[c->i].level, keepalive[c->i].name,
                            keepalive[c->i].value));
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_cmd_socket_error_pt(struct nina_cmd *c, uint8_t id))
{
  struct pt *pt = &c->pt;

  PT_BEGIN(pt);
  param_id(c, id);
  c->p[1] = (struct nina_proto_param){ so_error, sizeof(so_error) };
  c->p[2] = (struct nina_proto_param){ &so_error_len, 1 };
  CMD_REQUEST(pt, c, NINA_CMD_SOCKET_GETSOCKOPT, 3, false, false, c->reply, 4);
  if(c->req.ret || c->req.out_len != 4) {
    c->ret = c->req.ret ? c->req.ret : -EIO;
    PT_EXIT(pt);
  }
  c->ret = c->reply[0] | (c->reply[1] << 8) | (c->reply[2] << 16) | ((int)c->reply[3] << 24);
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_cmd_close_pt(struct nina_cmd *c, uint8_t id))
{
  return close_cmd(&c->pt, c, id);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_cmd_bind_pt(struct nina_cmd *c, uint8_t id, const uint8_t port[2]))
{
  struct pt *pt = &c->pt;

  PT_BEGIN(pt);
  param_id(c, id);
  memcpy(&c->arg[1], port, 2);
  c->p[1] = (struct nina_proto_param){ &c->arg[1], 2 };
  CMD_REQUEST(pt, c, NINA_CMD_SOCKET_BIND, 2, false, false, c->reply, 1);
  c->ret = c->req.ret;
  if(!c->ret && (c->req.out_len != 1 || c->reply[0] != 1)) {
    c->ret = -EADDRINUSE;
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_cmd_listen_pt(struct nina_cmd *c, uint8_t id, uint8_t backlog))
{
  struct pt *pt = &c->pt;

  PT_BEGIN(pt);
  param_id(c, id);
  c->arg[1] = backlog;
  c->p[1] = (struct nina_proto_param){ &c->arg[1], 1 };
  CMD_REQUEST(pt, c, NINA_CMD_SOCKET_LISTEN, 2, false, false, c->reply, 1);
  c->ret = c->req.ret;
  if(!c->ret && (c->req.out_len != 1 || c->reply[0] != 1)) {
    c->ret = -EIO;
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_cmd_accept_pt(struct nina_cmd *c, uint8_t id, uint8_t addr[4], uint8_t port[2]))
{
  struct pt *pt = &c->pt;

  PT_BEGIN(pt);
  param_id(c, id);
  CMD_REQUEST(pt, c, NINA_CMD_SOCKET_ACCEPT, 1, false, false, c->reply, 7);
  if(c->req.ret || c->req.out_len != 7 || c->reply[0] == NINA_NO_SOCKET) {
    c->ret = c->req.ret ? c->req.ret : -EAGAIN;
    PT_EXIT(pt);
  }
  memcpy(addr, &c->reply[1], 4);
  /* The firmware returns the two bytes of its network-order integer in
   * big endian: the port in network order is them reversed.
   */
  port[0] = c->reply[6];
  port[1] = c->reply[5];
  c->ret = c->reply[0];
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_cmd_connect_pt(struct nina_cmd *c, uint8_t id, const uint8_t addr[4],
                              const uint8_t port[2]))
{
  struct pt *pt = &c->pt;

  PT_BEGIN(pt);
  param_id(c, id);
  memcpy(&c->arg[1], addr, 4);
  memcpy(&c->arg[5], port, 2);
  c->p[1] = (struct nina_proto_param){ &c->arg[1], 4 };
  c->p[2] = (struct nina_proto_param){ &c->arg[5], 2 };
  CMD_REQUEST(pt, c, NINA_CMD_SOCKET_CONNECT, 3, false, false, c->reply, 1);
  c->ret = c->req.ret;
  if(!c->ret && c->req.out_len != 1) {
    c->ret = -EPROTO;
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_cmd_poll_pt(struct nina_cmd *c, uint8_t id))
{
  struct pt *pt = &c->pt;

  PT_BEGIN(pt);
  param_id(c, id);
  CMD_REQUEST(pt, c, NINA_CMD_SOCKET_POLL, 1, false, false, c->reply, 1);
  c->ret = c->req.ret;
  if(!c->ret) {
    c->ret =
      c->req.out_len == 1 && !(c->reply[0] & NINA_POLL_FAIL) ? c->reply[0] : -EIO;
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_cmd_send_pt(struct nina_cmd *c, uint8_t id, const void *buf, size_t len))
{
  struct pt *pt = &c->pt;
  size_t written;

  PT_BEGIN(pt);
  param_id(c, id);
  c->p[1] = (struct nina_proto_param){ buf, len };
  CMD_REQUEST(pt, c, NINA_CMD_SOCKET_SEND, 2, true, false, c->reply, 2);
  if(c->req.ret) {
    c->ret = c->req.ret;
    PT_EXIT(pt);
  }
  if(c->req.out_len != 2) {
    c->ret = -EPROTO;
    PT_EXIT(pt);
  }
  written = ((size_t)c->reply[0] << 8) | c->reply[1];
  c->ret = written > c->p[1].len ? -EPROTO : (int)written;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_cmd_sendto_pt(struct nina_cmd *c, uint8_t id, const uint8_t addr[4],
                             const uint8_t port[2], const void *buf, size_t len))
{
  struct pt *pt = &c->pt;

  PT_BEGIN(pt);
  param_id(c, id);
  memcpy(&c->arg[1], addr, 4);
  memcpy(&c->arg[5], port, 2);
  c->p[1] = (struct nina_proto_param){ &c->arg[1], 4 };
  c->p[2] = (struct nina_proto_param){ &c->arg[5], 2 };
  c->p[3] = (struct nina_proto_param){ buf, len };
  CMD_REQUEST(pt, c, NINA_CMD_SOCKET_SENDTO, 4, true, false, c->reply, 2);
  if(c->req.ret) {
    c->ret = c->req.ret;
    PT_EXIT(pt);
  }
  if(c->req.out_len != 2) {
    c->ret = -EPROTO;
    PT_EXIT(pt);
  }
  /* The firmware reports every failure as zero bytes sent. */
  c->ret = (((size_t)c->reply[0] << 8) | c->reply[1]) != c->p[3].len ? -EAGAIN
                     : (int)c->p[3].len;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_cmd_recv_pt(struct nina_cmd *c, uint8_t id, void *buf, size_t len))
{
  struct pt *pt = &c->pt;

  PT_BEGIN(pt);
  param_id(c, id);
  c->arg[1] = len & 0xff;
  c->arg[2] = len >> 8;
  c->p[1] = (struct nina_proto_param){ &c->arg[1], 2 };
  CMD_REQUEST(pt, c, NINA_CMD_SOCKET_RECV, 2, false, true, buf, len);
  c->ret = c->req.ret ? c->req.ret : (int)c->req.out_len;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* *INDENT-OFF* */
PT_THREAD(nina_cmd_recvfrom_pt(struct nina_cmd *c, uint8_t id, uint16_t size, uint8_t *buf))
/* *INDENT-ON* */
{
  struct pt *pt = &c->pt;

  PT_BEGIN(pt);
  param_id(c, id);
  c->arg[1] = size & 0xff;
  c->arg[2] = size >> 8;
  c->p[1] = (struct nina_proto_param){ &c->arg[1], 2 };
  CMD_REQUEST(pt, c, NINA_CMD_SOCKET_RECVFROM, 2, false, true, buf, 6 + (size_t)size);
  if(c->req.ret || c->req.out_len < 6) {
    c->ret = c->req.ret ? c->req.ret : -EPROTO;
    PT_EXIT(pt);
  }
  c->ret = (int)c->req.out_len;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_cmd_host_by_name_pt(struct nina_cmd *c, const char *name, size_t len, uint8_t ip[4]))
{
  struct pt *pt = &c->pt;

  PT_BEGIN(pt);
  if(len > 253) {
    c->ret = -EINVAL;
    PT_EXIT(pt);
  }
  c->p[0] = (struct nina_proto_param){ (const uint8_t *)name, len };
  FAIR_MUTEX_LOCK(pt, &dns_lock, &c->waiter);
  CMD_REQUEST(pt, c, NINA_CMD_REQ_HOST_BY_NAME, 1, false, false, c->reply, 1);
  c->ret = c->req.ret;
  if(!c->ret && c->req.out_len == 1 && c->reply[0] == 1) {
    PT_SPAWN(pt, &c->req.pt,
             nina_proto_request_pt(&c->req, NINA_CMD_GET_HOST_BY_NAME, NULL, 0, false,
                                   false, ip, 4));
    c->ret = c->req.ret;
  } else if(!c->ret) {
    c->ret = -ENOENT;
  }
  fair_mutex_unlock(&dns_lock);
  if(!c->ret && c->req.out_len != 4) {
    c->ret = -EBADMSG;
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
