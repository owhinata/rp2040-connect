/* SPDX-License-Identifier: Apache-2.0 */
/* The socket commands of the reference side (ref.c): common/drivers/nina/
 * nina_sock.c as it is (with EOPNOTSUPP told from ENOTSUP, as the Embassy
 * build's harness_sock.c compiles it), each operation through the file's
 * own function on a socket of its table set up for it: open_locked(),
 * poll_state(), socket_error(), set_keepalive(), nina_sock_close(),
 * _bind(), _listen(), _accept(), _connect(), _send() and _recv().
 */

#include <errno.h>

#include "harness.h"

#undef EOPNOTSUPP
#define EOPNOTSUPP HARNESS_EOPNOTSUPP

#include "nina_sock.c"

#include "scenarios.h"
#include "test.h"

long ref_sock_run(const struct op *o, uint8_t *out, size_t *out_len);

/* A socket of the table with the module's socket O->id. */
static struct nina_sock *
table_socket(const struct op *o, bool udp, int *usock)
{
  struct nina_sock *s;

  *usock = nina_sock_create(AF_INET, udp ? SOCK_DGRAM : SOCK_STREAM, 0);
  CHECK(*usock >= 0);
  s = nina_sock_get(*usock);
  s->id = o->id;
  return s;
}
/*---------------------------------------------------------------------------*/
static struct sockaddr_in
peer(const struct op *o)
{
  struct sockaddr_in in;

  memset(&in, 0, sizeof(in));
  in.sin_family = AF_INET;
  memcpy(&in.sin_addr, o->addr, 4);
  memcpy(&in.sin_port, o->port, 2);
  return in;
}
/*---------------------------------------------------------------------------*/
long
ref_sock_run(const struct op *o, uint8_t *out, size_t *out_len)
{
  struct nina_sock *s, tmp;
  struct sockaddr_in in;
  uint8_t state;
  bool retry;
  int usock, r;
  ssize_t n;

  memset(&tmp, 0, sizeof(tmp));
  tmp.id = o->id;
  tmp.udp = o->udp;
  switch(o->kind) {
  case OP_SOCK_OPEN:
    tmp.id = NINA_NO_SOCKET;
    r = open_locked(&tmp);
    return harness_c_to_board(r ? r : tmp.id);
  case OP_SOCK_POLL:
    r = poll_state(&tmp, &state);
    return harness_c_to_board(r ? r : state);
  case OP_SOCK_ERROR:
    return harness_c_to_board(socket_error(&tmp));
  case OP_SOCK_KEEPALIVE:
    return harness_c_to_board(set_keepalive(o->id));
  case OP_SOCK_CLOSE:
    table_socket(o, false, &usock);
    return harness_c_to_board(nina_sock_close(usock));
  case OP_SOCK_BIND:
    table_socket(o, false, &usock);
    in = peer(o);
    memset(&in.sin_addr, 0, 4);
    return harness_c_to_board(
      nina_sock_bind(usock, (struct sockaddr *)&in, sizeof(in)));
  case OP_SOCK_LISTEN:
    s = table_socket(o, false, &usock);
    s->bound = true;
    return harness_c_to_board(nina_sock_listen(usock, o->backlog));
  case OP_SOCK_ACCEPT:
    s = table_socket(o, false, &usock);
    s->listening = true;
    r = nina_sock_accept(usock, &in);
    if(r < 0) {
      return harness_c_to_board(r);
    }
    memcpy(out, &in.sin_addr, 4);
    memcpy(out + 4, &in.sin_port, 2);
    *out_len = 6;
    return nina_sock_get(r)->id;
  case OP_SOCK_CONNECT:
    table_socket(o, false, &usock);
    in = peer(o);
    return harness_c_to_board(
      nina_sock_connect(usock, (struct sockaddr *)&in, sizeof(in)));
  case OP_SOCK_SEND:
    s = table_socket(o, false, &usock);
    s->connected = true;
    n = nina_sock_send(usock, o->data, o->len, MSG_DONTWAIT, NULL, 0, &retry);
    return harness_c_to_board((int)n);
  case OP_SOCK_SENDTO:
    table_socket(o, true, &usock);
    in = peer(o);
    n = nina_sock_send(usock, o->data, o->len, 0, (struct sockaddr *)&in, sizeof(in),
                       &retry);
    return harness_c_to_board((int)n);
  case OP_SOCK_RECV:
    s = table_socket(o, false, &usock);
    s->connected = true;
    s->read_hint = true;
    n = nina_sock_recv(usock, out, o->len, 0, NULL);
    *out_len = n > 0 ? (size_t)n : 0;
    return harness_c_to_board((int)n);
  case OP_SOCK_RECVFROM:
    s = table_socket(o, true, &usock);
    s->read_hint = true;
    memset(&in, 0, sizeof(in));
    n = nina_sock_recv(usock, out + 6, o->len, 0, &in);
    if(n >= 0) {
      memcpy(out, &in.sin_addr, 4);
      memcpy(out + 4, &in.sin_port, 2);
      *out_len = 6 + (size_t)n;
    }
    return harness_c_to_board((int)n);
  default:
    CHECK(0);
    return 0;
  }
}
/*---------------------------------------------------------------------------*/
