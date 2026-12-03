/* SPDX-License-Identifier: Apache-2.0 */
/* Name resolution with the module's resolver (include/nina_socket_contiki.h):
 * common/drivers/nina/nina_dns.c's nina_dns_getaddrinfo() with its two
 * commands as contiki/lib/nina's nina_cmd_host_by_name_pt() (under the
 * resolver's lock there), the same checks, order and results; the result
 * is in the caller's struct nina_addrinfo instead of the heap (no
 * nina_dns_freeaddrinfo()).  inet_pton() is common/compat/libc_net's.
 */

#include <errno.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/in.h>
#include <sys/socket.h>

#include "contiki.h"

#include "nina_contiki.h"
#include "nina_socket_contiki.h"

PT_THREAD(nina_dns_getaddrinfo_pt(struct nina_socket_call *c, const char *host, const char *service,
                                  const struct addrinfo *hints, struct nina_addrinfo *res))
{
  struct pt *pt = &c->pt;
  struct nina_addrinfo *entry;
  unsigned long port = 0;
  int family = AF_UNSPEC, type = SOCK_STREAM, protocol = IPPROTO_TCP, flags = 0;

  PT_BEGIN(pt);
  if(!res || !host || !*host) {
    c->ret = EAI_NONAME;
    PT_EXIT(pt);
  }
  if(hints) {
    family = hints->ai_family;
    if(hints->ai_socktype) {
      type = hints->ai_socktype;
    } else if(hints->ai_protocol == IPPROTO_UDP) {
      type = SOCK_DGRAM;
    }
    protocol = hints->ai_protocol ? hints->ai_protocol
         : type == SOCK_DGRAM ? IPPROTO_UDP
            : IPPROTO_TCP;
    flags = hints->ai_flags;
  }
  if(flags & ~(AI_NUMERICHOST | AI_NUMERICSERV | AI_ADDRCONFIG)) {
    c->ret = EAI_BADFLAGS;
    PT_EXIT(pt);
  }
  if(family != AF_UNSPEC && family != AF_INET) {
    c->ret = EAI_FAMILY;
    PT_EXIT(pt);
  }
  if(!((type == SOCK_STREAM && protocol == IPPROTO_TCP) ||
       (type == SOCK_DGRAM && protocol == IPPROTO_UDP))) {
    c->ret = EAI_SOCKTYPE;
    PT_EXIT(pt);
  }
  if(service) {
    char *end;

    if(!*service || strspn(service, "0123456789") != strlen(service)) {
      c->ret = EAI_SERVICE;
      PT_EXIT(pt);
    }
    errno = 0;
    port = strtoul(service, &end, 10);
    if(errno || *end || port > 65535) {
      c->ret = EAI_SERVICE;
      PT_EXIT(pt);
    }
  }
  /* Kept across the commands. */
  c->value = (int)port;
  c->flags = type;
  c->i = protocol;
  c->out = res;
  memset(res, 0, sizeof(*res));
  if(inet_pton(AF_INET, host, &res->addr.sin_addr) != 1) {
    if(flags & AI_NUMERICHOST) {
      c->ret = EAI_NONAME;
      PT_EXIT(pt);
    }
    c->len = strlen(host);
    if(c->len > 253) {
      c->ret = EAI_NONAME;
      PT_EXIT(pt);
    }
    c->host = host;
    PT_SPAWN(pt, &c->cmd.pt,
             nina_cmd_host_by_name_pt(
               &c->cmd, c->host, c->len,
               (uint8_t *)&((struct nina_addrinfo *)c->out)->addr.sin_addr));
    if(c->cmd.ret) {
      c->ret = c->cmd.ret == -ENOENT ? EAI_NONAME
         : c->cmd.ret == -EBADMSG ? EAI_FAIL
                : EAI_AGAIN;
      PT_EXIT(pt);
    }
  }
  entry = c->out;
  entry->addr.sin_family = AF_INET;
  entry->addr.sin_port = htons((uint16_t)c->value);
  entry->ai.ai_family = AF_INET;
  entry->ai.ai_socktype = c->flags;
  entry->ai.ai_protocol = c->i;
  entry->ai.ai_addrlen = sizeof(entry->addr);
  entry->ai.ai_addr = (struct sockaddr *)&entry->addr;
  c->ret = 0;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
