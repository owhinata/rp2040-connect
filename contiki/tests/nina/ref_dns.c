/* SPDX-License-Identifier: Apache-2.0 */
/* The resolver of the reference side (ref.c): common/drivers/nina/
 * nina_dns.c as it is (its results on malloc(), without the Zephyr
 * build's offload), a name's resolution and its result as a category:
 * 0 (with the address), 1 EAI_NONAME, 2 EAI_AGAIN, 3 another.
 */

#include "nina_dns.c"

#include "scenarios.h"

long ref_dns_run(const struct op *o, uint8_t *out, size_t *out_len);

long
ref_dns_run(const struct op *o, uint8_t *out, size_t *out_len)
{
  struct addrinfo *res = NULL;
  int r = nina_dns_getaddrinfo(o->name, NULL, NULL, &res);

  if(r == 0) {
    memcpy(out, &((struct sockaddr_in *)res->ai_addr)->sin_addr, 4);
    *out_len = 4;
    nina_dns_freeaddrinfo(res);
    return 0;
  }
  return r == EAI_NONAME ? 1 : r == EAI_AGAIN ? 2 : 3;
}
/*---------------------------------------------------------------------------*/
