/* SPDX-License-Identifier: Apache-2.0 */
/* The tests' shell session (session.h). */

#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "scenarios.h"
#include "session.h"
#include "test.h"

extern const struct shell_static_entry z_shell_root_zperf;

struct shell session_shell;
bool session_present = true;
bool session_cancel;
shell_pt_thread_t session_thread;
struct pt session_pt;
char session_out[65536];
size_t session_out_len;

static union {
  unsigned char bytes[SHELL_PT_STATE_SIZE];
  uint64_t align;
} state;

void
session_reset(void)
{
  session_out_len = 0;
  session_out[0] = '\0';
  session_thread = NULL;
  session_cancel = false;
}
/*---------------------------------------------------------------------------*/
int
shell_pt_start(const struct shell *sh, shell_pt_thread_t thread)
{
  if(sh != &session_shell || !session_present) {
    return -EINVAL;
  }
  if(session_thread != NULL) {
    return -EBUSY;
  }
  session_thread = thread;
  PT_INIT(&session_pt);
  return 0;
}
/*---------------------------------------------------------------------------*/
void *
shell_pt_state(const struct shell *sh)
{
  return sh == &session_shell && session_present ? state.bytes : NULL;
}
/*---------------------------------------------------------------------------*/
bool
shell_pt_cancelled(const struct shell *sh)
{
  CHECK(sh == &session_shell);
  return session_cancel;
}
/*---------------------------------------------------------------------------*/
void
z_shell_backend_vfprintf(const struct shell *sh, enum shell_vt100_color color, const char *fmt,
                         va_list args)
{
  int n;

  (void)color;
  CHECK(sh == &session_shell);
  n = vsnprintf(session_out + session_out_len, sizeof(session_out) - session_out_len, fmt,
                args);
  CHECK(n >= 0 && session_out_len + (size_t)n < sizeof(session_out));
  session_out_len += (size_t)n;
}
/*---------------------------------------------------------------------------*/
void
shell_help(const struct shell *sh)
{
  shell_fprintf(sh, SHELL_NORMAL, "<help>\n");
}
/*---------------------------------------------------------------------------*/
static const struct shell_static_entry *
subcmd(const struct shell_static_entry *e, const char *name,
       size_t len)
{
  const struct shell_static_entry *sub;

  CHECK(e->subcmd != NULL && !e->subcmd->is_dynamic);
  for(sub = e->subcmd->entry; sub->syntax != NULL; sub++) {
    if(strlen(sub->syntax) == len && strncmp(sub->syntax, name, len) == 0) {
      return sub;
    }
  }
  CHECK(false);
  return NULL;
}
/*---------------------------------------------------------------------------*/
shell_cmd_handler
session_handler(const char *path)
{
  const struct shell_static_entry *e = &z_shell_root_zperf;

  while(*path != '\0') {
    size_t len = strcspn(path, " ");

    e = subcmd(e, path, len);
    path += len;
    path += *path == ' ';
  }
  CHECK(e->handler != NULL);
  return e->handler;
}
/*---------------------------------------------------------------------------*/
static void
tree(const struct shell_static_entry *e, const char *path)
{
  char p[128];

  /* No argument counts: the C's entries have none. */
  CHECK(e->args.mandatory == 0 && e->args.optional == 0);
  snprintf(p, sizeof(p), "%s%s%s", path, path[0] != '\0' ? " " : "", e->syntax);
  tr_tree(p, e->handler != NULL, e->help);
  if(e->subcmd == NULL) {
    return;
  }
  CHECK(!e->subcmd->is_dynamic);
  for(const struct shell_static_entry *sub = e->subcmd->entry; sub->syntax != NULL; sub++) {
    tree(sub, p);
  }
}
/*---------------------------------------------------------------------------*/
void
session_tree(void)
{
  tree(&z_shell_root_zperf, "");
}
/*---------------------------------------------------------------------------*/
