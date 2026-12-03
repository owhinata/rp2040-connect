/* SPDX-License-Identifier: Apache-2.0 */
/* The Telnet shell of the Contiki-NG build (common/compat/include/
 * shell_telnet.h: shell_telnet_init()): the other builds' Telnet shell
 * (common/compat/shell_engine/shell_telnet.c, the behaviour of the Zephyr
 * build's Telnet shell backend) with its two threads as a task of the
 * middle executor and a process, on the NINA's sockets of
 * contiki/lib/sock (nina_socket_contiki.h).  The same constants (port 23,
 * the line buffer of 80 bytes, 100 ms, the input of 512 bytes, the
 * longest line of 511 characters, 10 s of waiting for room per line
 * retried every 10 ms, the restart every 1 s), checks, order, results and
 * log lines; the functions keep the C's names.
 *
 * - The task "telnet_service" (EXECUTOR_MIDDLE, with the network's tasks:
 *   the C's thread "telnet_service") opens the listening socket (any
 *   address, port 23, backlog 1), polls it and the client (the NINA's
 *   poll, every 20 ms), accepts and refuses clients, reads the client,
 *   takes the Telnet commands out (IAC ...; none is answered, IAC SB ends
 *   the connection), ends the connection and restarts the server, as the
 *   C's service_main().  What it reads goes to the input buffer (512
 *   bytes), and it polls the process.
 * - The process "shell_telnet" (the C's thread "shell_telnet") is the
 *   session: it takes the input in pieces of 64 bytes, collects the lines
 *   with echo off as the C's session_take() (CR, LF, CR LF, LF CR and CR
 *   NUL end a line, printable characters are collected, the rest is
 *   dropped), runs each line with the shell engine on its session
 *   (contiki/lib/shell's struct shell_session, without its line editor:
 *   shell_session_execute()), runs the protothread of a command that waits
 *   (shell_pt.h, shell_session_command_step()) until it ends, then writes
 *   the prompt.  So the next line waits for the command, as in the C, and
 *   the USB session's process runs meanwhile.  A command whose client goes
 *   runs to its end, as in the C: its text goes to the next client if one
 *   has come meanwhile (the line buffer is the client's that is connected
 *   when the text is sent), no prompt follows it then, and the rest of
 *   what the client that went had sent is dropped.  The console's terminal
 *   number (shell_console_terminal(): a "sensor stream" of the client that
 *   went stops) goes up where the C's does: when a client is accepted and
 *   when its connection ends.
 *
 * The output.  The session's console (shell_console.h, with "\n" as
 * "\r\n") puts what is written to it into an output queue of TX_SIZE
 * bytes: the session's own text (written in its process) and the text of
 * other processes (the "wifi" events of a command run here), each write
 * with whether it is the session's own.  The session's process sends the
 * queue in order, as the C's writers send at once: the line buffer of 80
 * bytes, sent at a line end or when full (telnet_out(), line_send()), the
 * session's own text waiting for room up to 10 s per line (retried every
 * 10 ms; then "Failed to send 11, shutting down" and the connection is
 * marked to be ended), the other processes' text tried once.  The queue is
 * sent before the session goes on: after the line end it writes, after the
 * command's handler, after each run of the command's protothread and after
 * the prompt, so the session's sends come in the C's order and at the
 * C's times, and the command's next run waits while its text waits for
 * room.  The tasks write to no console: a task's write is dropped.  A
 * partial line goes out when the session has taken all the
 * input, or 100 ms after its first byte (the service asks the process at
 * its next pass, as the C's service sends it).
 *
 * The connection: the client's socket, whether a send failed on it and
 * its generation (one more for each client) are changed under conn_lock
 * (a queued lock: the session holds it for one send, as the C), the
 * socket by the service only.  The process takes the input under
 * executor_lock() (the service is a task of an executor).
 *
 * Different from the C, and why:
 * - The output of one handler of a command (which cannot wait) is queued
 *   whole and sent after the handler: TX_SIZE holds the longest, "dmesg"
 *   of a full RAM log (4 KiB; it stops at the log's end at its start, so
 *   lines logged meanwhile do not add to it) with its line ends; what does
 *   not fit is dropped.  The C's writer waits in each write.
 * - A wait that a command's protothread starts in the run that writes its
 *   text (a timer) runs while the text waits for room; the C's command
 *   starts its wait when the text has gone.
 * - Another process's text that has waited more than 100 ms in the queue
 *   behind the session's own (the client does not take it) is dropped, as
 *   the C's other thread gives up after waiting 100 ms for the console.
 * - The listening socket is opened by the task when the NINA has started:
 *   "Telnet shell backend initialized" comes in the RAM log after the
 *   start's lines (the C opens it in the start thread, after the module's
 *   start).  A failure leaves no Telnet, as in the C.
 * - The log lines' socket numbers are the NINA's socket indexes (0 to 9),
 *   as the Embassy build's; the NINA's sockets have no SO_ERROR, so the
 *   error of a socket is logged as 0 (the C reads 0 there too).
 */

#include <ctype.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>

#include "contiki.h"

#include "hardware/timer.h"

#include "app_log.h"
#include "executor.h"
#include "fair_mutex.h"
#include "nina_socket_contiki.h"
#include "shell_console.h"
#include "shell_session.h"
#include "shell_telnet.h"
#include "wtimer.h"

LOG_MODULE_REGISTER(shell_telnet, LOG_LEVEL_INF);

/* CONFIG_SHELL_TELNET_PORT */
#define TELNET_PORT      23
/* CONFIG_SHELL_TELNET_LINE_BUF_SIZE, CONFIG_SHELL_TELNET_SEND_TIMEOUT (ms). */
#define TELNET_LINE_SIZE 80
#define TELNET_TIMEOUT   100
/* The input not yet taken by the session and the longest line with its NUL
 * (CONFIG_SHELL_CMD_BUFF_SIZE).
 */
#define RX_BUF_SIZE      512
#define CMD_BUFF_SIZE    512
/* The session's own send: how long it waits for room, and how often it
 * tries again.
 */
#define SEND_WAIT_MS     10000
#define SEND_RETRY_MS    10
/* How often the service tries to set the server up again after a failed
 * restart.
 */
#define RESTART_RETRY_MS 1000
/* How long another process's text may wait for the session's. */
#define OTHER_LOCK_MS    TELNET_TIMEOUT
/* Bytes read from the socket, and taken by the session, at a time. */
#define READ_CHUNK       128
#define SESSION_CHUNK    64
/* The output queue: "dmesg" of a full RAM log (LOG_RAM_SIZE 4096, with
 * "\r" before each "\n" and the queue's headers) fits.
 */
#define TX_SIZE          4608

/* RFC 854 */
#define NVT_CMD_SB   250
#define NVT_CMD_WILL 251
#define NVT_CMD_WONT 252
#define NVT_CMD_DO   253
#define NVT_CMD_DONT 254
#define NVT_CMD_IAC  255

#define CHAR_ESC 0x1b

/* A write in the output queue: a 16-bit word (SEG_OWN for the session's
 * own text, and the length), for another process's text the time it was
 * written (32 bits, ms), then the bytes.
 */
#define SEG_OWN      0x8000u
#define SEG_LEN_MASK 0x7fffu
#define SEG_WORD     2
#define SEG_TIME     4

#ifndef MIN
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#endif

enum receive_state {
  RECEIVE_DEFAULT,
  RECEIVE_ESC,
  RECEIVE_ESC_SEQ,
};

PROCESS(shell_telnet_process, "shell_telnet");

static struct {
  int listen_fd; /* the service's */
  /* The client and whether a send of the session failed on it: changed
   * under conn_lock, the socket by the service only.  generation: one
   * more for each client.
   */
  int client_fd;
  bool broken;
  uint32_t generation;
  struct fair_mutex conn_lock;

  /* What the client sent, without the Telnet commands, until the
   * session takes it (under executor_lock() in the process), and the
   * client it came from.
   */
  uint8_t rx_buf[RX_BUF_SIZE];
  size_t rx_len;
  uint32_t rx_generation;
  /* The service's place in a Telnet command (cmd_len bytes of it read,
   * the operation the second one).
   */
  uint8_t cmd_len;
  uint8_t cmd_op;

  /* The output line buffer (the session's process). */
  char line[TELNET_LINE_SIZE];
  size_t line_len;
  int64_t line_since;
  uint32_t line_generation;
  /* The output queue (the processes'): tx_len bytes, the last write's
   * header at tx_last; draining: the session sends the first write.
   */
  uint8_t tx[TX_SIZE];
  size_t tx_len;
  size_t tx_last;
  bool draining;
  /* Set by the service when a partial line may have waited 100 ms. */
  volatile bool flush_req;

  /* The session's line (its process only). */
  char cmd_buff[CMD_BUFF_SIZE];
  size_t cmd_buff_len;
  uint8_t last_nl;
  enum receive_state receive_state;
  uint32_t session_generation;
  const char *prompt;
} tn; /* the sockets set to -1 by shell_telnet_init(): in .bss */

static struct shell_session session;

static int64_t
now_ms(void)
{
  return (int64_t)(time_us_64() / 1000u);
}
/*---------------------------------------------------------------------------*/
/* The session's state across its waits. */
static struct {
  struct pt run_pt;
  struct pt take_pt;
  struct pt drain_pt;
  struct pt out_pt;
  struct pt send_pt;
  struct pt conn_pt;
  struct pt flush_pt;
  struct nina_socket_call call;
  struct fair_mutex_waiter waiter;
  struct wtimer timer;
  /* The piece of input being taken, its client, its next byte. */
  char chunk[SESSION_CHUNK];
  size_t n;
  size_t i;
  uint32_t generation;
  bool took;
  /* The line's command protothread runs. */
  bool running;
  /* telnet_out_pt(): the write's bytes and whether it is the session's
   * own (line_send()'s BLOCK too).
   */
  const uint8_t *buf;
  size_t len;
  bool block;
  /* The queue's first write: its size with the header. */
  size_t seg_size;
  /* line_send() */
  int64_t deadline;
  size_t off;
  int ret;
  int err;
  bool failed;
  int result;
  /* out_connected() */
  bool connected;
  /* line_flush() */
  bool flush_block;
} ses;

/* The service's state across its waits. */
static struct {
  struct pt setup_pt;
  struct pt end_pt;
  struct pt restart_pt;
  struct pt accept_pt;
  struct pt recv_pt;
  struct pt event_pt;
  struct pt event2_pt;
  struct nina_socket_call call;
  struct fair_mutex_waiter waiter;
  struct wtimer timer;
  struct pollfd fds[2];
  struct pollfd pfd;
  struct sockaddr_in addr;
  socklen_t addrlen;
  uint8_t buf[READ_CHUNK];
  size_t len;
  /* telnet_setup_server(): without the messages; its socket. */
  bool quiet;
  int fd;
  /* telnet_accept()'s new socket and the next generation. */
  int sock;
  uint32_t generation;
  /* telnet_event()'s descriptor. */
  int ev_fd;
  short ev_revents;
  bool poll_failed;
  int ret;
} svc;

/* Output ------------------------------------------------------------------*/

static uint16_t
seg_word(size_t at)
{
  return (uint16_t)(tn.tx[at] | (tn.tx[at + 1] << 8));
}
/*---------------------------------------------------------------------------*/
static void
seg_set_word(size_t at, uint16_t word)
{
  tn.tx[at] = (uint8_t)word;
  tn.tx[at + 1] = (uint8_t)(word >> 8);
}
/*---------------------------------------------------------------------------*/
/* The console's terminal (shell_console_out_t): the write of a process (the
 * main loop) into the output queue, for the session's process to send.  A write that follows one of
 * the same writer that has no line end at its end (and is not being sent)
 * joins it: the line buffer then sends the two as it sends the two
 * writes.  What does not fit is dropped.
 */
static void
telnet_out(struct shell_console *con, const char *buf, size_t len)
{
  bool own = PROCESS_CURRENT() == &shell_telnet_process;
  uint32_t now = (uint32_t)now_ms();
  size_t room = TX_SIZE - tn.tx_len;
  size_t hdr = SEG_WORD + (own ? 0 : SEG_TIME);
  size_t n;

  (void)con;
  if(executor_current() != NULL) {
    /* The queue is the main loop's: a task's text is dropped (the
     * tasks log to the RAM log and write to no console).
     */
    return;
  }
  if(tn.tx_len > 0 && !(tn.draining && tn.tx_last == 0)) {
    uint16_t word = seg_word(tn.tx_last);
    bool last_own = (word & SEG_OWN) != 0;
    uint32_t at = 0;

    if(!last_own) {
      memcpy(&at, &tn.tx[tn.tx_last + SEG_WORD], sizeof(at));
    }
    n = MIN(len, room);
    if(last_own == own && (own || at == now) && tn.tx[tn.tx_len - 1] != '\n' &&
       (word & SEG_LEN_MASK) + n <= SEG_LEN_MASK) {
      memcpy(&tn.tx[tn.tx_len], buf, n);
      tn.tx_len += n;
      seg_set_word(tn.tx_last, (uint16_t)(word + n));
      goto queued;
    }
  }
  if(room <= hdr) {
    return;
  }
  n = MIN(len, MIN(room - hdr, SEG_LEN_MASK));
  tn.tx_last = tn.tx_len;
  seg_set_word(tn.tx_len, (uint16_t)(n | (own ? SEG_OWN : 0)));
  if(!own) {
    memcpy(&tn.tx[tn.tx_len + SEG_WORD], &now, sizeof(now));
  }
  memcpy(&tn.tx[tn.tx_len + hdr], buf, n);
  tn.tx_len += hdr + n;
queued:
  if(!own) {
    process_poll(&shell_telnet_process);
  }
}
/*---------------------------------------------------------------------------*/
/* Whether there is a client to send to (ses.connected); empties the line
 * buffer when it holds the previous client's text.
 */
static PT_THREAD(out_connected(struct pt *pt))
{
  uint32_t generation;

  PT_BEGIN(pt);
  FAIR_MUTEX_LOCK(pt, &tn.conn_lock, &ses.waiter);
  ses.connected = tn.client_fd >= 0 && !tn.broken;
  generation = tn.generation;
  fair_mutex_unlock(&tn.conn_lock);
  if(tn.line_generation != generation) {
    tn.line_len = 0;
    tn.line_generation = generation;
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* Sends the line buffer.  ses.block (the session's own output): waits up to
 * SEND_WAIT_MS for room; otherwise one try, which keeps the rest.
 * ses.result: 0 when all went out, 1 when some is kept (not ses.block),
 * -ENOTCONN when the client is gone (silently), another negative errno
 * when the send failed (-EAGAIN: no room for SEND_WAIT_MS; the connection
 * is marked to be ended); the buffer is empty then.
 */
static PT_THREAD(line_send(struct pt *pt))
{
  PT_BEGIN(pt);
  ses.deadline = now_ms() + SEND_WAIT_MS;
  ses.off = 0;
  while(ses.off < tn.line_len) {
    ses.ret = -1;
    ses.err = -ENOTCONN;
    ses.failed = false;

    FAIR_MUTEX_LOCK(pt, &tn.conn_lock, &ses.waiter);
    if(tn.client_fd >= 0 && !tn.broken && tn.line_generation == tn.generation) {
      PT_SPAWN(pt, &ses.call.pt,
               nina_socket_send_pt(&ses.call, tn.client_fd, tn.line + ses.off,
                                   tn.line_len - ses.off, MSG_DONTWAIT));
      ses.ret = ses.call.ret;
      /* Nothing taken is no room, as EAGAIN. */
      ses.err = ses.ret < 0 ? ses.ret : (ses.ret == 0 ? -EAGAIN : 0);
      ses.failed = ses.ret <= 0 && (ses.err != -EAGAIN ||
                                    (ses.block && now_ms() >= ses.deadline));
      if(ses.failed) {
        tn.broken = true;
      }
    }
    fair_mutex_unlock(&tn.conn_lock);

    if(ses.ret > 0) {
      ses.off += (size_t)ses.ret;
      continue;
    }
    if(ses.failed) {
      LOG_ERR("Failed to send %d, shutting down", -ses.err);
    }
    if(ses.failed || ses.err != -EAGAIN) {
      tn.line_len = 0;
      ses.result = ses.err;
      PT_EXIT(pt);
    }
    if(!ses.block) {
      memmove(tn.line, tn.line + ses.off, tn.line_len - ses.off);
      tn.line_len -= ses.off;
      ses.result = 1;
      PT_EXIT(pt);
    }
    wtimer_set(&ses.timer, time_us_64() + SEND_RETRY_MS * 1000u);
    PT_WAIT_UNTIL(pt, wtimer_expired(&ses.timer));
    wtimer_stop(&ses.timer);
  }
  tn.line_len = 0;
  ses.result = 0;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* One write of the queue (ses.buf, ses.len; ses.block: the session's own)
 * into the line buffer, as Zephyr's telnet_write().
 */
static PT_THREAD(telnet_out_pt(struct pt *pt))
{
  size_t n;

  PT_BEGIN(pt);
  while(ses.len > 0) {
    PT_SPAWN(pt, &ses.conn_pt, out_connected(&ses.conn_pt));
    if(!ses.connected) {
      tn.line_len = 0;
      PT_EXIT(pt);
    }
    if(tn.line_len == 0) {
      tn.line_since = now_ms();
    }
    n = MIN(ses.len, TELNET_LINE_SIZE - tn.line_len);
    memcpy(tn.line + tn.line_len, ses.buf, n);
    tn.line_len += n;
    ses.buf += n;
    ses.len -= n;
    if(tn.line[tn.line_len - 1] != '\n' && tn.line_len < TELNET_LINE_SIZE) {
      continue;
    }
    PT_SPAWN(pt, &ses.send_pt, line_send(&ses.send_pt));
    if(ses.result > 0) {
      if(tn.line_len == TELNET_LINE_SIZE) {
        /* No room for the rest of another process's text. */
        tn.line_len = 0;
      }
    } else if(ses.result < 0) {
      if(ses.block) {
        if(ses.result == -ENOTCONN || ses.result == -ENETDOWN) {
          LOG_ERR("Network disconnected, shutting down");
        } else {
          LOG_ERR("Error %d, shutting down", ses.result);
        }
      }
      PT_EXIT(pt);
    }
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* Sends the output queue, write by write.  Another process's write that
 * has waited more than OTHER_LOCK_MS is dropped.
 */
static PT_THREAD(tx_drain(struct pt *pt))
{
  uint16_t word;
  uint32_t at;

  PT_BEGIN(pt);
  tn.draining = true;
  while(tn.tx_len > 0) {
    word = seg_word(0);
    ses.block = (word & SEG_OWN) != 0;
    ses.len = word & SEG_LEN_MASK;
    ses.seg_size = SEG_WORD + (ses.block ? 0 : SEG_TIME);
    ses.buf = &tn.tx[ses.seg_size];
    ses.seg_size += ses.len;
    at = 0;
    if(!ses.block) {
      memcpy(&at, &tn.tx[SEG_WORD], sizeof(at));
    }
    if(ses.block || (uint32_t)now_ms() - at <= OTHER_LOCK_MS) {
      PT_SPAWN(pt, &ses.out_pt, telnet_out_pt(&ses.out_pt));
    }
    memmove(tn.tx, tn.tx + ses.seg_size, tn.tx_len - ses.seg_size);
    tn.tx_len -= ses.seg_size;
    tn.tx_last = tn.tx_len > 0 ? tn.tx_last - ses.seg_size : 0;
  }
  tn.draining = false;
  /* The service's flush that came meanwhile found the console taken. */
  tn.flush_req = false;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* Sends what the line buffer holds: ses.flush_block as line_send()'s
 * block; otherwise only text that has waited TELNET_TIMEOUT.
 */
static PT_THREAD(line_flush(struct pt *pt))
{
  PT_BEGIN(pt);
  if(tn.line_len > 0) {
    PT_SPAWN(pt, &ses.conn_pt, out_connected(&ses.conn_pt));
    if(ses.connected &&
       (ses.flush_block || now_ms() - tn.line_since >= TELNET_TIMEOUT)) {
      ses.block = ses.flush_block;
      PT_SPAWN(pt, &ses.send_pt, line_send(&ses.send_pt));
    }
  }
  PT_END(pt);
}
/* The service ----------------------------------------------------------------*/

/* telnet_setup_server(): svc.quiet without the error messages (the retries
 * after a failed restart).  svc.ret: 0 (tn.listen_fd set) or a negative
 * errno.
 */
static PT_THREAD(telnet_setup_server(struct pt *pt))
{
  PT_BEGIN(pt);
  svc.addr = (struct sockaddr_in){
    .sin_family = AF_INET,
    .sin_port = htons(TELNET_PORT),
    .sin_addr = { .s_addr = htonl(INADDR_ANY) },
  };
  PT_SPAWN(pt, &svc.call.pt,
           nina_socket_create_pt(&svc.call, AF_INET, SOCK_STREAM, IPPROTO_TCP));
  svc.fd = svc.call.ret;
  if(svc.fd < 0) {
    svc.ret = svc.fd;
    if(!svc.quiet) {
      LOG_ERR("Failed to create telnet NET_AF_INET socket");
    }
  } else {
    PT_SPAWN(pt, &svc.call.pt,
             nina_socket_bind_pt(&svc.call, svc.fd, (const struct sockaddr *)&svc.addr,
                                 sizeof(svc.addr)));
    svc.ret = svc.call.ret;
    if(svc.ret < 0) {
      if(!svc.quiet) {
        LOG_ERR("Cannot bind on family NET_AF_INET (%d)", svc.ret);
      }
    } else {
      PT_SPAWN(pt, &svc.call.pt, nina_socket_listen_pt(&svc.call, svc.fd, 1));
      svc.ret = svc.call.ret;
      if(svc.ret < 0) {
        if(!svc.quiet) {
          LOG_ERR("Cannot listen on family NET_AF_INET (%d)",
                  svc.ret);
        }
      } else {
        tn.listen_fd = svc.fd;
        svc.ret = 0;
        PT_EXIT(pt);
      }
    }
  }
  if(!svc.quiet) {
    LOG_ERR("Unable to start telnet on NET_AF_INET (%d)", svc.ret);
  }
  if(svc.fd >= 0) {
    PT_SPAWN(pt, &svc.call.pt, nina_socket_close_pt(&svc.call, svc.fd));
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static PT_THREAD(telnet_end_client_connection(struct pt *pt))
{
  PT_BEGIN(pt);
  FAIR_MUTEX_LOCK(pt, &tn.conn_lock, &svc.waiter);
  if(tn.client_fd >= 0) {
    PT_SPAWN(pt, &svc.call.pt, nina_socket_close_pt(&svc.call, tn.client_fd));
    shell_console_terminal_changed(&session.console);
  }
  tn.client_fd = -1;
  tn.broken = false;
  fair_mutex_unlock(&tn.conn_lock);
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* An error on the listening socket: close everything and start again.  When
 * that fails, the listening socket stays -1 and the service tries again
 * (telnet_service()).
 */
static PT_THREAD(telnet_restart_server(struct pt *pt))
{
  PT_BEGIN(pt);
  if(tn.listen_fd >= 0) {
    PT_SPAWN(pt, &svc.call.pt, nina_socket_close_pt(&svc.call, tn.listen_fd));
    tn.listen_fd = -1;
  }
  PT_SPAWN(pt, &svc.end_pt, telnet_end_client_connection(&svc.end_pt));
  svc.quiet = false;
  PT_SPAWN(pt, &svc.setup_pt, telnet_setup_server(&svc.setup_pt));
  if(svc.ret < 0) {
    LOG_ERR("Telnet fatal error, failed to restart server (%d)", svc.ret);
    PT_EXIT(pt);
  }
  LOG_INF("Telnet shell backend initialized");
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static size_t
telnet_command_length(uint8_t op)
{
  return (op == NVT_CMD_SB || op == NVT_CMD_WILL || op == NVT_CMD_WONT || op == NVT_CMD_DO ||
          op == NVT_CMD_DONT)
           ? 3
           : 2;
}
/*---------------------------------------------------------------------------*/
/* Takes the Telnet commands (IAC and one or two bytes) out of BUF, also
 * across reads: the data bytes left (at the front of BUF), or -EOPNOTSUPP
 * for a subnegotiation.
 */
static int
telnet_filter(uint8_t *buf, size_t len)
{
  size_t out = 0;

  for(size_t i = 0; i < len; i++) {
    uint8_t c = buf[i];

    if(tn.cmd_len == 0) {
      if(c == NVT_CMD_IAC) {
        tn.cmd_len = 1;
      } else {
        buf[out++] = c;
      }
      continue;
    }
    if(tn.cmd_len == 1) {
      tn.cmd_op = c;
      if(telnet_command_length(c) > 2) {
        tn.cmd_len = 2;
        continue;
      }
    }
    /* The command is complete; it is not answered. */
    tn.cmd_len = 0;
    if(tn.cmd_op == NVT_CMD_SB) {
      return -EOPNOTSUPP;
    }
  }
  return (int)out;
}
/*---------------------------------------------------------------------------*/
static PT_THREAD(telnet_recv(struct pt *pt))
{
  int n;

  PT_BEGIN(pt);
  svc.len = MIN(sizeof(tn.rx_buf) - tn.rx_len, sizeof(svc.buf));
  if(svc.len == 0) {
    PT_EXIT(pt);
  }
  PT_SPAWN(pt, &svc.call.pt,
           nina_socket_recv_pt(&svc.call, tn.client_fd, svc.buf, svc.len, MSG_DONTWAIT));
  svc.ret = svc.call.ret;
  if(svc.ret == -EAGAIN) {
    PT_EXIT(pt);
  }
  n = svc.ret <= 0 ? -1 : telnet_filter(svc.buf, (size_t)svc.ret);
  if(n < 0) {
    /* An error, the client closed the connection, or a
     * subnegotiation.
     */
    PT_SPAWN(pt, &svc.end_pt, telnet_end_client_connection(&svc.end_pt));
    PT_EXIT(pt);
  }
  if(n > 0) {
    memcpy(tn.rx_buf + tn.rx_len, svc.buf, (size_t)n);
    tn.rx_len += (size_t)n;
    process_poll(&shell_telnet_process);
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static PT_THREAD(telnet_event(struct pt *pt));

static PT_THREAD(telnet_accept(struct pt *pt))
{
  PT_BEGIN(pt);
  svc.addrlen = sizeof(svc.addr);
  PT_SPAWN(pt, &svc.call.pt,
           nina_socket_accept_pt(&svc.call, tn.listen_fd, (struct sockaddr *)&svc.addr,
                                 &svc.addrlen));
  svc.sock = svc.call.ret;
  if(svc.sock < 0) {
    LOG_ERR("Telnet accept error (%d)", svc.sock);
    wtimer_set(&svc.timer, time_us_64() + TELNET_TIMEOUT * 1000u);
    PT_WAIT_UNTIL(pt, wtimer_expired(&svc.timer));
    wtimer_stop(&svc.timer);
    PT_EXIT(pt);
  }
  if(tn.client_fd >= 0) {
    /* The client may have gone since the last poll (one that
     * connects again at once): look before refusing the new one.
     */
    svc.pfd = (struct pollfd){ .fd = tn.client_fd, .events = POLLIN };
    PT_SPAWN(pt, &svc.call.pt, nina_socket_poll_pt(&svc.call, &svc.pfd, 1, 0));
    if(svc.call.ret > 0) {
      svc.ev_fd = svc.pfd.fd;
      svc.ev_revents = svc.pfd.revents;
      PT_SPAWN(pt, &svc.event2_pt, telnet_event(&svc.event2_pt));
    }
  }
  if(tn.client_fd >= 0) {
    /* Too many connections. */
    LOG_ERR("Telnet client already connected.");
    PT_SPAWN(pt, &svc.call.pt, nina_socket_close_pt(&svc.call, svc.sock));
    PT_EXIT(pt);
  }

  svc.generation = tn.generation + 1;
  tn.rx_len = 0;
  tn.rx_generation = svc.generation;
  tn.cmd_len = 0;
  FAIR_MUTEX_LOCK(pt, &tn.conn_lock, &svc.waiter);
  tn.client_fd = svc.sock;
  tn.broken = false;
  tn.generation = svc.generation;
  shell_console_terminal_changed(&session.console);
  fair_mutex_unlock(&tn.conn_lock);
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* Zephyr's telnet_server_cb() for one socket: svc.ev_fd, svc.ev_revents.
 * Within telnet_accept() it runs on the client (svc.event2_pt), which
 * reaches neither telnet_accept() nor telnet_restart_server().
 */
static PT_THREAD(telnet_event(struct pt *pt))
{
  PT_BEGIN(pt);
  if(svc.ev_revents & (POLLERR | POLLNVAL)) {
    /* SO_ERROR: the NINA's sockets have none (0). */
    LOG_ERR("Telnet socket %d error (%d)", svc.ev_fd, 0);
    if(svc.ev_fd == tn.client_fd) {
      PT_SPAWN(pt, &svc.end_pt, telnet_end_client_connection(&svc.end_pt));
    } else {
      PT_SPAWN(pt, &svc.restart_pt, telnet_restart_server(&svc.restart_pt));
    }
    PT_EXIT(pt);
  }
  if(!(svc.ev_revents & POLLIN)) {
    PT_EXIT(pt);
  }
  if(svc.ev_fd == tn.listen_fd) {
    PT_SPAWN(pt, &svc.accept_pt, telnet_accept(&svc.accept_pt));
  } else if(svc.ev_fd == tn.client_fd) {
    PT_SPAWN(pt, &svc.recv_pt, telnet_recv(&svc.recv_pt));
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* A partial line may have waited TELNET_TIMEOUT: the session sends it if
 * it has, unless the session is sending (the C's service sends it itself,
 * when it gets the console).
 */
static void
line_flush_request(void)
{
  if(tn.line_len > 0) {
    tn.flush_req = true;
    process_poll(&shell_telnet_process);
  }
}
/*---------------------------------------------------------------------------*/
/* The task "telnet_service" (the C's service_main()). */
static PT_THREAD(telnet_service(struct pt *pt))
{
  PT_BEGIN(pt);
  svc.quiet = false;
  PT_SPAWN(pt, &svc.setup_pt, telnet_setup_server(&svc.setup_pt));
  if(svc.ret < 0) {
    /* No Telnet. */
    PT_EXIT(pt);
  }
  LOG_INF("Telnet shell backend initialized");

  for(;;) {
    if(tn.listen_fd < 0) {
      /* A restart failed: set the server up again. */
      wtimer_set(&svc.timer, time_us_64() + RESTART_RETRY_MS * 1000u);
      PT_WAIT_UNTIL(pt, wtimer_expired(&svc.timer));
      wtimer_stop(&svc.timer);
      svc.quiet = true;
      PT_SPAWN(pt, &svc.setup_pt, telnet_setup_server(&svc.setup_pt));
      if(svc.ret == 0) {
        LOG_INF("Telnet shell backend initialized");
      }
      continue;
    }
    if(tn.broken) {
      PT_SPAWN(pt, &svc.end_pt, telnet_end_client_connection(&svc.end_pt));
    }
    line_flush_request();

    svc.fds[0] = (struct pollfd){ .fd = tn.listen_fd, .events = POLLIN };
    /* A full input buffer waits for the session; errors still come. */
    svc.fds[1] = (struct pollfd){
      .fd = tn.client_fd,
      .events = tn.rx_len < sizeof(tn.rx_buf) ? POLLIN : 0,
    };
    PT_SPAWN(pt, &svc.call.pt,
             nina_socket_poll_pt(&svc.call, svc.fds, 2, TELNET_TIMEOUT));
    svc.ret = svc.call.ret;
    if(svc.ret < 0) {
      if(!svc.poll_failed) {
        LOG_ERR("Telnet poll failed (%d)", svc.ret);
      }
      svc.poll_failed = true;
      wtimer_set(&svc.timer, time_us_64() + TELNET_TIMEOUT * 1000u);
      PT_WAIT_UNTIL(pt, wtimer_expired(&svc.timer));
      wtimer_stop(&svc.timer);
      continue;
    }
    svc.poll_failed = false;
    if(svc.ret == 0) {
      continue;
    }
    if(svc.fds[0].revents != 0) {
      svc.ev_fd = svc.fds[0].fd;
      svc.ev_revents = svc.fds[0].revents;
      PT_SPAWN(pt, &svc.event_pt, telnet_event(&svc.event_pt));
    }
    if(svc.fds[0].fd != tn.listen_fd) {
      continue; /* restarted, or to be set up again: the client is gone */
    }
    if(svc.fds[1].fd >= 0 && svc.fds[1].fd == tn.client_fd &&
       svc.fds[1].revents != 0) {
      svc.ev_fd = svc.fds[1].fd;
      svc.ev_revents = svc.fds[1].revents;
      PT_SPAWN(pt, &svc.event_pt, telnet_event(&svc.event_pt));
    }
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static EXECUTOR_TASK(telnet_service_task, "telnet_service", EXECUTOR_MIDDLE, telnet_service);

/* The session ------------------------------------------------------------------*/

/* Zephyr's process_nl(): whether C ends a line. */
static bool
process_nl(char c)
{
  if(c != '\r' && c != '\n') {
    tn.last_nl = 0;
    return false;
  }
  if(tn.last_nl == 0 || (uint8_t)c == tn.last_nl) {
    tn.last_nl = (uint8_t)c;
    return true;
  }
  return false;
}
/*---------------------------------------------------------------------------*/
static void
session_write(const char *text)
{
  shell_console_write(&session.console, text, strlen(text));
}
/*---------------------------------------------------------------------------*/
/* Whether another client has come since the session took its input (while
 * a command ran or a write waited).
 */
static bool
session_client_changed(void)
{
  return tn.rx_generation != tn.session_generation;
}
/*---------------------------------------------------------------------------*/
/* Zephyr's state_collect() with echo off, for one received character: true
 * when it ends a line (in tn.cmd_buff, possibly empty).
 */
static bool
session_input(char c)
{
  if((uint8_t)c > 127) {
    return false; /* CONFIG_SHELL_ASCII_FILTER */
  }
  switch(tn.receive_state) {
  case RECEIVE_DEFAULT:
    if(process_nl(c)) {
      return true;
    }
    if(c == CHAR_ESC) {
      tn.receive_state = RECEIVE_ESC;
    } else if(isprint((unsigned char)c) && tn.cmd_buff_len + 1 < CMD_BUFF_SIZE) {
      tn.cmd_buff[tn.cmd_buff_len++] = c;
    }
    /* NUL, Tab, Backspace, Delete and the other control
     * characters: nothing, with echo off.
     */
    break;
  case RECEIVE_ESC:
    tn.receive_state = c == '[' ? RECEIVE_ESC_SEQ : RECEIVE_DEFAULT;
    break;
  default:
    /* The byte after "ESC [" is dropped with echo off. */
    tn.receive_state = RECEIVE_DEFAULT;
    break;
  }
  return false;
}
/*---------------------------------------------------------------------------*/
/* The ses.n bytes of ses.chunk the session took from the input of the
 * client of ses.generation, with each line that ends: "\n", the line run
 * (an empty one does nothing) with its command's protothread, the prompt.
 * The rest of them, after a line by the end of which another client has
 * come, are the previous client's: dropped (the next input starts a new
 * line), with no prompt.
 */
static PT_THREAD(session_take(struct pt *pt))
{
  PT_BEGIN(pt);
  if(ses.generation != tn.session_generation) {
    /* A new client: a new line. */
    tn.session_generation = ses.generation;
    tn.cmd_buff_len = 0;
    tn.last_nl = 0;
    tn.receive_state = RECEIVE_DEFAULT;
  }
  for(ses.i = 0; ses.i < ses.n; ses.i++) {
    if(!session_input(ses.chunk[ses.i])) {
      continue;
    }
    session_write("\n");
    PT_SPAWN(pt, &ses.drain_pt, tx_drain(&ses.drain_pt));
    if(tn.cmd_buff_len > 0 && !session_client_changed()) {
      tn.cmd_buff[tn.cmd_buff_len] = '\0';
      ses.running = shell_session_execute(&session, tn.cmd_buff);
      PT_SPAWN(pt, &ses.drain_pt, tx_drain(&ses.drain_pt));
      while(ses.running) {
        if(tn.flush_req) {
          tn.flush_req = false;
          ses.flush_block = false;
          PT_SPAWN(pt, &ses.flush_pt, line_flush(&ses.flush_pt));
        }
        ses.running = shell_session_command_step(&session);
        if(tn.tx_len > 0) {
          /* Its text, then the command runs again: the
           * events that came while the text was sent
           * were taken by the sends' waits.
           */
          PT_SPAWN(pt, &ses.drain_pt, tx_drain(&ses.drain_pt));
        } else if(ses.running) {
          PT_YIELD(pt);
        }
      }
    }
    tn.cmd_buff_len = 0;
    if(session_client_changed()) {
      break;
    }
    session_write(tn.prompt);
    PT_SPAWN(pt, &ses.drain_pt, tx_drain(&ses.drain_pt));
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* One wake of the process: the service's flush first (the C's service, of
 * a higher priority, sends a partial line that has waited before the text
 * that another thread writes at the same moment joins it), the other
 * processes' text, then the input in pieces until none is left, then what
 * is left in the line buffer.
 */
static PT_THREAD(session_run(struct pt *pt))
{
  bool key;

  PT_BEGIN(pt);
  do {
    ses.took = false;
    for(;;) {
      if(tn.flush_req) {
        tn.flush_req = false;
        ses.flush_block = false;
        PT_SPAWN(pt, &ses.flush_pt, line_flush(&ses.flush_pt));
      }
      if(tn.tx_len > 0) {
        PT_SPAWN(pt, &ses.drain_pt, tx_drain(&ses.drain_pt));
      }

      key = executor_lock();
      ses.n = MIN(tn.rx_len, sizeof(ses.chunk));
      memcpy(ses.chunk, tn.rx_buf, ses.n);
      memmove(tn.rx_buf, tn.rx_buf + ses.n, tn.rx_len - ses.n);
      tn.rx_len -= ses.n;
      ses.generation = tn.rx_generation;
      executor_unlock(key);
      if(ses.n == 0) {
        break;
      }
      ses.took = true;
      PT_SPAWN(pt, &ses.take_pt, session_take(&ses.take_pt));
    }
    if(ses.took) {
      ses.flush_block = true;
      PT_SPAWN(pt, &ses.flush_pt, line_flush(&ses.flush_pt));
    }
    /* The polls that came while the sends waited were taken by
     * the waits: what they were for is still here.
     */
  } while(tn.rx_len > 0 || tn.tx_len > 0 || tn.flush_req);
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* The process "shell_telnet" (the C's thread): polled by the service (input,
 * a flush), by the other processes' writes and by the
 * waits of its sends and its command.
 */
PROCESS_THREAD(shell_telnet_process, ev, data)
{
  (void)data;

  PROCESS_BEGIN();
  for(;;) {
    PROCESS_WAIT_EVENT_UNTIL(ev == PROCESS_EVENT_POLL);
    PROCESS_PT_SPAWN(&ses.run_pt, session_run(&ses.run_pt));
  }
  PROCESS_END();
}
/*---------------------------------------------------------------------------*/
int
shell_telnet_init(const char *prompt)
{
  tn.listen_fd = -1;
  tn.client_fd = -1;
  tn.prompt = prompt;
  shell_session_init(&session, "telnet", prompt, telnet_out, NULL);
  process_start(&shell_telnet_process, NULL);
  return executor_task_start(&telnet_service_task);
}
/*---------------------------------------------------------------------------*/
