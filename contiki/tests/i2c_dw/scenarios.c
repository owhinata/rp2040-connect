/* SPDX-License-Identifier: Apache-2.0 */
/* The scenarios of the I2C differential tests (scenarios.h): the Embassy
 * build's embassy/tools/i2c-dw-ref/tests/diff.rs, with the same
 * operations, faults and expected results.  Each runs in a child process
 * (the core's state is in statics) on a fresh simulated chip
 * (sim.h) from the time 1 s, and writes its transcript: the chip's
 * (every register access and DMA call with its time, the bus, the log
 * lines) and the side's (the start's result, each operation's result and
 * bytes read, the DMA counters, the quarantine, the end time).
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#include "fake_pico.h"
#include "hardware/timer.h"
#include "scenarios.h"
#include "sim.h"
#include "test.h"

#define MSG_READ    0x01
#define MSG_STOP    0x02
#define MSG_RESTART 0x04
#define MSG_ADDR10  0x08

/* zephyr/drivers/i2c.h */
#define SPEED_STANDARD  1
#define SPEED_FAST      2
#define SPEED_FAST_PLUS 3
#define SPEED_HIGH      4
#define SPEED_SET(s)    (((uint32_t)(s) << 1) & (0x7u << 1))
#define MODE_CONTROLLER (1u << 4)

#define ANY 1000 /* an expected result that is not checked */

enum op_kind {
  OP_TRANSFER,
  OP_CONFIGURE,
  OP_DMA,
  OP_WAIT,
  OP_RECOVER,
};

struct op_msg {
  bool read;
  uint32_t len;
  uint8_t flags;
  /* A read's buffer starts this many bytes (0 to 3) after a 4-byte
   * boundary.
   */
  uint8_t offset;
  uint8_t data[300];
};

struct op {
  enum op_kind kind;
  uint8_t n;
  struct op_msg m[3];
  uint16_t addr;
  uint32_t config;
  bool on;
  uint64_t us;
};

#define OPS_MAX 1024

static struct op ops[OPS_MAX];
static int nops;
static int want[OPS_MAX];
static int nwant;
static const char *path;
static char *transcript;

#define TRANSCRIPT_SIZE (64u << 20)

static struct op *
op_new(enum op_kind kind)
{
  CHECK(nops < OPS_MAX);
  ops[nops] = (struct op){ .kind = kind };
  return &ops[nops++];
}
/*---------------------------------------------------------------------------*/
static void
msg_write(struct op *o, const uint8_t *data, uint32_t len, uint8_t flags)
{
  struct op_msg *m = &o->m[o->n++];

  CHECK(len <= sizeof(m->data));
  m->read = false;
  m->len = len;
  m->flags = flags;
  if(len > 0) {
    memcpy(m->data, data, len);
  }
}
/*---------------------------------------------------------------------------*/
static void
msg_read(struct op *o, uint32_t len, uint8_t flags)
{
  struct op_msg *m = &o->m[o->n++];

  m->read = true;
  m->len = len;
  m->flags = flags;
}
/*---------------------------------------------------------------------------*/
static void
msg_read_at(struct op *o, uint32_t len, uint8_t flags, uint8_t offset)
{
  msg_read(o, len, flags);
  o->m[o->n - 1].offset = offset;
}
/*---------------------------------------------------------------------------*/
/* i2c_burst_read(): the register, then N bytes with RESTART. */
static void
burst_at(uint16_t addr, uint8_t reg, uint32_t n)
{
  struct op *o = op_new(OP_TRANSFER);

  o->addr = addr;
  msg_write(o, &reg, 1, 0);
  msg_read(o, n, MSG_RESTART | MSG_STOP);
}
/*---------------------------------------------------------------------------*/
static void
burst(uint8_t reg, uint32_t n)
{
  burst_at(0x6a, reg, n);
}
/*---------------------------------------------------------------------------*/
/* i2c_write(), i2c_read() */
static void
write_bytes(const uint8_t *bytes, uint32_t len)
{
  struct op *o = op_new(OP_TRANSFER);

  o->addr = 0x6a;
  msg_write(o, bytes, len, MSG_STOP);
}
/*---------------------------------------------------------------------------*/
static void
read_bytes(uint32_t n)
{
  struct op *o = op_new(OP_TRANSFER);

  o->addr = 0x6a;
  msg_read(o, n, MSG_STOP);
}
/*---------------------------------------------------------------------------*/
static void
configure(uint32_t config)
{
  op_new(OP_CONFIGURE)->config = config;
}
/*---------------------------------------------------------------------------*/
static void
speed(uint32_t class)
{
  configure(MODE_CONTROLLER | SPEED_SET(class));
}
/*---------------------------------------------------------------------------*/
static void
dma(bool on)
{
  op_new(OP_DMA)->on = on;
}
/*---------------------------------------------------------------------------*/
/* i2c_recover_bus() (diff.rs's Op::Recover). */
static void
recover(void)
{
  op_new(OP_RECOVER);
}
/*---------------------------------------------------------------------------*/
/* US microseconds pass without the driver (diff.rs's Op::Wait). */
static void
wait_us(uint64_t us)
{
  op_new(OP_WAIT)->us = us;
}
/*---------------------------------------------------------------------------*/
static void
expect(int n, const int *results)
{
  nwant = n;
  memcpy(want, results, (size_t)n * sizeof(int));
}
/*---------------------------------------------------------------------------*/
#define EXPECT(...) \
        do { \
          const int r_[] = { __VA_ARGS__ }; \
          expect((int)(sizeof(r_) / sizeof(r_[0])), r_); \
        } while(0)

static void
begin(void)
{
  nops = 0;
  nwant = 0;
}
/*---------------------------------------------------------------------------*/
/* One operation on the side, into the transcript; its result. */
static int
run_op(const struct op *o)
{
  static uint8_t bufs[3][4096 + 4] __attribute__((aligned(4)));
  struct side_msg msgs[3];
  uintptr_t rx;
  int r = 0;

  switch(o->kind) {
  case OP_TRANSFER:
    for(int i = 0; i < o->n; i++) {
      uint8_t *buf = bufs[i] + o->m[i].offset;

      if(o->m[i].read) {
        memset(buf, 0xee, o->m[i].len);
      } else {
        memcpy(buf, o->m[i].data, o->m[i].len);
      }
      msgs[i] = (struct side_msg){
        .buf = buf,
        .len = o->m[i].len,
        .flags = (uint8_t)(o->m[i].read ? (o->m[i].flags | MSG_READ)
                : (o->m[i].flags & ~MSG_READ)),
      };
    }
    (void)sim_take_rx_bytes();
    r = side_transfer(msgs, o->n, o->addr);
    sim_note("result %d @%llu\n", r, (unsigned long long)fake_now_us);
    /* A DMA read lands in the DMA buffer at the low two address bits
     * of the message's buffer, for the copy by words.
     */
    rx = sim_take_rx_bytes();
    if(rx) {
      CHECK((rx & 3U) == ((uintptr_t)msgs[o->n - 1].buf & 3U));
    }
    for(int i = 0; i < o->n; i++) {
      if(!o->m[i].read) {
        continue;
      }
      sim_note("read");
      for(uint32_t k = 0; k < o->m[i].len; k++) {
        sim_note(" %02x", msgs[i].buf[k]);
      }
      sim_note("\n");
    }
    break;
  case OP_CONFIGURE:
    r = side_configure(o->config);
    sim_note("result %d @%llu\n", r, (unsigned long long)fake_now_us);
    break;
  case OP_DMA:
    side_dma_enabled(o->on);
    sim_note("dma %s\n", o->on ? "on" : "off");
    break;
  case OP_RECOVER:
    r = side_recover();
    sim_note("result %d @%llu\n", r, (unsigned long long)fake_now_us);
    break;
  case OP_WAIT:
    sim_note("wait %llu\n", (unsigned long long)o->us);
    fake_time_set(fake_now_us + o->us);
    sim_step();
    break;
  }
  return r;
}
/*---------------------------------------------------------------------------*/
static void
run(const char *name, const struct sim_script *script)
{
  pid_t pid;
  int status;

  fflush(NULL);
  pid = fork();
  CHECK(pid >= 0);
  if(pid == 0) {
    uint32_t stats[4];
    int results[OPS_MAX];
    int nresults = 0;
    FILE *f;

    transcript = malloc(TRANSCRIPT_SIZE);
    CHECK(transcript != NULL);
    fake_reset(1000000);
    sim_reset(script, transcript, TRANSCRIPT_SIZE);
    sim_note("scenario %s\n", name);
    sim_note("init %d\n", side_init());
    for(int i = 0; i < nops; i++) {
      int r = run_op(&ops[i]);

      if(ops[i].kind != OP_DMA && ops[i].kind != OP_WAIT) {
        results[nresults++] = r;
      }
    }
    side_stats(stats);
    sim_note("stats %u %u %u %u\n", stats[0], stats[1], stats[2], stats[3]);
    sim_note("quarantined %d\n", side_quarantined());
    sim_note("end @%llu\n", (unsigned long long)fake_now_us);

    f = fopen(path, "a");
    CHECK(f != NULL);
    fputs(sim_transcript(), f);
    fclose(f);

    if(nwant > 0) {
      CHECK(nwant == nresults);
      for(int i = 0; i < nwant; i++) {
        if(want[i] != ANY && want[i] != results[i]) {
          dprintf(2, "FAIL %s: result %d is %d, not %d\n", name, i,
                  results[i], want[i]);
          exit(1);
        }
      }
    }
    exit(0);
  }
  CHECK(waitpid(pid, &status, 0) == pid);
  if(!WIFEXITED(status) || WEXITSTATUS(status) != 0) {
    dprintf(2, "FAIL: scenario %s\n", name);
    exit(1);
  }
}
/*---------------------------------------------------------------------------*/
static struct sim_script
script_steps(uint32_t steps)
{
  struct sim_script s = SIM_SCRIPT_DEFAULT;

  s.steps_per_irq = steps;
  return s;
}
/*---------------------------------------------------------------------------*/
/* A small generator (xorshift), so that the runs repeat. */
static uint64_t rng_state;

static uint64_t
rng_next(void)
{
  rng_state ^= rng_state << 13;
  rng_state ^= rng_state >> 7;
  rng_state ^= rng_state << 17;
  return rng_state;
}
/*---------------------------------------------------------------------------*/
static uint64_t
rng_below(uint64_t n)
{
  return rng_next() % n;
}
/*---------------------------------------------------------------------------*/
void
scenarios_run(const char *transcript_path)
{
  struct sim_script s;
  char name[64];
  static const uint8_t reg_a7[] = { 0x10, 0xa7 };
  static const uint8_t reg_20[] = { 0x10, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10,
                                    11, 12, 13, 14, 15, 16, 17, 18, 19, 20 };
  static const uint8_t nack3[] = { 0x10, 1, 2, 3 };
  static const uint8_t nack4[] = { 0x10, 4 };
  static const uint32_t steps_bursts[] = { 0, 1, 2, 3, 5, 8, 13, 20 };
  static const uint32_t big[] = { 63, 64, 65, 100, 255, 256 };
  struct op *o;

  path = transcript_path;

  begin();
  burst(0x0f, 1);
  EXPECT(0);
  s = SIM_SCRIPT_DEFAULT;
  run("who_am_i", &s);
  test_ok("i2c: who_am_i");

  begin();
  write_bytes(reg_a7, sizeof(reg_a7));
  write_bytes(reg_20, sizeof(reg_20));
  burst(0x10, 3);
  EXPECT(0, 0, 0);
  run("register_writes", &s);
  test_ok("i2c: register_writes");

  /* Every length of the interrupt path and around the DMA's bounds, with
   * the handler late by 0 to 20 bus steps.
   */
  for(unsigned int k = 0; k < sizeof(steps_bursts) / sizeof(steps_bursts[0]); k++) {
    begin();
    for(uint32_t n = 1; n <= 40; n++) {
      burst(0x78, n);
      read_bytes(n);
    }
    for(unsigned int b = 0; b < sizeof(big) / sizeof(big[0]); b++) {
      burst(0x78, big[b]);
      read_bytes(big[b]);
    }
    nwant = nops;
    memset(want, 0, sizeof(want));
    snprintf(name, sizeof(name), "burst_lengths %u", steps_bursts[k]);
    s = script_steps(steps_bursts[k]);
    run(name, &s);
  }
  test_ok("i2c: burst_lengths");

  for(uint32_t steps = 0; steps <= 17; steps += steps == 0 ? 4 : 13) {
    begin();
    burst(0x78, 31);
    burst(0x78, 32);
    burst(0x78, 3584);
    burst(0x78, 3585);
    read_bytes(32);
    EXPECT(0, 0, 0, 0, 0);
    snprintf(name, sizeof(name), "dma_bounds %u", steps);
    s = script_steps(steps);
    run(name, &s);
  }
  test_ok("i2c: dma_bounds");

  /* The DMA writes a read at the low two address bits of the message's
   * buffer (run_op() checks it), for each of them.
   */
  for(uint8_t offset = 0; offset < 4; offset++) {
    static const uint8_t reg_78 = 0x78;

    begin();
    o = op_new(OP_TRANSFER);
    o->addr = 0x6a;
    msg_write(o, &reg_78, 1, 0);
    msg_read_at(o, 64, MSG_RESTART | MSG_STOP, offset);
    EXPECT(0);
    snprintf(name, sizeof(name), "dma_read_alignment %u", offset);
    s = SIM_SCRIPT_DEFAULT;
    run(name, &s);
  }
  test_ok("i2c: dma_read_alignment");

  begin();
  dma(false);
  burst(0x78, 64);
  dma(true);
  burst(0x78, 64);
  EXPECT(0, 0);
  s = SIM_SCRIPT_DEFAULT;
  run("dma_off_and_on", &s);
  test_ok("i2c: dma_off_and_on");

  begin();
  burst(0x78, 100);
  burst(0x78, 33);
  EXPECT(0, 0);
  s = SIM_SCRIPT_DEFAULT;
  s.dma_irq_first = true;
  s.dma_burst = 1;
  run("dma_irq_order", &s);
  test_ok("i2c: dma_irq_order");

  for(uint32_t steps = 0; steps <= 3; steps += 3) {
    static const uint8_t two[] = { 1, 2 };

    begin();
    burst_at(0x6b, 0x0f, 1);
    o = op_new(OP_TRANSFER);
    o->addr = 0x10;
    msg_write(o, two, 2, MSG_STOP);
    o = op_new(OP_TRANSFER);
    o->addr = 0x77;
    msg_read(o, 1, MSG_STOP);
    burst_at(0x6b, 0x78, 64);
    o = op_new(OP_TRANSFER);
    o->addr = 0x6b;
    msg_read(o, 64, MSG_STOP);
    burst(0x0f, 1);
    EXPECT(-EIO, -EIO, -EIO, -EIO, -EIO, 0);
    snprintf(name, sizeof(name), "address_nack %u", steps);
    s = script_steps(steps);
    run(name, &s);
  }
  test_ok("i2c: address_nack");

  begin();
  write_bytes(nack3, sizeof(nack3));
  write_bytes(nack4, sizeof(nack4));
  burst(0x10, 2);
  EXPECT(ANY, 0, 0);
  s = SIM_SCRIPT_DEFAULT;
  s.nack_data = 3;
  run("data_nack", &s);
  test_ok("i2c: data_nack");

  /* "i2c scan"'s probes: a write of no bytes is refused before anything
   * is sent; then reads of one byte over the addresses.
   */
  begin();
  o = op_new(OP_TRANSFER);
  o->addr = 0x04;
  msg_write(o, NULL, 0, MSG_STOP);
  want[0] = -ENOTSUP;
  for(uint16_t a = 0x04; a <= 0x77; a++) {
    o = op_new(OP_TRANSFER);
    o->addr = a;
    msg_read(o, 1, MSG_STOP);
    want[nops - 1] = a == 0x6a ? 0 : -EIO;
  }
  nwant = nops;
  s = SIM_SCRIPT_DEFAULT;
  run("scan", &s);
  test_ok("i2c: scan");

  begin();
  {
    static const uint8_t r0f = 0x0f;

    o = op_new(OP_TRANSFER);
    o->addr = 0x6a;
    msg_write(o, &r0f, 1, 0);
    msg_read(o, 0, MSG_STOP);
    o = op_new(OP_TRANSFER);
    o->addr = 0x6a;
    msg_write(o, NULL, 0, 0);
    msg_read(o, 1, MSG_STOP);
    burst(0x0f, 1);
  }
  EXPECT(-ENOTSUP, -ENOTSUP, 0);
  run("zero_length_messages", &s);
  test_ok("i2c: zero_length_messages");

  begin();
  o = op_new(OP_TRANSFER);
  o->addr = 0x80;
  msg_read(o, 1, MSG_STOP);
  o = op_new(OP_TRANSFER);
  o->addr = 0x6a;
  msg_read(o, 1, MSG_STOP | MSG_ADDR10);
  o = op_new(OP_TRANSFER);
  o->addr = 0x6a;
  EXPECT(-EINVAL, -EINVAL, 0);
  run("bad_requests", &s);
  test_ok("i2c: bad_requests");

  begin();
  speed(SPEED_STANDARD);
  burst(0x0f, 1);
  speed(SPEED_FAST);
  burst(0x0f, 1);
  speed(SPEED_HIGH);
  speed(0);
  speed(7);
  burst(0x78, 40);
  speed(SPEED_FAST_PLUS);
  burst(0x0f, 1);
  configure(SPEED_SET(SPEED_FAST) | 1);
  EXPECT(0, 0, 0, 0, -EINVAL, -EINVAL, -EINVAL, 0, 0, 0, -EINVAL);
  run("speeds", &s);
  test_ok("i2c: speeds");

  /* Several messages: register then data without STOP (a burst write), a
   * repeated start into a second write, reads without RESTART, STOP
   * after each message.
   */
  begin();
  {
    static const uint8_t r20 = 0x20, r21 = 0x21, r0f = 0x0f;
    static const uint8_t d987[] = { 9, 8, 7 }, d5 = 5, d12[] = { 1, 2 };

    o = op_new(OP_TRANSFER);
    o->addr = 0x6a;
    msg_write(o, &r20, 1, 0);
    msg_write(o, d987, 3, MSG_STOP);
    o = op_new(OP_TRANSFER);
    o->addr = 0x6a;
    msg_write(o, &r20, 1, 0);
    msg_write(o, &d5, 1, MSG_RESTART | MSG_STOP);
    o = op_new(OP_TRANSFER);
    o->addr = 0x6a;
    msg_write(o, &r20, 1, MSG_STOP);
    msg_read(o, 3, MSG_STOP);
    o = op_new(OP_TRANSFER);
    o->addr = 0x6a;
    msg_read(o, 2, 0);
    msg_read(o, 40, MSG_STOP);
    o = op_new(OP_TRANSFER);
    o->addr = 0x6a;
    msg_write(o, &r21, 1, 0);
    msg_write(o, d12, 2, 0);
    msg_read(o, 2, MSG_RESTART);
    o = op_new(OP_TRANSFER);
    o->addr = 0x6a;
    msg_read(o, 1, 0);
    msg_write(o, &r0f, 1, 0);
    msg_read(o, 33, MSG_RESTART);
  }
  EXPECT(0, 0, 0, 0, 0, 0);
  run("message_lists", &s);
  test_ok("i2c: message_lists");

  for(uint32_t steps = 0; steps <= 2; steps += 2) {
    /* The interrupt path: the bus stops after 5 commands. */
    begin();
    burst(0x78, 20);
    EXPECT(-ETIMEDOUT);
    s = script_steps(steps);
    s.stuck_after = 5;
    snprintf(name, sizeof(name), "timeouts %u", steps);
    run(name, &s);
  }
  /* The DMA path, the abort working: -ETIMEDOUT, the channels released,
   * the next read by DMA too (on a bus that stays stuck).
   */
  begin();
  burst(0x78, 64);
  burst(0x78, 64);
  EXPECT(-ETIMEDOUT, ANY);
  s = SIM_SCRIPT_DEFAULT;
  s.stuck_after = 10;
  run("timeouts dma", &s);
  test_ok("i2c: timeouts");

  /* The abort never finishes (the bus stays held): each next transfer
   * starts with the controller's reset and times out again; the
   * channels released, no quarantine.
   */
  begin();
  burst(0x78, 64);
  burst(0x0f, 1);
  speed(SPEED_FAST);
  EXPECT(-ETIMEDOUT, -ETIME, 0);
  s = SIM_SCRIPT_DEFAULT;
  s.stuck_after = 10;
  s.abort_fails = true;
  run("abort_unfinished", &s);
  test_ok("i2c: abort_unfinished");

  /* The bus released, the controller wedged: the next transfer resets
   * it and works (also after a configuration), and so do DMA reads.
   */
  begin();
  burst(0x78, 64);
  wait_us(500000);
  burst(0x0f, 1);
  burst(0x78, 64);
  EXPECT(-ETIMEDOUT, 0, 0);
  s = SIM_SCRIPT_DEFAULT;
  s.stuck_after = 10;
  s.abort_fails = true;
  s.wedge = true;
  s.release_at_us = 2500000;
  run("abort_unfinished_released", &s);
  begin();
  burst(0x78, 64);
  wait_us(500000);
  speed(SPEED_FAST);
  burst(0x0f, 1);
  EXPECT(-ETIMEDOUT, 0, 0);
  run("abort_unfinished_released_configure", &s);
  test_ok("i2c: abort_unfinished_released");

  /* The interrupt path: the controller wedged once the bus was held,
   * its abort finishing; the transfer after the release resets it and
   * works, the one after that needs no reset.
   */
  begin();
  burst(0x78, 20);
  wait_us(1500000);
  burst(0x0f, 1);
  burst(0x0f, 1);
  EXPECT(-ETIMEDOUT, 0, 0);
  s = SIM_SCRIPT_DEFAULT;
  s.stuck_after = 5;
  s.wedge = true;
  s.release_at_us = 2500000;
  run("master_wedged", &s);
  /* The bus still held at the next transfer: reset, timeout again; the
   * one after the release resets again and works.
   */
  begin();
  burst(0x78, 20);
  burst(0x0f, 1);
  wait_us(2000000);
  burst(0x0f, 1);
  EXPECT(-ETIMEDOUT, -ETIME, 0);
  s.release_at_us = 3500000;
  run("master_wedged_bus_low", &s);
  test_ok("i2c: master_wedged");

  /* The target left holding SDA: the reset's bus clear clocks SCL until
   * it lets go (1, 9 clocks), then a STOP; never: -ETIME, tried again at
   * the next transfer; SCL still held: no clock.
   */
  for(int k = 0; k < 3; k++) {
    static const uint32_t holds[] = { 1, 9, SIM_SDA_HOLD_NEVER };
    static const char *const names[] = { "bus_clear_1", "bus_clear_9",
                                         "bus_clear_never" };

    begin();
    burst(0x78, 20);
    wait_us(1500000);
    burst(0x0f, 1);
    burst(0x0f, 1);
    if(k < 2) {
      EXPECT(-ETIMEDOUT, 0, 0);
    } else {
      EXPECT(-ETIMEDOUT, -ETIME, -ETIME);
    }
    s = SIM_SCRIPT_DEFAULT;
    s.stuck_after = 5;
    s.wedge = true;
    s.release_at_us = 2500000;
    s.sda_hold = holds[k];
    run(names[k], &s);
  }
  begin();
  burst(0x78, 20);
  burst(0x0f, 1);
  wait_us(2000000);
  burst(0x0f, 1);
  EXPECT(-ETIMEDOUT, -ETIME, 0);
  s.sda_hold = 1;
  s.release_at_us = 3500000;
  run("bus_clear_scl_low", &s);
  test_ok("i2c: bus_clear");

  /* i2c_recover_bus(): the same at once. */
  begin();
  burst(0x78, 20);
  wait_us(1500000);
  recover();
  burst(0x0f, 1);
  EXPECT(-ETIMEDOUT, 0, 0);
  s.release_at_us = 2500000;
  run("recover_1", &s);
  begin();
  burst(0x78, 20);
  wait_us(1500000);
  recover();
  recover();
  EXPECT(-ETIMEDOUT, -EBUSY, -EBUSY);
  s.sda_hold = SIM_SDA_HOLD_NEVER;
  run("recover_never", &s);
  begin();
  burst(0x78, 20);
  recover();
  wait_us(2000000);
  recover();
  burst(0x0f, 1);
  EXPECT(-ETIMEDOUT, -EBUSY, 0, 0);
  s.sda_hold = 1;
  s.release_at_us = 3500000;
  run("recover_scl_low", &s);
  begin();
  recover();
  burst(0x0f, 1);
  EXPECT(0, 0);
  s = SIM_SCRIPT_DEFAULT;
  run("recover_idle", &s);
  test_ok("i2c: recover");

  /* Channels that did not stop: quarantined for good, also once the bus
   * is released.
   */
  for(int ch = 0; ch <= 1; ch++) {
    begin();
    burst(0x78, 64);
    burst(0x0f, 1);
    wait_us(500000);
    burst(0x0f, 1);
    speed(SPEED_FAST);
    EXPECT(-EIO, -EIO, -EIO, -EIO);
    s = SIM_SCRIPT_DEFAULT;
    s.stuck_after = 10;
    s.dma_stuck_channel = ch;
    s.release_at_us = 2500000;
    snprintf(name, sizeof(name), "quarantine_channels %d", ch);
    run(name, &s);
  }
  test_ok("i2c: quarantine_channels");

  for(int ch = 0; ch <= 1; ch++) {
    for(uint32_t at = 0; at <= 5; at += 5) {
      begin();
      burst(0x78, 64);
      burst(0x78, 40);
      EXPECT(-EIO, ANY);
      s = SIM_SCRIPT_DEFAULT;
      s.dma_bus_error_channel = ch;
      s.dma_bus_error_at = at;
      snprintf(name, sizeof(name), "dma_bus_errors %d %u", ch, at);
      run(name, &s);
    }
  }
  test_ok("i2c: dma_bus_errors");

  begin();
  burst(0x78, 64);
  EXPECT(-ETIMEDOUT);
  s = SIM_SCRIPT_DEFAULT;
  s.stuck_after = 12;
  s.dma_late_completion = true;
  run("late_completions", &s);
  test_ok("i2c: late_completions");

  /* SCL_STUCK_LOW is in the DMA read's interrupt mask only: the interrupt
   * path times out, the DMA read fails at once.
   */
  for(int k = 0; k < 2; k++) {
    begin();
    burst(0x78, k == 0 ? 20 : 64);
    burst(0x0f, 1);
    EXPECT(k == 0 ? -ETIMEDOUT : -EIO, ANY);
    s = SIM_SCRIPT_DEFAULT;
    s.stuck_after = 6;
    s.scl_stuck_irq = true;
    snprintf(name, sizeof(name), "scl_stuck %d", k);
    run(name, &s);
  }
  test_ok("i2c: scl_stuck");

  for(uint32_t at = 1; at <= 4; at *= 2) {
    begin();
    burst(0x78, 8);
    burst(0x78, 40);
    burst(0x0f, 1);
    EXPECT(ANY, ANY, 0);
    s = SIM_SCRIPT_DEFAULT;
    s.arb_lost_at = at;
    snprintf(name, sizeof(name), "arbitration_lost %u", at);
    run(name, &s);
  }
  test_ok("i2c: arbitration_lost");

  /* Random message lists, lengths, addresses, speeds, DMA switches and
   * faults.
   */
  rng_state = UINT64_C(0x123456789abcdef1);
  for(int r = 0; r < 150; r++) {
    s = SIM_SCRIPT_DEFAULT;
    s.steps_per_irq = (uint32_t)rng_below(12);
    s.dma_irq_first = rng_below(2) == 0;
    s.dma_burst = 1 + (uint32_t)rng_below(6);
    switch(rng_below(10)) {
    case 0:
      s.nack_data = 1 + (uint32_t)rng_below(30);
      break;
    case 1:
      s.stuck_after = 1 + (uint32_t)rng_below(200);
      break;
    case 2:
      s.arb_lost_at = 1 + (uint32_t)rng_below(50);
      break;
    case 3:
      s.stuck_after = 1 + (uint32_t)rng_below(100);
      s.abort_fails = rng_below(2) != 0;
      s.dma_late_completion = rng_below(2) == 0;
      break;
    case 4:
      s.dma_bus_error_channel = (int)rng_below(2);
      s.dma_bus_error_at = (uint32_t)rng_below(40);
      break;
    default:
      break;
    }
    begin();
    for(uint64_t k = 1 + rng_below(8); k > 0; k--) {
      switch(rng_below(12)) {
      case 0:
        speed(1 + (uint32_t)rng_below(4));
        break;
      case 1:
        dma(rng_below(3) != 0);
        break;
      default:
        o = op_new(OP_TRANSFER);
        o->addr = rng_below(8) == 0 ? (uint16_t)(0x10 + rng_below(0x60))
                  : 0x6a;
        for(uint64_t m = 1 + rng_below(3); m > 0; m--) {
          uint8_t flags;
          uint32_t len;
          uint8_t data[300];

          switch(rng_below(4)) {
          case 0:
            flags = MSG_STOP;
            break;
          case 1:
            flags = MSG_RESTART;
            break;
          default:
            flags = 0;
            break;
          }
          switch(rng_below(5)) {
          case 0:
            len = 0;
            break;
          case 1:
            len = 1 + (uint32_t)rng_below(4);
            break;
          case 2:
            len = 1 + (uint32_t)rng_below(40);
            break;
          case 3:
            len = 28 + (uint32_t)rng_below(10);
            break;
          default:
            len = 1 + (uint32_t)rng_below(300);
            break;
          }
          if(rng_below(2) == 0) {
            for(uint32_t i = 0; i < len; i++) {
              data[i] = (uint8_t)rng_next();
            }
            msg_write(o, data, len, flags);
          } else {
            msg_read(o, len, flags);
          }
        }
        break;
      }
    }
    snprintf(name, sizeof(name), "random %d", r);
    run(name, &s);
  }
  test_ok("i2c: random (150 scenarios)");
  test_done();
}
/*---------------------------------------------------------------------------*/
