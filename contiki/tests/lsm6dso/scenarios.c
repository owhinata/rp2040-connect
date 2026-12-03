/* SPDX-License-Identifier: Apache-2.0 */
/* The scenarios of the LSM6DSOX's differential test (scenarios.h):
 * embassy/tools/lsm6dso-ref/tests/lsm6dso_traffic.rs, for what the
 * Contiki-NG driver has (not the ranges' settings nor the single reads,
 * which the sensor's command of a later stage uses).  Each scenario runs on
 * a fresh chip and driver; most again with a failure injected at each of
 * their bus transfers in turn, with -EIO and with -EAGAIN.  A run's
 * transcript (every line of the chip's log and every result) is written
 * whole for the run without a failure, as a hash and a count of lines for
 * the others.
 */

#include "scenarios.h"

#include <errno.h>
#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "chip.h"
#include "test.h"

static FILE *out;
static bool whole;
static uint32_t run_hash;
static unsigned long run_lines;

void
scenarios_vlog(const char *fmt, va_list ap)
{
  char line[512];
  int n = vsnprintf(line, sizeof(line), fmt, ap);

  CHECK(n >= 0 && (size_t)n < sizeof(line));
  for(int i = 0; i < n; i++) {
    run_hash = (run_hash ^ (uint8_t)line[i]) * 16777619U;
  }
  run_lines++;
  if(whole && out != NULL) {
    fputs(line, out);
  }
}
/*---------------------------------------------------------------------------*/
/* A result. */
static void rec(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

static void
rec(const char *fmt, ...)
{
  char line[512];
  va_list ap;

  va_start(ap, fmt);
  vsnprintf(line, sizeof(line), fmt, ap);
  va_end(ap);
  chip_log("= %s\n", line);
}
/*---------------------------------------------------------------------------*/
/* A small deterministic generator (xorshift32). */
static uint32_t rng_state;

static uint32_t
rng_next(void)
{
  rng_state ^= rng_state << 13;
  rng_state ^= rng_state >> 17;
  rng_state ^= rng_state << 5;
  return rng_state;
}
/*---------------------------------------------------------------------------*/
static uint32_t
rng_below(uint32_t n)
{
  return rng_next() % n;
}
/*---------------------------------------------------------------------------*/
static void
rng_seed(uint32_t seed)
{
  rng_state = seed * 2654435761U + 1U;
}
/*---------------------------------------------------------------------------*/
/* The board's values: high-performance modes, both sensors off, 8 g,
 * 2000 dps.
 */
static const struct side_init board_cfg = {
  .accel_range = 3,
  .gyro_range = 6,
};

static uint32_t
hash_bytes(const uint8_t *b, size_t n)
{
  uint32_t h = 2166136261U;

  for(size_t i = 0; i < n; i++) {
    h = (h ^ b[i]) * 16777619U;
  }
  return h;
}
/*---------------------------------------------------------------------------*/
static void
rec_rates(void)
{
  uint16_t a, g;

  side_rates(&a, &g);
  rec("rates %u %u", a, g);
}
/*---------------------------------------------------------------------------*/
static void
rec_cal(const char *what)
{
  struct lsm6dso_cal_status s;

  memset(&s, 0, sizeof(s));
  side_cal_status(&s);
  rec("%s %u %u %d %d %d %d %d %u %u", what, s.accel_gain, s.gyro_gain, s.accel_calibrated,
      s.gyro_calibrated, s.gyro_bias[0], s.gyro_bias[1], s.gyro_bias[2], s.gyro_bias_updates,
      s.gyro_bias_rejected);
}
/*---------------------------------------------------------------------------*/
static void
rec_copy(void)
{
  struct lsm6dso_cal a, g;

  memset(&a, 0, sizeof(a));
  memset(&g, 0, sizeof(g));
  side_copy_cal(&a, &g);
  rec("copy %08x %08x", hash_bytes((const void *)&a, sizeof(a)),
      hash_bytes((const void *)&g, sizeof(g)));
}
/*---------------------------------------------------------------------------*/
static void
rec_stats(void)
{
  struct lsm6dso_fifo_stats s;

  memset(&s, 0, sizeof(s));
  side_fifo_stats(&s);
  rec("stats %u %" PRIu64 " %" PRIu64 " %" PRIu64 " %u %u %u %u %d %u %u %u %u %d %d %d",
      s.generation, s.words_read, s.transfer_time_ns, s.max_transfer_time_ns, s.transfers,
      s.i2c_errors, s.buffer_too_small, s.overrun_observations, s.stop_error, s.accel_hz,
      s.gyro_hz, s.accel_ug_per_lsb, s.gyro_udps_per_lsb, s.freq_fine, s.active, s.fault);
}
/*---------------------------------------------------------------------------*/
static void
rec_status(const char *what, int r, const struct side_fifo_status *s)
{
  if(r) {
    rec("%s %d", what, r);
  } else {
    rec("%s 0 %u %d %d %d %d", what, s->words, s->watermark, s->full, s->overrun,
        s->overrun_latched);
  }
}
/*---------------------------------------------------------------------------*/
static void
rec_read(const char *what, size_t capacity)
{
  static uint8_t buf[1024 * 7];
  struct side_fifo_status s;
  int r;

  memset(buf, 0, sizeof(buf));
  memset(&s, 0, sizeof(s));
  r = side_fifo_read(buf, capacity, &s);
  rec_status(what, r, &s);
  if(r == 0) {
    rec("bytes %08x", hash_bytes(buf, (size_t)s.words * 7));
  }
}
/*---------------------------------------------------------------------------*/
static void
rec_fifo_status(const char *what)
{
  struct side_fifo_status s;
  int r;

  memset(&s, 0, sizeof(s));
  r = side_fifo_status(&s);
  rec_status(what, r, &s);
}
/*---------------------------------------------------------------------------*/
static int
rec_timestamp(void)
{
  uint32_t tick = 0;
  int64_t before = 0, after = 0;
  int r = side_read_timestamp(&tick, &before, &after);

  if(r) {
    rec("timestamp %d", r);
  } else {
    rec("timestamp 0 %u %lld %lld", tick, (long long)before, (long long)after);
  }
  return r;
}
/*---------------------------------------------------------------------------*/
/* A FIFO word: the tag and the tag counter, then three values. */
static void
word(uint8_t w[7], uint8_t tag, uint8_t cnt, int16_t x, int16_t y, int16_t z)
{
  const int16_t v[3] = { x, y, z };

  w[0] = (uint8_t)((tag << 3) | ((cnt & 3) << 1));
  for(int i = 0; i < 3; i++) {
    w[1 + 2 * i] = (uint8_t)v[i];
    w[2 + 2 * i] = (uint8_t)((uint16_t)v[i] >> 8);
  }
}
/*---------------------------------------------------------------------------*/
/* N words of a sensor at rest: gyro and accelerometer pairs, a timestamp
 * word every 16 words.
 */
static void
push(size_t n, uint32_t seed)
{
  static uint8_t words[1024][7];

  CHECK(n <= 1024);
  rng_seed(seed);
  for(size_t i = 0; i < n; i++) {
    uint8_t cnt = (uint8_t)(i / 2);
    int16_t a = (int16_t)rng_below(5) - 2, b = (int16_t)rng_below(5) - 2,
            c = (int16_t)rng_below(5) - 2;

    if(i % 16 == 15) {
      word(words[i], 4, cnt, (int16_t)i, 0, 0);
    } else if(i % 2 == 0) {
      word(words[i], 1, cnt, 12 + a, -7 + b, 3 + c);
    } else {
      word(words[i], 2, cnt, 20 + a, -15 + b, 4096 + c);
    }
  }
  chip_push_words((const uint8_t(*)[7]) words, n);
}
/*---------------------------------------------------------------------------*/
/* The registers of all banks set to random values (WHO_AM_I and the bank
 * select left as they are).
 */
static void
random_regs(uint32_t seed)
{
  rng_seed(seed);
  for(int bank = 0; bank < 3; bank++) {
    for(int reg = 0; reg < 256; reg++) {
      if(reg == 0x01 || (bank == CHIP_USER && reg == 0x0F)) {
        continue;
      }
      chip.regs[bank][reg] = (uint8_t)rng_next();
    }
  }
}
/*---------------------------------------------------------------------------*/
/* Mostly zero, a few with one bit set. */
static void
sparse_regs(uint32_t seed)
{
  rng_seed(seed);
  for(int bank = 0; bank < 3; bank++) {
    for(int reg = 0; reg < 256; reg++) {
      if(reg == 0x01 || (bank == CHIP_USER && reg == 0x0F)) {
        continue;
      }
      chip.regs[bank][reg] =
        rng_below(24) == 0 ? (uint8_t)(1U << rng_below(8)) : 0;
    }
  }
}
/*---------------------------------------------------------------------------*/
static void
stored_cals(void)
{
  struct lsm6dso_cal accel, gyro;

  lsm6dso_cal_nominal(&accel, LSM6DSO_CAL_ACCEL, 244);
  accel.bias[0] = 100;
  accel.bias[1] = -200;
  accel.bias[2] = 300;
  lsm6dso_cal_nominal(&gyro, LSM6DSO_CAL_GYRO, 70000);
  gyro.bias[0] = -512;
  gyro.bias[1] = 256;
  gyro.bias[2] = 1024;
  chip.lookup[0] = (struct chip_lookup){ LSM6DSO_CAL_ACCEL, 244, accel };
  chip.lookup[1] = (struct chip_lookup){ LSM6DSO_CAL_GYRO, 70000, gyro };
  chip.lookup[2] = (struct chip_lookup){ LSM6DSO_CAL_GYRO, 4375, gyro };
  chip.lookups = 3;
}
/* The runs --------------------------------------------------------------------*/

typedef void (*setup_fn)(void);
typedef void (*script_fn)(void);

static unsigned long runs;

/* One run: a fresh chip set up by SETUP (and the failure), a fresh driver,
 * the script.  The number of bus transfers.
 */
static long
run_once(const char *name, setup_fn setup, script_fn script, long fail_at, int err)
{
  chip_reset();
  if(setup) {
    setup();
  }
  chip.fail_at = fail_at;
  chip.fail_errno = err;
  side_reset();
  whole = fail_at < 0;
  run_hash = 2166136261U;
  run_lines = 0;
  if(whole) {
    fprintf(out, "== %s\n", name);
  }
  script();
  if(!whole) {
    fprintf(out, "== %s, transfer %ld fails (%d): %lu lines, %08x\n", name, fail_at,
            err, run_lines, run_hash);
  }
  runs++;
  return chip.transfers;
}
/*---------------------------------------------------------------------------*/
static void
compare(const char *name, setup_fn setup, script_fn script)
{
  (void)run_once(name, setup, script, -1, 0);
}
/*---------------------------------------------------------------------------*/
/* compare(), then again with a failure at each bus transfer in turn. */
static long
compare_failures(const char *name, setup_fn setup, script_fn script)
{
  long transfers = run_once(name, setup, script, -1, 0);

  for(long n = 0; n < transfers; n++) {
    (void)run_once(name, setup, script, n, EIO);
    (void)run_once(name, setup, script, n, EAGAIN);
  }
  return transfers;
}
/* The start ------------------------------------------------------------------*/

static struct side_init init_cfg;

static void
init_script(void)
{
  rec("init %d", side_init(&init_cfg));
  rec_rates();
  rec_cal("cal");
  rec_copy();
  rec_stats();
  rec("decimation %u", side_get_timestamp_decimation());
  side_set_cal_lookup();
  rec_cal("cal after lookup");
}
/*---------------------------------------------------------------------------*/
static uint32_t setup_seed;
static uint8_t setup_value;

static void
setup_random(void)
{
  random_regs(setup_seed);
}
/*---------------------------------------------------------------------------*/
static void
setup_master_on(void)
{
  chip.regs[CHIP_SENSOR_HUB][0x14] = 0x04;
}
/*---------------------------------------------------------------------------*/
static void
setup_master_on_random(void)
{
  random_regs(7);
  chip.regs[CHIP_SENSOR_HUB][0x14] = 0xff;
}
/*---------------------------------------------------------------------------*/
static void
setup_chip_id(void)
{
  chip.regs[CHIP_USER][CHIP_WHO_AM_I] = setup_value;
}
/*---------------------------------------------------------------------------*/
static void
setup_embedded_bank(void)
{
  chip.bank = CHIP_EMBEDDED;
  chip.regs[CHIP_USER][0x01] = 0x80;
}
/*---------------------------------------------------------------------------*/
static void
test_init(void)
{
  struct side_init cases[64];
  size_t n = 0;
  char name[96];

  init_cfg = board_cfg;
  CHECK(compare_failures("init", NULL, init_script) > 20);
  for(uint8_t pm = 0; pm < 4; pm++) {
    cases[n] = board_cfg;
    cases[n++].accel_pm = pm;
  }
  for(uint8_t pm = 0; pm < 3; pm++) {
    cases[n] = board_cfg;
    cases[n++].gyro_pm = pm;
  }
  for(uint8_t f = 1; f < 8; f++) {
    cases[n] = board_cfg;
    cases[n].accel_odr = 10;
    cases[n++].accel_lp_filter = f;
  }
  for(uint8_t r = 0; r < 4; r++) {
    for(int d = 0; d < 2; d++) {
      cases[n] = board_cfg;
      cases[n].accel_range = r;
      cases[n++].accel_range_double = d;
    }
  }
  for(int i = 0; i < 5; i++) {
    static const uint8_t ranges[] = { 0, 1, 2, 4, 6 };

    cases[n] = board_cfg;
    cases[n++].gyro_range = ranges[i];
  }
  for(int i = 0; i < 3; i++) {
    static const uint8_t odrs[] = { 1, 4, 10 };

    cases[n] = board_cfg;
    cases[n].accel_odr = odrs[i];
    cases[n++].gyro_odr = odrs[i];
  }
  for(size_t i = 0; i < n; i++) {
    init_cfg = cases[i];
    snprintf(name, sizeof(name), "init case %zu", i);
    compare_failures(name, NULL, init_script);
    snprintf(name, sizeof(name), "init case %zu on random registers", i);
    setup_seed = 100 + (uint32_t)i;
    compare(name, setup_random, init_script);
  }
  init_cfg = board_cfg;
  compare_failures("init, master on", setup_master_on, init_script);
  compare_failures("init, master on, random registers", setup_master_on_random, init_script);
  for(int i = 0; i < 4; i++) {
    static const uint8_t ids[] = { 0x00, 0x6B, 0x6A, 0xff };

    setup_value = ids[i];
    snprintf(name, sizeof(name), "init, chip id 0x%x", ids[i]);
    compare_failures(name, setup_chip_id, init_script);
  }
  compare_failures("init from the embedded bank", setup_embedded_bank, init_script);
  test_ok("lsm6dso: init");
}
/* The settings ---------------------------------------------------------------*/

static void
settings_script(void)
{
  /* Also outside 0..6667 where the low 16 bits are a rate. */
  static const int32_t freqs[] = { 6667, 0, 104, 12, 13, 26, 52, 833,
                                   6668, 65535, 65536, 65640, -1, -65535, -65536 };

  rec("init %d", side_init(&board_cfg));
  side_set_cal_lookup();
  for(size_t i = 0; i < sizeof(freqs) / sizeof(freqs[0]); i++) {
    rec("accel odr %d", side_accel_odr_set(freqs[i]));
    rec("gyro odr %d", side_gyro_odr_set(freqs[i]));
    rec_rates();
  }
  side_reload_cal();
  rec_cal("cal");
  rec_copy();
}
/*---------------------------------------------------------------------------*/
static void
setup_settings(void)
{
  stored_cals();
  chip.accel_out[0] = 1;
  chip.accel_out[1] = -2;
  chip.accel_out[2] = 3;
  chip.gyro_out[0] = -300;
  chip.gyro_out[1] = 200;
  chip.gyro_out[2] = 100;
}
/*---------------------------------------------------------------------------*/
static uint8_t fsm_a, fsm_b, fsm_odr;

static void
setup_fsm(void)
{
  stored_cals();
  chip.regs[CHIP_EMBEDDED][0x46] = fsm_a;
  chip.regs[CHIP_EMBEDDED][0x47] = fsm_b;
  chip.regs[CHIP_EMBEDDED][0x5F] = (uint8_t)(0x47 | (fsm_odr << 3));
}
/*---------------------------------------------------------------------------*/
static void
test_settings(void)
{
  static const uint8_t pairs[][2] = { { 0x01, 0x00 }, { 0x00, 0x80 }, { 0x00, 0x00 } };
  char name[96];

  compare_failures("settings", setup_settings, settings_script);
  for(fsm_odr = 0; fsm_odr < 4; fsm_odr++) {
    for(int i = 0; i < 3; i++) {
      fsm_a = pairs[i][0];
      fsm_b = pairs[i][1];
      snprintf(name, sizeof(name), "settings, FSM 0x%x 0x%x at %u", fsm_a, fsm_b,
               fsm_odr);
      compare_failures(name, setup_fsm, settings_script);
    }
  }
  for(uint32_t seed = 0; seed < 8; seed++) {
    setup_seed = 200 + seed;
    snprintf(name, sizeof(name), "settings on random registers %u", seed);
    compare(name, setup_random, settings_script);
  }
  test_ok("lsm6dso: settings");
}
/* The FIFO -------------------------------------------------------------------*/

static void
fifo_script(void)
{
  static const unsigned int decimations[] = { 5, 0, 1, 32, 8 };

  rec("init %d", side_init(&board_cfg));
  rec("start, sensors off %d", side_fifo_start(128, true, true));
  rec("accel odr %d", side_accel_odr_set(6667));
  rec("gyro odr %d", side_gyro_odr_set(6667));
  for(int i = 0; i < 5; i++) {
    rec("decimation %d", side_set_timestamp_decimation(decimations[i]));
    rec("decimation %u", side_get_timestamp_decimation());
  }
  rec_read("read, not started", 512);
  rec("start, watermark 0 %d", side_fifo_start(0, true, true));
  rec("start, no sensor %d", side_fifo_start(128, false, false));
  rec("start %d", side_fifo_start(128, true, true));
  rec("start again %d", side_fifo_start(128, true, true));
  rec("decimation while owned %d", side_set_timestamp_decimation(1));
  rec("odr while owned %d", side_accel_odr_set(104));
  rec("measure while owned %d", side_measure_gyro_bias());
  rec("route on %d", side_fifo_route_int1(true));
  rec_fifo_status("status, empty");
  rec_read("read, empty", 512);
  push(128, 1);
  rec_fifo_status("status, 128");
  rec_read("read, small buffer", 100);
  rec_read("read, 128", 512);
  push(9, 2);
  chip.overrun = true;
  rec_fifo_status("status, overrun");
  rec_read("read, overrun", 512);
  chip.overrun = false;
  chip.overrun_latched = true;
  push(3, 3);
  rec_read("read, overrun latched", 512);
  rec_stats();
  rec_timestamp();
  rec("pause %d", side_fifo_pause_batch());
  rec("route off %d", side_fifo_route_int1(false));
  rec("stop %d", side_fifo_stop());
  rec("stop again %d", side_fifo_stop());
  rec("pause, stopped %d", side_fifo_pause_batch());
  rec_stats();
  /* More than the FIFO holds: a fault until the stop. */
  rec("start, accel only %d", side_fifo_start(1, true, false));
  chip.fifo_reported = 600;
  rec_read("read, 600", 600);
  rec_fifo_status("status, faulty");
  rec_read("read, faulty", 600);
  rec("pause, faulty %d", side_fifo_pause_batch());
  rec_stats();
  rec("stop %d", side_fifo_stop());
  rec("start, gyro only %d", side_fifo_start(511, false, true));
  push(512, 4);
  rec_read("read, 512", 512);
  rec("stop %d", side_fifo_stop());
  rec_stats();
  rec("decimation %u", side_get_timestamp_decimation());
}
/*---------------------------------------------------------------------------*/
static void
test_fifo(void)
{
  char name[96];

  compare_failures("fifo", NULL, fifo_script);
  for(uint32_t seed = 0; seed < 8; seed++) {
    setup_seed = 300 + seed;
    snprintf(name, sizeof(name), "fifo on random registers %u", seed);
    compare(name, setup_random, fifo_script);
  }
  test_ok("lsm6dso: fifo");
}
/*---------------------------------------------------------------------------*/
/* INT1's routing with the other sources of INT1 and INT2 preset. */
static void
route_script(void)
{
  rec("init %d", side_init(&board_cfg));
  rec("on %d", side_fifo_route_int1(true));
  rec("off %d", side_fifo_route_int1(false));
  rec("off %d", side_fifo_route_int1(false));
  rec("on %d", side_fifo_route_int1(true));
}
/*---------------------------------------------------------------------------*/
struct preset {
  uint8_t bank, reg, value;
};

static const struct preset *route_preset;
static size_t route_preset_len;

static void
setup_route(void)
{
  for(size_t i = 0; i < route_preset_len; i++) {
    chip.regs[route_preset[i].bank][route_preset[i].reg] = route_preset[i].value;
  }
}
/*---------------------------------------------------------------------------*/
static void
setup_sparse(void)
{
  sparse_regs(setup_seed);
}
/*---------------------------------------------------------------------------*/
static void
test_route_int1(void)
{
  static const struct preset presets[][2] = {
    { { 0 } },
    { { CHIP_USER, 0x0D, 0x01 } },
    { { CHIP_USER, 0x5E, 0x02 } },
    { { CHIP_USER, 0x5E, 0x80 } },
    { { CHIP_USER, 0x13, 0x20 }, { CHIP_USER, 0x0E, 0x04 } },
    { { CHIP_USER, 0x13, 0x20 }, { CHIP_USER, 0x5F, 0x01 } },
    { { CHIP_USER, 0x13, 0x20 } },
    { { CHIP_USER, 0x0E, 0x01 } },
    { { CHIP_USER, 0x0E, 0x80 } },
    { { CHIP_USER, 0x5F, 0x04 } },
    { { CHIP_USER, 0x5F, 0x02 } },
    { { CHIP_USER, 0x5F, 0x01 } },
    { { CHIP_USER, 0x0E, 0x40 } },
    { { CHIP_EMBEDDED, 0x0A, 0xff } },
    { { CHIP_EMBEDDED, 0x0A, 0x47 } },
    { { CHIP_EMBEDDED, 0x0B, 0x10 } },
    { { CHIP_EMBEDDED, 0x0C, 0x01 } },
    { { CHIP_EMBEDDED, 0x0E, 0x08 }, { CHIP_EMBEDDED, 0x0F, 0x01 } },
    { { CHIP_USER, 0x58, 0x80 } },
    { { CHIP_USER, 0x58, 0x7f }, { CHIP_USER, 0x0D, 0x08 } },
  };
  char name[96];

  for(size_t i = 0; i < sizeof(presets) / sizeof(presets[0]); i++) {
    route_preset = presets[i];
    route_preset_len = presets[i][1].value ? 2 : presets[i][0].value ? 1 : 0;
    snprintf(name, sizeof(name), "route %zu", i);
    compare_failures(name, setup_route, route_script);
  }
  for(uint32_t seed = 0; seed < 64; seed++) {
    setup_seed = 400 + seed;
    snprintf(name, sizeof(name), "route on random registers %u", seed);
    compare_failures(name, setup_random, route_script);
    setup_seed = 600 + seed;
    snprintf(name, sizeof(name), "route on sparse registers %u", seed);
    compare(name, setup_sparse, route_script);
  }
  test_ok("lsm6dso: route_int1");
}
/*---------------------------------------------------------------------------*/
/* The timestamp's reads.  The board clock advances 13 us a reading: 26 us
 * from before the first read to after the second allow 26 / 20 + 4 = 5
 * ticks.
 */
static const uint32_t timestamp_pairs[][2] = {
  { 100, 150 }, { 0x000000ff, 0x00010100 }, { 0xfffffff0, 0x00000010 }, { 7, 7 }, { 7, 12 },
  { 7, 13 }, { 0xfffffffe, 0x00000001 }, { 0x1fe, 0x2ff }, { 0x1fe, 0x200 }, { 9, 8 },
};
#define TIMESTAMP_PAIRS (sizeof(timestamp_pairs) / sizeof(timestamp_pairs[0]))
static int timestamp_results[TIMESTAMP_PAIRS];

static void
setup_timestamps(void)
{
  for(size_t i = 0; i < TIMESTAMP_PAIRS; i++) {
    chip_push_timestamp(timestamp_pairs[i][0]);
    chip_push_timestamp(timestamp_pairs[i][1]);
  }
}
/*---------------------------------------------------------------------------*/
static void
timestamp_script(void)
{
  for(size_t i = 0; i < TIMESTAMP_PAIRS; i++) {
    timestamp_results[i] = rec_timestamp();
  }
}
/*---------------------------------------------------------------------------*/
static void
test_read_timestamp(void)
{
  static const int expected[TIMESTAMP_PAIRS] = { -EAGAIN, -EAGAIN, -EAGAIN, 0, 0,
                                                 -EAGAIN, 0, -EAGAIN, 0, -EAGAIN };

  (void)run_once("timestamp", setup_timestamps, timestamp_script, -1, 0);
  CHECK(memcmp(timestamp_results, expected, sizeof(expected)) == 0);
  compare_failures("timestamp", setup_timestamps, timestamp_script);
  test_ok("lsm6dso: read_timestamp");
}
/* The bias at rest -------------------------------------------------------------*/

static uint16_t measure_accel_hz, measure_gyro_hz;

static void
measure_script(void)
{
  rec("init %d", side_init(&board_cfg));
  side_set_cal_lookup();
  rec("accel odr %d", side_accel_odr_set(measure_accel_hz));
  rec("gyro odr %d", side_gyro_odr_set(measure_gyro_hz));
  rec("measure %d", side_measure_gyro_bias());
  rec_rates();
  rec_cal("cal");
  rec_copy();
}
/*---------------------------------------------------------------------------*/
static void
at_rest(void)
{
  chip.accel_out[0] = 10;
  chip.accel_out[1] = -20;
  chip.accel_out[2] = 4096;
  chip.gyro_out[0] = -30;
  chip.gyro_out[1] = 12;
  chip.gyro_out[2] = 5;
}
/*---------------------------------------------------------------------------*/
static void
setup_moving(void)
{
  at_rest();
  chip.gyro_motion = 400;
}
/*---------------------------------------------------------------------------*/
static void
setup_far(void)
{
  at_rest();
  chip.gyro_out[0] = 3000;
  chip.gyro_out[1] = -3000;
  chip.gyro_out[2] = 3000;
  stored_cals();
}
/*---------------------------------------------------------------------------*/
static void
setup_near(void)
{
  at_rest();
  chip.gyro_out[0] = -2;
  chip.gyro_out[1] = 1;
  chip.gyro_out[2] = 4;
  stored_cals();
}
/*---------------------------------------------------------------------------*/
static void
test_measure_gyro_bias(void)
{
  static const uint16_t rates[][2] = { { 0, 0 }, { 6667, 6667 }, { 104, 0 }, { 0, 12 } };
  char name[96];

  for(int i = 0; i < 4; i++) {
    measure_accel_hz = rates[i][0];
    measure_gyro_hz = rates[i][1];
    snprintf(name, sizeof(name), "measure at rest, %u %u Hz", measure_accel_hz,
             measure_gyro_hz);
    CHECK(compare_failures(name, at_rest, measure_script) > 40);
    snprintf(name, sizeof(name), "measure moving, %u %u Hz", measure_accel_hz,
             measure_gyro_hz);
    compare(name, setup_moving, measure_script);
  }
  measure_accel_hz = 0;
  measure_gyro_hz = 0;
  compare("measure, far from the stored bias", setup_far, measure_script);
  compare("measure, near the stored bias", setup_near, measure_script);
  test_ok("lsm6dso: measure_gyro_bias");
}
/* The stream ------------------------------------------------------------------*/

static void
stream_prepare(void)
{
  rec("init %d", side_init(&board_cfg));
  side_set_cal_lookup();
  rec("accel odr %d", side_accel_odr_set(6667));
  rec("gyro odr %d", side_gyro_odr_set(6667));
  rec("watermark %d", side_stream_set_watermark(128));
}
/*---------------------------------------------------------------------------*/
static void
rec_state(void)
{
  bool requested, active, irq_active;

  side_stream_state(&requested, &active, &irq_active);
  rec("state %d %d %d", requested, active, irq_active);
}
/*---------------------------------------------------------------------------*/
/* One step: 'I' idle, 'B' a batch, 'E' the end. */
static char
run(const char *what)
{
  unsigned long before = chip.logged;
  char step;

  side_stream_run();
  step = chip.logged != before && (chip.last == 'B' || chip.last == 'E') ? chip.last : 'I';
  rec("%s %c", what, step);
  rec_state();
  return step;
}
/*---------------------------------------------------------------------------*/
static void
drain(void)
{
  for(int i = 0; i < 4; i++) {
    if(run("drain") == 'E') {
      break;
    }
  }
}
/*---------------------------------------------------------------------------*/
static void
stream_script(void)
{
  stream_prepare();
  rec("submit %d", side_stream_submit());
  rec("watermark while served %d", side_stream_set_watermark(64));
  run("start");
  run("idle");
  push(100, 1);
  run("below the watermark");
  push(28, 2);
  run("batch");
  push(300, 3);
  run("batch");
  run("idle");
  for(int i = 0; i < 6; i++) {
    push(128 + (size_t)i, 10 + (uint32_t)i);
    run("batch");
  }
  rec_cal("cal");
  /* A graceful stop with words left. */
  push(50, 4);
  rec("request stop %d", side_stream_request_stop());
  drain();
  rec_stats();
  rec("request stop, ended %d", side_stream_request_stop());
  /* An overrun. */
  rec("submit %d", side_stream_submit());
  run("start");
  push(200, 5);
  chip.overrun = true;
  run("overrun");
  rec_stats();
  /* A cancel. */
  rec("submit %d", side_stream_submit());
  run("start");
  push(130, 6);
  run("batch");
  side_stream_cancel();
  rec_state();
  rec_stats();
  /* A graceful stop before the batch: INT1's level active at the start. */
  chip.int1.level = 1;
  rec("submit %d", side_stream_submit());
  run("start");
  push(140, 7);
  rec("request stop %d", side_stream_request_stop());
  drain();
  rec_stats();
  rec_timestamp();
  rec_rates();
}
/*---------------------------------------------------------------------------*/
static void
setup_stream_random(void)
{
  random_regs(setup_seed);
  stored_cals();
}
/*---------------------------------------------------------------------------*/
static void
failures_script(void)
{
  bool requested, active, irq_active;

  stream_prepare();
  rec("submit %d", side_stream_submit());
  if(run("start") == 'I') {
    push(128, 1);
    run("batch");
  }
  rec_stats();
  side_stream_state(&requested, &active, &irq_active);
  if(!requested) {
    rec("submit %d", side_stream_submit());
    run("start again");
    rec_stats();
  }
}
/*---------------------------------------------------------------------------*/
static void
setup_int1_not_ready(void)
{
  chip.int1.ready = false;
}
/*---------------------------------------------------------------------------*/
static void
setup_int1_enable(void)
{
  chip.int1.enable_error = -EIO;
}
/*---------------------------------------------------------------------------*/
static void
setup_int1_get(void)
{
  chip.int1.level = -EBUSY;
}
/*---------------------------------------------------------------------------*/
static void
setup_int1_disable(void)
{
  chip.int1.level = -EBUSY;
  chip.int1.disable_error = -EINVAL;
}
/*---------------------------------------------------------------------------*/
static void
setup_clock(void)
{
  chip.clock_error = ENODEV;
}
/*---------------------------------------------------------------------------*/
/* A graceful stop whose drain fails at the clock, and whose stop's INT1
 * disable fails.
 */
static void
drain_script(void)
{
  stream_prepare();
  rec("submit %d", side_stream_submit());
  run("start");
  push(40, 2);
  rec("request stop %d", side_stream_request_stop());
  chip.int1.disable_error = -EINVAL;
  chip.clock_error = ENODEV;
  run("drain");
  rec_stats();
}
/*---------------------------------------------------------------------------*/
static void
test_stream(void)
{
  char name[96];

  CHECK(compare_failures("stream", stored_cals, stream_script) > 100);
  compare_failures("INT1 not ready", setup_int1_not_ready, failures_script);
  compare_failures("INT1 enable fails", setup_int1_enable, failures_script);
  compare_failures("INT1 get fails", setup_int1_get, failures_script);
  compare_failures("INT1 disable fails", setup_int1_disable, failures_script);
  compare_failures("clock fails", setup_clock, failures_script);
  compare_failures("drain fails", NULL, drain_script);
  for(uint32_t seed = 0; seed < 16; seed++) {
    setup_seed = 500 + seed;
    snprintf(name, sizeof(name), "stream on random registers %u", seed);
    compare(name, setup_stream_random, stream_script);
  }
  test_ok("lsm6dso: stream");
}
/*---------------------------------------------------------------------------*/
void
scenarios_run(const char *path)
{
  out = fopen(path, "w");
  CHECK(out != NULL);
  test_init();
  test_settings();
  test_fifo();
  test_route_int1();
  test_read_timestamp();
  test_measure_gyro_bias();
  test_stream();
  fclose(out);
  out = NULL;
  dprintf(1, "%lu runs\n", runs);
  test_done();
}
/*---------------------------------------------------------------------------*/
