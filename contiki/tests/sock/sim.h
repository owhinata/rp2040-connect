/* SPDX-License-Identifier: Apache-2.0 */
/* The simulated NINA-W102 of the socket layer's differential tests: the
 * NINA tests' (contiki/tests/nina/sim.h: the Embassy build's
 * embassy/tools/nina-ref/src/sim.rs and module.rs in C), with sim.rs's
 * actions (another task's socket call during a loop's wait).  Both sides
 * (ref.c: the shared C with its blocking waits; contiki.c: the Contiki-NG
 * layer's protothreads) call it at their boundary, and it writes each call
 * with its time into the transcript.  The clock is the fakes' TIMER
 * (tests/pico_fake: fake_now_us).
 *
 * Errors are the board's numbers (newlib's), as in sim.rs; a side
 * translates them at its boundary.
 */

#ifndef CONTIKI_TESTS_NINA_SIM_H
#define CONTIKI_TESTS_NINA_SIM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* A time that never comes (sim.rs's None). */
#define SIM_NEVER UINT64_MAX

/* The board's error numbers the tests use. */
#define B_EIO       5
#define B_ENOENT    2
#define B_EBUSY     16
#define B_ENODEV    19
#define B_ENOMEM    12
#define B_ETIMEDOUT 116
#define B_ENOTSUP   134

/* The pins and modes of port/nina_bus.h, as numbers. */
enum {
  SIM_PIN_CS,
  SIM_PIN_READY,
  SIM_PIN_RESET,
  SIM_PIN_IRQ
};
enum {
  SIM_MODE_OUTPUT_INACTIVE,
  SIM_MODE_OUTPUT_ACTIVE,
  SIM_MODE_OUTPUT_HIGH,
  SIM_MODE_INPUT
};

/* The module's answer to a command (sim.rs's Reply). */
struct sim_reply {
  uint64_t busy_us; /* SIM_NEVER: READY never comes back */
  uint8_t *bytes;
  size_t len;
  uint8_t fill;
  uint64_t ack_us; /* SIM_NEVER: READY stays active after CS */
  bool reset;
};

/* The command the module took. */
struct sim_command {
  size_t seq; /* from 1 */
  const uint8_t *raw;
  size_t len;
};

uint8_t sim_command_cmd(const struct sim_command *c);
/* The first byte of the first parameter (narrow lengths), or 0. */
uint8_t sim_command_index(const struct sim_command *c);

struct sim_reply sim_reply_raw(const uint8_t *bytes, size_t len);
/* START, the echo, the NPARAMS parameters P (lengths L), END, padded. */
struct sim_reply sim_reply_ok(uint8_t cmd, size_t nparams, const uint8_t *const *p,
                              const size_t *l);
struct sim_reply sim_reply_wide(uint8_t cmd, size_t nparams, const uint8_t *const *p,
                                const size_t *l);
/* One parameter. */
struct sim_reply sim_reply_ok1(uint8_t cmd, const uint8_t *p, size_t l);
struct sim_reply sim_reply_unknown(void);
struct sim_reply sim_reply_prefixed(struct sim_reply r, uint8_t b, size_t n);
/* The frame's bytes into OUT (its length). */
size_t sim_frame(uint8_t cmd, size_t nparams, const uint8_t *const *p, const size_t *l, bool wide,
                 uint8_t *out);

typedef struct sim_reply (*sim_responder_t)(const struct sim_command *c, void *ctx);

/* The n-th call (from 0) of a kind fails with the board's errno. */
struct sim_fault {
  size_t n;
  int err;
};

#define SIM_FAULTS_MAX 4

struct sim_faults {
  struct sim_fault initialize[SIM_FAULTS_MAX], configure[SIM_FAULTS_MAX], set[SIM_FAULTS_MAX],
                   get[SIM_FAULTS_MAX], select[SIM_FAULTS_MAX], transceive[SIM_FAULTS_MAX];
  size_t n_initialize, n_configure, n_set, n_get, n_select, n_transceive;
};

/* sim.rs's Config. */
struct sim_config {
  bool ready_irq;
  int event_start;
  uint64_t boot_us;
  uint64_t cmd_ack_us;
  /* Overrides of cmd_ack_us by the command select's number. */
  size_t cmd_ack_at_n[4];
  uint64_t cmd_ack_at_us[4];
  size_t n_cmd_ack_at;
  uint64_t idle_us;
  uint8_t cmd_miso;
  uint64_t byte_us;
  struct sim_faults faults;
  const uint64_t *irq_edges_us;
  size_t n_irq_edges;
  bool hooks;
  bool allowed;
  int ip_set;
  /* The times of another task's calls (sim.rs's actions), from the
   * scenario's start, in order: each one is due at the first sleep or
   * event wait that ends at or after it while the module is neither
   * selected nor held in reset (between two passes of a loop).
   */
  const uint64_t *actions_us;
  size_t n_actions;
  /* The actions that run right after the one before them, within the
   * same wait (NULL: none): they are never due by their own time, and
   * sim_take_chained() takes them.
   */
  const bool *actions_chained;
  uint64_t limit_us;
  /* The clock at the scenario's start (SIM_START_US by default). */
  uint64_t start_us;
};

void sim_config_default(struct sim_config *cfg);

/* The scenarios' start by default: the clock's (sim.rs's START_US). */
#define SIM_START_US 5000000u

/* A fresh module at the configuration's start_us (the fakes reset there
 * too).
 */
void sim_install(const struct sim_config *cfg, sim_responder_t responder, void *ctx);
const struct sim_config *sim_config(void);
/* The scenario's start (the times of the configuration and of the
 * network's events count from it).
 */
uint64_t sim_start_us(void);

/* nina_bus.h */
int sim_bus_initialize(void);
int sim_pin_configure(int pin, int mode);
int sim_pin_set(int pin, int value);
int sim_pin_get(int pin);
int sim_select(void);
void sim_deselect(void);
/* One transfer: 0 with RX (when not NULL), or the board's -errno.  *END:
 * when it ends (now + its bytes); sim_transceive() moves the clock there.
 */
int sim_transceive_begin(const uint8_t *tx, uint8_t *rx, size_t len, uint64_t *end);
int sim_transceive(const uint8_t *tx, uint8_t *rx, size_t len);

/* nina_os.h: each _begin() records the call and returns when its wait
 * ends; the call without it moves the clock there.
 */
int64_t sim_uptime_ms(void);
uint64_t sim_sleep_us_begin(uint32_t us);
uint64_t sim_sleep_ms_begin(uint32_t ms);
void sim_sleep_us(uint32_t us);
void sim_sleep_ms(uint32_t ms);
int sim_ready_start(void);
void sim_ready_arm(int desired);
uint64_t sim_ready_wait_begin(uint32_t ms);
void sim_ready_wait(uint32_t ms);
void sim_ready_disarm(void);
int sim_event_start(void);
uint32_t sim_event_seq(void);
uint64_t sim_event_wait_begin(uint32_t seq, uint32_t ms);
void sim_event_wait(uint32_t seq, uint32_t ms);
void sim_wifi_post(void);
uint64_t sim_wifi_wait_begin(uint32_t ms);
void sim_wifi_wait(uint32_t ms);

/* The Wi-Fi operations' callbacks and the reconnection hooks. */
int sim_ip_set(const uint8_t *addr, const uint8_t *netmask, const uint8_t *gateway);
void sim_link_up(void);
void sim_link_down(const uint8_t *addr);
void sim_connect_result(int status);
void sim_disconnected(int reason);
void sim_scan_result(int status, bool has, const uint8_t *ssid, uint8_t ssid_len, int32_t rssi,
                     uint8_t enc, const uint8_t *bssid, uint8_t channel);
bool sim_hook_allowed(void);
void sim_hook_pause(void);
void sim_hook_request(void);

/* At the end of a sleep in milliseconds or of an event wait: the next
 * action becomes due if its time has come (sim.rs's due_action()).
 */
void sim_due_action(void);
/* The due action's number, taken (-1: none is due). */
int sim_take_action(void);
/* After an action has ended: the next one if it is chained to it, taken
 * (-1: none).
 */
int sim_take_chained(void);

/* The clock moves on between operations. */
void sim_advance(uint64_t us);
/* Moves the clock to T (not past the scenario's limit). */
void sim_advance_to(uint64_t t);

/* A line of the transcript (printf's format), with the time. */
void sim_record(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

/* The transcript so far: its lines, hashed (FNV-1a), and their count;
 * with SIM_FULL set, the text itself (sim_text()).
 */
uint64_t sim_hash(void);
uint64_t sim_lines(void);
const char *sim_text(void);
/* The commands' bytes (byte 1 of each frame the module took), in order. */
size_t sim_commands(uint8_t *out, size_t cap);
/* The count of events whose line starts with NAME. */
uint64_t sim_count(const char *name);

/* The module of module.rs: the Wi-Fi commands' answers from its values,
 * with replies overridden by (command, count) and by sequence number.
 */
struct sim_net {
  uint8_t ssid[40];
  size_t ssid_len;
  int32_t rssi;
  uint8_t enc;
  uint8_t bssid[6]; /* in transmission order */
  uint8_t channel;
};

#define SIM_OVERRIDES_MAX 8

struct sim_module {
  uint8_t mac[6];
  bool caps_unknown;
  uint32_t caps;
  uint8_t fw[20];
  size_t fw_len;
  uint8_t conn_status[64];
  size_t n_conn_status;
  uint8_t set_net, power, disconnect;
  uint8_t ip[12];
  uint8_t ssid[40];
  size_t ssid_len;
  uint8_t bssid[6];
  int32_t rssi;
  uint8_t start_scan;
  uint8_t scan_states[64];
  size_t n_scan_states;
  struct sim_net nets[12];
  size_t n_nets;
  uint64_t busy_us;
  struct {
    uint8_t cmd;
    size_t n;
    struct sim_reply reply;
  } overrides[SIM_OVERRIDES_MAX];
  size_t n_overrides;
  /* The count of each command so far (the responder's). */
  size_t counts[256];
};

void sim_module_default(struct sim_module *m);
void sim_module_override(struct sim_module *m, uint8_t cmd, size_t n, struct sim_reply r);
/* The responder of a struct sim_module (CTX). */
struct sim_reply sim_module_responder(const struct sim_command *c, void *ctx);

#endif /* CONTIKI_TESTS_NINA_SIM_H */
