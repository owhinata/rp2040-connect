/* SPDX-License-Identifier: Apache-2.0 */
/* The host test of the Contiki-NG build's key-value store: the files that
 * the firmware adds as the other builds on the Pico SDK do
 * (common/compat/port/pico_sdk/kv.cmake, common/services/kv/port/pico_sdk/
 * kv_store.cmake: the store, the copies of Zephyr's settings and NVS, the
 * flash device and map of the area, the RP2040's flash operations on the
 * Pico SDK), compiled as the firmware compiles them, on this build's part
 * of the Zephyr compatibility layer (contiki/lib/compat: k_mutex as a
 * nesting count) and the fake of the board's flash (tests/pico_fake/
 * fake_flash.c: the area where the firmware reads it, the SDK's program,
 * erase and flash_safe_execute(), each operation checked to come with the
 * interrupts disabled, inside the area and aligned).  The area's bounds are
 * the board's linker symbols (contiki/tests/host_tests.cmake: --defsym).
 *
 * Each start of the firmware runs in a child process (the settings and NVS
 * keep their state in static variables; the flash is shared):
 *
 * - an area as another OS's firmware leaves it (Zephyr's NVS with the
 *   settings' entries of the store and a Wi-Fi credential, written here
 *   byte by byte in Zephyr's format, computed independently as
 *   common/tests/kv_settings.c does): the mount and the reads neither
 *   program nor erase, every value reads back, the area is unchanged;
 * - a new key and a changed value: only appended, in Zephyr's format,
 *   with the next name ID; everything that was there is left as it was; a
 *   later start reads all of them;
 * - a key deleted; the store full of writes (garbage collection) keeps the
 *   other OS's Wi-Fi credential;
 * - data that is neither Zephyr's NVS nor erased: every call fails with
 *   -EILSEQ, nothing is written, the log says so; kv_store_wipe() erases
 *   it and the store works on the empty area;
 * - every flash operation goes through flash_safe_execute() and the
 *   interrupts are enabled again after it.
 *
 * Built and run by contiki/tests/host_tests.cmake.
 */

#define _GNU_SOURCE

#include <errno.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <zephyr/settings/settings.h>

#include "fake_flash.h"
#include "fake_pico.h"
#include "flash_kv.h"
#include "flash_kv_os.h"
#include "hardware/sync.h"
#include "idle-arch.h"
#include "kv_store.h"
#include "settings_priv.h"
#include "test.h"

/* The platform's wait (contiki/platform/platform.c), which the layer's
 * waits call: the store does not wait; one WFI of the fake.
 */
void
idle_arch_wait(const volatile bool *flag, uint64_t end_us)
{
  (void)flag;
  (void)end_us;
  __wfi();
}
/*---------------------------------------------------------------------------*/
/* settings_init.c */
extern bool settings_subsys_initialized;

/* The layer's assertion (Z_OS_ASSERT(), contiki/lib/compat), fault.c's on
 * the board.
 */
void app_assert_failed(const char *file, int line);

void
app_assert_failed(const char *file, int line)
{
  dprintf(2, "assertion failed: %s:%d\n", file, line);
  CHECK(false);
}
/* The log ------------------------------------------------------------------*/

static char log_buf[8192];

void
app_log_vprintf(int level, const char *module, const char *func, const char *fmt, va_list ap)
{
  static const char *const names[] = { "", "err", "wrn", "inf", "dbg" };
  size_t n = strlen(log_buf);

  (void)func;
  n += (size_t)snprintf(log_buf + n, sizeof(log_buf) - n, "<%s> %s: ", names[level], module);
  n += (size_t)vsnprintf(log_buf + n, sizeof(log_buf) - n, fmt, ap);
  snprintf(log_buf + n, sizeof(log_buf) - n, "\n");
}
/*---------------------------------------------------------------------------*/
void
app_log_printf(int level, const char *module, const char *func, const char *fmt, ...)
{
  va_list ap;

  va_start(ap, fmt);
  app_log_vprintf(level, module, func, fmt, ap);
  va_end(ap);
}
/*---------------------------------------------------------------------------*/
bool
app_log_ratelimit_pass(uint32_t *last_ms, uint32_t *skipped, uint32_t rate_ms,
                       uint32_t *skipped_out)
{
  (void)last_ms;
  (void)skipped;
  (void)rate_ms;
  *skipped_out = 0;
  return true;
}
/* Starts -------------------------------------------------------------------*/

/* Runs FN as one start of the firmware, in a child process: the bounds of
 * the area from the linker script, as console.c finds them, then FN.
 */
static void
boot(void (*fn)(void))
{
  pid_t pid;
  int status;

  pid = fork();
  CHECK(pid >= 0);
  if(pid == 0) {
    log_buf[0] = '\0';
    CHECK(flash_kv_os_initialize() == 0);
    fn();
    CHECK(fake_primask == 0);
    _exit(0);
  }
  CHECK(waitpid(pid, &status, 0) == pid);
  CHECK(WIFEXITED(status) && WEXITSTATUS(status) == 0);
  CHECK(fake_flash->safe_calls == fake_flash->programs + fake_flash->erases);
}
/* Zephyr's NVS format, computed here -----------------------------------------*/

/* CRC-8, polynomial 0x07, MSB first: crc8_ccitt() of Zephyr's sys/crc.h. */
static uint8_t
ref_crc8(uint8_t crc, const uint8_t *p, size_t n)
{
  for(size_t i = 0; i < n; i++) {
    crc ^= p[i];
    for(int b = 0; b < 8; b++) {
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}
/*---------------------------------------------------------------------------*/
/* The 8 bytes of an ATE: id, offset, len (little-endian), part 0xff, CRC. */
static void
ref_ate(uint8_t out[8], uint16_t id, uint16_t offset, uint16_t len)
{
  out[0] = (uint8_t)id;
  out[1] = (uint8_t)(id >> 8);
  out[2] = (uint8_t)offset;
  out[3] = (uint8_t)(offset >> 8);
  out[4] = (uint8_t)len;
  out[5] = (uint8_t)(len >> 8);
  out[6] = 0xff;
  out[7] = ref_crc8(0xff, out, 7);
}
/*---------------------------------------------------------------------------*/
static bool
is_ate(uint32_t slot, uint16_t id, uint16_t offset, uint16_t len)
{
  uint8_t want[8];

  ref_ate(want, id, offset, len);
  return memcmp(&fake_flash_area[slot], want, 8) == 0;
}
/*---------------------------------------------------------------------------*/
static bool
erased(uint32_t from, uint32_t to)
{
  for(uint32_t i = from; i < to; i++) {
    if(fake_flash_area[i] != 0xff) {
      return false;
    }
  }
  return true;
}
/*---------------------------------------------------------------------------*/
/* The writer of sector 0 as Zephyr's settings on NVS leave it: data from
 * the start up, ATEs from the top down, below the garbage collector's
 * "done" ATE (id 0xffff) in the first slot that NVS writes on an empty
 * area.  A new setting is the name counter (id 0x8000, the new name ID),
 * the value (name ID + 0x4000) and the name (name ID), in that order
 * (settings_nvs.c); a changed value is its value entry only.
 */
static uint16_t ref_data;
static uint16_t ref_slot;
static uint16_t ref_last_id;

static void
ref_entry(uint16_t id, const void *data, uint16_t len)
{
  ref_ate(&fake_flash_area[ref_slot], id, ref_data, len);
  memcpy(&fake_flash_area[ref_data], data, len);
  ref_data += len;
  ref_slot -= 8;
}
/*---------------------------------------------------------------------------*/
static void
ref_setting(const char *name, const void *value, uint16_t len)
{
  uint8_t count[2];

  ref_last_id++;
  count[0] = (uint8_t)ref_last_id;
  count[1] = (uint8_t)(ref_last_id >> 8);
  ref_entry(0x8000, count, 2);
  ref_entry(ref_last_id + 0x4000, value, len);
  ref_entry(ref_last_id, name, (uint16_t)strlen(name));
}
/*---------------------------------------------------------------------------*/
static void
ref_start(void)
{
  memset(fake_flash_area, 0xff, FLASH_KV_SIZE);
  ref_ate(&fake_flash_area[0xff0], 0xffff, 0, 0);
  ref_data = 0;
  ref_slot = 0xfe8;
  ref_last_id = 0x8000;
}
/* What another OS's firmware stored ---------------------------------------*/

static const uint8_t session[4] = { 0, 0, 0, 7 };
static const uint8_t cal[12] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12 };
/* A stand-in of a Wi-Fi credential (wifi_credentials_backend_settings.c:
 * the entry "wifi_cred/<n>"), which the store does not read.
 */
static uint8_t cred[64];

static uint8_t snapshot[FLASH_KV_SIZE];

static void
expect_value(const char *key, const void *want, size_t len)
{
  uint8_t value[KV_STORE_VALUE_MAX];

  CHECK(kv_store_get(key, value, sizeof(value)) == (ssize_t)len);
  CHECK(memcmp(value, want, len) == 0);
}
/*---------------------------------------------------------------------------*/
static void
expect_stored(void)
{
  expect_value("imu.port", "18830", 5);
  expect_value("imu.session", session, sizeof(session));
  expect_value("imu.cal.gyro.6667", cal, sizeof(cal));
}
/*---------------------------------------------------------------------------*/
static void
boot_read(void)
{
  CHECK(kv_store_init() == 0);
  expect_stored();
  CHECK(strstr(log_buf, "<inf> fs_nvs: 2 Sectors of 4096 bytes\n") != NULL);
  CHECK(strstr(log_buf, "<err>") == NULL);
}
/*---------------------------------------------------------------------------*/
static void
boot_write(void)
{
  CHECK(kv_store_init() == 0);
  CHECK(kv_store_set("imu.host", "10.42.0.1", 9) == 0);
  CHECK(kv_store_set("imu.port", "18831", 5) == 0);
}
/*---------------------------------------------------------------------------*/
static void
boot_read_written(void)
{
  CHECK(kv_store_init() == 0);
  expect_value("imu.port", "18831", 5);
  expect_value("imu.host", "10.42.0.1", 9);
  expect_value("imu.session", session, sizeof(session));
  expect_value("imu.cal.gyro.6667", cal, sizeof(cal));
}
/*---------------------------------------------------------------------------*/
static void
test_other_os(void)
{
  unsigned long ops;
  uint16_t data, slot;

  for(size_t i = 0; i < sizeof(cred); i++) {
    cred[i] = (uint8_t)(0x40 + i);
  }
  ref_start();
  ref_setting("app_kv/imu.port", "18830", 5);
  ref_setting("app_kv/imu.session", session, sizeof(session));
  ref_setting("wifi_cred/0", cred, sizeof(cred));
  ref_setting("app_kv/imu.cal.gyro.6667", cal, sizeof(cal));
  memcpy(snapshot, fake_flash_area, sizeof(snapshot));

  /* Read only: nothing programmed or erased, the area as it was. */
  ops = fake_flash->programs + fake_flash->erases;
  boot(boot_read);
  CHECK(fake_flash->programs + fake_flash->erases == ops);
  CHECK(memcmp(fake_flash_area, snapshot, sizeof(snapshot)) == 0);
  test_ok("another OS's area: mounted and read without a flash write");

  /* A new key, then a changed value: appended after what was there. */
  data = ref_data;
  slot = ref_slot;
  boot(boot_write);
  CHECK(fake_flash->erases == 0);
  CHECK(memcmp(fake_flash_area, snapshot, data) == 0);
  CHECK(memcmp(&fake_flash_area[slot + 8], &snapshot[slot + 8], 0x1000 - (slot + 8u)) == 0);
  CHECK(erased(0x1000, FLASH_KV_SIZE));
  ref_setting("app_kv/imu.host", "10.42.0.1", 9);
  ref_entry(0x8001 + 0x4000, "18831", 5);
  CHECK(ref_last_id == 0x8005);
  CHECK(memcmp(&fake_flash_area[data],
               "\x05\x80"
               "10.42.0.1"
               "app_kv/imu.host"
               "18831",
               2 + 9 + 15 + 5) == 0);
  CHECK(is_ate(slot, 0x8000, data, 2));
  CHECK(is_ate(slot - 8, 0xc005, data + 2, 9));
  CHECK(is_ate(slot - 16, 0x8005, data + 11, 15));
  CHECK(is_ate(slot - 24, 0xc001, data + 26, 5));
  CHECK(erased(ref_data, ref_slot + 8));
  boot(boot_read_written);
  test_ok("another OS's area: a new key and a changed value appended in Zephyr's format, "
          "the rest untouched");
}
/*---------------------------------------------------------------------------*/
static void
boot_delete(void)
{
  uint8_t value[8];

  CHECK(kv_store_init() == 0);
  CHECK(kv_store_delete("imu.host") == 0);
  CHECK(kv_store_get("imu.host", value, sizeof(value)) == -ENOENT);
}
/*---------------------------------------------------------------------------*/
static void
boot_fill(void)
{
  char value[100], key[16];

  CHECK(kv_store_init() == 0);
  CHECK(kv_store_get("imu.host", value, sizeof(value)) == -ENOENT);
  for(int i = 0; i < 120; i++) {
    snprintf(key, sizeof(key), "w.%d", i % 3);
    memset(value, 'a' + i % 26, sizeof(value));
    CHECK(kv_store_set(key, value, sizeof(value)) == 0);
    expect_value(key, value, sizeof(value));
  }
}
/*---------------------------------------------------------------------------*/
static int cred_found;

static int
cred_load(const char *key, size_t len, settings_read_cb read_cb, void *cb_arg,
          void *param)
{
  uint8_t value[sizeof(cred)];

  (void)param;
  if(strcmp(key, "0") == 0 && len == sizeof(cred) &&
     read_cb(cb_arg, value, sizeof(value)) == (ssize_t)sizeof(value) &&
     memcmp(value, cred, sizeof(cred)) == 0) {
    cred_found++;
  }
  return 0;
}
/*---------------------------------------------------------------------------*/
static void
boot_after_fill(void)
{
  CHECK(kv_store_init() == 0);
  expect_value("imu.port", "18831", 5);
  expect_value("imu.session", session, sizeof(session));
  expect_value("imu.cal.gyro.6667", cal, sizeof(cal));
  CHECK(settings_load_subtree_direct("wifi_cred", cred_load, NULL) == 0);
  CHECK(cred_found == 1);
}
/*---------------------------------------------------------------------------*/
static void
test_delete_and_fill(void)
{
  unsigned long erases = fake_flash->erases;

  boot(boot_delete);
  boot(boot_fill);
  CHECK(fake_flash->erases > erases);
  boot(boot_after_fill);
  test_ok("delete, and a full store's garbage collection keeps the other entries");
}
/*---------------------------------------------------------------------------*/
static void
boot_foreign(void)
{
  char value[8];

  CHECK(kv_store_init() == -EILSEQ);
  CHECK(kv_store_get("imu.port", value, sizeof(value)) == -EILSEQ);
  CHECK(kv_store_set("imu.port", "18830", 5) == -EILSEQ);
  CHECK(strstr(log_buf, "<err> flash_kv: Key-value area 0xffe000-0xffffff holds data that "
                        "is not Zephyr's NVS\n") != NULL);
  CHECK(strstr(log_buf, "<err> flash_kv: Not used; \"kv wipe confirm\" erases it (all keys "
                        "and Wi-Fi credentials)\n") != NULL);
}
/*---------------------------------------------------------------------------*/
static void
boot_wipe(void)
{
  CHECK(kv_store_init() == -EILSEQ);
  CHECK(kv_store_wipe() == 0);
  CHECK(kv_store_set("imu.port", "18830", 5) == 0);
  expect_value("imu.port", "18830", 5);
}
/*---------------------------------------------------------------------------*/
static void
boot_after_wipe(void)
{
  char value[8];

  CHECK(kv_store_init() == 0);
  expect_value("imu.port", "18830", 5);
  CHECK(kv_store_get("imu.session", value, sizeof(value)) == -ENOENT);
}
/*---------------------------------------------------------------------------*/
static void
test_foreign(void)
{
  unsigned long ops;

  memset(fake_flash_area, 0xff, FLASH_KV_SIZE);
  memcpy(&fake_flash_area[100], "FAT16   ", 8);
  memcpy(snapshot, fake_flash_area, sizeof(snapshot));
  ops = fake_flash->programs + fake_flash->erases;
  boot(boot_foreign);
  CHECK(fake_flash->programs + fake_flash->erases == ops);
  CHECK(memcmp(fake_flash_area, snapshot, sizeof(snapshot)) == 0);
  test_ok("data that is not Zephyr's NVS: not used, not touched, reported");

  boot(boot_wipe);
  CHECK(fake_flash->erases >= FLASH_KV_SECTORS);
  CHECK(memmem(fake_flash_area, FLASH_KV_SIZE, "FAT16", 5) == NULL);
  boot(boot_after_wipe);
  test_ok("kv_store_wipe(): erases the area, the store works on it");
}
/*---------------------------------------------------------------------------*/
int
main(void)
{
  fake_reset(0);
  fake_flash_init();
  test_other_os();
  test_delete_and_fill();
  test_foreign();
  return test_done();
}
/*---------------------------------------------------------------------------*/
