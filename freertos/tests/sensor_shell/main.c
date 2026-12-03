/* SPDX-License-Identifier: MIT */
/* The host test of the FreeRTOS build's "sensor" command
 * (common/shell/sensor/port/generic/sensor_shell_os.c: the shared
 * common/shell/sensor/sensor_shell.c, the copy of Zephyr's sensor_shell_stream.c with its
 * processing thread, and the FreeRTOS part sensor_shell_os.c) and of the
 * "imu" command (common/shell/imu/imu_shell.c) on the IMU acquisition
 * service (common/services/imu: imu_stream.c, the calibration imu_cal.c, the
 * MQTT transport's null implementation imu_raw_mqtt_null.c), on the
 * FreeRTOS POSIX port with the build's shell (common/compat/shell_engine, two
 * sessions on two consoles that capture), the Zephyr compatibility layer
 * (its kernel part, work queues, RTIO with its work queue, devices, gpio0,
 * the default sensor iodev and decoder) and the shared LSM6DSO driver with
 * its FIFO stream on ST's lsm6dso_reg.c, as common/drivers/lsm6dso/port/pico_sdk/
 * lsm6dso.cmake builds them.  The sensor is a fake LSM6DSOX behind a fake
 * i2c0 (register banks, auto-increment, software reset, FIFO, timestamp, the
 * same model as the NuttX build's test, nuttx/tests/lsm6dso_driver.c) with a
 * fake INT1 on the layer's GPIO boundary (gpio_os.h).
 *
 * - "sensor get" from either session: the processing thread prints the
 *   result on the console of the session that ran it and on no other, and
 *   the command returns to the prompt after the result (the wait of
 *   sensor_shell_os.c), in the Zephyr build's format; the node name and the
 *   node label.
 * - the calibration: the conversion of the stored values (a fake key-value
 *   store with the values of imu.cal.accel.244 and imu.cal.gyro.70000)
 *   after "imu cal reload", the gyro bias taken at rest by "imu cal zero",
 *   both in the values that "sensor get" prints and in "imu cal".
 * - "sensor stream ... on fifo_wm incl" from one session: the batches on
 *   that session's console with their trigger line; "sensor get" from the
 *   other meanwhile ("Read failed: -16", the FIFO is the stream's); "on"
 *   again from either session refused ("A stream is already running",
 *   also with a wrong trigger) while the batches go on; the first
 *   session's terminal gone (its text dropped) while the processing
 *   thread goes on (the other session's commands still work); "off" from
 *   the other session ("Disabling existing stream"), the stream ends.
 * - a stream of another RTIO context (as "imu start" makes one,
 *   common/services/imu/imu_stream.c): "sensor get", "sensor stream" and
 *   "sensor attr_set" get -EBUSY.
 * - "on" from both sessions at once: the second refused; after a stream
 *   that ended by the loss of its terminal or by an error (a FIFO
 *   overrun, "Read failed: -EOVERFLOW"), "on" starts a new one.
 * - "imu start", "imu stop" and "imu status" (imu_stream_start(),
 *   imu_stream_stop(), imu_stream_status_get() through the command): idle,
 *   not running, a refused imu.host, the settings of the key-value store
 *   in the start's message and the stored session counter, a second start,
 *   "imu cal zero" during the measurement, the counters while running and
 *   after the stop, a start refused while "sensor stream" has the FIFO, a
 *   stored session counter that is not 4 bytes or cannot be read (refused),
 *   a stop from the other session while a start is in progress (the start
 *   canceled) and during the start's wait for the transport (no FIFO
 *   started), an imu.watermark out of range (the default of 128 words).
 * - "sensor info": no such subcommand (CONFIG_SENSOR_INFO is not set), the
 *   help of "sensor".
 * - Tab on the sessions (the engine's completion, shell_engine.c): the
 *   subcommand, the device name and the channels of "sensor get" from their
 *   dynamic sets, then the line runs.
 *
 * Built and run by freertos/tests/host_tests.cmake (skipped when ST's
 * lsm6dso_reg.c cannot be fetched).
 */

#include <assert.h>
#include <errno.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"

#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/sensor/lsm6dso.h>
#include <zephyr/kernel.h>
#include <zephyr/rtio/rtio.h>
#include <zephyr/shell/shell.h>

#include "cli.h"
#include "imu_cal.h"
#include "imu_raw_mqtt.h"
#include "kv_store.h"
#include "lsm6dso_sensor.h"
#include "shell_console.h"
#include "gpio_os.h"
#include "shell_engine.h"
#include "pico/stdio.h"
#include "priorities.h"
#include "zephyr_compat.h"

#define SESSION_STACK 16384
#define CAPTURE_SIZE  16384

_Thread_local int z_host_isr_depth;

/* The RAM log (app_log_vprintf() below), printed when a check fails. */
static char log_text[8192];

static void fail_sessions(void);

/* Straight to the host's stderr: stdio is the consoles' here (--wrap). */
static void fail(const char *fmt, ...)
{
	static char text[CAPTURE_SIZE + 512];
	va_list ap;
	int n;

	va_start(ap, fmt);
	n = vsnprintf(text, sizeof(text) - 1, fmt, ap);
	va_end(ap);
	if (n < 0) {
		n = 0;
	} else if (n > (int)sizeof(text) - 2) {
		n = (int)sizeof(text) - 2;
	}
	text[n++] = '\n';
	(void)!write(2, text, (size_t)n);
	(void)!write(2, log_text, strlen(log_text));
	fail_sessions();
	_exit(1);
}

#define CHECK(cond)                                                                                \
	do {                                                                                       \
		if (!(cond)) {                                                                     \
			fail("%s:%d: %s", __FILE__, __LINE__, #cond);                              \
		}                                                                                  \
	} while (0)

/* tick.c's vApplicationTickHook() (time slices and zephyr_compat_tick()),
 * counted as an interrupt handler.
 */
void app_tick_hook(void);

void vApplicationTickHook(void)
{
	z_host_isr_depth++;
	app_tick_hook();
	z_host_isr_depth--;
}

/* The allocations of zshell.c and shell_console.c, with the scheduler
 * suspended (as in freertos/tests/shell).
 */
void *test_calloc(size_t n, size_t size);
void *test_malloc(size_t size);
void test_free(void *p);

void *test_calloc(size_t n, size_t size)
{
	void *p;

	vTaskSuspendAll();
	p = calloc(n, size);
	(void)xTaskResumeAll();
	return p;
}

void *test_malloc(size_t size)
{
	void *p;

	vTaskSuspendAll();
	p = malloc(size);
	(void)xTaskResumeAll();
	return p;
}

void test_free(void *p)
{
	vTaskSuspendAll();
	free(p);
	(void)xTaskResumeAll();
}

/* The Pico SDK's stdio, as pico_stdio (as in freertos/tests/shell) -------*/

int stdio_put_string(const char *s, int len, bool newline, bool cr_translation)
{
	struct shell_console *con = shell_console_current();

	(void)cr_translation;
	if (len < 0) {
		len = (int)strlen(s);
	}
	shell_console_write(con, s, (size_t)len);
	if (newline) {
		shell_console_write(con, "\n", 1);
	}
	return len;
}

int __wrap_vprintf(const char *fmt, va_list args);
int __wrap_printf(const char *fmt, ...);
int __wrap_puts(const char *s);
int __wrap_putchar(int c);

int __wrap_vprintf(const char *fmt, va_list args)
{
	char buf[512];
	int n = vsnprintf(buf, sizeof(buf), fmt, args);

	if (n > 0) {
		stdio_put_string(buf, n < (int)sizeof(buf) ? n : (int)sizeof(buf) - 1, false, true);
	}
	return n;
}

int __wrap_printf(const char *fmt, ...)
{
	va_list args;
	int n;

	va_start(args, fmt);
	n = __wrap_vprintf(fmt, args);
	va_end(args);
	return n;
}

int __wrap_puts(const char *s)
{
	return stdio_put_string(s, -1, true, true);
}

int __wrap_putchar(int c)
{
	char ch = (char)c;

	stdio_put_string(&ch, 1, false, true);
	return (unsigned char)ch;
}

/* The RAM log: kept, for the driver's lines ------------------------------*/

void app_log_vprintf(int level, const char *module, const char *func, const char *fmt, va_list ap)
{
	static const char *const names[] = {"", "err", "wrn", "inf", "dbg"};
	char line[256];
	int n;

	(void)func;
	n = snprintf(line, sizeof(line), "<%s> %s: ", names[level & 3 ? level : 0], module);
	vsnprintf(line + n, sizeof(line) - (size_t)n, fmt, ap);
	vTaskSuspendAll();
	if (strlen(log_text) + strlen(line) + 2 < sizeof(log_text)) {
		strcat(log_text, line);
		strcat(log_text, "\n");
	}
	(void)xTaskResumeAll();
}

void app_log_printf(int level, const char *module, const char *func, const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	app_log_vprintf(level, module, func, fmt, ap);
	va_end(ap);
}

bool app_log_ratelimit_pass(uint32_t *last_ms, uint32_t *skipped, uint32_t rate_ms,
			    uint32_t *skipped_out)
{
	(void)last_ms;
	(void)skipped;
	(void)rate_ms;
	*skipped_out = 0;
	return true;
}

/* A fake key-value store: the calibration values and the IMU service's
 * settings (common/services/kv/include/kv_store.h).
 */

#define KV_MAX 8

static struct {
	char key[KV_STORE_KEY_MAX];
	uint8_t value[IMU_CAL_BLOB_SIZE];
	size_t len;
} kv[KV_MAX];

/* Called once, by the next kv_store_set() of imu.session: what happens
 * while a start is between its steps.
 */
static void (*session_set_hook)(void);

ssize_t kv_store_get(const char *key, void *value, size_t capacity)
{
	for (int i = 0; i < KV_MAX; i++) {
		if (strcmp(kv[i].key, key) == 0) {
			if (kv[i].len > capacity) {
				return -ENOSPC;
			}
			memcpy(value, kv[i].value, kv[i].len);
			return (ssize_t)kv[i].len;
		}
	}
	return -ENOENT;
}

int kv_store_set(const char *key, const void *value, size_t len)
{
	int i, free_slot = -1;

	if (session_set_hook && strcmp(key, "imu.session") == 0) {
		void (*hook)(void) = session_set_hook;

		session_set_hook = NULL;
		hook();
	}
	CHECK(len <= sizeof(kv[0].value) && strlen(key) < sizeof(kv[0].key));
	for (i = 0; i < KV_MAX; i++) {
		if (strcmp(kv[i].key, key) == 0) {
			break;
		}
		if (free_slot < 0 && kv[i].key[0] == '\0') {
			free_slot = i;
		}
	}
	if (i == KV_MAX) {
		CHECK(free_slot >= 0);
		i = free_slot;
	}
	strcpy(kv[i].key, key);
	memcpy(kv[i].value, value, len);
	kv[i].len = len;
	return 0;
}

static void kv_set_text(const char *key, const char *text)
{
	CHECK(kv_store_set(key, text, strlen(text)) == 0);
}

static void kv_remove(const char *key)
{
	for (int i = 0; i < KV_MAX; i++) {
		if (strcmp(kv[i].key, key) == 0) {
			memset(&kv[i], 0, sizeof(kv[i]));
		}
	}
}

/* The rest of what the IMU service reads: the chip's ID
 * (common/compat/port/pico_sdk/zephyr_hwinfo.c), the CPU load
 * (<zephyr/sys/cpu_load.h>) and the time synchronization before its first
 * reply (common/services/time_sync/time_sync_null.c, on the host's clock).
 */
ssize_t hwinfo_get_device_id(uint8_t *buffer, size_t length)
{
	static const uint8_t id[8] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08};

	CHECK(length >= sizeof(id));
	memcpy(buffer, id, sizeof(id));
	return sizeof(id);
}

int cpu_load_get(bool reset)
{
	(void)reset;
	return 123;
}

void time_sync_init(void)
{
}

bool time_sync_is_ready(void)
{
	return false;
}

int64_t time_sync_mono_us(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (int64_t)ts.tv_sec * 1000000 + ts.tv_nsec / 1000;
}

bool time_sync_unix_us(int64_t mono_us, int64_t *unix_us, uint32_t *delay_us)
{
	(void)mono_us;
	(void)unix_us;
	(void)delay_us;
	return false;
}

bool time_sync_estimate_us(int64_t mono_us, int64_t *unix_us, uint32_t *delay_us)
{
	(void)mono_us;
	(void)unix_us;
	(void)delay_us;
	return false;
}

static void put_le32(uint8_t *p, uint32_t v)
{
	for (int i = 0; i < 4; i++) {
		p[i] = (uint8_t)(v >> (8 * i));
	}
}

/* Stores a calibration as host/imu_host writes it
 * (common/services/imu/include/imu_cal.h).
 */
static void kv_put_cal(enum lsm6dso_cal_kind kind, uint32_t gain, const struct lsm6dso_cal *cal)
{
	int i;

	for (i = 0; i < KV_MAX && kv[i].key[0] != '\0'; i++) {
	}
	CHECK(i < KV_MAX);
	CHECK(imu_cal_key(kind, gain, kv[i].key, sizeof(kv[i].key)) > 0);
	memset(kv[i].value, 0, sizeof(kv[i].value));
	kv[i].value[0] = IMU_CAL_VERSION;
	kv[i].value[1] = kind == LSM6DSO_CAL_ACCEL ? 0 : 1;
	put_le32(kv[i].value + 4, gain);
	for (int j = 0; j < 9; j++) {
		put_le32(kv[i].value + 8 + 4 * j, (uint32_t)cal->m[j / 3][j % 3]);
	}
	for (int j = 0; j < 3; j++) {
		put_le32(kv[i].value + 44 + 4 * j, (uint32_t)cal->bias[j]);
	}
	kv[i].len = IMU_CAL_BLOB_SIZE;
}

/* Fake LSM6DSOX on a fake i2c0 --------------------------------------------*/

/* The model of nuttx/tests/lsm6dso_driver.c: three register banks, the
 * FIFO, the timestamp; the writes and reads of the Zephyr I2C API
 * (one WRITE|STOP message; WRITE, then RESTART|READ|STOP).  A FreeRTOS
 * mutex keeps the tasks that touch it (RTIO WQ 0, imu_fifo_worker, the
 * sessions, this test) one at a time.
 */
enum {
	USER,
	SHUB,
	EMB
};

static uint8_t regs[3][256];
static uint8_t fifo_data[LSM6DSO_FIFO_MAX_WORDS * LSM6DSO_FIFO_WORD_SIZE];
static size_t fifo_words;
static bool fifo_overrun;
static uint32_t timestamp;
static SemaphoreHandle_t fake_lock;

static int bank(void)
{
	uint8_t access = regs[USER][LSM6DSO_FUNC_CFG_ACCESS];

	return access & 0x80 ? EMB : access & 0x40 ? SHUB : USER;
}

static void power_on_defaults(void)
{
	uint8_t keep9 = regs[USER][LSM6DSO_CTRL9_XL] & 0x02;
	uint8_t out[12];

	/* The output registers keep what the test set. */
	memcpy(out, &regs[USER][LSM6DSO_OUTX_L_G], sizeof(out));
	memset(regs[USER], 0, sizeof(regs[USER]));
	memcpy(&regs[USER][LSM6DSO_OUTX_L_G], out, sizeof(out));
	regs[USER][LSM6DSO_PIN_CTRL] = 0x3f;
	regs[USER][LSM6DSO_WHO_AM_I] = 0x6c;
	regs[USER][LSM6DSO_CTRL3_C] = 0x04;
	regs[USER][LSM6DSO_CTRL9_XL] = 0xe0 | keep9;
	regs[USER][LSM6DSO_INTERNAL_FREQ_FINE] = 0xfd;
}

static uint8_t read_byte(int b, uint8_t reg)
{
	if (reg == LSM6DSO_FUNC_CFG_ACCESS) {
		b = USER;
	}
	if (b == USER && reg >= LSM6DSO_TIMESTAMP0 && reg <= LSM6DSO_TIMESTAMP3) {
		return (uint8_t)(timestamp >> (8 * (reg - LSM6DSO_TIMESTAMP0)));
	}
	if (b == USER && reg == LSM6DSO_STATUS_REG) {
		return 0x07; /* new data of all three */
	}
	if (b == USER && reg == LSM6DSO_FIFO_STATUS1) {
		return (uint8_t)fifo_words;
	}
	if (b == USER && reg == LSM6DSO_FIFO_STATUS2) {
		uint16_t wtm = regs[USER][LSM6DSO_FIFO_CTRL1] |
			       (uint16_t)(regs[USER][LSM6DSO_FIFO_CTRL2] & 1) << 8;

		return (uint8_t)((fifo_words >> 8) & 3) | (wtm && fifo_words >= wtm ? 0x80 : 0) |
		       (fifo_overrun ? 0x48 : 0);
	}
	return regs[b][reg];
}

static void write_byte(int b, uint8_t reg, uint8_t value)
{
	if (reg == LSM6DSO_FUNC_CFG_ACCESS) {
		b = USER;
	}
	if (b == USER && reg == LSM6DSO_CTRL3_C && (value & 1)) {
		power_on_defaults(); /* SW_RESET, which clears itself */
		return;
	}
	if (b == USER && reg == LSM6DSO_WHO_AM_I) {
		return;
	}
	regs[b][reg] = value;
}

static int transfer_regs(struct i2c_msg *msgs, uint8_t num_msgs)
{
	uint8_t reg;
	int b;

	if (num_msgs == 1) {
		CHECK(msgs[0].flags == (I2C_MSG_WRITE | I2C_MSG_STOP) && msgs[0].len >= 2);
		reg = msgs[0].buf[0];
		b = bank();
		for (uint32_t i = 1; i < msgs[0].len; i++) {
			write_byte(i == 1 ? b : bank(), reg, msgs[0].buf[i]);
			if (regs[USER][LSM6DSO_CTRL3_C] & 0x04) {
				reg++;
			}
		}
		return 0;
	}
	CHECK(num_msgs == 2 && msgs[0].flags == I2C_MSG_WRITE && msgs[0].len == 1);
	CHECK(msgs[1].flags == (I2C_MSG_RESTART | I2C_MSG_READ | I2C_MSG_STOP));
	reg = msgs[0].buf[0];
	b = bank();
	if (b == USER && reg == LSM6DSO_FIFO_DATA_OUT_TAG) {
		size_t want = msgs[1].len;

		CHECK(want % LSM6DSO_FIFO_WORD_SIZE == 0);
		CHECK(want <= fifo_words * LSM6DSO_FIFO_WORD_SIZE);
		memcpy(msgs[1].buf, fifo_data, want);
		memmove(fifo_data, fifo_data + want, fifo_words * LSM6DSO_FIFO_WORD_SIZE - want);
		fifo_words -= want / LSM6DSO_FIFO_WORD_SIZE;
		return 0;
	}
	for (uint32_t i = 0; i < msgs[1].len; i++) {
		msgs[1].buf[i] = read_byte(b, reg);
		if (regs[USER][LSM6DSO_CTRL3_C] & 0x04) {
			reg++;
		}
	}
	if (b == USER && msgs[0].buf[0] == LSM6DSO_TIMESTAMP0) {
		timestamp += 3;
	}
	return 0;
}

static void update_int1(void);

static int fake_i2c_transfer(const struct device *dev, struct i2c_msg *msgs, uint8_t num_msgs,
			     uint16_t addr)
{
	int ret;

	(void)dev;
	CHECK(addr == 0x6a);
	/* The board's transfer waits for I2C0's interrupt: the calling task
	 * sleeps and lower tasks run meanwhile (a session's command returns
	 * from the submit of "sensor get" before the read is done).
	 */
	vTaskDelay(1);
	xSemaphoreTake(fake_lock, portMAX_DELAY);
	ret = transfer_regs(msgs, num_msgs);
	xSemaphoreGive(fake_lock);
	update_int1();
	return ret;
}

static int fake_i2c_configure(const struct device *dev, uint32_t config)
{
	(void)dev;
	(void)config;
	return 0;
}

static DEVICE_API(i2c, fake_i2c_api) = {
	.configure = fake_i2c_configure,
	.transfer = fake_i2c_transfer,
};

DEVICE_DT_DEFINE(i2c0, "i2c@40044000", NULL, NULL, NULL, &fake_i2c_api);

/* Fake INT1 (GPIO24) on the layer's GPIO boundary (gpio_os.h; on the
 * board common/compat/port/pico_sdk/gpio_os_rp2040.c): high while the FIFO
 * threshold is routed to it and the FIFO holds the watermark; a rising edge
 * calls the layer's handler (common/compat/zephyr_gpio.c) if enabled.
 */
static bool int1_level;
static volatile uint32_t int1_events;

int gpio_os_configure_input(unsigned int pin, bool pull_up, bool pull_down)
{
	CHECK(pin == 24 && !pull_up && !pull_down);
	return 0;
}

uint32_t gpio_os_get_all(void)
{
	return int1_level ? 1U << 24 : 0;
}

int gpio_os_irq_configure(unsigned int pin, uint32_t events)
{
	CHECK(pin == 24);
	int1_events = events;
	return 0;
}

static void update_int1(void)
{
	bool rise;

	xSemaphoreTake(fake_lock, portMAX_DELAY);
	uint16_t wtm = regs[USER][LSM6DSO_FIFO_CTRL1] |
		       (uint16_t)(regs[USER][LSM6DSO_FIFO_CTRL2] & 1) << 8;
	bool level = (regs[USER][LSM6DSO_INT1_CTRL] & 0x08) && wtm && fifo_words >= wtm;

	rise = level && !int1_level;
	int1_level = level;
	xSemaphoreGive(fake_lock);
	if (rise && (int1_events & GPIO_OS_IRQ_EDGE_RISE)) {
		gpio_os_irq_handler(24);
	}
}

static void set_raw(uint8_t reg, int16_t x, int16_t y, int16_t z)
{
	int16_t v[3] = {x, y, z};

	xSemaphoreTake(fake_lock, portMAX_DELAY);
	for (int i = 0; i < 3; i++) {
		regs[USER][reg + 2 * i] = (uint8_t)v[i];
		regs[USER][reg + 2 * i + 1] = (uint8_t)((uint16_t)v[i] >> 8);
	}
	xSemaphoreGive(fake_lock);
}

static void push_pairs(int pairs)
{
	xSemaphoreTake(fake_lock, portMAX_DELAY);
	for (int i = 0; i < pairs; i++) {
		static const uint8_t tags[2] = {0x02, 0x01}; /* accel, gyro */
		const int16_t v[2][3] = {{0, 0, 4100}, {10, -5, 2}};

		for (int k = 0; k < 2; k++) {
			uint8_t *w = fifo_data + fifo_words * LSM6DSO_FIFO_WORD_SIZE;

			CHECK(fifo_words < LSM6DSO_FIFO_MAX_WORDS);
			w[0] = (uint8_t)(tags[k] << 3);
			for (int j = 0; j < 3; j++) {
				w[1 + 2 * j] = (uint8_t)v[k][j];
				w[2 + 2 * j] = (uint8_t)((uint16_t)v[k][j] >> 8);
			}
			fifo_words++;
		}
	}
	xSemaphoreGive(fake_lock);
	update_int1();
}

static const struct device *imu(void)
{
	return DEVICE_DT_GET(DT_NODELABEL(lsm6dsox));
}

/* The commands: "imu" (common/shell/imu/imu_shell.c) and "sensor". */

SHELL_ENGINE_CMD_DECLARE(imu);
SHELL_ENGINE_CMD_DECLARE(sensor);

const struct shell_engine_cmd shell_engine_cmds[] = {
	SHELL_ENGINE_CMD(imu),
	SHELL_ENGINE_CMD(sensor),
};

const size_t shell_engine_cmd_count = sizeof(shell_engine_cmds) / sizeof(shell_engine_cmds[0]);

/* Two sessions on consoles that capture -----------------------------------*/

struct session {
	const char *prompt;
	struct shell_console console;
	struct cli cli;
	QueueHandle_t lines;
	SemaphoreHandle_t done;
	/* The terminal: what it shows, and whether there is one (else the
	 * text is dropped, as the board's consoles drop it).
	 */
	char text[CAPTURE_SIZE];
	size_t len;
	volatile bool connected;
	volatile unsigned int dropped;
	/* A text after which the terminal stops taking output until this is
	 * NULL again, and whether it does now.
	 */
	const char *volatile hold_at;
	volatile bool holding;
};

static struct session sessions[2] = {
	{.prompt = "a$ "},
	{.prompt = "b$ "},
};

/* What the terminals show, after a failed check. */
static void fail_sessions(void)
{
	for (int i = 0; i < 2; i++) {
		(void)!write(2, "--- session ", 12);
		(void)!write(2, sessions[i].prompt, strlen(sessions[i].prompt));
		(void)!write(2, "---\n", 4);
		(void)!write(2, sessions[i].text, sessions[i].len);
		(void)!write(2, "\n", 1);
	}
}

static void capture_out(struct shell_console *con, const char *buf, size_t len)
{
	struct session *s = con->ctx;

	if (!s->connected) {
		s->dropped += (unsigned int)len;
		return;
	}
	vTaskSuspendAll();
	CHECK(s->len + len < sizeof(s->text));
	memcpy(s->text + s->len, buf, len);
	s->len += len;
	s->text[s->len] = '\0';
	(void)xTaskResumeAll();
	if (s->hold_at != NULL && memmem(buf, len, s->hold_at, strlen(s->hold_at)) != NULL) {
		s->holding = true;
		while (s->hold_at != NULL) {
			vTaskDelay(pdMS_TO_TICKS(1));
		}
		s->holding = false;
	}
}

static void cli_write(void *ctx, const char *text, size_t len)
{
	shell_console_write(ctx, text, len);
}

static void cli_execute(void *ctx, char *line)
{
	(void)ctx;
	(void)shell_engine_execute(line);
}

static const struct cli_completion engine_completion = {
	.begin = shell_engine_complete_begin,
	.get = shell_engine_complete_get,
	.end = shell_engine_complete_end,
};

static void session_main(void *arg)
{
	struct session *s = arg;
	const char *line;

	shell_console_bind(&s->console);
	cli_init(&s->cli, s->prompt, cli_write, cli_execute, &engine_completion, &s->console);
	for (;;) {
		xQueueReceive(s->lines, &line, portMAX_DELAY);
		for (const char *p = line; *p != '\0'; p++) {
			cli_input(&s->cli, *p);
		}
		cli_input(&s->cli, '\r');
		xSemaphoreGive(s->done);
	}
}

/* What the session's terminal shows from now on. */
static void clear(struct session *s)
{
	vTaskSuspendAll();
	s->len = 0;
	s->text[0] = '\0';
	(void)xTaskResumeAll();
}

/* Types LINE in session S and waits until the command has returned and the
 * prompt is drawn again; S's terminal is cleared first.
 */
static void run(struct session *s, const char *line)
{
	clear(s);
	xQueueSend(s->lines, &line, portMAX_DELAY);
	CHECK(xSemaphoreTake(s->done, pdMS_TO_TICKS(10000)) == pdTRUE);
}

/* run() in two halves: types LINE, and later waits for the prompt. */
static void type_line(struct session *s, const char *line)
{
	clear(s);
	xQueueSend(s->lines, &line, portMAX_DELAY);
}

static void wait_prompt(struct session *s)
{
	CHECK(xSemaphoreTake(s->done, pdMS_TO_TICKS(10000)) == pdTRUE);
}

static bool contains(struct session *s, const char *what)
{
	bool found;

	vTaskSuspendAll();
	found = strstr(s->text, what) != NULL;
	(void)xTaskResumeAll();
	return found;
}

/* Waits up to MS for WHAT on S's terminal. */
static bool wait_for(struct session *s, const char *what, int ms)
{
	for (int i = 0; i < ms; i++) {
		if (contains(s, what)) {
			return true;
		}
		vTaskDelay(pdMS_TO_TICKS(1));
	}
	return contains(s, what);
}

static bool starts(struct session *s, const char *prefix)
{
	return strncmp(s->text, prefix, strlen(prefix)) == 0;
}

static void expect(struct session *s, const char *want)
{
	if (strcmp(s->text, want) != 0) {
		fail("session %s:\n--- got ---\n%s\n--- want ---\n%s", s->prompt, s->text, want);
	}
}

/* The three values of the "channel type=T(NAME) ..." line of a 3-axis
 * channel on S's terminal ("...ns, (x, y, z)").
 */
static void values3(struct session *s, const char *name, double v[3])
{
	char head[64];
	const char *p, *q;

	snprintf(head, sizeof(head), "(%s) index=0 shift=", name);
	p = strstr(s->text, head);
	if (p == NULL) {
		fail("no %s line:\n%s", name, s->text);
	}
	q = strstr(p, "ns, (");
	CHECK(q != NULL && q < strchr(p, '\n'));
	CHECK(sscanf(q + 5, "%lf, %lf, %lf", &v[0], &v[1], &v[2]) == 3);
}

/* The physical value of RAW through CAL, as the driver converts it
 * (lsm6dso_cal.c), in its unit.
 */
static double converted(const struct lsm6dso_cal *cal, const int16_t raw[3], int axis)
{
	int32_t out[3];

	lsm6dso_cal_apply(cal, raw, out);
	return (double)lsm6dso_cal_to_micro(out[axis]) / 1e6;
}

static void check_close(double got, double want)
{
	if (got - want > 2e-6 || want - got > 2e-6) {
		fail("value %.6f, want %.6f", got, want);
	}
}

/* The tests ----------------------------------------------------------------*/

static struct session *const a = &sessions[0];
static struct session *const b = &sessions[1];

static const char sensor_help_head[] = "sensor - Sensor commands\r\n"
				       "Subcommands:\r\n"
				       "  get       : Get sensor data.\r\n";

static void test_help(void)
{
	/* No "info" (CONFIG_SENSOR_INFO is not set): the help of "sensor". */
	run(a, "sensor info");
	CHECK(starts(a, "sensor info\r\nsensor - Sensor commands\r\n"));
	CHECK(strstr(a->text, sensor_help_head) != NULL);
	CHECK(strstr(a->text, "  info") == NULL && strstr(a->text, "  stream    : ") != NULL);
	CHECK(strstr(a->text, "  trig      : ") != NULL);
	run(b, "sensor get");
	CHECK(strstr(b->text, "get: wrong parameter count\r\n") != NULL);
	CHECK(strstr(b->text, "Subcommands:\r\n  lsm6dsox@6a\r\nb$ ") != NULL);
}

/* "sensor get" from each session: the result on that session's terminal,
 * then the prompt; nothing on the other.
 */
static void test_get(void)
{
	double v[3];

	set_raw(LSM6DSO_OUTX_L_A, 0, 0, 4100);
	set_raw(LSM6DSO_OUTX_L_G, 10, -5, 2);
	clear(b);
	run(a, "sensor get lsm6dsox@6a accel_xyz");
	CHECK(starts(a, "sensor get lsm6dsox@6a accel_xyz\r\n"
			"channel type=0(accel_x) index=0 shift=4 num_samples=1 value="));
	CHECK(strstr(a->text, "ns, (0.000000, 0.000000, 9.810572)\r\na$ ") != NULL);
	values3(a, "accel_xyz", v);
	check_close(v[2], 9.810572);
	CHECK(b->len == 0);

	run(b, "sensor get lsm6dsox gyro_xyz");
	CHECK(starts(b, "sensor get lsm6dsox gyro_xyz\r\nchannel type=4(gyro_x) "));
	CHECK(strstr(b->text, "channel type=7(gyro_xyz) index=0 shift=") != NULL);
	CHECK(strlen(b->text) > 3 && strcmp(b->text + strlen(b->text) - 5, "\r\nb$ ") == 0);
	/* 10 LSB at 70 mdps/LSB = 0.7 dps = 0.012217 rad/s, the nominal conversion. */
	values3(b, "gyro_xyz", v);
	check_close(v[0], 0.012217);
	CHECK(contains(a, "gyro") == false);

	/* All channels: 4 lines for each sensor (no die_temp in a single read). */
	run(a, "sensor get lsm6dsox@6a");
	CHECK(strstr(a->text, "(accel_xyz)") != NULL && strstr(a->text, "(gyro_xyz)") != NULL);
	CHECK(strstr(a->text, "Read failed") == NULL);
}

/* Tab: "sensor get", the device and the channel from their dynamic sets. */
static void test_tab(void)
{
	run(a, "sensor g\tl\tacc\txyz");
	CHECK(starts(a, "sensor get lsm6dsox@6a acc\r\n"
			"  accel_x\x1b[4Caccel_y\x1b[4Caccel_z\x1b[4Caccel_xyz\x1b[2C\r\n"
			"a$ sensor get lsm6dsox@6a accel_xyz\r\n"
			"channel type=0(accel_x) index=0 shift=4 num_samples=1 value="));
	CHECK(strstr(a->text, "(accel_xyz)") != NULL);
	/* The channels after another channel. */
	run(b, "sensor get lsm6dsox@6a gyro_x gyro_\t\x15");
	CHECK(starts(b, "sensor get lsm6dsox@6a gyro_x gyro_\r\n"
			"  gyro_x\x1b[4Cgyro_y\x1b[4Cgyro_z\x1b[4Cgyro_xyz\x1b[2C\r\n"
			"b$ sensor get lsm6dsox@6a gyro_x gyro_\x1b[35D\x1b[J\r\nb$ "));
}

static void test_calibration(void)
{
	static const int16_t accel_raw[3] = {0, 0, 4100};
	static const int16_t gyro_raw[3] = {10, -5, 2};
	struct lsm6dso_cal accel, gyro, gyro_zeroed;
	double v[3];

	/* No stored values: nominal. */
	run(a, "imu cal");
	expect(a, "imu cal\r\n"
		  "conversion:\r\n"
		  "  accel: nominal (244 ug/LSB, key imu.cal.accel.244)\r\n"
		  "  gyro:  nominal (70000 udps/LSB, key imu.cal.gyro.70000)\r\n"
		  "  gyro bias: 0.00 0.00 0.00 LSB (none, 0 rejected)\r\n"
		  "a$ ");

	/* The stored values, read by "imu cal reload": the accel scaled by 1.01
	 * on z with a bias of 50 LSB, the gyro with the bias of the fake.
	 */
	lsm6dso_cal_nominal(&accel, LSM6DSO_CAL_ACCEL, 244);
	accel.m[2][2] = accel.m[2][2] / 100 * 101;
	accel.bias[2] = 50 << LSM6DSO_CAL_BIAS_FRAC;
	lsm6dso_cal_nominal(&gyro, LSM6DSO_CAL_GYRO, 70000);
	gyro.bias[0] = 10 << LSM6DSO_CAL_BIAS_FRAC;
	gyro.bias[1] = -5 * (1 << LSM6DSO_CAL_BIAS_FRAC);
	gyro.bias[2] = 1 << LSM6DSO_CAL_BIAS_FRAC;
	kv_put_cal(LSM6DSO_CAL_ACCEL, 244, &accel);
	kv_put_cal(LSM6DSO_CAL_GYRO, 70000, &gyro);
	run(b, "imu cal reload");
	expect(b, "imu cal reload\r\n"
		  "conversion:\r\n"
		  "  accel: calibrated (244 ug/LSB, key imu.cal.accel.244)\r\n"
		  "  gyro:  calibrated (70000 udps/LSB, key imu.cal.gyro.70000)\r\n"
		  "  gyro bias: 10.00 -5.00 1.00 LSB (stored, 0 rejected)\r\n"
		  "b$ ");

	/* "sensor get" gives the calibrated values. */
	run(a, "sensor get lsm6dsox@6a accel_xyz gyro_xyz");
	values3(a, "accel_xyz", v);
	CHECK(v[2] < 9.810572 - 0.01); /* not the nominal value */
	check_close(v[0], converted(&accel, accel_raw, 0));
	check_close(v[2], converted(&accel, accel_raw, 2));
	values3(a, "gyro_xyz", v);
	check_close(v[0], 0.0);
	check_close(v[1], 0.0);
	check_close(v[2], converted(&gyro, gyro_raw, 2));
	CHECK(v[2] > 0.0001);

	/* "imu cal zero": the bias at rest replaces the stored one (in RAM). */
	run(b, "imu cal zero");
	expect(b, "imu cal zero\r\n"
		  "conversion:\r\n"
		  "  accel: calibrated (244 ug/LSB, key imu.cal.accel.244)\r\n"
		  "  gyro:  calibrated (70000 udps/LSB, key imu.cal.gyro.70000)\r\n"
		  "  gyro bias: 10.00 -5.00 2.00 LSB (tracked at rest, 1 updates, 0 rejected)\r\n"
		  "b$ ");
	gyro_zeroed = gyro;
	gyro_zeroed.bias[2] = 2 << LSM6DSO_CAL_BIAS_FRAC;
	run(a, "sensor get lsm6dsox@6a gyro_xyz");
	values3(a, "gyro_xyz", v);
	check_close(v[2], converted(&gyro_zeroed, gyro_raw, 2));
	check_close(v[2], 0.0);

	/* "imu cal reload" goes back to the stored bias. */
	run(b, "imu cal reload");
	CHECK(strstr(b->text, "  gyro bias: 10.00 -5.00 1.00 LSB (stored, 0 rejected)\r\n") !=
	      NULL);
	run(a, "sensor get lsm6dsox@6a gyro_xyz");
	values3(a, "gyro_xyz", v);
	check_close(v[2], converted(&gyro, gyro_raw, 2));
}

static bool stream_active(void)
{
	struct lsm6dso_fifo_stats stats;

	lsm6dso_fifo_get_stats(imu(), &stats);
	return stats.active;
}

static bool wait_stream_active(void)
{
	for (int i = 0; i < 1000 && !stream_active(); i++) {
		vTaskDelay(pdMS_TO_TICKS(1));
	}
	return stream_active();
}

static bool wait_stream_ended(void)
{
	for (int i = 0; i < 2000; i++) {
		if (!stream_active() && !((struct lsm6dso_data *)imu()->data)->stream.requested) {
			return true;
		}
		vTaskDelay(pdMS_TO_TICKS(1));
	}
	return false;
}

static void test_stream(void)
{
	char want[96];
	unsigned int dropped;

	run(a, "sensor attr_set lsm6dsox@6a accel_xyz sampling_frequency 6667 gyro_xyz "
	       "sampling_frequency 6667");
	CHECK(strstr(a->text, "attr=sampling_frequency set to value=6667\r\n"
			      "lsm6dsox@6a channel=gyro_xyz") != NULL);

	/* On, from session a: the batches on a's terminal only. */
	clear(b);
	run(a, "sensor stream lsm6dsox@6a on fifo_wm incl");
	expect(a, "sensor stream lsm6dsox@6a on fifo_wm incl\r\nEnabling stream...\r\na$ ");
	for (int i = 0; i < 1000 && !stream_active(); i++) {
		vTaskDelay(pdMS_TO_TICKS(1));
	}
	CHECK(stream_active());
	clear(a);
	push_pairs(20); /* 40 words, the watermark is 32 */
	CHECK(wait_for(a, "(gyro_xyz) index=0 shift=", 2000));
	CHECK(starts(a, "Trigger (10 / fifo_wm) detected\r\n"
			"channel type=3(accel_xyz) index=0 shift="));
	CHECK(strstr(a->text, "num_samples=20 value=") != NULL);
	CHECK(b->len == 0);

	/* Session b meanwhile: the FIFO is the stream's. */
	run(b, "sensor get lsm6dsox@6a accel_xyz");
	snprintf(want, sizeof(want), "sensor get lsm6dsox@6a accel_xyz\r\nRead failed: %d\r\nb$ ",
		 -EBUSY);
	expect(b, want);
	run(b, "sensor attr_set lsm6dsox@6a all fifo_watermark 64");
	snprintf(want, sizeof(want), "Failed to set channel(all) attribute(fifo_watermark): %d\r\n",
		 -EBUSY);
	CHECK(strstr(b->text, want) != NULL);
	/* "imu start" refuses: the driver reports the FIFO in use. */
	CHECK(stream_active());
	run(b, "imu start");
	expect(b, "imu start\r\nThe IMU FIFO is in use (sensor stream?)\r\nb$ ");
	run(b, "imu status");
	expect(b, "imu status\r\nstate: idle\r\nb$ ");

	/* "on" again, from either session and before the check of its
	 * trigger: refused, the stream goes on on session a.  A wrong
	 * operation leaves it too.
	 */
	run(b, "sensor stream lsm6dsox@6a on fifo_wm incl");
	expect(b, "sensor stream lsm6dsox@6a on fifo_wm incl\r\n"
		  "A stream is already running\r\nb$ ");
	run(b, "sensor stream lsm6dsox@6a on bad incl");
	expect(b, "sensor stream lsm6dsox@6a on bad incl\r\nA stream is already running\r\nb$ ");
	run(b, "sensor stream lsm6dsox@6a maybe");
	expect(b, "sensor stream lsm6dsox@6a maybe\r\nUnknown streaming operation (maybe)\r\nb$ ");
	run(b, "sensor stream lsm6dsox@6a on");
	expect(b, "sensor stream lsm6dsox@6a on\r\nWrong number of arguments (3)\r\nb$ ");
	run(a, "sensor stream lsm6dsox@6a on fifo_wm incl");
	expect(a, "sensor stream lsm6dsox@6a on fifo_wm incl\r\n"
		  "A stream is already running\r\na$ ");
	CHECK(stream_active());
	clear(a);
	clear(b);
	push_pairs(20);
	CHECK(wait_for(a, "(gyro_xyz) index=0 shift=", 2000));
	CHECK(starts(a, "Trigger (10 / fifo_wm) detected\r\n"
			"channel type=3(accel_xyz) index=0 shift="));
	CHECK(b->len == 0);

	/* Session a's terminal goes away: its text is dropped, the processing
	 * thread goes on, session b still works.
	 */
	a->connected = false;
	dropped = a->dropped;
	push_pairs(20);
	for (int i = 0; i < 2000 && a->dropped == dropped; i++) {
		vTaskDelay(pdMS_TO_TICKS(1));
	}
	CHECK(a->dropped > dropped);
	run(b, "sensor get lsm6dsox@6a accel_xyz");
	CHECK(strstr(b->text, "Read failed: ") != NULL);

	/* Off from session b. */
	run(b, "sensor stream lsm6dsox@6a off");
	expect(b, "sensor stream lsm6dsox@6a off\r\nDisabling existing stream\r\nb$ ");
	CHECK(wait_stream_ended());
	a->connected = true;
	clear(a);
	push_pairs(20);
	vTaskDelay(pdMS_TO_TICKS(100));
	CHECK(a->len == 0);
	xSemaphoreTake(fake_lock, portMAX_DELAY);
	fifo_words = 0;
	xSemaphoreGive(fake_lock);
	update_int1();

	/* After the stream, "sensor get" works again from session a. */
	run(a, "sensor get lsm6dsox@6a accel_xyz");
	CHECK(strstr(a->text, "(accel_xyz) index=0 shift=4 num_samples=1 value=") != NULL);
}

/* A stream of another RTIO context, as "imu start" makes one
 * (common/services/imu/imu_stream.c).
 */
SENSOR_DT_STREAM_IODEV(test_stream_iodev, DT_NODELABEL(lsm6dsox),
		       {SENSOR_TRIG_FIFO_WATERMARK, SENSOR_STREAM_DATA_INCLUDE});
RTIO_DEFINE_WITH_MEMPOOL(test_rtio, 4, 16, 128, 64, 4);

static void test_other_stream(void)
{
	rtio_sqe_handle_t h;
	char want[160];
	struct rtio_cqe *cqe;

	CHECK(sensor_stream(&test_stream_iodev, &test_rtio, NULL, &h) == 0);
	for (int i = 0; i < 1000 && !stream_active(); i++) {
		vTaskDelay(pdMS_TO_TICKS(1));
	}
	CHECK(stream_active());

	run(a, "sensor get lsm6dsox@6a");
	snprintf(want, sizeof(want), "Read failed: %d\r\na$ ", -EBUSY);
	CHECK(strstr(a->text, want) != NULL);
	/* "sensor stream" (which does not wait, as in Zephyr) submits the
	 * stream, which the driver refuses at once in the command's task; the
	 * processing thread, of a higher priority, prints the refusal before
	 * the command returns.  The refused stream does not run: "off" has
	 * nothing to stop.
	 */
	run(a, "sensor stream lsm6dsox@6a on fifo_wm incl");
	snprintf(want, sizeof(want),
		 "sensor stream lsm6dsox@6a on fifo_wm incl\r\n"
		 "Enabling stream...\r\n"
		 "Read failed: %d\r\n"
		 "a$ ",
		 -EBUSY);
	expect(a, want);
	run(a, "sensor stream lsm6dsox@6a off");
	expect(a, "sensor stream lsm6dsox@6a off\r\na$ ");
	run(a, "imu cal zero");
	CHECK(strstr(a->text, "The sensor is streaming; the bias is tracked from the stream\r\n") !=
	      NULL);

	rtio_sqe_cancel(&test_rtio, h);
	CHECK(wait_stream_ended());
	while ((cqe = rtio_cqe_consume(&test_rtio)) != NULL) {
		uint8_t *buf = NULL;
		uint32_t len = 0;

		(void)rtio_cqe_get_mempool_buffer(&test_rtio, cqe, &buf, &len);
		rtio_cqe_release(&test_rtio, cqe);
		rtio_release_buffer(&test_rtio, buf, len);
	}
	run(a, "sensor get lsm6dsox@6a accel_xyz");
	CHECK(strstr(a->text, "(accel_xyz) index=0 shift=4 num_samples=1 value=") != NULL);
}

/* "sensor stream ... on" from both sessions at once: the second waits for
 * the first to submit its stream, then finds it running and is refused;
 * "off" from the second session stops it.
 */
static void test_stream_two_sessions(void)
{
	static const char on[] = "sensor stream lsm6dsox@6a on fifo_wm incl";
	char want[160];

	a->hold_at = "Enabling stream...";
	type_line(a, on);
	for (int i = 0; i < 2000 && !a->holding; i++) {
		vTaskDelay(pdMS_TO_TICKS(1));
	}
	CHECK(a->holding);
	type_line(b, on);
	vTaskDelay(pdMS_TO_TICKS(100));
	CHECK(!contains(b, "stream\r\n") && !contains(b, "stream..."));
	a->hold_at = NULL;
	wait_prompt(a);
	wait_prompt(b);
	snprintf(want, sizeof(want), "%s\r\nEnabling stream...\r\na$ ", on);
	expect(a, want);
	snprintf(want, sizeof(want), "%s\r\nA stream is already running\r\nb$ ", on);
	expect(b, want);
	CHECK(stream_active());
	run(b, "sensor stream lsm6dsox@6a off");
	expect(b, "sensor stream lsm6dsox@6a off\r\nDisabling existing stream\r\nb$ ");
	CHECK(wait_stream_ended());
}

/* The terminal of the session that started the stream goes (as the Telnet
 * client's does, shell_console_terminal_changed()): the next batch cancels
 * the stream, as "off" would, and is not printed; then there is no stream
 * for "off", and "on" from the other session starts one.
 */
static void test_stream_terminal_gone(void)
{
	run(a, "sensor stream lsm6dsox@6a on fifo_wm incl");
	expect(a, "sensor stream lsm6dsox@6a on fifo_wm incl\r\nEnabling stream...\r\na$ ");
	for (int i = 0; i < 1000 && !stream_active(); i++) {
		vTaskDelay(pdMS_TO_TICKS(1));
	}
	CHECK(stream_active());
	shell_console_terminal_changed(&a->console);
	clear(a);
	push_pairs(20); /* 40 words, the watermark is 32 */
	CHECK(wait_stream_ended());
	vTaskDelay(pdMS_TO_TICKS(50));
	CHECK(a->len == 0);
	run(b, "sensor stream lsm6dsox@6a off");
	expect(b, "sensor stream lsm6dsox@6a off\r\nb$ ");
	xSemaphoreTake(fake_lock, portMAX_DELAY);
	fifo_words = 0;
	xSemaphoreGive(fake_lock);
	update_int1();
	run(b, "sensor stream lsm6dsox@6a on fifo_wm incl");
	expect(b, "sensor stream lsm6dsox@6a on fifo_wm incl\r\nEnabling stream...\r\nb$ ");
	CHECK(wait_stream_active());
	clear(b);
	push_pairs(20);
	CHECK(wait_for(b, "(gyro_xyz) index=0 shift=", 2000));
	run(b, "sensor stream lsm6dsox@6a off");
	expect(b, "sensor stream lsm6dsox@6a off\r\nDisabling existing stream\r\nb$ ");
	CHECK(wait_stream_ended());
	run(a, "sensor get lsm6dsox@6a accel_xyz");
	CHECK(strstr(a->text, "(accel_xyz) index=0 shift=4 num_samples=1 value=") != NULL);
}

/* A stream that ends with an error (a FIFO overrun) does not run: "on"
 * starts a new one, without "Disabling existing stream".
 */
static void test_stream_error_end(void)
{
	char want[96];

	run(a, "sensor stream lsm6dsox@6a on fifo_wm incl");
	expect(a, "sensor stream lsm6dsox@6a on fifo_wm incl\r\nEnabling stream...\r\na$ ");
	CHECK(wait_stream_active());
	clear(a);
	xSemaphoreTake(fake_lock, portMAX_DELAY);
	fifo_overrun = true;
	xSemaphoreGive(fake_lock);
	snprintf(want, sizeof(want), "Read failed: %d\r\n", -EOVERFLOW);
	CHECK(wait_for(a, want, 2000));
	CHECK(wait_stream_ended());
	xSemaphoreTake(fake_lock, portMAX_DELAY);
	fifo_overrun = false;
	xSemaphoreGive(fake_lock);

	run(a, "sensor stream lsm6dsox@6a on fifo_wm incl");
	expect(a, "sensor stream lsm6dsox@6a on fifo_wm incl\r\nEnabling stream...\r\na$ ");
	CHECK(wait_stream_active());
	clear(a);
	push_pairs(20);
	CHECK(wait_for(a, "(gyro_xyz) index=0 shift=", 2000));
	run(a, "sensor stream lsm6dsox@6a off");
	expect(a, "sensor stream lsm6dsox@6a off\r\nDisabling existing stream\r\na$ ");
	CHECK(wait_stream_ended());
	run(a, "sensor stream lsm6dsox@6a off");
	expect(a, "sensor stream lsm6dsox@6a off\r\na$ ");
}

/* Waits up to MS for "imu status" on S to show WHAT. */
static bool wait_status(struct session *s, const char *what, int ms)
{
	for (int i = 0; i < ms; i += 20) {
		run(s, "imu status");
		if (contains(s, what)) {
			return true;
		}
		vTaskDelay(pdMS_TO_TICKS(20));
	}
	return false;
}

/* The epochs of the info that the IMU service hands to the transport
 * (imu_raw_mqtt_set_info(), wrapped by the link: -Wl,--wrap).
 */
static uint32_t info_epochs[16];
static volatile int infos;

void __real_imu_raw_mqtt_set_info(const struct imu_raw_info *info);

void __wrap_imu_raw_mqtt_set_info(const struct imu_raw_info *info)
{
	if (infos < (int)ARRAY_SIZE(info_epochs)) {
		info_epochs[infos] = info->epoch_id;
	}
	infos++;
	__real_imu_raw_mqtt_set_info(info);
}

static bool wait_info(uint32_t epoch, int ms)
{
	for (int i = 0; i < ms; i++) {
		if (infos > 0 && infos <= (int)ARRAY_SIZE(info_epochs) &&
		    info_epochs[infos - 1] == epoch) {
			return true;
		}
		vTaskDelay(pdMS_TO_TICKS(1));
	}
	return false;
}

/* A FIFO word of a tag that the service does not know. */
static void push_unknown_word(void)
{
	xSemaphoreTake(fake_lock, portMAX_DELAY);
	CHECK(fifo_words < LSM6DSO_FIFO_MAX_WORDS);
	memset(fifo_data + fifo_words * LSM6DSO_FIFO_WORD_SIZE, 0, LSM6DSO_FIFO_WORD_SIZE);
	fifo_data[fifo_words * LSM6DSO_FIFO_WORD_SIZE] = (uint8_t)(0x0e << 3);
	fifo_words++;
	xSemaphoreGive(fake_lock);
}

/* The info is handed over again for each new epoch: after an unknown FIFO
 * word, which drops the rest of its batch, the info of epoch 1 follows.
 */
static void test_imu_info_epoch(void)
{
	infos = 0;
	run(a, "imu start");
	expect(a, "imu start\r\nStreaming 6667 Hz to 10.42.0.1, port 18831, as imu/test-1/raw\r\n"
		  "a$ ");
	for (int i = 0; i < 5000 && !stream_active(); i++) {
		vTaskDelay(pdMS_TO_TICKS(1));
	}
	CHECK(stream_active());
	push_pairs(20);
	CHECK(wait_info(0, 2000) && infos == 1);
	push_unknown_word();
	push_pairs(20);
	CHECK(wait_status(b, "  epoch:                  1\r\n", 3000));
	CHECK(wait_info(1, 2000) && infos == 2);
	run(a, "imu stop");
	expect(a, "imu stop\r\na$ ");
	CHECK(wait_status(b, "state: stopped\r\n", 5000));
	CHECK(strstr(b->text, "  discontinuities:        1\r\n") != NULL);
	CHECK(wait_stream_ended());
	/* Not again at the stop: the info of epoch 1 was handed over. */
	CHECK(infos == 2);
}

/* "imu stop" on the other session, accepted (no message). */
static void stop_from_b(void)
{
	run(b, "imu stop");
	expect(b, "imu stop\r\nb$ ");
}

static uint32_t fifo_generation(void)
{
	struct lsm6dso_fifo_stats stats;

	lsm6dso_fifo_get_stats(imu(), &stats);
	return stats.generation;
}

/* A stop from the other session while a start is in progress cancels the
 * start; one during the start's wait for the transport ends the run before
 * the FIFO starts.  The session counter is 1 before.
 */
static void test_imu_stop_while_starting(void)
{
	static const char third[] =
		"  session:                01020304050607080000000300000000\r\n";
	uint32_t generation = fifo_generation();
	uint8_t counter[4];

	session_set_hook = stop_from_b;
	run(a, "imu start");
	expect(a, "imu start\r\nStopped while starting\r\na$ ");
	CHECK(session_set_hook == NULL);
	run(b, "imu stop");
	expect(b, "imu stop\r\nNot running\r\nb$ ");
	/* The canceled start used up its session ID. */
	CHECK(kv_store_get("imu.session", counter, sizeof(counter)) == 4 && counter[3] == 2);

	run(a, "imu start");
	expect(a, "imu start\r\nStreaming 6667 Hz to 10.42.0.1, port 18831, as imu/test-1/raw\r\n"
		  "a$ ");
	run(b, "imu stop");
	expect(b, "imu stop\r\nb$ ");
	CHECK(wait_status(b, "state: stopped\r\n", 5000));
	CHECK(strstr(b->text, third) != NULL);
	CHECK(strstr(b->text, "  fifo_packets:           0\r\n") != NULL);
	CHECK(strstr(b->text, "  stream:                 0\r\n") != NULL);
	CHECK(!stream_active() && fifo_generation() == generation);
	run(a, "imu stop");
	expect(a, "imu stop\r\nNot running\r\na$ ");
}

/* An imu.watermark out of range (0, above LSM6DSO_FIFO_MAX_WATERMARK, or
 * above the 16 bits the driver takes): the default of 128 FIFO words.
 */
static void test_imu_watermark_invalid(void)
{
	static const char *const bad[] = {"0", "257", "65537"};

	for (size_t i = 0; i < ARRAY_SIZE(bad); i++) {
		kv_set_text("imu.watermark", bad[i]);
		run(a, "imu start");
		expect(a, "imu start\r\nStreaming 6667 Hz to 10.42.0.1, port 18831, as "
			  "imu/test-1/raw\r\na$ ");
		CHECK(lsm6dso_fifo_get_watermark(imu()) == 128);
		run(b, "imu stop");
		expect(b, "imu stop\r\nb$ ");
		CHECK(wait_status(b, "state: stopped\r\n", 5000));
		CHECK(wait_stream_ended());
	}
}

/* The "imu" command on the IMU service: start, stop and status through
 * imu_stream.h.  The transport is the null implementation: it never
 * connects, so the start waits CONNECT_WAIT_MS (3 s) before the stream and
 * every batch is dropped.
 */
static void test_imu(void)
{
	static const char session[] = "01020304050607080000000100000000";
	char want[160];
	uint8_t counter[4];

	run(a, "imu status");
	expect(a, "imu status\r\nstate: idle\r\na$ ");
	run(a, "imu stop");
	expect(a, "imu stop\r\nNot running\r\na$ ");

	/* imu.host that is not an address: refused, nothing stored. */
	kv_set_text("imu.host", "10.42.0");
	run(a, "imu start");
	expect(a, "imu start\r\nimu.host is not an IPv4 address\r\na$ ");
	CHECK(kv_store_get("imu.session", counter, sizeof(counter)) == -ENOENT);

	/* The settings in the message; the first session of this chip. */
	kv_set_text("imu.host", "10.42.0.1");
	kv_set_text("imu.port", "18831");
	kv_set_text("imu.device", "test-1");
	kv_set_text("imu.watermark", "32");
	run(a, "imu start");
	expect(a, "imu start\r\nStreaming 6667 Hz to 10.42.0.1, port 18831, as imu/test-1/raw\r\n"
		  "a$ ");
	CHECK(kv_store_get("imu.session", counter, sizeof(counter)) == 4);
	CHECK(counter[0] == 0 && counter[1] == 0 && counter[2] == 0 && counter[3] == 1);

	run(b, "imu start");
	expect(b, "imu start\r\nAlready running\r\nb$ ");
	run(b, "imu cal zero");
	expect(b,
	       "imu cal zero\r\nA measurement is running; it tracks the gyro bias itself\r\nb$ ");

	/* After the transport's wait, the stream; then the counters. */
	for (int i = 0; i < 5000 && !stream_active(); i++) {
		vTaskDelay(pdMS_TO_TICKS(1));
	}
	CHECK(stream_active());
	push_pairs(20); /* 40 words, the watermark is 32 */
	CHECK(wait_status(b, "  fifo_packets:           1\r\n", 3000));
	CHECK(starts(b, "imu status\r\nstate: running\r\n"));
	snprintf(want, sizeof(want),
		 "  session:                %s\r\n  epoch:                  0\r\n", session);
	CHECK(strstr(b->text, want) != NULL);
	CHECK(strstr(b->text, "  cpu_active:             12.3%\r\nacquired:\r\n") != NULL);
	CHECK(strstr(b->text, "errors:\r\n  stream:                 0\r\n") != NULL);
	CHECK(strstr(b->text, "time:\r\n  synchronized:           0\r\n") != NULL);
	CHECK(strstr(b->text, "mqtt:\r\n  server:                 10.42.0.1:18831\r\n"
			      "  connected:              0\r\n") != NULL);

	/* The stop: no message; the run ends with the counters of its end. */
	run(a, "imu stop");
	expect(a, "imu stop\r\na$ ");
	CHECK(wait_status(b, "state: stopped\r\n", 5000));
	CHECK(strstr(b->text, want) != NULL);
	CHECK(strstr(b->text,
		     "  stream:                 0\r\n  batch:                  0\r\n"
		     "  stop:                   0\r\n  stop_timeout:           0\r\n") != NULL);
	CHECK(strstr(b->text, "  fifo_packets:           1\r\n") != NULL);
	CHECK(strstr(b->text, "  cpu_active:             12.3%\r\n") != NULL);
	CHECK(wait_stream_ended());
	run(a, "imu stop");
	expect(a, "imu stop\r\nNot running\r\na$ ");

	/* imu.session that is not 4 bytes, or that cannot be read (the fake
	 * store's -ENOSPC): refused, the value kept for the user to look at.
	 */
	CHECK(kv_store_set("imu.session", "\0\0\1", 3) == 0);
	run(a, "imu start");
	expect(a, "imu start\r\nCannot assign a session ID (-22)\r\na$ ");
	CHECK(kv_store_get("imu.session", counter, sizeof(counter)) == 3);
	CHECK(kv_store_set("imu.session", "\0\0\0\1\0", 5) == 0);
	run(a, "imu start");
	snprintf(want, sizeof(want), "imu start\r\nCannot assign a session ID (%d)\r\na$ ",
		 -ENOSPC);
	expect(a, want);
	run(a, "imu stop");
	expect(a, "imu stop\r\nNot running\r\na$ ");
	CHECK(kv_store_set("imu.session", "\0\0\0\1", 4) == 0);
	test_imu_stop_while_starting();
	test_imu_info_epoch();
	test_imu_watermark_invalid();
	kv_remove("imu.host");
	kv_remove("imu.port");
	kv_remove("imu.device");
	kv_remove("imu.watermark");
}

static void test_main(void *arg)
{
	(void)arg;

	/* The task "main" of the board: the sensor, the processing thread,
	 * the calibration's lookup (main.c).
	 */
	CHECK(device_init(DEVICE_DT_GET(DT_NODELABEL(i2c0))) == 0);
	CHECK(device_init(imu()) == 0);
	CHECK(strstr(log_text, "Initialize device lsm6dsox@6a") != NULL);
	CHECK(K_THREAD_DEFINE_START(sensor_shell_tid) == 0);
	CHECK(K_THREAD_DEFINE_START(imu_stream_tid) == 0);
	CHECK(imu_cal_init() == 0);

	test_help();
	test_get();
	test_tab();
	test_calibration();
	test_stream();
	test_other_stream();
	test_stream_two_sessions();
	test_stream_terminal_gone();
	test_stream_error_end();
	test_imu();
	_exit(0);
}

int main(void)
{
	fake_lock = xSemaphoreCreateMutex();
	power_on_defaults();
	CHECK(zephyr_compat_initialize() == 0);
	for (int i = 0; i < 2; i++) {
		struct session *s = &sessions[i];

		s->connected = true;
		s->lines = xQueueCreate(1, sizeof(const char *));
		s->done = xSemaphoreCreateBinary();
		shell_console_init(&s->console, s->prompt, capture_out, s);
		if (xTaskCreate(session_main, "session", SESSION_STACK / sizeof(StackType_t), s,
				APP_PRIO_SHELL, NULL) != pdPASS) {
			return 2;
		}
	}
	/* The tasks bound to no console print nowhere (none should). */
	shell_console_set_default(NULL);
	if (xTaskCreate(test_main, "main", SESSION_STACK / sizeof(StackType_t), NULL,
			APP_PRIO_SHELL - 1, NULL) != pdPASS) {
		return 2;
	}
	vTaskStartScheduler();
	return 3;
}
