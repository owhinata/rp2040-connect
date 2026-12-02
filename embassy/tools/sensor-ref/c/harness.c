// SPDX-License-Identifier: MIT
/* The C side of the differential tests of crates/sensor: the RTOS builds'
 * "sensor" command (common/shell/sensor/sensor_shell.c, included here so
 * that its static functions can be called, with the copy of Zephyr's
 * sensor_shell_stream.c, the sensor API's default iodev and decoder
 * sensor_default_rtio.c, the LSM6DSO's combined decoder lsm6dso_decoder.c,
 * the layer's RTIO with its pool and work queue, on the fake kernel of
 * common/tests/zephyr_fakes), on a fake sensor device whose answers are a
 * function of their arguments (the same function as src/lib.rs's).
 *
 * A program read from stdin, one command per line; the words of the
 * command lines are hex ("." is the empty word). Each command writes what
 * the shell printed and "= <result>", or its values, then "~".
 *
 *   dev <ready> <fetch_rc> <seed> <busy>  the device's answers
 *   cmd <name> <word>...    a handler of "sensor" with argv (argv[0] the
 *                           subcommand), then the completions it left
 *   step                    the stream's next step: a canceled request
 *                           ends (-ECANCELED)
 *   end <rc>                the request the driver serves ends with the
 *                           error RC
 *   fifo <hex>              the processing of a FIFO stream buffer
 *   priq <q> <shift>        "%" PRIq(6) of PRIq_arg(q, 6, shift)
 *   f6 <val1> <val2>        "%.6f" of sensor_value_to_double()
 *   named <word>            parse_named_int() of the channels,
 *                           parse_sensor_attribute() for the LSM6DSOX and
 *                           for another device
 *   value <word>            parse_sensor_value(): its result, and the
 *                           value when 0
 *   tree                    the dynamic subcommands, walked
 */

#include <zephyr/kernel.h>

#include "sensor_shell.c"

#include <inttypes.h>
#include <stdio.h>

#include <zephyr/rtio/work.h>

#include "zephyr_kernel_host.h"

/* The output ---------------------------------------------------------------*/

static char out[1 << 20];
static size_t out_len;

void z_shell_backend_vfprintf(const struct shell *sh, enum shell_vt100_color color,
			      const char *fmt, va_list args)
{
	(void)sh;
	(void)color;
	int n = vsnprintf(out + out_len, sizeof(out) - out_len, fmt, args);

	if (n > 0) {
		out_len += (size_t)n;
		if (out_len > sizeof(out) - 1) {
			out_len = sizeof(out) - 1;
		}
	}
}

static void flush_out(void)
{
	fwrite(out, 1, out_len, stdout);
	out_len = 0;
}

static const struct shell the_shell;

/* The RAM log: not compared. */
void app_log_printf(int level, const char *module, const char *func, const char *fmt, ...)
{
	(void)level;
	(void)module;
	(void)func;
	(void)fmt;
}

/* The fake device ------------------------------------------------------------*/

static struct {
	bool ready;
	int fetch_rc;
	uint32_t seed;
	bool busy;
} cfg = {true, 0, 1, false};

/* A channel's value in micro-units, within +-20. */
static int32_t value_micro(uint32_t ch)
{
	uint32_t h = cfg.seed * 2654435761u + ch * 40503u;

	return (int32_t)(h % 40000001u) - 20000000;
}

static int fake_attr_set(const struct device *dev, enum sensor_channel chan,
			 enum sensor_attribute attr, const struct sensor_value *val)
{
	(void)dev;
	if (((int)chan * 7 + (int)attr * 3 + val->val1 + val->val2) % 4 == 0) {
		return 0;
	}
	return chan == SENSOR_CHAN_ALL ? -EINVAL : -ENOTSUP;
}

static int fake_attr_get(const struct device *dev, enum sensor_channel chan,
			 enum sensor_attribute attr, struct sensor_value *val)
{
	(void)dev;
	switch (((int)chan + (int)attr) % 3) {
	case 0:
		val->val1 = (int32_t)chan * 1000 + (int32_t)attr;
		val->val2 = ((int32_t)attr * 12345) % 1000000;
		if (chan % 2) {
			val->val1 = -val->val1;
			val->val2 = -val->val2;
		}
		return 0;
	case 1:
		return -EINVAL;
	default:
		return -ENOTSUP;
	}
}

static int fake_sample_fetch(const struct device *dev, enum sensor_channel chan)
{
	(void)dev;
	(void)chan;
	return cfg.fetch_rc;
}

static int fake_channel_get(const struct device *dev, enum sensor_channel chan,
			    struct sensor_value *val)
{
	(void)dev;
	if ((unsigned int)chan > SENSOR_CHAN_GYRO_XYZ) {
		return -ENOTSUP;
	}
	for (int axis = 0; axis < (SENSOR_CHANNEL_3_AXIS(chan) ? 3 : 1); axis++) {
		uint32_t ch = SENSOR_CHANNEL_3_AXIS(chan) ? (uint32_t)chan - 3 + (uint32_t)axis :
							     (uint32_t)chan;
		int32_t micro = value_micro(ch);

		val[axis].val1 = micro / 1000000;
		val[axis].val2 = micro % 1000000;
	}
	return 0;
}

static int fake_get_decoder(const struct device *dev, const struct sensor_decoder_api **decoder)
{
	extern const struct sensor_decoder_api lsm6dso_combined_decoder;

	(void)dev;
	*decoder = &lsm6dso_combined_decoder;
	return 0;
}

void z_harness_fallback(struct rtio_iodev_sqe *iodev_sqe);

/* The stream request the driver serves (lsm6dso_stream_submit()). */
static struct rtio_iodev_sqe *live;

static void fake_submit(const struct device *dev, struct rtio_iodev_sqe *sqe)
{
	const struct sensor_read_config *rc = sqe->sqe.iodev->data;

	(void)dev;
	if (!rc->is_streaming) {
		/* lsm6dso_sensor_submit(): the single read's fallback. */
		struct rtio_work_req *req = rtio_work_req_alloc();

		rtio_work_req_submit(req, sqe, z_harness_fallback);
		return;
	}
	if (rc->count != 1 || rc->triggers[0].trigger != SENSOR_TRIG_FIFO_WATERMARK ||
	    rc->triggers[0].opt != SENSOR_STREAM_DATA_INCLUDE) {
		rtio_iodev_sqe_err(sqe, -ENOTSUP);
		return;
	}
	if (cfg.busy || live != NULL) {
		rtio_iodev_sqe_err(sqe, -EBUSY);
		return;
	}
	live = sqe;
}

static DEVICE_API(sensor, fake_api) = {
	.attr_set = fake_attr_set,
	.attr_get = fake_attr_get,
	.sample_fetch = fake_sample_fetch,
	.channel_get = fake_channel_get,
	.get_decoder = fake_get_decoder,
	.submit = fake_submit,
};

DEVICE_DT_DEFINE(lsm6dsox, "lsm6dsox@6a", NULL, NULL, NULL, &fake_api);

/* The sensor clock (common/compat/zephyr_sensor_clock.c on the fake's
 * time).
 */
int sensor_clock_get_cycles(uint64_t *cycles)
{
	*cycles = 123456789u + cfg.seed;
	return 0;
}

uint64_t sensor_clock_cycles_to_ns(uint64_t cycles)
{
	return cycles * 1000U;
}

/* The devices: the fake sensor and a device that is not one. */
static struct device_state other_state = {0, true};
static const struct device other_dev = {.name = "i2c@40044000", .state = &other_state};

bool z_device_api_is_sensor(const struct device *dev)
{
	return dev == &__device_lsm6dsox;
}

const struct device *device_get_binding(const char *name)
{
	if (name == NULL) {
		return NULL;
	}
	if (strcmp(name, "lsm6dsox@6a") == 0) {
		return cfg.ready ? &__device_lsm6dsox : NULL;
	}
	if (strcmp(name, "i2c@40044000") == 0) {
		return &other_dev;
	}
	return NULL;
}

const struct device *shell_device_get_binding(const char *name)
{
	const struct device *dev = device_get_binding(name);

	if (dev == NULL && name != NULL) {
		if (strcmp(name, "lsm6dsox") == 0 && cfg.ready) {
			dev = &__device_lsm6dsox;
		} else if (strcmp(name, "i2c0") == 0) {
			dev = &other_dev;
		}
	}
	return dev;
}

const struct device *shell_device_filter(size_t idx, shell_device_filter_t filter)
{
	(void)filter;
	return idx == 0 && cfg.ready ? &__device_lsm6dsox : NULL;
}

/* The OS part: the processing of what completed (the processing thread
 * runs at once after the command, in the test).
 */
static void process_completions(void)
{
	while (rtio_workq_process()) {
	}
	while (k_sem_count_get(sensor_read_rtio.consume_sem) > 0) {
		sensor_processing_with_callback(&sensor_read_rtio, sensor_shell_processing_callback);
	}
}

void sensor_shell_os_get_arm(void *ctx)
{
	(void)ctx;
}

void sensor_shell_os_get_wait(void *ctx, int err)
{
	(void)ctx;
	(void)err;
	process_completions();
}

void sensor_shell_os_processing_callback(int result, uint8_t *buf, uint32_t buf_len,
					 void *userdata)
{
	sensor_shell_processing_callback(result, buf, buf_len, userdata);
}

/* One terminal that stays. */
uint32_t sensor_shell_os_terminal(const struct shell *sh)
{
	(void)sh;
	return 0;
}

int z_shell_cmd_main(const struct shell_static_entry *root, int argc, char **argv)
{
	(void)root;
	(void)argc;
	(void)argv;
	return 0;
}

/* The program ---------------------------------------------------------------*/

static int hexval(char c)
{
	return c <= '9' ? c - '0' : (c | 0x20) - 'a' + 10;
}

/* Decodes a hex word in place ("." is empty); its length. */
static size_t unhex(char *w)
{
	size_t n = 0;

	if (strcmp(w, ".") == 0) {
		w[0] = '\0';
		return 0;
	}
	for (size_t i = 0; w[i] && w[i + 1]; i += 2) {
		w[n++] = (char)(hexval(w[i]) * 16 + hexval(w[i + 1]));
	}
	w[n] = '\0';
	return n;
}

static void walk(const struct shell_cmd_entry *set, int depth, const char *path)
{
	struct shell_static_entry e;
	char next[512];

	if (set == NULL || depth == 0) {
		return;
	}
	for (size_t idx = 0;; idx++) {
		if (set->is_dynamic) {
			memset(&e, 0, sizeof(e));
			set->dynamic_get(idx, &e);
		} else {
			e = set->entry[idx];
		}
		if (e.syntax == NULL) {
			break;
		}
		printf("%s %s%s\n", path, e.syntax, e.subcmd ? " >" : "");
		if (idx < 3 || strcmp(e.syntax, "on") == 0) {
			snprintf(next, sizeof(next), "%s/%s", path, e.syntax);
			walk(e.subcmd, depth - 1, next);
		}
	}
}

int main(void)
{
	static char line[1 << 16];
	static char empty[1];
	char *words[64 + 4];

	while (fgets(line, sizeof(line), stdin)) {
		int n = 0;

		for (char *t = strtok(line, " \n"); t && n < 64; t = strtok(NULL, " \n")) {
			words[n++] = t;
		}
		/* The words past the line: NULL in the shell's zeroed array, which
		 * the C's string functions read on the RP2040 as the boot ROM's
		 * first byte, 0, and its printf() prints as that: the empty word.
		 */
		for (int i = n; i < 64 + 4; i++) {
			words[i] = empty;
		}
		if (n == 0) {
			continue;
		}
		if (strcmp(words[0], "dev") == 0) {
			cfg.ready = atoi(words[1]);
			cfg.fetch_rc = atoi(words[2]);
			cfg.seed = (uint32_t)strtoul(words[3], NULL, 10);
			cfg.busy = atoi(words[4]);
			((struct device_state *)__device_lsm6dsox.state)->initialized = cfg.ready;
		} else if (strcmp(words[0], "cmd") == 0) {
			char **argv = &words[1];
			int argc = n - 1;
			int rc;

			for (int i = 1; i < argc; i++) {
				unhex(argv[i]);
			}
			if (strcmp(argv[0], "get") == 0) {
				rc = cmd_get_sensor(&the_shell, argc, argv);
			} else if (strcmp(argv[0], "attr_set") == 0) {
				rc = cmd_sensor_attr_set(&the_shell, argc, argv);
			} else if (strcmp(argv[0], "attr_get") == 0) {
				rc = cmd_sensor_attr_get(&the_shell, argc, argv);
			} else if (strcmp(argv[0], "stream") == 0) {
				rc = cmd_sensor_stream(&the_shell, argc, argv);
			} else {
				rc = cmd_trig_sensor(&the_shell, argc, argv);
			}
			process_completions();
			flush_out();
			printf("= %d\n", rc);
		} else if (strcmp(words[0], "step") == 0) {
			if (live != NULL && rtio_iodev_sqe_is_canceled(live)) {
				struct rtio_iodev_sqe *sqe = live;

				live = NULL;
				rtio_iodev_sqe_err(sqe, -ECANCELED);
			}
			process_completions();
			flush_out();
		} else if (strcmp(words[0], "end") == 0) {
			if (live != NULL) {
				struct rtio_iodev_sqe *sqe = live;

				live = NULL;
				rtio_iodev_sqe_err(sqe, atoi(words[1]));
			}
			process_completions();
			flush_out();
		} else if (strcmp(words[0], "fifo") == 0) {
			static struct sensor_shell_processing_context ctx;
			size_t len = unhex(words[1]);
			static uint8_t buf[8192] __attribute__((aligned(8)));

			memcpy(buf, words[1], len);
			ctx.dev = &__device_lsm6dsox;
			ctx.sh = &the_shell;
			sensor_shell_processing_callback(0, buf, (uint32_t)len, &ctx);
			flush_out();
		} else if (strcmp(words[0], "priq") == 0) {
			q31_t q = (q31_t)strtol(words[1], NULL, 10);
			int8_t shift = (int8_t)atoi(words[2]);

			printf("%" PRIq(6) "\n", PRIq_arg(q, 6, shift));
		} else if (strcmp(words[0], "f6") == 0) {
			struct sensor_value v = {(int32_t)strtol(words[1], NULL, 10),
						 (int32_t)strtol(words[2], NULL, 10)};

			printf("%.6f\n", sensor_value_to_double(&v));
		} else if (strcmp(words[0], "named") == 0) {
			unhex(words[1]);
			printf("%d %d %d\n",
			       parse_named_int(words[1], sensor_channel_name,
					       ARRAY_SIZE(sensor_channel_name)),
			       parse_sensor_attribute(&__device_lsm6dsox, words[1]),
			       parse_sensor_attribute(&other_dev, words[1]));
		} else if (strcmp(words[0], "value") == 0) {
			struct sensor_value v = {0};
			int rc;

			unhex(words[1]);
			rc = parse_sensor_value(words[1], &v);
			if (rc != 0) {
				printf("%d\n", rc);
			} else {
				printf("%d %" PRId32 " %" PRId32 "\n", rc, v.val1, v.val2);
			}
		} else if (strcmp(words[0], "tree") == 0) {
			walk(z_shell_root_sensor.subcmd, 5, "sensor");
		}
		printf("~\n");
		fflush(stdout);
	}
	return 0;
}
