/* SPDX-License-Identifier: MIT */
/* The host's instance of the I2C core for the differential tests, read at
 * the end of common/drivers/i2c_dw/i2c_dw.c (as port/pico_sdk/
 * i2c_dw_instance.h is in the builds on the Pico SDK): I2C0 with its DMA
 * reads, its start, transfer entry and configuration with the checks of
 * port/pico_sdk/i2c_dw_instance.h, and what the test reads back. The
 * block's reset and the bus clear's pins are the simulation's
 * (harness_i2c_reset(), harness_bus_*()); the pins' setup and the
 * interrupt's connection are nothing to do.
 */

#ifndef I2C_DW_INSTANCE_H_
#define I2C_DW_INSTANCE_H_

#define I2C0_BASE  0x40044000u
#define I2C0_SPEED I2C_SPEED_FAST_PLUS

static volatile uint32_t i2c0_speed;

/* The simulation's block reset of I2C0 (src/lib.rs, or contiki/tests/
 * i2c_dw/sim.c).
 */
void harness_i2c_reset(void);

static void i2c_dw_os_reset(struct i2c_dw_dev_config *dw)
{
	(void)dw;
	harness_i2c_reset();
}

/* The bus clear's pins and busy wait: the simulation's. */
void harness_bus_gpio(bool on);
bool harness_bus_get(bool scl);
void harness_bus_low(bool scl, bool low);
void harness_udelay(uint32_t us);

static void i2c_dw_os_bus_gpio(struct i2c_dw_dev_config *dw, bool on)
{
	(void)dw;
	harness_bus_gpio(on);
}

static bool i2c_dw_os_bus_get(struct i2c_dw_dev_config *dw, bool scl)
{
	(void)dw;
	return harness_bus_get(scl);
}

static void i2c_dw_os_bus_low(struct i2c_dw_dev_config *dw, bool scl, bool low)
{
	(void)dw;
	harness_bus_low(scl, low);
}

static void i2c_dw_os_udelay(uint32_t us)
{
	harness_udelay(us);
}

/* The reset, then the pins (nothing to do in the simulation). */
static int i2c_dw_os_prepare(struct i2c_dw_dev_config *dw)
{
	i2c_dw_os_reset(dw);
	return 0;
}

static int i2c_dw_os_irq_enable(struct i2c_dw_dev_config *dw)
{
	(void)dw;
	return 0;
}

/* The statics of a fresh start. */
void harness_c_reset(void)
{
	memset(&i2c_0_runtime, 0, sizeof(i2c_0_runtime));
	i2c0_speed = 0;
	rp2040_dma_transfers = 0;
	rp2040_dma_bytes = 0;
	rp2040_dma_errors = 0;
	rp2040_dma_fallbacks = 0;
	rp2040_dma_enabled = true;
	rp2040_dma_sem.count = 0;
	rp2040_dma_events = 0;
	rp2040_dma_tx_channel = 0;
	rp2040_dma_rx_channel = 0;
	memset(rp2040_dma_commands, 0, sizeof(rp2040_dma_commands));
	memset(rp2040_dma_buffer, 0, sizeof(rp2040_dma_buffer));
}

/* i2c_dw_os_initialize() of port/pico_sdk/i2c_dw_instance.h. */
int harness_c_init(void)
{
	struct i2c_dw_dev_config *dw = &i2c_0_runtime;
	int ret;

	if (dw->ready) {
		return 0;
	}
	dw->base = I2C0_BASE;
	dw->device_sync_sem.count = 0;
	dw->bus_sem.count = 1;
	rp2040_dma_sem.count = 0;
	ret = i2c_dw_dma_os_initialize();
	if (ret < 0) {
		LOG_ERR("No DMA for the reads: %d", ret);
	}
	ret = i2c_dw_turn_on(dw);
	if (ret < 0) {
		return ret;
	}
	i2c0_speed = I2C0_SPEED;
	dw->ready = true;
	return 0;
}

/* i2c_transfer() (STOP on the last message), then i2c_dw_transfer() of
 * port/pico_sdk/i2c_dw_instance.h.
 */
int harness_c_transfer(struct harness_msg *msgs, uint8_t num_msgs, uint16_t addr)
{
	struct i2c_dw_dev_config *const dw = &i2c_0_runtime;

	if (!num_msgs) {
		return 0;
	}
	msgs[num_msgs - 1].flags |= I2C_MSG_STOP;
	if (!dw->ready) {
		return -ENODEV;
	}
	if (addr > 0x7f) {
		return -EINVAL;
	}
	for (int i = 0; i < num_msgs; i++) {
		if ((msgs[i].flags & I2C_MSG_ADDR_10_BITS) || (msgs[i].len > 0 && msgs[i].buf == NULL)) {
			return -EINVAL;
		}
	}
	return i2c_dw_transfer_msgs(dw, msgs, num_msgs, addr, &i2c0_speed);
}

/* i2c_dw_runtime_configure() of port/pico_sdk/i2c_dw_instance.h. */
int harness_c_configure(uint32_t config)
{
	struct i2c_dw_dev_config *const dw = &i2c_0_runtime;
	uint32_t speed = (config & (0x7u << 1)) >> 1;
	int ret;

	if (!dw->ready) {
		return -ENODEV;
	}
	if (config & 1u) {
		return -EINVAL;
	}
	(void)i2c_dw_os_bus_lock(&dw->bus_sem);
	ret = dw->rp2040_dma_quarantined ? -EIO : i2c_dw_configure(dw, speed);
	if (ret == 0) {
		i2c0_speed = speed;
	}
	i2c_dw_os_bus_unlock(&dw->bus_sem);
	return ret;
}

void harness_c_isr(void)
{
	i2c_dw_isr_handler(&i2c_0_runtime);
}

/* i2c_recover_bus() (i2c_dw_recovery_bus() of port/pico_sdk/
 * i2c_dw_instance.h).
 */
int harness_c_recover(void)
{
	return i2c_0_runtime.ready ? i2c_dw_rp2040_recover(&i2c_0_runtime) : -ENODEV;
}

bool harness_c_quarantined(void)
{
	return i2c_0_runtime.rp2040_dma_quarantined;
}

uint8_t harness_c_state(void)
{
	return i2c_0_runtime.state;
}

void harness_c_buffers(uintptr_t *commands, uintptr_t *buffer, size_t *len)
{
	*commands = (uintptr_t)rp2040_dma_commands;
	*buffer = (uintptr_t)rp2040_dma_buffer;
	*len = sizeof(rp2040_dma_buffer);
}

#endif /* I2C_DW_INSTANCE_H_ */
