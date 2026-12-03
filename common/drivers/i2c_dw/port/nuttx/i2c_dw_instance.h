/****************************************************************************
 * common/drivers/i2c_dw/port/nuttx/i2c_dw_instance.h
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Copyright (c) 2015 Intel Corporation
 * Copyright (c) 2022 Andrei-Edward Popa
 *
 ****************************************************************************/

/* The NuttX part of the I2C core (common/drivers/i2c_dw/i2c_dw.c, which
 * includes this file at its end): I2C0 (CONFIG_I2C_DW_I2C0) and I2C1
 * (CONFIG_I2C_DW_I2C1) as NuttX I2C masters (struct i2c_master_s:
 * I2C_TRANSFER(), and I2C_RESET() with CONFIG_I2C_RESET), their
 * interrupts, resets and pins, and i2c_dw_i2c0_initialize() and
 * i2c_dw_i2c1_initialize() (i2c_dw_controllers_rp2040.h).  The operations,
 * the interrupt handler, the pins' setup, the reset and the start-up are
 * shared and take the instance's values with I2C_DW_INST() (i2c_dw.c); each
 * instance's start-up function is under its own symbol.
 *
 *   Zephyr                                here
 *   i2c_transfer() (msgs, num, addr)      I2C_TRANSFER() (struct i2c_msg_s:
 *                                         i2c_dw_msg_flags() turns the
 *                                         NuttX flags into I2C_MSG_*,
 *                                         i2c_dw_os_impl.h)
 *   i2c_configure() (speed class)         the message frequency
 *                                         (i2c_dw_speed())
 *   i2c_recover_bus() (the controller's    I2C_RESET(): the same
 *   reset with a bus clear)
 *   IRQ_CONNECT(), irq_enable()           irq_attach(), up_enable_irq()
 *                                         (RP2040_I2C0_IRQ, RP2040_I2C1_IRQ)
 *   the DMA device (POST_KERNEL 40)       i2c_dw_dma_os_initialize()
 *                                         (i2c_dw_dma_os_rp2040.c, on
 *                                         NuttX's rp2040_dmac.c), once
 *                                         the controller has started
 *   reset_line_toggle_dt()                RESETS (set, clear, RESET_DONE)
 *   pinctrl_apply_state()                 i2c_dw_pinctrl() (Zephyr's
 *                                         pinctrl_rpi_pico.c steps; the
 *                                         pins of include/board.h)
 *
 * Differences of the NuttX interface (see common/drivers/i2c_dw/README.md):
 * the speed comes with each transfer (msgs[0].frequency; 100 kHz, 400 kHz
 * and 1 MHz, as Zephyr's i2c_map_dt_bitrate() takes them) instead of from
 * i2c_configure(); one address per transfer; no 10-bit addresses.
 */

#ifndef __COMMON_DRIVERS_I2C_DW_PORT_NUTTX_I2C_DW_INSTANCE_H
#define __COMMON_DRIVERS_I2C_DW_PORT_NUTTX_I2C_DW_INSTANCE_H

#if I2C_DW_M_READ != I2C_M_READ || I2C_DW_M_TEN != I2C_M_TEN || \
    I2C_DW_M_NOSTOP != I2C_M_NOSTOP || I2C_DW_M_NOSTART != I2C_M_NOSTART
#  error "i2c_dw.h: the I2C_M_* values do not match NuttX's"
#endif

static int i2c_dw_transfer(struct i2c_master_s *dev, struct i2c_msg_s *msgs, int count)
{
	struct i2c_dw_dev_config *const dw = (struct i2c_dw_dev_config *)dev;
	uint16_t target_address;
	uint32_t speed;
	int i;

	/* The checks of a NuttX request that the Zephyr API makes by its types:
	 * up to 255 messages, one 7-bit address and one speed per transfer.
	 */
	if (msgs == NULL || count < 0 || count > UINT8_MAX || !dw->ready) {
		return -EINVAL;
	}
	if (count == 0) {
		return 0;
	}
	target_address = msgs[0].addr;
	speed = i2c_dw_speed(msgs[0].frequency);
	if (speed == 0 || target_address > 0x7f) {
		return -EINVAL;
	}
	for (i = 0; i < count; i++) {
		if (msgs[i].addr != target_address ||
		    msgs[i].frequency != msgs[0].frequency ||
		    (msgs[i].flags & I2C_M_TEN) || msgs[i].length < 0 ||
		    (msgs[i].length > 0 && msgs[i].buffer == NULL)) {
			return -EINVAL;
		}
	}

	/* The bus is given up with the transfer: a last message that asks to
	 * keep it (no STOP, for a next call to go on) cannot be served.
	 */
	if (msgs[count - 1].flags & I2C_M_NOSTOP) {
		return -ENOTSUP;
	}

	/* A message of no bytes (the probe of "i2c scan"): the core refuses
	 * the transfer with -ENOTSUP before anything is sent.
	 */
	return i2c_dw_transfer_msgs(dw, msgs, count, target_address, &speed);
}

#ifdef CONFIG_I2C_RESET
/* i2c_dw_recovery_bus() of the Zephyr build's patched driver: the
 * controller's reset with the bus clear, at once (i2c_dw_rp2040_recover()).
 */
static int i2c_dw_recovery_bus(struct i2c_master_s *dev)
{
	return i2c_dw_rp2040_recover((struct i2c_dw_dev_config *)dev);
}
#endif

static const struct i2c_ops_s funcs = {
	.transfer = i2c_dw_transfer,
#ifdef CONFIG_I2C_RESET
	.reset = i2c_dw_recovery_bus,
#endif
};

static int i2c_dw_isr(int irq, void *context, void *arg)
{
	(void)irq;
	(void)context;

	i2c_dw_isr_handler(arg);
	return 0;
}

/* pinctrl_configure_pin() of Zephyr's RP2040 pinctrl
 * (zephyr/drivers/pinctrl/pinctrl_rpi_pico.c) for the pins of an I2C group:
 * the board's i2c0_default (arduino_nano_connect-pinctrl.dtsi:
 * I2C0_SDA_P12, I2C0_SCL_P13, input-enable, input-schmitt-enable; no pulls,
 * 4 mA, slow slew, no overrides: set_function() writes the whole CTRL
 * register), and for I2C1 the same with bias-pull-up (pull_up).
 */

static void i2c_dw_pinctrl(uint32_t gpio, bool pull_up)
{
	rp2040_gpio_init(gpio);
	rp2040_gpio_set_function(gpio, RP2040_GPIO_FUNC_I2C);
	rp2040_gpio_set_pulls(gpio, pull_up, false);
	rp2040_gpio_set_drive_strength(gpio, RP2040_PADS_BANK0_GPIO_DRIVE_4MA);
	rp2040_gpio_set_slew_fast(gpio, false);
	rp2040_gpio_set_input_hysteresis_enabled(gpio, true);
	modbits_reg32(RP2040_PADS_BANK0_GPIO_IE, RP2040_PADS_BANK0_GPIO_IE,
		      RP2040_PADS_BANK0_GPIO(gpio));
}

/* reset_line_toggle_dt(): reset_block_num(), then
 * unreset_block_num_wait_blocking().
 */

static void i2c_dw_os_reset(struct i2c_dw_dev_config *dw)
{
	const uint32_t reset = I2C_DW_INST(dw, RP2040_RESETS_RESET_I2C0,
					   RP2040_RESETS_RESET_I2C1);

	(void)dw;

	setbits_reg32(reset, RP2040_RESETS_RESET);
	clrbits_reg32(reset, RP2040_RESETS_RESET);
	while ((getreg32(RP2040_RESETS_RESET_DONE) & reset) == 0) {
	}
}

/* The bus clear's pins (i2c_dw.c): SIO (RP2040_GPIO_FUNC_SIO) with the
 * output value 0 and the output enable as the switch, then back as
 * i2c_dw_pinctrl() sets them.
 */

static uint32_t i2c_dw_bus_pin(struct i2c_dw_dev_config *dw, bool scl)
{
	(void)dw;

	return scl ? I2C_DW_INST(dw, BOARD_I2C0_SCL_GPIO, BOARD_I2C1_SCL_GPIO)
		   : I2C_DW_INST(dw, BOARD_I2C0_SDA_GPIO, BOARD_I2C1_SDA_GPIO);
}

static void i2c_dw_os_bus_gpio(struct i2c_dw_dev_config *dw, bool on)
{
	for (int scl = 0; scl < 2; scl++) {
		uint32_t gpio = i2c_dw_bus_pin(dw, scl);

		if (on) {
			rp2040_gpio_setdir(gpio, false);
			rp2040_gpio_put(gpio, false);
			rp2040_gpio_set_function(gpio, RP2040_GPIO_FUNC_SIO);
		} else {
			i2c_dw_pinctrl(gpio, I2C_DW_INST(dw, false, true));
		}
	}
}

static bool i2c_dw_os_bus_get(struct i2c_dw_dev_config *dw, bool scl)
{
	return rp2040_gpio_get(i2c_dw_bus_pin(dw, scl));
}

static void i2c_dw_os_bus_low(struct i2c_dw_dev_config *dw, bool scl, bool low)
{
	rp2040_gpio_setdir(i2c_dw_bus_pin(dw, scl), low);
}

static void i2c_dw_os_udelay(uint32_t us)
{
	up_udelay(us);
}

static int i2c_dw_os_prepare(struct i2c_dw_dev_config *dw)
{
	/* clk_peri runs from boot (rp2040_clockconfig()). */

	i2c_dw_os_reset(dw);

	/* The pins: I2C0's without pulls (the board has its own pull-ups),
	 * I2C1's with the internal ones.
	 */
	i2c_dw_pinctrl(I2C_DW_INST(dw, BOARD_I2C0_SDA_GPIO, BOARD_I2C1_SDA_GPIO),
		       I2C_DW_INST(dw, false, true));
	i2c_dw_pinctrl(I2C_DW_INST(dw, BOARD_I2C0_SCL_GPIO, BOARD_I2C1_SCL_GPIO),
		       I2C_DW_INST(dw, false, true));

	return 0;
}

static int i2c_dw_os_irq_enable(struct i2c_dw_dev_config *dw)
{
	int ret = irq_attach(I2C_DW_INST(dw, RP2040_I2C0_IRQ, RP2040_I2C1_IRQ), i2c_dw_isr, dw);

	if (ret < 0) {
		return ret;
	}
	up_enable_irq(I2C_DW_INST(dw, RP2040_I2C0_IRQ, RP2040_I2C1_IRQ));
	return 0;
}

/* i2c_dw_initialize() for the instance dw.  Always inlined (inline_function),
 * so that each instance's start-up is compiled as if written out in it:
 * inlined later by the compiler's own choice, the branch for an instance
 * already started is laid out differently (I2C0's code then differs from
 * the build before I2C1 was added).
 */

static inline_function struct i2c_master_s *i2c_dw_os_initialize(struct i2c_dw_dev_config *dw)
{
	if (dw->ready) {
		return &dw->dev;
	}

	dw->dev.ops = &funcs;
	dw->base = I2C_DW_INST(dw, RP2040_I2C0_BASE, RP2040_I2C1_BASE);
	nxsem_init(&dw->device_sync_sem, 0, 0);
	nxsem_init(&dw->bus_sem, 0, 1);
#ifdef CONFIG_I2C_DW_RP2040_DMA
	if (i2c_dw_is_i2c0(dw)) {
		nxsem_init(&rp2040_dma_sem, 0, 0);
	}
#endif

	if (i2c_dw_turn_on(dw) < 0) {
		return NULL;
	}

#ifdef CONFIG_I2C_DW_RP2040_DMA
	if (i2c_dw_is_i2c0(dw)) {
		/* The two channels of the reads from NuttX's rp2040_dmac.c
		 * (i2c_dw_dma_os_rp2040.c), once the controller is up: one that
		 * does not start keeps no channel.  Without them the reads take
		 * the interrupts.
		 */
		int ret = i2c_dw_dma_os_initialize();

		if (ret < 0) {
			LOG_ERR("No DMA for the reads: %d", ret);
		}
	}
#endif

	dw->ready = true;
	return &dw->dev;
}

#ifdef CONFIG_I2C_DW_I2C0
struct i2c_master_s *i2c_dw_i2c0_initialize(void)
{
	return i2c_dw_os_initialize(&i2c_0_runtime);
}
#endif

#ifdef CONFIG_I2C_DW_I2C1
struct i2c_master_s *i2c_dw_i2c1_initialize(void)
{
	return i2c_dw_os_initialize(&i2c_1_runtime);
}
#endif

#endif /* __COMMON_DRIVERS_I2C_DW_PORT_NUTTX_I2C_DW_INSTANCE_H */
