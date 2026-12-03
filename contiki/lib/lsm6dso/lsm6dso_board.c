/* SPDX-License-Identifier: Apache-2.0 */
/* The LSM6DSOX of the Contiki-NG build (lsm6dso_contiki.h): the device
 * lsm6dsox@6a with the other builds' devicetree values
 * (common/drivers/lsm6dso/port/pico_sdk/lsm6dso_instance.h: 8 g, 2000 dps,
 * both sensors off), its start as the shared binding's
 * (common/drivers/lsm6dso/port/zephyr/lsm6dso_sensor.c: lsm6dso_sensor_init()
 * with its log lines), and INT1: GPIO24, an input without pulls, its rising
 * edge through the GPIO interrupt of the other builds on the Pico SDK
 * (common/compat/port/pico_sdk/gpio_os_rp2040.c, whose only pin is this
 * one), whose handler hands it to the stream (lsm6dso_stream_int1()) while
 * it is enabled.
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#include "contiki.h"

#include <zephyr/logging/log.h>

#include "gpio_os.h"
#include "lsm6dso_contiki.h"
#include "lsm6dso_pt.h"

LOG_MODULE_REGISTER(LSM6DSO, CONFIG_SENSOR_LOG_LEVEL);

/* lsm6dso_instance.h of the builds on the Pico SDK. */
#define LSM6DSOX_I2C_ADDR        0x6a
#define LSM6DSOX_ACCEL_PM        0
#define LSM6DSOX_ACCEL_ODR       0
#define LSM6DSOX_ACCEL_LP_FILTER 0
#define LSM6DSOX_ACCEL_RANGE     3
#define LSM6DSOX_GYRO_PM         0
#define LSM6DSOX_GYRO_ODR        0
#define LSM6DSOX_GYRO_RANGE      6
#define LSM6DSOX_INT1_GPIO       24

struct lsm6dso_contiki lsm6dso_contiki_lsm6dsox;

static const struct lsm6dso_init_config config = {
  .ctx = &lsm6dso_contiki_lsm6dsox.bus.ctx,
  .accel_pm = LSM6DSOX_ACCEL_PM,
  .accel_odr = LSM6DSOX_ACCEL_ODR,
  .accel_lp_filter = LSM6DSOX_ACCEL_LP_FILTER,
  .accel_range = LSM6DSOX_ACCEL_RANGE,
  .accel_range_double = false,
  .gyro_pm = LSM6DSOX_GYRO_PM,
  .gyro_odr = LSM6DSOX_GYRO_ODR,
  .gyro_range = LSM6DSOX_GYRO_RANGE,
};

PT_THREAD(lsm6dso_contiki_initialize(struct lsm6dso_start *start))
{
  struct lsm6dso_contiki *dev = &lsm6dso_contiki_lsm6dsox;

  PT_BEGIN(&start->pt);
  if(!i2c_dw_i2c0_ready()) {
    start->ret = -ENODEV;
    PT_EXIT(&start->pt);
  }
  lsm6dso_bus_init(&dev->bus, LSM6DSOX_I2C_ADDR);
  LOG_INF("Initialize device %s", LSM6DSO_CONTIKI_NAME);
  lsm6dso_stream_init(&dev->stream, &dev->core);
  PT_SPAWN(&start->pt, &start->op.pt, lsm6dso_pt_init(&start->op, dev, &config));
  if(start->op.ret < 0) {
    LOG_ERR("failed to initialize chip");
    start->ret = -EIO;
    PT_EXIT(&start->pt);
  }
  dev->ready = true;
  start->ret = 0;
  PT_END(&start->pt);
}
/*---------------------------------------------------------------------------*/
bool
lsm6dso_contiki_ready(void)
{
  return lsm6dso_contiki_lsm6dsox.ready;
}
/*---------------------------------------------------------------------------*/
int
lsm6dso_os_contiki_int1_level(void)
{
  return (gpio_os_get_all() >> LSM6DSOX_INT1_GPIO) & 1U;
}
/*---------------------------------------------------------------------------*/
int
lsm6dso_os_int1_enable(lsm6dso_os_int1_t *int1)
{
  int ret;

  int1->enabled = false;
  ret = gpio_os_configure_input(LSM6DSOX_INT1_GPIO, false, false);
  if(ret != 0) {
    return ret;
  }
  int1->enabled = true;
  ret = gpio_os_irq_configure(LSM6DSOX_INT1_GPIO, GPIO_OS_IRQ_EDGE_RISE);
  if(ret != 0) {
    int1->enabled = false;
  }
  return ret;
}
/*---------------------------------------------------------------------------*/
int
lsm6dso_os_int1_disable(lsm6dso_os_int1_t *int1)
{
  int1->enabled = false;
  return gpio_os_irq_configure(LSM6DSOX_INT1_GPIO, 0);
}
/*---------------------------------------------------------------------------*/
void
gpio_os_irq_handler(unsigned int pin)
{
  lsm6dso_os_int1_t *int1 = &lsm6dso_contiki_lsm6dsox.stream.int1;

  if(pin == LSM6DSOX_INT1_GPIO && int1->enabled) {
    (void)lsm6dso_stream_int1(int1);
  }
}
/*---------------------------------------------------------------------------*/
