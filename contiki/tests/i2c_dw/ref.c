/* SPDX-License-Identifier: Apache-2.0 */
/* The reference side of the I2C differential tests: the I2C core of the
 * other builds (common/drivers/i2c_dw/i2c_dw.c) as the Embassy build's
 * differential tests build it (embassy/tools/i2c-dw-ref/c: the host's
 * boundary i2c_dw_os_impl.h, i2c_dw_instance.h, app_log.h and harness.c,
 * as they are; the register accessors to the simulation), with its
 * blocking waits: a wait runs the simulated chip one tick at a time
 * (sim.h: a pending interrupt's handler, the controller's or the DMA's
 * progress, or, when nothing moves, the clock to the wait's end), as the
 * Embassy build's harness does (embassy/tools/i2c-dw-ref/src/lib.rs).
 *
 *   ref TRANSCRIPT   runs the scenarios (scenarios.c)
 */

#include <stdbool.h>
#include <stdint.h>

#include "fake_pico.h"
#include "hardware/timer.h"
#include "scenarios.h"
#include "sim.h"
#include "test.h"

/* harness.c and i2c_dw_instance.h of embassy/tools/i2c-dw-ref/c. */
int harness_c_init(void);
int harness_c_transfer(struct side_msg *msgs, uint8_t num_msgs, uint16_t addr);
int harness_c_configure(uint32_t config);
int harness_c_recover(void);
void harness_c_isr(void);
bool harness_c_quarantined(void);
void i2c_dw_rp2040_dma_get_stats(uint32_t stats[4]);
void i2c_dw_rp2040_dma_set_enabled(bool enabled);

int harness_wait(volatile uint32_t *count, uint64_t end_us);
void harness_sleep(uint64_t end_us);

/* One tick of the chip while the core waits until END_US. */
static void
tick(uint64_t end_us)
{
  switch(sim_next_tick()) {
  case SIM_TICK_I2C_IRQ:
    harness_c_isr();
    break;
  case SIM_TICK_DMA_IRQ:
    sim_dma_isr();
    break;
  case SIM_TICK_PROGRESS:
    sim_step();
    break;
  case SIM_TICK_IDLE:
    if(fake_now_us < end_us) {
      fake_time_set(end_us);
    }
    break;
  }
}
/*---------------------------------------------------------------------------*/
int
harness_wait(volatile uint32_t *count, uint64_t end_us)
{
  for(;;) {
    if(*count > 0) {
      (*count)--;
      return 1;
    }
    if(fake_now_us >= end_us) {
      return 0;
    }
    tick(end_us);
  }
}
/*---------------------------------------------------------------------------*/
void
harness_sleep(uint64_t end_us)
{
  while(fake_now_us < end_us) {
    tick(end_us);
  }
}
/*---------------------------------------------------------------------------*/
int
side_init(void)
{
  sim_set_dma_irq(false);
  return harness_c_init();
}
/*---------------------------------------------------------------------------*/
int
side_transfer(struct side_msg *msgs, uint8_t num_msgs, uint16_t addr)
{
  return harness_c_transfer(msgs, num_msgs, addr);
}
/*---------------------------------------------------------------------------*/
int
side_configure(uint32_t config)
{
  return harness_c_configure(config);
}
/*---------------------------------------------------------------------------*/
int
side_recover(void)
{
  return harness_c_recover();
}
/*---------------------------------------------------------------------------*/
void
side_dma_enabled(bool on)
{
  i2c_dw_rp2040_dma_set_enabled(on);
}
/*---------------------------------------------------------------------------*/
void
side_stats(uint32_t stats[4])
{
  i2c_dw_rp2040_dma_get_stats(stats);
}
/*---------------------------------------------------------------------------*/
bool
side_quarantined(void)
{
  return harness_c_quarantined();
}
/*---------------------------------------------------------------------------*/
int
main(int argc, char **argv)
{
  CHECK(argc == 2);
  scenarios_run(argv[1]);
  return 0;
}
/*---------------------------------------------------------------------------*/
