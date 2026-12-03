/* SPDX-License-Identifier: Apache-2.0 */
/* The Contiki-NG side of the I2C differential tests: the firmware's I2C0
 * (contiki/lib/i2c-dw: the shared core with this build's boundary and its
 * protothreads, compiled as the firmware compiles it, the register
 * accessors to the simulation) on the platform's interrupt executors,
 * timers and wakers (contiki/platform) and the queued lock
 * (contiki/lib/fair-mutex), on the fakes' NVIC and TIMER.  The DMA
 * boundary is the tests' harness.c (embassy/tools/i2c-dw-ref/c), as on
 * the reference side; the I2C and DMA interrupts are raised in the fakes'
 * NVIC at the devices' level.
 *
 * side_quarantined() is contiki_core.c's.
 *
 * Each operation runs as a protothread that spawns the driver's, on the
 * upper executor (even operations) or in a process of the main loop (odd
 * ones), and the test runs the chip one tick at a time while it waits,
 * as the reference's waits do (ref.c): the transcript must be the
 * reference's.
 *
 *   contiki TRANSCRIPT   runs the scenarios (scenarios.c)
 */

#include <stdbool.h>
#include <stdint.h>

#include "contiki.h"

#include "executor.h"
#include "fake_pico.h"
#include "hardware/irq.h"
#include "i2c_dw_contiki.h"
#include "i2c_dw_contiki_board.h"
#include "scenarios.h"
#include "sim.h"
#include "test.h"
#include "wtimer.h"

/* The executors' check of the stack's bottom (fault_os_stack.h). */
void fault_os_stack_check(void);

void
fault_os_stack_check(void)
{
}
/*---------------------------------------------------------------------------*/
/* I2C0's reset and pins (i2c_dw_contiki_board.h): the simulation's block
 * reset (sim.c), as the C harness's i2c_dw_os_reset(); no pins.
 */
void harness_i2c_reset(void);

void
i2c_dw_contiki_board_reset(void)
{
  harness_i2c_reset();
}
/*---------------------------------------------------------------------------*/
void
i2c_dw_contiki_board_prepare(void)
{
  i2c_dw_contiki_board_reset();
}
/*---------------------------------------------------------------------------*/
/* The bus clear's pins: the simulation's (sim.c), as the C harness's. */
void harness_bus_gpio(bool on);
bool harness_bus_get(bool scl);
void harness_bus_low(bool scl, bool low);

void
i2c_dw_contiki_board_bus_gpio(bool on)
{
  harness_bus_gpio(on);
}
/*---------------------------------------------------------------------------*/
bool
i2c_dw_contiki_board_bus_get(bool scl)
{
  return harness_bus_get(scl);
}
/*---------------------------------------------------------------------------*/
void
i2c_dw_contiki_board_bus_low(bool scl, bool low)
{
  harness_bus_low(scl, low);
}
/*---------------------------------------------------------------------------*/
/* i2c_dw_rp2040_dma.h */
struct i2c_dw_rp2040_dma_stats;
void i2c_dw_rp2040_dma_get_stats(uint32_t stats[4]);
void i2c_dw_rp2040_dma_set_enabled(bool enabled);

static struct i2c_dw_xfer xfer;
static struct side_msg *op_msgs;
static uint8_t op_num;
static uint16_t op_addr;
static uint32_t op_config;
static bool op_configure;
static bool op_recover;
static volatile bool op_done;
static unsigned int op_count;

static PT_THREAD(op_thread(struct pt *pt))
{
  PT_BEGIN(pt);
  if(op_recover) {
    PT_SPAWN(pt, &xfer.pt, i2c_dw_i2c0_recover(&xfer));
  } else if(op_configure) {
    PT_SPAWN(pt, &xfer.pt, i2c_dw_i2c0_configure(&xfer, op_config));
  } else {
    PT_SPAWN(pt, &xfer.pt,
             i2c_dw_i2c0_transfer(&xfer, (struct i2c_msg *)op_msgs, op_num, op_addr));
  }
  op_done = true;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static EXECUTOR_TASK(op_task, "op", EXECUTOR_UPPER, op_thread);

PROCESS(op_process, "op");

PROCESS_THREAD(op_process, ev, data)
{
  static struct pt pt;

  (void)ev;
  (void)data;
  PROCESS_BEGIN();
  PROCESS_PT_SPAWN(&pt, op_thread(&pt));
  PROCESS_END();
}
/*---------------------------------------------------------------------------*/
/* One tick of the chip while the operation waits. */
static void
tick(void)
{
  uint64_t next;

  switch(sim_next_tick()) {
  case SIM_TICK_I2C_IRQ:
    fake_irq_raise(I2C0_IRQ);
    break;
  case SIM_TICK_DMA_IRQ:
    fake_irq_raise(DMA_IRQ_1);
    break;
  case SIM_TICK_PROGRESS:
    sim_step();
    break;
  case SIM_TICK_IDLE:
    next = fake_next_alarm();
    CHECK(next != UINT64_MAX);
    fake_time_set(next);
    break;
  }
}
/*---------------------------------------------------------------------------*/
static int
run_op(void)
{
  op_done = false;
  if(op_count++ % 2 == 0) {
    CHECK(executor_task_start(&op_task) == 0);
    while(!op_done) {
      tick();
    }
  } else {
    process_start(&op_process, NULL);
    for(;;) {
      while(process_run() > 0) {
      }
      if(op_done) {
        break;
      }
      tick();
    }
    CHECK(!process_is_running(&op_process));
  }
  return xfer.ret;
}
/*---------------------------------------------------------------------------*/
int
side_init(void)
{
  sim_set_dma_irq(true);
  process_init();
  wtimer_init();
  executor_init();
  return i2c_dw_i2c0_initialize();
}
/*---------------------------------------------------------------------------*/
int
side_transfer(struct side_msg *msgs, uint8_t num_msgs, uint16_t addr)
{
  op_recover = false;
  op_configure = false;
  op_msgs = msgs;
  op_num = num_msgs;
  op_addr = addr;
  return run_op();
}
/*---------------------------------------------------------------------------*/
int
side_configure(uint32_t config)
{
  op_recover = false;
  op_configure = true;
  op_config = config;
  return run_op();
}
/*---------------------------------------------------------------------------*/
int
side_recover(void)
{
  op_recover = true;
  op_configure = false;
  return run_op();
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
int
main(int argc, char **argv)
{
  CHECK(argc == 2);
  scenarios_run(argv[1]);
  return 0;
}
/*---------------------------------------------------------------------------*/
