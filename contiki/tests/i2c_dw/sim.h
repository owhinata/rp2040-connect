/* SPDX-License-Identifier: Apache-2.0 */
/* A simulated I2C0 and DMA for the differential tests of the Contiki-NG
 * build's I2C driver (contiki/tests/i2c_dw), a C port of the Embassy
 * build's simulation (embassy/tools/i2c-dw-ref/src/sim.rs): the
 * DesignWare controller in controller mode with its FIFOs, interrupts,
 * aborts and DMA requests, a target at one address (a register file), and
 * the scripted faults.  The DMA is modelled at the I2C core's DMA boundary
 * (common/drivers/i2c_dw/port/i2c_dw_dma_os.h), which the tests' C
 * harness (embassy/tools/i2c-dw-ref/c/harness.c, as it is) forwards to
 * harness_dma_*() here: the channels, their requests on the controller's
 * DMA_CR and thresholds, their ends and the faults.  The clock is the
 * fakes' TIMER (tests/pico_fake: fake_now_us).
 *
 * Every CPU access to a register and every call of the DMA boundary is
 * written to the transcript with the time, and so is what the target saw
 * on the bus: the two sides of a test (the shared core through its
 * blocking waits, the Contiki-NG driver through its protothreads) must
 * write the same transcript.
 */

#ifndef CONTIKI_TESTS_I2C_DW_SIM_H
#define CONTIKI_TESTS_I2C_DW_SIM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* The faults and the timing of a scenario (sim.rs's Script; 0 for an
 * Option's None, the counts there from 1).
 */
struct sim_script {
	uint16_t target;
	uint32_t nack_data;
	uint32_t steps_per_irq;
	uint32_t stuck_after;
	bool scl_stuck_irq;
	bool abort_fails;
	int dma_stuck_channel;     /* -1: none */
	int dma_bus_error_channel; /* -1: none */
	uint32_t dma_bus_error_at;
	bool dma_late_completion;
	bool dma_irq_first;
	uint32_t dma_burst;
	uint64_t step_us;
	uint32_t arb_lost_at;
	/* From this time (0: never) the bus is released: a stuck bus moves
	 * again and a failed abort finishes.  The scenarios start at 1 s
	 * (sim.rs counts it from the scenario's start).
	 */
	uint64_t release_at_us;
	/* Once the bus has stuck under a transfer, the controller makes no
	 * more bus steps, also after the release, until its block reset
	 * (harness_i2c_reset()); its abort still finishes as above.
	 */
	bool wedge;
	/* From the same moment, the target holds SDA low until it has seen
	 * this many clocks on SCL (0: never held; SIM_SDA_HOLD_NEVER: never
	 * released).
	 */
	uint32_t sda_hold;
};

#define SIM_SDA_HOLD_NEVER 255u

/* sim.rs's Script::default(). */
#define SIM_SCRIPT_DEFAULT                                                                         \
	((struct sim_script){.target = 0x6a,                                                       \
			     .dma_stuck_channel = -1,                                              \
			     .dma_bus_error_channel = -1,                                          \
			     .dma_burst = 4,                                                       \
			     .step_us = 7})

/* What the next tick does. */
enum sim_tick {
	SIM_TICK_I2C_IRQ,
	SIM_TICK_DMA_IRQ,
	SIM_TICK_PROGRESS,
	SIM_TICK_IDLE,
};

/* A fresh chip for SCRIPT, the transcript going to OUT (the time from the
 * fakes, set by the caller).
 */
void sim_reset(const struct sim_script *script, char *out, size_t size);

/* The transcript so far (NUL-terminated). */
const char *sim_transcript(void);

/* Appends a line to the transcript (printf). */
void sim_note(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

/* What the next tick does (sim.rs's next_tick()). */
enum sim_tick sim_next_tick(void);

/* One step of the controller and the DMA (sim.rs's step()); the time
 * moves by the script's step_us when a command goes on the bus.
 */
void sim_step(void);

/* The DMA interrupt's handler: each channel whose end is flagged and whose
 * interrupt is enabled, flag cleared, to the harness's callback
 * (harness_c_dma_callback(), status -EIO after a bus error, else 0).
 */
void sim_dma_isr(void);

/* With true, harness_dma_initialize() connects sim_dma_isr() to the fakes'
 * DMA_IRQ_1 at the devices' level (the Contiki-NG side); with false the
 * side runs it itself.
 */
void sim_set_dma_irq(bool nvic);

/* Sets a register of the target's register file. */
void sim_set_reg(uint8_t reg, uint8_t value);

/* The address where the last configuration of a receiving channel put the
 * bytes (0: none since the last call), and forgets it.
 */
uintptr_t sim_take_rx_bytes(void);

/* Empties the transcript (for a long run whose transcript is not used). */
void sim_transcript_clear(void);

/* The log lines of the I2C core (harness_log()), into the transcript. */

#endif /* CONTIKI_TESTS_I2C_DW_SIM_H */
