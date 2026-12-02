/* SPDX-License-Identifier: Apache-2.0 */
/* The interrupts of the Contiki-NG build, their priorities and the two
 * interrupt executors (executor.h), as the Embassy build has them
 * (embassy/app/usb-console/src/irq.rs).
 *
 * The firmware runs at three levels.  Contiki-NG's main loop runs outside
 * any interrupt handler (thread mode): the processes, the shell's sessions
 * and their commands.  The two interrupt executors run their tasks,
 * protothreads, inside the handlers of two of the RP2040's spare
 * interrupts, which nothing else uses, so their tasks preempt the levels
 * below: the upper executor the IMU acquisition, the middle executor the
 * network services.  This keeps the order of the other builds: the
 * acquisition above the network above the shells, and every device
 * interrupt above all of them.
 *
 * The Cortex-M0+ has four levels (0x00 is the highest; the NVIC keeps the
 * top two bits of the byte):
 *
 *   interrupt                level  why
 *   TIMER_IRQ_0..3           0x00   the TIMER's alarms: the event timers'
 *                                   wake-up (alarm 0), the real-time timer
 *                                   (1), the executors' timers (2,
 *                                   wtimer.h), the Pico SDK's alarm pool (3);
 *                                   short handlers that wake
 *   USBCTRL_IRQ              0x00   the USB device: TinyUSB's handler only
 *                                   takes the events and pends stdio_usb's
 *                                   worker (below)
 *   I2C0_IRQ                 0x00   moves the bytes of I2C0's transfers
 *   DMA_IRQ_1                0x00   the end of I2C0's DMA reads
 *   IO_IRQ_BANK0             0x00   the GPIOs' edges (the LSM6DSOX's INT1,
 *                                   the NINA's READY and IRQ lines)
 *   SPARE_IRQ_0 (26)         0x40   the upper executor
 *   SPARE_IRQ_1 (27)         0x80   the middle executor
 *   SPARE_IRQ_5 (31)         0xc0   stdio_usb's worker, TinyUSB's
 *                                   tud_task() (PICO_STDIO_USB_LOW_PRIORITY_IRQ)
 *   thread mode              below  Contiki-NG's main loop and the idle wait
 *
 * The device interrupts share one level, as the RTOS builds leave them all
 * at one (the Pico SDK's default, PICO_DEFAULT_IRQ_PRIORITY): their
 * handlers do not interrupt each other, and each one only moves data and
 * wakes.  The build sets PICO_DEFAULT_IRQ_PRIORITY to 0x00, so the Pico
 * SDK's start gives every interrupt that level, and the executors and
 * stdio_usb's worker are put below it (executor_init(),
 * platform_init_stage_two()).
 *
 * stdio_usb's worker answers the host's requests on the USB (the
 * enumeration among them) after the executors' tasks that are ready: those
 * run a few hundred microseconds at most at a time, far below the host's
 * limits (the enumeration's requests allow 50 ms and more).
 */

#ifndef CONTIKI_PLATFORM_IRQ_PRIORITIES_H
#define CONTIKI_PLATFORM_IRQ_PRIORITIES_H

/* The level of the device interrupts (PICO_DEFAULT_IRQ_PRIORITY). */
#define IRQ_PRIORITY_DEVICE 0x00

/* The upper executor's interrupt and its level. */
#define IRQ_EXECUTOR_UPPER          26
#define IRQ_PRIORITY_EXECUTOR_UPPER 0x40

/* The middle executor's interrupt and its level. */
#define IRQ_EXECUTOR_MIDDLE          27
#define IRQ_PRIORITY_EXECUTOR_MIDDLE 0x80

/* stdio_usb's worker (PICO_STDIO_USB_LOW_PRIORITY_IRQ, set by the build)
 * and its level.
 */
#define IRQ_STDIO_USB          31
#define IRQ_PRIORITY_STDIO_USB 0xc0

#endif /* CONTIKI_PLATFORM_IRQ_PRIORITIES_H */
