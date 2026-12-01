/* SPDX-License-Identifier: MIT */
/* The code that runs from RAM: the RAM list (memory.x includes this file).
 *
 * The RP2040 executes the flash through a 16 KiB cache (XIP); the code of
 * the 6667 Hz path (the interrupts, the executors, I2C0 and its DMA, the
 * LSM6DSOX's FIFO stream, the IMU service's batches) does not stay in it
 * together with the rest, and each miss stalls the CPU. The RTOS builds put
 * the same parts in RAM (common/app/port/pico_sdk/ram_code.cmake).
 *
 * How: the output section .ram_text runs in RAM (first in RAM, before
 * .data) and is loaded in the flash right after the vector table. It is
 * inserted before cortex-m-rt's .text, so its input section patterns are
 * matched first: fat LTO leaves one section per function (.text.<symbol>),
 * and the patterns select them by symbol name. .text follows the load
 * image (_stext below). src/ram_code.rs copies .ram_text to RAM as the
 * first call of main() (cortex-m-rt's reset handler copies only .data, and
 * embassy-rp owns the pre-init hook). Calls between RAM and the flash go
 * through the long-branch thunks lld adds (in the caller's section).
 *
 * The names are Rust's v0 mangling (_R...): a crate appears as
 * "_<length><name>" after its hash ("Cs<hash>_"), a module or item as
 * "<length><name>" after its parent. A pattern on a crate matches its
 * functions and every instance of a generic function that has one of its
 * types in its name (a future of the crate polled elsewhere, its drop
 * glue). Generic functions are named after where they are defined, not
 * where they are used, and async functions are the closures "{closure#0}"
 * of the function's path.
 *
 * The checks after the link (tools/ram-check, run by script/build.sh)
 * stop the build when a pattern below matches nothing (a renamed crate or
 * function), when a function it matches is not in RAM, and when a function
 * of the hot path (hot_path.txt: from the interrupt handlers and the
 * acquisition's task, through calls, thunks and vtables, up to the cold
 * functions listed there) is not in RAM. Their output gives the bytes of
 * each pattern.
 *
 * Left in the flash: the start (main(), embassy-rp's init, the devices'
 * initialization outside the crates below), the ordinary executor's tasks
 * (USB, the console and the shell, the start task), the key-value store,
 * the RAM log and core::fmt (the error path), the panic path, USB's
 * interrupt, the read-only data (the RTOS builds keep it in the flash too).
 */
SECTIONS {
    .ram_text : ALIGN(4)
    {
        __sram_text = .;

        /* The interrupts of the acquisition: INT1 (GPIO bank 0), the upper
         * and middle executors (SWI_IRQ_0, SWI_IRQ_1), embassy-time's alarm,
         * I2C0 and its DMA. Their handlers inline embassy-rp's GPIO and
         * time driver parts. */
        *(.text.IO_IRQ_BANK0 .text.SWI_IRQ_0 .text.SWI_IRQ_1 .text.TIMER_IRQ_0)
        *(.text.I2C0_IRQ .text.DMA_IRQ_1)
        /* embassy-rp's wait for a GPIO level (INT1; out of line since the
         * NINA's READY and IRQ lines use it too). */
        *(.text.*_10embassy_rp4gpio*11InputFuture*)
        /* The acquisition's wait for INT1 (src/lsm6dsox.rs), when it is
         * not inlined into the task. */
        *(.text.*_11usb_console8lsm6dsox*4Int1*)

        /* embassy-executor: the poll of the run queue, the wakers, and the
         * acquisition's task (the poll of its future: the stream task with
         * everything inlined into it). Not the other tasks' polls. */
        *(.text.*_16embassy_executor3raw*8Executor4poll*)
        *(.text.*_16embassy_executor3raw5waker*)
        *(.text.*_16embassy_executor3raw*11TaskStorage*_11usb_console3imu10imu_stream*)
        *(.text.__embassy_time_queue_item_from_waker)

        /* The executors' trace callbacks: each task's state and run time
         * for "ps" and the fatal error's record (src/ps_trace.rs), called
         * around every poll and at every wake. */
        *(.text._embassy_trace_*)

        /* embassy-sync (mutex, semaphore, signal, wakers), embassy-time and
         * its timer queue, embassy-futures (select, the no-op waker). */
        *(.text.*_12embassy_sync*)
        *(.text.*_12embassy_time*)
        *(.text.*_24embassy_time_queue_utils*)
        *(.text._embassy_time_*)
        *(.text.*_15embassy_futures*)

        /* The critical section (embassy-rp's: PRIMASK and spin lock 31). */
        *(.text.*_10embassy_rp21critical_section_impl*)
        *(.text._critical_section_1_0_*)

        /* The integer division (embassy-rp's feature "intrinsics": the SIO's
         * hardware divider; 64-bit division is compiler-builtins' on top of
         * it), memcpy/memset (embassy-rp's: the boot ROM's routines),
         * memmove, memcmp, the 64-bit shifts and multiply. */
        *(.text._erphal_* .text.__aeabi_* .text.__udivmoddi4 .text.__divmoddi4)
        *(.text.mem*)
        *(.text.*_17compiler_builtins*)

        /* I2C0 with its DMA reads (crates/i2c-dw). */
        *(.text.*_6i2c_dw*)

        /* The LSM6DSOX (crates/lsm6dso, with the board's bus and INT1 of
         * src/lsm6dsox.rs): the FIFO stream, its reads, the words' decoding,
         * the calibration and the gyro bias; also the register functions
         * that the stream's start and stop use. */
        *(.text.*_7lsm6dso*)

        /* The IMU service: the batches, time points, tick clock, queue and
         * packets (crates/imu) and the acquisition (src/imu). */
        *(.text.*_3imu*)
        *(.text.*_11usb_console3imu*)

        /* The time synchronization's conversions of each batch and time
         * point (src/time_sync.rs's readers and crates/time-sync's
         * estimate and smoothed clock); not its task (the exchanges). */
        *(.text.*_9time_sync*)
        *(.text.*_11usb_console9time_sync17time_sync_unix_us*)

        /* The sending: the MQTT sender's task with the client
         * (src/imu/imu_raw_mqtt.rs, above with src/imu; crates/imu's
         * mqtt_min, above with crates/imu), the NINA's sockets with the
         * loops' waits (crates/nina's nina_sock, internal/nina_wait), its
         * protocol (internal/nina_proto) and the board's bus: SPI1 with
         * embassy-rp's DMA transfer, inlined into the bus's transceive,
         * the end of the DMA (DMA_IRQ_0: embassy-rp's handler of the
         * NINA's two channels) and READY's waits (embassy-rp's GPIO wait,
         * above). The RTOS builds list the same parts
         * (common/app/port/pico_sdk/ram_code.cmake). */
        *(.text.DMA_IRQ_0)
        *(.text.*_4nina9nina_sock*)
        *(.text.*_4nina8internal9nina_wait*)
        *(.text.*_4nina8internal10nina_proto*)
        *(.text.*_4nina4port6rp2040*)
        *(.text.*_10embassy_rp3spi*)
        *(.text.*_10embassy_rp3dma*)
        *(.text.*drop_glue*_10embassy_rp4gpio4Flex*)

        /* The NINA passthrough mode's UART1 interrupt (src/nina_passthrough.rs:
         * the receive FIFO into the buffer, crates/nina's core inlined), as
         * the RTOS builds' __not_in_flash_func() handler; it runs only in
         * that mode. */
        *(.text.UART1_IRQ)

        /* main()'s loop: the ordinary executor's poll and the idle wait
         * with the CPU load's window (src/idle.rs). */
        *(.text.*_11usb_console4idle*)

        . = ALIGN(4);
        __eram_text = .;
    } > RAM AT > FLASH
} INSERT BEFORE .text;

/* Where src/ram_code.rs copies .ram_text from. */
__siram_text = LOADADDR(.ram_text);

/* .text starts after .ram_text's load image (cortex-m-rt's default is
 * right after the vector table). */
_stext = ALIGN(LOADADDR(.ram_text) + SIZEOF(.ram_text), MAX(8, ALIGNOF(.text)));
