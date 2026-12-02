# SPDX-License-Identifier: Apache-2.0
# The code of the Contiki-NG build that runs from RAM instead of the flash,
# placed and checked by the other builds' mechanism on the Pico SDK
# (common/app/port/pico_sdk/ram_code.cmake: why, how, and the check after
# the link).  This build has its own list: common/'s names the objects of
# the Zephyr compatibility layer's kernel and work queue, the sensor's RTIO
# and the layer's sockets, which this build does not build, and the check
# stops the build for a listed object that is not linked.
#
# The list is the part of common/'s list this build has, and this build's
# equivalent of the parts it does not have on the same path: the interrupt
# executors, the timers of the TIMER's microseconds, the queued lock, and
# the Pico SDK's parts they call each time (the pend of an executor's
# interrupt, the TIMER's alarm and its handler); the sensor's stream steps
# as protothreads; the acquisition's task; the MQTT transport's sender
# with the client's layer, the sockets and the NINA's commands, protocol
# and socket loops' waits as protothreads with the driver's kernel
# services and the board's SPI1, its DMA and the lines' interrupts.
# CMakeLists.txt include()s this file and calls contiki_ram_code(<target>)
# after the sources are added.

include(${CMAKE_CURRENT_LIST_DIR}/../../../common/app/port/pico_sdk/ram_code.cmake)

set(CONTIKI_RAM_CODE_SOURCES
  # The levels above the main loop (contiki/platform, contiki/lib), and the
  # Pico SDK's irq_set_pending(), time_us_64(), the alarms.
  contiki/platform/executor.c
  contiki/platform/wtimer.c
  contiki/lib/fair-mutex/fair_mutex.c
  # The check of the stack's bottom at each exit of an executor's handler
  # (fault_os_stack_check()).
  contiki/lib/compat/fault_os.c
  # The Zephyr compatibility layer's k_uptime_get() (the tasks' times) and
  # k_mutex with its timeout (the MQTT client's lock at each call), as in
  # common/'s list.
  contiki/lib/compat/zephyr_kernel_os.c
  common/compat/kernel_generic/zephyr_kernel.c
  common/compat/kernel_generic/zephyr_mutex.c
  ${PICO_SDK_PATH}/src/rp2_common/hardware_irq/irq.c
  ${PICO_SDK_PATH}/src/rp2_common/hardware_timer/timer.c

  # I2C0 with its DMA reads, as in common/'s list.
  common/drivers/i2c_dw/i2c_dw.c
  common/drivers/i2c_dw/port/pico_sdk/i2c_dw_dma_os_rp2040.c
  ${PICO_SDK_PATH}/src/rp2_common/hardware_dma/dma.c

  # gpio0 (the LSM6DSOX's INT1) with the SDK's GPIO, as in common/'s list.
  common/compat/port/pico_sdk/gpio_os_rp2040.c
  ${PICO_SDK_PATH}/src/rp2_common/hardware_gpio/gpio.c

  # The LSM6DSOX: the shared core's FIFO stream (status, word parse, gyro
  # bias), as in common/'s list, and this build's protothreads of the
  # stream's step and of the FIFO's reads, their bus, and INT1's handler
  # (contiki/lib/lsm6dso).  Not the ST register driver (lsm6dso_reg.c) nor
  # the protothreads that run it (lsm6dso_pt.c), which only configure: the
  # FIFO's reads go to I2C0 directly.
  common/drivers/lsm6dso/lsm6dso.c
  common/drivers/lsm6dso/lsm6dso_stream.c
  common/drivers/lsm6dso/lsm6dso_fifo.c
  common/drivers/lsm6dso/lsm6dso_cal.c
  contiki/lib/lsm6dso/lsm6dso_stream_pt.c
  contiki/lib/lsm6dso/lsm6dso_fifo_pt.c
  contiki/lib/lsm6dso/lsm6dso_bus.c
  contiki/lib/lsm6dso/lsm6dso_board.c

  # The IMU service's side of the sensor, as in common/'s list: the
  # acquisition's task (contiki/lib/imu), the batches and their queue, the
  # time stamps (with the time synchronization's estimate, time_offset.c).
  # Not contiki/lib/time-sync/time_sync.c (mostly the NTP exchange and its
  # task), whose readers of the estimate that each batch and time point
  # call are __not_in_flash_func() there.
  contiki/lib/imu/imu_stream.c
  common/services/imu/internal/imu_raw_batch.c
  common/services/imu/internal/imu_raw_queue.c
  common/services/imu/imu_raw_time.c
  common/services/imu/internal/imu_tick_clock.c
  common/services/time_sync/internal/time_offset.c

  # The sending, as in common/'s list: the MQTT transport's sender
  # (contiki/lib/mqtt: the protothread copy of imu_raw_mqtt.c, and the
  # layer that runs the client's calls again on the sockets), the packets,
  # the client (mqtt_min.c), the sockets' table, passes and waits
  # (contiki/lib/sock: common/'s nina_sock.c and nina_socket.c, and the
  # layer's sockets and descriptors, as one layer) and their NINA commands
  # (contiki/lib/nina/nina_cmd.c).
  contiki/lib/mqtt/imu_raw_mqtt.c
  contiki/lib/mqtt/mqtt_min_contiki.c
  common/services/imu/internal/imu_raw_packet.c
  common/services/imu/internal/mqtt_min.c
  contiki/lib/sock/nina_socket_pt.c
  contiki/lib/nina/nina_cmd.c

  # The NINA's part of the sending, as in common/'s list (nina_proto.c,
  # nina_wait.c, the FreeRTOS build's nina_os.c, SPI1 with its DMA) and the
  # Embassy build's: this build's protothreads of the protocol and the
  # socket loops' waits (contiki/lib/nina), the driver's waits and the
  # lines' edges (nina_os_contiki.c), SPI1 and its lines
  # (nina_bus_rp2040.c) with the DMA's start, end and interrupt and
  # IO_IRQ_BANK0's handler of READY and the IRQ line (nina_bus_board.c),
  # and the Pico SDK's SPI.
  contiki/lib/nina/nina_proto_pt.c
  contiki/lib/nina/nina_wait_pt.c
  contiki/lib/nina/nina_os_contiki.c
  contiki/lib/nina/nina_bus_board.c
  common/drivers/nina/port/pico_sdk/nina_bus_rp2040.c
  ${PICO_SDK_PATH}/src/rp2_common/hardware_spi/spi.c
)

function(contiki_ram_code target)
  set(RAM_CODE_SOURCES ${CONTIKI_RAM_CODE_SOURCES})
  set(RAM_CODE_OS_SOURCES)
  pico_sdk_ram_code(${target})
endfunction()
