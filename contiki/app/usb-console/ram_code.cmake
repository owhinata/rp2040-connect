# SPDX-License-Identifier: Apache-2.0
# The code of the Contiki-NG build that runs from RAM instead of the flash,
# placed and checked by the other builds' mechanism on the Pico SDK
# (common/app/port/pico_sdk/ram_code.cmake: why, how, and the check after
# the link).  This build has its own list: common/'s names the objects of
# the Zephyr compatibility layer's kernel, of the sensor and of the sending,
# which this build does not build (or not yet), and the check stops the
# build for a listed object that is not linked.
#
# The list is the part of common/'s list this build has, and this build's
# equivalent of the layer's kernel on the same path: the interrupt
# executors, the timers of the TIMER's microseconds, the queued lock, and
# the Pico SDK's parts they call each time (the pend of an executor's
# interrupt, the TIMER's alarm and its handler).  CMakeLists.txt include()s
# this file and calls contiki_ram_code(<target>) after the sources are
# added.

include(${CMAKE_CURRENT_LIST_DIR}/../../../common/app/port/pico_sdk/ram_code.cmake)

set(CONTIKI_RAM_CODE_SOURCES
  # The levels above the main loop (contiki/platform, contiki/lib), and the
  # Pico SDK's irq_set_pending(), time_us_64(), the alarms.
  contiki/platform/executor.c
  contiki/platform/wtimer.c
  contiki/lib/fair-mutex/fair_mutex.c
  ${PICO_SDK_PATH}/src/rp2_common/hardware_irq/irq.c
  ${PICO_SDK_PATH}/src/rp2_common/hardware_timer/timer.c

  # I2C0 with its DMA reads, as in common/'s list.
  common/drivers/i2c_dw/i2c_dw.c
  common/drivers/i2c_dw/port/pico_sdk/i2c_dw_dma_os_rp2040.c
  ${PICO_SDK_PATH}/src/rp2_common/hardware_dma/dma.c
)

function(contiki_ram_code target)
  set(RAM_CODE_SOURCES ${CONTIKI_RAM_CODE_SOURCES})
  set(RAM_CODE_OS_SOURCES)
  pico_sdk_ram_code(${target})
endfunction()
