# SPDX-License-Identifier: Apache-2.0
# I2C0 of the Contiki-NG build with its DMA reads (include/i2c_dw_contiki.h)
# and the commands "i2c" and "i2c_dma".  include() this file from the
# application's CMakeLists.txt, then call
#
#   contiki_i2c_dw(<target>)
#
# after contiki_compat() and contiki_shell() (contiki/lib/compat/
# compat.cmake, contiki/lib/shell/shell.cmake).  It adds:
#
# - the shared core of the controller as it is
#   (common/drivers/i2c_dw/i2c_dw.c, with the prelude of the shared
#   sources, as common/drivers/i2c_dw/port/pico_sdk/i2c_dw.cmake compiles
#   it), on this directory's boundary: i2c_dw_os_impl.h, read first, and
#   i2c_dw_instance.h, read at its end (the waits as protothreads).  The
#   core's static functions that wait in the other builds
#   (i2c_dw_rp2040_dma_read(), _stop()) are not called here:
#   -Wno-unused-function for it;
# - the DMA reads' channels of the other builds on the Pico SDK, as it is
#   (common/drivers/i2c_dw/port/pico_sdk/i2c_dw_dma_os_rp2040.c);
# - I2C0's reset and pins (i2c_dw_board.c);
# - the queued lock (contiki/lib/fair-mutex);
# - "i2c" (shell/i2c_shell.c: the commands of common/shell/i2c/i2c_shell.c
#   with the transfers as protothreads) and "i2c_dma" (common/shell/
#   i2c_dma/i2c_dma_shell.c, with
#   common/shell/i2c_dma/port/pico_sdk/i2c_dma_shell.cmake's
#   pico_sdk_i2c_dma_shell(), as it is).
#
# The application calls i2c_dw_i2c0_initialize() once at the start.  Every
# source is compiled with -Wall -Wextra -Werror.

get_filename_component(CONTIKI_I2C_DW_DIR ${CMAKE_CURRENT_LIST_DIR} ABSOLUTE)
get_filename_component(CONTIKI_FAIR_MUTEX_DIR ${CMAKE_CURRENT_LIST_DIR}/../fair-mutex ABSOLUTE)

include(${CONTIKI_COMMON_DIR}/shell/i2c_dma/port/pico_sdk/i2c_dma_shell.cmake)

function(contiki_i2c_dw target)
  set(dw ${CONTIKI_COMMON_DIR}/drivers/i2c_dw)
  set(core_source ${dw}/i2c_dw.c)
  set(sources
    ${dw}/port/pico_sdk/i2c_dw_dma_os_rp2040.c
    ${CONTIKI_I2C_DW_DIR}/i2c_dw_board.c
    ${CONTIKI_I2C_DW_DIR}/shell/i2c_shell.c
    ${CONTIKI_FAIR_MUTEX_DIR}/fair_mutex.c
  )
  target_sources(${target} PRIVATE ${core_source} ${sources})

  # This directory before the core's: its i2c_dw_os_impl.h and
  # i2c_dw_instance.h; the core's include/ (i2c_dw_rp2040_dma.h, which
  # <zephyr/drivers/i2c/i2c_dw_rp2040_dma.h> of common/compat includes),
  # internal/ and port/ (the two boundaries).
  target_include_directories(${target} PRIVATE
    ${CONTIKI_I2C_DW_DIR}
    ${CONTIKI_I2C_DW_DIR}/include
    ${CONTIKI_FAIR_MUTEX_DIR}
    ${dw}/include
    ${dw}/internal
    ${dw}/port
  )

  set_property(SOURCE ${core_source} ${sources}
    APPEND PROPERTY COMPILE_OPTIONS -Wall -Wextra -Werror
  )
  set_property(SOURCE ${core_source}
    APPEND PROPERTY COMPILE_OPTIONS -include ${CONTIKI_COMMON_PRELUDE} -Wno-unused-function
  )

  contiki_common(${target} pico_sdk_i2c_dma_shell)

  target_link_libraries(${target}
    hardware_dma
    hardware_gpio
    hardware_irq
    hardware_resets
    hardware_sync
  )
endfunction()
