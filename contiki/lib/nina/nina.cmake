# SPDX-License-Identifier: Apache-2.0
# The NINA-W102 driver of the Contiki-NG build: the shared core's waiting
# functions as protothreads (include/nina_contiki.h).  include() this file
# from the application's CMakeLists.txt, then call
#
#   contiki_nina(<target>)
#
# It adds:
#
# - the protocol, the waits of the socket loops, the Wi-Fi operations and
#   task (nina_proto_pt.c, nina_wait_pt.c, nina_wifi_pt.c: line-by-line
#   copies of common/drivers/nina's internal/nina_proto.c,
#   internal/nina_wait.c and nina_wifi.c with their waits as
#   protothreads) and the socket and resolver commands (nina_cmd.c), on
#   the shared core's headers as they are (include/, internal/, port/);
# - the kernel services of the driver (nina_os_contiki.c, on the
#   platform's level timers and wakers);
# - the queued lock (contiki/lib/fair-mutex);
# - the board's side of nina_bus_contiki.h: SPI1 and the four lines
#   (common/drivers/nina/port/pico_sdk/nina_bus_rp2040.c, as it is), the
#   long transfers by DMA and the edge interrupts of READY and the IRQ line
#   (nina_bus_board.c);
# - "nina" (shell/nina_shell.c: "version" as a protothread).
#
# Every source is compiled with -Wall -Wextra -Werror.

get_filename_component(CONTIKI_NINA_DIR ${CMAKE_CURRENT_LIST_DIR} ABSOLUTE)
get_filename_component(CONTIKI_FAIR_MUTEX_DIR ${CMAKE_CURRENT_LIST_DIR}/../fair-mutex ABSOLUTE)

function(contiki_nina target)
  set(nina ${CONTIKI_COMMON_DIR}/drivers/nina)
  set(sources
    ${CONTIKI_NINA_DIR}/nina_proto_pt.c
    ${CONTIKI_NINA_DIR}/nina_wait_pt.c
    ${CONTIKI_NINA_DIR}/nina_wifi_pt.c
    ${CONTIKI_NINA_DIR}/nina_cmd.c
    ${CONTIKI_NINA_DIR}/nina_os_contiki.c
    ${CONTIKI_NINA_DIR}/nina_bus_board.c
    ${CONTIKI_NINA_DIR}/shell/nina_shell.c
    ${nina}/port/pico_sdk/nina_bus_rp2040.c
    ${CONTIKI_FAIR_MUTEX_DIR}/fair_mutex.c
  )
  target_sources(${target} PRIVATE ${sources})

  # This directory (nina_os_contiki.h, nina_bus_contiki.h) and its
  # include/; the core's include/, internal/ and port/ (nina_proto.h,
  # nina_wait.h, nina_wifi.h, nina_sock.h, nina_bus.h) and port/pico_sdk/
  # (nina_board_rp2040.h, nina_bus_dma_rp2040.h); the POSIX names that
  # nina_sock.h uses (common/compat/libc_net).
  target_include_directories(${target} PRIVATE
    ${CONTIKI_NINA_DIR}
    ${CONTIKI_NINA_DIR}/include
    ${CONTIKI_FAIR_MUTEX_DIR}
    ${nina}/include
    ${nina}/internal
    ${nina}/port
    ${nina}/port/pico_sdk
    ${CONTIKI_COMMON_DIR}/compat/libc_net/include
  )

  set_property(SOURCE ${sources}
    APPEND PROPERTY COMPILE_OPTIONS -Wall -Wextra -Werror
  )

  target_link_libraries(${target}
    hardware_dma
    hardware_gpio
    hardware_irq
    hardware_resets
    hardware_spi
    hardware_sync
    hardware_timer
  )
endfunction()
