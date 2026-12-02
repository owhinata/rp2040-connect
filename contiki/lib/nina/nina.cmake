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
# - the NINA passthrough mode (USB CDC <-> the module's UART for esptool,
#   which contiki/platform/platform.c runs in the place of the kernel on
#   request): the shared core common/drivers/nina/nina_passthrough.c (with
#   the prelude, its part of UART1's interrupt in RAM), its host's side on
#   TinyUSB port/pico_sdk/nina_passthrough_os.c and its module's side
#   port/pico_sdk/nina_passthrough_bus_rp2040.c, as they are, as the other
#   builds on the Pico SDK add them (port/pico_sdk/nina.cmake).
#   nina_passthrough_os.c's tud_cdc_line_state_cb() is compiled as
#   nina_passthrough_os_line_state_cb(): the application's callback
#   (contiki/app/usb-console/src/console.c) calls it;
# - "nina" (shell/nina_shell.c: "version" and "passthrough" as
#   protothreads).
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
  set(passthrough_sources
    ${nina}/nina_passthrough.c
    ${nina}/port/pico_sdk/nina_passthrough_os.c
    ${nina}/port/pico_sdk/nina_passthrough_bus_rp2040.c
  )
  target_sources(${target} PRIVATE ${sources} ${passthrough_sources})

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

  set_property(SOURCE ${sources} ${passthrough_sources}
    APPEND PROPERTY COMPILE_OPTIONS -Wall -Wextra -Werror
  )
  set_property(SOURCE ${nina}/nina_passthrough.c
    APPEND PROPERTY COMPILE_OPTIONS -include ${CONTIKI_COMMON_PRELUDE}
  )
  set_property(SOURCE ${nina}/nina_passthrough.c APPEND PROPERTY COMPILE_DEFINITIONS
    NINA_PASSTHROUGH_ISR_SECTION=".time_critical.nina_passthrough_uart_isr"
  )
  set_property(SOURCE ${nina}/port/pico_sdk/nina_passthrough_os.c APPEND PROPERTY
    COMPILE_DEFINITIONS tud_cdc_line_state_cb=nina_passthrough_os_line_state_cb
  )

  target_link_libraries(${target}
    hardware_dma
    hardware_gpio
    hardware_irq
    hardware_resets
    hardware_spi
    hardware_sync
    hardware_timer
    hardware_uart
    hardware_watchdog
  )
endfunction()
