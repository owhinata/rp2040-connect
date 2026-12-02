# SPDX-License-Identifier: Apache-2.0
# Contiki-NG on the RP2040 with the Pico SDK: the kernel's sources, as
# Contiki-NG's make would build them for this platform, and the platform
# (this directory).  include() this file from the application's
# CMakeLists.txt after pico_sdk_init(), then call
#
#   contiki_ng(<target> <application directory>)
#
# The application directory holds project-conf.h (PROJECT_CONF_PATH, as
# the upstream make sets it when the application has one) and its sources
# define AUTOSTART_PROCESSES().
#
# Contiki-NG's own main() runs the start and the main loop
# (os/contiki-main.c); the platform gives it the three stages of the start
# and the idle wait (platform.c), the two interrupt executors and the
# wakers (executor.c, irq-priorities.h), their timers on a TIMER alarm
# (wtimer.c), the clock (clock.c), the real-time timer
# (rtimer-arch.c), the master interrupt switch (int-master.c) and the
# watchdog's functions (watchdog.c), with the configuration contiki-conf.h.
#
# The network is off, as the upstream make's MAKE_NET=MAKE_NET_NULLNET and
# MAKE_MAC=MAKE_MAC_NULLMAC do (Makefile.include, "Configure MAC layer" and
# "Configure Network layer") with the routing they default to
# (MAKE_ROUTING_NULLROUTING, "Configure Routing protocol"): their
# definitions and module directories are listed below, with Contiki-NG's
# null radio (os/dev/nullradio.c, NETSTACK_RADIO's default).  The upstream
# make compiles every .c file of its module directories and leaves out
# what is not linked; here only the files that contiki-main.c and the
# kernel need are listed (the rest would not be linked): the files of the
# directories os/, os/sys, os/lib, os/dev and os/net (Makefile.include's
# MODULES of the kernel) that the start, the processes and the timers use,
# and the null network, MAC and routing.  What contiki-main.c starts
# besides is turned off by Contiki-NG's configuration (contiki-conf.h,
# project-conf.h): the packet queue (QUEUEBUF_CONF_ENABLED), the stack
# check's periodic process (STACK_CHECK_CONF_PERIODIC_CHECKS), the energy
# estimation and
# the ECC (off by default), the shell, CoAP, SNMP, Orchestra and the RPL
# border router (their BUILD_WITH_* come from module-macros.h of modules
# that are not built), and its log (LOG_CONF_LEVEL_MAIN; Contiki-NG's
# log.c is then not needed).
#
# Contiki-NG is fetched by ../contiki-ng.cmake.  Its files are compiled
# with the application's warnings, -Wall -Wextra -Werror, except the
# warnings that they give: -Wunused-parameter (unused arguments of the null
# MAC, radio and routing, rtimer_set()'s duration, and the inline stand-ins
# of sys/energest.h that contiki-main.c reads).

include(${CMAKE_CURRENT_LIST_DIR}/../contiki-ng.cmake)

set(CONTIKI_NG_PLATFORM_DIR ${CMAKE_CURRENT_LIST_DIR})

function(contiki_ng target app_dir)
  set(os ${CONTIKI_NG_DIR}/os)

  # The kernel: the start and the main loop, the processes, the timers
  # (event, callback, real-time, plain and seconds), the autostart list, the
  # node ID, the mutexes and atomic operations on the platform's critical
  # sections, the stack check, and the lists and the random numbers they
  # use.
  set(kernel_sources
    ${os}/contiki-main.c
    ${os}/sys/process.c
    ${os}/sys/etimer.c
    ${os}/sys/ctimer.c
    ${os}/sys/rtimer.c
    ${os}/sys/timer.c
    ${os}/sys/stimer.c
    ${os}/sys/autostart.c
    ${os}/sys/node-id.c
    ${os}/sys/mutex.c
    ${os}/sys/atomic.c
    ${os}/sys/stack-check.c
    ${os}/lib/list.c
    ${os}/lib/random.c
    ${os}/lib/sfc32-prng.c
  )
  # The network's part that the null drivers use (the link-layer address,
  # the packet buffer), the null network (MAKE_NET_NULLNET:
  # $(CONTIKI_NG_NET_DIR)/nullnet), the null MAC (MAKE_MAC_NULLMAC:
  # $(CONTIKI_NG_MAC_DIR)/nullmac), the null routing
  # (MAKE_ROUTING_NULLROUTING: $(CONTIKI_NG_ROUTING_DIR)/nullrouting) and
  # the null radio.
  set(net_sources
    ${os}/net/linkaddr.c
    ${os}/net/packetbuf.c
    ${os}/net/nullnet/nullnet.c
    ${os}/net/mac/nullmac/nullmac.c
    ${os}/net/routing/nullrouting/nullrouting.c
    ${os}/dev/nullradio.c
  )
  set(platform_sources
    ${CONTIKI_NG_PLATFORM_DIR}/platform.c
    ${CONTIKI_NG_PLATFORM_DIR}/executor.c
    ${CONTIKI_NG_PLATFORM_DIR}/wtimer.c
    ${CONTIKI_NG_PLATFORM_DIR}/clock.c
    ${CONTIKI_NG_PLATFORM_DIR}/rtimer-arch.c
    ${CONTIKI_NG_PLATFORM_DIR}/int-master.c
    ${CONTIKI_NG_PLATFORM_DIR}/watchdog.c
  )
  target_sources(${target} PRIVATE ${kernel_sources} ${net_sources} ${platform_sources})

  # Makefile.include: CONTIKI, CONTIKI_TARGET_<TARGET> and
  # CONTIKI_TARGET_STRING for the target "rp2040"; PROJECT_CONF_PATH;
  # MAKE_NET_NULLNET's NETSTACK_CONF_WITH_NULLNET, MAKE_MAC_NULLMAC's
  # MAC_CONF_WITH_NULLMAC and MAKE_ROUTING_NULLROUTING's
  # ROUTING_CONF_NULLROUTING.
  target_compile_definitions(${target} PRIVATE
    CONTIKI=1
    CONTIKI_TARGET_RP2040=1
    CONTIKI_TARGET_STRING="rp2040"
    PROJECT_CONF_PATH="project-conf.h"
    NETSTACK_CONF_WITH_NULLNET=1
    MAC_CONF_WITH_NULLMAC=1
    ROUTING_CONF_NULLROUTING=1
  )

  # The platform's and the application's directories (contiki-conf.h,
  # rtimer-arch.h, project-conf.h), os/ and Contiki-NG's root.  The
  # upstream make also gives -I for each module directory (SOURCEDIRS),
  # which the files built here do not need: their includes name the
  # directory under os/ ("sys/etimer.h", "net/netstack.h").  The directories
  # apply to every source of the target, the Pico SDK's too, and os/lib
  # would put Contiki-NG's lib/assert.h in the place of the C library's
  # <assert.h>, which the Pico SDK's headers read (pico/assert.h).
  target_include_directories(${target} PRIVATE
    ${CONTIKI_NG_PLATFORM_DIR}
    ${app_dir}
    ${os}
    ${CONTIKI_NG_DIR}
  )

  # NEEDS_CONTIKI_VERSION_FILES of Makefile.include: contiki-main.c gets
  # CONTIKI_VERSION_STRING.
  set_property(SOURCE ${os}/contiki-main.c APPEND PROPERTY COMPILE_DEFINITIONS
    CONTIKI_VERSION_STRING="${CONTIKI_NG_VERSION_STRING}"
  )

  set_property(SOURCE ${kernel_sources} ${net_sources} ${platform_sources}
    APPEND PROPERTY COMPILE_OPTIONS -Wall -Wextra -Werror
  )
  set_property(SOURCE
    ${os}/contiki-main.c
    ${os}/sys/rtimer.c
    ${os}/net/mac/nullmac/nullmac.c
    ${os}/net/routing/nullrouting/nullrouting.c
    ${os}/dev/nullradio.c
    APPEND PROPERTY COMPILE_OPTIONS -Wno-unused-parameter
  )

  # The stack check's bounds (os/sys/stack-check.c), from the Pico SDK's
  # linker script: the one stack, crt0's .stack, from __StackBottom up to
  # __StackTop (the application sets its size and place).  Contiki-NG fills
  # it with a pattern at the start (contiki-main.c: stack_check_init()) and
  # finds the deepest byte used (stack_check_get_usage()).
  target_link_options(${target} PRIVATE
    -Wl,--defsym=_stack=__StackBottom
    -Wl,--defsym=_stack_origin=__StackTop
  )

  # Every interrupt at the devices' level from the Pico SDK's start; the
  # platform puts the executors and stdio_usb's worker below
  # (irq-priorities.h), stdio_usb's worker on a fixed interrupt.
  target_compile_definitions(${target} PRIVATE
    PICO_DEFAULT_IRQ_PRIORITY=0x00
    PICO_STDIO_USB_LOW_PRIORITY_IRQ=31
  )

  target_link_libraries(${target}
    hardware_irq
    hardware_sync
    hardware_timer
    pico_stdlib
  )
endfunction()
