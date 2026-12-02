# SPDX-License-Identifier: Apache-2.0
# The part of the Zephyr compatibility layer (common/compat) that the
# Contiki-NG build uses, on the layer's generic kernel part with this
# directory's primitives for an OS without threads
# (zephyr_kernel_os_impl.h, zephyr_kernel_os.c, priorities_os.h).  include()
# this file from the application's CMakeLists.txt, then call
#
#   contiki_compat(<target>)
#
# It adds the files of common/compat that need no thread of their own, as
# they are, with the include directories and definitions of
# common/compat/port/pico_sdk/compat.cmake (the other builds on the Pico
# SDK):
#
# - the generic kernel part (kernel_generic: k_sem, k_mutex, the sleeps; the
#   start of a thread fails, zephyr_kernel_os_impl.h) and the realtime clock
#   and hwinfo of the builds on the Pico SDK (port/pico_sdk:
#   zephyr_sys_clock.c, zephyr_hwinfo.c);
# - the fatal error exit of the builds on the Pico SDK with the record of
#   the last one (port/pico_sdk/fault.c, log/fault_record.c, on the boundary
#   port/fault.h), with this directory's part of it (fault_os.c: the running
#   process's name and the check of the stack's bottom, fault_os_stack.h);
#   fault.c defines panic(), so the Pico SDK's is left out
#   (PICO_PANIC_FUNCTION empty);
# - the RAM log (log/log_ram.c, log/log_ring.c, on
#   port/pico_sdk/log_ram_os_impl.h: the ring in the Pico SDK's
#   uninitialized RAM, kept across a restart);
# - the shell engine without its sessions (shell_engine: the line editor
#   cli.c, the command table and its execution with "help" and the
#   completion, the word split, the consoles and the getopt state of each
#   session), the command handling of the shell (shell_cmd: zshell.c,
#   subcmd.c), the copies of Zephyr's fnmatch() and getopt, and the Pico
#   SDK's stdio on the consoles (port/pico_sdk: shell_stdio.c; newlib's
#   glue, stdio_wrap.c, with its -Wl,--wrap=...).  The sessions are
#   contiki/lib/shell's;
# - the idle wait's window, the CPU load and the LED's blink
#   (port/pico_sdk/idle.c, on the platform's idle_os.h: the platform's
#   waits call its two halves).
#
# Not added, because each starts or is a thread of its own: zephyr_init.c
# (the system and RTIO work queues), zephyr_work.c, zephyr_rtio_workq.c,
# shell_engine/shell_serial.c and shell_telnet.c (the sessions' threads),
# sensor_shell_stream.c, zephyr_net_mgmt.c, zperf_iperf3.c's server; nor
# port/pico_sdk/irq_stack.c, the interrupt stack's use for "ps", which this
# build does not have: its one stack is Contiki-NG's stack check's, shown
# by "free".
#
# The shared sources are compiled with the prelude of the shared sources
# (port/generic/common_prelude.h), as compat.cmake does, and every one with
# -Wall -Wextra -Werror.
#
# The parts that the other builds on the Pico SDK add with the shared cmake
# functions of common/ (e.g. pico_sdk_kv() of
# common/compat/port/pico_sdk/kv.cmake) are added with those functions, as
# they are:
#
#   contiki_common(<target> <function>)
#
# calls <function>(<target>) and compiles the sources it added with
# -Wall -Wextra -Werror.  The functions find common/ and the prelude in
# PICO_SDK_COMMON_DIR and PICO_SDK_PRELUDE, set here as compat.cmake sets
# them.

get_filename_component(CONTIKI_COMPAT_DIR ${CMAKE_CURRENT_LIST_DIR} ABSOLUTE)
get_filename_component(CONTIKI_COMMON_DIR ${CMAKE_CURRENT_LIST_DIR}/../../../common ABSOLUTE)
set(CONTIKI_COMMON_PRELUDE ${CONTIKI_COMMON_DIR}/compat/port/generic/common_prelude.h)
set(PICO_SDK_COMMON_DIR ${CONTIKI_COMMON_DIR})
set(PICO_SDK_PRELUDE ${CONTIKI_COMMON_PRELUDE})

function(contiki_compat target)
  set(compat ${CONTIKI_COMMON_DIR}/compat)

  # Written without the prelude (compat.cmake compiles them so).
  set(compat_sources
    ${CONTIKI_COMPAT_DIR}/zephyr_kernel_os.c
    ${CONTIKI_COMPAT_DIR}/fault_os.c
    ${compat}/port/pico_sdk/fault.c
    ${compat}/log/fault_record.c
    ${compat}/kernel_generic/zephyr_kernel.c
    ${compat}/kernel_generic/zephyr_mutex.c
    ${compat}/port/pico_sdk/zephyr_sys_clock.c
    ${compat}/port/pico_sdk/zephyr_hwinfo.c
    ${compat}/shell_engine/cli.c
    ${compat}/shell_engine/getopt_state.c
    ${compat}/shell_engine/shell_console.c
    ${compat}/shell_engine/shell_engine.c
    ${compat}/shell_engine/shell_argv.c
    ${compat}/port/pico_sdk/shell_stdio.c
    ${compat}/port/pico_sdk/stdio_wrap.c
    ${compat}/port/pico_sdk/idle.c
  )
  # With the prelude.
  set(compat_prelude_sources
    ${compat}/log/log_ram.c
    ${compat}/log/log_ring.c
    ${compat}/shell_cmd/zshell.c
    ${compat}/shell_cmd/subcmd.c
    ${compat}/subsys/portability/posix/c_lib_ext/fnmatch.c
    ${compat}/lib/utils/getopt/getopt.c
    ${compat}/lib/utils/getopt/getopt_long.c
  )
  target_sources(${target} PRIVATE ${compat_sources} ${compat_prelude_sources})

  # This directory first (the OS's part of the layer), then as compat.cmake
  # has them, without the network's directories, and the RP2040's TIMER
  # (common/chip/rp2040/include: rp2040_timer_us.h).
  target_include_directories(${target} PRIVATE
    ${CONTIKI_COMPAT_DIR}
    ${compat}/port/pico_sdk
    ${compat}/port/generic
    ${compat}/include
    ${compat}/port
    ${compat}/internal
    ${compat}/lib/utils/getopt
    ${CONTIKI_COMMON_DIR}/chip/rp2040/include
  )

  target_compile_definitions(${target} PRIVATE
    Z_SHELL_CMD_ROOT_GLOBAL
    CONFIG_GETOPT_LONG=1
    PICO_STDOUT_MUTEX=0
  )

  # Fatal errors end in fault.c, which defines panic() itself: an empty
  # PICO_PANIC_FUNCTION leaves the SDK's panic() (pico_platform_panic/panic.c)
  # out, and the weak stand-in of custom_panic_function.S gives way to ours.
  target_compile_definitions(${target} PRIVATE
    PICO_PANIC_FUNCTION=
  )

  # stdio_wrap.c
  target_link_options(${target} PRIVATE
    -Wl,--wrap=fputs -Wl,--wrap=fwrite -Wl,--wrap=fputc -Wl,--wrap=putc
    -Wl,--wrap=fprintf -Wl,--wrap=vfprintf -Wl,--wrap=fflush
  )

  set_property(SOURCE ${compat_sources} ${compat_prelude_sources}
    APPEND PROPERTY COMPILE_OPTIONS -Wall -Wextra -Werror
  )
  set_property(SOURCE ${compat_prelude_sources}
    APPEND PROPERTY COMPILE_OPTIONS -include ${CONTIKI_COMMON_PRELUDE}
  )

  target_link_libraries(${target}
    hardware_gpio
    hardware_sync
    hardware_timer
    hardware_watchdog
    pico_time
    pico_unique_id
  )
endfunction()

function(contiki_common target function)
  get_target_property(before ${target} SOURCES)
  cmake_language(CALL ${function} ${target})
  get_target_property(added ${target} SOURCES)
  list(REMOVE_ITEM added ${before})
  set_property(SOURCE ${added} APPEND PROPERTY COMPILE_OPTIONS -Wall -Wextra -Werror)
endfunction()
