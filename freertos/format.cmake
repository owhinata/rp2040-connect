# SPDX-License-Identifier: MIT
# The C sources the FreeRTOS build formats with clang-format and
# freertos/.clang-format (the Zephyr project's style), with
# pico_sdk_format() of common/app/port/pico_sdk/pico_sdk_format.cmake,
# which describes the two ways to use this file:
#
#   cmake --build --preset usb-console --target format-check   (in freertos/)
#   cmake --build --preset usb-console --target format
#   cmake [-DFORMAT=check|list] -P freertos/format.cmake       (no build needed)
#
# Besides its own sources, this list covers the shared sources that the
# FreeRTOS build compiles and no other build formats: the parts shared by
# the builds on the Pico SDK, the ones for an OS without its own, and the
# compatibility layer's parts that every OS but Zephyr compiles.
#
# Left out: FreeRTOSConfig.h (of the application and of the host test),
# which keeps the layout of a table of settings; the reduced copies of
# Zephyr's files in the layer's network part (common/compat/net_offload:
# lib, subsys, include/zephyr/sys/fdtable.h,
# include/zephyr/net/socket_offload.h), which keep Zephyr's text; and the
# NuttX parts (port/nuttx) under these directories, in NuttX's style.

include(${CMAKE_CURRENT_LIST_DIR}/../common/app/port/pico_sdk/pico_sdk_format.cmake)

pico_sdk_format(
  SOURCES
    # The FreeRTOS build's own: application, port, host tests.
    freertos/app
    freertos/port
    freertos/tests
    # FreeRTOS's part of the layer, the shared drivers' FreeRTOS bindings,
    # the services' and the shell commands' FreeRTOS parts.
    common/*/port/freertos
    common/drivers/*/port/freertos
    common/services/*/port/freertos
    common/shell/*/port/freertos
    # The parts shared by the builds on the Pico SDK.
    common/*/port/pico_sdk
    common/drivers/*/port/pico_sdk
    common/services/*/port/pico_sdk
    common/shell/*/port/pico_sdk
    # The parts for an OS without its own.
    common/*/port/generic
    common/services/*/port/generic
    common/shell/*/port/generic
    # The layer's network part and the POSIX network headers.
    common/compat/net_offload
    common/compat/libc_net
    # The host test of the layer's kernel, and the OS part of the host
    # check of the kernel part below.
    common/tests/zephyr_kernel
    common/tests/kernel_generic_host
    # The shell for an OS without one, and the kernel part for an OS that
    # offers only basic primitives, with their headers in
    # common/compat/include, internal and port (with those of the OS's
    # foundation on the Pico SDK: fault.h, idle.h, irq_stack.h,
    # idle_blink.h).
    common/compat/shell_engine
    common/compat/kernel_generic
    common/compat/include/zephyr_compat_os.h
    common/compat/include/tick_catchup.h
    common/compat/include/zephyr_heap.h
    common/compat/include/idle.h
    common/compat/include/irq_stack.h
    common/compat/include/shell_console.h
    common/compat/include/shell_engine.h
    common/compat/include/shell_serial.h
    common/compat/include/shell_telnet.h
    common/compat/internal/zephyr_os_internal.h
    common/compat/internal/cli.h
    common/compat/internal/shell_argv.h
    common/compat/internal/idle_blink.h
    common/compat/port/zephyr_kernel_os.h
    common/compat/port/shell_serial_os.h
    common/compat/port/fault.h
    # The boundary of the kernel commands of the Pico SDK.
    common/shell/kernel/port/kernel_shell_pico_sdk_os.h
    # The layer's shared parts that every OS but Zephyr compiles: k_heap,
    # devices, GPIO, init levels, memory blocks, network and Wi-Fi
    # management, RTIO and its work queue, work queues, the RAM log, the
    # command handling, and their headers (the reduced Zephyr headers among
    # them).
    common/compat/zephyr_heap.c
    common/compat/zephyr_device.c
    common/compat/zephyr_gpio.c
    common/compat/zephyr_init.c
    common/compat/zephyr_mem_blocks.c
    common/compat/zephyr_net_mgmt.c
    common/compat/zephyr_rtio.c
    common/compat/zephyr_rtio_workq.c
    common/compat/zephyr_wifi_mgmt.c
    common/compat/zephyr_work.c
    common/compat/log
    common/compat/shell_cmd
    common/compat/include/flash_kv.h
    common/compat/include/zephyr/drivers/flash.h
    common/compat/include/zephyr/drivers/sensor.h
    common/compat/include/zephyr/net/mqtt.h
    common/compat/include/zephyr/rtio/rtio.h
    common/compat/include/zephyr/shell/shell.h
    common/compat/include/zephyr/sys/atomic.h
    common/compat/include/zephyr/sys/mpsc_lockfree.h
    common/compat/include/zephyr/sys/util.h
    common/compat/port/cpu_load.h
    # The RP2040's code that no OS owns (all three builds compile it).
    common/chip
  EXCLUDE
    /FreeRTOSConfig\\.h$
    /port/nuttx/
    ^common/compat/net_offload/lib/
    ^common/compat/net_offload/subsys/
    ^common/compat/net_offload/include/zephyr/sys/fdtable\\.h$
    ^common/compat/net_offload/include/zephyr/net/socket_offload\\.h$
)
