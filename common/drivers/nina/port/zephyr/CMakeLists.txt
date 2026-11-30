# SPDX-License-Identifier: MIT
# The NINA-W102 driver on Zephyr (CONFIG_WIFI_NINA_LOCAL, Kconfig of this directory): a Zephyr
# module (zephyr/module.yml, which the application lists in ZEPHYR_EXTRA_MODULES) built as a
# library of its own from the shared core of common/drivers/nina (the Wi-Fi operations
# nina_wifi.c, the socket table and commands nina_sock.c, the resolver nina_dns.c; in internal/
# the SPI link nina_proto.c and the socket loops' waits nina_wait.c) and this binding (the Wi-Fi
# management and network interface nina_net.c, the kernel services of port/nina_os.h nina_os.c:
# locks, requests, sleeps, clock, the READY and IRQ interrupts, the socket offload
# nina_socket.c, and spi1 and the module's lines from the devicetree nina_bus.c), with the
# "nina" command common/shell/nina_shell.c (CONFIG_SHELL).  Its include paths: the driver's
# include/, internal/ and port/, and common/chip/rp2040/include (rp2040_watchdog_reboot.h).  The
# core's POSIX socket names come from posix/ here, on the include path of the socket sources
# only.  The devicetree binding is dts/bindings here (dts_root of zephyr/module.yml).
#
# The NINA passthrough mode for esptool (CONFIG_NINA_PASSTHROUGH): the driver's core
# common/drivers/nina/nina_passthrough.c, its host's side on Zephyr's USB device stack
# (nina_passthrough_os.c) and its module's side on the Pico SDK's registers of hal_rpi_pico
# (nina_passthrough_bus_rp2040.c).  The application's main() runs it on request, and
# "nina passthrough" is an entry of nina_shell.c's set.  While the mode is active
# nina_passthrough_active() keeps nina_bus.c from the module's lines.
if(NOT CONFIG_WIFI_NINA_LOCAL)
  return()
endif()

set(nina_dir ${CMAKE_CURRENT_LIST_DIR}/../..)
cmake_path(NORMAL_PATH nina_dir)
set(nina_common_dir ${nina_dir}/../..)
cmake_path(NORMAL_PATH nina_common_dir)

zephyr_library_named(wifi_nina_local)
zephyr_library_sources(${nina_dir}/internal/nina_proto.c nina_bus.c nina_os.c
  ${nina_dir}/nina_wifi.c nina_net.c ${nina_dir}/nina_sock.c nina_socket.c ${nina_dir}/nina_dns.c
  ${nina_dir}/internal/nina_wait.c)
zephyr_library_sources_ifdef(CONFIG_SHELL ${nina_common_dir}/shell/nina_shell.c)
zephyr_library_sources_ifdef(CONFIG_NINA_PASSTHROUGH ${nina_dir}/nina_passthrough.c
  nina_passthrough_os.c nina_passthrough_bus_rp2040.c)
zephyr_library_include_directories(${nina_dir}/include ${nina_dir}/internal ${nina_dir}/port
  ${nina_common_dir}/chip/rp2040/include)

set(nina_socket_sources ${nina_dir}/nina_sock.c nina_socket.c ${nina_dir}/nina_dns.c)
set_property(SOURCE ${nina_socket_sources} nina_net.c APPEND PROPERTY INCLUDE_DIRECTORIES
  ${CMAKE_CURRENT_LIST_DIR}/posix)
# The resolver registered as the offload's, its results on nina_socket.c's heap (nina_os.h).
set_property(SOURCE ${nina_socket_sources} APPEND PROPERTY COMPILE_DEFINITIONS NINA_OS_DNS_OFFLOAD)
