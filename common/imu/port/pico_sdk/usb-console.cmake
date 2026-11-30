# SPDX-License-Identifier: MIT
# The USB console on the Pico SDK for the Arduino Nano RP2040 Connect: what
# the builds on the Pico SDK share of the application's build.  The OS's
# CMakeLists.txt (freertos/ or threadx/app/usb-console) sets, after
# pico_sdk_init():
#
#   COMMON_DIR                 common/ at the root of the repository
#   PICO_SDK_OS                the OS's part of the layer and the drivers'
#                              bindings (common/compat/port/pico_sdk/compat.cmake)
#   PICO_SDK_OS_APP_DIRS       the OS's application directories, put first on
#                              the include path (FreeRTOSConfig.h on
#                              FreeRTOS, the OS's parts of the
#                              application's boundaries: idle_os.h)
#   PICO_SDK_USB_PRODUCT       the USB product string, the name under
#                              /dev/serial/by-id ("FreeRTOS USB Console",
#                              "ThreadX USB Console"),
#                              at most 31 characters
#   RAM_CODE_OS_SOURCES        the OS's sources whose code runs from RAM
#                              (ram_code.cmake)
#
# then include()s this file, adds the executable with its own sources
# (add_executable(): main(), which calls the shared start of
# usb_console.h, and the OS's parts of the application's boundaries:
# commands_os.c, fault_os.c, ...), adds the kernel to it (the OS port's
# cmake file: <os>/port) and calls
#
#   pico_sdk_usb_console(<target>)
#
# which adds the application's part shared by the builds on the Pico SDK
# (this directory, PICO_SDK_APP_DIR: the start's shared steps
# usb_console.c, the commands' table commands.c, the fatal errors fault.c,
# the idle pass idle.c, the interrupt stack irq_stack.c) with the
# application's start shared by the four builds (common/imu/app_main.h:
# app_main.c, app_init.c), the layer and its shell, the settings on the
# key-value area, Wi-Fi, Telnet and zperf
# (common/compat/port/pico_sdk/*.cmake), the services (common/services/
# <service>/port/pico_sdk/*.cmake: the key-value store, the IMU acquisition
# service, the time synchronization, the Wi-Fi profile), the drivers
# (common/drivers/<driver>/port/pico_sdk/<driver>.cmake: the NINA, I2C0 and
# the option I2C1, the LSM6DSOX), the shell commands
# (common/shell/<command>/port/pico_sdk/*.cmake), the code that runs from
# RAM (ram_code.cmake), the start-up thread's stack in SCRATCH_X
# (ld/section_extra_post_scratch.incl), the include directories, the
# options of the SDK and the outputs (.uf2, .bin, .hex, .dis, .map).

get_filename_component(PICO_SDK_APP_DIR ${CMAKE_CURRENT_LIST_DIR} ABSOLUTE)

include(${COMMON_DIR}/compat/port/pico_sdk/compat.cmake)
# The settings on the last 8 KiB of the flash, which the linker script keeps
# the image out of (kv.cmake there), and the key-value store on them
# (common/services/kv/port/pico_sdk/kv_store.cmake).
include(${COMMON_DIR}/compat/port/pico_sdk/kv.cmake)
include(${COMMON_DIR}/services/kv/port/pico_sdk/kv_store.cmake)
# The SPI link to the NINA-W102 module
# (common/drivers/nina/port/pico_sdk/nina.cmake).
include(${COMMON_DIR}/drivers/nina/port/pico_sdk/nina.cmake)
# I2C0 with its DMA reads (the device i2c0 of the compatibility layer) and
# I2C1 as an option (the device i2c1)
# (common/drivers/i2c_dw/port/pico_sdk/i2c_dw.cmake).
include(${COMMON_DIR}/drivers/i2c_dw/port/pico_sdk/i2c_dw.cmake)
# The LSM6DSOX with its FIFO stream, on i2c0 and the layer's gpio0 and RTIO
# (common/drivers/lsm6dso/port/pico_sdk/lsm6dso.cmake).
include(${COMMON_DIR}/drivers/lsm6dso/port/pico_sdk/lsm6dso.cmake)
# The IMU acquisition service with its MQTT transport
# (common/services/imu/port/pico_sdk/imu.cmake).
include(${COMMON_DIR}/services/imu/port/pico_sdk/imu.cmake)
# The time synchronization with an NTP server
# (common/services/time_sync/port/pico_sdk/time_sync.cmake).
include(${COMMON_DIR}/services/time_sync/port/pico_sdk/time_sync.cmake)
# Wi-Fi: the NINA's network interface, the net_mgmt events, the stored
# credentials and the "wifi" command (common/compat/port/pico_sdk/wifi.cmake),
# and the Wi-Fi profile with the automatic reconnection
# (common/services/wifi_profile/port/pico_sdk/wifi_profile.cmake).
include(${COMMON_DIR}/compat/port/pico_sdk/wifi.cmake)
include(${COMMON_DIR}/services/wifi_profile/port/pico_sdk/wifi_profile.cmake)
# The Telnet shell on TCP port 23 (common/compat/port/pico_sdk/telnet.cmake).
include(${COMMON_DIR}/compat/port/pico_sdk/telnet.cmake)
# The "zperf" command: TCP tests against iperf3
# (common/compat/port/pico_sdk/zperf.cmake).
include(${COMMON_DIR}/compat/port/pico_sdk/zperf.cmake)
# The shell commands, each in its directory of common/shell with its build
# rules in port/pico_sdk: "dmesg", the RAM log; the generic commands "id",
# "uptime", "date", "sleep", "devmem", "fault", "reboot" and "bootsel"
# (kernel); "nina"; "i2c_dma"; "ifconfig" (net); "sensor", the Zephyr
# build's sensor shell with its processing thread; "i2c", the Zephyr
# build's I2C shell; "kv", the key-value store's; "imu", the IMU service's;
# "ntp", the time synchronization's.
include(${COMMON_DIR}/shell/dmesg/port/pico_sdk/dmesg_shell.cmake)
include(${COMMON_DIR}/shell/imu/port/pico_sdk/imu_shell.cmake)
include(${COMMON_DIR}/shell/kernel/port/pico_sdk/kernel_shell.cmake)
include(${COMMON_DIR}/shell/kv/port/pico_sdk/kv_shell.cmake)
include(${COMMON_DIR}/shell/nina/port/pico_sdk/nina_shell.cmake)
include(${COMMON_DIR}/shell/ntp/port/pico_sdk/ntp_shell.cmake)
include(${COMMON_DIR}/shell/i2c_dma/port/pico_sdk/i2c_dma_shell.cmake)
include(${COMMON_DIR}/shell/net/port/pico_sdk/ifconfig_shell.cmake)
include(${COMMON_DIR}/shell/sensor/port/pico_sdk/sensor_shell.cmake)
include(${COMMON_DIR}/shell/i2c/port/pico_sdk/i2c_shell.cmake)

# The code of the sensor's and the send's paths, which runs from RAM: the
# flash's XIP cache is too small for it (ram_code.cmake).
include(${CMAKE_CURRENT_LIST_DIR}/ram_code.cmake)

# I2C1 (the device i2c1 on GPIO18/D6 and GPIO19/D7,
# common/drivers/i2c_dw/port/pico_sdk/i2c_dw.cmake): off by default (the build's build.sh
# -DI2C_DW_I2C1=ON).  I2C0 has no option: the LSM6DSOX is on it.
option(I2C_DW_I2C1 "Build the I2C1 controller (device i2c1)" OFF)

function(pico_sdk_usb_console target)
  set(i2c_dw_options)
  if(I2C_DW_I2C1)
    list(APPEND i2c_dw_options I2C1)
  endif()

  # The application's part shared by the builds on the Pico SDK and its
  # start shared by the four builds, after the OS's own sources.
  set(app_common_sources
    ${COMMON_DIR}/imu/app_main.c
    ${COMMON_DIR}/imu/app_init.c
  )
  target_sources(${target} PRIVATE
    ${PICO_SDK_APP_DIR}/usb_console.c
    ${app_common_sources}
    ${PICO_SDK_APP_DIR}/commands.c
    ${PICO_SDK_APP_DIR}/fault.c
    ${PICO_SDK_APP_DIR}/idle.c
    ${PICO_SDK_APP_DIR}/irq_stack.c
  )

  # Each command right after the part it operates.
  pico_sdk_zephyr_compat(${target})
  pico_sdk_dmesg_shell(${target})
  pico_sdk_kernel_shell(${target})
  pico_sdk_kv(${target})
  pico_sdk_kv_store(${target})
  pico_sdk_kv_shell(${target})
  pico_sdk_nina(${target})
  pico_sdk_nina_shell(${target})
  pico_sdk_i2c_dw(${target} ${i2c_dw_options})
  pico_sdk_i2c_dma_shell(${target})
  pico_sdk_lsm6dso(${target})
  pico_sdk_imu(${target})
  pico_sdk_imu_shell(${target})
  pico_sdk_time_sync(${target})
  pico_sdk_ntp_shell(${target})
  pico_sdk_wifi(${target})
  pico_sdk_wifi_profile(${target})
  pico_sdk_ifconfig_shell(${target})
  pico_sdk_telnet(${target})
  pico_sdk_zperf(${target})
  pico_sdk_sensor_shell(${target})
  pico_sdk_i2c_shell(${target})
  pico_sdk_ram_code(${target})

  # The stack of the start-up thread "main" in SCRATCH_X, which only core 1's
  # stack would use (ld/section_extra_post_scratch.incl, the OS's main.c).
  pico_add_linker_script_override_path(${target} ${PICO_SDK_APP_DIR}/ld
    FILES section_extra_post_scratch.incl
  )

  # The OS's directories (PICO_SDK_OS_APP_DIRS); this directory (app.h,
  # fault.h, usb_console.h, commands_os.h, which the OS's sources include
  # too); the application's start (common/imu: app_main.h);
  # priorities.h and fault_record.h (common/compat/include), cpu_load.h
  # (common/compat/port); the RP2040's code that no OS owns
  # (common/chip/rp2040/include: rp2040_timer_us.h; rp2040_flash_kv.h of
  # the key-value area's flash, common/compat/port/pico_sdk/kv.cmake, which
  # adds the boundary's directory common/chip/rp2040/port).
  target_include_directories(${target} PRIVATE
    ${PICO_SDK_OS_APP_DIRS}
    ${PICO_SDK_APP_DIR}
    ${COMMON_DIR}/imu
    ${COMMON_DIR}/compat/include
    ${COMMON_DIR}/compat/port
    ${COMMON_DIR}/chip/rp2040/include
  )

  target_compile_options(${target} PRIVATE -Wall -Wextra)
  set_source_files_properties(${app_common_sources} PROPERTIES
    COMPILE_OPTIONS "-include;${PICO_SDK_PRELUDE}"
  )

  # The name under /dev/serial/by-id (the build's flash.sh looks for it).
  # The Pico SDK cuts USB strings to USBD_DESC_STR_MAX - 1 characters (19 by
  # default).
  target_compile_definitions(${target} PRIVATE
    USBD_PRODUCT="${PICO_SDK_USB_PRODUCT}"
    USBD_DESC_STR_MAX=32
  )

  # Fatal errors end in fault.c, which defines panic() itself: an empty
  # PICO_PANIC_FUNCTION leaves the SDK's panic() (pico_platform_panic/panic.c)
  # out, and the weak stand-in of custom_panic_function.S gives way to ours.
  target_compile_definitions(${target} PRIVATE
    PICO_PANIC_FUNCTION=
  )

  # malloc() returns NULL when it finds no room, as in the Zephyr and NuttX
  # builds, instead of the Pico SDK's default panic (pico_malloc): its users
  # check (the shell's command state and long lines, zperf's buffers, the
  # NINA passthrough mode's buffer, newlib's own).
  target_compile_definitions(${target} PRIVATE
    PICO_MALLOC_PANIC=0
  )

  # The SDK's chain slots of shared interrupt handlers (12 bytes of RAM each),
  # for every core and line together: its default with stdio_usb, 6, is
  # taken by USBCTRL_IRQ's two (TinyUSB's and stdio_usb's), IO_IRQ_BANK0's two
  # raw handlers (common/compat/port/pico_sdk/gpio_os_rp2040.c and
  # the NINA's nina_os.c) and DMA_IRQ_1's two (I2C0's reads and the NINA's
  # SPI DMA); one more would end in the SDK's hard_assert() when it is added.
  # 8 leaves room for two.
  target_compile_definitions(${target} PRIVATE
    PICO_MAX_SHARED_IRQ_HANDLERS=8
  )

  target_link_libraries(${target}
    pico_stdlib
    pico_bootrom
    pico_unique_id
    hardware_sync
    hardware_timer
    hardware_watchdog
  )

  # The console is the USB CDC ACM port; UART0 (GPIO0/1) is left alone.
  pico_enable_stdio_usb(${target} 1)
  pico_enable_stdio_uart(${target} 0)

  # <target>.uf2, .bin, .hex, .dis and .map
  pico_add_extra_outputs(${target})
endfunction()
