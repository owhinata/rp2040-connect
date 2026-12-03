# SPDX-License-Identifier: MIT
# The FreeRTOS build's host tests, with the host's cc and CTest
# (common/tests/host_tests.cmake; read by freertos/CMakeLists.txt with the
# preset host-tests).  They need no board.
#
#   cd freertos
#   cmake --workflow --preset host-tests     configure, build and run them
#   ctest --preset host-tests -V             also show the tests' output
#
# - common: the tests of the sources shared with the Zephyr and NuttX
#   builds (common/tests/run.sh).
# - zephyr_kernel_test: the test of the Zephyr compatibility layer's kernel
#   part (the generic one, common/compat/kernel_generic, on the FreeRTOS
#   primitives; common/tests/zephyr_kernel/zephyr_kernel_test.c on its
#   kernel_generic/zephyr_kernel_test_os.h and
#   freertos/tests/compat/zephyr_kernel_test_os_impl.h) on the FreeRTOS
#   POSIX port, which is in the kernel's tree (freertos/tests/compat).
#   Needs freertos/FreeRTOS-Kernel (fetched at the configuration when
#   missing by freertos/FreeRTOS-Kernel.cmake) and the host's cc with POSIX
#   threads.
# - On the same port: the shell (shell: freertos/tests/shell) and the
#   key-value store with the board's flash boundary on fakes of the Pico
#   SDK's flash functions (kv: freertos/tests/kv), and the NINA link's
#   boundaries (nina_bus_rp2040.c with nina_bus_dma_rp2040.c, and nina_os.c
#   of the core's FreeRTOS binding, common/drivers/nina/port/freertos) with
#   the shared core on fakes of the Pico SDK's GPIO, SPI, DMA, GPIO
#   interrupt and TIMER functions, at two ticks (nina_1000hz, nina_250hz:
#   freertos/tests/nina), and I2C0's and I2C1's boundaries (the core's
#   FreeRTOS binding, common/drivers/i2c_dw/port/freertos, and the layer's
#   <zephyr/drivers/i2c.h>) with the shared core on fakes of the Pico SDK's
#   GPIO, reset, IRQ, sync, DMA and TIMER functions and of the controllers'
#   registers (i2c_dw_i2c0, i2c_dw_i2c1: freertos/tests/i2c_dw), and GPIO
#   bank 0's boundary (common/compat/port/pico_sdk/gpio_os_rp2040.c) under
#   the layer's gpio0 and the LSM6DSO's FIFO interrupt on fakes of the Pico
#   SDK's GPIO and IRQ functions (gpio: freertos/tests/gpio), and the IMU
#   service's parts of the build (address conversions, hwinfo; imu:
#   freertos/tests/imu), and the MQTT transport
#   (common/services/imu/imu_raw_mqtt.c with the port's MQTT client and its
#   socket layer, the thread, on fake sockets and a fake broker, about 20 s
#   (mqtt); then against the host's receiver, host/imu_host's "imu-host
#   check" on 127.0.0.1, about 30 s, skipped without host/.venv or python3
#   (mqtt_live): freertos/tests/mqtt), and the time synchronization
#   (common/services/time_sync/time_sync.c on the build's realtime clock,
#   TIMER read and thread, with fake sockets and a fake NTP server;
#   time_sync: freertos/tests/time_sync), and the layer's socket part (the
#   reduced copies of Zephyr's socket layer and descriptor table) and
#   k_heap on fake implementations (sockets: freertos/tests/sockets), and
#   the sockets: the zsock_*() calls on the NINA's Zephyr binding
#   (common/drivers/nina/port/zephyr/nina_socket.c) and the shared NINA
#   core, a fake module and a fake clock (socket: freertos/tests/socket),
#   and Wi-Fi: the interface, the net_mgmt events, the stored credentials
#   (settings "wifi_cred/<n>"), the reconnection, the "wifi" and "ifconfig"
#   commands on a fake module (wifi: freertos/tests/wifi), and the Telnet
#   shell (common/compat/shell_engine/shell_telnet.c) and "zperf"
#   (common/compat/zperf_iperf3.c) on the host's sockets with the NINA's
#   behaviour, driven over TCP on 127.0.0.1 by freertos/tests/telnet/
#   client.py (python3, skipped without it; with the host's iperf3, which
#   the client skips when missing) (telnet: freertos/tests/telnet, about
#   60 s), and the "sensor" command (common/shell/sensor: sensor_shell.c
#   with its OS part port/generic/sensor_shell_os.c, its processing thread
#   and "imu cal") on the shared LSM6DSO driver and a fake sensor, from two
#   sessions (sensor_shell: freertos/tests/sensor_shell).  The gpio and
#   sensor_shell tests use ST's register driver, fetched at the
#   configuration when missing by common/drivers/lsm6dso/lsm6dso_STdC.cmake
#   (skipped when it cannot be).  The tests of the shared code that needs
#   no kernel, among them the tick's catch-up and the idle pass's blink of
#   the builds on the Pico SDK, are common/tests/run.sh's.
#
# Whether python3, host/.venv and ST's files are there is decided at the
# configuration.

include(${CMAKE_CURRENT_LIST_DIR}/../../common/tests/host_tests.cmake)
include(${CMAKE_CURRENT_LIST_DIR}/../FreeRTOS-Kernel.cmake)

set(kernel ${FREERTOS_KERNEL_PATH})
set(posix ${kernel}/portable/ThirdParty/GCC/Posix)

host_test_common()

# The test's FreeRTOSConfig.h and port header first, then the layer
# (FreeRTOS's part with the board's priorities_os.h,
# common/compat/port/freertos, the parts for an OS without its own and the
# generic kernel part's headers in common/compat/port/generic, its network
# part for an OS without a network stack, common/compat/net_offload/
# include, before the layer's headers common/compat/include, port and
# internal, as on the board) and the kernel.  The RP2040's TIMER read is
# common/chip's under tests/compat/rp2040_timer_us.h.
# common/compat/libc_net/include (the POSIX network headers newlib lacks)
# is added by the tests that need it, before the host's.  The shell's tests
# add the shell engine's backend (common/compat/port/generic:
# zshell_os_impl.h, the backends of the layer's command handling,
# common/compat/shell_cmd) after their own directory (a test's OS parts
# first); a test of a command adds the command's directories
# (common/shell/<command>: its include/, its boundary in port/ and its OS
# part).
set(noff ../common/compat/net_offload)
set(lnet ../common/compat/libc_net)
set(seng ../common/compat/shell_engine)
set(scmd ../common/compat/shell_cmd)
set(kgen ../common/compat/kernel_generic)
set(prelude ../common/compat/port/generic/common_prelude.h)
set(inc -Itests/compat -I../common/compat/port/freertos -I../common/compat/port/generic
  -I${noff}/include -I../common/compat/include -I../common/compat/port
  -I../common/compat/internal -I${kernel}/include -I${posix} -I${posix}/utils)
set(flags -std=gnu11 -O2 -g -pthread)
set(strict -Wall -Wextra -Werror)
set(link -pthread)
# The output functions wrapped by the tests of the shell.
set(wraps)
foreach(f printf vprintf puts putchar fputs fwrite fputc putc fprintf vfprintf fflush)
  list(APPEND wraps -Wl,--wrap=${f})
endforeach()
# The shell engine's and command handling's allocations, counted by the
# tests of the shell.
set(alloc -Dcalloc=test_calloc -Dmalloc=test_malloc -Dfree=test_free)
macro(alloc_extra)
  if(src MATCHES "(zshell|shell_console|shell_engine)\\.c$")
    list(APPEND extra ${alloc})
  endif()
endmacro()

# The kernel and its POSIX port, as they are (no warnings checked).
set(kernelsrcs ${kernel}/tasks.c ${kernel}/list.c ${kernel}/queue.c
  ${kernel}/portable/MemMang/heap_3.c ${posix}/port.c ${posix}/utils/wait_for_event.c)
host_test_objects(kernel OPTIONS ${flags} -w ${inc} SOURCES ${kernelsrcs})
# The shared sources with their prelude, as the board's build compiles them
# (zephyr_init.c alone: the gpio and sensor_shell tests compile it with
# their option).
host_test_objects(layer_init OPTIONS ${flags} ${strict} ${inc} -include ${prelude}
  SOURCES ../common/compat/zephyr_init.c)
host_test_objects(layer OPTIONS ${flags} ${strict} ${inc} -include ${prelude}
  SOURCES ../common/compat/zephyr_work.c ../common/compat/zephyr_rtio_workq.c)
host_test_objects(kernel_generic
  OPTIONS ${flags} ${strict} ${inc} -I../common/tests/zephyr_kernel
          -I../common/tests/zephyr_kernel/kernel_generic
  SOURCES ${kgen}/zephyr_kernel.c ${kgen}/zephyr_mutex.c)
host_test_objects(tick OPTIONS ${flags} ${strict} ${inc} -DvApplicationTickHook=app_tick_hook
  SOURCES port/tick.c)
# The kernel and layer objects of the tests below; without zephyr_init.c.
set(kernobjs kernel layer_init layer kernel_generic tick)
set(kernobjs_noinit kernel layer kernel_generic tick)

host_test_program(zephyr_kernel_test
  OPTIONS ${flags} ${strict} ${inc} -I../common/tests/zephyr_kernel
          -I../common/tests/zephyr_kernel/kernel_generic
  SOURCES ../common/tests/zephyr_kernel/zephyr_kernel_test.c tests/compat/main.c
  OBJECTS ${kernobjs}
  LINK_OPTIONS ${link})
host_test(zephyr_kernel_test TIMEOUT 120 COMMAND zephyr_kernel_test)

# The shell (freertos/tests/shell): Tab completion of the commands on the
# line editor, two sessions at once on two consoles (each task's stdout,
# the shared zshell.c and subcmd.c, the copies of Zephyr's fnmatch() and
# getopt), the engine's "help" and the generic commands
# (common/shell/kernel/kernel_shell.c, with the test's
# kernel_shell_os_impl.h before the command's boundary
# common/shell/kernel/port) and the serial session (shell_serial.c, on the
# test's console transport), on the same kernel and layer objects.
host_test_program(shell
  OPTIONS ${flags} ${strict} -Itests/shell -I../common/compat/port/generic
          -I../common/shell/kernel/port -I../common/compat/lib/utils/getopt
          -DZ_SHELL_CMD_ROOT_GLOBAL -DCONFIG_GETOPT_LONG=1 -U_FORTIFY_SOURCE
          -ffunction-sections -fdata-sections ${inc}
  EXTRA alloc_extra
  SOURCES ${seng}/cli.c ${seng}/getopt_state.c ${seng}/shell_console.c ${seng}/shell_engine.c
          ${seng}/shell_argv.c ../common/compat/port/pico_sdk/stdio_wrap.c tests/shell/main.c
          ${scmd}/zshell.c ${scmd}/subcmd.c ../common/shell/kernel/kernel_shell.c
          ../common/compat/log/fault_record.c ../common/compat/port/pico_sdk/zephyr_sys_clock.c
          ${seng}/shell_serial.c ../common/compat/subsys/portability/posix/c_lib_ext/fnmatch.c
          ../common/compat/lib/utils/getopt/getopt.c
          ../common/compat/lib/utils/getopt/getopt_long.c
  OBJECTS ${kernobjs}
  LINK_OPTIONS ${link} -Wl,--gc-sections ${wraps})
host_test(shell TIMEOUT 60 COMMAND shell)

# The key-value store (freertos/tests/kv): the board's flash boundary (the
# RP2040's shared part, common/chip/rp2040/rp2040_flash_kv.c, on
# common/chip/rp2040/port/pico_sdk/rp2040_flash_kv_os.c) on fakes of the
# Pico SDK's flash functions (tests/kv/pico_fake), under the shared store as
# the board builds it (common/services/kv: kv_store.c,
# port/generic/kv_store_wipe.c, common/services/kv/port/pico_sdk/
# kv_store.cmake; zephyr_flash_kv.c, the copies of Zephyr's settings and
# NVS with their options, common/compat/port/pico_sdk/kv.cmake; the
# RP2040's part without the prelude, as the board builds it) and its "kv"
# command (common/shell/kv/kv_shell.c with hex.c,
# common/shell/kv/port/pico_sdk/kv_shell.cmake), on the same kernel and
# layer objects.
set(kvconfig -include ../common/compat/include/zephyr_kv_config.h -Wno-undef)
macro(kv_extra)
  if(src MATCHES "^\\.\\./common/chip/")
  elseif(src MATCHES "^\\.\\./common/.*/port/pico_sdk/")
  elseif(src MATCHES "^\\.\\./common/")
    set(extra -include ${prelude})
  endif()
  if(src MATCHES "/subsys/")
    list(APPEND extra ${kvconfig})
  endif()
  if(src MATCHES "/nvs\\.c$")
    list(APPEND extra -Wno-format -Wno-sign-compare -Wno-unused-parameter)
  endif()
endmacro()
host_test_program(kv
  OPTIONS ${flags} ${strict} -D_GNU_SOURCE -DPICO_FLASH_ASSUME_CORE1_SAFE=1
          -DZ_SHELL_CMD_ROOT_GLOBAL -Itests/kv/pico_fake -I../common/chip/rp2040/include
          -I../common/chip/rp2040/port -I../common/compat/port/generic
          -I../common/services/kv/include -I../common/compat/subsys/settings/include
          -I../common/compat/subsys/settings/src -ffunction-sections -fdata-sections ${inc}
  EXTRA kv_extra
  SOURCES ../common/chip/rp2040/port/pico_sdk/rp2040_flash_kv_os.c
          ../common/chip/rp2040/rp2040_flash_kv.c tests/kv/main.c
          ../common/services/kv/kv_store.c ../common/services/kv/port/generic/kv_store_wipe.c
          ../common/shell/kv/kv_shell.c ../common/compat/zephyr_flash_kv.c
          ../common/compat/lib/utils/hex.c ../common/compat/subsys/settings/src/settings.c
          ../common/compat/subsys/settings/src/settings_store.c
          ../common/compat/subsys/settings/src/settings_init.c
          ../common/compat/subsys/settings/src/settings_nvs.c
          ../common/compat/subsys/crc/crc8_sw.c ../common/compat/subsys/kvss/nvs/nvs.c
  OBJECTS ${kernobjs}
  LINK_OPTIONS ${link} -Wl,--gc-sections)
host_test(kv TIMEOUT 120 COMMAND kv)

# The NINA link (freertos/tests/nina: main.c, which threadx/tests/
# host_tests.cmake builds too, on FreeRTOS's part of the test,
# nina_test_os.c): the board's boundaries of the shared core (the core's
# FreeRTOS binding in common/drivers/nina/port/freertos: nina_bus_rp2040.c
# with its long transfers by DMA, nina_bus_dma_rp2040.c, whose messages go
# to the test (tests/nina/log_fake), and nina_os.c with its waits on
# READY's and the IRQ line's edge interrupts and its own raw handler of
# IO_IRQ_BANK0) on fakes of the Pico SDK's DMA, GPIO, GPIO interrupt, IRQ,
# reset, SPI and TIMER functions (tests/nina/pico_fake), under the shared
# core (nina_proto.c and nina_wait.c of common/drivers/nina/internal, with
# the prelude, as common/drivers/nina/port/pico_sdk/nina.cmake builds
# them), on a kernel of its own and no compatibility layer (of its include
# directories only FreeRTOS's part, for the board's priorities_os.h that
# the test's FreeRTOSConfig.h reads).  Twice: with the board's 1 ms tick,
# and with a 4 ms one (configTICK_RATE_HZ 250); both times the tick count
# starts 5 s before it wraps (configINITIAL_TICK_COUNT) and the fake TIMER
# 4.5 s before its low word wraps.
set(ninainc -Itests/nina/pico_fake -Itests/nina/log_fake -I../common/drivers/nina/include
  -I../common/drivers/nina/internal -I../common/drivers/nina/port
  -I../common/drivers/nina/port/freertos -I../common/drivers/nina/port/pico_sdk
  -Itests/compat -I../common/compat/port/freertos -I${kernel}/include -I${posix}
  -I${posix}/utils)
macro(nina_extra)
  if(src MATCHES "^\\.\\./common/drivers/nina/internal/nina_.*\\.c$")
    set(extra -include ${prelude})
  endif()
endmacro()
foreach(hz 1000 250)
  set(ninadefs -DconfigTICK_RATE_HZ=${hz} "-DconfigINITIAL_TICK_COUNT=((TickType_t)0 - 5 * ${hz})"
    "-DTEST_TIMER_START_US=((UINT64_C(1) << 32) - 4500000)")
  host_test_objects(nina_${hz}hz_kernel OPTIONS ${flags} -w ${ninainc} ${ninadefs}
    SOURCES ${kernelsrcs})
  # The windows before the waits' blocks (tests/nina/nina_test_os.c).
  host_test_program(nina_${hz}hz
    OPTIONS ${flags} ${strict} ${ninainc} ${ninadefs}
    EXTRA nina_extra
    SOURCES ../common/drivers/nina/port/pico_sdk/nina_bus_rp2040.c
            ../common/drivers/nina/port/pico_sdk/nina_bus_dma_rp2040.c
            ../common/drivers/nina/port/freertos/nina_os.c tests/nina/main.c
            tests/nina/nina_test_os.c ../common/drivers/nina/internal/nina_proto.c
            ../common/drivers/nina/internal/nina_wait.c
    OBJECTS nina_${hz}hz_kernel
    LINK_OPTIONS ${link} -Wl,--wrap=ulTaskGenericNotifyTake -Wl,--wrap=xQueueSemaphoreTake)
  host_test(nina_${hz}hz TIMEOUT 60 COMMAND nina_${hz}hz)
endforeach()

# I2C0 and I2C1 (freertos/tests/i2c_dw: main.c, which threadx/tests/
# host_tests.cmake builds too, on FreeRTOS's part of the test,
# i2c_dw_test_os.c): the shared core's FreeRTOS binding
# (common/drivers/i2c_dw/port/freertos: i2c_dw_os_impl.h, i2c_dw_instance.h
# with the devices i2c0 and i2c1 and their Zephyr I2C API,
# i2c_dw_dma_os_rp2040.c with the DMA reads' channels;
# common/compat/port/generic/zephyr/drivers/i2c.h) on fakes of the Pico
# SDK's GPIO, reset, IRQ, sync, DMA and TIMER functions and of the
# controllers' and the DMA's registers (tests/i2c_dw/pico_fake), under the
# shared core (common/drivers/i2c_dw/i2c_dw.c, through
# tests/i2c_dw/i2c_dw_core.c, which gives the test the core's static
# command words, with the prelude, as common/drivers/i2c_dw/port/pico_sdk/
# i2c_dw.cmake builds it), with the "i2c" command on it (the copy of
# Zephyr's I2C shell, common/shell/i2c/i2c_shell.c, with its options and
# warnings as common/shell/i2c/port/pico_sdk/i2c_shell.cmake builds it, on
# the shared zshell.c, subcmd.c, the layer's devices zephyr_device.c and
# the test's shell backend tests/i2c_dw/zshell_os_impl.h), on the same
# kernel and layer objects.  Twice: as the default build (i2c0 only,
# CONFIG_I2C_DW_I2C0), and with CONFIG_I2C_DW_I2C1 too (-DI2C_DW_I2C1=ON),
# whose run adds the tests of i2c1.
set(i2cdir ../common/drivers/i2c_dw)
set(i2cinc -Itests/i2c_dw/pico_fake -I${i2cdir} -I${i2cdir}/include -I${i2cdir}/internal
  -I${i2cdir}/port -I${i2cdir}/port/freertos -I${i2cdir}/port/pico_sdk)
macro(i2c_extra)
  if(src MATCHES "/i2c_dw_core\\.c$")
    set(extra -include ${prelude})
  elseif(src MATCHES "/i2c_shell\\.c$")
    set(extra -include ${prelude} -Wno-sign-compare -Wno-unused-parameter
      -DCONFIG_I2C_SHELL_BUFFER_SIZE=64 -DCONFIG_LOG_DEFAULT_LEVEL=3)
  elseif(src MATCHES "zshell\\.c$")
    set(extra -Dcalloc=test_calloc -Dfree=test_free)
  endif()
endmacro()
foreach(variant i2c0 i2c1)
  set(i2cdefs -DCONFIG_I2C_DW_I2C0=1)
  if(variant STREQUAL i2c1)
    list(APPEND i2cdefs -DCONFIG_I2C_DW_I2C1=1)
  endif()
  # The test keeps each write of CHAN_ABORT through the stop of the DMA part
  # (main.c), and gives a semaphore between a wait's look at its count and
  # its block through the tick count's read there (i2c_dw_test_os.c).
  host_test_program(i2c_dw_${variant}
    OPTIONS ${flags} ${strict} ${i2cdefs} -Itests/i2c_dw -I../common/compat/port/generic
            -DZ_SHELL_CMD_ROOT_GLOBAL ${i2cinc} ${inc}
    EXTRA i2c_extra
    SOURCES ${i2cdir}/port/pico_sdk/i2c_dw_dma_os_rp2040.c tests/i2c_dw/main.c
            tests/i2c_dw/i2c_dw_test_os.c tests/i2c_dw/i2c_dw_core.c
            ../common/shell/i2c/i2c_shell.c ${scmd}/zshell.c ${scmd}/subcmd.c
            ../common/compat/zephyr_device.c
            ../common/compat/subsys/portability/posix/c_lib_ext/fnmatch.c
    OBJECTS ${kernobjs}
    LINK_OPTIONS ${link} -Wl,--wrap=i2c_dw_dma_os_stop -Wl,--wrap=xTaskGetTickCount)
  host_test(i2c_dw_${variant} TIMEOUT 60 COMMAND i2c_dw_${variant})
endforeach()

# ST's register driver (lsm6dso_reg.c, lsm6dso_reg.h) for the gpio and
# sensor_shell tests: fetched into common/drivers/lsm6dso/lsm6dso_STdC when
# missing, as the build does; the tests are skipped when it cannot be.
execute_process(COMMAND ${CMAKE_COMMAND} -P
  ${CMAKE_CURRENT_SOURCE_DIR}/../common/drivers/lsm6dso/lsm6dso_STdC.cmake
  RESULT_VARIABLE stdc_rc)
set(stdc ../common/drivers/lsm6dso/lsm6dso_STdC)
set(lsm ../common/drivers/lsm6dso)

# GPIO bank 0 (freertos/tests/gpio): the board's boundary of the layer's
# gpio0 (common/compat/port/pico_sdk/gpio_os_rp2040.c) on fakes of the Pico
# SDK's GPIO and IRQ functions (tests/gpio/pico_fake), under
# common/compat/zephyr_gpio.c and zephyr_device.c and the LSM6DSO's INT1
# line (the driver's OS part on Zephyr, common/drivers/lsm6dso/port/
# zephyr/lsm6dso_os.c, which the test includes; with ST's lsm6dso_reg.h for
# the driver's headers; the stream's work queue, which the test does not
# start, is left out by --gc-sections), with the prelude and
# CONFIG_LSM6DSO_STREAM as common/drivers/lsm6dso/port/pico_sdk/
# lsm6dso.cmake builds them; the layer's start (common/compat/
# zephyr_init.c) again with that option (zephyr_compat_initialize() starts
# gpio0), on the same kernel objects.
if(stdc_rc EQUAL 0)
  macro(gpio_extra)
    if(src MATCHES "^\\.\\./common/.*/port/pico_sdk/")
    elseif(src MATCHES "^\\.\\./common/" OR src MATCHES "^tests/gpio/")
      set(extra -include ${prelude})
    endif()
  endmacro()
  host_test_program(gpio
    OPTIONS ${flags} ${strict} -Itests/gpio/pico_fake -I${lsm}/include -I${lsm}/internal
            -I${lsm}/port -I${lsm}/port/pico_sdk -I${lsm}/port/zephyr
            -I../common/drivers/stmemsc -I${stdc} -DCONFIG_LSM6DSO_STREAM=1
            -ffunction-sections -fdata-sections ${inc}
    EXTRA gpio_extra
    SOURCES ../common/compat/port/pico_sdk/gpio_os_rp2040.c ../common/compat/zephyr_init.c
            tests/gpio/main.c ../common/compat/zephyr_gpio.c ../common/compat/zephyr_device.c
    OBJECTS ${kernobjs_noinit}
    LINK_OPTIONS ${link} -Wl,--gc-sections)
  host_test(gpio TIMEOUT 60 COMMAND gpio)
else()
  host_test(gpio SKIP "lsm6dso_reg.h could not be fetched: see the configuration's messages")
endif()

# The IMU service's FreeRTOS parts (freertos/tests/imu): the address
# conversions (common/compat/libc_net/inet.c, the layer's
# <zephyr/net/socket.h> on common/compat/libc_net/include) and
# hwinfo_get_device_id() (common/compat/port/pico_sdk/zephyr_hwinfo.c) on a
# fake of pico_get_unique_board_id(), on the same kernel and layer objects.
# tests/imu/fake (pico/unique_id.h) comes first.
host_test_program(imu
  OPTIONS ${flags} ${strict} -Itests/imu/fake -I${lnet}/include ${inc}
  SOURCES ${lnet}/inet.c ../common/compat/port/pico_sdk/zephyr_hwinfo.c tests/imu/main.c
  OBJECTS ${kernobjs}
  LINK_OPTIONS ${link})
host_test(imu TIMEOUT 60 COMMAND imu)

# The MQTT transport (freertos/tests/mqtt): the shared
# common/services/imu/imu_raw_mqtt.c with its JSON messages
# (imu_raw_status.c), the port's MQTT client (internal/mqtt_min.c, with
# -Wno-sign-compare) and its socket layer (internal/mqtt_min_sock.c), the
# queue and the packets (internal/imu_raw_queue.c,
# internal/imu_raw_packet.c), with the prelude, as
# common/services/imu/port/pico_sdk/imu.cmake builds them, on the build's
# interface (common/compat/net_offload/zephyr_net_if.c), fake zsock_*()
# calls with the NINA's waits and a fake broker (tests/mqtt/main.c), on the
# same kernel and layer objects: the thread, the connection, the messages,
# the intervals, congestion, failures, CONNACK, the stop.  It waits for the
# real intervals: about 20 s.
set(cimu ../common/services/imu)
set(mqttsrcs ${noff}/zephyr_net_if.c ${cimu}/imu_raw_mqtt.c ${cimu}/imu_raw_status.c
  ${cimu}/internal/mqtt_min.c ${cimu}/internal/mqtt_min_sock.c
  ${cimu}/internal/imu_raw_queue.c ${cimu}/internal/imu_raw_packet.c)
set(imuinc_svc -I${cimu}/include -I${cimu}/internal)
macro(mqtt_extra)
  if(src MATCHES "^(${noff}|${lnet})/")
  elseif(src MATCHES "^\\.\\./common/.*/port/pico_sdk/")
  elseif(src MATCHES "^\\.\\./common/")
    set(extra -include ${prelude})
  endif()
  if(src MATCHES "/mqtt_min\\.c$")
    list(APPEND extra -Wno-sign-compare)
  endif()
endmacro()
host_test_program(mqtt
  OPTIONS ${flags} ${strict} -I${lnet}/include ${imuinc_svc} ${inc}
  EXTRA mqtt_extra
  SOURCES tests/mqtt/main.c ${lnet}/inet.c ${mqttsrcs}
  OBJECTS ${kernobjs}
  LINK_OPTIONS ${link})
host_test(mqtt TIMEOUT 90 COMMAND mqtt)

# The same transport against the host's receiver (tests/mqtt/live.c,
# live.py): the sources above on the zsock_*() calls of
# tests/telnet/host_sock.c (the host's sockets with the NINA's limits and
# waits) and the host's network headers, sending to "imu-host check"
# (host/.venv/bin/imu-host, host/README.md) on 127.0.0.1 and a free port
# other than 18830: all batches, a receiver that stops reading (the board's
# queue fills and drops, the receiver's missing batches are the dropped
# ones), a receiver that drops the connection (reconnection).  About 30 s.
# Skipped without host/.venv or python3.
# python3 on PATH, as the shell finds it.
find_program(PYTHON3 python3 PATHS ENV PATH NO_DEFAULT_PATH)
set(imuhost ${CMAKE_CURRENT_SOURCE_DIR}/../host/.venv/bin/imu-host)
if(EXISTS ${imuhost} AND PYTHON3)
  host_test_program(mqtt_live
    OPTIONS ${flags} ${strict} -D_GNU_SOURCE -Itests/telnet ${imuinc_svc} ${inc}
    EXTRA mqtt_extra
    SOURCES tests/mqtt/live.c tests/telnet/host_sock.c ${mqttsrcs}
    OBJECTS ${kernobjs}
    LINK_OPTIONS ${link})
  host_test(mqtt_live TIMEOUT 180
    COMMAND ${PYTHON3} tests/mqtt/live.py $<TARGET_FILE:mqtt_live> ${imuhost})
else()
  host_test(mqtt_live SKIP "no host/.venv/bin/imu-host or python3")
endif()

# The time synchronization (freertos/tests/time_sync): the shared
# common/services/time_sync/time_sync.c and internal/time_offset.c with the
# prelude, as its port/pico_sdk/time_sync.cmake builds them, and the "ntp"
# command (common/shell/ntp/ntp_shell.c), on the build's realtime clock
# (common/compat/port/pico_sdk/zephyr_sys_clock.c), interface
# (common/compat/net_offload/zephyr_net_if.c) and net_mgmt events
# (common/compat/zephyr_net_mgmt.c with the "net_mgmt" thread), the build's
# shell on a console that captures, fake zsock_*() calls with a fake NTP
# server, and the TIMER's registers on the test port's clock
# (tests/compat/rp2040_timer_us.h, under common/chip's read), on the same
# kernel and layer objects.  It waits for the real intervals (2 s): about
# 12 s.
macro(time_sync_extra)
  if(src MATCHES "^\\.\\./common/shell/ntp/")
    set(extra -include ${prelude})
  elseif(src MATCHES "^\\.\\./common/shell/" OR src MATCHES "/fnmatch\\.c$"
         OR src MATCHES "/getopt[^/]*\\.c$" OR src MATCHES "^(${noff}|${lnet})/")
  elseif(src MATCHES "^\\.\\./common/.*/port/pico_sdk/")
  elseif(src MATCHES "^\\.\\./common/")
    set(extra -include ${prelude})
  endif()
  alloc_extra()
endmacro()
host_test_program(time_sync
  OPTIONS ${flags} ${strict} -DZ_SHELL_CMD_ROOT_GLOBAL -DCONFIG_GETOPT_LONG=1
          -U_FORTIFY_SOURCE -Itests/shell -I../common/compat/port/generic -I${lnet}/include
          -I../common/compat/lib/utils/getopt -I../common/services/time_sync/include
          -I../common/services/time_sync/internal -ffunction-sections -fdata-sections ${inc}
  EXTRA time_sync_extra
  SOURCES tests/time_sync/main.c ../common/compat/port/pico_sdk/zephyr_sys_clock.c
          ${noff}/zephyr_net_if.c ${lnet}/inet.c ${seng}/getopt_state.c
          ${seng}/shell_console.c ${seng}/shell_engine.c ${seng}/shell_argv.c
          ../common/compat/port/pico_sdk/stdio_wrap.c ${scmd}/zshell.c ${scmd}/subcmd.c
          ../common/compat/subsys/portability/posix/c_lib_ext/fnmatch.c
          ../common/compat/lib/utils/getopt/getopt.c
          ../common/compat/lib/utils/getopt/getopt_long.c
          ../common/services/time_sync/time_sync.c
          ../common/services/time_sync/internal/time_offset.c
          ../common/shell/ntp/ntp_shell.c ../common/compat/zephyr_net_mgmt.c
  OBJECTS ${kernobjs}
  LINK_OPTIONS ${link} -Wl,--gc-sections ${wraps})
host_test(time_sync TIMEOUT 60 COMMAND time_sync)

# The layer's socket part (freertos/tests/sockets): the reduced copies of
# Zephyr's socket layer and descriptor table (common/compat/net_offload:
# subsys/net/lib/sockets, lib/os/zvfs, with -Wno-sign-compare as
# common/compat/port/pico_sdk/compat.cmake builds them) and k_heap
# (common/compat/zephyr_heap.c, with the prelude, as on the board), on fake
# socket implementations registered with NET_SOCKET_REGISTER() and
# NET_SOCKET_OFFLOAD_REGISTER() and the host linker's section of them
# (tests/sockets/net_socket_register.ld), on the same kernel and layer
# objects: the descriptor table, the list of implementations, the dispatch
# of every call, fcntl, poll, the resolver.
set(socksrcs ${noff}/subsys/net/lib/sockets/sockets.c
  ${noff}/subsys/net/lib/sockets/getaddrinfo.c ${noff}/subsys/net/lib/sockets/socket_offload.c
  ${noff}/lib/os/zvfs/zvfs_fdtable.c ${noff}/lib/os/zvfs/zvfs_poll.c
  ../common/compat/zephyr_heap.c)
set(sockld -Wl,-T,${CMAKE_CURRENT_SOURCE_DIR}/tests/sockets/net_socket_register.ld)
macro(sockets_extra)
  if(src MATCHES "/subsys/" OR src MATCHES "/lib/os/")
    set(extra -Wno-sign-compare)
  elseif(src STREQUAL "../common/compat/zephyr_heap.c")
    set(extra -include ${prelude})
  endif()
endmacro()
host_test_program(sockets
  OPTIONS ${flags} ${strict} -I${lnet}/include ${inc}
  EXTRA sockets_extra
  SOURCES tests/sockets/main.c ${socksrcs}
  OBJECTS ${kernobjs}
  LINK_OPTIONS ${link} ${sockld})
host_test(sockets TIMEOUT 60 COMMAND sockets)

# The sockets (freertos/tests/socket): the NINA's Zephyr binding
# (common/drivers/nina/port/zephyr/nina_socket.c: the offload, its wait
# loops, its resolver on its k_heap) on the layer's socket part as above and
# on the shared core (common/drivers/nina/nina_sock.c, nina_dns.c,
# internal/nina_wait.c), with the prelude and NINA_OS_DNS_OFFLOAD, as
# common/drivers/nina/port/pico_sdk/nina.cmake builds them, and the address
# conversions (common/compat/libc_net/inet.c), on a fake module and a fake
# clock (the test's nina_proto_request(), nina_os.h, and the binding's
# k_uptime_get() and k_sleep() through -Wl,--wrap), on the same kernel and
# layer objects.  common/compat/libc_net/include (newlib's missing network
# headers) comes before the host's.
macro(socket_extra)
  if(src MATCHES "^${noff}/(subsys|lib/os)/")
    set(extra -Wno-sign-compare)
  elseif(src MATCHES "^(${noff}|${lnet})/")
  elseif(src MATCHES "^\\.\\./common/.*/port/pico_sdk/")
  elseif(src MATCHES "^\\.\\./common/")
    set(extra -include ${prelude})
  endif()
  if(src MATCHES "/(nina_socket|nina_sock|nina_dns)\\.c$")
    list(APPEND extra -DNINA_OS_DNS_OFFLOAD)
  endif()
endmacro()
host_test_program(socket
  OPTIONS ${flags} ${strict} -I${lnet}/include -I../common/drivers/nina/include
          -I../common/drivers/nina/internal -I../common/drivers/nina/port ${inc}
  EXTRA socket_extra
  SOURCES ../common/drivers/nina/port/zephyr/nina_socket.c ${lnet}/inet.c tests/socket/main.c
          ../common/drivers/nina/nina_sock.c ../common/drivers/nina/nina_dns.c
          ../common/drivers/nina/internal/nina_wait.c ${socksrcs}
  OBJECTS ${kernobjs}
  LINK_OPTIONS ${link} ${sockld} -Wl,--wrap=k_uptime_get -Wl,--wrap=k_sleep)
host_test(socket TIMEOUT 60 COMMAND socket)

# Wi-Fi (freertos/tests/wifi): the build's network parts
# (common/compat/net_offload/zephyr_net_if.c, zephyr_net_init.c) under the
# shared ones as common/compat/port/pico_sdk/wifi.cmake builds them (the
# NINA core's Wi-Fi operations common/drivers/nina/nina_wifi.c and its
# Zephyr binding common/drivers/nina/port/zephyr/nina_net.c, the layer's
# net_mgmt and Wi-Fi requests, the stored credentials and their settings
# backend, the "wifi" command and the copy of Zephyr's
# wifi_credentials_shell.c as common/shell/wifi/port/pico_sdk/
# wifi_shell.cmake builds them, with the prelude, CONFIG_WIFI_CREDENTIALS
# and the same per-file options), the Wi-Fi profile as
# common/services/wifi_profile/port/pico_sdk/wifi_profile.cmake builds it,
# and the "ifconfig" command (common/shell/net/ifconfig_shell.c), on the
# store and the copies of Zephyr's settings and NVS over the shared fake
# flash (common/tests/kv_flash_fake.c), the build's shell on a console that
# captures, and a fake module (the test's nina_proto_request()); on the
# same kernel and layer objects.  It waits for the driver's and the
# profile's real delays (the link monitor's 2 s, the reconnection's 4 s):
# about 45 s.  The scans with the firmware's capability bits (a fake
# nina_proto_probe_capabilities()): the link kept, the asynchronous scan
# and its failures, a loss of the link during the scan.
macro(wifi_extra)
  if(src MATCHES "^\\.\\./common/tests/")
  elseif(src MATCHES "^\\.\\./common/shell/" OR src MATCHES "/fnmatch\\.c$"
         OR src MATCHES "/getopt[^/]*\\.c$" OR src MATCHES "^(${noff}|${lnet})/")
  elseif(src MATCHES "^\\.\\./common/.*/port/pico_sdk/")
  elseif(src MATCHES "^\\.\\./common/")
    set(extra -include ${prelude})
  endif()
  if(src MATCHES "/subsys/(settings|crc|kvss)/")
    list(APPEND extra ${kvconfig})
  endif()
  if(src MATCHES "/nvs\\.c$")
    list(APPEND extra -Wno-format -Wno-sign-compare -Wno-unused-parameter)
  elseif(src MATCHES "/wifi_credentials_shell\\.c$")
    list(APPEND extra -Wno-format -Wno-unused-parameter)
  elseif(src MATCHES "/wifi_credentials\\.c$")
    list(APPEND extra -Wno-type-limits)
  elseif(src MATCHES "/wifi_credentials_backend_settings\\.c$")
    list(APPEND extra -Wno-sign-compare)
  elseif(src MATCHES "(zshell|shell_console|shell_engine)\\.c$")
    list(APPEND extra ${alloc})
  elseif(src MATCHES "/nina_wifi\\.c$")
    # A scan that never ends gives up after 1 s here (10 s on the board).
    list(APPEND extra -DNINA_SCAN_WAIT_MS=1000)
  endif()
endmacro()
host_test_program(wifi
  OPTIONS ${flags} ${strict} -D_GNU_SOURCE -DZ_SHELL_CMD_ROOT_GLOBAL -DCONFIG_GETOPT_LONG=1
          -DCONFIG_WIFI_CREDENTIALS=1 -U_FORTIFY_SOURCE -Itests/shell
          -I../common/compat/port/generic -I../common/compat/lib/utils/getopt
          -I../common/drivers/nina/include -I../common/drivers/nina/internal
          -I../common/drivers/nina/port -I../common/services/wifi_profile/include
          -I../common/services/wifi_profile/port/generic -I../common/services/kv/include
          -I../common/tests -I../common/compat/subsys/settings/include
          -I../common/compat/subsys/settings/src -ffunction-sections -fdata-sections ${inc}
  EXTRA wifi_extra
  SOURCES ${noff}/zephyr_net_if.c ${noff}/zephyr_net_init.c ../common/shell/net/ifconfig_shell.c
          tests/wifi/main.c ${seng}/cli.c ${seng}/getopt_state.c ${seng}/shell_console.c
          ${seng}/shell_engine.c ${seng}/shell_argv.c ../common/compat/port/pico_sdk/stdio_wrap.c
          ${scmd}/zshell.c ${scmd}/subcmd.c
          ../common/compat/subsys/portability/posix/c_lib_ext/fnmatch.c
          ../common/compat/lib/utils/getopt/getopt.c
          ../common/compat/lib/utils/getopt/getopt_long.c
          ../common/drivers/nina/nina_wifi.c ../common/drivers/nina/port/zephyr/nina_net.c
          ../common/compat/zephyr_net_mgmt.c ../common/compat/zephyr_wifi_mgmt.c
          ../common/compat/zephyr_wifi_utils.c ../common/compat/wifi_credentials.c
          ../common/compat/wifi_credentials_backend_settings.c
          ../common/services/wifi_profile/wifi_profile.c ../common/shell/wifi/wifi_shell.c
          ../common/shell/wifi/wifi_credentials_shell.c ../common/tests/kv_flash_fake.c
          ../common/services/kv/kv_store.c ../common/services/kv/port/generic/kv_store_wipe.c
          ../common/compat/zephyr_flash_kv.c ../common/compat/subsys/settings/src/settings.c
          ../common/compat/subsys/settings/src/settings_store.c
          ../common/compat/subsys/settings/src/settings_init.c
          ../common/compat/subsys/settings/src/settings_nvs.c
          ../common/compat/subsys/crc/crc8_sw.c ../common/compat/subsys/kvss/nvs/nvs.c
  OBJECTS ${kernobjs}
  LINK_OPTIONS ${link} -Wl,--gc-sections ${wraps})
host_test(wifi TIMEOUT 120 COMMAND wifi)

# The Telnet shell and "zperf" (freertos/tests/telnet): the shell engine's
# Telnet backend (common/compat/shell_engine/shell_telnet.c, its port a
# variable here) and shell, the port's iperf3 and the "zperf" command
# (common/compat/zperf_iperf3.c, common/shell/zperf/zperf_shell.c, with the
# prelude, as common/compat/port/pico_sdk/zperf.cmake and
# common/shell/zperf/port/pico_sdk/zperf_shell.cmake build them), on the
# zsock_*() calls over the host's sockets with the NINA's behaviour
# (tests/telnet/host_sock.c), on the same kernel and layer objects.  The
# program is the board; tests/telnet/client.py starts it and is the client:
# the Telnet protocol and line ends, a second client refused, 140
# connections and disconnections, the USB session's output kept apart, a
# failed connection, a client that stops reading, and with the host's
# iperf3 (127.0.0.1 only; skipped without it) "zperf tcp upload" to "iperf3
# -s" and "iperf3 -c" to "zperf tcp download", with zperf's buffers from
# malloc() counted (none left after a test) and their allocation failing;
# without it too, "zperf tcp upload" to a server that stops reading the
# data and to one whose results come slowly (each ends within 10 s).
# Skipped without python3.
if(PYTHON3)
  macro(telnet_extra)
    if(src MATCHES "/zperf_iperf3\\.c$")
      set(extra -include ${prelude} -Dmalloc=zperf_test_malloc -Dfree=zperf_test_free)
    elseif(src MATCHES "/zperf_shell\\.c$")
      set(extra -include ${prelude})
    elseif(src MATCHES "/shell_telnet\\.c$")
      set(extra -DCONFIG_SHELL_TELNET_PORT=test_telnet_port -include tests/telnet/port.h)
    elseif(src MATCHES "(zshell|shell_console|shell_engine)\\.c$")
      set(extra ${alloc})
    endif()
  endmacro()
  host_test_program(telnet_test
    OPTIONS ${flags} ${strict} -D_GNU_SOURCE -DZ_SHELL_CMD_ROOT_GLOBAL -DCONFIG_GETOPT_LONG=1
            -U_FORTIFY_SOURCE -Itests/telnet -Itests/shell -I../common/compat/port/generic
            -I../common/compat/lib/utils/getopt -ffunction-sections -fdata-sections ${inc}
    EXTRA telnet_extra
    SOURCES ${seng}/shell_telnet.c tests/telnet/main.c tests/telnet/host_sock.c
            ${seng}/getopt_state.c ${seng}/shell_console.c ${seng}/shell_engine.c
            ${seng}/shell_argv.c ../common/compat/port/pico_sdk/stdio_wrap.c ${scmd}/zshell.c
            ${scmd}/subcmd.c ../common/compat/subsys/portability/posix/c_lib_ext/fnmatch.c
            ../common/compat/lib/utils/getopt/getopt.c
            ../common/compat/lib/utils/getopt/getopt_long.c ../common/compat/zperf_iperf3.c
            ../common/shell/zperf/zperf_shell.c
    OBJECTS ${kernobjs}
    LINK_OPTIONS ${link} -Wl,--gc-sections ${wraps})
  host_test(telnet TIMEOUT 300
    COMMAND ${PYTHON3} tests/telnet/client.py $<TARGET_FILE:telnet_test>)
else()
  host_test(telnet SKIP "no python3")
endif()

# The "sensor" command (freertos/tests/sensor_shell): the shared
# common/shell/sensor/sensor_shell.c, the copy of Zephyr's
# sensor_shell_stream.c with its processing thread and the build's part
# (port/generic/sensor_shell_os.c there), and the "imu" command
# (common/shell/imu/imu_shell.c) on the IMU service (common/services/imu:
# imu_stream.c with its thread, the batches, the calibration imu_cal.c and
# imu_cal_codec.c, the transport's null implementation
# imu_raw_mqtt_null.c; a fake key-value store, a fake time
# synchronization), on the shared LSM6DSO driver with its FIFO stream and
# ST's lsm6dso_reg.c (fetched above), the layer's devices, gpio0, RTIO and
# its work queue and the default sensor iodev and decoder, with the
# prelude, CONFIG_LSM6DSO_STREAM and the per-file options of
# common/drivers/lsm6dso/port/pico_sdk/lsm6dso.cmake and
# common/shell/sensor/port/pico_sdk/sensor_shell.cmake; the layer's start
# (common/compat/zephyr_init.c) again with that option (gpio0); the build's
# shell with two sessions on consoles that capture; a fake LSM6DSOX behind
# a fake i2c0 and a fake INT1 on the layer's GPIO boundary.  On the same
# kernel objects.  The results on the session that asked, the wait of
# "sensor get", the calibration in the printed values, "sensor stream" from
# one session and "off" from the other, a session whose terminal is gone,
# the FIFO taken by another stream; "imu start", "imu stop" and "imu
# status" (a start waits 3 s for the transport, which never connects), a
# stop from the other session during a start, a stored session counter
# that cannot be used, and the info again after an unknown FIFO word.
# About 12 s.
if(stdc_rc EQUAL 0)
  macro(sensor_shell_extra)
    if(src STREQUAL "../common/shell/sensor/sensor_shell.c"
       OR src MATCHES "/(sensor_shell_os|imu_shell)\\.c$")
      set(extra -include ${prelude})
    elseif(src MATCHES "^\\.\\./common/shell/" OR src MATCHES "/fnmatch\\.c$"
           OR src MATCHES "/getopt[^/]*\\.c$")
    elseif(src MATCHES "^\\.\\./common/.*/port/pico_sdk/")
    elseif(src MATCHES "^\\.\\./common/" OR src MATCHES "^tests/sensor_shell/")
      set(extra -include ${prelude})
    endif()
    if(src MATCHES "/(imu_stream|imu_raw_mqtt_null)\\.c$")
      list(APPEND extra -I../common/services/imu/internal)
    endif()
    if(src MATCHES "/lsm6dso_sensor\\.c$")
      list(APPEND extra -Wno-unused-parameter -Wno-sign-compare -Wno-cast-function-type)
    elseif(src MATCHES "/(lsm6dso_rtio|sensor_default_rtio)\\.c$")
      list(APPEND extra -Wno-unused-parameter -Wno-sign-compare)
    elseif(src MATCHES "/sensor_shell\\.c$")
      list(APPEND extra -Wno-sign-compare -Wno-unused-parameter)
    elseif(src MATCHES "(zshell|shell_console|shell_engine)\\.c$")
      list(APPEND extra ${alloc})
    endif()
  endmacro()
  host_test_objects(sensor_lsm6dso_reg OPTIONS ${flags} -w -I${stdc}
    SOURCES ${stdc}/lsm6dso_reg.c)
  # The test sees the info that the IMU service hands to the transport.
  host_test_program(sensor_shell
    OPTIONS ${flags} ${strict} -D_GNU_SOURCE -DZ_SHELL_CMD_ROOT_GLOBAL -DCONFIG_GETOPT_LONG=1
            -DCONFIG_LSM6DSO_STREAM=1 -U_FORTIFY_SOURCE -Itests/shell
            -I../common/compat/port/generic -I../common/shell/sensor/port/generic
            -I../common/compat/lib/utils/getopt -I${lsm}/port/pico_sdk -I${lsm}/port/zephyr
            -I${lsm}/include -I${lsm}/internal -I${lsm}/port -I../common/drivers/stmemsc
            -I${stdc} -I../common/services/imu/include -I../common/services/kv/include
            -I../common/services/time_sync/include -ffunction-sections -fdata-sections ${inc}
    EXTRA sensor_shell_extra
    SOURCES tests/sensor_shell/main.c ../common/compat/zephyr_init.c
            ../common/shell/sensor/port/generic/sensor_shell_os.c ${seng}/cli.c
            ${seng}/getopt_state.c ${seng}/shell_console.c ${seng}/shell_engine.c
            ${seng}/shell_argv.c ../common/compat/port/pico_sdk/stdio_wrap.c ${scmd}/zshell.c
            ${scmd}/subcmd.c ../common/compat/subsys/portability/posix/c_lib_ext/fnmatch.c
            ../common/compat/lib/utils/getopt/getopt.c
            ../common/compat/lib/utils/getopt/getopt_long.c
            ../common/shell/sensor/sensor_shell.c ../common/compat/sensor_shell_stream.c
            ../common/shell/imu/imu_shell.c ../common/services/imu/imu_stream.c
            ../common/services/imu/imu_cal.c ../common/services/imu/imu_cal_codec.c
            ../common/services/imu/internal/imu_raw_batch.c
            ../common/services/imu/internal/imu_raw_packet.c
            ../common/services/imu/imu_raw_time.c
            ../common/services/imu/internal/imu_tick_clock.c
            ../common/services/imu/internal/imu_raw_queue.c
            ../common/services/imu/imu_raw_mqtt_null.c ${lsm}/lsm6dso.c ${lsm}/lsm6dso_cal.c
            ${lsm}/lsm6dso_fifo.c ${lsm}/lsm6dso_stream.c ${lsm}/port/zephyr/lsm6dso_sensor.c
            ${lsm}/port/zephyr/lsm6dso_rtio_stream.c ${lsm}/port/zephyr/lsm6dso_rtio.c
            ${lsm}/port/zephyr/lsm6dso_decoder.c ${lsm}/port/zephyr/lsm6dso_os.c
            ../common/drivers/stmemsc/stmemsc_i2c.c ../common/drivers/stmemsc/stmemsc_mdelay.c
            ../common/compat/zephyr_device.c ../common/compat/zephyr_gpio.c
            ../common/compat/sensor_default_rtio.c ../common/compat/zephyr_rtio.c
            ../common/compat/zephyr_mem_blocks.c ../common/compat/zephyr_sensor_clock.c
    OBJECTS sensor_lsm6dso_reg ${kernobjs_noinit}
    LINK_OPTIONS ${link} -Wl,--gc-sections ${wraps} -Wl,--wrap=imu_raw_mqtt_set_info
    LIBRARIES m)
  host_test(sensor_shell TIMEOUT 120 COMMAND sensor_shell)
else()
  host_test(sensor_shell SKIP "lsm6dso_reg.c could not be fetched: see the configuration's messages")
endif()
