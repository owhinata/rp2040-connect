# SPDX-License-Identifier: Apache-2.0
# The Contiki-NG build's host tests, with the host's cc and CTest
# (common/tests/host_tests.cmake; read by contiki/CMakeLists.txt with the
# preset host-tests):
#
#   cd contiki
#   cmake --workflow --preset host-tests     configure, build and run them
#   ctest --preset host-tests -V             also show the tests' output
#
# - platform: Contiki-NG's kernel (os/sys: the processes, the event,
#   callback and real-time timers) on the platform (contiki/platform: the
#   clock and its wake-up of the event timers, the idle wait, the real-time
#   timer, the master interrupt switch with Contiki-NG's generic mutexes and
#   atomic operations), on fakes of the Pico SDK's TIMER, alarms, PRIMASK
#   and WFI (contiki/tests/pico_fake; contiki/tests/platform), and the
#   start's check of the NINA passthrough mode's request.
# - executor: the levels above the main loop (contiki/platform: the
#   interrupt executors, the wakers, the level timers, the idle time) and
#   the queued lock (contiki/lib/fair-mutex) with the run times of "ps", on
#   the same kernel, platform and fakes with the NVIC's priorities
#   (contiki/tests/executor).
# - kv: the key-value store as the firmware builds it (contiki/tests/kv).
# - console: the shell (contiki/tests/console): the process "console" and
#   the table of commands (contiki/app/usb-console/src), the sessions and
#   the commands that wait (contiki/lib/shell), the commands of
#   common/shell and the part of the Zephyr compatibility layer that the
#   firmware builds (contiki/lib/compat with common/compat), as the
#   firmware compiles them, on the same kernel and platform, with fakes of
#   the Pico SDK's stdio and of stdio_usb, the restarts recorded
#   (tests/console/kernel_shell_os_impl.h): the same transcript as the
#   other builds' serial session (editing, Tab completion, history, Ctrl-C,
#   the longest line), each command's output ("kv" and "fault" among them,
#   on the fake flash), the banner of the last fault, "sleep" in two
#   sessions and its cancel, the layer's primitives for one thread, and the
#   fatal error exit's part of this build (the running process's name, the
#   stack's bottom), "i2c" and "i2c_dma" on the simulated chip of the I2C
#   tests, the LSM6DSOX's start and "imu" (the acquisition with its
#   counters, an overrun's recovery and I2C reads meanwhile) on that chip,
#   "nina", "wifi" and "ifconfig" on a module that does not answer, the
#   start's log in the FreeRTOS build's order, and the MQTT transport
#   (lib/mqtt) and the time synchronization (lib/time-sync) on the test's
#   sockets (tests/console/fake_sock.c: a broker and an NTP server): "ntp"
#   and "date" before and after the Wi-Fi's events, "imu start" to the
#   broker, "imu stop" and the counters; "sensor" (lib/sensor) on the
#   simulated chip with the FreeRTOS sensor test's inputs and expected
#   text, "sensor stream", "ps", and "nina passthrough" up to the restart;
#   the Telnet shell (lib/telnet) and the iperf3 server's process
#   (lib/zperf) start on the test's sockets, and "help" lists "zperf".
# - wifi: the Wi-Fi (contiki/tests/wifi): lib/wifi and the NINA driver's
#   Wi-Fi operations with the shared files the firmware adds, on a fake
#   module, with the FreeRTOS build's inputs and expected text: the start
#   with a module that does not answer, "wifi" and its refused options,
#   the stored credentials (the settings' name and layout), connect,
#   status, disconnect, scan (with the capability bits), the automatic
#   connection and its intervals, "nina version", "ifconfig".
# - i2c_ref, i2c_contiki, i2c_same: I2C0's differential test
#   (contiki/tests/i2c_dw): the shared core with blocking waits and this
#   build's protothread driver on the same simulated chip and scenarios;
#   the transcripts must be the same.
# - lsm6dso_ref, lsm6dso_contiki, lsm6dso_same: the LSM6DSOX's differential
#   test (contiki/tests/lsm6dso): the same for the sensor's driver, with a
#   failure at each bus transfer of each scenario in turn.
# - nina, sock, time_sync, mqtt, telnet, zperf: the scripts of the
#   NINA-W102's tests (nina_ref, nina_contiki, nina_os, nina_board), the
#   sockets', the time synchronization's, the MQTT transport's, the Telnet
#   shell's and the iperf3's and "zperf"'s (contiki/tests/<part>/run.sh,
#   which tell them; each builds its programs in a temporary directory).
#
# Contiki-NG is fetched into contiki/contiki-ng at the configuration when
# it is missing, with its local patches (contiki/contiki-ng.cmake), and
# ST's LSM6DSO register driver too (common/drivers/lsm6dso/
# lsm6dso_STdC.cmake).

include(${CMAKE_CURRENT_LIST_DIR}/../../common/tests/host_tests.cmake)
include(${CMAKE_CURRENT_LIST_DIR}/../contiki-ng.cmake)
include(${CMAKE_CURRENT_LIST_DIR}/../../common/drivers/lsm6dso/lsm6dso_STdC.cmake)

set(os ${CONTIKI_NG_DIR}/os)

# As platform/contiki_ng.cmake builds them, with the application's
# project-conf.h; the fakes of the Pico SDK's headers come first.
set(defs -DCONTIKI=1 -DCONTIKI_TARGET_RP2040=1 [[-DCONTIKI_TARGET_STRING="rp2040"]]
  [[-DPROJECT_CONF_PATH="project-conf.h"]] -DNETSTACK_CONF_WITH_NULLNET=1
  -DMAC_CONF_WITH_NULLMAC=1 -DROUTING_CONF_NULLROUTING=1)
set(inc -Itests/pico_fake -Itests -Iplatform -Iapp/usb-console -Iapp/usb-console/src -I${os}
  -I${CONTIKI_NG_DIR})
set(flags -std=gnu11 -O2 -g ${defs} ${inc})
set(strict -Wall -Wextra -Werror)

# Contiki-NG's files that the tests use, with the firmware's warnings
# (platform/contiki_ng.cmake: rtimer.c without -Wunused-parameter).
set(kernel ${os}/sys/process.c ${os}/sys/etimer.c ${os}/sys/ctimer.c ${os}/sys/rtimer.c
  ${os}/sys/timer.c ${os}/sys/stimer.c ${os}/sys/autostart.c ${os}/sys/mutex.c
  ${os}/sys/atomic.c ${os}/lib/list.c)
set(platform platform/platform.c platform/executor.c platform/wtimer.c platform/clock.c
  platform/rtimer-arch.c platform/int-master.c platform/watchdog.c
  ../common/compat/port/pico_sdk/idle.c tests/pico_fake/fake_pico.c)

set(common ../common)
set(compat ${common}/compat)
set(prelude ${compat}/port/generic/common_prelude.h)
set(kvconfig -include ${compat}/include/zephyr_kv_config.h -Wno-undef)

# The options of one source of a test program that differ from the others':
# those the firmware's build gives it.
macro(contiki_extra)
  if(src MATCHES "/sys/rtimer\\.c$")
    set(extra -Wno-unused-parameter)
  # As common/compat/port/pico_sdk/kv.cmake builds the copies of Zephyr's
  # settings and NVS, and the store and its command.
  elseif(src MATCHES "/subsys/kvss/nvs/nvs\\.c$")
    set(extra -include ${prelude} ${kvconfig} -Wno-format -Wno-sign-compare
      -Wno-unused-parameter)
  elseif(src MATCHES "/subsys/(settings|crc)/")
    set(extra -include ${prelude} ${kvconfig})
  elseif(src MATCHES "/compat/zephyr_flash_kv\\.c$|/services/kv/|/shell/kv/kv_shell\\.c$|/lib/utils/hex\\.c$")
    set(extra -include ${prelude})
  # With the prelude of the shared sources, as lib/compat/compat.cmake and
  # lib/shell/shell.cmake build them.
  elseif(src MATCHES "/log/log_ram\\.c$|/log/log_ring\\.c$|/zshell\\.c$|/subcmd\\.c$|/fnmatch\\.c$|/getopt[^/]*\\.c$|/dmesg_shell\\.c$|/i2c_dma_shell\\.c$|/app/app_main\\.c$")
    set(extra -include ${prelude})
  # As lib/i2c-dw/i2c_dw.cmake builds the core, with the register accessors
  # to the simulation (tests/i2c_dw).
  elseif(src MATCHES "/i2c_dw/contiki_core\\.c$")
    set(extra -include ${prelude} -include i2c_dw_registers_hooked.h -Wno-unused-function)
  # ST's register driver, as the firmware builds it.
  elseif(src MATCHES "/lsm6dso_STdC/lsm6dso_reg\\.c$")
    set(extra -w)
  # As lib/mqtt/mqtt.cmake builds the MQTT client.
  elseif(src MATCHES "/services/imu/internal/mqtt_min\\.c$")
    set(extra -include ${prelude} -Wno-sign-compare)
  # With the prelude of the shared sources, as lib/lsm6dso/lsm6dso.cmake,
  # lib/imu/imu.cmake and lib/mqtt/mqtt.cmake build them.
  elseif(src MATCHES "/drivers/lsm6dso/|^lib/lsm6dso/lsm6dso_board\\.c$|^lib/lsm6dso/lsm6dso_.*pt\\.c$|/services/imu/|/libc_net/inet\\.c$|^lib/imu/|^lib/mqtt/")
    set(extra -include ${prelude})
  # As lib/time-sync/time_sync.cmake builds the time synchronization, and
  # common/shell/ntp/port/pico_sdk/ntp_shell.cmake "ntp".
  elseif(src STREQUAL "lib/time-sync/time_sync.c")
    set(extra -include ${prelude} -Ilib/time-sync -I${common}/services/time_sync/internal)
  elseif(src STREQUAL "lib/time-sync/time_sync_net.c")
    set(extra -include ${prelude} -Ilib/time-sync)
  elseif(src MATCHES "/time_sync/internal/time_offset\\.c$|/shell/ntp/ntp_shell\\.c$")
    set(extra -include ${prelude})
  # As lib/wifi/wifi.cmake builds Wi-Fi and the shared files it adds.
  elseif(src MATCHES "^lib/wifi/|/compat/zephyr_wifi_utils\\.c$")
    set(extra -include ${prelude})
  elseif(src MATCHES "/compat/wifi_credentials\\.c$")
    set(extra -include ${prelude} -Wno-type-limits)
  elseif(src MATCHES "/compat/wifi_credentials_backend_settings\\.c$")
    set(extra -include ${prelude} -Wno-sign-compare)
  elseif(src MATCHES "/shell/wifi/wifi_credentials_shell\\.c$")
    set(extra -include ${prelude} -Wno-format -Wno-unused-parameter)
  # As lib/sensor/sensor.cmake builds the sensor API and "sensor", and
  # lib/nina/nina.cmake the passthrough mode's core.
  elseif(src MATCHES "/compat/zephyr_device\\.c$|/compat/zephyr_sensor_clock\\.c$|/lsm6dso_decoder\\.c$|^lib/sensor/lsm6dso_sensor_contiki\\.c$|/nina_passthrough\\.c$")
    set(extra -include ${prelude})
  elseif(src MATCHES "/sensor_shell_stream\\.c$")
    set(extra -include ${prelude} -Ilib/sensor/shell)
  elseif(src MATCHES "/compat/sensor_default_rtio\\.c$|^lib/sensor/sensor_read_contiki\\.c$|^lib/sensor/shell/sensor_shell\\.c$")
    set(extra -include ${prelude} -Ilib/sensor/shell -Wno-sign-compare -Wno-unused-parameter)
  # As lib/zperf/zperf.cmake builds "zperf" and its iperf3.
  elseif(src MATCHES "^lib/zperf/|/compat/zperf_iperf3\\.c$")
    set(extra -include ${prelude})
  # glibc's mallinfo() is deprecated; newlib's, on the board, is not.
  elseif(src MATCHES "/contiki_kernel_shell\\.c$|/kernel_shell_pico_sdk\\.c$")
    set(extra -Wno-deprecated-declarations)
  endif()
endmacro()

# contiki_test_program(<name> OPTIONS <option>... SOURCES <source>...
#                      [LINK_OPTIONS <option>...])
# One test program from the sources, with the options of the test and
# those of each source.
function(contiki_test_program name)
  cmake_parse_arguments(PARSE_ARGV 1 arg "" "" "OPTIONS;SOURCES;LINK_OPTIONS")
  host_test_program(${name} OPTIONS ${flags} ${arg_OPTIONS} ${strict} EXTRA contiki_extra
    SOURCES ${arg_SOURCES} LINK_OPTIONS ${arg_LINK_OPTIONS})
endfunction()

# The RAM log's start, fault_boot() and the stack check are the test's
# (tests/platform/main.c); their headers from common/compat and lib/compat.
# The NINA passthrough mode's request and check are the shared core's
# (common/drivers/nina/nina_passthrough.c) on the test's watchdog words;
# the linker drops the relay's parts, which the test does not call.
contiki_test_program(platform
  OPTIONS -I../common/compat/include -I../common/compat/port/generic -I../common/compat/port
          -I../common/compat/internal -Ilib/compat -Ilib/fair-mutex
          -I../common/drivers/nina/include -I../common/drivers/nina/port -ffunction-sections
          -fdata-sections
  SOURCES ${kernel} ${platform} ../common/drivers/nina/nina_passthrough.c tests/platform/main.c
  LINK_OPTIONS -Wl,--gc-sections)
host_test(platform TIMEOUT 60 COMMAND platform)

# The levels above the main loop (tests/executor/main.c): the executors,
# wakers and timers of the platform and the queued lock, on the same
# kernel, platform and fakes, with the same headers.
contiki_test_program(executor
  OPTIONS -I../common/compat/include -I../common/compat/port/generic -I../common/compat/port
          -I../common/compat/internal -Ilib/compat -Ilib/fair-mutex
          -I../common/drivers/nina/include
  SOURCES ${kernel} ${platform} lib/fair-mutex/fair_mutex.c tests/executor/main.c)
host_test(executor TIMEOUT 60 COMMAND executor)

# The key-value store: the files and options of
# common/compat/port/pico_sdk/kv.cmake and
# common/services/kv/port/pico_sdk/kv_store.cmake, which the firmware calls
# (contiki/lib/compat/compat.cmake: contiki_common()), on lib/compat's
# primitives and the fake flash; the area's bounds are the board's linker
# symbols.
set(kvinc -Ilib/compat -I${compat}/port/pico_sdk -I${compat}/port/generic -I${compat}/include
  -I${compat}/port -I${compat}/internal -I${common}/chip/rp2040/include
  -I${common}/chip/rp2040/port -I${compat}/subsys/settings/include
  -I${compat}/subsys/settings/src -I${common}/services/kv/include
  -DPICO_FLASH_ASSUME_CORE1_SAFE=1)
set(kvld -no-pie -Wl,--defsym=__kv_start=0x10ffe000 -Wl,--defsym=__kv_end=0x11000000
  -Wl,--defsym=__flash_binary_end=0x10030000)
set(kvsrc ${common}/chip/rp2040/rp2040_flash_kv.c
  ${common}/chip/rp2040/port/pico_sdk/rp2040_flash_kv_os.c ${compat}/zephyr_flash_kv.c
  ${compat}/subsys/settings/src/settings.c ${compat}/subsys/settings/src/settings_store.c
  ${compat}/subsys/settings/src/settings_init.c ${compat}/subsys/settings/src/settings_nvs.c
  ${compat}/subsys/crc/crc8_sw.c ${compat}/subsys/kvss/nvs/nvs.c
  ${common}/services/kv/kv_store.c ${common}/services/kv/port/generic/kv_store_wipe.c
  tests/pico_fake/fake_flash.c)
contiki_test_program(kv
  OPTIONS ${kvinc}
  SOURCES tests/pico_fake/fake_pico.c lib/compat/zephyr_kernel_os.c
          ${compat}/kernel_generic/zephyr_kernel.c ${compat}/kernel_generic/zephyr_mutex.c
          ${kvsrc} tests/kv/main.c
  LINK_OPTIONS ${kvld})
host_test(kv TIMEOUT 60 COMMAND kv)

# The I2C core's register accessors in the host tests go to the simulated
# chip (tests/i2c_dw/sim.c): its register header with the two accesses
# replaced, as the Embassy build's embassy/tools/i2c-dw-ref/build.rs makes
# it.
set(dw ${common}/drivers/i2c_dw)
set(embc ../embassy/tools/i2c-dw-ref/c)
set(hooked ${CMAKE_CURRENT_BINARY_DIR}/hooked)
set(registers ${CMAKE_CURRENT_SOURCE_DIR}/${dw}/internal/i2c_dw_registers.h)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${registers})
file(READ ${registers} text)
set(read "return *(volatile uint32_t *)addr;")
set(write "*(volatile uint32_t *)addr = data;")
foreach(access read write)
  string(LENGTH "${text}" n)
  string(REPLACE "${${access}}" "" rest "${text}")
  string(LENGTH "${rest}" m)
  string(LENGTH "${${access}}" len)
  math(EXPR count "(${n} - ${m}) / ${len}")
  if(NOT count EQUAL 1)
    message(FATAL_ERROR "${registers}: \"${${access}}\" is there ${count} times, not once")
  endif()
endforeach()
string(REPLACE "${read}" "return harness_read32(addr);" text "${text}")
string(REPLACE "${write}" "harness_write32(data, addr);" text "${text}")
set(stdint "#include <stdint.h>\n")
string(FIND "${text}" "${stdint}" at)
if(at LESS 0)
  message(FATAL_ERROR "${registers}: no #include <stdint.h>")
endif()
string(LENGTH "${stdint}" len)
math(EXPR after "${at} + ${len}")
string(SUBSTRING "${text}" 0 ${at} head)
string(SUBSTRING "${text}" ${after} -1 tail)
file(WRITE ${hooked}/i2c_dw_registers_hooked.h.new "${head}${stdint}\nuint32_t harness_read32(uintptr_t addr);\nvoid harness_write32(uint32_t data, uintptr_t addr);\n${tail}")
file(COPY_FILE ${hooked}/i2c_dw_registers_hooked.h.new ${hooked}/i2c_dw_registers_hooked.h
  ONLY_IF_DIFFERENT)

# The shell: the include directories and definitions of
# lib/compat/compat.cmake and lib/shell/shell.cmake (the board's
# per-source directories of kernel_shell.c and kernel_shell_pico_sdk.c for
# all: the test's kernel_shell_os_impl.h first), the TIMER's read of the
# fakes (tests/pico_fake/rp2040_timer_us.h) before common/chip's.  The
# output functions are wrapped as on the board: pico_stdio's
# (tests/pico_fake/fake_stdio.c) and newlib's stream functions
# (common/compat/port/pico_sdk/stdio_wrap.c).  The stack check's stack and
# malloc()'s bound are the test's (tests/console/main.c), and so is the
# fatal error exit's common part (fault.c, whose HardFault handler is the
# board's assembly), which the test stands in for; the key-value store is
# the kv test's, on the fake flash.  I2C0 is the firmware's (lib/i2c-dw,
# with "i2c" and "i2c_dma") on the simulated chip of the I2C tests
# (tests/i2c_dw), whose progress runs in the fakes' WFI, and so is the
# LSM6DSOX's start (lib/lsm6dso, with ST's register driver) and its
# acquisition (lib/imu: the task, "imu", with the shared parts of the IMU
# service); INT1's GPIO is the test's.  The NINA's driver (lib/nina, with
# "nina") and Wi-Fi (lib/wifi with the shared files of lib/wifi/
# wifi.cmake: "wifi", "wifi cred", "ifconfig", the stored credentials, the
# automatic connection) are the firmware's, on a board whose module never
# answers (tests/console/fake_nina.c).  The MQTT transport (lib/mqtt) and
# the time synchronization (lib/time-sync, with "ntp") are the firmware's,
# on the test's sockets (tests/console/fake_sock.c) in place of lib/sock,
# which tests/sock compares with the other builds'.
set(lsm ${common}/drivers/lsm6dso)
set(st ${lsm}/lsm6dso_STdC)
set(imu ${common}/services/imu)
set(nina ${common}/drivers/nina)
set(wifiopts -I${compat}/net_offload/include -Ilib/nina -Ilib/nina/include -I${nina}/include
  -I${nina}/internal -I${nina}/port -Ilib/wifi/include -I${common}/services/wifi_profile/include
  -DCONFIG_WIFI_CREDENTIALS=1 -DCONFIG_WIFI_PROFILE=1)
set(wifisrc lib/nina/nina_proto_pt.c lib/nina/nina_wait_pt.c lib/nina/nina_wifi_pt.c
  lib/nina/nina_os_contiki.c lib/nina/shell/nina_shell.c lib/wifi/net_mgmt.c
  lib/wifi/nina_net.c lib/wifi/wifi_mgmt.c lib/wifi/wifi_profile.c
  lib/wifi/shell/wifi_shell.c ${compat}/net_offload/zephyr_net_if.c
  ${compat}/zephyr_wifi_utils.c ${compat}/wifi_credentials.c
  ${compat}/wifi_credentials_backend_settings.c ${common}/shell/wifi/wifi_credentials_shell.c
  ${common}/shell/net/ifconfig_shell.c)
set(wraps)
foreach(f printf vprintf puts putchar fputs fwrite fputc putc fprintf vfprintf fflush)
  list(APPEND wraps -Wl,--wrap=${f})
endforeach()
contiki_test_program(console
  OPTIONS -Itests/console ${wifiopts} -Ilib/i2c-dw -Ilib/i2c-dw/include -Ilib/fair-mutex
          -I${hooked} -I${dw} -I${dw}/include -I${dw}/internal -I${dw}/port -Itests/i2c_dw
          -Ilib/lsm6dso -Ilib/lsm6dso/include -I${lsm}/include -I${lsm}/internal -I${lsm}/port
          -I${st} -Ilib/imu/include -I${imu}/include -I${imu}/internal -Ilib/mqtt/include
          -Ilib/sock/include -Ilib/time-sync/include -I${common}/services/time_sync/include
          -I${compat}/libc_net/include -DCONFIG_APP_IMU=1 -Ilib/sensor/include
          -I${lsm}/port/zephyr -DCONFIG_APP_SENSOR=1 -Ilib/shell/include -Ilib/compat
          -I${compat}/port/pico_sdk -I${compat}/port/generic -I${compat}/include
          -I${compat}/port -I${compat}/internal -I${compat}/lib/utils/getopt
          -I${common}/shell/kernel/port -I${common}/shell/kernel/include -Ilib/shell
          -I${common}/app -Ilib/zperf/include ${kvinc} -DCONFIG_KV_STORE=1
          -DZ_SHELL_CMD_ROOT_GLOBAL -DCONFIG_GETOPT_LONG=1 -DPICO_STDOUT_MUTEX=0
          [[-DCONTIKI_NG_RELEASE="test"]] -U_FORTIFY_SOURCE -ffunction-sections
          -fdata-sections
  SOURCES ${kernel} ${os}/sys/stack-check.c ${platform} tests/pico_fake/fake_stdio.c
          lib/compat/zephyr_kernel_os.c ${compat}/kernel_generic/zephyr_kernel.c
          ${compat}/kernel_generic/zephyr_mutex.c ${compat}/port/pico_sdk/zephyr_sys_clock.c
          ${compat}/port/pico_sdk/zephyr_hwinfo.c ${compat}/shell_engine/cli.c
          ${compat}/shell_engine/getopt_state.c ${compat}/shell_engine/shell_console.c
          ${compat}/shell_engine/shell_engine.c ${compat}/shell_engine/shell_argv.c
          ${compat}/port/pico_sdk/shell_stdio.c ${compat}/port/pico_sdk/stdio_wrap.c
          ${compat}/log/log_ram.c ${compat}/log/log_ring.c ${compat}/log/fault_record.c
          lib/compat/fault_os.c ${kvsrc} ${common}/shell/kv/kv_shell.c
          ${compat}/lib/utils/hex.c ${compat}/shell_cmd/zshell.c ${compat}/shell_cmd/subcmd.c
          ${compat}/subsys/portability/posix/c_lib_ext/fnmatch.c
          ${compat}/lib/utils/getopt/getopt.c ${compat}/lib/utils/getopt/getopt_long.c
          lib/shell/shell_session.c lib/shell/contiki_kernel_shell.c
          lib/shell/kernel_shell_restart.c lib/shell/kernel_shell_pico_sdk_os.c
          ${common}/shell/kernel/kernel_shell.c
          ${common}/shell/kernel/port/pico_sdk/kernel_shell_pico_sdk.c
          ${common}/shell/dmesg/dmesg_shell.c ${common}/app/app_main.c
          app/usb-console/src/console.c app/usb-console/src/commands.c
          tests/i2c_dw/contiki_core.c ${embc}/harness.c tests/i2c_dw/sim.c
          lib/fair-mutex/fair_mutex.c lib/i2c-dw/shell/i2c_shell.c
          ${common}/shell/i2c_dma/i2c_dma_shell.c ${lsm}/lsm6dso.c ${lsm}/lsm6dso_fifo.c
          ${lsm}/lsm6dso_cal.c ${lsm}/lsm6dso_stream.c ${st}/lsm6dso_reg.c
          lib/lsm6dso/lsm6dso_board.c lib/lsm6dso/lsm6dso_bus.c lib/lsm6dso/lsm6dso_pt.c
          lib/lsm6dso/lsm6dso_fifo_pt.c lib/lsm6dso/lsm6dso_stream_pt.c
          ${imu}/internal/imu_raw_batch.c ${imu}/internal/imu_raw_packet.c ${imu}/imu_raw_time.c
          ${imu}/internal/imu_tick_clock.c ${imu}/internal/imu_raw_queue.c
          ${imu}/imu_cal_codec.c ${compat}/libc_net/inet.c lib/imu/imu_stream.c
          lib/imu/imu_cal.c lib/imu/shell/imu_shell.c lib/mqtt/imu_raw_mqtt.c
          lib/mqtt/mqtt_min_contiki.c ${imu}/imu_raw_status.c ${imu}/internal/mqtt_min.c
          lib/time-sync/time_sync.c lib/time-sync/time_sync_net.c
          ${common}/services/time_sync/internal/time_offset.c ${common}/shell/ntp/ntp_shell.c
          ${compat}/zephyr_device.c ${compat}/sensor_default_rtio.c
          ${compat}/zephyr_sensor_clock.c ${lsm}/port/zephyr/lsm6dso_decoder.c
          lib/sensor/lsm6dso_sensor_contiki.c lib/sensor/sensor_read_contiki.c
          lib/sensor/shell/sensor_shell.c lib/sensor/shell/sensor_shell_stream.c
          ${nina}/nina_passthrough.c lib/telnet/telnet.c lib/zperf/zperf_iperf3_pt.c
          lib/zperf/shell/zperf_shell.c ${compat}/zperf_iperf3.c ${wifisrc}
          tests/console/fake_nina.c tests/console/fake_sock.c tests/console/fake_usb.c
          tests/console/main.c
  LINK_OPTIONS -Wl,--gc-sections -Wl,--defsym=_stack=test_stack
               -Wl,--defsym=_stack_origin=test_stack+256 -Wl,--defsym=__StackBottom=test_stack
               -Wl,--defsym=__StackLimit=test_heap+1000 ${kvld} ${wraps})
host_test(console TIMEOUT 60 COMMAND console)

# Wi-Fi (contiki/tests/wifi): lib/wifi and the NINA driver's Wi-Fi
# operations (lib/nina/nina_wifi_pt.c, nina_os_contiki.c, "nina") with the
# shared files of lib/wifi/wifi.cmake, as the firmware compiles them, on
# the store over the fake flash, the platform's executors and timers, a
# shell session, and a fake module (the test's nina_proto_request_pt() and
# the rest of nina_proto_pt.c), with the inputs and the expected text of
# the FreeRTOS build's test (freertos/tests/wifi).  A scan that never ends
# gives up after 1 s here, as there (10 s on the board).  The output
# functions are wrapped as in the console test.
set(wifitest ${wifisrc})
list(REMOVE_ITEM wifitest lib/nina/nina_proto_pt.c lib/nina/nina_wait_pt.c)
contiki_test_program(wifi
  OPTIONS -Itests/wifi ${wifiopts} -Ilib/fair-mutex -Ilib/shell/include -Ilib/shell
          -I${compat}/libc_net/include -I${compat}/lib/utils/getopt ${kvinc}
          -DZ_SHELL_CMD_ROOT_GLOBAL -DCONFIG_GETOPT_LONG=1 -DNINA_SCAN_WAIT_MS=1000
          -U_FORTIFY_SOURCE -ffunction-sections -fdata-sections
  SOURCES ${kernel} platform/executor.c platform/wtimer.c platform/clock.c
          platform/int-master.c tests/pico_fake/fake_pico.c tests/pico_fake/fake_stdio.c
          ${compat}/port/pico_sdk/shell_stdio.c ${compat}/port/pico_sdk/stdio_wrap.c
          lib/compat/zephyr_kernel_os.c ${compat}/kernel_generic/zephyr_kernel.c
          ${compat}/kernel_generic/zephyr_mutex.c ${compat}/shell_engine/cli.c
          ${compat}/shell_engine/getopt_state.c ${compat}/shell_engine/shell_console.c
          ${compat}/shell_engine/shell_engine.c ${compat}/shell_engine/shell_argv.c
          ${compat}/shell_cmd/zshell.c ${compat}/shell_cmd/subcmd.c
          ${compat}/subsys/portability/posix/c_lib_ext/fnmatch.c
          ${compat}/lib/utils/getopt/getopt.c ${compat}/lib/utils/getopt/getopt_long.c
          lib/shell/shell_session.c ${kvsrc} lib/fair-mutex/fair_mutex.c
          ${compat}/libc_net/inet.c ${wifitest} tests/wifi/main.c
  LINK_OPTIONS -Wl,--gc-sections ${kvld} ${wraps})
host_test(wifi TIMEOUT 60 COMMAND wifi)

# I2C0 (contiki/tests/i2c_dw): the firmware's driver (lib/i2c-dw: the
# shared core with this build's boundary and protothreads, on the
# platform's executors, timers and wakers and the queued lock) against the
# shared core with blocking waits as the Embassy build's differential
# tests build it (embassy/tools/i2c-dw-ref/c, as it is), on the same
# simulated chip (tests/i2c_dw/sim.c, a C port of that tool's sim.rs) with
# the same scenarios: the two transcripts (every register access and DMA
# call with its time, the bus, the results, the bytes read, the DMA
# counters, the quarantine, the log) must be the same.
contiki_test_program(i2c_ref
  OPTIONS -I${embc}/include -I${hooked} -I${dw}/include -I${dw}/internal -I${dw}/port
          -Itests/i2c_dw
  SOURCES ${dw}/i2c_dw.c ${embc}/harness.c tests/i2c_dw/sim.c tests/i2c_dw/scenarios.c
          tests/i2c_dw/ref.c tests/pico_fake/fake_pico.c)
contiki_test_program(i2c_contiki
  OPTIONS -Ilib/i2c-dw -Ilib/i2c-dw/include -Ilib/fair-mutex -I${embc}/include -I${hooked}
          -I${dw} -I${dw}/include -I${dw}/internal -I${dw}/port -I${compat}/include
          -I${compat}/port/generic -Ilib/compat -Itests/i2c_dw
  SOURCES tests/i2c_dw/contiki_core.c ${embc}/harness.c tests/i2c_dw/sim.c
          tests/i2c_dw/scenarios.c tests/i2c_dw/contiki.c platform/executor.c
          platform/wtimer.c lib/fair-mutex/fair_mutex.c ${os}/sys/process.c
          tests/pico_fake/fake_pico.c)
foreach(name i2c_ref i2c_contiki)
  host_test_transcript(${name} TIMEOUT 600)
endforeach()
host_test_same(i2c_same i2c_ref i2c_contiki)

# The LSM6DSOX (contiki/tests/lsm6dso): the firmware's driver (lib/lsm6dso:
# the shared core and stream with this build's protothreads and the bus
# that replays ST's functions, on the queued lock), with the test's
# boundary (tests/lsm6dso/contiki/lsm6dso_os_impl.h) and an I2C0 that does
# each transfer at once, against the shared core and stream with blocking
# waits as the Embassy build's bus traffic test builds them
# (embassy/tools/lsm6dso-ref/c/traffic_harness.c and c/traffic, as they
# are), on the same simulated chip (tests/lsm6dso/chip.c, a C port of that
# tool's chip.rs) with the same scenarios: the two transcripts (every bus
# transfer with its bank, register, bytes and result, the waits, the
# clocks, INT1, the calibration's lookups, the batches and ends, the
# results) must be the same.
set(embl ../embassy/tools/lsm6dso-ref/c)
contiki_test_program(lsm6dso_ref
  OPTIONS -Itests/lsm6dso -I${embl}/traffic -I${lsm} -I${lsm}/include -I${lsm}/internal
          -I${lsm}/port -I${st}
  SOURCES ${embl}/traffic_harness.c ${lsm}/lsm6dso_fifo.c ${lsm}/lsm6dso_cal.c
          ${st}/lsm6dso_reg.c tests/lsm6dso/chip.c tests/lsm6dso/scenarios.c
          tests/lsm6dso/ref.c)
contiki_test_program(lsm6dso_contiki
  OPTIONS -Itests/lsm6dso/contiki -Itests/lsm6dso -Ilib/lsm6dso -Ilib/lsm6dso/include
          -I${lsm}/include -I${lsm}/internal -I${lsm}/port -I${st} -Ilib/i2c-dw/include
          -Ilib/fair-mutex -I${compat}/include -I${compat}/port/generic -I${compat}/port
          -I${compat}/internal -Ilib/compat
  SOURCES ${lsm}/lsm6dso.c ${lsm}/lsm6dso_fifo.c ${lsm}/lsm6dso_cal.c ${lsm}/lsm6dso_stream.c
          ${st}/lsm6dso_reg.c lib/lsm6dso/lsm6dso_bus.c lib/lsm6dso/lsm6dso_pt.c
          lib/lsm6dso/lsm6dso_fifo_pt.c lib/lsm6dso/lsm6dso_stream_pt.c
          lib/fair-mutex/fair_mutex.c platform/executor.c platform/wtimer.c
          ${os}/sys/process.c tests/pico_fake/fake_pico.c tests/lsm6dso/chip.c
          tests/lsm6dso/scenarios.c tests/lsm6dso/contiki.c)
foreach(name lsm6dso_ref lsm6dso_contiki)
  host_test_transcript(${name} TIMEOUT 600)
endforeach()
host_test_same(lsm6dso_same lsm6dso_ref lsm6dso_contiki)

# The NINA-W102, the sockets, the time synchronization, the MQTT transport,
# Telnet and zperf (contiki/tests/<part>/run.sh, their own scripts).
foreach(part nina sock time_sync mqtt telnet zperf)
  host_test(${part} COMMAND tests/${part}/run.sh)
endforeach()
