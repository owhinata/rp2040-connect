# SPDX-License-Identifier: MIT
# The ThreadX build's host tests, with the host's cc and CTest
# (common/tests/host_tests.cmake; read by threadx/CMakeLists.txt with the
# preset host-tests):
#
#   cd threadx
#   cmake --workflow --preset host-tests     configure, build and run them
#   ctest --preset host-tests -V             also show the tests' output
#
# - common: the tests of the sources shared with the other builds
#   (common/tests/run.sh).
# - zephyr_kernel_os_impl: the ThreadX part of the Zephyr compatibility
#   layer's kernel (common/compat/port/threadx/zephyr_kernel_os_impl.h, the
#   primitives of the generic kernel part, common/compat/kernel_generic)
#   reads no header of the layer; the build compiles it alone, with
#   ThreadX's headers and its port header only.
# - zephyr_kernel_test: the test of the layer's kernel part (the generic
#   one, on the ThreadX primitives; common/tests/zephyr_kernel/
#   zephyr_kernel_test.c on its kernel_generic/zephyr_kernel_test_os.h and
#   threadx/tests/compat/zephyr_kernel_test_os_impl.h) on ThreadX's Linux
#   port, which is in ThreadX's tree (ports/linux/gnu; threadx/tests/compat,
#   with its tx_user.h).
# - i2c_dw_i2c0, i2c_dw_i2c1, nina: on the same port, the shared drivers'
#   ThreadX bindings under the FreeRTOS build's tests of their bindings,
#   which are the same for both kernels: I2C0's and I2C1's
#   (common/drivers/i2c_dw/port/threadx, freertos/tests/i2c_dw/main.c on
#   threadx/tests/i2c_dw) and the NINA's (common/drivers/nina/port/threadx,
#   freertos/tests/nina/main.c on threadx/tests/nina), their interrupt
#   handlers on a Linux thread of the tests (threadx/tests/i2c_dw/
#   tx_test_isr.c).
#
# Needs threadx/threadx (fetched at the configuration when missing by
# threadx/threadx.cmake) and the host's cc with POSIX threads.  The tests on
# the Linux port depend on the host's scheduling and fail rarely on a
# loaded host: run them again to tell.  They run one at a time, and
# "common" (which compiles on every CPU) not beside them (the resource
# threadx_linux_port; the port puts each process on one CPU, which may be
# another test's).

include(${CMAKE_CURRENT_LIST_DIR}/../../common/tests/host_tests.cmake)
include(${CMAKE_CURRENT_LIST_DIR}/../threadx.cmake)

set(tx ${THREADX_PATH})
set(linux ${tx}/ports/linux/gnu)

host_test_common()
set_tests_properties(common PROPERTIES RESOURCE_LOCK threadx_linux_port)

# ThreadX's options: the test's tx_user.h; the Linux port keeps the process
# on one CPU (TX_LINUX_MULTI_CORE, with _GNU_SOURCE), as its example build
# does.
set(txdefs -DTX_INCLUDE_USER_DEFINE_FILE -D_GNU_SOURCE -DTX_LINUX_MULTI_CORE)
set(txinc -I${CMAKE_CURRENT_SOURCE_DIR}/tests/compat -I${tx}/common/inc -I${linux}/inc)
# The test's port header and tx_user.h first, then the layer (ThreadX's part
# with the board's priorities_os.h, common/compat/port/threadx, the parts
# for an OS without its own <zephyr/sys/clock.h> and <zephyr/sys/__assert.h>
# with the generic kernel part's zephyr_os.h and default
# zephyr_os_atomic.h, common/compat/port/generic, then the layer's headers,
# common/compat/include, port and internal) and ThreadX.
set(kgen ../common/compat/kernel_generic)
set(inc -Itests/compat -I../common/compat/port/threadx -I../common/compat/port/generic
  -I../common/compat/include -I../common/compat/port -I../common/compat/internal
  -I${tx}/common/inc -I${linux}/inc)
set(flags -std=gnu11 -O2 -g -pthread ${txdefs})
set(strict -Wall -Wextra -Werror)
set(link -pthread)

# The ThreadX part reads no header of the layer: it compiles with ThreadX's
# and its own include paths only (the build), and no file of it includes a
# header <zephyr/...> (the test).
file(CONFIGURE OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/impl_alone.c
  CONTENT "#include \"zephyr_kernel_os_impl.h\"\n")
host_test_objects(zephyr_kernel_os_impl
  OPTIONS ${flags} ${strict} -Itests/compat -I../common/compat/port/threadx
          -I${tx}/common/inc -I${linux}/inc
  SOURCES ${CMAKE_CURRENT_BINARY_DIR}/impl_alone.c)
host_test(zephyr_kernel_os_impl COMMAND sh -c
  [[if grep -n '#include <zephyr/' ../common/compat/port/threadx/*.h ../common/compat/port/threadx/*.c; then
      echo 'the ThreadX part of the layer reads a header of the layer'; exit 1
    fi]])

# The kernel and its Linux port, as they are (no warnings checked), in an
# archive: the link takes the services used.
file(GLOB txsrcs ${tx}/common/src/*.c ${linux}/src/*.c)
add_library(threadx_kernel STATIC ${txsrcs})
target_compile_options(threadx_kernel PRIVATE ${flags} -w ${txinc})

# The layer's objects, shared by the tests below.
host_test_objects(layer OPTIONS ${flags} ${strict} ${inc}
  SOURCES ../common/compat/zephyr_init.c ../common/compat/zephyr_work.c
          ../common/compat/zephyr_rtio_workq.c)
host_test_objects(kernel
  OPTIONS ${flags} ${strict} ${inc} -I../common/tests/zephyr_kernel
          -I../common/tests/zephyr_kernel/kernel_generic
  SOURCES ${kgen}/zephyr_kernel.c ${kgen}/zephyr_mutex.c
          ../common/compat/port/threadx/zephyr_kernel_os.c)

host_test_program(zephyr_kernel_test
  OPTIONS ${flags} ${strict} ${inc} -I../common/tests/zephyr_kernel
          -I../common/tests/zephyr_kernel/kernel_generic
  SOURCES ../common/tests/zephyr_kernel/zephyr_kernel_test.c tests/compat/main.c
  OBJECTS layer kernel
  LIBRARIES threadx_kernel
  LINK_OPTIONS ${link})
host_test(zephyr_kernel_test TIMEOUT 120 COMMAND zephyr_kernel_test)
set_tests_properties(zephyr_kernel_test PROPERTIES RESOURCE_LOCK threadx_linux_port)

# I2C0 and I2C1 (threadx/tests/i2c_dw): the shared core's ThreadX binding
# (common/drivers/i2c_dw/port/threadx/i2c_dw_os_impl.h) under the FreeRTOS
# build's test of the binding, freertos/tests/i2c_dw/main.c, which is the
# same for both kernels (its fakes of the Pico SDK and of the controllers'
# and the DMA's registers, the devices i2c0 and i2c1 of
# port/pico_sdk/i2c_dw_instance.h, the DMA reads' channels, the "i2c"
# command), on ThreadX's part of the test (tests/i2c_dw/i2c_dw_test_os.c:
# the threads of the layer, the interrupt handlers of
# tests/i2c_dw/tx_test_isr.c, the binding's own checks), with the same
# options and warnings as freertos/tests/host_tests.cmake builds it.
# Twice: i2c0 only, and with CONFIG_I2C_DW_I2C1.
set(i2cdir ../common/drivers/i2c_dw)
set(frtest ../freertos/tests/i2c_dw)
set(scmd ../common/compat/shell_cmd)
set(i2cinc -I${frtest}/pico_fake -I${i2cdir} -I${i2cdir}/include -I${i2cdir}/internal
  -I${i2cdir}/port -I${i2cdir}/port/threadx -I${i2cdir}/port/pico_sdk)
macro(i2c_extra)
  if(src MATCHES "/i2c_dw_core\\.c$")
    set(extra -include ../common/compat/port/generic/common_prelude.h)
  elseif(src MATCHES "/i2c_shell\\.c$")
    set(extra -include ../common/compat/port/generic/common_prelude.h -Wno-sign-compare
      -Wno-unused-parameter -DCONFIG_I2C_SHELL_BUFFER_SIZE=64 -DCONFIG_LOG_DEFAULT_LEVEL=3)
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
  # (main.c), and gives a semaphore right before a wait's call into ThreadX
  # (i2c_dw_test_os.c).
  host_test_program(i2c_dw_${variant}
    OPTIONS ${flags} ${strict} ${i2cdefs} -I${frtest} -I../common/compat/port/generic
            -I../common/compat/include -DZ_SHELL_CMD_ROOT_GLOBAL ${i2cinc} ${inc}
    EXTRA i2c_extra
    SOURCES ${i2cdir}/port/pico_sdk/i2c_dw_dma_os_rp2040.c ${frtest}/main.c
            tests/i2c_dw/i2c_dw_test_os.c tests/i2c_dw/tx_test_isr.c ${frtest}/i2c_dw_core.c
            ../common/shell/i2c/i2c_shell.c ${scmd}/zshell.c ${scmd}/subcmd.c
            ../common/compat/zephyr_device.c
            ../common/compat/subsys/portability/posix/c_lib_ext/fnmatch.c
    OBJECTS layer kernel
    LIBRARIES threadx_kernel
    LINK_OPTIONS ${link} -Wl,--wrap=i2c_dw_dma_os_stop -Wl,--wrap=_txe_semaphore_get)
  host_test(i2c_dw_${variant} TIMEOUT 120 COMMAND i2c_dw_${variant})
  set_tests_properties(i2c_dw_${variant} PROPERTIES RESOURCE_LOCK threadx_linux_port)
endforeach()

# The NINA link (threadx/tests/nina): the core's ThreadX binding
# (common/drivers/nina/port/threadx: nina_os.c with its waits on READY's and
# the IRQ line's edge interrupts, and nina_bus_dma_os_impl.h, the wait of
# the long transfers by DMA of port/pico_sdk/nina_bus_dma_rp2040.c) with
# nina_bus_rp2040.c, under the shared core (nina_proto.c and nina_wait.c,
# with the prelude), under the FreeRTOS build's test of the binding,
# freertos/tests/nina/main.c, which is the same for both kernels (its fakes
# of the Pico SDK, the module, the DMA's engine), on ThreadX's part of the
# test (tests/nina/nina_test_os.c: ThreadX threads, the interrupt handlers
# of tests/i2c_dw/tx_test_isr.c, the binding's own checks), on ThreadX
# alone (no compatibility layer).  At ThreadX's 1 ms tick (the binding
# accepts no other); the tick count starts 5 s before it wraps
# (tests/nina/nina_test_os.c) and the fake TIMER 4.5 s before its low word
# wraps.
set(ninadir ../common/drivers/nina)
set(frnina ../freertos/tests/nina)
macro(nina_extra)
  if(src MATCHES "^${ninadir}/internal/nina_.*\\.c$")
    set(extra -include ../common/compat/port/generic/common_prelude.h)
  endif()
endmacro()
# The windows before the waits' blocks (tests/nina/nina_test_os.c).
host_test_program(nina
  OPTIONS ${flags} ${strict} -I${frnina}/pico_fake -I${frnina}/log_fake -I${frnina}
          -I${ninadir}/include -I${ninadir}/internal -I${ninadir}/port
          -I${ninadir}/port/threadx -I${ninadir}/port/pico_sdk -Itests/i2c_dw ${txinc}
          "-DTEST_TIMER_START_US=((UINT64_C(1) << 32) - 4500000)"
  EXTRA nina_extra
  SOURCES ${ninadir}/port/pico_sdk/nina_bus_rp2040.c ${ninadir}/port/pico_sdk/nina_bus_dma_rp2040.c
          ${ninadir}/port/threadx/nina_os.c ${frnina}/main.c tests/nina/nina_test_os.c
          tests/i2c_dw/tx_test_isr.c ${ninadir}/internal/nina_proto.c
          ${ninadir}/internal/nina_wait.c
  LIBRARIES threadx_kernel
  LINK_OPTIONS ${link} -Wl,--wrap=_txe_semaphore_get)
host_test(nina TIMEOUT 120 COMMAND nina)
set_tests_properties(nina PROPERTIES RESOURCE_LOCK threadx_linux_port)
