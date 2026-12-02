# SPDX-License-Identifier: Apache-2.0
# The LSM6DSOX of the Contiki-NG build (include/lsm6dso_contiki.h).
# include() this file from the application's CMakeLists.txt, then call
#
#   contiki_lsm6dso(<target>)
#
# after contiki_i2c_dw() (contiki/lib/i2c-dw/i2c_dw.cmake).  It adds:
#
# - the shared driver's core, FIFO words, calibration and stream as they
#   are (common/drivers/lsm6dso: lsm6dso.c, lsm6dso_fifo.c, lsm6dso_cal.c,
#   lsm6dso_stream.c, with the prelude of the shared sources, as
#   common/drivers/lsm6dso/port/pico_sdk/lsm6dso.cmake compiles them), on
#   this directory's boundary (lsm6dso_os_impl.h, lsm6dso_stream_req_impl.h);
#   of them only what does not wait is called;
# - ST's register driver as it is (lsm6dso_reg.c, fetched by
#   common/drivers/lsm6dso/lsm6dso_STdC.cmake when missing; -w as the other
#   builds);
# - the protothread copies of what waits (lsm6dso_pt.c: the configuration;
#   lsm6dso_fifo_pt.c: the reads of a running FIFO, apart so that only they
#   run from RAM; lsm6dso_stream_pt.c: the stream's step),
#   the bus that replays ST's functions (lsm6dso_bus.c), the device and INT1
#   (lsm6dso_board.c) with the GPIO interrupt of the other builds on the
#   Pico SDK (common/compat/port/pico_sdk/gpio_os_rp2040.c, as it is).
#
# The application runs lsm6dso_contiki_initialize() once at the start,
# after I2C0's.  Every source but ST's is compiled with -Wall -Wextra
# -Werror.

get_filename_component(CONTIKI_LSM6DSO_DIR ${CMAKE_CURRENT_LIST_DIR} ABSOLUTE)

function(contiki_lsm6dso target)
  set(lsm6dso_dir ${CONTIKI_COMMON_DIR}/drivers/lsm6dso)
  include(${lsm6dso_dir}/lsm6dso_STdC.cmake)
  set(shared_sources
    ${lsm6dso_dir}/lsm6dso.c
    ${lsm6dso_dir}/lsm6dso_fifo.c
    ${lsm6dso_dir}/lsm6dso_cal.c
    ${lsm6dso_dir}/lsm6dso_stream.c
  )
  set(sources
    ${CONTIKI_LSM6DSO_DIR}/lsm6dso_board.c
    ${CONTIKI_LSM6DSO_DIR}/lsm6dso_bus.c
    ${CONTIKI_LSM6DSO_DIR}/lsm6dso_pt.c
    ${CONTIKI_LSM6DSO_DIR}/lsm6dso_fifo_pt.c
    ${CONTIKI_LSM6DSO_DIR}/lsm6dso_stream_pt.c
    ${CONTIKI_COMMON_DIR}/compat/port/pico_sdk/gpio_os_rp2040.c
  )
  target_sources(${target} PRIVATE ${shared_sources} ${sources}
    ${LSM6DSO_STDC_DIR}/lsm6dso_reg.c
  )

  # This directory first (the boundary's two headers), then the driver's
  # include/, internal/ and port/ (lsm6dso_os.h, lsm6dso_stream_req.h).
  target_include_directories(${target} PRIVATE
    ${CONTIKI_LSM6DSO_DIR}
    ${CONTIKI_LSM6DSO_DIR}/include
    ${lsm6dso_dir}/include
    ${lsm6dso_dir}/internal
    ${lsm6dso_dir}/port
    ${LSM6DSO_STDC_DIR}
  )

  set_property(SOURCE ${shared_sources} ${sources}
    APPEND PROPERTY COMPILE_OPTIONS -Wall -Wextra -Werror
  )
  set_property(SOURCE ${shared_sources} ${CONTIKI_LSM6DSO_DIR}/lsm6dso_board.c
    ${CONTIKI_LSM6DSO_DIR}/lsm6dso_pt.c ${CONTIKI_LSM6DSO_DIR}/lsm6dso_fifo_pt.c
    ${CONTIKI_LSM6DSO_DIR}/lsm6dso_stream_pt.c
    APPEND PROPERTY COMPILE_OPTIONS -include ${CONTIKI_COMMON_PRELUDE}
  )
  set_source_files_properties(${LSM6DSO_STDC_DIR}/lsm6dso_reg.c PROPERTIES
    COMPILE_OPTIONS "-w"
  )

  target_link_libraries(${target}
    hardware_gpio
    hardware_irq
  )
endfunction()
