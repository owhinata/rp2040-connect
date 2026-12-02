# SPDX-License-Identifier: Apache-2.0
# The sensor API and the "sensor" command of the Contiki-NG build
# (include/sensor_contiki.h):
#
#   contiki_sensor(<target>)
#
# after contiki_lsm6dso() and contiki_shell().  It adds:
#
# - the LSM6DSOX's binding to the sensor API and the devices i2c0 and
#   lsm6dsox (lsm6dso_sensor_contiki.c), and the single read as a
#   protothread (sensor_read_contiki.c, the copy of the sensor API's
#   fallback);
# - the command (shell/sensor_shell.c, the copy of common/shell/sensor/
#   sensor_shell.c, root z_shell_root_sensor for the application's table)
#   and "sensor stream" with its task and printing process
#   (shell/sensor_shell_stream.c, the copy of common/compat/
#   sensor_shell_stream.c);
# - the shared files as they are: the Zephyr layer's devices
#   (common/compat/zephyr_device.c, without gpio0: CONFIG_LSM6DSO_STREAM is
#   not set, the stream is contiki/lib/lsm6dso's), the default decoder of
#   the sensor API (common/compat/sensor_default_rtio.c; its iodev and
#   fallback, which need RTIO, are not referenced and the linker drops
#   them), the sensor clock on the TIMER (common/compat/
#   zephyr_sensor_clock.c) and the LSM6DSO's decoder
#   (common/drivers/lsm6dso/port/zephyr/lsm6dso_decoder.c, with the reader
#   of a batch's header, lsm6dso_fifo_buffer_words()).
#
# Each source is compiled with the prelude of the shared sources
# (common_prelude.h).  The Zephyr code keeps its comparisons of signed with
# unsigned and unused parameters (sensor_shell.c, sensor_default_rtio.c,
# the fallback's copy), which -Wextra reports: those warnings are off for
# these files only, as in the other builds.

get_filename_component(CONTIKI_SENSOR_DIR ${CMAKE_CURRENT_LIST_DIR} ABSOLUTE)

function(contiki_sensor target)
  set(lsm6dso_dir ${CONTIKI_COMMON_DIR}/drivers/lsm6dso)
  set(shared_sources
    ${CONTIKI_COMMON_DIR}/compat/zephyr_device.c
    ${CONTIKI_COMMON_DIR}/compat/sensor_default_rtio.c
    ${CONTIKI_COMMON_DIR}/compat/zephyr_sensor_clock.c
    ${lsm6dso_dir}/port/zephyr/lsm6dso_decoder.c
  )
  set(sources
    ${CONTIKI_SENSOR_DIR}/lsm6dso_sensor_contiki.c
    ${CONTIKI_SENSOR_DIR}/sensor_read_contiki.c
    ${CONTIKI_SENSOR_DIR}/shell/sensor_shell.c
    ${CONTIKI_SENSOR_DIR}/shell/sensor_shell_stream.c
  )
  target_sources(${target} PRIVATE ${shared_sources} ${sources})

  target_include_directories(${target} PRIVATE
    ${CONTIKI_SENSOR_DIR}/include
    ${lsm6dso_dir}/port/zephyr
  )
  set_property(SOURCE ${CONTIKI_SENSOR_DIR}/shell/sensor_shell.c
    ${CONTIKI_SENSOR_DIR}/shell/sensor_shell_stream.c
    APPEND PROPERTY INCLUDE_DIRECTORIES ${CONTIKI_SENSOR_DIR}/shell
  )

  target_compile_definitions(${target} PRIVATE
    CONFIG_APP_SENSOR=1
  )

  set_property(SOURCE ${shared_sources} ${sources}
    APPEND PROPERTY COMPILE_OPTIONS -Wall -Wextra -Werror -include ${CONTIKI_COMMON_PRELUDE}
  )
  set_property(SOURCE ${CONTIKI_SENSOR_DIR}/shell/sensor_shell.c
    ${CONTIKI_COMMON_DIR}/compat/sensor_default_rtio.c
    ${CONTIKI_SENSOR_DIR}/sensor_read_contiki.c
    APPEND PROPERTY COMPILE_OPTIONS -Wno-sign-compare -Wno-unused-parameter
  )
endfunction()
