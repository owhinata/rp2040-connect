# ##############################################################################
# nuttx/drivers/lsm6dso/CMakeLists.txt
#
# SPDX-License-Identifier: MIT
#
# The LSM6DSOX driver of common/drivers/lsm6dso: its core and the Zephyr
# binding in port/zephyr, on the compatibility layer (with the prelude), as in
# the Zephyr build's module; ST's glue (common/drivers/stmemsc) and ST's
# register driver (lsm6dso_reg.c in LSM6DSO_STDC_DIR, fetched by
# common/drivers/lsm6dso/lsm6dso_STdC.cmake), without the prelude.
# port/nuttx comes before port/zephyr for this build's lsm6dso_instance.h.
# ##############################################################################

set(LSM6DSO ${COMMON}/drivers/lsm6dso)

if(CONFIG_LSM6DSO_LOCAL)
  include(${LSM6DSO}/lsm6dso_STdC.cmake)
  drivers_sources_with_prelude(
    ${LSM6DSO}/port/zephyr/lsm6dso_sensor.c ${LSM6DSO}/lsm6dso.c
    ${LSM6DSO}/lsm6dso_cal.c ${LSM6DSO}/lsm6dso_fifo.c)
  target_sources(
    drivers_platform
    PRIVATE ${COMMON}/drivers/stmemsc/stmemsc_i2c.c
            ${COMMON}/drivers/stmemsc/stmemsc_mdelay.c
            ${LSM6DSO_STDC_DIR}/lsm6dso_reg.c)
  if(CONFIG_LSM6DSO_STREAM)
    drivers_sources_with_prelude(
      ${LSM6DSO}/lsm6dso_stream.c
      ${LSM6DSO}/port/zephyr/lsm6dso_rtio_stream.c
      ${LSM6DSO}/port/zephyr/lsm6dso_rtio.c
      ${LSM6DSO}/port/zephyr/lsm6dso_os.c
      ${LSM6DSO}/port/zephyr/lsm6dso_decoder.c)
  endif()
  target_include_directories(
    drivers_platform
    PRIVATE ${LSM6DSO_STDC_DIR}
            ${LSM6DSO}/include
            ${LSM6DSO}/internal
            ${LSM6DSO}/port
            ${LSM6DSO}/port/nuttx
            ${LSM6DSO}/port/zephyr
            ${COMMON}/drivers/stmemsc)
endif()
