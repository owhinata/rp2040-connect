# ##############################################################################
# nuttx/drivers/lsm6dso/CMakeLists.txt
#
# The LSM6DSOX driver of common/drivers/lsm6dso: its core and the Zephyr
# binding in port/zephyr, on the compatibility layer (with the prelude), as in
# the Zephyr build's module; ST's glue (common/drivers/stmemsc) and ST's
# register driver (nuttx/stmemsc/lsm6dso_reg.c from script/setup.sh, through
# ./st_lsm6dso_reg.c), without the prelude.  port/nuttx comes before
# port/zephyr for this build's lsm6dso_instance.h.
# ##############################################################################

set(LSM6DSO ${COMMON}/drivers/lsm6dso)

# By its real path (this directory is reached through a symlink).
get_filename_component(ST_REG st_lsm6dso_reg.c REALPATH)

if(CONFIG_LSM6DSO_LOCAL)
  drivers_sources_with_prelude(
    ${LSM6DSO}/port/zephyr/lsm6dso_sensor.c ${LSM6DSO}/lsm6dso.c
    ${LSM6DSO}/lsm6dso_cal.c ${LSM6DSO}/lsm6dso_fifo.c)
  target_sources(
    drivers_platform
    PRIVATE ${COMMON}/drivers/stmemsc/stmemsc_i2c.c
            ${COMMON}/drivers/stmemsc/stmemsc_mdelay.c ${ST_REG})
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
    PRIVATE ${NUTTX_DIR}/../stmemsc
            ${LSM6DSO}/include
            ${LSM6DSO}/internal
            ${LSM6DSO}/port
            ${LSM6DSO}/port/nuttx
            ${LSM6DSO}/port/zephyr
            ${COMMON}/drivers/stmemsc)
endif()
