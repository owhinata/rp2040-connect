# ##############################################################################
# nuttx/drivers/compat/CMakeLists.txt
#
# SPDX-License-Identifier: MIT
#
# The small Zephyr compatibility layer that the LSM6DSOX driver and its callers
# use: its OS-independent sources in common/compat (with the prelude) and its
# NuttX part in common/compat/port/nuttx, whose headers come first.
# ##############################################################################

set(COMPAT ${COMMON}/compat)
set(COMPAT_NUTTX ${COMMON}/compat/port/nuttx)

if(CONFIG_LSM6DSO_LOCAL)
  drivers_sources_with_prelude(${COMPAT}/zephyr_device.c)
  target_sources(drivers_platform PRIVATE ${COMPAT_NUTTX}/zephyr_i2c.c)
endif()

# The kernel objects, work queues, RTIO, gpio0 and the sensors' async API that
# the FIFO stream uses, and the chip ID for hwinfo_get_device_id().

if(CONFIG_LSM6DSO_STREAM)
  drivers_sources_with_prelude(
    ${COMPAT}/zephyr_init.c
    ${COMPAT}/zephyr_work.c
    ${COMPAT}/zephyr_mem_blocks.c
    ${COMPAT}/zephyr_rtio.c
    ${COMPAT}/zephyr_rtio_workq.c
    ${COMPAT}/zephyr_gpio.c
    ${COMPAT}/zephyr_sensor_clock.c
    ${COMPAT}/sensor_default_rtio.c)
  target_sources(
    drivers_platform
    PRIVATE ${COMPAT_NUTTX}/zephyr_kernel.c ${COMPAT_NUTTX}/zephyr_mutex.c
            ${COMPAT_NUTTX}/zephyr_hwinfo.c)
endif()

# The network interface, net_mgmt and the Wi-Fi requests of the applications,
# which the NINA binding serves.

if(CONFIG_NINA_NET)
  drivers_sources_with_prelude(
    ${COMPAT}/zephyr_net_mgmt.c ${COMPAT}/zephyr_wifi_mgmt.c
    ${COMPAT}/zephyr_wifi_utils.c)
  target_sources(drivers_platform PRIVATE ${COMPAT_NUTTX}/zephyr_net_if.c)
endif()

target_include_directories(
  drivers_platform PRIVATE ${COMPAT_NUTTX} ${COMPAT}/include ${COMPAT}/port
                           ${COMPAT}/internal)
