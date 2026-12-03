# ##############################################################################
# nuttx/drivers/log/CMakeLists.txt
#
# SPDX-License-Identifier: MIT
#
# The RAM log (dmesg): its shared part in common/compat/log and its syslog
# channel in common/compat/port/nuttx.
# ##############################################################################

if(CONFIG_LOG_RAM)
  target_sources(
    drivers_platform
    PRIVATE ${COMMON}/compat/log/log_ram.c ${COMMON}/compat/log/log_ring.c
            ${COMMON}/compat/port/nuttx/log_ram_syslog.c)
endif()
