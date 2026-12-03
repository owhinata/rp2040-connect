# ##############################################################################
# common/shell/kernel/port/nuttx/bootsel/CMakeLists.txt
#
# SPDX-License-Identifier: MIT
#
# The "bootsel" command (restart into BOOTSEL), one of the kernel commands
# that the NuttX build adds to nsh's: a builtin application, added by
# nuttx/apps/CMakeLists.txt.
# ##############################################################################

if(CONFIG_APP_BOOTSEL)
  nuttx_add_application(
    NAME bootsel
    SRCS bootsel_main.c
    STACKSIZE ${CONFIG_APP_BOOTSEL_STACKSIZE}
    PRIORITY ${CONFIG_APP_BOOTSEL_PRIORITY})
endif()
