# ##############################################################################
# common/shell/dmesg/port/nuttx/CMakeLists.txt
#
# SPDX-License-Identifier: MIT
#
# The "dmesg" command: prints the RAM log (a builtin application of the NuttX
# build, added by nuttx/apps/CMakeLists.txt).
# ##############################################################################

if(CONFIG_APP_DMESG)
  nuttx_add_application(
    NAME dmesg
    SRCS dmesg_main.c
    STACKSIZE ${CONFIG_APP_DMESG_STACKSIZE}
    PRIORITY ${CONFIG_APP_DMESG_PRIORITY}
    INCLUDE_DIRECTORIES ${COMPAT_INCLUDES})
endif()
