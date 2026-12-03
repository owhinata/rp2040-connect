# ##############################################################################
# common/shell/ntp/port/nuttx/CMakeLists.txt
#
# SPDX-License-Identifier: MIT
#
# The "ntp" command: the Zephyr build's command (common/shell/ntp/ntp_shell.c),
# with the prelude, on the time synchronization (TIME_SYNC,
# common/services/time_sync/port/nuttx): a builtin application of the NuttX
# build, added by nuttx/apps/CMakeLists.txt.  ntp_shell.c is its main source:
# its SHELL_CMD_REGISTER() makes main() (<zephyr/shell/shell.h>), which runs
# the command on common/compat/shell_cmd/zshell.c, with the Zephyr shell's
# help and argument errors.
# ##############################################################################

if(CONFIG_APP_NTP)
  nuttx_add_application(
    NAME ntp
    SRCS ${COMMON}/shell/ntp/ntp_shell.c
    STACKSIZE ${CONFIG_APP_NTP_STACKSIZE}
    PRIORITY ${CONFIG_APP_NTP_PRIORITY}
    INCLUDE_DIRECTORIES ${COMPAT_INCLUDES} ${COMMON}/services/time_sync/include
    COMPILE_FLAGS ${PRELUDE})
endif()
