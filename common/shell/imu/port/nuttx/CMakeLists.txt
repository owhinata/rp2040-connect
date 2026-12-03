# ##############################################################################
# common/shell/imu/port/nuttx/CMakeLists.txt
#
# SPDX-License-Identifier: MIT
#
# The "imu" command: the Zephyr build's command (common/shell/imu/imu_shell.c),
# with the prelude, on the IMU acquisition service (APP_IMU,
# common/services/imu/port/nuttx) and the time synchronization
# (common/services/time_sync/port/nuttx): a builtin application of the NuttX
# build, added by nuttx/apps/CMakeLists.txt.  imu_shell.c is its main source:
# its SHELL_CMD_REGISTER() makes main() (<zephyr/shell/shell.h>), which runs
# the command on common/compat/shell_cmd/zshell.c, with the Zephyr shell's
# help and argument errors.
# ##############################################################################

if(CONFIG_APP_IMU)
  nuttx_add_application(
    NAME imu
    SRCS ${COMMON}/shell/imu/imu_shell.c
    STACKSIZE ${CONFIG_APP_IMU_STACKSIZE}
    PRIORITY ${CONFIG_APP_IMU_PRIORITY}
    INCLUDE_DIRECTORIES ${COMPAT_INCLUDES} ${COMMON}/services/imu/include
                        ${COMMON}/services/time_sync/include ${COMMON}/drivers/nina/include
    COMPILE_FLAGS ${PRELUDE})
endif()
