# ##############################################################################
# common/shell/i2c/port/nuttx/CMakeLists.txt
#
# SPDX-License-Identifier: MIT
#
# The "i2c" command: the Zephyr build's I2C shell
# (common/shell/i2c/i2c_shell.c), whose SHELL_CMD_REGISTER() makes main(), on
# the compatibility layer's i2c0 (a builtin application of the NuttX build,
# added by nuttx/apps/CMakeLists.txt).
# ##############################################################################

if(CONFIG_APP_I2C)
  nuttx_add_application(
    NAME i2c
    SRCS ${COMMON}/shell/i2c/i2c_shell.c
    STACKSIZE ${CONFIG_APP_I2C_STACKSIZE}
    PRIORITY ${CONFIG_APP_I2C_PRIORITY}
    INCLUDE_DIRECTORIES ${COMPAT_INCLUDES}
    COMPILE_FLAGS ${PRELUDE})
endif()
