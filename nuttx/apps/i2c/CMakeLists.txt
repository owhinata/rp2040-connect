# ##############################################################################
# nuttx/apps/i2c/CMakeLists.txt
#
# The "i2c" command: the Zephyr build's I2C shell (common/shell/i2c_shell.c),
# whose SHELL_CMD_REGISTER() makes main(), on the compatibility layer's i2c0.
# ##############################################################################

if(CONFIG_APP_I2C)
  nuttx_add_application(
    NAME i2c
    SRCS ${COMMON}/shell/i2c_shell.c
    STACKSIZE ${CONFIG_APP_I2C_STACKSIZE}
    PRIORITY ${CONFIG_APP_I2C_PRIORITY}
    INCLUDE_DIRECTORIES ${COMPAT_INCLUDES}
    COMPILE_FLAGS ${PRELUDE})
endif()
