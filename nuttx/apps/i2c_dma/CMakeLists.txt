# ##############################################################################
# nuttx/apps/i2c_dma/CMakeLists.txt
#
# The "i2c_dma" command of the Zephyr and FreeRTOS builds
# (common/shell/i2c_dma_shell.c), on the state of the I2C0 core.
# ##############################################################################

if(CONFIG_I2C_DW_RP2040_DMA_SHELL)
  nuttx_add_application(
    NAME i2c_dma
    SRCS ${COMMON}/shell/i2c_dma_shell.c
    STACKSIZE ${CONFIG_I2C_DW_RP2040_DMA_SHELL_STACKSIZE}
    PRIORITY ${CONFIG_I2C_DW_RP2040_DMA_SHELL_PRIORITY}
    INCLUDE_DIRECTORIES ${COMPAT_INCLUDES}
    COMPILE_FLAGS ${PRELUDE})
endif()
