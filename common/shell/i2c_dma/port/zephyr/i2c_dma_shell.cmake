# SPDX-License-Identifier: MIT
# The "i2c_dma" command of the Zephyr build: the shared common/shell/i2c_dma/i2c_dma_shell.c, on the
# functions of <zephyr/drivers/i2c/i2c_dw_rp2040_dma.h> that Zephyr's DesignWare I2C driver
# defines with the local patch 0003 (manifest/zephyr/patches/zephyr/
# 0003-i2c-dw-rp2040-fifo-and-dma.patch of the Zephyr workspace: the RP2040's FIFO depth and
# CONFIG_I2C_DW_RP2040_DMA, whole in Zephyr's tree).  include() this file from the
# application's CMakeLists.txt with COMMON_DIR set to the repository's common/; it adds the
# source to the application with that option and the shell.
if(CONFIG_I2C_DW_RP2040_DMA AND CONFIG_SHELL)
  target_sources(app PRIVATE ${COMMON_DIR}/shell/i2c_dma/i2c_dma_shell.c)
endif()
