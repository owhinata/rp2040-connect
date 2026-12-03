# ##############################################################################
# nuttx/drivers/i2c_dw/CMakeLists.txt
#
# SPDX-License-Identifier: MIT
#
# The I2C driver of I2C0 and I2C1 (in place of the in-tree rp2040_i2c.c): the
# core common/drivers/i2c_dw/i2c_dw.c and, in port/nuttx, the DMA reads on
# NuttX's DMA driver.  The options are ./Kconfig's.
# ##############################################################################

set(I2C_DW ${COMMON}/drivers/i2c_dw)

if(CONFIG_I2C_DW_I2C0 OR CONFIG_I2C_DW_I2C1)
  target_sources(drivers_platform PRIVATE ${I2C_DW}/i2c_dw.c)
  if(CONFIG_I2C_DW_RP2040_DMA)
    target_sources(drivers_platform
                   PRIVATE ${I2C_DW}/port/nuttx/i2c_dw_dma_os_rp2040.c)
  endif()
  target_include_directories(
    drivers_platform PRIVATE ${I2C_DW}/include ${I2C_DW}/internal
                             ${I2C_DW}/port ${I2C_DW}/port/nuttx)
endif()
