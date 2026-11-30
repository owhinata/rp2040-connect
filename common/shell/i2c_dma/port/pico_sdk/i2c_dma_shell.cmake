# SPDX-License-Identifier: MIT
# The "i2c_dma" command of the builds on the Pico SDK: "i2c_dma mode" and
# "i2c_dma stats", I2C0's DMA reads (common/shell/i2c_dma/i2c_dma_shell.c,
# shared with the Zephyr and NuttX builds).  include() this file from the
# application's CMakeLists.txt, then call
#
#   pico_sdk_i2c_dma_shell(<target>)
#
# after pico_sdk_zephyr_compat() and pico_sdk_i2c_dw()
# (common/compat/port/pico_sdk/compat.cmake, common/drivers/i2c_dw/port/
# pico_sdk/i2c_dw.cmake: the layer with its shell and
# <zephyr/drivers/i2c/i2c_dw_rp2040_dma.h>, which includes the core's
# i2c_dw_rp2040_dma.h).  It adds the command's source, compiled with the
# prelude of the shared sources (common_prelude.h), as in compat.cmake; its
# SHELL_CMD_REGISTER() makes the root z_shell_root_i2c_dma for the
# application's table.

function(pico_sdk_i2c_dma_shell target)
  set(i2c_dma_shell_source ${PICO_SDK_COMMON_DIR}/shell/i2c_dma/i2c_dma_shell.c)

  target_sources(${target} PRIVATE ${i2c_dma_shell_source})

  set_source_files_properties(${i2c_dma_shell_source} PROPERTIES
    COMPILE_OPTIONS "-include;${PICO_SDK_PRELUDE}"
  )
endfunction()
