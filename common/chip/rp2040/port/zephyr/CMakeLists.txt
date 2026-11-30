# SPDX-License-Identifier: MIT
# The RP2040's code that no OS owns on Zephyr: a Zephyr module (zephyr/module.yml, which the
# application lists in ZEPHYR_EXTRA_MODULES) with the options of Kconfig here.
#
# Integer division through the SIO divider (CONFIG_RP2040_PICO_DIVIDER): the Pico SDK's
# pico_divider (hal_rpi_pico), as the SDK's pico_divider_hardware links it, in a library of its
# own.  libgcc defines the plain names, so the references are wrapped to the SDK's
# __wrap___aeabi_idiv, ...  The routines save the divider when they interrupt a division
# (PICO_DIVIDER_DISABLE_INTERRUPTS=0); the thread switches save it
# (CONFIG_ARM_RP2040_DIVIDER_SAVE, manifest/zephyr/patches of the Zephyr workspace).  Division by
# zero still calls libgcc's __aeabi_idiv0 and __aeabi_ldiv0, which return; the 64-bit results
# are libgcc's, but a 32-bit quotient is then saturated (libgcc: 0) and the remainder 0
# (libgcc: the dividend).
if(NOT CONFIG_RP2040_PICO_DIVIDER)
  return()
endif()
if(NOT CONFIG_ARM_RP2040_DIVIDER_SAVE)
  message(FATAL_ERROR "CONFIG_RP2040_PICO_DIVIDER needs CONFIG_ARM_RP2040_DIVIDER_SAVE: "
    "apply the local patches (source script/setup.sh)")
endif()

set(pico_src_dir ${ZEPHYR_HAL_RPI_PICO_MODULE_DIR}/src)
set(divider_asm ${pico_src_dir}/rp2_common/pico_divider/divider_hardware.S)
zephyr_library_named(rp2040_divider)
zephyr_library_sources(${divider_asm})
set_source_files_properties(${divider_asm} PROPERTIES
  COMPILE_DEFINITIONS PICO_DIVIDER_DISABLE_INTERRUPTS=0
  INCLUDE_DIRECTORIES "${pico_src_dir}/rp2_common/hardware_divider/include;${pico_src_dir}/rp2040/pico_platform/include")
foreach(sym __aeabi_idiv __aeabi_idivmod __aeabi_uidiv __aeabi_uidivmod __aeabi_ldivmod
        __aeabi_uldivmod)
  zephyr_ld_options(-Wl,--wrap=${sym})
endforeach()
