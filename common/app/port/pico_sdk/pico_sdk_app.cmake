# SPDX-License-Identifier: MIT
# The firmware a build on the Pico SDK (freertos/, threadx/, contiki/)
# makes, chosen by the cache variable APP.  The OS's top CMakeLists.txt
# (<OS>/CMakeLists.txt: the Pico SDK and the toolchain, project(),
# pico_sdk_init()) include()s this file and calls
#
#   pico_sdk_app()
#
# which adds <OS>/app/APP or <OS>/tests/APP (the directory's
# CMakeLists.txt, which adds the executable APP) and puts its outputs at
# the top of the build directory: APP.elf, APP.uf2, APP.bin, APP.hex,
# APP.dis, APP.elf.map.  Each build is then followed by the image's sizes
# (arm-none-eabi-size) and the UF2's path and size.  <OS>/CMakePresets.json
# has a preset per firmware, which sets APP and the build directory
# <OS>/build/APP:
#
#   cmake --preset usb-console          (in <OS>/)
#   cmake --build --preset usb-console
#   cmake --build --preset usb-console --target flash
#
# The target "flash" (not part of "all") builds the firmware and writes
# APP.uf2 to the board with script/flash_uf2.sh --target <OS> (the
# project's name), which sends "bootsel" to whichever of the builds is
# running.  Its other options (--wait, --dry-run) are those of
# script/flash_uf2.sh, run by hand.

if(CMAKE_SCRIPT_MODE_FILE)
  # After each build (cmake -P this file): the image's sizes and the UF2.
  cmake_minimum_required(VERSION 3.13)
  execute_process(COMMAND ${PICO_SDK_APP_SIZE} ${PICO_SDK_APP_ELF}
    RESULT_VARIABLE rc)
  if(NOT rc EQUAL 0)
    message(FATAL_ERROR "pico_sdk_app: ${PICO_SDK_APP_SIZE} failed")
  endif()
  if(NOT EXISTS ${PICO_SDK_APP_UF2})
    message(FATAL_ERROR "pico_sdk_app: ${PICO_SDK_APP_UF2} is missing after the build")
  endif()
  file(SIZE ${PICO_SDK_APP_UF2} bytes)
  message("UF2: ${PICO_SDK_APP_UF2} (${bytes} bytes)")
  return()
endif()

set(PICO_SDK_APP_FILE ${CMAKE_CURRENT_LIST_FILE})

# A macro, so that the subdirectory sees the output directories as the top
# directory's variables.
macro(pico_sdk_app)
  set(APP usb-console CACHE STRING
    "The firmware to build: a directory of app/ or tests/ (the target's name)")
  if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/app/${APP}/CMakeLists.txt)
    set(PICO_SDK_APP_DIR app/${APP})
  elseif(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/tests/${APP}/CMakeLists.txt)
    set(PICO_SDK_APP_DIR tests/${APP})
  else()
    message(FATAL_ERROR "pico_sdk_app: no CMakeLists.txt in "
      "${CMAKE_CURRENT_SOURCE_DIR}/app/${APP} or ${CMAKE_CURRENT_SOURCE_DIR}/tests/${APP}")
  endif()

  # The Pico SDK writes the .bin, .hex and .dis next to RUNTIME_OUTPUT_DIRECTORY
  # and the .uf2 to ARCHIVE_OUTPUT_DIRECTORY.
  set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})
  set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})
  add_subdirectory(${PICO_SDK_APP_DIR})

  # arm-none-eabi-size of the toolchain the configuration chose (next to
  # its objcopy).
  string(REGEX REPLACE "objcopy$" "size" PICO_SDK_APP_SIZE ${CMAKE_OBJCOPY})
  add_custom_target(${APP}_size ALL
    COMMAND ${CMAKE_COMMAND} -DPICO_SDK_APP_SIZE=${PICO_SDK_APP_SIZE}
            -DPICO_SDK_APP_ELF=$<TARGET_FILE:${APP}>
            -DPICO_SDK_APP_UF2=${CMAKE_BINARY_DIR}/${APP}.uf2
            -P ${PICO_SDK_APP_FILE}
    VERBATIM
  )
  add_dependencies(${APP}_size ${APP})

  add_custom_target(flash
    COMMAND ${CMAKE_SOURCE_DIR}/../script/flash_uf2.sh --target ${PROJECT_NAME}
            ${CMAKE_BINARY_DIR}/${APP}.uf2
    USES_TERMINAL VERBATIM
  )
  add_dependencies(flash ${APP}_size)
endmacro()
