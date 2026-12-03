# SPDX-License-Identifier: Apache-2.0
# The C sources the Contiki-NG build formats, in Contiki-NG's coding style:
# uncrustify (the host's, on PATH) with Contiki-NG's configuration,
# tools/code-style/uncrustify.cfg of the fetched tree (contiki/contiki-ng,
# contiki-ng.cmake), as Contiki-NG's uncrustify-fix-style.sh and
# uncrustify-check-style.sh run it.  pico_sdk_format() of
# common/app/port/pico_sdk/pico_sdk_format.cmake lists the files and
# describes the two ways to use this file:
#
#   cmake --build --preset usb-console --target format-check   (in contiki/)
#   cmake --build --preset usb-console --target format
#   cmake [-DFORMAT=check|list] -P contiki/format.cmake        (no build needed)
#
# Only the build's own sources: Contiki-NG's own files (contiki/contiki-ng)
# and the Pico SDK are not touched.

include(${CMAKE_CURRENT_LIST_DIR}/../common/app/port/pico_sdk/pico_sdk_format.cmake)

set(_contiki_format_cfg ${CMAKE_CURRENT_LIST_DIR}/contiki-ng/tools/code-style/uncrustify.cfg)
if(CMAKE_SCRIPT_MODE_FILE AND NOT FORMAT STREQUAL "list" AND NOT EXISTS ${_contiki_format_cfg})
  message(FATAL_ERROR "contiki/format.cmake: ${_contiki_format_cfg} is missing: fetch "
    "Contiki-NG first (cmake -P contiki/contiki-ng.cmake, or configure the build: "
    "cmake --preset usb-console in contiki/)")
endif()

pico_sdk_format(
  UNCRUSTIFY ${_contiki_format_cfg}
  SOURCES
    contiki/app
    contiki/lib
    contiki/platform
    contiki/tests
)
