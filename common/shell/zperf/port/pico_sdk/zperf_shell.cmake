# SPDX-License-Identifier: MIT
# The "zperf" command of the builds on the Pico SDK: "zperf tcp upload" and
# "zperf tcp download" with the syntax and output of the Zephyr build's zperf
# (common/shell/zperf/zperf_shell.c, the TCP part of Zephyr's
# zperf_shell.c).  The Zephyr build has Zephyr's own; the NuttX build has
# none.  include() this file from the application's CMakeLists.txt, then
# call
#
#   pico_sdk_zperf_shell(<target>)
#
# after pico_sdk_zephyr_compat() and pico_sdk_zperf()
# (common/compat/port/pico_sdk/compat.cmake, zperf.cmake there: the layer
# with its shell, and the iperf3 tests of <zephyr/net/zperf.h>).  It adds
# the command's source, compiled with the prelude of the shared sources
# (common_prelude.h), as in compat.cmake.  The application lists the
# command in its table (SHELL_ENGINE_CMD(zperf)).

function(pico_sdk_zperf_shell target)
  set(zperf_shell_source ${PICO_SDK_COMMON_DIR}/shell/zperf/zperf_shell.c)

  target_sources(${target} PRIVATE ${zperf_shell_source})

  set_source_files_properties(${zperf_shell_source} PROPERTIES
    COMPILE_OPTIONS "-include;${PICO_SDK_PRELUDE}"
  )
endfunction()
