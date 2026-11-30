# SPDX-License-Identifier: MIT
# zperf of the builds on the Pico SDK: the TCP tests of the iperf3 protocol
# both ways (the PC runs "iperf3 -s" or "iperf3 -c <board>") of the layer's
# <zephyr/net/zperf.h>, which the "zperf" command runs
# (common/shell/zperf/port/pico_sdk/zperf_shell.cmake).  include() this file
# from the application's CMakeLists.txt, then call
#
#   pico_sdk_zperf(<target>)
#
# after pico_sdk_zephyr_compat() and pico_sdk_nina() (the layer, the NINA's
# sockets).  It adds the port's minimal iperf3 (common/compat/zperf_iperf3.c)
# with the prelude of the shared sources (common_prelude.h), as in
# compat.cmake.  The application starts the server's thread with
# K_THREAD_DEFINE_START(zperf_server_tid).

function(pico_sdk_zperf target)
  set(zperf_common_sources
    ${PICO_SDK_COMMON_DIR}/compat/zperf_iperf3.c
  )

  target_sources(${target} PRIVATE
    ${zperf_common_sources}
  )

  # Zephyr's option of zperf, which the application's start
  # (common/app/app_init.c) reads.
  target_compile_definitions(${target} PRIVATE
    CONFIG_NET_ZPERF=1
  )

  set_source_files_properties(${zperf_common_sources} PROPERTIES
    COMPILE_OPTIONS "-include;${PICO_SDK_PRELUDE}"
  )
endfunction()
