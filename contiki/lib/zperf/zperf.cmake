# SPDX-License-Identifier: Apache-2.0
# "zperf" of the Contiki-NG build (include/zperf_contiki.h):
#
#   contiki_zperf(<target>)
#
# adds
# - zperf_iperf3_pt.c: the iperf3's client and server as protothreads on
#   contiki/lib/sock, with the server's process "zperf_server";
# - shell/zperf_shell.c: the command "zperf" (its root z_shell_root_zperf,
#   listed in the application's table with SHELL_ENGINE_CMD(zperf));
# - common/compat/zperf_iperf3.c as it is, for its JSON
#   (zperf_iperf3_json_find(), zperf_iperf3_params_*(),
#   zperf_iperf3_results_*()): its own client and server, which call the
#   zsock_*() functions this build does not have, are not called and the
#   link (--gc-sections) leaves them out.  The server's process is started
#   with zperf_server_process_start() (the other builds' start of the
#   server's thread with CONFIG_NET_ZPERF, common/app/app_init.c).
#
# The include directories: include/, common/compat/internal
# (zperf_iperf3.h), the layer's network part (compat/net_offload/include,
# before compat/include: <zephyr/net/socket.h>, which <zephyr/net/zperf.h>
# reads), the POSIX names (compat/libc_net/include), contiki/lib/sock's
# include/, contiki/lib/fair-mutex, contiki/lib/shell's include/
# (shell_pt.h): after contiki_sock() and contiki_shell(), which it builds
# on.  The sources are compiled with the prelude of the shared sources and
# -Wall -Wextra -Werror.

get_filename_component(CONTIKI_ZPERF_DIR ${CMAKE_CURRENT_LIST_DIR} ABSOLUTE)

function(contiki_zperf target)
  set(compat ${CONTIKI_COMMON_DIR}/compat)
  set(shared_sources
    ${compat}/zperf_iperf3.c
  )
  set(sources
    ${CONTIKI_ZPERF_DIR}/zperf_iperf3_pt.c
    ${CONTIKI_ZPERF_DIR}/shell/zperf_shell.c
  )
  target_sources(${target} PRIVATE ${shared_sources} ${sources})

  target_include_directories(${target} BEFORE PRIVATE
    ${compat}/net_offload/include
  )
  target_include_directories(${target} PRIVATE
    ${CONTIKI_ZPERF_DIR}/include
    ${compat}/internal
    ${compat}/libc_net/include
    ${CONTIKI_SOCK_DIR}/include
    ${CONTIKI_FAIR_MUTEX_DIR}
    ${CONTIKI_SHELL_DIR}/include
  )

  set_property(SOURCE ${shared_sources} ${sources}
    APPEND PROPERTY COMPILE_OPTIONS -Wall -Wextra -Werror -include ${CONTIKI_COMMON_PRELUDE}
  )
endfunction()
