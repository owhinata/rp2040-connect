# SPDX-License-Identifier: Apache-2.0
# The sockets of the Contiki-NG build (include/nina_socket_contiki.h): the
# NINA-W102's sockets and resolver as protothreads that any level may run.
# include() this file from the application's CMakeLists.txt, after
# contiki/lib/nina/nina.cmake, then call
#
#   contiki_sock(<target>)
#
# It adds the table, the wait loops and the calls (nina_socket_pt.c: common/
# drivers/nina's nina_sock.c and port/zephyr/nina_socket.c as one layer)
# and the resolver (nina_dns_pt.c: nina_dns.c), on contiki_nina()'s
# commands and waits.  inet_pton() is common/compat/libc_net/inet.c, which
# contiki_imu() already adds (lib/imu/imu.cmake): it is not added here a
# second time.  Every source is compiled with -Wall -Wextra -Werror.

get_filename_component(CONTIKI_SOCK_DIR ${CMAKE_CURRENT_LIST_DIR} ABSOLUTE)

function(contiki_sock target)
  set(nina ${CONTIKI_COMMON_DIR}/drivers/nina)
  set(sources
    ${CONTIKI_SOCK_DIR}/nina_socket_pt.c
    ${CONTIKI_SOCK_DIR}/nina_dns_pt.c
  )
  target_sources(${target} PRIVATE ${sources})

  # include/ (nina_socket_contiki.h); contiki/lib/nina's directories
  # (nina_contiki.h, nina_os_contiki.h), the queued lock, the core's
  # include/, internal/ and port/ (nina_sock.h, nina_wait.h, nina_proto.h);
  # the POSIX names (common/compat/libc_net).
  target_include_directories(${target} PRIVATE
    ${CONTIKI_SOCK_DIR}/include
    ${CONTIKI_NINA_DIR}
    ${CONTIKI_NINA_DIR}/include
    ${CONTIKI_FAIR_MUTEX_DIR}
    ${nina}/include
    ${nina}/internal
    ${nina}/port
    ${CONTIKI_COMMON_DIR}/compat/libc_net/include
  )

  set_property(SOURCE ${sources}
    APPEND PROPERTY COMPILE_OPTIONS -Wall -Wextra -Werror
  )
endfunction()
