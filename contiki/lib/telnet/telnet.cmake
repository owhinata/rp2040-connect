# SPDX-License-Identifier: Apache-2.0
# The Telnet shell of the Contiki-NG build (telnet.c: shell_telnet_init()
# of common/compat/include/shell_telnet.h, the other builds' Telnet shell
# as a task of the middle executor and a process).  include() this file
# from the application's CMakeLists.txt, after contiki/lib/shell/shell.cmake,
# contiki/lib/nina/nina.cmake and contiki/lib/sock/sock.cmake, then call
#
#   contiki_telnet(<target>)
#
# after contiki_compat() (the consoles and the shell engine), contiki_shell()
# (the sessions) and contiki_sock() (the NINA's sockets).  The source is
# compiled with -Wall -Wextra -Werror.

get_filename_component(CONTIKI_TELNET_DIR ${CMAKE_CURRENT_LIST_DIR} ABSOLUTE)

function(contiki_telnet target)
  set(nina ${CONTIKI_COMMON_DIR}/drivers/nina)
  set(sources ${CONTIKI_TELNET_DIR}/telnet.c)
  target_sources(${target} PRIVATE ${sources})

  # The sockets' header and the directories it reads (contiki/lib/sock's,
  # lib/nina's, the queued lock's, the NINA core's), the POSIX names
  # (common/compat/libc_net), the sessions (contiki/lib/shell).
  set_property(SOURCE ${sources} APPEND PROPERTY INCLUDE_DIRECTORIES
    ${CONTIKI_SOCK_DIR}/include
    ${CONTIKI_NINA_DIR}
    ${CONTIKI_NINA_DIR}/include
    ${CONTIKI_FAIR_MUTEX_DIR}
    ${nina}/include
    ${nina}/internal
    ${nina}/port
    ${CONTIKI_COMMON_DIR}/compat/libc_net/include
    ${CONTIKI_SHELL_DIR}/include
  )
  set_property(SOURCE ${sources}
    APPEND PROPERTY COMPILE_OPTIONS -Wall -Wextra -Werror
  )
endfunction()
