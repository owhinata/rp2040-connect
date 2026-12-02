# SPDX-License-Identifier: Apache-2.0
# The shell of the Contiki-NG build: the sessions and the commands that
# wait as protothreads (this directory: shell_session.c, include/
# shell_session.h and shell_pt.h), and the commands of common/shell that
# need no thread of their own, as they are.  include() this file from the
# application's CMakeLists.txt, then call
#
#   contiki_shell(<target>)
#
# after contiki_compat() (contiki/lib/compat/compat.cmake: the shell engine,
# the consoles and the RAM log).  It adds:
#
# - the sessions (shell_session.c);
# - the generic commands of common/shell/kernel/kernel_shell.c on this
#   directory's kernel_shell_os_impl.h, and "version" of
#   common/shell/kernel/port/pico_sdk/kernel_shell_pico_sdk.c on
#   kernel_shell_pico_sdk_os.c ("ps" on the platform's run time of the
#   tasks and processes), with the include directories of their
#   boundaries for those sources, as
#   common/shell/kernel/port/pico_sdk/kernel_shell.cmake adds them;
# - this build's "sleep", "reboot", "bootsel" and "free"
#   (contiki_kernel_shell.c; the restarts on the same kernel_shell_os_impl.h
#   in kernel_shell_restart.c), in the place of the four of those files
#   that the table does not list;
# - "dmesg" (common/shell/dmesg/dmesg_shell.c, with the prelude, as
#   common/shell/dmesg/port/pico_sdk/dmesg_shell.cmake).
#
# Every source is compiled with -Wall -Wextra -Werror.

get_filename_component(CONTIKI_SHELL_DIR ${CMAKE_CURRENT_LIST_DIR} ABSOLUTE)

function(contiki_shell target)
  set(kernel_shell_dir ${CONTIKI_COMMON_DIR}/shell/kernel)

  set(shell_sources
    ${CONTIKI_SHELL_DIR}/shell_session.c
    ${CONTIKI_SHELL_DIR}/contiki_kernel_shell.c
    ${CONTIKI_SHELL_DIR}/kernel_shell_restart.c
    ${CONTIKI_SHELL_DIR}/kernel_shell_pico_sdk_os.c
    ${kernel_shell_dir}/kernel_shell.c
    ${kernel_shell_dir}/port/pico_sdk/kernel_shell_pico_sdk.c
  )
  set(dmesg_source ${CONTIKI_COMMON_DIR}/shell/dmesg/dmesg_shell.c)
  target_sources(${target} PRIVATE ${shell_sources} ${dmesg_source})

  target_include_directories(${target} PRIVATE
    ${CONTIKI_SHELL_DIR}/include
  )

  # kernel_shell.c and kernel_shell_restart.c: kernel_shell_os.h with this
  # directory's kernel_shell_os_impl.h; kernel_shell_pico_sdk.c and its OS part:
  # kernel_shell_pico_sdk_os.h.
  set_property(SOURCE ${kernel_shell_dir}/kernel_shell.c ${CONTIKI_SHELL_DIR}/kernel_shell_restart.c
    APPEND PROPERTY INCLUDE_DIRECTORIES
    ${kernel_shell_dir}/port
    ${CONTIKI_SHELL_DIR}
  )
  set_property(SOURCE ${kernel_shell_dir}/port/pico_sdk/kernel_shell_pico_sdk.c
    ${CONTIKI_SHELL_DIR}/kernel_shell_pico_sdk_os.c APPEND PROPERTY
    INCLUDE_DIRECTORIES
    ${kernel_shell_dir}/port
  )
  # "ps": the CPU column (ps_interval.h).
  set_property(SOURCE ${CONTIKI_SHELL_DIR}/kernel_shell_pico_sdk_os.c APPEND PROPERTY
    INCLUDE_DIRECTORIES
    ${kernel_shell_dir}/include
  )
  # "version": the kernel's version, Contiki-NG's release tag.
  string(REGEX REPLACE "^Contiki-NG-" "" release "${CONTIKI_NG_VERSION_STRING}")
  set_property(SOURCE ${CONTIKI_SHELL_DIR}/kernel_shell_pico_sdk_os.c APPEND PROPERTY
    COMPILE_DEFINITIONS CONTIKI_NG_RELEASE="${release}"
  )

  set_property(SOURCE ${shell_sources} ${dmesg_source}
    APPEND PROPERTY COMPILE_OPTIONS -Wall -Wextra -Werror
  )
  set_property(SOURCE ${dmesg_source}
    APPEND PROPERTY COMPILE_OPTIONS -include ${CONTIKI_COMMON_PRELUDE}
  )

  target_link_libraries(${target}
    hardware_watchdog
    pico_bootrom
  )
endfunction()
