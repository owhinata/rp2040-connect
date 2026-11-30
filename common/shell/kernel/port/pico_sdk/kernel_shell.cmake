# SPDX-License-Identifier: MIT
# The kernel commands of the builds on the Pico SDK: the generic ones "id",
# "uptime", "date", "sleep", "devmem", "fault", "reboot" and "bootsel"
# (common/shell/kernel/kernel_shell.c; the Zephyr build has Zephyr's own,
# the NuttX build nsh's and its applications) and "version", "free" and
# "ps", which only the OS and the Pico SDK can answer
# (kernel_shell_pico_sdk.c of this directory, with the OS's part
# common/shell/kernel/port/<PICO_SDK_OS>/kernel_shell_pico_sdk_os.c on the
# boundary common/shell/kernel/port/kernel_shell_pico_sdk_os.h).  include()
# this file from the application's CMakeLists.txt, then call
#
#   pico_sdk_kernel_shell(<target>)
#
# after pico_sdk_zephyr_compat() (common/compat/port/pico_sdk/compat.cmake:
# the layer with its shell, the RAM log's fault_record.h, hwinfo,
# <zephyr/sys/clock.h>, and the OS's foundation on the Pico SDK: fault.h,
# idle.h, irq_stack.h).  It adds the commands' sources, with the include
# directories of their OS boundaries (common/shell/kernel/port:
# kernel_shell_os.h, with the OS's kernel_shell_os_impl.h in
# port/<PICO_SDK_OS>, and kernel_shell_pico_sdk_os.h) for those sources, and
# the command's include/ for the target (ps_interval.h, the interval
# arithmetic of the OS's "ps", kernel_shell_pico_sdk_os.c).  Each command's
# SHELL_CMD_REGISTER() makes a root z_shell_root_<syntax> for the
# application's table (common/app/port/pico_sdk/commands.c).  The sources
# are written without the prelude of the shared sources and are compiled
# without it.

function(pico_sdk_kernel_shell target)
  set(kernel_shell_dir ${PICO_SDK_COMMON_DIR}/shell/kernel)

  target_sources(${target} PRIVATE
    ${kernel_shell_dir}/kernel_shell.c
    ${kernel_shell_dir}/port/pico_sdk/kernel_shell_pico_sdk.c
    ${kernel_shell_dir}/port/${PICO_SDK_OS}/kernel_shell_pico_sdk_os.c
  )

  target_include_directories(${target} PRIVATE
    ${kernel_shell_dir}/include
  )

  set_property(SOURCE ${kernel_shell_dir}/kernel_shell.c APPEND PROPERTY
    INCLUDE_DIRECTORIES
    ${kernel_shell_dir}/port
    ${kernel_shell_dir}/port/${PICO_SDK_OS}
  )
  set_property(SOURCE ${kernel_shell_dir}/port/pico_sdk/kernel_shell_pico_sdk.c
    ${kernel_shell_dir}/port/${PICO_SDK_OS}/kernel_shell_pico_sdk_os.c APPEND PROPERTY
    INCLUDE_DIRECTORIES
    ${kernel_shell_dir}/port
  )
endfunction()
