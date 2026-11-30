# SPDX-License-Identifier: MIT
# The generic commands of the builds on the Pico SDK: "id", "uptime",
# "date", "sleep", "devmem", "fault", "reboot" and "bootsel"
# (common/shell/kernel/kernel_shell.c; the Zephyr build has Zephyr's own, the
# NuttX build nsh's and its applications).  include() this file from the
# application's CMakeLists.txt, then call
#
#   pico_sdk_kernel_shell(<target>)
#
# after pico_sdk_zephyr_compat() (common/compat/port/pico_sdk/compat.cmake:
# the layer with its shell, the RAM log's fault_record.h, hwinfo and
# <zephyr/sys/clock.h>).  It adds the command's source, with the include
# directories of its OS boundary (common/shell/kernel/port: kernel_shell_os.h,
# with the OS's kernel_shell_os_impl.h in port/<PICO_SDK_OS>) for that source,
# and the command's include/ for the target (ps_interval.h, the interval
# arithmetic of the OS's "ps", commands_os.c).  Each command's
# SHELL_CMD_REGISTER() makes a root z_shell_root_<syntax> for the
# application's table (common/imu/port/pico_sdk/commands.c).  The source is
# written without the prelude of the shared sources and is compiled without
# it.

function(pico_sdk_kernel_shell target)
  set(kernel_shell_dir ${PICO_SDK_COMMON_DIR}/shell/kernel)

  target_sources(${target} PRIVATE
    ${kernel_shell_dir}/kernel_shell.c
  )

  target_include_directories(${target} PRIVATE
    ${kernel_shell_dir}/include
  )

  set_property(SOURCE ${kernel_shell_dir}/kernel_shell.c APPEND PROPERTY
    INCLUDE_DIRECTORIES
    ${kernel_shell_dir}/port
    ${kernel_shell_dir}/port/${PICO_SDK_OS}
  )
endfunction()
