# SPDX-License-Identifier: MIT
# The generic commands of the builds on the Pico SDK: "id", "uptime",
# "date", "sleep", "devmem", "fault", "reboot" and "bootsel"
# (common/shell/kernel_shell.c; the Zephyr build has Zephyr's own, the
# NuttX build nsh's and its applications).  include() this file from the
# application's CMakeLists.txt, then call
#
#   pico_sdk_kernel_shell(<target>)
#
# after pico_sdk_zephyr_compat() (common/compat/port/pico_sdk/compat.cmake:
# the layer with its shell, the RAM log's fault_record.h, hwinfo and
# <zephyr/sys/clock.h>, and the include directories of the shell's
# boundary, common/shell/port, with the OS's kernel_shell_os_impl.h in
# common/shell/port/<PICO_SDK_OS>).  It adds the command's source; each
# command's SHELL_CMD_REGISTER() makes a root z_shell_root_<syntax> for the
# application's table (common/imu/port/pico_sdk/commands.c).  The source is
# written without the prelude of the shared sources and is compiled without
# it.

function(pico_sdk_kernel_shell target)
  target_sources(${target} PRIVATE
    ${PICO_SDK_COMMON_DIR}/shell/kernel_shell.c
  )
endfunction()
