# ##############################################################################
# nuttx/apps/subcmd/CMakeLists.txt
#
# subcmd_main() (common/shell/subcmd.c) and z_shell_cmd_main()
# (common/shell/zshell.c, the Zephyr shell's command handling) for the
# commands, with the NuttX shell backends (common/shell/port/nuttx).
# ##############################################################################

if(CONFIG_SUBCMD)
  nuttx_add_library(subcmd)
  target_sources(subcmd PRIVATE ${COMMON}/shell/subcmd.c
                                ${COMMON}/shell/zshell.c)
  target_include_directories(
    subcmd PRIVATE ${COMPAT_INCLUDES} ${COMMON}/shell/include
                   ${COMMON}/shell/port ${COMMON}/shell/port/nuttx)
endif()
