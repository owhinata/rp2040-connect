# ##############################################################################
# common/shell/kv/port/nuttx/CMakeLists.txt
#
# The "kv" command: the Zephyr build's command (common/shell/kv/kv_shell.c,
# with "kv wipe" of port/generic/kv_shell_os.h) and the hex conversions it
# uses (the copy of Zephyr's lib/utils/hex.c in common/compat), both with the
# prelude, on the key-value store (KV_STORE, common/services/kv/port/nuttx): a
# builtin application of the NuttX build, added by nuttx/apps/CMakeLists.txt.
# kv_shell.c is its main source: its SHELL_CMD_REGISTER() makes main()
# (<zephyr/shell/shell.h>), which runs the command on common/shell/zshell.c,
# with the Zephyr shell's help and argument errors.
# ##############################################################################

if(CONFIG_APP_KV)
  nuttx_add_application(
    NAME kv
    SRCS ${COMMON}/shell/kv/kv_shell.c ${COMMON}/compat/lib/utils/hex.c
    STACKSIZE ${CONFIG_APP_KV_STACKSIZE}
    PRIORITY ${CONFIG_APP_KV_PRIORITY}
    INCLUDE_DIRECTORIES ${COMPAT_INCLUDES} ${COMMON}/services/kv/include
                        ${COMMON}/shell/kv/port/generic
    COMPILE_FLAGS ${PRELUDE})
endif()
