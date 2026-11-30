# ##############################################################################
# nuttx/apps/kv/CMakeLists.txt
#
# The "kv" command.  Its subcommands are in common/imu/kv_store.c (../imu).
# ##############################################################################

if(CONFIG_APP_KV)
  nuttx_add_application(
    NAME kv
    SRCS kv_main.c
    STACKSIZE ${CONFIG_APP_KV_STACKSIZE}
    PRIORITY ${CONFIG_APP_KV_PRIORITY})
endif()
