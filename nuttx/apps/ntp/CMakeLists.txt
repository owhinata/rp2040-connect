# ##############################################################################
# nuttx/apps/ntp/CMakeLists.txt
#
# The "ntp" command.  Its subcommands are in common/imu/time_sync.c (../imu).
# ##############################################################################

if(CONFIG_APP_NTP)
  nuttx_add_application(
    NAME ntp
    SRCS ntp_main.c
    STACKSIZE ${CONFIG_APP_NTP_STACKSIZE}
    PRIORITY ${CONFIG_APP_NTP_PRIORITY})
endif()
