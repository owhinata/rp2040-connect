# ##############################################################################
# nuttx/apps/nina/CMakeLists.txt
#
# The "nina" command, on the NINA driver's nina_proto_request() and
# nina_passthrough_request() (kernel side, nuttx/drivers/nina) and subcmd.c
# (../subcmd).
# ##############################################################################

if(CONFIG_APP_NINA)
  nuttx_add_application(
    NAME nina
    SRCS nina_main.c
    STACKSIZE ${CONFIG_APP_NINA_STACKSIZE}
    PRIORITY ${CONFIG_APP_NINA_PRIORITY}
    INCLUDE_DIRECTORIES ${COMMON}/drivers/nina/include ${COMMON}/shell/include)
endif()
