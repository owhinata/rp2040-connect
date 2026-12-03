# ##############################################################################
# common/shell/nina/port/nuttx/CMakeLists.txt
#
# SPDX-License-Identifier: MIT
#
# The "nina" command, on the NINA driver's nina_proto_request() and
# nina_passthrough_request() (kernel side, nuttx/drivers/nina) and subcmd.c
# (common/compat/port/nuttx/apps): a builtin application of the NuttX build,
# added by nuttx/apps/CMakeLists.txt.
# ##############################################################################

if(CONFIG_APP_NINA)
  nuttx_add_application(
    NAME nina
    SRCS nina_main.c
    STACKSIZE ${CONFIG_APP_NINA_STACKSIZE}
    PRIORITY ${CONFIG_APP_NINA_PRIORITY}
    INCLUDE_DIRECTORIES ${COMMON}/drivers/nina/include ${COMMON}/compat/include)
endif()
