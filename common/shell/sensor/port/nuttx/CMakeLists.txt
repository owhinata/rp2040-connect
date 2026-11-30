# ##############################################################################
# common/shell/sensor/port/nuttx/CMakeLists.txt
#
# The "sensor" command: the Zephyr build's sensor shell
# (common/shell/sensor), the copy of Zephyr's sensor_shell_stream.c
# (common/compat), both with the prelude, and the command's NuttX part (this
# directory): a builtin application of the NuttX build, added by
# nuttx/apps/CMakeLists.txt.
# ##############################################################################

if(CONFIG_APP_SENSOR)
  nuttx_add_application(
    NAME sensor
    SRCS ${COMMON}/shell/sensor/sensor_shell.c
         ${COMMON}/compat/sensor_shell_stream.c sensor_shell_nuttx.c
    STACKSIZE ${CONFIG_APP_SENSOR_STACKSIZE}
    PRIORITY ${CONFIG_APP_SENSOR_PRIORITY}
    INCLUDE_DIRECTORIES ${COMPAT_INCLUDES} ${COMMON}/shell/include
                        ${CMAKE_CURRENT_LIST_DIR})
  set_source_files_properties(
    ${COMMON}/shell/sensor/sensor_shell.c ${COMMON}/compat/sensor_shell_stream.c
    PROPERTIES COMPILE_OPTIONS "${PRELUDE}")
endif()
