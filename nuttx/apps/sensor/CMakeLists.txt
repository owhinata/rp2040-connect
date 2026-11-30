# ##############################################################################
# nuttx/apps/sensor/CMakeLists.txt
#
# The "sensor" command: the Zephyr build's sensor shell (common/shell), the
# copy of Zephyr's sensor_shell_stream.c (common/compat), both with the
# prelude, and the shell's NuttX part (common/shell/port/nuttx).
# ##############################################################################

if(CONFIG_APP_SENSOR)
  nuttx_add_application(
    NAME sensor
    SRCS ${COMMON}/shell/sensor_shell.c ${COMMON}/compat/sensor_shell_stream.c
         ${COMMON}/shell/port/nuttx/sensor_shell_nuttx.c
    STACKSIZE ${CONFIG_APP_SENSOR_STACKSIZE}
    PRIORITY ${CONFIG_APP_SENSOR_PRIORITY}
    INCLUDE_DIRECTORIES ${COMPAT_INCLUDES} ${COMMON}/shell/include
                        ${COMMON}/shell/port/nuttx)
  set_source_files_properties(
    ${COMMON}/shell/sensor_shell.c ${COMMON}/compat/sensor_shell_stream.c
    PROPERTIES COMPILE_OPTIONS "${PRELUDE}")
endif()
