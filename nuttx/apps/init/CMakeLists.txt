# ##############################################################################
# nuttx/apps/init/CMakeLists.txt
#
# SPDX-License-Identifier: MIT
#
# The init task (CONFIG_INIT_ENTRYPOINT="rp2040_init_main"), a library and not
# a builtin command: nsh on the USB console without the login greeting (with
# nshlib's internal headers), the Telnet shell, and the application's start
# shared with the other builds (common/app/app_main.c and app_init.c, with the
# prelude).
# ##############################################################################

if(CONFIG_APP_INIT)
  nuttx_add_library(init)
  target_sources(init PRIVATE rp2040_init.c rp2040_telnet.c
                              ${COMMON}/app/app_main.c ${COMMON}/app/app_init.c)
  set_source_files_properties(${COMMON}/app/app_main.c ${COMMON}/app/app_init.c
                              PROPERTIES COMPILE_OPTIONS "${PRELUDE}")
  target_include_directories(
    init PRIVATE ${NUTTX_APPS_DIR}/nshlib ${COMPAT_INCLUDES} ${COMMON}/app
                 ${COMMON}/services/kv/include ${COMMON}/services/imu/include
                 ${COMMON}/services/time_sync/include
                 ${COMMON}/services/wifi_profile/include
                 ${COMMON}/drivers/nina/port/nuttx ${COMMON}/drivers/nina/include)
endif()
