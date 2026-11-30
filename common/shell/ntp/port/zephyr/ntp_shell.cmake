# SPDX-License-Identifier: MIT
# The "ntp" command of the Zephyr build: the shared
# common/shell/ntp/ntp_shell.c ("ntp status") on the public header of the
# time synchronization (common/services/time_sync/include: time_sync.h,
# common/services/time_sync/port/zephyr/time_sync.cmake).  include() this
# file from the application's CMakeLists.txt with COMMON_DIR set to the
# repository's common/; it adds the source to the application with the
# service (CONFIG_TIME_SYNC) and the shell.
if(CONFIG_TIME_SYNC AND CONFIG_SHELL)
  target_sources(app PRIVATE ${COMMON_DIR}/shell/ntp/ntp_shell.c)
  target_include_directories(app PRIVATE ${COMMON_DIR}/services/time_sync/include)
endif()
