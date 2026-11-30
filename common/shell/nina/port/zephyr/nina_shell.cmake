# SPDX-License-Identifier: MIT
# The "nina" command of the Zephyr build: the shared
# common/shell/nina/nina_shell.c ("nina version" and, with
# CONFIG_NINA_PASSTHROUGH, "nina passthrough confirm"), on the public headers
# of the NINA driver (common/drivers/nina/include: nina_wifi.h,
# nina_passthrough.h), a Zephyr module of its own
# (common/drivers/nina/port/zephyr).  include() this file from the
# application's CMakeLists.txt with COMMON_DIR set to the repository's
# common/; it adds the source to the application with the driver
# (CONFIG_WIFI_NINA_LOCAL) and the shell.
if(CONFIG_WIFI_NINA_LOCAL AND CONFIG_SHELL)
  target_sources(app PRIVATE ${COMMON_DIR}/shell/nina/nina_shell.c)
  target_include_directories(app PRIVATE ${COMMON_DIR}/drivers/nina/include)
endif()
