# SPDX-License-Identifier: MIT
# The "kv" command of the Zephyr build: the shared
# common/shell/kv/kv_shell.c (set, sethex, get, delete; no "kv wipe", this
# directory's kv_shell_os.h) on the public header of the key-value store
# (common/services/kv/include: kv_store.h,
# common/services/kv/port/zephyr/kv_store.cmake).  include() this file from
# the application's CMakeLists.txt with COMMON_DIR set to the repository's
# common/; it adds the source to the application with the store
# (CONFIG_KV_STORE) and the shell.
if(CONFIG_KV_STORE AND CONFIG_SHELL)
  set(kv_shell_source ${COMMON_DIR}/shell/kv/kv_shell.c)
  target_sources(app PRIVATE ${kv_shell_source})
  target_include_directories(app PRIVATE ${COMMON_DIR}/services/kv/include)
  set_property(SOURCE ${kv_shell_source} APPEND PROPERTY INCLUDE_DIRECTORIES
    ${COMMON_DIR}/shell/kv/port/zephyr)
endif()
