# SPDX-License-Identifier: MIT
# The "kv" command of the Zephyr build: the shared
# common/shell/kv/kv_shell.c (set, sethex, get, delete, wipe) on the public
# header of the key-value store (common/services/kv/include: kv_store.h,
# common/services/kv/port/zephyr/kv_store.cmake).  include() this file from
# the application's CMakeLists.txt with COMMON_DIR set to the repository's
# common/; it adds the source to the application with the store
# (CONFIG_KV_STORE) and the shell.
if(CONFIG_KV_STORE AND CONFIG_SHELL)
  target_sources(app PRIVATE ${COMMON_DIR}/shell/kv/kv_shell.c)
  target_include_directories(app PRIVATE ${COMMON_DIR}/services/kv/include)
endif()
