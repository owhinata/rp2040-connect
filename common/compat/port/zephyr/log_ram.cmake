# SPDX-License-Identifier: MIT
# The RAM log and "dmesg" of the Zephyr build: the shared ring and front end
# (common/compat/log/log_ring.c, log_ram.c), this OS's part (log_ram_os_impl.h,
# app_log_os.h here), the log backend that stores Zephyr's log in it
# (log_ram_backend.c here) and the shared "dmesg" (common/shell/dmesg_shell.c).
# include() this file from the application's CMakeLists.txt with COMMON_DIR set
# to the repository's common/.
#
# The layer's directories are on the include path of these sources for ""
# includes only (-iquote): common/compat/include also holds the layer's
# substitutes of Zephyr's headers (its zephyr/), which must never replace
# Zephyr's <zephyr/...>.  The options are joined to their directories so that
# CMake does not merge the repeated -iquote.
set(log_ram_compat_dir ${COMMON_DIR}/compat)
set(log_ram_sources ${log_ram_compat_dir}/log/log_ram.c ${log_ram_compat_dir}/log/log_ring.c
  ${log_ram_compat_dir}/port/zephyr/log_ram_backend.c ${COMMON_DIR}/shell/dmesg_shell.c)
target_sources(app PRIVATE ${log_ram_sources})
set_property(SOURCE ${log_ram_sources} APPEND PROPERTY COMPILE_OPTIONS
  -iquote${log_ram_compat_dir}/port/zephyr -iquote${log_ram_compat_dir}/include
  -iquote${log_ram_compat_dir}/internal -iquote${log_ram_compat_dir}/port)
