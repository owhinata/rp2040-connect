# SPDX-License-Identifier: MIT
# The FreeRTOS kernel on the Pico SDK for the RP2040, and the board's part
# of it (this directory, freertos/port), for a firmware under freertos/.
# include() this file after pico_sdk_init(), then call
#
#   freertos_kernel(<target>)
#
# after add_executable().  FREERTOS_KERNEL_PATH is the kernel's tree
# (freertos/script/setup.sh); the firmware's FreeRTOSConfig.h is on the
# target's include path.  It adds to the target:
#
# - the kernel with its RP2040 port, the library FreeRTOS-Kernel of the
#   kernel's tree (FreeRTOS_Kernel_import.cmake), which also ties the Pico
#   SDK's locks and sleeps to the tasks;
# - the board's part, tick.c of this directory (the tick hook: the time
#   slices, the catch-up of lost ticks with tick_catchup.h of
#   common/compat/include, on the target's include path, and
#   zephyr_compat_tick());
# - the FreeRTOS parts of the boundaries of the layer's Pico SDK part
#   (common/compat/port/pico_sdk): fault_os.c of this directory (the
#   running task's name and the stack overflow hook, for the fatal error
#   exit fault.c) and idle_os.h (the idle task's hook as the pass of
#   idle.c), with this directory on the include path; run_time.c of this
#   directory, the clock of the tasks' run time counters for "ps"
#   (run_time.h, which FreeRTOSConfig.h includes).

if(NOT DEFINED ENV{FREERTOS_KERNEL_PATH})
  message(FATAL_ERROR "FREERTOS_KERNEL_PATH is not set (source freertos/script/setup.sh)")
endif()
get_filename_component(FREERTOS_RP2040_DIR ${CMAKE_CURRENT_LIST_DIR} ABSOLUTE)

include($ENV{FREERTOS_KERNEL_PATH}/portable/ThirdParty/GCC/RP2040/FreeRTOS_Kernel_import.cmake)

function(freertos_kernel target)
  target_sources(${target} PRIVATE
    ${FREERTOS_RP2040_DIR}/fault_os.c
    ${FREERTOS_RP2040_DIR}/run_time.c
    ${FREERTOS_RP2040_DIR}/tick.c
  )
  target_include_directories(${target} PRIVATE ${FREERTOS_RP2040_DIR})
  target_link_libraries(${target} FreeRTOS-Kernel)
endfunction()
