# ##############################################################################
# nuttx/apps/bootsel/CMakeLists.txt
#
# The "bootsel" command: restart into BOOTSEL.
# ##############################################################################

if(CONFIG_APP_BOOTSEL)
  nuttx_add_application(
    NAME bootsel
    SRCS bootsel_main.c
    STACKSIZE ${CONFIG_APP_BOOTSEL_STACKSIZE}
    PRIORITY ${CONFIG_APP_BOOTSEL_PRIORITY})
endif()
