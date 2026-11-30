# ##############################################################################
# nuttx/apps/irqstack/CMakeLists.txt
#
# The "irqstack" command: interrupt stack use.
# ##############################################################################

if(CONFIG_APP_IRQSTACK)
  nuttx_add_application(
    NAME irqstack
    SRCS irqstack_main.c
    STACKSIZE ${CONFIG_APP_IRQSTACK_STACKSIZE}
    PRIORITY ${CONFIG_APP_IRQSTACK_PRIORITY})
endif()
