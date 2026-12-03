# ##############################################################################
# common/shell/kernel/port/nuttx/irqstack/CMakeLists.txt
#
# SPDX-License-Identifier: MIT
#
# The "irqstack" command (interrupt stack use), one of the kernel commands
# that the NuttX build adds to nsh's: a builtin application, added by
# nuttx/apps/CMakeLists.txt.
# ##############################################################################

if(CONFIG_APP_IRQSTACK)
  nuttx_add_application(
    NAME irqstack
    SRCS irqstack_main.c
    STACKSIZE ${CONFIG_APP_IRQSTACK_STACKSIZE}
    PRIORITY ${CONFIG_APP_IRQSTACK_PRIORITY})
endif()
