# ##############################################################################
# nuttx/drivers/nina/CMakeLists.txt
#
# The NINA-W102 driver: the OS-independent core in common/drivers/nina and its
# NuttX binding in port/nuttx (usrsock sockets, the wlan0 network device, the
# Wi-Fi management of the compatibility layer, the SPI bus and the pins).  The
# options are ./Kconfig's.
# ##############################################################################

set(NINA ${COMMON}/drivers/nina)
set(SRCS)

if(CONFIG_NINA)
  list(APPEND SRCS ${NINA}/internal/nina_proto.c ${NINA}/port/nuttx/nina_os.c
       ${NINA}/internal/nina_wait.c ${NINA}/port/nuttx/nina_bus_rp2040.c)
  if(CONFIG_NINA_USRSOCK)
    list(APPEND SRCS ${NINA}/nina_sock.c ${NINA}/port/nuttx/nina_usrsock.c
         ${NINA}/port/nuttx/nina_poller.c)
  endif()
  if(CONFIG_NINA_DNS)
    list(APPEND SRCS ${NINA}/nina_dns.c)
  endif()
  if(CONFIG_NINA_NET)
    list(APPEND SRCS ${NINA}/nina_wifi.c ${NINA}/port/nuttx/nina_netdev.c
         ${NINA}/port/nuttx/nina_wifi_mgmt.c)
  endif()
endif()

# The passthrough mode: the core's relay, its host side on cdcacm and its
# module side.

if(CONFIG_NINA_PASSTHROUGH)
  list(APPEND SRCS ${NINA}/nina_passthrough.c
       ${NINA}/port/nuttx/nina_passthrough_os.c
       ${NINA}/port/nuttx/nina_passthrough_bus_rp2040.c)
endif()

if(SRCS)
  target_sources(drivers_platform PRIVATE ${SRCS})
  target_include_directories(
    drivers_platform PRIVATE ${NINA}/include ${NINA}/internal ${NINA}/port
                             ${NINA}/port/nuttx)
endif()

# wifi_profile.h of the application, for the Wi-Fi profile's reconnection.

if(CONFIG_NINA AND CONFIG_NINA_NET)
  target_include_directories(drivers_platform PRIVATE ${COMMON}/imu)
endif()
