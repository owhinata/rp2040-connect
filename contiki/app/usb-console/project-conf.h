/* SPDX-License-Identifier: Apache-2.0 */
/* The USB console's settings of Contiki-NG: the application's
 * project-conf.h, read first by the platform's contiki-conf.h
 * (contiki/platform; PROJECT_CONF_PATH, set by CMakeLists.txt as the
 * upstream make sets it).  The network is off: the build has Contiki-NG's
 * null network, MAC, radio and routing (platform/contiki_ng.cmake), which
 * os/contiki-main.c initializes and which do nothing.
 */

#ifndef PROJECT_CONF_H
#define PROJECT_CONF_H

/* No packet queue: nothing sends or receives a Contiki-NG packet. */
#define QUEUEBUF_CONF_ENABLED 0

/* os/contiki-main.c's start-up lines ("Starting Contiki-NG-...", the
 * network's drivers, the node's addresses) are left out: they would be
 * written before a terminal can have the USB port open, which drops them.
 * The other modules' levels keep Contiki-NG's default, none.
 */
#define LOG_CONF_LEVEL_MAIN LOG_LEVEL_NONE

#endif /* PROJECT_CONF_H */
