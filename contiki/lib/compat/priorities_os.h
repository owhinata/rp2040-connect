/* SPDX-License-Identifier: Apache-2.0 */
/* The Contiki-NG part of the port's thread priorities and stack sizes
 * (common/compat/include/priorities.h, which includes this header first).
 * Contiki-NG has no threads and the build starts none of the layer's
 * (zephyr_kernel_os_impl.h): the priorities are only the order that the
 * generic kernel part's types need (z_os_prio_t, larger more urgent), and
 * no stack of priorities.h is allocated.
 */

#ifndef PRIORITIES_OS_H
#define PRIORITIES_OS_H

#define APP_PRIO_FROM_ZEPHYR(p) (15 - (p))

#endif /* PRIORITIES_OS_H */
