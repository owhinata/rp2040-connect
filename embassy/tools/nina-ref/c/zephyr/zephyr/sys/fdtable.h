/* SPDX-License-Identifier: MIT */
/* Zephyr's descriptor table as nina_socket.c uses it, for the
 * differential tests (tools/nina-ref): c/harness_socket.c implements it.
 */

#ifndef HARNESS_ZEPHYR_SYS_FDTABLE_H_
#define HARNESS_ZEPHYR_SYS_FDTABLE_H_

#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/types.h>

#define ZVFS_O_NONBLOCK 0x4000
#define ZVFS_MODE_IFSOCK 0140000

enum {
	ZVFS_F_GETFL = 3,
	ZVFS_F_SETFL = 4,
	ZFD_IOCTL_POLL_PREPARE = 0x100,
	ZFD_IOCTL_POLL_UPDATE,
	ZFD_IOCTL_POLL_OFFLOAD,
	ZFD_IOCTL_SET_LOCK,
};

struct fd_op_vtable {
	ssize_t (*read)(void *obj, void *buf, size_t sz);
	ssize_t (*write)(void *obj, const void *buf, size_t sz);
	int (*close)(void *obj);
	int (*ioctl)(void *obj, unsigned int request, va_list args);
};

int zvfs_reserve_fd(void);
void zvfs_finalize_typed_fd(int fd, void *obj, const struct fd_op_vtable *vtable, uint32_t mode);
void zvfs_free_fd(int fd);
void *zvfs_get_fd_obj_and_vtable(int fd, const struct fd_op_vtable **vtable, void **lock);

#endif /* HARNESS_ZEPHYR_SYS_FDTABLE_H_ */
