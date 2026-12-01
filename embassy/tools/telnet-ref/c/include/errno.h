/* SPDX-License-Identifier: MIT */
/* The board's errno values (newlib's), so that the C reference logs the
 * same numbers as the firmware; errno is the harness's.
 */
#ifndef TELNET_REF_ERRNO_H
#define TELNET_REF_ERRNO_H
extern int harness_errno;
#define errno       harness_errno
#define EAGAIN      11
#define EINVAL      22
#define ENETDOWN    115
#define ENOTCONN    128
#define EOPNOTSUPP  95
#define ECONNRESET  104
#endif
