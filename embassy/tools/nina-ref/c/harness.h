/* SPDX-License-Identifier: MIT */
/* What the C files of the differential tests share (c/harness.c,
 * harness_sock.c, harness_socket.c, harness_dns.c).
 */

#ifndef HARNESS_H_
#define HARNESS_H_

/* The core is compiled with the host's <errno.h>, where EOPNOTSUPP is
 * ENOTSUP; the board tells them apart (95 and 134).  The socket files are
 * compiled with this value of their own for EOPNOTSUPP instead, which
 * harness_c_to_board() maps to the board's 95.
 */
#define HARNESS_EOPNOTSUPP 1095

/* A result of the core (0, a count, or a host -errno) as the board's. */
int harness_c_to_board(int r);

#endif /* HARNESS_H_ */
