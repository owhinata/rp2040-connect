#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""The reduced copies of Zephyr's socket layer and descriptor table
(common/compat/net_offload) against Zephyr's files with the local patch
0011 (tests/run.sh applies it to the tree's HEAD in a scratch directory):
every function of a copy is the tree's text, whole or from its
opening brace (the copies name z_impl_zsock_*() zsock_*()), except those
listed in DIFFERENT with the reason; so are VTABLE_CALL() and the
declaration of zvfs_lock_fd_obj_and_vtable().  The tree's text is taken
without its user mode blocks (#ifdef CONFIG_USERSPACE ... #endif) and its
debug messages (NET_DBG()), which the copies leave out.

    net_offload_sync.py ZEPHYR_TREE COPIES_DIR    prints one "ok" line per check
"""

import re
import sys

FILES = [
    'lib/os/zvfs/zvfs_fdtable.c',
    'lib/os/zvfs/zvfs_poll.c',
    'subsys/net/lib/sockets/sockets.c',
]

# Functions of the copies that are not the tree's text, and why.
DIFFERENT = {
    ('lib/os/zvfs/zvfs_fdtable.c', '_check_fd'): 'no k_array_index_sanitize()',
    ('lib/os/zvfs/zvfs_fdtable.c', 'zvfs_reserve_fd'): 'no file offset',
    ('lib/os/zvfs/zvfs_poll.c', 'k_uptime_ticks'): 'the clock.h lines',
    ('lib/os/zvfs/zvfs_poll.c', 'sys_timepoint_calc'): 'the clock.h lines',
    ('lib/os/zvfs/zvfs_poll.c', 'sys_timepoint_timeout'): 'the clock.h lines',
    ('lib/os/zvfs/zvfs_poll.c', 'k_ticks_to_ms_floor32'): 'the clock.h lines',
    ('subsys/net/lib/sockets/sockets.c', 'zsock_socket'): 'the linker list',
    ('subsys/net/lib/sockets/sockets.c', 'zsock_poll'): 'an inline function there',
}

FUNC = re.compile(r'\n((?:static |inline )*[A-Za-z_][^\n;{]*?\b([A-Za-z_]\w*)\([^;{]*?\)\n\{\n.*?\n\}\n)',
                  re.S)


def tree_text(text):
    text = re.sub(r'\n#ifdef CONFIG_USERSPACE\n.*?\n#endif[^\n]*\n', '\n', text, flags=re.S)
    text = re.sub(r'\n[ \t]*NET_DBG\([^;]*\);\n\n?', '\n', text, flags=re.S)
    return re.sub(r'\n\n\n+', '\n\n', text)


def block(text, start, end):
    i = text.index(start)
    return text[i:text.index(end, i) + len(end)]


def main():
    ztree, copies = sys.argv[1], sys.argv[2]
    failed = 0

    def check(name, ok):
        nonlocal failed
        print(('ok  ' if ok else 'FAIL ') + name)
        failed += not ok

    for path in FILES:
        copy = open(f'{copies}/{path}').read()
        tree = tree_text(open(f'{ztree}/{path}').read())
        names = set()
        for m in FUNC.finditer(copy):
            body, name = m.group(1), m.group(2)
            names.add(name)
            if (path, name) in DIFFERENT:
                continue
            check(f'{path}: {name}()', body in tree or body[body.index('{'):] in tree)
        for key in DIFFERENT:
            if key[0] == path and key[1] not in names:
                check(f'{path}: {key[1]}() (listed as different) is in the copy', False)
    copy = open(f'{copies}/subsys/net/lib/sockets/sockets.c').read()
    tree = open(f'{ztree}/subsys/net/lib/sockets/sockets.c').read()
    check('subsys/net/lib/sockets/sockets.c: VTABLE_CALL()',
          block(copy, '#define VTABLE_CALL', '\t})\n') in tree)
    copy = open(f'{copies}/include/zephyr/sys/fdtable.h').read()
    tree = open(f'{ztree}/include/zephyr/sys/fdtable.h').read()
    check('include/zephyr/sys/fdtable.h: zvfs_lock_fd_obj_and_vtable()',
          block(copy, '/**\n * @brief Get underlying object pointer and vtable pointer from file\n'
                ' *        descriptor, with', 'struct k_mutex **lock);\n') in tree)
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
