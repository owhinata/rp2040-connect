/* SPDX-License-Identifier: MIT */
/* The iterable section of the layer's socket implementations for the host
 * tests (freertos/tests/host_tests.cmake links with -Wl,-T,<this file>): the
 * board's common/compat/port/pico_sdk/ld/section_extra_post_text.incl inserted
 * into the host linker's default script.
 */
SECTIONS
{
    net_socket_register_area :
    {
        _net_socket_register_list_start = .;
        KEEP(*(SORT_BY_NAME(._net_socket_register.static.*)))
        _net_socket_register_list_end = .;
    }
}
INSERT AFTER .rodata;
