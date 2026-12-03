/* SPDX-License-Identifier: Apache-2.0 */
/* A fake of the Pico SDK's pico/unique_id.h for the host tests: the ID is
 * fake_unique_id (fake_pico.c).
 */

#ifndef FAKE_PICO_UNIQUE_ID_H
#define FAKE_PICO_UNIQUE_ID_H

#include <stdint.h>

#define PICO_UNIQUE_BOARD_ID_SIZE_BYTES 8

typedef struct {
  uint8_t id[PICO_UNIQUE_BOARD_ID_SIZE_BYTES];
} pico_unique_board_id_t;

extern pico_unique_board_id_t fake_unique_id;

void pico_get_unique_board_id(pico_unique_board_id_t *id_out);

#endif /* FAKE_PICO_UNIQUE_ID_H */
