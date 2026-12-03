/* SPDX-License-Identifier: Apache-2.0 */
/* A fake of the Pico SDK's hardware/spi.h for the NINA board's test: SPI1's
 * registers that the board reads and writes, its settings, and the polled
 * transfers (their bytes recorded; the received bytes are fake_spi_rx_byte).
 */

#ifndef FAKE_BOARD_HARDWARE_SPI_H
#define FAKE_BOARD_HARDWARE_SPI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SPI_SSPCR1_SSE_BITS      0x2u
#define SPI_SSPSR_BSY_BITS       0x10u
#define SPI_SSPSR_RNE_BITS       0x4u
#define SPI_SSPRIS_RORRIS_BITS   0x1u
#define SPI_SSPICR_RORIC_BITS    0x1u
#define SPI_SSPDMACR_TXDMAE_BITS 0x2u
#define SPI_SSPDMACR_RXDMAE_BITS 0x1u

#define SPI_CPOL_0    0
#define SPI_CPHA_0    0
#define SPI_MSB_FIRST 1

typedef struct {
  volatile uint32_t cr0, cr1, dr, sr, cpsr, imsc, ris, mis, icr, dmacr;
} spi_hw_t;

typedef struct fake_spi spi_inst_t;

struct fake_spi {
  spi_hw_t hw;
  unsigned int baudrate;
  unsigned int data_bits, cpol, cpha, order;
  /* The polled transfers: their count and the bytes of the last. */
  unsigned int polled;
  size_t polled_len;
  uint8_t polled_tx[256];
  uint8_t rx_byte;
};

extern struct fake_spi fake_spi1;
#define spi1 (&fake_spi1)

static inline spi_hw_t *
spi_get_hw(spi_inst_t *spi)
{
  return &spi->hw;
}
/*---------------------------------------------------------------------------*/
static inline unsigned int
spi_set_baudrate(spi_inst_t *spi, unsigned int baudrate)
{
  spi->baudrate = baudrate;
  return baudrate;
}
/*---------------------------------------------------------------------------*/
static inline void
spi_set_format(spi_inst_t *spi, unsigned int data_bits, int cpol, int cpha,
               int order)
{
  spi->data_bits = data_bits;
  spi->cpol = (unsigned int)cpol;
  spi->cpha = (unsigned int)cpha;
  spi->order = (unsigned int)order;
}
/*---------------------------------------------------------------------------*/
static inline unsigned int
spi_get_dreq(spi_inst_t *spi, bool is_tx)
{
  (void)spi;
  return is_tx ? 18u : 19u; /* DREQ_SPI1_TX, DREQ_SPI1_RX */
}
/*---------------------------------------------------------------------------*/
static inline void
fake_spi_polled(spi_inst_t *spi, const uint8_t *tx, uint8_t *rx, size_t len)
{
  spi->polled++;
  spi->polled_len = len;
  for(size_t i = 0; i < len; i++) {
    if(i < sizeof(spi->polled_tx)) {
      spi->polled_tx[i] = tx[i];
    }
    if(rx != NULL) {
      rx[i] = spi->rx_byte;
    }
  }
}
/*---------------------------------------------------------------------------*/
static inline int
spi_write_read_blocking(spi_inst_t *spi, const uint8_t *tx, uint8_t *rx,
                        size_t len)
{
  fake_spi_polled(spi, tx, rx, len);
  return (int)len;
}
/*---------------------------------------------------------------------------*/
static inline int
spi_write_blocking(spi_inst_t *spi, const uint8_t *tx, size_t len)
{
  fake_spi_polled(spi, tx, NULL, len);
  return (int)len;
}
/*---------------------------------------------------------------------------*/
#ifndef hw_set_bits
static inline void
hw_set_bits(volatile uint32_t *addr, uint32_t mask)
{
  *addr |= mask;
}
#endif

#endif /* FAKE_BOARD_HARDWARE_SPI_H */
