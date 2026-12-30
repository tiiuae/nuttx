/****************************************************************************
 * drivers/can/mcp2518fd.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * MCP2518FD CAN lower-half framework.
 *
 * This is deliberately a framework, not a functional MCP2518FD driver yet.
 * The SPI framing and operation model are kept separate from the CAN lower
 * half so FIFO, bit-timing, filtering, and interrupt support can be added
 * incrementally.
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <debug.h>
#include <nuttx/can/can.h>
#include <nuttx/kmalloc.h>
#include <nuttx/mutex.h>
#include <nuttx/semaphore.h>
#include <nuttx/signal.h>
#include <nuttx/spi/spi.h>

#include "mcp2518fd.h"

#if defined(CONFIG_CAN) && defined(CONFIG_CAN_MCP2518FD)

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define MCP2518FD_SPI_CMD_RESET  0x00
#define MCP2518FD_SPI_CMD_READ   0x03
#define MCP2518FD_SPI_CMD_WRITE  0x02

#define MCP2518FD_SFR_C1CON     0x000
#define MCP2518FD_SFR_C1NBTCFG  0x004
#define MCP2518FD_SFR_C1DBTCFG  0x008
#define MCP2518FD_SFR_C1INT     0x01c
#define MCP2518FD_SFR_C1TREC    0x034
#define MCP2518FD_SFR_FLTCON0   0x1d0
#define MCP2518FD_SFR_FLTOBJ0   0x1f0
#define MCP2518FD_SFR_MASK0     0x1f4
#define MCP2518FD_SFR_OSC       0xe00
#define MCP2518FD_SFR_DEVID     0xe14
#define MCP2518FD_SFR_IOCON     0xe04
#define MCP2518FD_SFR_FIFOCON1  0x05c
#define MCP2518FD_SFR_FIFOSTA1  0x060
#define MCP2518FD_SFR_FIFOUA1   0x064
#define MCP2518FD_SFR_FIFOCON2  0x068
#define MCP2518FD_SFR_FIFOSTA2  0x06c
#define MCP2518FD_SFR_FIFOUA2   0x070
#define MCP2518FD_RAM_START     0x400
#define MCP2518FD_RAM_SIZE      0x800

#define MCP2518FD_C1CON_REQOP_MASK (7u << 24)
#define MCP2518FD_C1CON_REQOP_CONFIG (4u << 24)
#define MCP2518FD_C1CON_REQOP_CAN2 (6u << 24)
#define MCP2518FD_C1CON_REQOP_LOOPBACK (2u << 24)
#define MCP2518FD_C1CON_OPMOD_MASK (7u << 21)
#define MCP2518FD_C1CON_OPMOD_CONFIG (4u << 21)
#define MCP2518FD_C1CON_OPMOD_CAN2  (6u << 21)
#define MCP2518FD_C1CON_OPMOD_LOOPBACK (2u << 21)
#define MCP2518FD_C1CON_TXQEN        (1u << 20)
#define MCP2518FD_C1CON_STEF         (1u << 19)
#define MCP2518FD_C1CON_BRSDIS       (1u << 12)
#define MCP2518FD_C1INT_TXIF         (1u << 0)
#define MCP2518FD_C1INT_RXIF         (1u << 1)
#define MCP2518FD_C1INT_TXIE         (1u << 16)
#define MCP2518FD_C1INT_RXIE        (1u << 17)
#define MCP2518FD_C1INT_ECCIE       (1u << 24)
#define MCP2518FD_C1INT_SPICRCIE    (1u << 25)
#define MCP2518FD_C1INT_TXATIE      (1u << 26)
#define MCP2518FD_C1INT_RXOVIE      (1u << 27)
#define MCP2518FD_C1INT_SERRIE      (1u << 28)
#define MCP2518FD_C1INT_CERRIE      (1u << 29)
#define MCP2518FD_C1INT_WAKIE       (1u << 30)
#define MCP2518FD_C1INT_IVMIE       (1u << 31)
#define MCP2518FD_C1INT_ECCIF       (1u << 8)
#define MCP2518FD_C1INT_SPICRCIF    (1u << 9)
#define MCP2518FD_C1INT_TXATIF      (1u << 10)
#define MCP2518FD_C1INT_RXOVIF      (1u << 11)
#define MCP2518FD_C1INT_SERRIF      (1u << 12)
#define MCP2518FD_C1INT_CERRIF      (1u << 13)
#define MCP2518FD_C1INT_WAKIF       (1u << 14)
#define MCP2518FD_C1INT_IVMIF       (1u << 15)
#define MCP2518FD_C1INT_ERROR_FLAGS (0x0000ff00u)
#define MCP2518FD_C1TREC_RXWARN     (1u << 17)
#define MCP2518FD_C1TREC_TXWARN     (1u << 18)
#define MCP2518FD_C1TREC_RXBP       (1u << 19)
#define MCP2518FD_C1TREC_TXBP       (1u << 20)
#define MCP2518FD_C1TREC_TXBO       (1u << 21)
#define MCP2518FD_FIFO_TFNRFNIE     (1u << 0)
#define MCP2518FD_FIFO_TFERFFIE     (1u << 2)
#define MCP2518FD_FILTER_ENABLE     (1u << 7)
#define MCP2518FD_OSC_OSCRDY     (1u << 10)
#define MCP2518FD_OSC_PLLEN      (1u << 0)
#define MCP2518FD_IOCON_INTOD_BYTE 0x40
#define MCP2518FD_FIFO_PLSIZE_8    (0u << 29)
#define MCP2518FD_FIFO_PLSIZE_64   (7u << 29)
#define MCP2518FD_FIFO_SIZE_32     (31u << 24)
#define MCP2518FD_FIFO_SIZE_16     (15u << 24)
#define MCP2518FD_FIFO_FRESET      (1u << 10)
#define MCP2518FD_FIFO_TXEN        (1u << 7)
#define MCP2518FD_FIFO_UINC        (1u << 8)
#define MCP2518FD_FIFO_TXREQ       (1u << 9)
#define MCP2518FD_FIFO_EMPTY       (1u << 2)
#define MCP2518FD_FIFO_NOT_EMPTY   (1u << 0)
#define MCP2518FD_FIFO_NOT_FULL    (1u << 0)
#ifdef CONFIG_CAN_FD
#  define MCP2518FD_CAN_OBJECT_SIZE 72
#else
#  define MCP2518FD_CAN_OBJECT_SIZE 16
#endif
#define MCP2518FD_SPI_HDR        2
#define MCP2518FD_SFR_SIZE       4
#define MCP2518FD_PROBE_RETRIES  10
#define MCP2518FD_SAMPLE_POINT   800
#define MCP2518FD_MIN_TQ         4
#define MCP2518FD_MAX_TQ         25
#define MCP2518FD_MAX_RATE_ERROR 1000 /* 0.1%, expressed as 1/1000 */

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct mcp2518fd_can_s
{
  FAR struct mcp2518fd_config_s *config;
  mutex_t lock;
  sem_t txsem;
  uint8_t state;
  bool rxint_enabled;
  bool txint_enabled;
#ifdef CONFIG_CAN_ERRORS
  uint32_t olderrors;
#endif
  uint8_t *txbuf;
  uint8_t *rxbuf;
};

enum mcp2518fd_state_e
{
  MCP2518FD_STATE_UNINIT = 0,
  MCP2518FD_STATE_RESET,
  MCP2518FD_STATE_SETUP
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static void mcp2518fd_reset(FAR struct can_dev_s *dev);
static int mcp2518fd_setup(FAR struct can_dev_s *dev);
static void mcp2518fd_shutdown(FAR struct can_dev_s *dev);
static void mcp2518fd_rxint(FAR struct can_dev_s *dev, bool enable);
static void mcp2518fd_txint(FAR struct can_dev_s *dev, bool enable);
static int mcp2518fd_ioctl(FAR struct can_dev_s *dev, int cmd,
                           unsigned long arg);
static int mcp2518fd_remoterequest(FAR struct can_dev_s *dev, uint16_t id);
static int mcp2518fd_send(FAR struct can_dev_s *dev,
                          FAR struct can_msg_s *msg);
static bool mcp2518fd_txready(FAR struct can_dev_s *dev);
static bool mcp2518fd_txempty(FAR struct can_dev_s *dev);
static void mcp2518fd_interrupt(FAR struct mcp2518fd_config_s *config,
                                FAR void *arg);
static uint32_t mcp2518fd_interrupt_enables(
                          FAR struct mcp2518fd_can_s *priv);
#ifdef CONFIG_CAN_ERRORS
static void mcp2518fd_error(FAR struct can_dev_s *dev, uint32_t cint,
                            uint32_t trec);
#endif

static int mcp2518fd_read(FAR struct mcp2518fd_can_s *priv,
                          uint16_t address, FAR uint8_t *data, uint8_t len);
static int mcp2518fd_write(FAR struct mcp2518fd_can_s *priv,
                           uint16_t address, FAR const uint8_t *data,
                           uint8_t len);
static int mcp2518fd_read32(FAR struct mcp2518fd_can_s *priv,
                            uint16_t address, FAR uint32_t *value);
static int mcp2518fd_write32(FAR struct mcp2518fd_can_s *priv,
                             uint16_t address, uint32_t value);
static int mcp2518fd_probe(FAR struct mcp2518fd_can_s *priv);
static int mcp2518fd_request_config(FAR struct mcp2518fd_can_s *priv);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct can_ops_s g_mcp2518fdops =
{
  mcp2518fd_reset,
  mcp2518fd_setup,
  mcp2518fd_shutdown,
  mcp2518fd_rxint,
  mcp2518fd_txint,
  mcp2518fd_ioctl,
  mcp2518fd_remoterequest,
  mcp2518fd_send,
  mcp2518fd_txready,
  mcp2518fd_txempty
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static void mcp2518fd_spi_config(FAR struct mcp2518fd_can_s *priv)
{
  SPI_SETFREQUENCY(priv->config->spi, CONFIG_MCP2518FD_SPI_SCK_FREQUENCY);
  SPI_SETMODE(priv->config->spi, MCP2518FD_SPI_MODE);
  SPI_SETBITS(priv->config->spi, 8);
  SPI_HWFEATURES(priv->config->spi, 0);
}

struct mcp2518fd_bittiming_s
{
  uint8_t brp;
  uint8_t tseg1;
  uint8_t tseg2;
  uint8_t sjw;
  uint32_t bitrate;
  uint32_t sample_point;
};

/* Find nominal timing using 8..25 TQ per bit and an 80 percent sample point
 * target. The values returned in the register fields are encoded as length
 * minus one.
 */

static int mcp2518fd_bittiming(FAR struct mcp2518fd_can_s *priv,
                               FAR struct mcp2518fd_bittiming_s *timing,
                               uint32_t target, uint32_t min_tq)
{
  uint32_t clock = priv->config->canclk;
  uint64_t best_error = UINT64_MAX;
  uint64_t best_denominator = 0;
  uint32_t best_sample_error = UINT32_MAX;
  uint32_t best_tq = 0;
  uint32_t prescaler;
  uint32_t total_tq;
  uint32_t tseg2;

  if (clock == 0 || target == 0)
    {
      return -EINVAL;
    }

  for (prescaler = 1; prescaler <= 256; prescaler++)
    {
      for (total_tq = min_tq;
           total_tq <= MCP2518FD_MAX_TQ; total_tq++)
        {
          uint64_t denominator = (uint64_t)prescaler * total_tq;
          uint64_t requested = (uint64_t)target * denominator;
          uint64_t error = requested > clock ? requested - clock :
                                                clock - requested;

          for (tseg2 = 1; tseg2 <= 128; tseg2++)
            {
              uint32_t tseg1 = total_tq - 1 - tseg2;
              uint32_t sample;
              uint32_t sample_error;
              uint32_t sjw;

              if (tseg1 < 1 || tseg1 > 256)
                {
                  continue;
                }

              sample = ((1 + tseg1) * 1000) / total_tq;
              sample_error = sample > MCP2518FD_SAMPLE_POINT ?
                sample - MCP2518FD_SAMPLE_POINT :
                MCP2518FD_SAMPLE_POINT - sample;
              sjw = tseg2 < 4 ? tseg2 : 4;

              if (error < best_error ||
                  (error == best_error &&
                   (sample_error < best_sample_error ||
                    (sample_error == best_sample_error &&
                     total_tq > best_tq))))
                {
                  timing->brp = (uint8_t)(prescaler - 1);
                  timing->tseg1 = (uint8_t)(tseg1 - 1);
                  timing->tseg2 = (uint8_t)(tseg2 - 1);
                  timing->sjw = (uint8_t)(sjw - 1);
                  timing->bitrate = (uint32_t)(clock / denominator);
                  timing->sample_point = sample;
                  best_error = error;
                  best_denominator = denominator;
                  best_sample_error = sample_error;
                  best_tq = total_tq;
                }
            }
        }
    }

  if (best_tq == 0 ||
      best_error * MCP2518FD_MAX_RATE_ERROR >
      (uint64_t)target * best_denominator)
    {
      canerr("ERROR: no MCP2518FD timing within 0.1%% for %" PRIu32
             " Hz at %" PRIu32 " Hz clock\n", target, clock);
      return -ERANGE;
    }

  return OK;
}

/* MCP2518FD commands contain a 4-bit command followed by a 12-bit address.
 * Thus the first two transmitted bytes are {command/address[11:8],
 * address[7:0]}.
 */

static void mcp2518fd_spi_header(FAR uint8_t *header, uint8_t command,
                                 uint16_t address)
{
  header[0] = (uint8_t)((command << 4) | ((address >> 8) & 0x0f));
  header[1] = (uint8_t)address;
}

static int mcp2518fd_reset_hw(FAR struct mcp2518fd_can_s *priv)
{
  FAR struct spi_dev_s *spi = priv->config->spi;

  SPI_LOCK(spi, true);
  mcp2518fd_spi_config(priv);
  SPI_SELECT(spi, SPIDEV_CANBUS(priv->config->devid), true);
  mcp2518fd_spi_header(priv->txbuf, MCP2518FD_SPI_CMD_RESET, 0);
  SPI_SNDBLOCK(spi, priv->txbuf, MCP2518FD_SPI_HDR);
  SPI_SELECT(spi, SPIDEV_CANBUS(priv->config->devid), false);
  SPI_LOCK(spi, false);
  nxsig_usleep(1000);
  return OK;
}

/* These helpers are the hardware access boundary for the rest of the driver.
 * SFRs are byte-addressed and the least significant byte is at the lowest
 * address.  Keep the chip-select asserted for the complete SPI transaction.
 */

static int mcp2518fd_read(FAR struct mcp2518fd_can_s *priv,
                          uint16_t address, FAR uint8_t *data, uint8_t len)
{
  FAR struct spi_dev_s *spi = priv->config->spi;
  uint8_t header[MCP2518FD_SPI_HDR];

  if (data == NULL || len == 0 || address > 0x0fff)
    {
      return -EINVAL;
    }

  /* Do not use the TX object buffer for the SPI command header.  A RAM
   * readback can happen while that buffer still holds the object being
   * verified; reusing it would corrupt the first two TX bytes.
   */

  mcp2518fd_spi_header(header, MCP2518FD_SPI_CMD_READ, address);
  SPI_LOCK(spi, true);
  mcp2518fd_spi_config(priv);
  SPI_SELECT(spi, SPIDEV_CANBUS(priv->config->devid), true);
  SPI_SNDBLOCK(spi, header, MCP2518FD_SPI_HDR);
  SPI_RECVBLOCK(spi, data, len);
  SPI_SELECT(spi, SPIDEV_CANBUS(priv->config->devid), false);
  SPI_LOCK(spi, false);

#ifdef CONFIG_MCP2518FD_REGDEBUG
  caninfo("MCP2518FD read 0x%03x (%u bytes)\n", address, len);
#endif
  return OK;
}

static int mcp2518fd_write(FAR struct mcp2518fd_can_s *priv,
                           uint16_t address, FAR const uint8_t *data,
                           uint8_t len)
{
  FAR struct spi_dev_s *spi = priv->config->spi;
  uint8_t header[MCP2518FD_SPI_HDR];

  if (data == NULL || len == 0 || address > 0x0fff)
    {
      return -EINVAL;
    }

  /* Keep the command header separate from data. RAM writes pass the
   * encoded TX object as data, and using priv->txbuf here would overwrite
   * its first two bytes before the SPI payload is sent.
   */

  mcp2518fd_spi_header(header, MCP2518FD_SPI_CMD_WRITE, address);
  SPI_LOCK(spi, true);
  mcp2518fd_spi_config(priv);
  SPI_SELECT(spi, SPIDEV_CANBUS(priv->config->devid), true);
  SPI_SNDBLOCK(spi, header, MCP2518FD_SPI_HDR);
  SPI_SNDBLOCK(spi, data, len);
  SPI_SELECT(spi, SPIDEV_CANBUS(priv->config->devid), false);
  SPI_LOCK(spi, false);

#ifdef CONFIG_MCP2518FD_REGDEBUG
  caninfo("MCP2518FD write 0x%03x (%u bytes)\n", address, len);
#endif
  return OK;
}

static void mcp2518fd_put32(FAR uint8_t *data, uint32_t value)
{
  data[0] = (uint8_t)value;
  data[1] = (uint8_t)(value >> 8);
  data[2] = (uint8_t)(value >> 16);
  data[3] = (uint8_t)(value >> 24);
}

static uint32_t mcp2518fd_get32(FAR const uint8_t *data)
{
  return (uint32_t)data[0] |
         ((uint32_t)data[1] << 8) |
         ((uint32_t)data[2] << 16) |
         ((uint32_t)data[3] << 24);
}

static int mcp2518fd_read32(FAR struct mcp2518fd_can_s *priv,
                            uint16_t address, FAR uint32_t *value)
{
  uint8_t data[MCP2518FD_SFR_SIZE];
  int ret;

  if (value == NULL)
    {
      return -EINVAL;
    }

  ret = mcp2518fd_read(priv, address, data, sizeof(data));
  if (ret < 0)
    {
      return ret;
    }

  *value = mcp2518fd_get32(data);

  return OK;
}

static int mcp2518fd_write32(FAR struct mcp2518fd_can_s *priv,
                             uint16_t address, uint32_t value)
{
  uint8_t data[MCP2518FD_SFR_SIZE];

  mcp2518fd_put32(data, value);

  return mcp2518fd_write(priv, address, data, sizeof(data));
}

/* Message RAM is accessed with the same READ/WRITE SPI commands as the SFRs.
 * The controller allocates FIFO objects dynamically; their actual addresses
 * must be obtained from the FIFO User Address registers rather than assumed
 * by the driver.
 */

static int mcp2518fd_ram_read(FAR struct mcp2518fd_can_s *priv,
                              uint32_t address, FAR uint8_t *data,
                              uint8_t len)
{
  if (address >= MCP2518FD_RAM_SIZE || len == 0 ||
      address + len > MCP2518FD_RAM_SIZE)
    {
      return -EINVAL;
    }

  return mcp2518fd_read(priv, (uint16_t)(MCP2518FD_RAM_START + address),
                        data, len);
}

static int mcp2518fd_ram_write(FAR struct mcp2518fd_can_s *priv,
                               uint32_t address, FAR const uint8_t *data,
                               uint8_t len)
{
  if (address >= MCP2518FD_RAM_SIZE || len == 0 ||
      address + len > MCP2518FD_RAM_SIZE)
    {
      return -EINVAL;
    }

  return mcp2518fd_write(priv, (uint16_t)(MCP2518FD_RAM_START + address),
                         data, len);
}

static int mcp2518fd_fifo_configure(FAR struct mcp2518fd_can_s *priv)
{
  uint32_t rxcon;
  uint32_t txcon;
  uint8_t rx_fifo = priv->config->rx_fifo;
  uint8_t tx_fifo = priv->config->tx_fifo;
  uint16_t rxcon_addr;
  uint16_t txcon_addr;
  uint32_t rxua;
  uint32_t txua;
  uint8_t rx_depth;
  uint8_t tx_depth;
  uint32_t payload;
  int ret;

  if (rx_fifo == 0)
    {
      rx_fifo = 1;
    }

  if (tx_fifo == 0)
    {
      tx_fifo = 2;
    }

  /* The FIFO register groups are spaced by 0x0c bytes. */

  if (rx_fifo > 31 || tx_fifo > 31 || rx_fifo == tx_fifo)
    {
      return -EINVAL;
    }

  rxcon_addr = MCP2518FD_SFR_FIFOCON1 + (rx_fifo - 1) * 0x0c;
  txcon_addr = MCP2518FD_SFR_FIFOCON1 + (tx_fifo - 1) * 0x0c;

  /* FD objects require 72 bytes (8-byte header plus 64-byte data area). A
   * 16-entry RX FIFO and an 8-entry TX FIFO fit in the 2 KiB message RAM.
   */

#ifdef CONFIG_CAN_FD
  rx_depth = 16;
  tx_depth = 8;
  payload = MCP2518FD_FIFO_PLSIZE_64;
#else
  rx_depth = rx_fifo == 1 ? 32 : 16;
  tx_depth = tx_fifo == 2 ? 16 : 32;
  payload = MCP2518FD_FIFO_PLSIZE_8;
#endif

  /* Use the RX not-empty interrupt for the receive FIFO and TX empty
   * interrupt for the transmit FIFO. TX not-full remains disabled.
   */

  rxcon = payload | ((uint32_t)(rx_depth - 1) << 24) |
          MCP2518FD_FIFO_FRESET;
  txcon = payload | ((uint32_t)(tx_depth - 1) << 24) |
          MCP2518FD_FIFO_TXEN | MCP2518FD_FIFO_FRESET;

  ret = mcp2518fd_write32(priv, rxcon_addr, rxcon);
  if (ret < 0)
    {
      return ret;
    }

  ret = mcp2518fd_write32(priv, txcon_addr, txcon);
  if (ret < 0)
    {
      return ret;
    }

  ret = mcp2518fd_read32(priv, txcon_addr, &txcon);
  if (ret < 0)
    {
      return ret;
    }

  txcon |= MCP2518FD_FIFO_TFERFFIE;
  ret = mcp2518fd_write32(priv, txcon_addr, txcon);
  if (ret < 0)
    {
      return ret;
    }

  ret = mcp2518fd_read32(priv,
                         MCP2518FD_SFR_FIFOUA1 + (rx_fifo - 1) * 0x0c,
                         &rxua);
  if (ret < 0)
    {
      return ret;
    }

  ret = mcp2518fd_read32(priv,
                         MCP2518FD_SFR_FIFOUA1 + (tx_fifo - 1) * 0x0c,
                         &txua);
  if (ret < 0)
    {
      return ret;
    }

  priv->config->rx_fifo = rx_fifo;
  priv->config->tx_fifo = tx_fifo;

  caninfo("MCP2518FD FIFOs: RX=%u (%u entries), TX=%u (%u entries), "
          "payload=%u, RXUA=0x%03" PRIx32 ", TXUA=0x%03" PRIx32 "\n",
          rx_fifo, rx_depth, tx_fifo, tx_depth,
#ifdef CONFIG_CAN_FD
          64,
#else
          8,
#endif
          rxua, txua);
  return OK;
}

static int mcp2518fd_filter_configure(FAR struct mcp2518fd_can_s *priv)
{
  uint32_t fltcon;
  int ret;

  /* Filter 0 with a zero mask accepts every standard and extended frame.
   * Route it to the selected receive FIFO.
   */

  ret = mcp2518fd_write32(priv, MCP2518FD_SFR_FLTOBJ0, 0);
  if (ret < 0)
    {
      return ret;
    }

  ret = mcp2518fd_write32(priv, MCP2518FD_SFR_MASK0, 0);
  if (ret < 0)
    {
      return ret;
    }

  /* FnBP contains the FIFO number (FIFO1 is encoded as 1), not the
   * zero-based register-array index used for the FIFO SFR address.
   */

  fltcon = MCP2518FD_FILTER_ENABLE | priv->config->rx_fifo;
  return mcp2518fd_write32(priv, MCP2518FD_SFR_FLTCON0, fltcon);
}

static uint32_t mcp2518fd_object_id(uint32_t id, bool extid)
{
  if (extid)
    {
      return ((id & 0x3ffffu) << 11) | ((id >> 18) & 0x7ffu);
    }

  return id & 0x7ffu;
}

static uint32_t mcp2518fd_object_getid(uint32_t word, bool extid)
{
  if (extid)
    {
      return ((word & 0x7ffu) << 18) | ((word >> 11) & 0x3ffffu);
    }

  return word & 0x7ffu;
}

static int mcp2518fd_encode_tx(FAR struct can_msg_s *msg,
                               FAR uint8_t *object)
{
  uint32_t id;
  uint32_t flags;
  uint8_t dlc = msg->cm_hdr.ch_dlc;
  uint8_t nbytes;
#ifdef CONFIG_CAN_FD
  bool edl = msg->cm_hdr.ch_edl;
  bool brs = msg->cm_hdr.ch_brs;
  bool esi = msg->cm_hdr.ch_esi;
#else
  const bool edl = false;
  const bool brs = false;
  const bool esi = false;
#endif
#ifdef CONFIG_CAN_EXTID
  bool extid = false;

  extid = msg->cm_hdr.ch_extid;
#else
  const bool extid = false;
#endif

  nbytes = can_dlc2bytes(dlc);
  if ((!edl && dlc > 8) || (!edl && (brs || esi)) ||
      (edl && (msg->cm_hdr.ch_rtr || dlc > 15)) ||
      (!extid && msg->cm_hdr.ch_id > CAN_MAX_STDMSGID))
    {
      return -EINVAL;
    }

#ifndef CONFIG_CAN_FD
  if (dlc > 8)
    {
      return -EINVAL;
    }
#endif

#ifdef CONFIG_CAN_EXTID
  if (extid && msg->cm_hdr.ch_id > CAN_MAX_EXTMSGID)
    {
      return -EINVAL;
    }
#endif

  memset(object, 0, MCP2518FD_CAN_OBJECT_SIZE);
  id = mcp2518fd_object_id(msg->cm_hdr.ch_id, extid);
  flags = dlc;
#ifdef CONFIG_CAN_USE_RTR
  if (msg->cm_hdr.ch_rtr)
    {
      flags |= (1u << 5);
    }
#endif

  if (extid)
    {
      flags |= (1u << 4);
    }

#ifdef CONFIG_CAN_FD
  if (edl)
    {
      flags |= (1u << 7);
    }

  if (brs)
    {
      flags |= (1u << 6);
    }

  if (esi)
    {
      flags |= (1u << 8);
    }
#endif

  mcp2518fd_put32(object, id);
  mcp2518fd_put32(object + 4, flags);
  if (!msg->cm_hdr.ch_rtr)
    {
      memcpy(object + 8, msg->cm_data, nbytes);
    }

  return OK;
}

static int mcp2518fd_decode_rx(FAR const uint8_t *object,
                               FAR struct can_msg_s *msg)
{
  uint32_t idword = mcp2518fd_get32(object);
  uint32_t flags = mcp2518fd_get32(object + 4);
  uint8_t dlc = flags & 0x0f;
  uint8_t nbytes = can_dlc2bytes(dlc);
  bool edl = (flags & (1u << 7)) != 0;
#ifdef CONFIG_CAN_EXTID
  bool extid = (flags & (1u << 4)) != 0;
#else
  bool extid = false;

  /* Do not pass an extended frame to the CAN upper half when extended-ID
   * support is not compiled in.
   */

  if ((flags & (1u << 4)) != 0)
    {
      canerr("ERROR: dropping extended MCP2518FD RX frame; "
             "CONFIG_CAN_EXTID is disabled\n");
      return -EOPNOTSUPP;
    }

#endif

  if (!edl && dlc > 8)
    {
      return -EIO;
    }

#ifndef CONFIG_CAN_FD
  if (edl)
    {
      return -EOPNOTSUPP;
    }
#endif

  memset(msg, 0, sizeof(*msg));
  msg->cm_hdr.ch_id = mcp2518fd_object_getid(idword, extid);
  msg->cm_hdr.ch_dlc = dlc;
  msg->cm_hdr.ch_rtr = (flags & (1u << 5)) != 0;
#ifdef CONFIG_CAN_FD
  msg->cm_hdr.ch_edl = edl;
  msg->cm_hdr.ch_brs = (flags & (1u << 6)) != 0;
  msg->cm_hdr.ch_esi = (flags & (1u << 8)) != 0;
#endif
#ifdef CONFIG_CAN_EXTID
  msg->cm_hdr.ch_extid = extid;
#endif
  memcpy(msg->cm_data, object + 8, nbytes);
  return OK;
}

static uint32_t mcp2518fd_interrupt_enables(
                          FAR struct mcp2518fd_can_s *priv)
{
  uint32_t cint = 0;

  if (priv->txint_enabled)
    {
      cint |= MCP2518FD_C1INT_TXIE;
    }

  if (priv->rxint_enabled)
    {
      cint |= MCP2518FD_C1INT_RXIE;
    }

#ifdef CONFIG_CAN_ERRORS
  cint |= MCP2518FD_C1INT_CERRIE |
          MCP2518FD_C1INT_SERRIE |
          MCP2518FD_C1INT_RXOVIE;
#endif
  return cint;
}

#ifdef CONFIG_CAN_ERRORS
static void mcp2518fd_error(FAR struct can_dev_s *dev, uint32_t cint,
                            uint32_t trec)
{
  FAR struct mcp2518fd_can_s *priv = dev->cd_priv;
  struct can_hdr_s hdr;
  uint8_t data[CAN_ERROR_DLC];
  uint32_t status;
  bool was_busoff;
  uint16_t errbits = 0;
  int ret;

  /* C1INT flags are event indications and are cleared after this handler.
   * Do not include them in duplicate suppression: the same event may
   * legitimately happen again after being cleared.  C1TREC, in contrast,
   * reports persistent error states, so only report those on transitions
   * unless a fresh C1INT event also needs reporting.
   */

  status = trec & (MCP2518FD_C1TREC_RXWARN |
                   MCP2518FD_C1TREC_TXWARN |
                   MCP2518FD_C1TREC_RXBP |
                   MCP2518FD_C1TREC_TXBP |
                   MCP2518FD_C1TREC_TXBO);

  if ((cint & MCP2518FD_C1INT_ERROR_FLAGS) == 0 &&
      status == priv->olderrors)
    {
      return;
    }

  was_busoff = (priv->olderrors & MCP2518FD_C1TREC_TXBO) != 0;
  priv->olderrors = status;
  memset(data, 0, sizeof(data));

  if ((trec & MCP2518FD_C1TREC_TXBO) != 0)
    {
      errbits |= CAN_ERROR_BUSOFF;
    }
  else if (was_busoff)
    {
      errbits |= CAN_ERROR_RESTARTED;
    }

  if ((trec & MCP2518FD_C1TREC_RXBP) != 0)
    {
      data[1] |= CAN_ERROR1_RXPASSIVE;
    }

  if ((trec & MCP2518FD_C1TREC_TXBP) != 0)
    {
      data[1] |= CAN_ERROR1_TXPASSIVE;
    }

  if ((trec & MCP2518FD_C1TREC_RXWARN) != 0)
    {
      data[1] |= CAN_ERROR1_RXWARNING;
    }

  if ((trec & MCP2518FD_C1TREC_TXWARN) != 0)
    {
      data[1] |= CAN_ERROR1_TXWARNING;
    }

  if ((cint & MCP2518FD_C1INT_RXOVIF) != 0)
    {
      data[1] |= CAN_ERROR1_RXOVERFLOW;
    }

  if ((cint & (MCP2518FD_C1INT_TXATIF |
               MCP2518FD_C1INT_SERRIF |
               MCP2518FD_C1INT_CERRIF |
               MCP2518FD_C1INT_ECCIF |
               MCP2518FD_C1INT_SPICRCIF |
               MCP2518FD_C1INT_IVMIF |
               MCP2518FD_C1INT_WAKIF)) != 0)
    {
      errbits |= CAN_ERROR_CONTROLLER;
    }

  if (errbits == 0 && data[1] == 0)
    {
      errbits = CAN_ERROR_CONTROLLER;
    }

  memset(&hdr, 0, sizeof(hdr));
  hdr.ch_id = errbits;
  hdr.ch_dlc = CAN_ERROR_DLC;
  hdr.ch_error = 1;

  ret = can_receive(dev, &hdr, data);
  if (ret < 0)
    {
      canerr("ERROR: MCP2518FD can_receive(error) failed: %d\n", ret);
    }
}
#endif

static int mcp2518fd_start(FAR struct mcp2518fd_can_s *priv)
{
  uint32_t c1con;
  uint32_t fifocon;
  uint32_t cint;
  uint32_t reqop;
  uint32_t opmod;
  int retry;
  int ret;

  /* Enable the receive FIFO not-empty source.  TX interrupt enable is
   * controlled by the CAN upper half through mcp2518fd_txint().
   */

  ret = mcp2518fd_read32(priv,
                         MCP2518FD_SFR_FIFOCON1 +
                         (priv->config->rx_fifo - 1) * 0x0c, &fifocon);
  if (ret < 0)
    {
      return ret;
    }

  fifocon |= MCP2518FD_FIFO_TFNRFNIE;
  ret = mcp2518fd_write32(priv,
                          MCP2518FD_SFR_FIFOCON1 +
                          (priv->config->rx_fifo - 1) * 0x0c, fifocon);
  if (ret < 0)
    {
      return ret;
    }

  ret = mcp2518fd_read32(priv, MCP2518FD_SFR_C1CON, &c1con);
  if (ret < 0)
    {
      return ret;
    }

  c1con &= ~MCP2518FD_C1CON_REQOP_MASK;
#ifdef CONFIG_CAN_LOOPBACK
  reqop = MCP2518FD_C1CON_REQOP_LOOPBACK;
  opmod = MCP2518FD_C1CON_OPMOD_LOOPBACK;
#elif defined(CONFIG_CAN_FD)
  /* Normal CAN FD mode also accepts classic CAN frames.
   */

  reqop = 0;
  opmod = 0;
#else
  reqop = MCP2518FD_C1CON_REQOP_CAN2;
  opmod = MCP2518FD_C1CON_OPMOD_CAN2;
#endif
  c1con |= reqop;
  ret = mcp2518fd_write32(priv, MCP2518FD_SFR_C1CON, c1con);
  if (ret < 0)
    {
      return ret;
    }

  for (retry = 0; retry < MCP2518FD_PROBE_RETRIES; retry++)
    {
      ret = mcp2518fd_read32(priv, MCP2518FD_SFR_C1CON, &c1con);
      if (ret < 0)
        {
          return ret;
        }

      if ((c1con & MCP2518FD_C1CON_OPMOD_MASK) == opmod)
        {
          break;
        }

      nxsig_usleep(1000);
    }

  if (retry == MCP2518FD_PROBE_RETRIES)
    {
      canerr("ERROR: MCP2518FD did not enter requested mode: C1CON=0x%08"
             PRIx32 "\n", c1con);
      return -ETIMEDOUT;
    }

  priv->rxint_enabled = true;
  priv->txint_enabled = false;
  cint = mcp2518fd_interrupt_enables(priv);
  ret = mcp2518fd_write32(priv, MCP2518FD_SFR_C1INT, cint);
  if (ret < 0)
    {
      return ret;
    }

  caninfo("MCP2518FD entered %s mode: C1CON=0x%08" PRIx32 "\n",
#ifdef CONFIG_CAN_LOOPBACK
          "internal loopback",
#elif defined(CONFIG_CAN_FD)
          "CAN FD",
#else
          "CAN 2.0B",
#endif
          c1con);
  return OK;
}

static int mcp2518fd_probe(FAR struct mcp2518fd_can_s *priv)
{
  uint32_t devid;
  uint32_t osc;
  uint32_t c1con;
  int ret;
  int retry;

  ret = mcp2518fd_read32(priv, MCP2518FD_SFR_DEVID, &devid);
  if (ret < 0)
    {
      return ret;
    }

  /* The upper 24 bits of DEVID are reserved and read as zero.  Do not
   * the silicon revision; future MCP2518FD revisions may change it.
   */

  if ((devid & 0xffffff00u) != 0)
    {
      canerr("ERROR: invalid MCP2518FD DEVID 0x%08" PRIx32 "\n", devid);
      return -ENODEV;
    }

  for (retry = 0; retry < MCP2518FD_PROBE_RETRIES; retry++)
    {
      ret = mcp2518fd_read32(priv, MCP2518FD_SFR_OSC, &osc);
      if (ret < 0)
        {
          return ret;
        }

      if ((osc & MCP2518FD_OSC_OSCRDY) != 0)
        {
          break;
        }

      nxsig_usleep(1000);
    }

  if (retry == MCP2518FD_PROBE_RETRIES)
    {
      canerr("ERROR: MCP2518FD oscillator is not ready\n");
      return -ETIMEDOUT;
    }

  /* The configured 20/40 MHz clock is used directly.  MCP2518FD's PLL is
   * for a 4 MHz input and must not be enabled with either clock option.
   */

  if ((osc & MCP2518FD_OSC_PLLEN) != 0)
    {
      canerr("ERROR: MCP2518FD PLL enabled with %u Hz clock: OSC=0x%08"
             PRIu32 "\n", (unsigned int)MCP2518FD_CAN_CLOCK, osc);
      return -EINVAL;
    }

  ret = mcp2518fd_read32(priv, MCP2518FD_SFR_C1CON, &c1con);
  if (ret < 0)
    {
      return ret;
    }

  if ((c1con & MCP2518FD_C1CON_OPMOD_MASK) !=
      MCP2518FD_C1CON_OPMOD_CONFIG)
    {
      canerr("ERROR: MCP2518FD is not in Configuration mode: "
             "C1CON=0x%08" PRIx32 "\n", c1con);
      return -EIO;
    }

  caninfo("MCP2518FD detected: DEVID=0x%02" PRIx32 ", OSC=0x%08" PRIx32
          ", C1CON=0x%08" PRIx32 "\n", devid, osc, c1con);
  return OK;
}

static int mcp2518fd_request_config(FAR struct mcp2518fd_can_s *priv)
{
  uint32_t c1con;
  int ret;
  int retry;

  ret = mcp2518fd_read32(priv, MCP2518FD_SFR_C1CON, &c1con);
  if (ret < 0)
    {
      return ret;
    }

  c1con = (c1con & ~MCP2518FD_C1CON_REQOP_MASK) |
          MCP2518FD_C1CON_REQOP_CONFIG;
  ret = mcp2518fd_write32(priv, MCP2518FD_SFR_C1CON, c1con);
  if (ret < 0)
    {
      return ret;
    }

  for (retry = 0; retry < MCP2518FD_PROBE_RETRIES; retry++)
    {
      ret = mcp2518fd_read32(priv, MCP2518FD_SFR_C1CON, &c1con);
      if (ret < 0)
        {
          return ret;
        }

      if ((c1con & MCP2518FD_C1CON_OPMOD_MASK) ==
          MCP2518FD_C1CON_OPMOD_CONFIG)
        {
          return OK;
        }

      nxsig_usleep(1000);
    }

  canerr("ERROR: MCP2518FD did not enter Configuration mode: C1CON=0x%08"
         PRIx32 "\n", c1con);
  return -ETIMEDOUT;
}

static void mcp2518fd_reset(FAR struct can_dev_s *dev)
{
  FAR struct mcp2518fd_can_s *priv = dev->cd_priv;

  if (nxmutex_lock(&priv->lock) == OK)
    {
      mcp2518fd_reset_hw(priv);
      priv->state = MCP2518FD_STATE_RESET;
      nxmutex_unlock(&priv->lock);
    }
}

static int mcp2518fd_setup(FAR struct can_dev_s *dev)
{
  FAR struct mcp2518fd_can_s *priv = dev->cd_priv;
  struct mcp2518fd_bittiming_s timing;
  uint32_t c1con;
#ifdef CONFIG_CAN_FD
  struct mcp2518fd_bittiming_s data_timing;
  uint32_t dbtcfg;
#endif
  uint32_t nbtcfg;
  uint8_t intod = MCP2518FD_IOCON_INTOD_BYTE;
  int ret;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  ret = mcp2518fd_bittiming(priv, &timing, priv->config->baud, 8);
  if (ret < 0)
    {
      nxmutex_unlock(&priv->lock);
      return ret;
    }

#ifdef CONFIG_CAN_FD
  if (CONFIG_MCP2518FD_DATA_BITRATE < priv->config->baud)
    {
      nxmutex_unlock(&priv->lock);
      return -EINVAL;
    }

  ret = mcp2518fd_bittiming(priv, &data_timing,
                            CONFIG_MCP2518FD_DATA_BITRATE,
                            MCP2518FD_MIN_TQ);
  if (ret < 0)
    {
      nxmutex_unlock(&priv->lock);
      return ret;
    }
#endif

  nbtcfg = ((uint32_t)timing.brp << 24) |
           ((uint32_t)timing.tseg1 << 16) |
           ((uint32_t)timing.tseg2 << 8) |
           timing.sjw;

  mcp2518fd_spi_config(priv);

  /* INT0/INT1 are open-drain. IOCON bit 30 is byte 3 of the register, and
   * IOCON must be written using a single-byte SFR write.
   */

  ret = mcp2518fd_write(priv, MCP2518FD_SFR_IOCON + 3, &intod, 1);
  if (ret < 0)
    {
      nxmutex_unlock(&priv->lock);
      return ret;
    }

  ret = mcp2518fd_write32(priv, MCP2518FD_SFR_C1NBTCFG, nbtcfg);
  if (ret < 0)
    {
      nxmutex_unlock(&priv->lock);
      return ret;
    }

#ifdef CONFIG_CAN_FD
  dbtcfg = ((uint32_t)data_timing.brp << 24) |
           ((uint32_t)data_timing.tseg1 << 16) |
           ((uint32_t)data_timing.tseg2 << 8) |
           data_timing.sjw;
  ret = mcp2518fd_write32(priv, MCP2518FD_SFR_C1DBTCFG, dbtcfg);
  if (ret < 0)
    {
      nxmutex_unlock(&priv->lock);
      return ret;
    }
#endif

  /* Do not reserve the optional TEF or TXQ RAM. FIFO User Address registers
   * return offsets relative to the message RAM base.
   */

  ret = mcp2518fd_read32(priv, MCP2518FD_SFR_C1CON, &c1con);
  if (ret >= 0)
    {
      c1con &= ~(MCP2518FD_C1CON_TXQEN | MCP2518FD_C1CON_STEF);
#ifdef CONFIG_CAN_FD
      /* In CAN FD mode, allow each TX message object's BRS bit to select
       * bit-rate switching.
       */

      c1con &= ~MCP2518FD_C1CON_BRSDIS;
#else
      /* Do not permit bit-rate switching in a classic CAN build.
       */

      c1con |= MCP2518FD_C1CON_BRSDIS;
#endif
      ret = mcp2518fd_write32(priv, MCP2518FD_SFR_C1CON, c1con);
    }

  if (ret < 0)
    {
      nxmutex_unlock(&priv->lock);
      return ret;
    }

  ret = mcp2518fd_fifo_configure(priv);
  if (ret < 0)
    {
      nxmutex_unlock(&priv->lock);
      return ret;
    }

  ret = mcp2518fd_filter_configure(priv);
  if (ret < 0)
    {
      nxmutex_unlock(&priv->lock);
      return ret;
    }

  caninfo("MCP2518FD timing: requested=%" PRIu32
          " actual=%" PRIu32 " BRP=%u TSEG1=%u TSEG2=%u SJW=%u "
          "SP=%" PRIu32 "/1000\n",
          priv->config->baud, timing.bitrate,
          timing.brp + 1, timing.tseg1 + 1, timing.tseg2 + 1,
          timing.sjw + 1, timing.sample_point);
#ifdef CONFIG_CAN_FD
  caninfo("MCP2518FD FD data timing: requested=%u actual=%" PRIu32
          " BRP=%u TSEG1=%u TSEG2=%u SJW=%u SP=%" PRIu32 "/1000\n",
          (unsigned int)CONFIG_MCP2518FD_DATA_BITRATE, data_timing.bitrate,
          data_timing.brp + 1, data_timing.tseg1 + 1,
          data_timing.tseg2 + 1, data_timing.sjw + 1,
          data_timing.sample_point);
#endif

  /* FIFO, filter, interrupt, and CAN 2.0 operation-mode setup follow.
   */

  if (priv->config->attach != NULL)
    {
      ret = priv->config->attach(priv->config, mcp2518fd_interrupt, dev);
    }
  else
    {
      ret = -EINVAL;
    }

  if (ret >= 0)
    {
      ret = mcp2518fd_start(priv);
    }

  if (ret >= 0)
    {
      priv->state = MCP2518FD_STATE_SETUP;
    }

  nxmutex_unlock(&priv->lock);
  return ret;
}

static void mcp2518fd_shutdown(FAR struct can_dev_s *dev)
{
  UNUSED(dev);
}

static void mcp2518fd_rxint(FAR struct can_dev_s *dev, bool enable)
{
  FAR struct mcp2518fd_can_s *priv = dev->cd_priv;
  uint32_t cint;

  if (priv == NULL)
    {
      return;
    }

  priv->rxint_enabled = enable;
  cint = mcp2518fd_interrupt_enables(priv);

  /* Writing only the enable bits also clears any stale interrupt flags.
   */

  mcp2518fd_write32(priv, MCP2518FD_SFR_C1INT, cint);
}

static void mcp2518fd_txint(FAR struct can_dev_s *dev, bool enable)
{
  FAR struct mcp2518fd_can_s *priv = dev->cd_priv;
  uint32_t cint;

  if (priv == NULL)
    {
      return;
    }

  priv->txint_enabled = enable;
  cint = mcp2518fd_interrupt_enables(priv);

  /* Writing only the enable bits also clears any stale interrupt flags.
   */

  mcp2518fd_write32(priv, MCP2518FD_SFR_C1INT, cint);
}

static int mcp2518fd_ioctl(FAR struct can_dev_s *dev, int cmd,
                           unsigned long arg)
{
  FAR struct mcp2518fd_can_s *priv;
  bool rxint_enabled;
#ifdef CONFIG_CAN_ERRORS
  struct can_hdr_s hdr;
  uint8_t data[CAN_ERROR_DLC];
#endif
  int ret;

  if (dev == NULL)
    {
      return -EINVAL;
    }

  UNUSED(arg);
  priv = dev->cd_priv;

  if (cmd == CANIOC_BUSOFF_RECOVERY)
    {
      if (priv == NULL || priv->state != MCP2518FD_STATE_SETUP)
        {
          return -EINVAL;
        }

      ret = nxmutex_lock(&priv->lock);
      if (ret < 0)
        {
          return ret;
        }

      rxint_enabled = priv->rxint_enabled;

      /* Stop bus activity, reset FIFO contents, restore the accept-all
       * filter, and re-enter the configured normal/loopback mode.
       */

      ret = mcp2518fd_request_config(priv);
      if (ret >= 0)
        {
          ret = mcp2518fd_fifo_configure(priv);
        }

      if (ret >= 0)
        {
          ret = mcp2518fd_filter_configure(priv);
        }

      if (ret >= 0)
        {
          ret = mcp2518fd_start(priv);
        }

      if (ret >= 0)
        {
          priv->rxint_enabled = rxint_enabled;
          /* FIFO reset leaves the TX FIFO empty. Keep TXIE masked until the
           * upper half requests TX-ready notification again.
           */

          priv->txint_enabled = false;
          ret = mcp2518fd_write32(priv, MCP2518FD_SFR_C1INT,
                                  mcp2518fd_interrupt_enables(priv));
        }

      if (ret >= 0)
        {
#ifdef CONFIG_CAN_ERRORS
          priv->olderrors = 0;
          memset(&hdr, 0, sizeof(hdr));
          memset(data, 0, sizeof(data));
          hdr.ch_id = CAN_ERROR_RESTARTED;
          hdr.ch_dlc = CAN_ERROR_DLC;
          hdr.ch_error = 1;
          if (can_receive(dev, &hdr, data) < 0)
            {
              canerr("ERROR: MCP2518FD could not queue restart event\n");
            }
#endif
        }

      nxmutex_unlock(&priv->lock);

      if (ret >= 0)
        {
          /* Recovery emptied the hardware FIFO; restart any queued software
           * messages now instead of waiting for a TX interrupt.
           */

          can_txready(dev);
        }

      return ret;
    }

  return -ENOTTY;
}

static int mcp2518fd_remoterequest(FAR struct can_dev_s *dev, uint16_t id)
{
  UNUSED(dev);
  UNUSED(id);
  return -ENOSYS;
}

static int mcp2518fd_send(FAR struct can_dev_s *dev,
                          FAR struct can_msg_s *msg)
{
  FAR struct mcp2518fd_can_s *priv = dev->cd_priv;
  uint32_t status = 0xffffffff;
  uint32_t address;
  uint32_t fifocon;
  int ret;

  if (msg == NULL || priv == NULL || priv->state != MCP2518FD_STATE_SETUP)
    {
      return -EINVAL;
    }

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  ret = mcp2518fd_read32(priv,
                         MCP2518FD_SFR_FIFOSTA1 +
                         (priv->config->tx_fifo - 1) * 0x0c, &status);
  if (ret >= 0 && (status & MCP2518FD_FIFO_NOT_FULL) == 0)
    {
      ret = -EBUSY;
    }

  if (ret >= 0)
    {
      ret = mcp2518fd_encode_tx(msg, priv->txbuf);
    }

  if (ret >= 0)
    {
      ret = mcp2518fd_read32(priv,
                             MCP2518FD_SFR_FIFOUA1 +
                             (priv->config->tx_fifo - 1) * 0x0c,
                             &address);
    }

  if (ret >= 0)
    {
      ret = mcp2518fd_ram_write(priv, address, priv->txbuf,
                                MCP2518FD_CAN_OBJECT_SIZE);
    }

  if (ret >= 0)
    {
      ret = mcp2518fd_read32(priv,
                             MCP2518FD_SFR_FIFOCON1 +
                             (priv->config->tx_fifo - 1) * 0x0c,
                             &fifocon);
    }

  if (ret >= 0)
    {
      fifocon |= MCP2518FD_FIFO_UINC | MCP2518FD_FIFO_TXREQ;
      ret = mcp2518fd_write32(priv,
                              MCP2518FD_SFR_FIFOCON1 +
                              (priv->config->tx_fifo - 1) * 0x0c,
                              fifocon);
    }

  nxmutex_unlock(&priv->lock);

  if (ret >= 0)
    {
      /* With a hardware TX FIFO, can_txdone() releases the software sender
       * entry as soon as its message has been accepted into that FIFO.
       */

      can_txdone(dev);
    }

  return ret;
}

static bool mcp2518fd_txready(FAR struct can_dev_s *dev)
{
  FAR struct mcp2518fd_can_s *priv = dev->cd_priv;
  uint32_t status;

  if (priv == NULL || priv->state != MCP2518FD_STATE_SETUP ||
      mcp2518fd_read32(priv,
                       MCP2518FD_SFR_FIFOSTA1 +
                       (priv->config->tx_fifo - 1) * 0x0c, &status) < 0)
    {
      return false;
    }

  return (status & MCP2518FD_FIFO_NOT_FULL) != 0;
}

static bool mcp2518fd_txempty(FAR struct can_dev_s *dev)
{
  FAR struct mcp2518fd_can_s *priv = dev->cd_priv;
  uint32_t status;

  if (priv == NULL || priv->state != MCP2518FD_STATE_SETUP)
    {
      return true;
    }

  if (mcp2518fd_read32(priv,
                       MCP2518FD_SFR_FIFOSTA1 +
                       (priv->config->tx_fifo - 1) * 0x0c,
                       &status) < 0)
    {
      return false;
    }

  return (status & MCP2518FD_FIFO_EMPTY) != 0;
}

static void mcp2518fd_interrupt(FAR struct mcp2518fd_config_s *config,
                                FAR void *arg)
{
  FAR struct can_dev_s *dev = arg;
  FAR struct mcp2518fd_can_s *priv;
  struct can_msg_s msg;
  uint32_t cint;
  uint32_t status;
  uint32_t address;
  uint32_t fifocon;
#ifdef CONFIG_CAN_ERRORS
  uint32_t trec;
#endif
  int ret;

  UNUSED(config);

  if (dev == NULL || dev->cd_priv == NULL)
    {
      return;
    }

  priv = dev->cd_priv;
  ret = mcp2518fd_read32(priv, MCP2518FD_SFR_C1INT, &cint);
  if (ret < 0)
    {
      return;
    }

#ifdef CONFIG_CAN_ERRORS
  ret = mcp2518fd_read32(priv, MCP2518FD_SFR_C1TREC, &trec);
  if (ret < 0)
    {
      return;
    }

  /* Also compare C1TREC on non-error interrupts. This catches a bus-off
   * transition if its status flag is visible but the corresponding C1INT
   * event flag was missed or masked.
   */

  mcp2518fd_error(dev, cint, trec);
#endif

  if ((cint & MCP2518FD_C1INT_TXIF) != 0 &&
      (cint & MCP2518FD_C1INT_TXIE) != 0)
    {
      /* TX-ready interrupts are one-shot. Mask TXIE before waking the
       * upper half; it will re-enable TXIE if it still needs notification.
       */

      priv->txint_enabled = false;
      can_txready(dev);
    }

  if ((cint & MCP2518FD_C1INT_RXIF) == 0 ||
      (cint & MCP2518FD_C1INT_RXIE) == 0)
    {
      /* Clear handled C1INT flags while preserving the enable bits.
       */

      mcp2518fd_write32(priv, MCP2518FD_SFR_C1INT,
                        mcp2518fd_interrupt_enables(priv));
      return;
    }

  do
    {
      ret = mcp2518fd_read32(priv,
                             MCP2518FD_SFR_FIFOSTA1 +
                             (priv->config->rx_fifo - 1) * 0x0c,
                             &status);
      if (ret < 0 || (status & MCP2518FD_FIFO_NOT_EMPTY) == 0)
        {
          break;
        }

      ret = mcp2518fd_read32(priv,
                             MCP2518FD_SFR_FIFOUA1 +
                             (priv->config->rx_fifo - 1) * 0x0c,
                             &address);
      if (ret < 0)
        {
          break;
        }

      ret = mcp2518fd_ram_read(priv, address, priv->rxbuf,
                               MCP2518FD_CAN_OBJECT_SIZE);
      if (ret < 0)
        {
          break;
        }

      ret = mcp2518fd_decode_rx(priv->rxbuf, &msg);
      if (ret == -EOPNOTSUPP)
        {
          /* Extended identifiers (and other unsupported frame formats) are
           * discarded, but continue draining the FIFO.
           */

          ret = OK;
        }
      else if (ret >= 0)
        {
          ret = can_receive(dev, &msg.cm_hdr, msg.cm_data);
        }

      /* Always release the entry, including malformed frames, to prevent the
       * RX interrupt from remaining asserted forever.
       */

      if (mcp2518fd_read32(priv,
                           MCP2518FD_SFR_FIFOCON1 +
                           (priv->config->rx_fifo - 1) * 0x0c,
                           &fifocon) >= 0)
        {
          fifocon |= MCP2518FD_FIFO_UINC;
          mcp2518fd_write32(priv,
                            MCP2518FD_SFR_FIFOCON1 +
                            (priv->config->rx_fifo - 1) * 0x0c,
                            fifocon);
        }
    }
  while (ret >= 0);

  /* Clear handled C1INT flags while preserving the enable bits.  FIFO flags
   * that still have a pending condition will be asserted again by hardware.
   */

  mcp2518fd_write32(priv, MCP2518FD_SFR_C1INT,
                    mcp2518fd_interrupt_enables(priv));
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

FAR struct mcp2518fd_can_s *mcp2518fd_instantiate(
                          FAR struct mcp2518fd_config_s *config)
{
  FAR struct mcp2518fd_can_s *priv;

  if (config == NULL || config->spi == NULL)
    {
      return NULL;
    }

  priv = kmm_zalloc(sizeof(*priv));
  if (priv == NULL)
    {
      return NULL;
    }

  priv->config = config;
  if (priv->config->baud == 0)
    {
      priv->config->baud = CONFIG_MCP2518_BITRATE;
    }

  if (priv->config->canclk == 0)
    {
      priv->config->canclk = MCP2518FD_CAN_CLOCK;
    }

  priv->txbuf = kmm_zalloc(MCP2518FD_CAN_OBJECT_SIZE);
  priv->rxbuf = kmm_zalloc(MCP2518FD_CAN_OBJECT_SIZE);
  if (priv->txbuf == NULL || priv->rxbuf == NULL)
    {
      kmm_free(priv->txbuf);
      kmm_free(priv->rxbuf);
      kmm_free(priv);
      return NULL;
    }

  nxmutex_init(&priv->lock);
  nxsem_init(&priv->txsem, 0, 1);
  if (mcp2518fd_reset_hw(priv) < 0 || mcp2518fd_probe(priv) < 0)
    {
      nxsem_destroy(&priv->txsem);
      nxmutex_destroy(&priv->lock);
      kmm_free(priv->txbuf);
      kmm_free(priv->rxbuf);
      kmm_free(priv);
      return NULL;
    }

  priv->state = MCP2518FD_STATE_RESET;
  return priv;
}

FAR struct can_dev_s *mcp2518fd_initialize(
                          FAR struct mcp2518fd_can_s *mcp2518fdcan)
{
  FAR struct can_dev_s *dev;

  if (mcp2518fdcan == NULL)
    {
      return NULL;
    }

  dev = kmm_zalloc(sizeof(*dev));
  if (dev != NULL)
    {
      dev->cd_ops = &g_mcp2518fdops;
      dev->cd_priv = mcp2518fdcan;
    }

  return dev;
}

#endif /* CONFIG_CAN && CONFIG_CAN_MCP2518FD */
