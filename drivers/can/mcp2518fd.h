/****************************************************************************
 * drivers/can/mcp2518fd.h
 *
 * SPDX-License-Identifier: Apache-2.0
 ****************************************************************************/

#ifndef __DRIVERS_CAN_MCP2518FD_H
#define __DRIVERS_CAN_MCP2518FD_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/irq.h>
#include <nuttx/spi/spi.h>
#include <nuttx/can/can.h>

#if defined(CONFIG_CAN) && defined(CONFIG_CAN_MCP2518FD)

#define MCP2518FD_SPI_MODE        SPIDEV_MODE0

#ifndef CONFIG_MCP2518_BITRATE
#  define CONFIG_MCP2518_BITRATE 500000
#endif

/* MCP2518FD supports 20 MHz and 40 MHz direct external clocks. */

#ifndef CONFIG_MCP2518_CLK_FREQUENCY
#  define CONFIG_MCP2518_CLK_FREQUENCY 40000000
#endif

#define MCP2518FD_CAN_CLOCK       CONFIG_MCP2518_CLK_FREQUENCY

struct mcp2518fd_config_s;

typedef CODE void (*mcp2518fd_handler_t)(
                  FAR struct mcp2518fd_config_s *config, FAR void *arg);

/* Board-provided MCP2518FD configuration.  The structure is intentionally
 * close to mcp2515_config_s so board glue can be adapted easily.
 */

struct mcp2518fd_config_s
{
  FAR struct spi_dev_s *spi;
  uint32_t baud;        /* Defaults to CONFIG_MCP2518_BITRATE when zero. */
  uint32_t btp;
  uint32_t canclk;       /* Defaults to MCP2518FD_CAN_CLOCK when zero. */
  uint8_t devid;
  uint8_t nfilters;
  uint8_t rx_fifo;
  uint8_t tx_fifo;

  CODE int (*attach)(FAR struct mcp2518fd_config_s *state,
                     mcp2518fd_handler_t handler, FAR void *arg);
};

struct mcp2518fd_can_s;

#ifdef __cplusplus
extern "C"
{
#endif

FAR struct mcp2518fd_can_s *mcp2518fd_instantiate(
                          FAR struct mcp2518fd_config_s *config);

FAR struct can_dev_s *mcp2518fd_initialize(
                          FAR struct mcp2518fd_can_s *mcp2518fdcan);

#ifdef __cplusplus
}
#endif

#endif /* CONFIG_CAN && CONFIG_CAN_MCP2518FD */
#endif /* __DRIVERS_CAN_MCP2518FD_H */
