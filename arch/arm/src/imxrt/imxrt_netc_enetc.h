/****************************************************************************
 * arch/arm/src/imxrt/imxrt_netc_enetc.h
 *
 * SPDX-License-Identifier: Apache-2.0
 ****************************************************************************/

#ifndef __ARCH_ARM_SRC_IMXRT_IMXRT_NETC_ENETC_H
#define __ARCH_ARM_SRC_IMXRT_IMXRT_NETC_ENETC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/clock.h>
#include <nuttx/net/netdev_lowerhalf.h>
#include <nuttx/wqueue.h>

#include "imxrt_netc_priv.h"

/****************************************************************************
 * Public Types
 ****************************************************************************/

struct imxrt_netc_dma_s;

enum imxrt_netc_state_e
{
  NETC_UNINITIALIZED = 0,
  NETC_DOWN,
  NETC_UP,
  NETC_RECOVERING,
  NETC_FAILED
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

struct imxrt_netc_s
{
  struct netdev_lowerhalf_s lower;
  const struct imxrt_netc_hw_s *hw;
  struct imxrt_netc_enetc_s config;
  struct imxrt_netc_link_s link;
  struct imxrt_netc_dma_s *dma_cpu;
  uint32_t dma_bus;
  enum imxrt_netc_state_e state;
  struct work_s linkwork;
  netpkt_t *txpacket[NETC_TX_SLOTS];
  clock_t txtime[NETC_TX_SLOTS];
  uintptr_t msgintr;
  int irq;
  uint16_t txprod;
  uint16_t txclean;
  uint16_t rxcons;
  bool rxdiscard;
#ifdef CONFIG_IMXRT_NETC_PHY_DIAGNOSTICS
  bool diagnostic;
  bool diagnostic_io;
  bool diagnostic_error;
#endif
};

#ifdef CONFIG_IMXRT_NETC_PHY_DIAGNOSTICS
struct imxrt_netc_s *imxrt_netc_diag_controller(unsigned int controller);
void imxrt_netc_diag_fail(struct imxrt_netc_s *priv);
#endif

#endif
