/****************************************************************************
 * boards/arm/imxrt/imxrt1180-evk/include/imxrt_netc_diag.h
 *
 * SPDX-License-Identifier: Apache-2.0
 ****************************************************************************/

#ifndef __BOARDS_ARM_IMXRT_IMXRT1180_EVK_INCLUDE_IMXRT_NETC_DIAG_H
#define __BOARDS_ARM_IMXRT_IMXRT1180_EVK_INCLUDE_IMXRT_NETC_DIAG_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "imxrt_netc.h"

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/* All diagnostic operations require net_lock. A successful port lookup
 * returns the MDIO bus and PHY descriptor. Claim must follow under the same
 * lock, and must be released even if isolation fails. Stop MAC (speed zero)
 * before restoring PHY registers. Pass restoration errors to release.
 */

int imxrt_netc_diag_port(unsigned int controller, unsigned int port,
                        const struct phy_desc_s **phy);
int imxrt_netc_diag_claim(unsigned int controller, unsigned int port);
bool imxrt_netc_diag_ready(void);
int imxrt_netc_diag_mode(uint16_t speed);
int imxrt_netc_diag_mac_error(void);
int imxrt_netc_diag_send(const uint8_t *tx, unsigned int length);

/* Poll returns 1 for a received frame and completed TX, 0 while pending,
 * or a negated errno. The caller retains got between polls.
 */

int imxrt_netc_diag_poll(uint8_t *rx, unsigned int length,
                        unsigned int *received, bool *got);
int imxrt_netc_diag_release(bool clean, int result);
void board_netc_phy_diag_watchdog(void);

#endif
