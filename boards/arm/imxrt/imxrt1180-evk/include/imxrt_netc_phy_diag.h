/****************************************************************************
 * boards/arm/imxrt/imxrt1180-evk/include/imxrt_netc_phy_diag.h
 *
 * SPDX-License-Identifier: Apache-2.0
 ****************************************************************************/

#ifndef __BOARDS_ARM_IMXRT_IMXRT1180_EVK_INCLUDE_IMXRT_NETC_PHY_DIAG_H
#define __BOARDS_ARM_IMXRT_IMXRT1180_EVK_INCLUDE_IMXRT_NETC_PHY_DIAG_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <stdbool.h>
#include <stdint.h>

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/* Clause-22 diagnostic lease (currently EVK RGMII).
 * BEGIN isolates a switch attachment and stops its MAC.
 * BEGIN disables RTL8211F EEE advertisement; END and lease expiry do not
 * restore it.
 * The caller must set and verify PHY loopback/readiness before the first
 * exchange, which applies MAC 1000/full and enables the data path. PHY
 * writes then return EBUSY. Token is a generation owned by the calling task.
 * Other MDIO, up/down and stack TX/RX are excluded. Writes are journaled by
 * Realtek page (register 31); END restores them and NETC state, stopping
 * MAC before PHY restoration and restoring MAC interface configuration
 * before re-enabling TX/RX. The link worker expires abandoned leases, so a
 * deleted caller cannot leave loopback enabled indefinitely. Packet waits
 * release the network lock; existing bounded register waits execute under
 * it. The network lock protects every state/MMIO/DMA transition.
 * On failed restoration, the network stays disabled and retest needs reboot.
 * Raw lengths include Ethernet header and exclude FCS. No software TX tap is
 * used. ENOSYS/ENOTSUP means there is no supported attachment, not success.
 * Exchange returns EILSEQ for new physical-MAC receive errors, or EIO for
 * transmit errors/receive drops. Historical MAC counters are not cleared.
 * These packet failures do not themselves make END restoration fail.
 */

int imxrt_netc_phy_diag_begin(unsigned controller, unsigned port,
                             unsigned address, unsigned lease_ms,
                             uint32_t *token);
int imxrt_netc_phy_diag_read(uint32_t token, unsigned reg, uint16_t *value);
int imxrt_netc_phy_diag_write(uint32_t token, unsigned reg, uint16_t value);
int imxrt_netc_phy_diag_exchange(uint32_t token, const uint8_t *tx,
                                uint8_t *rx, unsigned length,
                                unsigned *received, unsigned timeout_ms);
int imxrt_netc_phy_diag_end(uint32_t token, bool clean);

#ifdef __cplusplus
}
#endif

#endif
