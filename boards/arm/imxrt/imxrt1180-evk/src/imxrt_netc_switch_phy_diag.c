/****************************************************************************
 * boards/arm/imxrt/imxrt1180-evk/src/imxrt_netc_switch_phy_diag.c
 *
 * SPDX-License-Identifier: Apache-2.0
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <errno.h>
#include <sys/param.h>

#include "imxrt_netc_priv.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define SWREG(r)      (IMXRT_SW0_BASE + (r))
#define PORTREG(p, r) (IMXRT_NETC_SW_PORT(p) + (r))

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/* Isolate CPU/one external port without modifying FDB; net_lock held.
 * RM 53.4.6.5.38: MFO=1 forces flooding and MLO=1 disables learning.
 * The default VLAN includes only CPU and the test port, so ingress
 * exclusion sends CPU frames externally and returning PHY frames to CPU.
 * MAC LOOP_ENA stays clear.
 * Leave the physical MAC stopped while the caller selects PHY loopback. The
 * driver applies 1000/full at the first exchange, after PHY/RXC readiness.
 * Snapshot before any write, including a failed MAC mode change. END checks
 * restored register values; on failure the caller disables the whole path.
 */

int imxrt_netc_switch_isolate(const struct imxrt_netc_hw_s *hw,
                             unsigned int port, bool enable)
{
  static bool active;
  static uint32_t por[IMXRT_NETC_SW0_NPORTS + 1];
  static uint32_t vf0;
  static uint32_t vf2;
  static uint32_t saved[5];
  const uintptr_t mac = IMXRT_NETC_SW_MAC(port);
  const uintptr_t regs[] =
  {
    PORTREG(port, NETC_PORT_PCR),
    mac + NETC_MAC_IFMODE,
    mac + NETC_MAC_MAXFRM,
    mac + NETC_MAC_MINFRM,
    mac + NETC_MAC_CMD
  };

  int ret = OK;

  if (enable)
    {
      if (active)
        {
          return -EBUSY;
        }

      vf0 = getreg32(SWREG(NETC_SW_VFHTDECR0));
      vf2 = getreg32(SWREG(NETC_SW_VFHTDECR2));
      for (unsigned i = 0; i <= IMXRT_NETC_SW0_NPORTS; ++i)
        {
          por[i] = getreg32(PORTREG(i, NETC_PORT_POR));
        }

      for (unsigned i = 0; i < nitems(regs); ++i)
        {
          saved[i] = getreg32(regs[i]);
        }

      active = true;
      ret = imxrt_netc_port_mode(PORTREG(port, 0), mac,
                                 PHY_TYPE_RGMII, 0);
      if (ret < 0)
        {
          return ret;
        }

      for (unsigned i = 0; i < hw->portcount; ++i)
        {
          modifyreg32(PORTREG(hw->ports[i].reg_idx, NETC_PORT_POR),
                      0, NETC_PORT_DISABLE);
        }

      putreg32((1u << port) | (1u << hw->sw_cpu_port_reg_idx),
               SWREG(NETC_SW_VFHTDECR0));
      modifyreg32(SWREG(NETC_SW_VFHTDECR2), (3u << 27) | (7u << 24),
                   (1u << 27) | (1u << 24));

      /* RM PM_COMMAND_CONFIG[10] is MAC-local loopback, not PHY loopback. */

      modifyreg32(mac + NETC_MAC_CMD, 1u << 10, 0);
    }
  else if (active)
    {
      ret = imxrt_netc_port_mode(PORTREG(port, 0), mac,
                                 PHY_TYPE_RGMII, 0);
      if (ret < 0)
        {
          return ret;
        }

      for (unsigned i = 0; i < nitems(regs); ++i)
        {
          /* Restore command last, so IFMODE changes with TX/RX stopped. */

          putreg32(saved[i], regs[i]);
          if (getreg32(regs[i]) != saved[i])
            {
              ret = -EIO;
            }
        }

      putreg32(vf0, SWREG(NETC_SW_VFHTDECR0));
      putreg32(vf2, SWREG(NETC_SW_VFHTDECR2));
      if (getreg32(SWREG(NETC_SW_VFHTDECR0)) != vf0 ||
          getreg32(SWREG(NETC_SW_VFHTDECR2)) != vf2)
        {
          ret = -EIO;
        }

      for (unsigned i = 0; i <= IMXRT_NETC_SW0_NPORTS; ++i)
        {
          putreg32(por[i], PORTREG(i, NETC_PORT_POR));
          if (getreg32(PORTREG(i, NETC_PORT_POR)) != por[i])
            {
              ret = -EIO;
            }
        }

      active = false;
    }

  return ret;
}
