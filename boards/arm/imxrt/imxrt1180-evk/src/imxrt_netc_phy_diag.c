/****************************************************************************
 * boards/arm/imxrt/imxrt1180-evk/src/imxrt_netc_phy_diag.c
 *
 * SPDX-License-Identifier: Apache-2.0
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <errno.h>
#include <sys/param.h>
#include <unistd.h>

#include <nuttx/clock.h>
#include <nuttx/net/net.h>
#include <nuttx/config.h>
#include <nuttx/net/gmii.h>

#include <arch/board/imxrt_netc_diag.h>
#include <arch/board/imxrt_netc_phy_diag.h>

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct phy_diag_journal_s
{
  uint16_t page;
  uint16_t reg;
  uint16_t value;
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct
{
  int mdio;
  bool active;
  uint32_t generation;
  pid_t owner;
  clock_t started;
  clock_t duration;
  unsigned address;
  uint16_t original_page;
  uint16_t page;
  bool mac_enabled;
  unsigned count;
  struct phy_diag_journal_s journal[8];
  int ended;
  bool poisoned;
} g_phy_diag;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static bool phy_diag_supported(const struct phy_desc_s *phy)
{
  uint16_t id2 = phy->id2 & ~MII_PHYID2_REV_MASK;

  if (phy->id1 != GMII_PHYID1_RTL8211F ||
      (id2 != (GMII_PHYID2_RTL8211F & ~MII_PHYID2_REV_MASK) &&
       id2 != (GMII_PHYID2_RTL8211F_STD & ~MII_PHYID2_REV_MASK)))
    {
      return false;
    }

  return true;
}

/* Disable RTL8211F EEE advertisement (MMD 7.003c). */

static int phy_diag_eee(int mdio, uint8_t address, uint16_t page)
{
  uint16_t actual;
  int ret;
  int cleanup;

  ret = imxrt_netc_mdio_write(mdio, address, GMII_RTL8211F_PAGSR, 0);
  if (ret == 0)
    {
      ret = imxrt_netc_mdio_write(mdio, address, MII_MMDCONTROL, 7);
      if (ret == 0)
        {
          ret = imxrt_netc_mdio_write(mdio, address, MII_MMDADDRDATA,
                                     0x003c);
        }

      if (ret == 0)
        {
          ret = imxrt_netc_mdio_write(mdio, address, MII_MMDCONTROL,
                                     MII_MMDCONTROL_FUNC_NOINCR | 7);
        }

      if (ret == 0)
        {
          ret = imxrt_netc_mdio_write(mdio, address, MII_MMDADDRDATA, 0);
        }

      if (ret == 0)
        {
          ret = imxrt_netc_mdio_read(mdio, address, MII_MMDADDRDATA,
                                    &actual);
          if (ret == 0 && actual != 0)
            {
              ret = -EIO;
            }
        }

      cleanup = imxrt_netc_mdio_write(mdio, address, MII_MMDCONTROL, 0);
      if (ret == 0)
        {
          ret = cleanup;
        }
    }

  cleanup = imxrt_netc_mdio_write(mdio, address, GMII_RTL8211F_PAGSR, page);
  return ret < 0 ? ret : cleanup;
}

/* All helpers below require the network lock. */

static int phy_diag_mdio(unsigned reg, uint16_t *value, bool write)
{
  int mdio = g_phy_diag.mdio;

  return write ?
         imxrt_netc_mdio_write(mdio, g_phy_diag.address, reg, *value) :
         imxrt_netc_mdio_read(mdio, g_phy_diag.address, reg, value);
}

static int phy_diag_check(uint32_t token)
{
  if (token == 0 || token != g_phy_diag.generation ||
      !g_phy_diag.active || g_phy_diag.owner != getpid())
    {
      return -ESTALE;
    }

  if (!imxrt_netc_diag_ready())
    {
      return -EIO;
    }

  return (clock_t)(clock_systime_ticks() - g_phy_diag.started) >=
         g_phy_diag.duration ? -ETIMEDOUT : 0;
}

/* Restore PHY state with the MAC stopped, then release the DMA path. */

static int phy_diag_finish(bool clean)
{
  uint16_t value;
  uint16_t actual;
  int result;
  int ret;

  result = imxrt_netc_diag_mode(0);
  while (g_phy_diag.count > 0)
    {
      unsigned i = --g_phy_diag.count;

      value = g_phy_diag.journal[i].page;
      ret = phy_diag_mdio(GMII_RTL8211F_PAGSR, &value, true);
      if (ret == 0)
        {
          value = g_phy_diag.journal[i].value;

          /* IEEE BMCR restart is a pulse, not persistent saved state. */

          if (g_phy_diag.journal[i].reg == 0 && (value & 0x1000) != 0)
            {
              value |= 0x0200;
            }

          ret = phy_diag_mdio(g_phy_diag.journal[i].reg, &value, true);
          if (ret == 0)
            {
              ret = phy_diag_mdio(g_phy_diag.journal[i].reg, &actual, false);
              if (ret == 0 &&
                  ((actual ^ value) & (g_phy_diag.journal[i].reg == 0 ?
                                      0x7dff : 0xffff)) != 0)
                {
                  ret = -EIO;
                }
            }
        }

      if (ret < 0)
        {
          result = ret;
        }
    }

  value = g_phy_diag.original_page;
  ret = phy_diag_mdio(GMII_RTL8211F_PAGSR, &value, true);
  if (ret == 0)
    {
      ret = phy_diag_mdio(GMII_RTL8211F_PAGSR, &actual, false);
    }

  if (ret < 0 || actual != value)
    {
      result = -EIO;
    }

  result = imxrt_netc_diag_release(clean, result);
  g_phy_diag.active = false;
  g_phy_diag.ended = result;
  g_phy_diag.poisoned = result < 0;
  return result;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

void board_netc_phy_diag_watchdog(void)
{
  if (g_phy_diag.active &&
      clock_systime_ticks() - g_phy_diag.started >= g_phy_diag.duration)
    {
      int ret = phy_diag_finish(false);

      g_phy_diag.ended = ret < 0 ? ret : -ETIMEDOUT;
    }
}

int imxrt_netc_phy_diag_begin(unsigned controller, unsigned port,
                             unsigned address, unsigned lease_ms,
                             uint32_t *token)
{
  const struct phy_desc_s *phy;
  int ret;

  if (token == NULL || controller >= IMXRT_NETC_NENETC ||
      lease_ms == 0 || lease_ms > 11000 || address > 31)
    {
      return -EINVAL;
    }

  *token = 0;
  net_lock();
  if (g_phy_diag.active || g_phy_diag.poisoned)
    {
      ret = -EBUSY;
      goto out;
    }

  ret = imxrt_netc_diag_port(controller, port, &phy);
  if (ret < 0)
    {
      goto out;
    }

  if (phy->address_lo != address || !phy_diag_supported(phy))
    {
      ret = -ENOTSUP;
      goto out;
    }

  g_phy_diag.mdio = ret;
  g_phy_diag.address = phy->address_lo;
  ret = phy_diag_mdio(GMII_RTL8211F_PAGSR, &g_phy_diag.original_page, false);
  if (ret < 0)
    {
      goto out;
    }

  g_phy_diag.page = g_phy_diag.original_page;
  g_phy_diag.owner = getpid();
  g_phy_diag.count = 0;
  g_phy_diag.mac_enabled = false;
  g_phy_diag.started = clock_systime_ticks();
  g_phy_diag.duration = MSEC2TICK(lease_ms);
  g_phy_diag.active = true;
  if (++g_phy_diag.generation == 0)
    {
      ++g_phy_diag.generation;
    }

  ret = imxrt_netc_diag_claim(controller, port);
  if (ret == 0)
    {
      ret = phy_diag_eee(g_phy_diag.mdio, g_phy_diag.address,
                         g_phy_diag.page);
    }

  if (ret < 0)
    {
      int restored = phy_diag_finish(false);

      if (restored < 0)
        {
          ret = restored;
        }
    }
  else
    {
      *token = g_phy_diag.generation;
      g_phy_diag.ended = 0;
    }

out:
  net_unlock();
  return ret;
}

int imxrt_netc_phy_diag_read(uint32_t token, unsigned reg, uint16_t *value)
{
  int ret;

  if (reg > 31 || value == NULL)
    {
      return -EINVAL;
    }

  net_lock();
  ret = phy_diag_check(token);
  if (ret == 0)
    {
      ret = phy_diag_mdio(reg, value, false);
    }

  net_unlock();
  return ret;
}

int imxrt_netc_phy_diag_write(uint32_t token, unsigned reg, uint16_t value)
{
  unsigned i;
  int ret;

  if (reg > 31)
    {
      return -EINVAL;
    }

  net_lock();
  ret = phy_diag_check(token);

  /* PHY writes could disturb live RGMII clocks after the first frame. */

  if (ret == 0 && g_phy_diag.mac_enabled)
    {
      ret = -EBUSY;
    }

  if (ret == 0 && reg != GMII_RTL8211F_PAGSR)
    {
      for (i = 0; i < g_phy_diag.count; ++i)
        {
          if (g_phy_diag.journal[i].page == g_phy_diag.page &&
              g_phy_diag.journal[i].reg == reg)
            {
              break;
            }
        }

      if (i == g_phy_diag.count)
        {
          if (i == nitems(g_phy_diag.journal))
            {
              ret = -ENOSPC;
            }
          else
            {
              ret = phy_diag_mdio(reg, &g_phy_diag.journal[i].value, false);
              if (ret == 0)
                {
                  g_phy_diag.journal[i].page = g_phy_diag.page;
                  g_phy_diag.journal[i].reg = reg;
                  ++g_phy_diag.count;
                }
            }
        }
    }

  if (ret == 0)
    {
      ret = phy_diag_mdio(reg, &value, true);

      /* Even a failed page write can have reached the PHY. Abort on error. */

      if (ret == 0 && reg == GMII_RTL8211F_PAGSR)
        {
          g_phy_diag.page = value;
        }
    }

  net_unlock();
  return ret;
}

int imxrt_netc_phy_diag_exchange(uint32_t token, const uint8_t *tx,
                                uint8_t *rx, unsigned length,
                                unsigned *received, unsigned timeout_ms)
{
  clock_t started = clock_systime_ticks();
  bool got = false;
  int ret;

  if (tx == NULL || rx == NULL || received == NULL ||
      length < 60 || length > 1514 || timeout_ms == 0 || timeout_ms > 100)
    {
      return -EINVAL;
    }

  *received = 0;
  net_lock();
  ret = phy_diag_check(token);
  if (ret == 0)
    {
      ret = imxrt_netc_diag_mac_error();
    }

  if (ret == 0 && !g_phy_diag.mac_enabled)
    {
      /* The caller has verified PHY readiness and RXC. */

      ret = imxrt_netc_diag_mode(1000);
      g_phy_diag.mac_enabled = ret == 0;
    }

  if (ret == 0)
    {
      ret = imxrt_netc_diag_send(tx, length);
    }

  net_unlock();
  if (ret < 0)
    {
      return ret;
    }

  do
    {
      net_lock();
      ret = phy_diag_check(token);
      if (ret == 0)
        {
          ret = imxrt_netc_diag_poll(rx, length, received, &got);
        }

      net_unlock();
      if (ret != 0)
        {
          return ret < 0 ? ret : 0;
        }

      usleep(1000);
    }
  while (clock_systime_ticks() - started < MSEC2TICK(timeout_ms));

  net_lock();
  ret = -ETIMEDOUT;
  if (g_phy_diag.active && token == g_phy_diag.generation)
    {
      int mac_error = imxrt_netc_diag_mac_error();

      if (mac_error < 0)
        {
          ret = mac_error;
        }
    }

  net_unlock();
  return ret;
}

int imxrt_netc_phy_diag_end(uint32_t token, bool clean)
{
  int ret;

  net_lock();
  if (token == 0 || token != g_phy_diag.generation ||
      g_phy_diag.owner != getpid())
    {
      ret = -ESTALE;
    }
  else
    {
      ret = g_phy_diag.active ? phy_diag_finish(clean) : g_phy_diag.ended;
    }

  net_unlock();
  return ret;
}
