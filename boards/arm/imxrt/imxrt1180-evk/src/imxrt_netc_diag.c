/****************************************************************************
 * boards/arm/imxrt/imxrt1180-evk/src/imxrt_netc_diag.c
 *
 * SPDX-License-Identifier: Apache-2.0
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <errno.h>
#include <sys/param.h>

#include <arch/board/imxrt_netc_diag.h>
#include "imxrt_netc_enetc.h"

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct
{
  struct imxrt_netc_s *priv;
  unsigned int port;
  uint32_t mac_errors[4];
} g_netc_diag;

/* RM 53.4.6.9: RX FCS errors, RX errors, RX drops, and TX errors. */

static const unsigned int g_netc_diag_offsets[] =
{
  0x128, 0x138, 0x158, 0x238
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static unsigned int imxrt_netc_diag_port_index(void)
{
  return g_netc_diag.priv->hw->ports[g_netc_diag.port].reg_idx;
}

static int imxrt_netc_diag_drain(struct imxrt_netc_s *priv)
{
  int result = OK;

  priv->diagnostic_io = true;
  for (unsigned int i = 0; i < NETC_RX_SLOTS; i++)
    {
      netpkt_t *packet = priv->lower.ops->receive(&priv->lower);

      if (packet == NULL)
        {
          break;
        }

      netpkt_free(&priv->lower, packet, NETPKT_RX);
      result = -EBADMSG;
    }

  priv->diagnostic_io = false;
  return result;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

int imxrt_netc_diag_port(unsigned int controller, unsigned int port,
                        const struct phy_desc_s **phy)
{
  struct imxrt_netc_s *priv = imxrt_netc_diag_controller(controller);

  if (priv == NULL)
    {
      return -EINVAL;
    }

  if (g_netc_diag.priv != NULL || priv->state != NETC_UP || priv->hw == NULL)
    {
      return -EBUSY;
    }

  if (priv->hw->attachment != IMXRT_NETC_SWITCH ||
      port >= priv->hw->portcount || !priv->config.ports[port].enabled ||
      priv->config.ports[port].phy.iftype != PHY_TYPE_RGMII)
    {
      return -ENOTSUP;
    }

  priv->lower.ops->reclaim(&priv->lower);
  if (priv->state != NETC_UP || priv->txclean != priv->txprod)
    {
      return -EBUSY;
    }

  *phy = &priv->config.ports[port].phy;
  return priv->hw->ports[port].mdio;
}

int imxrt_netc_diag_claim(unsigned int controller, unsigned int port)
{
  struct imxrt_netc_s *priv = imxrt_netc_diag_controller(controller);
  uintptr_t mac;
  int ret;

  g_netc_diag.priv = priv;
  g_netc_diag.port = port;
  priv->diagnostic = true;
  netdev_lower_carrier_off(&priv->lower);

  ret = imxrt_netc_switch_phy_diag(port, true);
  if (ret < 0)
    {
      return ret;
    }

  imxrt_netc_diag_drain(priv);
  if (priv->state != NETC_UP)
    {
      return -EIO;
    }

  priv->diagnostic_error = false;
  mac = IMXRT_NETC_SW_MAC(imxrt_netc_diag_port_index());
  for (unsigned int i = 0; i < nitems(g_netc_diag_offsets); i++)
    {
      g_netc_diag.mac_errors[i] = getreg32(mac + g_netc_diag_offsets[i]);
    }

  return OK;
}

bool imxrt_netc_diag_ready(void)
{
  return g_netc_diag.priv != NULL && g_netc_diag.priv->state == NETC_UP;
}

int imxrt_netc_diag_mode(uint16_t speed)
{
  unsigned int port = imxrt_netc_diag_port_index();

  return imxrt_netc_port_mode(IMXRT_NETC_SW_PORT(port),
                             IMXRT_NETC_SW_MAC(port), PHY_TYPE_RGMII, speed);
}

int imxrt_netc_diag_mac_error(void)
{
  uintptr_t mac = IMXRT_NETC_SW_MAC(imxrt_netc_diag_port_index());
  int result = OK;

  for (unsigned int i = 0; i < nitems(g_netc_diag_offsets); i++)
    {
      if (getreg32(mac + g_netc_diag_offsets[i]) !=
          g_netc_diag.mac_errors[i])
        {
          if (i < 2)
            {
              return -EILSEQ;
            }

          result = -EIO;
        }
    }

  return result;
}

int imxrt_netc_diag_send(const uint8_t *tx, unsigned int length)
{
  struct imxrt_netc_s *priv = g_netc_diag.priv;
  netpkt_t *packet = netpkt_alloc(&priv->lower, NETPKT_TX);
  int ret;

  if (packet == NULL)
    {
      return -ENOMEM;
    }

  ret = netpkt_copyin(&priv->lower, packet, tx, length, 0);
  if (ret == (int)length)
    {
      priv->diagnostic_io = true;
      ret = priv->lower.ops->transmit(&priv->lower, packet);
      priv->diagnostic_io = false;
    }
  else if (ret >= 0)
    {
      ret = -EIO;
    }

  if (ret < 0)
    {
      netpkt_free(&priv->lower, packet, NETPKT_TX);
    }

  return ret;
}

int imxrt_netc_diag_poll(uint8_t *rx, unsigned int length,
                        unsigned int *received, bool *got)
{
  struct imxrt_netc_s *priv = g_netc_diag.priv;
  netpkt_t *packet;
  unsigned int actual;
  int ret = OK;

  priv->lower.ops->reclaim(&priv->lower);
  if (!*got)
    {
      priv->diagnostic_io = true;
      packet = priv->lower.ops->receive(&priv->lower);
      priv->diagnostic_io = false;
      if (packet != NULL)
        {
          actual = netpkt_getdatalen(&priv->lower, packet);
          *received = actual;
          ret = actual > length ? -EMSGSIZE :
                netpkt_copyout(&priv->lower, rx, packet, actual, 0);
          netpkt_free(&priv->lower, packet, NETPKT_RX);
          ret = ret == (int)actual ? OK : ret < 0 ? ret : -EIO;
          *got = ret == OK;
        }
    }

  if (ret == OK)
    {
      ret = imxrt_netc_diag_mac_error();
    }

  if ((ret == OK && priv->diagnostic_error) || priv->state != NETC_UP)
    {
      return -EIO;
    }

  if (ret < 0)
    {
      return ret;
    }

  return *got && priv->txclean == priv->txprod;
}

int imxrt_netc_diag_release(bool clean, int result)
{
  struct imxrt_netc_s *priv = g_netc_diag.priv;
  int ret;

  priv->lower.ops->reclaim(&priv->lower);
  if (priv->state != NETC_UP || priv->txclean != priv->txprod)
    {
      result = -EIO;
    }

  ret = imxrt_netc_diag_drain(priv);
  if (clean && ret < 0)
    {
      result = ret;
    }

  if (priv->diagnostic_error)
    {
      result = -EIO;
    }

  ret = imxrt_netc_switch_phy_diag(g_netc_diag.port, false);
  if (ret < 0)
    {
      result = ret;
    }

  if (priv->state != NETC_UP)
    {
      result = -EIO;
    }

  priv->diagnostic = false;
  g_netc_diag.priv = NULL;
  if (result < 0)
    {
      imxrt_netc_diag_fail(priv);
    }

  return result;
}
