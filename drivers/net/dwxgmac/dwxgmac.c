/****************************************************************************
 * drivers/net/dwxgmac.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed to the Apache Software Foundation (ASF) under one or more
 * contributor license agreements.  See the NOTICE file distributed with
 * this work for additional information regarding copyright ownership.  The
 * ASF licenses this file to you under the Apache License, Version 2.0 (the
 * "License"); you may not use this file except in compliance with the
 * License.  You may obtain a copy of the License at
 *
 *   http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
 * License for the specific language governing permissions and limitations
 * under the License.
 *
 ****************************************************************************/


#include <nuttx/config.h>

#include <inttypes.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <assert.h>
#include <debug.h>
#include <syslog.h>
#include <errno.h>

#include <arpa/inet.h>
#include <net/ethernet.h>
#include <netinet/in.h>

#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/net/net.h>
#include <nuttx/net/ip.h>
#include <nuttx/net/netdev.h>
#include <nuttx/queue.h>
#include <nuttx/random.h>
#include <nuttx/sched.h>
#include <nuttx/wqueue.h>

#include <arch/barriers.h>
#if defined(CONFIG_DWXGMAC_QOS)
#include "qos_priv.h"
#else
#include "xgmac_priv.h"
#endif



#define ETHWORK             HPWORK


#ifdef CONFIG_NET_DWXGMAC_DMA_SECTION
#  define DWXGMAC_DMA_SECTION \
   __attribute__((section(CONFIG_NET_DWXGMAC_DMA_SECTION)))
#else
#  define DWXGMAC_DMA_SECTION
#endif

#define ETH_IF_COUNT CONFIG_DWXGMAC_NETHERNET
#define RX_DMA_DESC_CNT  CONFIG_DWXGMAC_NUM_RX_DMA_DESCRIPTORS
#define TX_DMA_DESC_CNT  CONFIG_DWXGMAC_NUM_TX_DMA_DESCRIPTORS
#define RX_CH_COUNT  CONFIG_DWXGMAC_NUM_RX_CHANNELS
#define TX_CH_COUNT  CONFIG_DWXGMAC_NUM_TX_CHANNELS
#define PKTBUF_SZ  ALIGN_UP(CONFIG_NET_ETH_PKTSIZE, 8)

/* receive() takes a replacement buffer before releasing the one it hands
 * up, so the RX quota must exceed the ring or every refill fails and the
 * frame is dropped.
 */

#define RX_SPARE_BUFS  8
#define RX_QUOTA  (RX_DMA_DESC_CNT * RX_CH_COUNT + RX_SPARE_BUFS)
#define TX_QUOTA  (TX_DMA_DESC_CNT * TX_CH_COUNT)

#if CONFIG_IOB_NBUFFERS < RX_QUOTA + TX_QUOTA
#  error CONFIG_IOB_NBUFFERS is too small for the configured DMA rings
#endif

#if CONFIG_IOB_BUFSIZE < CONFIG_NET_LL_GUARDSIZE + DWXGMAC_RX_BUFSZ
#  error CONFIG_IOB_BUFSIZE must hold the L2 guard plus one RX DMA buffer
#endif

#ifdef CONFIG_NET_DWXGMAC_PTP
#  define PTP_CLK_HZ          CONFIG_NET_DWXGMAC_PTP_CLOCK_HZ
#  define PTP_INC_CYCLES_MIN  2
#  define PTP_INC_CYCLES_MAX  16
#  define PTP_SSINC_MAX       255
#  define PTP_RX_DEFER_MAX    8
#  define PTP_SUBNS_SHIFT     8
#  define PTP_SUBNS_MASK      0xffu
#  define PTP_RATE_SHIFT      24
#  define PTP_ADDEND_SHIFT    (32 + PTP_SUBNS_SHIFT - PTP_RATE_SHIFT)
#  define PTP_MAX_ADJ_PPB     20000000
#  define PTP_SNAP_E2E        2
#  define PTP_CMD_RETRIES     10
#  define PTP_CMD_RETRY_USEC  USEC_PER_TICK
#  define PTP_TS_CORRUPT      0xffffffffu
#  ifdef CONFIG_DWXGMAC_QOS
#    define RDES3_CTX_TSA     0
#    define RDES3_CTX_TSD     0
#  else
#    define RDES3_CTX_TSA     BIT(4)
#    define RDES3_CTX_TSD     BIT(6)
#  endif
#  define PTP_TSCTRL          (MAC_TIMESTAMP_CONTROL_TSENA | \
                               MAC_TIMESTAMP_CONTROL_TSCFUPDT | \
                               MAC_TIMESTAMP_CONTROL_TSCTRLSSR | \
                               MAC_TIMESTAMP_CONTROL_TSVER2ENA | \
                               MAC_TIMESTAMP_CONTROL_TSIPENA | \
                               MAC_TIMESTAMP_CONTROL_TSIPV6ENA | \
                               MAC_TIMESTAMP_CONTROL_TSIPV4ENA | \
                               FIELD_PREP(MAC_TIMESTAMP_CONTROL_SNAPTYPSEL, \
                                          PTP_SNAP_E2E))
#  define PTP_MSGTYPE_MASK    0x0fu
#  define PTP_MSG_EVENT_END   8
#  define PTP_MSG_NONE        0xffu
#  define PTP_HDR_LEN         34
#  define PTP_SEQID_OFF       30
#  define PTP_EVENT_PORT      319
#  define ETH_TYPE_OFF        12
#  define ETH_TYPE_LEN        2
#  define VLAN_TAG_LEN        4
#  define IPV4_MIN_LEN        20
#  define IPV4_IHL_MASK       0x0fu
#  define IPV4_IHL_UNIT       4
#  define IPV4_PROTO_OFF      9
#  define IPV6_HDR_LEN        40
#  define IPV6_NEXT_OFF       6
#  define UDP_HDR_LEN         8
#  define UDP_DPORT_OFF       2
#  define BYTE_SHIFT          8
#  define PTP_TXTS_FIFO_MAX   32
#  define PTP_READ_RETRIES    3
#  define PTP_PPS_START_SEC   2
#  define PTP_PPS_CMD_START   2
#  define PTP_PPS_CMD_STOP    5
#  define PTP_PPS_TRGT_PPS    2
#  define PTP_PPS_HALF        2
#endif


static struct eth_dwmac_dma_desc
  g_rx_descs[ETH_IF_COUNT][RX_CH_COUNT][RX_DMA_DESC_CNT]
  aligned_data(64) DWXGMAC_DMA_SECTION;
static struct eth_dwmac_dma_desc
  g_tx_descs[ETH_IF_COUNT][TX_CH_COUNT][TX_DMA_DESC_CNT]
  aligned_data(64) DWXGMAC_DMA_SECTION;

static struct eth_dwmac_dma_ch_config g_dma_rx_cfg[ETH_IF_COUNT][RX_CH_COUNT];
static struct eth_dwmac_dma_ch_config g_dma_tx_cfg[ETH_IF_COUNT][TX_CH_COUNT];
static struct eth_dwmac_rx_queue     g_mtl_rx_cfg[ETH_IF_COUNT][RX_CH_COUNT];
static struct eth_dwmac_tx_queue     g_mtl_tx_cfg[ETH_IF_COUNT][TX_CH_COUNT];
static struct eth_dwmac_config       g_dwmac_cfg[ETH_IF_COUNT];
static struct eth_xgmac_config       g_xgmac_cfg[ETH_IF_COUNT];
static struct eth_dwmac_dma_rx_ch_data g_dma_rx_data[ETH_IF_COUNT][RX_CH_COUNT];
static struct eth_dwmac_dma_tx_ch_data g_dma_tx_data[ETH_IF_COUNT][TX_CH_COUNT];
static struct eth_xgmac_data           g_xgmac_data[ETH_IF_COUNT];

static FAR struct xgmac_driver_s *g_ch_owner[8];

static struct xgmac_driver_s g_xgmac[CONFIG_DWXGMAC_NETHERNET];

static inline int xgmac_intf(FAR struct xgmac_driver_s *priv)
{
  return (int)(priv - g_xgmac);
}

/* 802.1Q PCP p is steered to RX queue p % RX_CH_COUNT.  TX uses the same
 * rule in xgmac_txch_select(), so both directions of one priority share a
 * channel number.
 */

static uint8_t xgmac_rxq_pcp_mask(uint8_t queue)
{
  uint8_t mask = 0;
  uint8_t pcp;

  for (pcp = 0; pcp < 8; pcp++)
    {
      if (pcp % RX_CH_COUNT == queue)
        {
          mask |= 1u << pcp;
        }
    }

  return mask;
}

static void xgmac_cfg_init(int intf, uint8_t first_dma)
{
  uint8_t ch;

  for (ch = 0; ch < RX_CH_COUNT; ch++)
    {
      g_dma_rx_cfg[intf][ch].descs       = g_rx_descs[intf][ch];
      g_dma_rx_cfg[intf][ch].descs_count = RX_DMA_DESC_CNT;
      g_dma_rx_cfg[intf][ch].nr          = first_dma + ch;

      g_mtl_rx_cfg[intf][ch].nr          = ch;
      g_mtl_rx_cfg[intf][ch].priority    = xgmac_rxq_pcp_mask(ch);
      g_mtl_rx_cfg[intf][ch].threshold   = 64;
      g_mtl_rx_cfg[intf][ch].sf          = true;
      g_mtl_rx_cfg[intf][ch].dma_channel = first_dma + ch;

      /* Only one queue may claim multicast and broadcast, otherwise the
       * MAC duplicates those frames onto every channel.
       */

      g_mtl_rx_cfg[intf][ch].route_multi_broad = (ch == 0);
    }

  for (ch = 0; ch < TX_CH_COUNT; ch++)
    {
      g_dma_tx_cfg[intf][ch].descs       = g_tx_descs[intf][ch];
      g_dma_tx_cfg[intf][ch].descs_count = TX_DMA_DESC_CNT;
      g_dma_tx_cfg[intf][ch].nr          = first_dma + ch;

      g_mtl_tx_cfg[intf][ch].nr        = first_dma + ch;
      g_mtl_tx_cfg[intf][ch].threshold = 64;
      g_mtl_tx_cfg[intf][ch].sf        = true;
    }

  g_dwmac_cfg[intf].dma_rx_channel = RX_CH_COUNT;
  g_dwmac_cfg[intf].dma_tx_channel = TX_CH_COUNT;
  g_dwmac_cfg[intf].dma_rx         = g_dma_rx_cfg[intf];
  g_dwmac_cfg[intf].dma_tx         = g_dma_tx_cfg[intf];
  g_dwmac_cfg[intf].mtl_rx_queues  = RX_CH_COUNT;
  g_dwmac_cfg[intf].mtl_tx_queues  = TX_CH_COUNT;
  g_dwmac_cfg[intf].mtl_rx         = g_mtl_rx_cfg[intf];
  g_dwmac_cfg[intf].mtl_tx         = g_mtl_tx_cfg[intf];
  g_dwmac_cfg[intf].is_xgmac       = true;

  g_xgmac_cfg[intf].dwmac = g_dwmac_cfg[intf];
  g_xgmac_cfg[intf].ubl   = true;
  g_xgmac_cfg[intf].blen  = 0x4;   /* BLEN16 */

  g_xgmac_data[intf].dwmac.dma_rx = g_dma_rx_data[intf];
  g_xgmac_data[intf].dwmac.dma_tx = g_dma_tx_data[intf];
}

static void xgmac_dma_rx_process(FAR struct xgmac_driver_s *priv, uint8_t ch);
#if defined(CONFIG_NET_DWXGMAC_PTP) && !defined(CONFIG_DWXGMAC_QOS)
static void xgmac_ptp_txreset(FAR struct xgmac_driver_s *priv);
#endif


static void dma_tx_data_init(FAR struct xgmac_driver_s *priv, uint8_t ch)
{
  struct eth_dwmac_dma_tx_ch_data *d = &priv->data->dwmac.dma_tx[ch];
  int cnt = priv->config->dwmac.dma_tx[ch].descs_count;

  d->head = 0;
  d->tail = 0;
  nxmutex_init(&d->lock);
  memset(d->pkt, 0, sizeof(d->pkt));
  memset(priv->config->dwmac.dma_tx[ch].descs, 0,
         cnt * sizeof(struct eth_dwmac_dma_desc));
}

static void dma_rx_data_init(FAR struct xgmac_driver_s *priv, uint8_t ch)
{
  struct eth_dwmac_dma_rx_ch_data *d = &priv->data->dwmac.dma_rx[ch];
  int cnt = priv->config->dwmac.dma_rx[ch].descs_count;

  d->head = 0;
  d->tail = 0;
  memset(d->pkt, 0, sizeof(d->pkt));
  memset(priv->config->dwmac.dma_rx[ch].descs, 0,
         cnt * sizeof(struct eth_dwmac_dma_desc));
}

static int dma_rx_fill_desc(FAR struct xgmac_driver_s *priv, uint8_t ch)
{
  const struct eth_dwmac_dma_ch_config *dcfg = &priv->config->dwmac.dma_rx[ch];
  struct eth_dwmac_dma_rx_ch_data *d = &priv->data->dwmac.dma_rx[ch];
  int i;

  for (i = 0; i < (int)dcfg->descs_count; i++)
    {
      if (d->pkt[i] == NULL)
        {
          d->pkt[i] = netpkt_alloc(&priv->dev, NETPKT_RX);
          if (d->pkt[i] == NULL)
            {
              nerr("RX packet alloc failed, ch%u desc %d\n", ch, i);
              return -ENOMEM;
            }
        }

      eth_dwmac_rdes_rd_set(&dcfg->descs[i],
                            (uintptr_t)netpkt_getdata(&priv->dev, d->pkt[i]));
    }

  d->head = 0;
  d->tail = dcfg->descs_count;

  /* Kick DMA by writing tail pointer past last descriptor */

  eth_dwmac_dma_rx_set_tail(priv, ch);
  return OK;
}

static void mac_init(FAR struct xgmac_driver_s *priv)
{
  eth_dwmac_mac_config(priv);
}

/* Compare the requested channel and queue counts against what the MAC
 * was synthesized with, and report the MTL FIFO split.  A queue smaller
 * than one frame cannot hold a full packet, which store-and-forward and
 * checksum insertion both require.
 */

static void xgmac_check_caps(FAR struct xgmac_driver_s *priv)
{
  const struct eth_dwmac_config *cfg = &priv->config->dwmac;
  uint32_t f1 = xgmac_read(priv->base + MAC_HW_FEATURE1);
  uint32_t f2 = xgmac_read(priv->base + MAC_HW_FEATURE2);
  uint32_t rxch = FIELD_GET(MAC_HW_FEATURE2_RXCHCNT, f2) + 1;
  uint32_t txch = FIELD_GET(MAC_HW_FEATURE2_TXCHCNT, f2) + 1;
  uint32_t rxq = FIELD_GET(MAC_HW_FEATURE2_RXQCNT, f2) + 1;
  uint32_t txq = FIELD_GET(MAC_HW_FEATURE2_TXQCNT, f2) + 1;
  uint32_t rxfifo = 128u << FIELD_GET(MAC_HW_FEATURE1_RXFIFOSIZE, f1);
  uint32_t txfifo = 128u << FIELD_GET(MAC_HW_FEATURE1_TXFIFOSIZE, f1);
  uint32_t q;

  syslog(LOG_INFO,
        "xgmac caps: rxch=%" PRIu32 " txch=%" PRIu32 " rxq=%" PRIu32
        " txq=%" PRIu32 " rxfifo=%" PRIu32 " txfifo=%" PRIu32 "\n",
        rxch, txch, rxq, txq, rxfifo, txfifo);

  if (cfg->dma_rx_channel > rxch || cfg->mtl_rx_queues > rxq)
    nerr("RX channels/queues %u/%u exceed hardware %" PRIu32 "/%" PRIu32 "\n",
         cfg->dma_rx_channel, cfg->mtl_rx_queues, rxch, rxq);

  if (cfg->dma_tx_channel > txch || cfg->mtl_tx_queues > txq)
    nerr("TX channels/queues %u/%u exceed hardware %" PRIu32 "/%" PRIu32 "\n",
         cfg->dma_tx_channel, cfg->mtl_tx_queues, txch, txq);

#if CONFIG_DWXGMAC_TX_FIFO_SIZE > 0
  /* The reported size is wrong on some parts, so the board can say what the
   * block really has.
   */

  txfifo = CONFIG_DWXGMAC_TX_FIFO_SIZE;
#endif

  /* Share the synthesized FIFO out over the active queues rather than
   * guessing a budget at build time.  TX queues below the first one are
   * parked at the 256 byte minimum in mtl_init() and come out of the budget.
   */

  rxfifo /= cfg->mtl_rx_queues;
  txfifo = (txfifo - cfg->mtl_tx[0].nr * 256u) / cfg->mtl_tx_queues;

  for (q = 0; q < cfg->mtl_rx_queues; q++)
    priv->config->dwmac.mtl_rx[q].size = rxfifo;

  for (q = 0; q < cfg->mtl_tx_queues; q++)
    priv->config->dwmac.mtl_tx[q].size = txfifo;

  if (rxfifo < CONFIG_NET_ETH_PKTSIZE || txfifo < CONFIG_NET_ETH_PKTSIZE)
    nerr("MTL queue smaller than one frame: rx=%" PRIu32 " tx=%" PRIu32 "\n",
         rxfifo, txfifo);

  /* The checksum engine has to hold the whole frame in the transmit queue
   * until the sum is known, and OSF lets the DMA push a second frame in
   * behind it.  With less room than that the MAC sends the frame on with
   * the checksum field untouched instead of reporting anything, which the
   * peer then discards: TCP looks connected but never carries data.  Fall
   * back to the checksums computed by the network stack, which only exist
   * if they were left enabled.
   */

  if (priv->txcoe && txfifo < 2 * CONFIG_NET_ETH_PKTSIZE)
    {
      priv->txcoe = false;
      priv->data->dwmac.txcoe_available = false;

#ifdef CONFIG_NET_TCP_CHECKSUMS
      syslog(LOG_INFO, "xgmac: TX FIFO %" PRIu32 " B per queue, checksum "
             "insertion disabled\n", txfifo);
#else
      nerr("TX FIFO %" PRIu32 " B per queue cannot insert checksums and "
           "CONFIG_NET_TCP_CHECKSUMS is off: TCP will not pass data\n",
           txfifo);
#endif
    }
}

static void mtl_init(FAR struct xgmac_driver_s *priv)
{
  const struct eth_dwmac_config *cfg = &priv->config->dwmac;
  uint32_t q;

  for (q = 0; q < cfg->mtl_rx_queues; q++)
    eth_dwmac_mtl_rxq_init(priv, q);

#ifndef CONFIG_DWXGMAC_QOS
  for (q = 0; q < cfg->mtl_tx[0].nr; q++)
    xgmac_modreg(0, MTL_TXQX_OPERATION_MODE_TQS,
                 priv->base + MTL_TXQX_OPERATION_MODE(q));
#endif

  for (q = 0; q < cfg->mtl_tx_queues; q++)
    eth_dwmac_mtl_txq_init(priv, q);

  eth_dwmac_mtl_set_rxq_ctrl(priv);
  eth_dwmac_mtl_set_mode(priv, 0);
}

static void dma_init(FAR struct xgmac_driver_s *priv)
{
  const struct eth_dwmac_config *cfg = &priv->config->dwmac;
  uint8_t ch;

  if (eth_dwmac_dma_reset(priv) < 0)
    nerr("dma_init: DMA SWR did not clear (continuing anyway)\n");

  eth_dwmac_dma_set_sysbus(priv);

  for (ch = 0; ch < cfg->dma_tx_channel; ch++)
    {
      eth_dwmac_dma_tx_init(priv, ch);
      eth_dwmac_dma_tx_irq_enable(priv, ch);
    }

  for (ch = 0; ch < cfg->dma_rx_channel; ch++)
    {
      eth_dwmac_dma_rx_init(priv, ch);
      eth_dwmac_dma_rx_irq_enable(priv, ch);
    }
}

static void set_link_state(FAR struct xgmac_driver_s *priv, bool up)
{
  const struct eth_dwmac_config *cfg = &priv->config->dwmac;
  irqstate_t flags;
  uint8_t ch;

  flags = enter_critical_section();

  if (up)
    {
#if defined(CONFIG_DWXGMAC_QOS)
      /* EQOS MAC_CONFIGURATION speed field is {PS, FES}:
       * 1000Mbps: PS=0 FES=0; 100Mbps: PS=1 FES=1; 10Mbps: PS=1 FES=0
       */
#  if CONFIG_DWXGMAC_LINK_SPEED == 1000
      eth_dwmac_mac_set_link(priv, 0, true);
#  elif CONFIG_DWXGMAC_LINK_SPEED == 100
      eth_dwmac_mac_set_link(priv, 3, true);
#  else
      eth_dwmac_mac_set_link(priv, 2, true);
#  endif
#else
      /* XGMAC MAC_TX_CONFIGURATION.SS: 3=1G, 4=100M, 7=10M. */
#  if CONFIG_DWXGMAC_LINK_SPEED == 1000
      eth_dwmac_mac_set_link(priv, 3, true);
#  elif CONFIG_DWXGMAC_LINK_SPEED == 100
      eth_dwmac_mac_set_link(priv, 4, true);
#  else
      eth_dwmac_mac_set_link(priv, 7, true);
#  endif
#endif

      for (ch = 0; ch < cfg->dma_tx_channel; ch++)
        eth_dwmac_dma_tx_start(priv, ch);
    }
  else
    {
      for (ch = 0; ch < cfg->dma_tx_channel; ch++)
        eth_dwmac_dma_tx_stop(priv, ch);
      for (ch = 0; ch < cfg->dma_tx_channel; ch++)
        eth_dwmac_dma_tx_queue_flush(priv, ch);

#if defined(CONFIG_NET_DWXGMAC_PTP) && !defined(CONFIG_DWXGMAC_QOS)
      xgmac_ptp_txreset(priv);
#endif
    }

  eth_dwmac_mac_rx_set_state(priv, up);
  eth_dwmac_mac_tx_set_state(priv, up);

  ninfo("set_link_state: up=%d\n", up);

  leave_critical_section(flags);
}

#ifdef CONFIG_NET_DWXGMAC_PTP
static FAR struct xgmac_driver_s *xgmac_ptp_priv(
                                    FAR struct ptp_lowerhalf_s *lower)
{
  if (lower == NULL)
    {
      return NULL;
    }

  return container_of(lower, struct xgmac_driver_s, ptp);
}

static int xgmac_ptp_wait(FAR struct xgmac_driver_s *priv, uint32_t bits)
{
  int i;

  if (priv == NULL)
    {
      return -EINVAL;
    }

  for (i = 0; i < PTP_CMD_RETRIES; i++)
    {
      if ((xgmac_read(priv->base + MAC_TIMESTAMP_CONTROL) & bits) == 0)
        {
          return OK;
        }

      nxsched_usleep(PTP_CMD_RETRY_USEC);
    }

  return -EBUSY;
}

static int xgmac_ptp_cmd(FAR struct xgmac_driver_s *priv, uint32_t bit)
{
  int ret;

  if (priv == NULL)
    {
      return -EINVAL;
    }

  ret = xgmac_ptp_wait(priv, bit);
  if (ret < 0)
    {
      return ret;
    }

  xgmac_modreg(bit, bit, priv->base + MAC_TIMESTAMP_CONTROL);

  return xgmac_ptp_wait(priv, bit);
}

static void xgmac_ptp_read(FAR struct xgmac_driver_s *priv,
                           FAR struct timespec *ts)
{
  uint32_t sec;
  uint32_t nsec;
  int i;

  if (priv == NULL || ts == NULL)
    {
      return;
    }

  sec  = 0;
  nsec = 0;

  for (i = 0; i < PTP_READ_RETRIES; i++)
    {
      sec  = xgmac_read(priv->base + MAC_SYSTEM_TIME_SECONDS);
      nsec = xgmac_read(priv->base + MAC_SYSTEM_TIME_NANOSECONDS);
      if (sec == (uint32_t)xgmac_read(priv->base + MAC_SYSTEM_TIME_SECONDS))
        {
          break;
        }
    }

  ts->tv_sec  = sec;
  ts->tv_nsec = nsec & MAC_SYSTEM_TIME_NANOSECONDS_TSSS;
}

static int xgmac_ptp_load(FAR struct xgmac_driver_s *priv, uint32_t sec,
                          uint32_t nsec, uint32_t cmd)
{
  int ret;

  if (priv == NULL)
    {
      return -EINVAL;
    }

  ret = xgmac_ptp_wait(priv, MAC_TIMESTAMP_CONTROL_TSINIT |
                             MAC_TIMESTAMP_CONTROL_TSUPDT);
  if (ret < 0)
    {
      return ret;
    }

  xgmac_write(sec, priv->base + MAC_SYSTEM_TIME_SECONDS_UPDATE);
  xgmac_write(nsec, priv->base + MAC_SYSTEM_TIME_NANOSECONDS_UPDATE);

  return xgmac_ptp_cmd(priv, cmd);
}

static int xgmac_ptp_adjfine(FAR struct ptp_lowerhalf_s *lower, long ppb)
{
  FAR struct xgmac_driver_s *priv;
  int64_t diff;
  int ret;

  if (lower == NULL)
    {
      return -EINVAL;
    }

  priv = xgmac_ptp_priv(lower);
  diff = (int64_t)priv->ptp_addend * ppb / NSEC_PER_SEC;

  nxmutex_lock(&priv->ptplock);

  ret = xgmac_ptp_wait(priv, MAC_TIMESTAMP_CONTROL_TSADDREG);
  if (ret == OK)
    {
      xgmac_write((uint32_t)(priv->ptp_addend + diff),
                  priv->base + MAC_TIMESTAMP_ADDEND);
      ret = xgmac_ptp_cmd(priv, MAC_TIMESTAMP_CONTROL_TSADDREG);
    }

  nxmutex_unlock(&priv->ptplock);

  return ret;
}

static int xgmac_ptp_adjtime(FAR struct ptp_lowerhalf_s *lower,
                             int64_t delta)
{
  FAR struct xgmac_driver_s *priv;
  uint64_t mag;
  uint32_t sec;
  uint32_t nsec;
  bool sub;
  int ret;

  if (lower == NULL)
    {
      return -EINVAL;
    }

  if (delta == INT64_MIN)
    {
      return -ERANGE;
    }

  priv = xgmac_ptp_priv(lower);
  sub  = delta < 0;
  mag  = sub ? (uint64_t)-delta : (uint64_t)delta;

  if (mag / NSEC_PER_SEC > UINT32_MAX)
    {
      return -ERANGE;
    }

  sec  = (uint32_t)(mag / NSEC_PER_SEC);
  nsec = (uint32_t)(mag % NSEC_PER_SEC);

  if (sub)
    {
      sec  = -sec;
      nsec = (NSEC_PER_SEC - nsec) |
             MAC_SYSTEM_TIME_NANOSECONDS_UPDATE_ADDSUB;
    }

  nxmutex_lock(&priv->ptplock);
  ret = xgmac_ptp_load(priv, sec, nsec, MAC_TIMESTAMP_CONTROL_TSUPDT);
  nxmutex_unlock(&priv->ptplock);

  return ret;
}

static int xgmac_ptp_adjphase(FAR struct ptp_lowerhalf_s *lower,
                              int32_t phase)
{
  if (lower == NULL)
    {
      return -EINVAL;
    }

  return xgmac_ptp_adjtime(lower, phase);
}

static int xgmac_ptp_gettime(FAR struct ptp_lowerhalf_s *lower,
                             FAR struct timespec *ts,
                             FAR struct ptp_system_timestamp *sts)
{
  FAR struct xgmac_driver_s *priv;

  if (lower == NULL || ts == NULL)
    {
      return -EINVAL;
    }

  priv = xgmac_ptp_priv(lower);

  if (sts != NULL)
    {
      clock_gettime(CLOCK_REALTIME, &sts->pre_ts);
    }

  xgmac_ptp_read(priv, ts);

  if (sts != NULL)
    {
      clock_gettime(CLOCK_REALTIME, &sts->post_ts);
    }

  return OK;
}

static int xgmac_ptp_settime(FAR struct ptp_lowerhalf_s *lower,
                             FAR const struct timespec *ts)
{
  FAR struct xgmac_driver_s *priv;
  int ret;

  if (lower == NULL || ts == NULL || ts->tv_sec < 0 ||
      (uint64_t)ts->tv_sec > UINT32_MAX || ts->tv_nsec < 0 ||
      ts->tv_nsec >= NSEC_PER_SEC)
    {
      return -EINVAL;
    }

  priv = xgmac_ptp_priv(lower);

  nxmutex_lock(&priv->ptplock);
  ret = xgmac_ptp_load(priv, (uint32_t)ts->tv_sec, (uint32_t)ts->tv_nsec,
                       MAC_TIMESTAMP_CONTROL_TSINIT);
  nxmutex_unlock(&priv->ptplock);

  return ret;
}

static int xgmac_ptp_getres(FAR struct ptp_lowerhalf_s *lower,
                            FAR struct timespec *res)
{
  FAR struct xgmac_driver_s *priv;

  if (lower == NULL || res == NULL)
    {
      return -EINVAL;
    }

  priv = xgmac_ptp_priv(lower);
  res->tv_sec  = 0;
  res->tv_nsec = (priv->ptp_inc + PTP_SUBNS_MASK) >> PTP_SUBNS_SHIFT;

  return OK;
}

static uint32_t xgmac_ptp_status(FAR struct xgmac_driver_s *priv)
{
  irqstate_t flags;
  uint32_t status;

  if (priv == NULL)
    {
      return 0;
    }

  flags  = enter_critical_section();
  status = xgmac_read(priv->base + MAC_TIMESTAMP_STATUS);
  priv->ptp_tsstatus |= status & (MAC_TIMESTAMP_STATUS_TSTARGT0 |
                                  MAC_TIMESTAMP_STATUS_TSTRGTERR0);
  leave_critical_section(flags);

  return status;
}

static bool xgmac_ptp_classify(FAR const uint8_t *frame, unsigned int len,
                               FAR uint8_t *msgtype, FAR uint16_t *seqid)
{
  unsigned int off;
  uint16_t type;
  uint16_t dport;
  bool udp;

  if (frame == NULL || msgtype == NULL || seqid == NULL ||
      len < ETH_TYPE_OFF + ETH_TYPE_LEN)
    {
      return false;
    }

  off  = ETH_TYPE_OFF;
  type = (frame[off] << BYTE_SHIFT) | frame[off + 1];
  off += ETH_TYPE_LEN;

  if (type == ETHERTYPE_VLAN)
    {
      if (len < off + VLAN_TAG_LEN)
        {
          return false;
        }

      type = (frame[off + ETH_TYPE_LEN] << BYTE_SHIFT) |
             frame[off + ETH_TYPE_LEN + 1];
      off += VLAN_TAG_LEN;
    }

  udp = false;

  if (type == ETHERTYPE_IP)
    {
      if (len < off + IPV4_MIN_LEN ||
          frame[off + IPV4_PROTO_OFF] != IPPROTO_UDP)
        {
          return false;
        }

      off += (frame[off] & IPV4_IHL_MASK) * IPV4_IHL_UNIT;
      udp  = true;
    }
  else if (type == ETHERTYPE_IPV6)
    {
      if (len < off + IPV6_HDR_LEN ||
          frame[off + IPV6_NEXT_OFF] != IPPROTO_UDP)
        {
          return false;
        }

      off += IPV6_HDR_LEN;
      udp  = true;
    }
  else if (type != ETHERTYPE_PTP)
    {
      return false;
    }

  if (udp)
    {
      if (len < off + UDP_HDR_LEN)
        {
          return false;
        }

      dport = (frame[off + UDP_DPORT_OFF] << BYTE_SHIFT) |
              frame[off + UDP_DPORT_OFF + 1];
      if (dport != PTP_EVENT_PORT)
        {
          return false;
        }

      off += UDP_HDR_LEN;
    }

  if (len < off + PTP_HDR_LEN ||
      (frame[off] & PTP_MSGTYPE_MASK) >= PTP_MSG_EVENT_END)
    {
      return false;
    }

  *msgtype = frame[off] & PTP_MSGTYPE_MASK;
  *seqid   = (frame[off + PTP_SEQID_OFF] << BYTE_SHIFT) |
             frame[off + PTP_SEQID_OFF + 1];

  return true;
}

#ifdef CONFIG_DWXGMAC_QOS
static void xgmac_ptp_txstore(FAR struct xgmac_driver_s *priv,
                              uint8_t msgtype, uint16_t seqid,
                              uint32_t sec, uint32_t nsec)
{
  FAR struct ptp_txts_s *done;
  irqstate_t flags;

  if (priv == NULL)
    {
      return;
    }

  flags = enter_critical_section();

  done                  = &priv->ptp_txdone[priv->ptp_txdone_next];
  done->msgtype         = msgtype;
  done->seqid           = seqid;
  done->ts.tv_sec       = sec;
  done->ts.tv_nsec      = nsec & MAC_SYSTEM_TIME_NANOSECONDS_TSSS;
  priv->ptp_txdone_next = (priv->ptp_txdone_next + 1) %
                          DWXGMAC_PTP_TXTS_DEPTH;

  leave_critical_section(flags);
}
#else
static void xgmac_ptp_txdrain(FAR struct xgmac_driver_s *priv)
{
  FAR struct ptp_txts_s *done;
  irqstate_t flags;
  uint32_t nsec;
  uint32_t sec;
  int i;

  if (priv == NULL)
    {
      return;
    }

  flags = enter_critical_section();

  for (i = 0; i < PTP_TXTS_FIFO_MAX &&
       (xgmac_ptp_status(priv) & MAC_TIMESTAMP_STATUS_TXTSC) != 0; i++)
    {
      nsec = xgmac_read(priv->base + MAC_TX_TIMESTAMP_STATUS_NANOSECONDS);
      sec  = xgmac_read(priv->base + MAC_TX_TIMESTAMP_STATUS_SECONDS);

      if (priv->ptp_txq_cnt == 0)
        {
          continue;
        }

      done  = &priv->ptp_txdone[priv->ptp_txdone_next];
      *done = priv->ptp_txq[priv->ptp_txq_head];
      priv->ptp_txq_head = (priv->ptp_txq_head + 1) %
                           DWXGMAC_PTP_TXTS_DEPTH;
      priv->ptp_txq_cnt--;

      if ((nsec & MAC_TX_TIMESTAMP_STATUS_NANOSECONDS_TXTSSMIS) != 0)
        {
          done->msgtype = PTP_MSG_NONE;
          continue;
        }

      done->ts.tv_sec  = sec;
      done->ts.tv_nsec = nsec & MAC_TX_TIMESTAMP_STATUS_NANOSECONDS_TXTSSLO;
      priv->ptp_txdone_next = (priv->ptp_txdone_next + 1) %
                              DWXGMAC_PTP_TXTS_DEPTH;
    }

  leave_critical_section(flags);
}

static void xgmac_ptp_txqueue(FAR struct xgmac_driver_s *priv,
                              uint8_t msgtype, uint16_t seqid)
{
  FAR struct ptp_txts_s *entry;
  irqstate_t flags;

  if (priv == NULL)
    {
      return;
    }

  flags = enter_critical_section();

  if (priv->ptp_txq_cnt == DWXGMAC_PTP_TXTS_DEPTH)
    {
      priv->ptp_txq_head = (priv->ptp_txq_head + 1) %
                           DWXGMAC_PTP_TXTS_DEPTH;
      priv->ptp_txq_cnt--;
    }

  entry = &priv->ptp_txq[(priv->ptp_txq_head + priv->ptp_txq_cnt) %
                         DWXGMAC_PTP_TXTS_DEPTH];
  entry->msgtype    = msgtype;
  entry->seqid      = seqid;
  entry->ts.tv_sec  = 0;
  entry->ts.tv_nsec = 0;
  priv->ptp_txq_cnt++;

  leave_critical_section(flags);
}

static void xgmac_ptp_txreset(FAR struct xgmac_driver_s *priv)
{
  irqstate_t flags;
  int i;

  if (priv == NULL)
    {
      return;
    }

  flags = enter_critical_section();

  priv->ptp_txq_head = 0;
  priv->ptp_txq_cnt  = 0;

  for (i = 0; i < PTP_TXTS_FIFO_MAX &&
       (xgmac_ptp_status(priv) & MAC_TIMESTAMP_STATUS_TXTSC) != 0; i++)
    {
      xgmac_read(priv->base + MAC_TX_TIMESTAMP_STATUS_NANOSECONDS);
      xgmac_read(priv->base + MAC_TX_TIMESTAMP_STATUS_SECONDS);
    }

  leave_critical_section(flags);
}
#endif

static int xgmac_ptp_gettxts(FAR struct xgmac_driver_s *priv,
                             FAR struct ptp_txts_s *req)
{
  FAR struct ptp_txts_s *entry;
  irqstate_t flags;
  int ret;
  int i;

  if (priv == NULL || req == NULL || req->msgtype > PTP_MSGTYPE_MASK)
    {
      return -EINVAL;
    }

#ifndef CONFIG_DWXGMAC_QOS
  xgmac_ptp_txdrain(priv);
#endif

  ret   = -EAGAIN;
  flags = enter_critical_section();

  for (i = 0; i < DWXGMAC_PTP_TXTS_DEPTH; i++)
    {
      entry = &priv->ptp_txdone[i];
      if (entry->msgtype == req->msgtype && entry->seqid == req->seqid)
        {
          req->ts        = entry->ts;
          entry->msgtype = PTP_MSG_NONE;
          ret            = OK;
          break;
        }
    }

  leave_critical_section(flags);

  return ret;
}

static int xgmac_ptp_pps(FAR struct xgmac_driver_s *priv, bool enable)
{
  struct timespec now;
  irqstate_t flags;
  uint32_t interval;
  uint32_t ctrl;
  int ret;

  if (priv == NULL)
    {
      return -EINVAL;
    }

  ctrl = MAC_PPS_CONTROL_PPSEN0 |
         FIELD_PREP(MAC_PPS_CONTROL_TRGTMODSEL0, PTP_PPS_TRGT_PPS);
  ret  = OK;

  nxmutex_lock(&priv->ptplock);

  if ((xgmac_read(priv->base + MAC_PPS_CONTROL) &
       MAC_PPS_CONTROL_PPSCTRL0_PPSCMD0) != 0)
    {
      ret = -EBUSY;
    }
  else if (!enable)
    {
      xgmac_write(ctrl | FIELD_PREP(MAC_PPS_CONTROL_PPSCTRL0_PPSCMD0,
                                    PTP_PPS_CMD_STOP),
                  priv->base + MAC_PPS_CONTROL);
      priv->ptp_pps = false;
    }
  else if ((xgmac_read(priv->base + MAC_PPS0_TARGET_TIME_NANOSECONDS) &
            MAC_PPS0_TARGET_TIME_NANOSECONDS_TRGTBUSY0) != 0)
    {
      ret = -EBUSY;
    }
  else
    {
      interval = (uint32_t)(((uint64_t)NSEC_PER_SEC << PTP_SUBNS_SHIFT) /
                            priv->ptp_inc);
      xgmac_ptp_read(priv, &now);
      flags = enter_critical_section();
      xgmac_ptp_status(priv);
      priv->ptp_tsstatus = 0;
      leave_critical_section(flags);

      xgmac_write(interval - 1, priv->base + MAC_PPS0_INTERVAL);
      xgmac_write(interval / PTP_PPS_HALF - 1, priv->base + MAC_PPS0_WIDTH);
      xgmac_write((uint32_t)now.tv_sec + PTP_PPS_START_SEC,
                  priv->base + MAC_PPS0_TARGET_TIME_SECONDS);
      xgmac_write(0, priv->base + MAC_PPS0_TARGET_TIME_NANOSECONDS);
      xgmac_write(ctrl | FIELD_PREP(MAC_PPS_CONTROL_PPSCTRL0_PPSCMD0,
                                    PTP_PPS_CMD_START),
                  priv->base + MAC_PPS_CONTROL);
      priv->ptp_pps = true;
    }

  nxmutex_unlock(&priv->ptplock);

  return ret;
}

static int xgmac_ptp_getpps(FAR struct xgmac_driver_s *priv,
                            FAR struct ptp_pps_status_s *st)
{
  if (priv == NULL || st == NULL)
    {
      return -EINVAL;
    }

  xgmac_ptp_status(priv);

  st->enabled = priv->ptp_pps;
  st->busy    = (xgmac_read(priv->base + MAC_PPS0_TARGET_TIME_NANOSECONDS) &
                 MAC_PPS0_TARGET_TIME_NANOSECONDS_TRGTBUSY0) != 0;
  st->started = (priv->ptp_tsstatus & MAC_TIMESTAMP_STATUS_TSTARGT0) != 0;
  st->error   = (priv->ptp_tsstatus & MAC_TIMESTAMP_STATUS_TSTRGTERR0) != 0;

  return OK;
}

static int xgmac_ptp_control(FAR struct ptp_lowerhalf_s *lower, int cmd,
                             unsigned long arg)
{
  FAR struct xgmac_driver_s *priv;

  if (lower == NULL)
    {
      return -EINVAL;
    }

  priv = xgmac_ptp_priv(lower);

  switch (cmd)
    {
      case PTP_CLOCK_GETTXTS:
        return xgmac_ptp_gettxts(priv,
                                 (FAR struct ptp_txts_s *)(uintptr_t)arg);

      case PTP_ENABLE_PPS:
        return xgmac_ptp_pps(priv, arg != 0);

      case PTP_CLOCK_GETPPS:
        return xgmac_ptp_getpps(priv,
                 (FAR struct ptp_pps_status_s *)(uintptr_t)arg);

      default:
        return -ENOTTY;
    }
}

static const struct ptp_ops_s g_xgmac_ptp_ops =
{
  .adjfine  = xgmac_ptp_adjfine,
  .adjphase = xgmac_ptp_adjphase,
  .adjtime  = xgmac_ptp_adjtime,
  .gettime  = xgmac_ptp_gettime,
  .settime  = xgmac_ptp_settime,
  .getres   = xgmac_ptp_getres,
  .control  = xgmac_ptp_control,
};

static int xgmac_ptp_init(FAR struct xgmac_driver_s *priv, int intf)
{
  struct timespec now;
  uint64_t rate;
  uint32_t cycles;
  uint32_t inc;
  uint32_t n;
  int ret;
  int i;

  if (priv == NULL)
    {
      return -EINVAL;
    }

  priv->ptp_ok = false;
  cycles       = PTP_INC_CYCLES_MIN;

  for (n = PTP_INC_CYCLES_MIN; n <= PTP_INC_CYCLES_MAX; n++)
    {
      if (((uint64_t)n * NSEC_PER_SEC) % PTP_CLK_HZ == 0 &&
          ((uint64_t)n * NSEC_PER_SEC) / PTP_CLK_HZ <= PTP_SSINC_MAX)
        {
          cycles = n;
          break;
        }
    }

  inc  = (uint32_t)(((uint64_t)cycles * NSEC_PER_SEC <<
                     PTP_SUBNS_SHIFT) / PTP_CLK_HZ);
  rate = ((uint64_t)NSEC_PER_SEC << PTP_RATE_SHIFT) / PTP_CLK_HZ;

  priv->ptp_addend = (uint32_t)((rate << PTP_ADDEND_SHIFT) / inc);
  priv->ptp_inc    = inc;
  priv->ptp.ops    = &g_xgmac_ptp_ops;
  nxmutex_init(&priv->ptplock);

  for (i = 0; i < DWXGMAC_PTP_TXTS_DEPTH; i++)
    {
      priv->ptp_txdone[i].msgtype = PTP_MSG_NONE;
    }

  xgmac_write(PTP_TSCTRL, priv->base + MAC_TIMESTAMP_CONTROL);
  xgmac_write(FIELD_PREP(MAC_SUB_SECOND_INCREMENT_SSINC,
                         inc >> PTP_SUBNS_SHIFT) |
              FIELD_PREP(MAC_SUB_SECOND_INCREMENT_SNSINC,
                         inc & PTP_SUBNS_MASK),
              priv->base + MAC_SUB_SECOND_INCREMENT);
  xgmac_write(priv->ptp_addend, priv->base + MAC_TIMESTAMP_ADDEND);

  ret = xgmac_ptp_cmd(priv, MAC_TIMESTAMP_CONTROL_TSADDREG);
  if (ret == OK)
    {
      clock_gettime(CLOCK_REALTIME, &now);
      ret = xgmac_ptp_load(priv, (uint32_t)now.tv_sec,
                           (uint32_t)now.tv_nsec,
                           MAC_TIMESTAMP_CONTROL_TSINIT);
    }

  if (ret == OK)
    {
      ret = ptp_clock_register(&priv->ptp, PTP_MAX_ADJ_PPB, intf);
    }

  if (ret < 0)
    {
      xgmac_write(0, priv->base + MAC_TIMESTAMP_CONTROL);
      nxmutex_destroy(&priv->ptplock);

      return ret;
    }

  priv->ptp_ok = true;

  return OK;
}

#ifdef CONFIG_NET_TIMESTAMP
static void xgmac_ptp_rxstamp(FAR struct xgmac_driver_s *priv, uint8_t ch,
                              bool cda)
{
  const struct eth_dwmac_dma_ch_config *dcfg;
  struct eth_dwmac_dma_rx_ch_data *d;
  FAR struct eth_dwmac_dma_desc *ctx;
  FAR struct timespec *ts;
  uint32_t status;

  if (priv == NULL)
    {
      return;
    }

  dcfg = &priv->config->dwmac.dma_rx[ch];
  d    = &priv->data->dwmac.dma_rx[ch];
  ctx  = &dcfg->descs[d->head];
  ts   = &priv->dev.netdev.d_rxtime;

  if (!cda)
    {
      xgmac_ptp_read(priv, ts);

      return;
    }

  if (eth_dwmac_rdes_own(ctx) || !eth_dwmac_rdes_context(ctx))
    {
      xgmac_ptp_read(priv, ts);

      return;
    }

  UP_DMB();

  status = ctx->des3;

  if ((status & RDES3_CTX_TSA) == RDES3_CTX_TSA &&
      (status & RDES3_CTX_TSD) == 0 &&
      (ctx->des0 != PTP_TS_CORRUPT || ctx->des1 != PTP_TS_CORRUPT))
    {
      ts->tv_sec  = ctx->des1;
      ts->tv_nsec = ctx->des0;
    }
  else
    {
      xgmac_ptp_read(priv, ts);
    }

  eth_dwmac_rdes_rd_set(ctx,
    (uintptr_t)netpkt_getdata(&priv->dev, d->pkt[d->head]));

  d->head = (d->head + 1) % dcfg->descs_count;
  eth_dwmac_dma_rx_set_tail(priv, ch);
}
#endif
#endif

/* Pick the TX DMA channel for one frame.  Each channel drains the MTL
 * TX queue of the same number.  The VLAN device inserts the 802.1Q tag
 * before calling transmit, so tagged frames go to channel PCP % channels
 * and untagged frames to channel 0.
 */

static uint8_t xgmac_txch_select(FAR struct xgmac_driver_s *priv,
                                 FAR netpkt_t *pkt, unsigned int len)
{
  uint8_t nch = priv->config->dwmac.dma_tx_channel;
  FAR const uint8_t *frame;

  if (nch <= 1 || len < 16)
    {
      return 0;
    }

  frame = netpkt_getdata(&priv->dev, pkt);
  if (frame[12] != 0x81 || frame[13] != 0x00)
    {
      return 0;
    }

  return (frame[14] >> 5) % nch;
}

static int dwxgmac_transmit(FAR struct netdev_lowerhalf_s *dev,
                            FAR netpkt_t *pkt)
{
  FAR struct xgmac_driver_s *priv = (FAR struct xgmac_driver_s *)dev;
  struct eth_dwmac_config *cfg = &priv->config->dwmac;
  struct eth_dwmac_dma_tx_ch_data *td;
  struct eth_dwmac_dma_ch_config *dcfg;
  struct eth_xgmac_tdes_rd *tdes;
  unsigned int len;
  uint16_t next;
  uint8_t ch;
  bool tsreq;
#ifdef CONFIG_NET_DWXGMAC_PTP
  uint16_t seqid;
  uint8_t msgtype;
#endif

  len = netpkt_getdatalen(dev, pkt);
  if (len == 0 || len > PKTBUF_SZ)
    return -EINVAL;

  ch    = xgmac_txch_select(priv, pkt, len);
  tsreq = false;

#ifdef CONFIG_NET_DWXGMAC_PTP
  msgtype = PTP_MSG_NONE;
  seqid   = 0;
  tsreq   = priv->ptp_ok &&
            xgmac_ptp_classify(netpkt_getdata(dev, pkt), len, &msgtype,
                               &seqid);
#  ifndef CONFIG_DWXGMAC_QOS
  if (tsreq)
    {
      ch = 0;
    }
#  endif
#endif

  td   = &priv->data->dwmac.dma_tx[ch];
  dcfg = &cfg->dma_tx[ch];

  nxmutex_lock(&td->lock);

  /* One slot is left unused so a full ring is distinguishable from an
   * empty one.
   */

  next = (td->tail + 1) % dcfg->descs_count;
  if (next == td->head)
    {
      nxmutex_unlock(&td->lock);
      return -ENOSPC;
    }

  tdes = (struct eth_xgmac_tdes_rd *)&dcfg->descs[td->tail];

  eth_dwmac_tdes_rd_set_buffer(tdes, netpkt_getdata(dev, pkt), len);
  UP_DSB();
  eth_dwmac_tdes_rd_set(tdes, true, true, len, priv->txcoe, tsreq);
  UP_DSB();

  td->pkt[td->tail] = pkt;

#ifdef CONFIG_NET_DWXGMAC_PTP
#  ifdef CONFIG_DWXGMAC_QOS
  td->ptp_msgtype[td->tail] = tsreq ? msgtype : PTP_MSG_NONE;
  td->ptp_seqid[td->tail]   = seqid;
#  else
  if (tsreq)
    {
      xgmac_ptp_txdrain(priv);
      xgmac_ptp_txqueue(priv, msgtype, seqid);
    }
#  endif
#endif

  td->tail = next;

  eth_dwmac_dma_tx_set_tail(priv, ch);

  ninfo("xgmac_tx: ch=%u len=%u\n", ch, len);

  nxmutex_unlock(&td->lock);
  return OK;
}

static FAR netpkt_t *dwxgmac_receive(FAR struct netdev_lowerhalf_s *dev)
{
  FAR struct xgmac_driver_s *priv = (FAR struct xgmac_driver_s *)dev;
  uint8_t nch = priv->config->dwmac.dma_rx_channel;
  uint8_t ch;
  uint8_t i;
  bool cda;

  /* Each call hands up one frame, so always starting the search at channel
   * zero lets a busy channel keep the others waiting: with one VLAN per
   * channel the lowest priority one takes almost the whole link.  Carry on
   * from where the last frame came from instead.
   */

  for (i = 0; i < nch; i++)
    {
      const struct eth_dwmac_dma_ch_config *dcfg;
      struct eth_dwmac_dma_rx_ch_data *d;

      ch   = (priv->rxch + i) % nch;
      dcfg = &priv->config->dwmac.dma_rx[ch];
      d    = &priv->data->dwmac.dma_rx[ch];

      for (; ; )
        {
          FAR void *desc = &dcfg->descs[d->head];
          FAR netpkt_t *pkt;
          FAR netpkt_t *fresh;
          uint16_t pktlen;
          bool good;

          if (eth_dwmac_rdes_own(desc))
            break;

          if (eth_dwmac_rdes_context(desc))
            {
              eth_dwmac_rdes_rd_set(desc,
                (uintptr_t)netpkt_getdata(dev, d->pkt[d->head]));

              d->head = (d->head + 1) % dcfg->descs_count;
              eth_dwmac_dma_rx_set_tail(priv, ch);
              continue;
            }

          cda  = eth_dwmac_rdes_cda(desc);

#if defined(CONFIG_NET_DWXGMAC_PTP) && defined(CONFIG_NET_TIMESTAMP)
          if (cda && priv->ptp_rxdefer < PTP_RX_DEFER_MAX &&
              eth_dwmac_rdes_own(
                &dcfg->descs[(d->head + 1) % dcfg->descs_count]))
            {
              priv->ptp_rxdefer++;
              netdev_lower_rxready(dev);
              break;
            }

          priv->ptp_rxdefer = 0;
#endif

          good = eth_dwmac_rdes_last(desc) &&
                 !eth_dwmac_rdes_desc_error(desc) &&
                 !eth_dwmac_rdes_context(desc) &&
                 !eth_dwmac_rdes_pkt_error(desc) &&
                 !eth_dwmac_rdes_csum_error(desc);

          pktlen = eth_dwmac_rdes_packet_length(desc);
          pkt = d->pkt[d->head];

          /* The slot needs a buffer before the DMA can use it again, so
           * only hand this packet up if a replacement is available.
           */

          fresh = netpkt_alloc(dev, NETPKT_RX);
          if (fresh != NULL)
            {
              d->pkt[d->head] = fresh;
            }
          else
            {
              NETDEV_RXDROPPED(&dev->netdev);
              pkt = NULL;
            }

          eth_dwmac_rdes_rd_set(desc,
            (uintptr_t)netpkt_getdata(dev, d->pkt[d->head]));

          d->head = (d->head + 1) % dcfg->descs_count;
          d->tail = dcfg->descs_count;
          eth_dwmac_dma_rx_set_tail(priv, ch);

#if defined(CONFIG_NET_DWXGMAC_PTP) && defined(CONFIG_NET_TIMESTAMP)
          xgmac_ptp_rxstamp(priv, ch, cda);
#else
          UNUSED(cda);
#endif

          if (pkt == NULL)
            {
              continue;
            }

          if (!good || pktlen == 0 || pktlen > DWXGMAC_RX_BUFSZ)
            {
              NETDEV_RXERRORS(&dev->netdev);
              netpkt_free(dev, pkt, NETPKT_RX);
              continue;
            }

          netpkt_setdatalen(dev, pkt, pktlen);
          priv->rxch = (ch + 1) % nch;
          return pkt;
        }
    }

  return NULL;
}

static void xgmac_dma_rx_process(FAR struct xgmac_driver_s *priv, uint8_t ch)
{
  eth_dwmac_dma_rx_clear_irq(priv, ch);
  netdev_lower_rxready(&priv->dev);
}

/* netdev_lower_txdone() walks the VLAN devices under net_lock(), which may
 * block, so it must not run in the interrupt handler.
 */

static void xgmac_txdone_work(FAR void *arg)
{
  FAR struct xgmac_driver_s *priv = arg;

  netdev_lower_txdone(&priv->dev);
}

static void xgmac_dma_tx_process(FAR struct xgmac_driver_s *priv, uint8_t ch)
{
  const struct eth_dwmac_dma_ch_config *dcfg = &priv->config->dwmac.dma_tx[ch];
  struct eth_dwmac_dma_tx_ch_data *td = &priv->data->dwmac.dma_tx[ch];
  bool freed = false;
#if defined(CONFIG_NET_DWXGMAC_PTP) && defined(CONFIG_DWXGMAC_QOS)
  uint32_t sec;
  uint32_t nsec;
#endif

  eth_dwmac_dma_tx_clear_irq(priv, ch);

  while (td->head != td->tail)
    {
      FAR void *desc = &dcfg->descs[td->head];

      if (eth_dwmac_tdes_own(desc))
        break;

      if (eth_dwmac_tdes_last(desc) && eth_dwmac_tdes_error(desc))
        {
          nerr("TX DMA error ch%d\n", ch);
          NETDEV_TXERRORS(&priv->dev.netdev);
        }

#if defined(CONFIG_NET_DWXGMAC_PTP) && defined(CONFIG_DWXGMAC_QOS)
      if (td->ptp_msgtype[td->head] != PTP_MSG_NONE &&
          eth_dwmac_tdes_has_ts(desc))
        {
          eth_dwmac_tdes_ts(desc, &sec, &nsec);
          xgmac_ptp_txstore(priv, td->ptp_msgtype[td->head],
                            td->ptp_seqid[td->head], sec, nsec);
        }

      td->ptp_msgtype[td->head] = PTP_MSG_NONE;
#endif

      if (td->pkt[td->head] != NULL)
        {
          netpkt_free(&priv->dev, td->pkt[td->head], NETPKT_TX);
          td->pkt[td->head] = NULL;
        }

      td->head = (td->head + 1) % dcfg->descs_count;
      freed = true;
    }

  if (freed && work_available(&priv->txdone_work))
    {
      work_queue(ETHWORK, &priv->txdone_work, xgmac_txdone_work, priv, 0);
    }
}

/* The interrupt reports physical DMA channels, while the ring arrays are
 * indexed from zero.
 */

static int xgmac_dma_channel_index(
  FAR const struct eth_dwmac_dma_ch_config *channels,
  uint8_t count, uint8_t hw_ch)
{
  uint8_t logical_ch;

  for (logical_ch = 0; logical_ch < count; logical_ch++)
    {
      if (channels[logical_ch].nr == hw_ch)
        {
          return logical_ch;
        }
    }

  return -1;
}

int dwxgmac_mac_isr(int irq, FAR void *context, FAR void *arg)
{
  FAR struct xgmac_driver_s *priv = &g_xgmac[(int)arg];
  uint32_t dma_status;

  /* Drain the DMA channel-status line until it reads zero before
   * returning.  The GETH interrupt is delivered through an
   * edge-triggered AURIX SRC, so the IRQ line must be deasserted
   * before the ISR exits or the next completion will not produce a
   * new rising edge and the SRC will not re-arm.
   */

  while ((dma_status =
          xgmac_read(priv->dmabase + DMA_INTERRUPT_STATUS) & 0xFFFF) != 0)
    {
      while (dma_status)
        {
          uint8_t dma_ch = __builtin_ctz(dma_status);
          uint32_t ch_sts =
            xgmac_read(priv->dmabase + DMA_CHi_STATUS(dma_ch));
          FAR struct xgmac_driver_s *chpriv = g_ch_owner[dma_ch];
          int logical_ch;

          /* The channel belongs to whichever interface registered it, not
           * necessarily the one this interrupt was attached for.
           */

          if (chpriv == NULL)
            {
              chpriv = priv;
            }

          if (ch_sts & (DMA_CHi_STATUS_RI | DMA_CHi_STATUS_RBU))
            {
              logical_ch = xgmac_dma_channel_index(
                chpriv->config->dwmac.dma_rx,
                chpriv->config->dwmac.dma_rx_channel, dma_ch);
              if (logical_ch >= 0)
                {
                  xgmac_dma_rx_process(chpriv, logical_ch);
                }
            }

          if (ch_sts & DMA_CHi_STATUS_TI)
            {
              logical_ch = xgmac_dma_channel_index(
                chpriv->config->dwmac.dma_tx,
                chpriv->config->dwmac.dma_tx_channel, dma_ch);
              if (logical_ch >= 0)
                {
                  xgmac_dma_tx_process(chpriv, logical_ch);
                }
            }

          /* Clear all status bits for this channel */
          xgmac_write(ch_sts, priv->dmabase + DMA_CHi_STATUS(dma_ch));

          dma_status &= ~(1u << dma_ch);
        }
    }

#ifdef CONFIG_DWXGMAC_QOS
  if (xgmac_read(priv->base + MAC_INTERRUPT_STATUS) &
      (MAC_INTERRUPT_STATUS_MMCIS | MAC_INTERRUPT_STATUS_MMCRXIS |
       MAC_INTERRUPT_STATUS_MMCTXIS | MAC_INTERRUPT_STATUS_MMCRXIPIS))
    {
      xgmac_read(priv->base + MMC_RX_INTERRUPT);
      xgmac_read(priv->base + MMC_TX_INTERRUPT);
      xgmac_read(priv->base + MMC_IPC_RX_INTERRUPT);
    }
#endif

  return OK;
}

static int dwxgmac_ifup(FAR struct netdev_lowerhalf_s *dev)
{
  FAR struct xgmac_driver_s *priv = (FAR struct xgmac_driver_s *)dev;
  uint8_t ch;
  int ret;

  for (ch = 0; ch < priv->config->dwmac.dma_rx_channel; ch++)
    {
      ret = dma_rx_fill_desc(priv, ch);
      if (ret < 0)
        return ret;

      eth_dwmac_dma_rx_start(priv, ch);
    }

  for (ch = 0; ch < priv->config->dwmac.dma_tx_channel; ch++)
    eth_dwmac_dma_tx_start(priv, ch);

  if (priv->irq)
    up_enable_irq(priv->irq);

  priv->ifup = true;

  set_link_state(priv, priv->link_up);

  if (priv->link_up)
    {
      netdev_lower_carrier_on(dev);
    }
  else
    {
      netdev_lower_carrier_off(dev);
    }

  return OK;
}

static int dwxgmac_ifdown(FAR struct netdev_lowerhalf_s *dev)
{
  FAR struct xgmac_driver_s *priv = (FAR struct xgmac_driver_s *)dev;
  uint8_t ch;
  int i;

  if (priv->irq)
    up_disable_irq(priv->irq);

  work_cancel(ETHWORK, &priv->txdone_work);

  for (ch = 0; ch < priv->config->dwmac.dma_rx_channel; ch++)
    {
      eth_dwmac_dma_rx_stop(priv, ch);
      eth_dwmac_dma_rx_disable_irq(priv, ch);
    }

  for (ch = 0; ch < priv->config->dwmac.dma_tx_channel; ch++)
    {
      eth_dwmac_dma_tx_stop(priv, ch);
      eth_dwmac_dma_tx_disable_irq(priv, ch);
    }

  /* Give the buffers held by both rings back to the pool. */

  for (ch = 0; ch < priv->config->dwmac.dma_rx_channel; ch++)
    {
      struct eth_dwmac_dma_rx_ch_data *d = &priv->data->dwmac.dma_rx[ch];

      for (i = 0; i < priv->config->dwmac.dma_rx[ch].descs_count; i++)
        {
          if (d->pkt[i] != NULL)
            {
              netpkt_free(dev, d->pkt[i], NETPKT_RX);
              d->pkt[i] = NULL;
            }
        }
    }

  for (ch = 0; ch < priv->config->dwmac.dma_tx_channel; ch++)
    {
      struct eth_dwmac_dma_tx_ch_data *td = &priv->data->dwmac.dma_tx[ch];

      for (i = 0; i < priv->config->dwmac.dma_tx[ch].descs_count; i++)
        {
          if (td->pkt[i] != NULL)
            {
              netpkt_free(dev, td->pkt[i], NETPKT_TX);
              td->pkt[i] = NULL;
            }
        }

      td->head = 0;
      td->tail = 0;
    }

  priv->ifup = false;
  set_link_state(priv, false);
  netdev_lower_carrier_off(dev);

  return OK;
}

static void xgmac_generate_mac(FAR uint8_t *mac)
{
  uint32_t rnd = 0;

  arc4random_buf(&rnd, sizeof(rnd));

  mac[0] = 0x02;  /* locally administered, unicast */
  mac[1] = 0x00;
  mac[2] = 0x00;
  mac[3] = (rnd >> 0) & 0xFF;
  mac[4] = (rnd >> 8) & 0xFF;
  mac[5] = (rnd >> 16) & 0xFF;
}

/****************************************************************************
 * Name: dwxgmac_carrier
 *
 * Description:
 *   Report a PHY link change.  Boards whose link takes time to converge
 *   call this when the PHY (and SerDes, where present) reports link, and
 *   again if it is lost.
 *
 ****************************************************************************/

void dwxgmac_carrier(int intf, bool up)
{
  FAR struct xgmac_driver_s *priv = &g_xgmac[intf];

  priv->link_up = up;

  if (!priv->ifup)
    {
      return;
    }

  set_link_state(priv, up);

  if (up)
    {
      netdev_lower_carrier_on(&priv->dev);
    }
  else
    {
      netdev_lower_carrier_off(&priv->dev);
    }
}

static const struct netdev_ops_s g_dwxgmac_ops =
{
  .ifup     = dwxgmac_ifup,
  .ifdown   = dwxgmac_ifdown,
  .transmit = dwxgmac_transmit,
  .receive  = dwxgmac_receive,
};

/* first_dma is the physical DMA channel, and TX queue, of logical channel 0.
 * Channels below it are left to other users of a shared DMA block.
 */

int xgmac_initialize_dma(int intf, uint8_t first_dma)
{
  FAR struct xgmac_driver_s *priv;
  uint8_t ch;
  int ret;
  uint32_t hwf0;

  DEBUGASSERT(intf < CONFIG_DWXGMAC_NETHERNET);
  DEBUGASSERT(first_dma + RX_CH_COUNT <= 8 && first_dma + TX_CH_COUNT <= 8);
  priv = &g_xgmac[intf];
  memset(priv, 0, sizeof(*priv));

  xgmac_cfg_init(intf, first_dma);

  priv->base    = CONFIG_DWXGMAC_BASE + intf * CONFIG_DWXGMAC_MAC_STRIDE;
  priv->dmabase = CONFIG_DWXGMAC_BASE + CONFIG_DWXGMAC_DMA_OFFSET;
  priv->irq     = CONFIG_DWXGMAC_DMA_IRQ;
  priv->config  = &g_xgmac_cfg[intf];
  priv->data    = &g_xgmac_data[intf];

  /* FIXME: boards without link reporting never
   * call dwxgmac_carrier(), and must not be left with carrier down.
   */

  priv->link_up = true;

  priv->dev.ops = &g_dwxgmac_ops;

  /* Cap how many pool buffers the rings may hold at once. */

  priv->dev.quota[NETPKT_TX] = TX_QUOTA;
  priv->dev.quota[NETPKT_RX] = RX_QUOTA;

  for (ch = 0; ch < priv->config->dwmac.dma_tx_channel; ch++)
    dma_tx_data_init(priv, ch);

  for (ch = 0; ch < priv->config->dwmac.dma_rx_channel; ch++)
    dma_rx_data_init(priv, ch);

  for (ch = 0; ch < priv->config->dwmac.dma_rx_channel; ch++)
    g_ch_owner[priv->config->dwmac.dma_rx[ch].nr] = priv;

  for (ch = 0; ch < priv->config->dwmac.dma_tx_channel; ch++)
    g_ch_owner[priv->config->dwmac.dma_tx[ch].nr] = priv;

  dma_init(priv);

  xgmac_write(0, priv->base + MAC_INTERRUPT_ENABLE);
  xgmac_write(0xFFFFFFFF, priv->base + MMC_FPE_RX_INTERRUPT_MASK);
  xgmac_write(0xFFFFFFFF, priv->base + MMC_FPE_TX_INTERRUPT_MASK);
  xgmac_write(0xFFFFFFFF, priv->base + MMC_IPC_RX_INTERRUPT_MASK);
#ifdef CONFIG_DWXGMAC_QOS
  xgmac_write(0xFFFFFFFF, priv->base + MMC_RX_INTERRUPT_MASK);
  xgmac_write(0xFFFFFFFF, priv->base + MMC_TX_INTERRUPT_MASK);
  xgmac_write(MMC_CONTROL_MCF | MMC_CONTROL_CNTRST,
              priv->base + MMC_CONTROL);
#endif

  hwf0 = xgmac_read(priv->base + MAC_HW_FEATURE0);

  priv->txcoe = (hwf0 & MAC_HW_FEATURE0_TXCOESEL) != 0;
  priv->data->dwmac.txcoe_available = priv->txcoe;
  priv->data->dwmac.rxcoe_available =
             (hwf0 & MAC_HW_FEATURE0_RXCOESEL) != 0;

  xgmac_check_caps(priv);
  mtl_init(priv);
  mac_init(priv);

#ifdef CONFIG_NET_DWXGMAC_PTP
  ret = xgmac_ptp_init(priv, intf);
  if (ret < 0)
    {
      nerr("PTP clock init failed: %d\n", ret);
    }
#endif

  xgmac_generate_mac(priv->dev.netdev.d_mac.ether.ether_addr_octet);
  eth_dwmac_set_mac_addr(priv, 0,
                         priv->dev.netdev.d_mac.ether.ether_addr_octet);

  if (priv->irq)
    {
      ret = irq_attach(priv->irq, dwxgmac_mac_isr, (void *)intf);
      if (ret < 0)
        {
#ifdef CONFIG_NET_DWXGMAC_PTP
          if (priv->ptp_ok)
            {
              ptp_clock_unregister(&priv->ptp, intf);
              priv->ptp_ok = false;
            }
#endif

          return ret;
        }
    }

  ret = netdev_lower_register(&priv->dev, NET_LL_ETHERNET);
  if (ret < 0)
    {
      if (priv->irq)
        irq_detach(priv->irq);

#ifdef CONFIG_NET_DWXGMAC_PTP
      if (priv->ptp_ok)
        {
          ptp_clock_unregister(&priv->ptp, intf);
          priv->ptp_ok = false;
        }
#endif

      return ret;
    }

  printf("XGMAC%d initialized, MAC %02x:%02x:%02x:%02x:%02x:%02x\n", intf,
        priv->dev.netdev.d_mac.ether.ether_addr_octet[0],
        priv->dev.netdev.d_mac.ether.ether_addr_octet[1],
        priv->dev.netdev.d_mac.ether.ether_addr_octet[2],
        priv->dev.netdev.d_mac.ether.ether_addr_octet[3],
        priv->dev.netdev.d_mac.ether.ether_addr_octet[4],
        priv->dev.netdev.d_mac.ether.ether_addr_octet[5]);

  return OK;
}

int xgmac_initialize(int intf)
{
  return xgmac_initialize_dma(intf, 0);
}

#ifndef CONFIG_DWXGMAC_QOS

/* Raw control of one MAC and DMA channel whose descriptor rings are owned
 * by another bus master (the TC4x DRE).  The channel is not registered as
 * a network device and its interrupts stay disabled.
 */

int xgmac_raw_initialize(int intf, uint8_t dma_ch)
{
  static const uint8_t mac[6] = {0x00, 0x03, 0x19, 0x00, 0x00, 0x00};
  uintptr_t base;
  uintptr_t dmabase;
  uint32_t q;

  if (intf >= CONFIG_DWXGMAC_NETHERNET || dma_ch >= 8)
    {
      return -EINVAL;
    }

  base = CONFIG_DWXGMAC_BASE + intf * CONFIG_DWXGMAC_MAC_STRIDE;
  dmabase = CONFIG_DWXGMAC_BASE + CONFIG_DWXGMAC_DMA_OFFSET;

  /* Match the working iLLD MAC0 configuration, but leave the MAC and DMA
   * stopped until the descriptor rings exist.
   */

  xgmac_write(FIELD_PREP(MAC_TX_CONFIGURATION_SS, 3),
              base + MAC_TX_CONFIGURATION);
  xgmac_write(MAC_RX_CONFIGURATION_DCRCC |
              MAC_RX_CONFIGURATION_GPSLCE |
              FIELD_PREP(MAC_RX_CONFIGURATION_GPSL, 1518),
              base + MAC_RX_CONFIGURATION);
  xgmac_write(MAC_PACKET_FILTER_DBF | MAC_PACKET_FILTER_SAF,
              base + MAC_PACKET_FILTER);
  xgmac_write(0, base + MAC_EXTENDED_CONFIGURATION);
  xgmac_write(MAC_ADDRESSX_HIGH_AE,
              base + MAC_ADDRESSX_HIGH(0));
  xgmac_write(((uint32_t)mac[3] << 24) |
              ((uint32_t)mac[2] << 16) |
              ((uint32_t)mac[1] << 8) |
              mac[0], base + MAC_ADDRESSX_LOW(0));
  xgmac_write(0, base + MAC_INTERRUPT_ENABLE);

  xgmac_write(0, base + MTL_OPERATION_MODE);
  xgmac_write(FIELD_PREP(MTL_TXQX_OPERATION_MODE_TQS, 7) |
              MTL_TXQX_OPERATION_MODE_TSF |
              FIELD_PREP(MTL_TXQX_OPERATION_MODE_TXQEN, 2),
              base + MTL_TXQX_OPERATION_MODE(0));
  xgmac_write(FIELD_PREP(MTL_RXQX_OPERATION_MODE_RQS, 7) |
              MTL_RXQX_OPERATION_MODE_RSF |
              MTL_RXQX_OPERATION_MODE_DIS_TCP_EF |
              MTL_RXQX_OPERATION_MODE_FUF,
              base + MTL_RXQX_OPERATION_MODE(0));
  xgmac_write(0, base + MTL_RXQX_CONTROL(0));
  xgmac_write(0, base + MTL_RXQ_DMA_MAP0);
  xgmac_write(0, base + MTL_RXQ_DMA_MAP1);
  xgmac_write(FIELD_PREP(MAC_RXQ_CTRL0_RXQ0EN, 2),
              base + MAC_RXQ_CTRL0);

  for (q = 0; q < 8; q++)
    {
      xgmac_write(MTL_QX_INTERRUPT_STATUS_TXUNFIS |
                  MTL_QX_INTERRUPT_STATUS_ABPSIS |
                  MTL_QX_INTERRUPT_STATUS_RXOVFIS,
                  base + MTL_QX_INTERRUPT_STATUS(q));
      xgmac_write(0, base + MTL_QX_INTERRUPT_ENABLE(q));
    }

  xgmac_write(DMA_CHi_CONTROL_PBLX8,
              dmabase + DMA_CHi_CONTROL(dma_ch));
  xgmac_write(FIELD_PREP(DMA_CHi_TX_CONTROL_TXPBL, 2),
              dmabase + DMA_CHi_TX_CONTROL(dma_ch));
  xgmac_write(FIELD_PREP(DMA_CHi_RX_CONTROL_RBSZ, 1536) |
              FIELD_PREP(DMA_CHi_RX_CONTROL_RXPBL, 2),
              dmabase + DMA_CHi_RX_CONTROL(dma_ch));
  xgmac_write(0, dmabase + DMA_CHi_TXDESC_LIST_LADDRESS(dma_ch));
  xgmac_write(0, dmabase + DMA_CHi_TXDESC_LIST_HADDRESS(dma_ch));
  xgmac_write(0, dmabase + DMA_CHi_RXDESC_LIST_LADDRESS(dma_ch));
  xgmac_write(0, dmabase + DMA_CHi_RXDESC_LIST_HADDRESS(dma_ch));
  xgmac_write(0, dmabase + DMA_CHi_TXDESC_TAIL_LPOINTER(dma_ch));
  xgmac_write(0, dmabase + DMA_CHi_RXDESC_TAIL_LPOINTER(dma_ch));
  xgmac_write(0, dmabase + DMA_CHi_TX_CONTROL2(dma_ch));
  xgmac_write(0, dmabase + DMA_CHi_RX_CONTROL2(dma_ch));
  xgmac_write(0, dmabase + DMA_CHi_INTERRUPT_ENABLE(dma_ch));
  xgmac_write(0xffffffff, dmabase + DMA_CHi_STATUS(dma_ch));

  return OK;
}

/* The ring owner moves the tail pointers itself, so they are not touched. */

int xgmac_raw_attach(uint8_t dma_ch, uintptr_t tx_desc,
                     uintptr_t rx_desc, uint16_t descriptor_count,
                     uint16_t rx_buffer_size)
{
  uintptr_t dmabase = CONFIG_DWXGMAC_BASE + CONFIG_DWXGMAC_DMA_OFFSET;

  if (dma_ch >= 8 || descriptor_count == 0)
    {
      return -EINVAL;
    }

  if ((xgmac_read(dmabase + DMA_CHi_TX_CONTROL(dma_ch)) &
       DMA_CHi_TX_CONTROL_ST) != 0 ||
      (xgmac_read(dmabase + DMA_CHi_RX_CONTROL(dma_ch)) &
       DMA_CHi_RX_CONTROL_SR) != 0)
    {
      return -EBUSY;
    }

  xgmac_modreg(FIELD_PREP(DMA_CHi_RX_CONTROL_RBSZ, rx_buffer_size),
               DMA_CHi_RX_CONTROL_RBSZ,
               dmabase + DMA_CHi_RX_CONTROL(dma_ch));
  xgmac_write((uint32_t)tx_desc,
              dmabase + DMA_CHi_TXDESC_LIST_LADDRESS(dma_ch));
  xgmac_write(0, dmabase + DMA_CHi_TXDESC_LIST_HADDRESS(dma_ch));
  xgmac_write((uint32_t)rx_desc,
              dmabase + DMA_CHi_RXDESC_LIST_LADDRESS(dma_ch));
  xgmac_write(0, dmabase + DMA_CHi_RXDESC_LIST_HADDRESS(dma_ch));
  xgmac_write(FIELD_PREP(DMA_CHi_TX_CONTROL2_TDRL,
                         descriptor_count - 1),
              dmabase + DMA_CHi_TX_CONTROL2(dma_ch));
  xgmac_write(FIELD_PREP(DMA_CHi_RX_CONTROL2_RDRL,
                         descriptor_count - 1),
              dmabase + DMA_CHi_RX_CONTROL2(dma_ch));
  xgmac_write(0, dmabase + DMA_CHi_INTERRUPT_ENABLE(dma_ch));
  xgmac_write(0xffffffff, dmabase + DMA_CHi_STATUS(dma_ch));

  return OK;
}

int xgmac_raw_start(int intf, uint8_t dma_ch)
{
  uintptr_t base;
  uintptr_t dmabase;

  if (intf >= CONFIG_DWXGMAC_NETHERNET || dma_ch >= 8)
    {
      return -EINVAL;
    }

  base = CONFIG_DWXGMAC_BASE + intf * CONFIG_DWXGMAC_MAC_STRIDE;
  dmabase = CONFIG_DWXGMAC_BASE + CONFIG_DWXGMAC_DMA_OFFSET;

  UP_DSB();
  xgmac_modreg(MAC_RX_CONFIGURATION_RE, MAC_RX_CONFIGURATION_RE,
               base + MAC_RX_CONFIGURATION);
  xgmac_modreg(DMA_CHi_RX_CONTROL_SR, DMA_CHi_RX_CONTROL_SR,
               dmabase + DMA_CHi_RX_CONTROL(dma_ch));
  xgmac_modreg(MAC_TX_CONFIGURATION_TE, MAC_TX_CONFIGURATION_TE,
               base + MAC_TX_CONFIGURATION);
  xgmac_modreg(DMA_CHi_TX_CONTROL_ST, DMA_CHi_TX_CONTROL_ST,
               dmabase + DMA_CHi_TX_CONTROL(dma_ch));

  return OK;
}

int xgmac_raw_stop(int intf, uint8_t dma_ch)
{
  uintptr_t base;
  uintptr_t dmabase;

  if (intf >= CONFIG_DWXGMAC_NETHERNET || dma_ch >= 8)
    {
      return -EINVAL;
    }

  base = CONFIG_DWXGMAC_BASE + intf * CONFIG_DWXGMAC_MAC_STRIDE;
  dmabase = CONFIG_DWXGMAC_BASE + CONFIG_DWXGMAC_DMA_OFFSET;

  xgmac_modreg(0, MAC_TX_CONFIGURATION_TE,
               base + MAC_TX_CONFIGURATION);
  xgmac_modreg(0, DMA_CHi_TX_CONTROL_ST,
               dmabase + DMA_CHi_TX_CONTROL(dma_ch));
  xgmac_modreg(0, MAC_RX_CONFIGURATION_RE,
               base + MAC_RX_CONFIGURATION);
  xgmac_modreg(0, DMA_CHi_RX_CONTROL_SR,
               dmabase + DMA_CHi_RX_CONTROL(dma_ch));
  UP_DSB();

  return OK;
}

#endif /* CONFIG_DWXGMAC_QOS */
