/****************************************************************************
 * arch/tricore/src/tc3x/tc3x_qspi.c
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

#include <sys/types.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/irq.h>
#include <nuttx/mutex.h>
#include <nuttx/semaphore.h>
#include <nuttx/spi/spi.h>

#include "tricore_internal.h"
#include "hardware/tc3x_qspi.h"
#include "tc3x_qspi.h"

#ifndef CONFIG_TC3X_QSPI_FSPB_HZ
#  define CONFIG_TC3X_QSPI_FSPB_HZ   100000000u
#endif

#define TC3X_QSPI_POLL_TIMEOUT        1000000u

/* GLOBALCON1.TXFM/RXFM encodings */

#define TC3X_QSPI_FIFO_COMBINED_MODE     0u
#define TC3X_QSPI_FIFO_SINGLE_MOVE_MODE  1u


struct tc3x_qspi_config_s
{
  uintptr_t base;
  uint32_t  fspb;        /* fSPB driving the QSPI module (Hz)              */
  uint8_t   bus;         /* NuttX SPI bus number                           */
  uint8_t   default_cs;  /* Default hardware SLSO index (0..15)            */
  uint8_t   mris;        /* MRST input port selector (0..7)                */
  uint16_t  srpn_tx;     /* TX service request number                      */
  uint16_t  srpn_rx;     /* RX service request number                      */
  uint16_t  srpn_err;    /* Error service request number                   */
};

struct tc3x_qspi_priv_s
{
  struct spi_dev_s                  spidev;
  const struct tc3x_qspi_config_s  *config;
  mutex_t                           lock;
  uint32_t                          frequency;
  uint32_t                          actual_freq;
  enum spi_mode_e                   mode;
  uint8_t                           nbits;
  uint8_t                           cs;
  bool                              initialized;

  sem_t                             sem_transfer;
  volatile bool                     transfer_active;
  FAR const void                   *tx_buf;
  FAR void                         *rx_buf;
  size_t                            tx_remaining;
  size_t                            rx_remaining;
  size_t                            tx_idx;
  size_t                            rx_idx;
};


static int      tc3x_qspi_lock(FAR struct spi_dev_s *dev, bool lock);
static void     tc3x_qspi_select(FAR struct spi_dev_s *dev,
                                 uint32_t devid, bool selected);
static uint32_t tc3x_qspi_setfrequency(FAR struct spi_dev_s *dev,
                                       uint32_t frequency);
static void     tc3x_qspi_setmode(FAR struct spi_dev_s *dev,
                                  enum spi_mode_e mode);
static void     tc3x_qspi_setbits(FAR struct spi_dev_s *dev, int nbits);
static uint8_t  tc3x_qspi_status(FAR struct spi_dev_s *dev, uint32_t devid);
static uint32_t tc3x_qspi_send(FAR struct spi_dev_s *dev, uint32_t wd);
#ifdef CONFIG_SPI_EXCHANGE
static void     tc3x_qspi_exchange(FAR struct spi_dev_s *dev,
                                   FAR const void *txbuffer,
                                   FAR void *rxbuffer, size_t nwords);
#else
static void     tc3x_qspi_sndblock(FAR struct spi_dev_s *dev,
                                   FAR const void *buffer, size_t nwords);
static void     tc3x_qspi_recvblock(FAR struct spi_dev_s *dev,
                                    FAR void *buffer, size_t nwords);
#endif
static int      tc3x_qspi_isr(int irq, FAR void *context, FAR void *arg);

static const struct spi_ops_s g_tc3x_qspi_ops =
{
  .lock         = tc3x_qspi_lock,
  .select       = tc3x_qspi_select,
  .setfrequency = tc3x_qspi_setfrequency,
#ifdef CONFIG_SPI_DELAY_CONTROL
  .setdelay     = NULL,
#endif
  .setmode      = tc3x_qspi_setmode,
  .setbits      = tc3x_qspi_setbits,
#ifdef CONFIG_SPI_HWFEATURES
  .hwfeatures   = NULL,
#endif
  .status       = tc3x_qspi_status,
#ifdef CONFIG_SPI_CMDDATA
  .cmddata      = NULL,
#endif
  .send         = tc3x_qspi_send,
#ifdef CONFIG_SPI_EXCHANGE
  .exchange     = tc3x_qspi_exchange,
#else
  .sndblock     = tc3x_qspi_sndblock,
  .recvblock    = tc3x_qspi_recvblock,
#endif
#ifdef CONFIG_SPI_TRIGGER
  .trigger      = NULL,
#endif
  .registercallback = NULL,
};

/* QSPI bus instances (one config struct per enabled module) ---------------*/

#ifdef CONFIG_TC3X_QSPI2

static const struct tc3x_qspi_config_s g_qspi2_config =
{
  .base       = TC3X_QSPI2_BASE,
  .fspb       = CONFIG_TC3X_QSPI_FSPB_HZ,
  .bus        = 2,
  .default_cs = CONFIG_TC3X_QSPI2_DEFAULT_CS,
  .mris       = 1,
  .srpn_tx    = CONFIG_TC3X_QSPI2_TXIRQ,
  .srpn_rx    = CONFIG_TC3X_QSPI2_RXIRQ,
  .srpn_err   = CONFIG_TC3X_QSPI2_ERIRQ,
};

static struct tc3x_qspi_priv_s g_qspi2_priv =
{
  .spidev      = { .ops = &g_tc3x_qspi_ops },
  .config      = &g_qspi2_config,
  .lock        = NXMUTEX_INITIALIZER,
  .frequency   = 1000000u,
  .actual_freq = 0u,
  .mode        = SPIDEV_MODE1,
  .nbits       = 16,
  .cs          = CONFIG_TC3X_QSPI2_DEFAULT_CS,
  .initialized = false,
};

#endif

#ifdef CONFIG_TC3X_QSPI3

static const struct tc3x_qspi_config_s g_qspi3_config =
{
  .base       = TC3X_QSPI3_BASE,
  .fspb       = CONFIG_TC3X_QSPI_FSPB_HZ,
  .bus        = 3,
  .default_cs = CONFIG_TC3X_QSPI3_DEFAULT_CS,
  .mris       = 0,
  .srpn_tx    = CONFIG_TC3X_QSPI3_TXIRQ,
  .srpn_rx    = CONFIG_TC3X_QSPI3_RXIRQ,
  .srpn_err   = CONFIG_TC3X_QSPI3_ERIRQ,
};

static struct tc3x_qspi_priv_s g_qspi3_priv =
{
  .spidev      = { .ops = &g_tc3x_qspi_ops },
  .config      = &g_qspi3_config,
  .lock        = NXMUTEX_INITIALIZER,
  .frequency   = 1000000u,
  .actual_freq = 0u,
  .mode        = SPIDEV_MODE0,
  .nbits       = 8,
  .cs          = CONFIG_TC3X_QSPI3_DEFAULT_CS,
  .initialized = false,
};

#endif

static inline uint32_t qspi_getreg(const struct tc3x_qspi_config_s *cfg,
                                   uint32_t off)
{
  return getreg32(cfg->base + off);
}

static inline void qspi_putreg(const struct tc3x_qspi_config_s *cfg,
                               uint32_t off, uint32_t v)
{
  putreg32(v, cfg->base + off);
}

static inline void qspi_modreg(const struct tc3x_qspi_config_s *cfg,
                               uint32_t off, uint32_t setbits,
                               uint32_t clrbits)
{
  modreg32(setbits, setbits | clrbits, cfg->base + off);
}

/* fSCLK = fSPB / ((Q+1) * (A+1)); A=1 (divide-by-2), 6-bit Q. */

static uint32_t qspi_compute_econ(const struct tc3x_qspi_priv_s *priv,
                                  uint32_t freq, uint32_t *out_econ)
{
  const struct tc3x_qspi_config_s *cfg = priv->config;
  uint32_t a = 1;
  uint32_t q;
  uint32_t actual;
  uint32_t econ;

  if (freq == 0)
    {
      freq = 1000000u;
    }

  q = (cfg->fspb + freq * (a + 1) - 1) / (freq * (a + 1));
  if (q == 0)
    {
      q = 1;
    }

  q -= 1;
  if (q > 63)
    {
      q = 63;            /* 6-bit field cap                              */
    }

  actual = cfg->fspb / ((q + 1) * (a + 1));

  econ = TC3X_QSPI_ECON_Q(q)
       | TC3X_QSPI_ECON_A(a)
       | TC3X_QSPI_ECON_B(0)
       | TC3X_QSPI_ECON_C(2);

  if (priv->mode == SPIDEV_MODE1 || priv->mode == SPIDEV_MODE3)
    {
      econ |= TC3X_QSPI_ECON_CPH;
    }

  if (priv->mode == SPIDEV_MODE2 || priv->mode == SPIDEV_MODE3)
    {
      econ |= TC3X_QSPI_ECON_CPOL;
    }

  *out_econ = econ;
  return actual;
}

/* Engine-driven /CS: OEN[cs]=1 (engine drives the pad), AOL[cs]=0
 * (active LOW). Engine holds idle = HIGH between BACON frames and
 * deactivates after BACON.LAST=1.
 */

static void qspi_apply_cs(const struct tc3x_qspi_priv_s *priv)
{
  const struct tc3x_qspi_config_s *cfg = priv->config;
  uint32_t ssoc = qspi_getreg(cfg, TC3X_QSPI_SSOC_OFFSET);

  ssoc |=  TC3X_QSPI_SSOC_OEN_BIT(priv->cs);
  ssoc &= ~TC3X_QSPI_SSOC_AOL_BIT(priv->cs);
  qspi_putreg(cfg, TC3X_QSPI_SSOC_OFFSET, ssoc);
}

static void qspi_reconfigure(struct tc3x_qspi_priv_s *priv)
{
  const struct tc3x_qspi_config_s *cfg = priv->config;
  uint32_t new_econ;
  uint32_t cur_econ;
  uint8_t slot = priv->cs & 0x07;   /* ECON0..7 only; SLSO N and N+8 share */

  priv->actual_freq = qspi_compute_econ(priv, priv->frequency, &new_econ);
  cur_econ = qspi_getreg(cfg, TC3X_QSPI_ECON_OFFSET(slot));

  if (cur_econ != new_econ)
    {
      qspi_putreg(cfg, TC3X_QSPI_ECON_OFFSET(slot), new_econ);
      spiinfo("QSPI%u cs=%u slot=%u mode=%d nbits=%u f=%lu actual=%lu "
              "econ=0x%08lx (write)\n",
              cfg->bus, priv->cs, slot, priv->mode, priv->nbits,
              (unsigned long)priv->frequency,
              (unsigned long)priv->actual_freq,
              (unsigned long)new_econ);
    }

  qspi_apply_cs(priv);
}

static int qspi_hw_init(struct tc3x_qspi_priv_s *priv)
{
  const struct tc3x_qspi_config_s *cfg = priv->config;
  uint32_t timeout;
  uint32_t globalcon;

  /* CLC.DISR = 0 in an EndInit-protected window, then poll DISS clear. */

  aurix_cpu_endinit_enable(false);
  qspi_modreg(cfg, TC3X_QSPI_CLC_OFFSET, 0u, TC3X_QSPI_CLC_DISR);
  aurix_cpu_endinit_enable(true);

  timeout = TC3X_QSPI_POLL_TIMEOUT;
  while (timeout--)
    {
      if (!(qspi_getreg(cfg, TC3X_QSPI_CLC_OFFSET) & TC3X_QSPI_CLC_DISS))
        {
          break;
        }
    }
  if (timeout == 0)
    {
      spierr("QSPI%u: CLC enable timeout\n", cfg->bus);
      return -ETIMEDOUT;
    }

  /* GLOBALCON: controller, EN, CLKSEL, RESETS=RUN, TQ=0, EXPECT=15 (max
   * receive-expect timeout so the engine doesn't latch a sticky error
   * while software queues the next BACONENTRY in a chained transfer —
   * see Zephyr aurix driver commit 72cb3a18).
   */

  globalcon = TC3X_QSPI_GLOBALCON_TQ(0)
            | TC3X_QSPI_GLOBALCON_EXPECT(15)
            | TC3X_QSPI_GLOBALCON_MS_MASTER
            | TC3X_QSPI_GLOBALCON_EN
            | TC3X_QSPI_GLOBALCON_CLKSEL
            | TC3X_QSPI_GLOBALCON_RESETS_RUN;
  qspi_putreg(cfg, TC3X_QSPI_GLOBALCON_OFFSET, globalcon);

  qspi_putreg(cfg, TC3X_QSPI_GLOBALCON1_OFFSET, 0u);  /* single FIFO entry */

  qspi_putreg(cfg, TC3X_QSPI_PISEL_OFFSET,
              TC3X_QSPI_PISEL_MRIS(cfg->mris));

  qspi_reconfigure(priv);

  qspi_putreg(cfg, TC3X_QSPI_FLAGSCLEAR_OFFSET,
              TC3X_QSPI_FLAGSCLEAR_TXC |
              TC3X_QSPI_FLAGSCLEAR_RXC |
              TC3X_QSPI_FLAGSCLEAR_USRC |
              TC3X_QSPI_FLAGSCLEAR_ERRORCLEAR_MASK);

  nxsem_init(&priv->sem_transfer, 0, 0);

  irq_attach(cfg->srpn_tx, tc3x_qspi_isr, priv);
  irq_attach(cfg->srpn_rx, tc3x_qspi_isr, priv);
  irq_attach(cfg->srpn_err, tc3x_qspi_isr, priv);

  up_enable_irq(cfg->srpn_tx);
  up_enable_irq(cfg->srpn_rx);
  up_enable_irq(cfg->srpn_err);

  priv->initialized = true;
  spiinfo("QSPI%u initialized base=0x%08lx fSPB=%lu Hz\n",
          cfg->bus, (unsigned long)cfg->base, (unsigned long)cfg->fspb);

  return OK;
}

/* Common BACON fields shared by every frame of a transfer */

static inline uint32_t qspi_bacon_base(const struct tc3x_qspi_priv_s *priv)
{
  return TC3X_QSPI_BACON_CS(priv->cs)
       | TC3X_QSPI_BACON_DL(priv->nbits)
       | TC3X_QSPI_BACON_MSB
       | (1u << TC3X_QSPI_BACON_LPRE_SHIFT)
       | TC3X_QSPI_BACON_LEAD(4)
       | (1u << TC3X_QSPI_BACON_TPRE_SHIFT)
       | TC3X_QSPI_BACON_TRAIL(4)
       | (2u << TC3X_QSPI_BACON_IPRE_SHIFT)
       | TC3X_QSPI_BACON_IDLE(4);
}

static void qspi_drain_rx(const struct tc3x_qspi_config_s *cfg)
{
  uint32_t timeout;
  uint32_t status;

  timeout = 16;
  while (timeout--)
    {
      status = qspi_getreg(cfg, TC3X_QSPI_STATUS_OFFSET);
      if (((status & TC3X_QSPI_STATUS_RXFIFOLEVEL_MASK) >>
            TC3X_QSPI_STATUS_RXFIFOLEVEL_SHIFT) == 0)
        {
          break;
        }

      (void)qspi_getreg(cfg, TC3X_QSPI_RXEXIT_OFFSET);
    }
}

static void qspi_isr_txload(struct tc3x_qspi_priv_s *priv)
{
  const struct tc3x_qspi_config_s *cfg = priv->config;
  uint32_t bacon;
  uint32_t tx;
  bool last = (priv->tx_remaining == 1u);

  if (priv->tx_buf == NULL)
    {
      tx = 0xffffffffu;
    }
  else if (priv->nbits <= 8)
    {
      tx = ((FAR const uint8_t *)priv->tx_buf)[priv->tx_idx];
    }
  else if (priv->nbits <= 16)
    {
      tx = ((FAR const uint16_t *)priv->tx_buf)[priv->tx_idx];
    }
  else
    {
      tx = ((FAR const uint32_t *)priv->tx_buf)[priv->tx_idx];
    }

  bacon = qspi_bacon_base(priv) | (last ? TC3X_QSPI_BACON_LAST : 0u);

  qspi_putreg(cfg, TC3X_QSPI_BACONENTRY_OFFSET, bacon);
  qspi_putreg(cfg, TC3X_QSPI_DATAENTRY_OFFSET(0), tx);

  priv->tx_idx++;
  priv->tx_remaining--;
}

static void qspi_isr_rxread(struct tc3x_qspi_priv_s *priv)
{
  const struct tc3x_qspi_config_s *cfg = priv->config;
  uint32_t rx = qspi_getreg(cfg, TC3X_QSPI_RXEXIT_OFFSET);

  if (priv->rx_buf != NULL)
    {
      if (priv->nbits <= 8)
        {
          ((FAR uint8_t *)priv->rx_buf)[priv->rx_idx] = (uint8_t)rx;
        }
      else if (priv->nbits <= 16)
        {
          ((FAR uint16_t *)priv->rx_buf)[priv->rx_idx] = (uint16_t)rx;
        }
      else
        {
          ((FAR uint32_t *)priv->rx_buf)[priv->rx_idx] = rx;
        }
    }

  priv->rx_idx++;
  priv->rx_remaining--;
}

static int tc3x_qspi_isr(int irq, FAR void *context, FAR void *arg)
{
  struct tc3x_qspi_priv_s *priv = (struct tc3x_qspi_priv_s *)arg;
  const struct tc3x_qspi_config_s *cfg = priv->config;
  uint32_t status;

  UNUSED(irq);
  UNUSED(context);

  status = qspi_getreg(cfg, TC3X_QSPI_STATUS_OFFSET);

  if (status & TC3X_QSPI_STATUS_TXF)
    {
      qspi_putreg(cfg, TC3X_QSPI_FLAGSCLEAR_OFFSET, TC3X_QSPI_FLAGSCLEAR_TXC);
      if (priv->tx_remaining > 0u)
        {
          qspi_isr_txload(priv);
        }
    }

  if (status & TC3X_QSPI_STATUS_RXF)
    {
      qspi_putreg(cfg, TC3X_QSPI_FLAGSCLEAR_OFFSET, TC3X_QSPI_FLAGSCLEAR_RXC);
      if (priv->rx_remaining > 0u)
        {
          qspi_isr_rxread(priv);
        }
    }

  if (status & TC3X_QSPI_STATUS_ERRORFLAGS_MASK)
    {
      spierr("QSPI%u: error flags=0x%03lx\n", cfg->bus,
             (unsigned long)(status & TC3X_QSPI_STATUS_ERRORFLAGS_MASK));
      qspi_putreg(cfg, TC3X_QSPI_FLAGSCLEAR_OFFSET,
                  TC3X_QSPI_FLAGSCLEAR_ERRORCLEAR_MASK);
    }

  if (priv->transfer_active &&
      priv->tx_remaining == 0u && priv->rx_remaining == 0u)
    {
      priv->transfer_active = false;
      nxsem_post(&priv->sem_transfer);
    }

  return OK;
}

static int tc3x_qspi_lock(FAR struct spi_dev_s *dev, bool lock)
{
  struct tc3x_qspi_priv_s *priv = (struct tc3x_qspi_priv_s *)dev;
  return lock ? nxmutex_lock(&priv->lock) : nxmutex_unlock(&priv->lock);
}

static void tc3x_qspi_select(FAR struct spi_dev_s *dev, uint32_t devid,
                             bool selected)
{
  struct tc3x_qspi_priv_s *priv = (struct tc3x_qspi_priv_s *)dev;
  const struct tc3x_qspi_config_s *cfg = priv->config;
  uint8_t cs = (uint8_t)(SPIDEVID_INDEX(devid) & 0x0f);
  uint32_t ssoc;

  UNUSED(selected);

  if (cs != priv->cs)
    {
      ssoc = qspi_getreg(cfg, TC3X_QSPI_SSOC_OFFSET);
      ssoc &= ~TC3X_QSPI_SSOC_OEN_BIT(priv->cs);
      qspi_putreg(cfg, TC3X_QSPI_SSOC_OFFSET, ssoc);
      priv->cs = cs;
    }

  qspi_reconfigure(priv);
}

static uint32_t tc3x_qspi_setfrequency(FAR struct spi_dev_s *dev,
                                       uint32_t frequency)
{
  struct tc3x_qspi_priv_s *priv = (struct tc3x_qspi_priv_s *)dev;
  uint32_t unused_econ;

  if (priv->frequency == frequency && priv->actual_freq != 0)
    {
      return priv->actual_freq;
    }

  priv->frequency = frequency;
  priv->actual_freq = qspi_compute_econ(priv, frequency, &unused_econ);
  return priv->actual_freq;
}

static void tc3x_qspi_setmode(FAR struct spi_dev_s *dev,
                              enum spi_mode_e mode)
{
  struct tc3x_qspi_priv_s *priv = (struct tc3x_qspi_priv_s *)dev;

  if (priv->mode == mode)
    {
      return;
    }
  priv->mode = mode;
}

static void tc3x_qspi_setbits(FAR struct spi_dev_s *dev, int nbits)
{
  struct tc3x_qspi_priv_s *priv = (struct tc3x_qspi_priv_s *)dev;
  if (nbits < 2 || nbits > 32)
    {
      spierr("QSPI: invalid nbits=%d (allowed 2..32)\n", nbits);
      return;
    }
  priv->nbits = (uint8_t)nbits;
}

static uint8_t tc3x_qspi_status(FAR struct spi_dev_s *dev, uint32_t devid)
{
  UNUSED(dev);
  UNUSED(devid);
  return SPI_STATUS_PRESENT;
}

static uint32_t tc3x_qspi_send(FAR struct spi_dev_s *dev, uint32_t wd)
{
  uint32_t rx = 0u;

  tc3x_qspi_exchange(dev, &wd, &rx, 1u);

  return rx;
}

#ifdef CONFIG_SPI_EXCHANGE
/* One SPI_EXCHANGE = one CS-held block. LAST=0 on the first nwords-1
 * entries (engine keeps SLSO asserted in EXPECT state); LAST=1 only on
 * the final entry (engine deactivates SLSO at the end of the block).
 */

static void tc3x_qspi_exchange(FAR struct spi_dev_s *dev,
                               FAR const void *txbuffer,
                               FAR void *rxbuffer, size_t nwords)
{
  struct tc3x_qspi_priv_s *priv = (struct tc3x_qspi_priv_s *)dev;
  const struct tc3x_qspi_config_s *cfg = priv->config;
  irqstate_t irqflags;
  uint32_t gc1;

  if (nwords == 0)
    {
      return;
    }

  irqflags = enter_critical_section();

  qspi_drain_rx(cfg);

  qspi_putreg(cfg, TC3X_QSPI_FLAGSCLEAR_OFFSET,
              TC3X_QSPI_FLAGSCLEAR_TXC |
              TC3X_QSPI_FLAGSCLEAR_RXC |
              TC3X_QSPI_FLAGSCLEAR_USRC |
              TC3X_QSPI_FLAGSCLEAR_ERRORCLEAR_MASK);

  priv->tx_buf       = txbuffer;
  priv->rx_buf       = rxbuffer;
  priv->tx_remaining = nwords;
  priv->rx_remaining = nwords;
  priv->tx_idx       = 0u;
  priv->rx_idx       = 0u;

  gc1 = (TC3X_QSPI_FIFO_SINGLE_MOVE_MODE << TC3X_QSPI_GLOBALCON1_RXFM_SHIFT)
      | (TC3X_QSPI_FIFO_COMBINED_MODE << TC3X_QSPI_GLOBALCON1_TXFM_SHIFT)
      | TC3X_QSPI_GLOBALCON1_RXEN;
  qspi_putreg(cfg, TC3X_QSPI_GLOBALCON1_OFFSET, gc1);

  qspi_isr_txload(priv);
  priv->transfer_active = true;

  qspi_modreg(cfg, TC3X_QSPI_GLOBALCON1_OFFSET,
              TC3X_QSPI_GLOBALCON1_TXEN, 0u);

  leave_critical_section(irqflags);

  if (nxsem_tickwait_uninterruptible(&priv->sem_transfer, SEC2TICK(2)) < 0)
    {
      spierr("QSPI%u: transfer timeout, tx_remaining=%zu rx_remaining=%zu\n",
             cfg->bus, priv->tx_remaining, priv->rx_remaining);
    }

  priv->transfer_active = false;
  qspi_putreg(cfg, TC3X_QSPI_GLOBALCON1_OFFSET, 0u);
}
#else
static void tc3x_qspi_sndblock(FAR struct spi_dev_s *dev,
                               FAR const void *buffer, size_t nwords)
{
  tc3x_qspi_exchange(dev, buffer, NULL, nwords);
}

static void tc3x_qspi_recvblock(FAR struct spi_dev_s *dev,
                                FAR void *buffer, size_t nwords)
{
  tc3x_qspi_exchange(dev, NULL, buffer, nwords);
}
#endif

FAR struct spi_dev_s *tc3x_qspibus_initialize(int bus)
{
  struct tc3x_qspi_priv_s *priv = NULL;
  int ret;

  switch (bus)
    {
#ifdef CONFIG_TC3X_QSPI2
      case 2:
        priv = &g_qspi2_priv;
        break;
#endif
#ifdef CONFIG_TC3X_QSPI3
      case 3:
        priv = &g_qspi3_priv;
        break;
#endif
      default:
        spierr("QSPI: bus %d not enabled\n", bus);
        return NULL;
    }

  if (priv->initialized)
    {
      return &priv->spidev;
    }

  ret = qspi_hw_init(priv);
  if (ret < 0)
    {
      spierr("QSPI%d: hw_init failed: %d\n", bus, ret);
      return NULL;
    }

  return &priv->spidev;
}
