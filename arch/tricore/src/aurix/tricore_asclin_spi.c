/****************************************************************************
 * arch/tricore/src/aurix/tricore_asclin_spi.c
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

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/types.h>
#include <stdint.h>
#include <stdbool.h>
#include <assert.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/irq.h>
#include <nuttx/mutex.h>
#include <nuttx/semaphore.h>
#include <nuttx/spinlock.h>
#include <nuttx/spi/spi.h>

#include "tricore_internal.h"
#include "tricore_asclin.h"
#include "tricore_asclin_spi.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define ASCLIN_SPI_INW_2            (2u << ASCLIN_TXFIFOCON_INW_SHIFT)
#define ASCLIN_SPI_OUTW_2           (2u << ASCLIN_RXFIFOCON_OUTW_SHIFT)

#if defined(CONFIG_ARCH_CHIP_FAMILY_TC3X)
/* FLAGSCLEAR bit 10 (TFE) is reserved on TC3xx */

#  define ASCLIN_SPI_FLAGSCLEAR_ALL (ASCLIN_FLAGSCLEAR_ALL & \
                                     ~ASCLIN_FLAGSCLEAR_TFEC)
#else
#  define ASCLIN_SPI_FLAGSCLEAR_ALL ASCLIN_FLAGSCLEAR_ALL
#endif

#define ASCLIN_SPI_FREQUENCY        CONFIG_TRICORE_ASCLIN_SPI_FREQUENCY

#ifdef CONFIG_TRICORE_ASCLIN_SPI_LOOPBACK
#  define ASCLIN_SPI_LOOPBACK       true
#else
#  define ASCLIN_SPI_LOOPBACK       false
#endif

#define SPI_POLL_TIMEOUT            1000000u
#define SPI_IRQ_TIMEOUT_MS          1000u

#define SPI_OVERSAMPLING_DEFAULT    16u
#define SPI_OVERSAMPLING_MIN        4u

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct aurix_spi_config_s
{
  uintptr_t base;
  uint32_t  fclk;
  uint8_t   clk_src;
  uint8_t   bus;        /* SPI bus number passed to the board hooks */
  uint8_t   asclin;     /* ASCLIN instance */
  bool      loopback;
};

struct aurix_spi_priv_s
{
  struct spi_dev_s                 spidev;
  const struct aurix_spi_config_s *config;
  mutex_t                          lock;
  spinlock_t                       slock;
  sem_t                            done;
  uint32_t                         frequency;
  uint32_t                         actual_freq;
  enum spi_mode_e                  mode;
  int                              nbits;
  uint8_t                          rx_alti;
  bool                             initialized;
  bool                             completed;
  bool                             faulted;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int      aurix_spi_lock(FAR struct spi_dev_s *dev, bool lock);
static void     aurix_spi_select(FAR struct spi_dev_s *dev, uint32_t devid,
                                 bool selected);
static uint32_t aurix_spi_setfrequency(FAR struct spi_dev_s *dev,
                                       uint32_t frequency);
static void     aurix_spi_setmode(FAR struct spi_dev_s *dev,
                                  enum spi_mode_e mode);
static void     aurix_spi_setbits(FAR struct spi_dev_s *dev, int nbits);
static uint8_t  aurix_spi_status(FAR struct spi_dev_s *dev, uint32_t devid);
static uint32_t aurix_spi_send(FAR struct spi_dev_s *dev, uint32_t wd);
static int      spi_interrupt(int irq, void *context, void *arg);
#ifdef CONFIG_SPI_EXCHANGE
static void     aurix_spi_exchange(FAR struct spi_dev_s *dev,
                                   FAR const void *txbuffer,
                                   FAR void *rxbuffer, size_t nwords);
#else
static void     aurix_spi_sndblock(FAR struct spi_dev_s *dev,
                                   FAR const void *buffer, size_t nwords);
static void     aurix_spi_recvblock(FAR struct spi_dev_s *dev,
                                    FAR void *buffer, size_t nwords);
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct spi_ops_s g_asclin_spi_ops =
{
  .lock         = aurix_spi_lock,
  .select       = aurix_spi_select,
  .setfrequency = aurix_spi_setfrequency,
#ifdef CONFIG_SPI_DELAY_CONTROL
  .setdelay     = NULL,
#endif
  .setmode      = aurix_spi_setmode,
  .setbits      = aurix_spi_setbits,
#ifdef CONFIG_SPI_HWFEATURES
  .hwfeatures   = NULL,
#endif
  .status       = aurix_spi_status,
#ifdef CONFIG_SPI_CMDDATA
  .cmddata      = NULL,
#endif
  .send         = aurix_spi_send,
#ifdef CONFIG_SPI_EXCHANGE
  .exchange     = aurix_spi_exchange,
#else
  .sndblock     = aurix_spi_sndblock,
  .recvblock    = aurix_spi_recvblock,
#endif
#ifdef CONFIG_SPI_TRIGGER
  .trigger      = NULL,
#endif
  .registercallback = NULL,
};

/* TC3x: bus number equals the ASCLIN instance */

#ifdef CONFIG_TC3X_ASCLIN1_SPI
static const struct aurix_spi_config_s g_spi1_config =
{
  .base     = TRICORE_ASCLIN_BASE(1),
  .fclk     = CONFIG_TRICORE_ASCLINF_FREQUENCY,
  .clk_src  = ASCLIN_CSR_CLKSEL_FASCLINF,
  .bus      = 1,
  .asclin   = 1,
  .loopback = ASCLIN_SPI_LOOPBACK,
};

static struct aurix_spi_priv_s g_spi1_priv =
{
  .spidev      =
  {
    .ops       = &g_asclin_spi_ops,
  },
  .config      = &g_spi1_config,
  .lock        = NXMUTEX_INITIALIZER,
  .slock       = SP_UNLOCKED,
  .done        = SEM_INITIALIZER(0),
  .frequency   = ASCLIN_SPI_FREQUENCY,
  .mode        = SPIDEV_MODE0,
  .nbits       = 8,
};
#endif

#ifdef CONFIG_TC3X_ASCLIN2_SPI
static const struct aurix_spi_config_s g_spi2_config =
{
  .base     = TRICORE_ASCLIN_BASE(2),
  .fclk     = CONFIG_TRICORE_ASCLINF_FREQUENCY,
  .clk_src  = ASCLIN_CSR_CLKSEL_FASCLINF,
  .bus      = 2,
  .asclin   = 2,
  .loopback = ASCLIN_SPI_LOOPBACK,
};

static struct aurix_spi_priv_s g_spi2_priv =
{
  .spidev      =
  {
    .ops       = &g_asclin_spi_ops,
  },
  .config      = &g_spi2_config,
  .lock        = NXMUTEX_INITIALIZER,
  .slock       = SP_UNLOCKED,
  .done        = SEM_INITIALIZER(0),
  .frequency   = ASCLIN_SPI_FREQUENCY,
  .mode        = SPIDEV_MODE0,
  .nbits       = 8,
};
#endif

#ifdef CONFIG_TC3X_ASCLIN3_SPI
static const struct aurix_spi_config_s g_spi3_config =
{
  .base     = TRICORE_ASCLIN_BASE(3),
  .fclk     = CONFIG_TRICORE_ASCLINF_FREQUENCY,
  .clk_src  = ASCLIN_CSR_CLKSEL_FASCLINF,
  .bus      = 3,
  .asclin   = 3,
  .loopback = ASCLIN_SPI_LOOPBACK,
};

static struct aurix_spi_priv_s g_spi3_priv =
{
  .spidev      =
  {
    .ops       = &g_asclin_spi_ops,
  },
  .config      = &g_spi3_config,
  .lock        = NXMUTEX_INITIALIZER,
  .slock       = SP_UNLOCKED,
  .done        = SEM_INITIALIZER(0),
  .frequency   = ASCLIN_SPI_FREQUENCY,
  .mode        = SPIDEV_MODE0,
  .nbits       = 8,
};
#endif

/* TC4x: ASCLIN3 is SPI bus 0 */

#ifdef CONFIG_TC4X_ASCLIN3_SPI
static const struct aurix_spi_config_s g_spi0_config =
{
  .base     = TRICORE_ASCLIN_BASE(3),
  .fclk     = CONFIG_TRICORE_ASCLINF_FREQUENCY,
  .clk_src  = ASCLIN_CSR_CLKSEL_FASCLINF,
  .bus      = 0,
  .asclin   = 3,
  .loopback = ASCLIN_SPI_LOOPBACK,
};

static struct aurix_spi_priv_s g_spi0_priv =
{
  .spidev      =
  {
    .ops       = &g_asclin_spi_ops,
  },
  .config      = &g_spi0_config,
  .lock        = NXMUTEX_INITIALIZER,
  .slock       = SP_UNLOCKED,
  .done        = SEM_INITIALIZER(0),
  .frequency   = ASCLIN_SPI_FREQUENCY,
  .mode        = SPIDEV_MODE0,
  .nbits       = 8,
};
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static inline uint32_t spi_getreg(const struct aurix_spi_config_s *cfg,
                                  uint32_t offset)
{
  return getreg32(cfg->base + offset);
}

static inline void spi_putreg(const struct aurix_spi_config_s *cfg,
                              uint32_t offset, uint32_t value)
{
  putreg32(value, cfg->base + offset);
}

static int spi_wait_clk(const struct aurix_spi_config_s *cfg, bool on)
{
  uint32_t timeout;

  for (timeout = SPI_POLL_TIMEOUT; timeout > 0; timeout--)
    {
      if (!!(spi_getreg(cfg, ASCLIN_CSR_OFFSET) & ASCLIN_CSR_CON) == on)
        {
          return OK;
        }
    }

  spierr("ERROR: ASCLIN%d clock wait timeout (expected %s)\n",
         cfg->asclin, on ? "ON" : "OFF");
  return -ETIMEDOUT;
}

static int spi_set_clk(const struct aurix_spi_config_s *cfg, uint8_t clksel)
{
  spi_putreg(cfg, ASCLIN_CSR_OFFSET, clksel);
  return spi_wait_clk(cfg, clksel != ASCLIN_CSR_CLKSEL_NONE);
}

/* BAUDRATE = fA * NUM / ((PRESCALER + 1) * DEN * OVERSAMPLING), NUM <= DEN.
 * Returns the achieved frequency, or 0 if no divider combination fits.
 */

static uint32_t spi_compute_baudrate(const struct aurix_spi_config_s *cfg,
                                     uint32_t freq)
{
  uint32_t ovs = SPI_OVERSAMPLING_DEFAULT;
  uint32_t best_pre = 0;
  uint32_t best_num = 0;
  uint32_t best_den = 0;
  uint32_t best_err = UINT32_MAX;
  uint32_t pre;
  uint32_t den;
  uint32_t target;

  if (freq == 0)
    {
      freq = 1;
    }
  else if (freq > cfg->fclk / SPI_OVERSAMPLING_MIN)
    {
      freq = cfg->fclk / SPI_OVERSAMPLING_MIN;
    }

  /* Even oversampling keeps SCLK symmetrical; the SPI maximum is fA / 4 */

  if (freq > cfg->fclk / ovs)
    {
      ovs = (cfg->fclk / freq) & ~1u;
      if (ovs < SPI_OVERSAMPLING_MIN)
        {
          ovs = SPI_OVERSAMPLING_MIN;
        }
    }

  target = freq * ovs;

  for (pre = 0; pre < 4096; pre++)
    {
      uint32_t fpd = cfg->fclk / (pre + 1);

      if (fpd < target)
        {
          break;
        }

      for (den = 1; den <= 4095; den++)
        {
          uint64_t num64 = ((uint64_t)target * den + fpd / 2) / fpd;
          uint32_t actual;
          uint32_t err;

          if (num64 == 0 || num64 > den)
            {
              continue;
            }

          actual = (uint32_t)(((uint64_t)fpd * num64) / den / ovs);
          err    = actual > freq ? actual - freq : freq - actual;

          if (err < best_err)
            {
              best_err = err;
              best_pre = pre;
              best_num = (uint32_t)num64;
              best_den = den;

              if (err == 0)
                {
                  goto found;
                }
            }
        }

      if (best_err < freq / 1000)
        {
          break;
        }
    }

found:
  if (best_den == 0)
    {
      spierr("ERROR: no baud divider for %lu Hz\n", (unsigned long)freq);
      return 0;
    }

  /* SAMPLEPOINT + 1 is the first SCLK half period in ticks */

  spi_putreg(cfg, ASCLIN_BITCON_OFFSET,
             (best_pre << ASCLIN_BITCON_PRESCALER_SHIFT) |
             ((ovs - 1) << ASCLIN_BITCON_OVERSAMPLING_SHIFT) |
             ((ovs / 2 - 1) << ASCLIN_BITCON_SAMPLEPOINT_SHIFT));

  spi_putreg(cfg, ASCLIN_BRG_OFFSET, ASCLIN_BRG_VAL(best_num, best_den));

  spiinfo("SPI baud: req=%lu pre=%lu num=%lu den=%lu ovs=%lu\n",
          (unsigned long)freq, (unsigned long)best_pre,
          (unsigned long)best_num, (unsigned long)best_den,
          (unsigned long)ovs);

  return (uint32_t)(((uint64_t)(cfg->fclk / (best_pre + 1)) * best_num) /
                    ((uint64_t)best_den * ovs));
}

/* Program all clock-gated registers.  The caller must have CSR.CLKSEL = 0. */

static int spi_configure(struct aurix_spi_priv_s *priv)
{
  const struct aurix_spi_config_s *cfg = priv->config;
  bool wide = priv->nbits > 8;
  uint32_t actual;
  uint32_t reg;

  actual = spi_compute_baudrate(cfg, priv->frequency);
  if (actual == 0)
    {
      return -EINVAL;
    }

  priv->actual_freq = actual;

  /* LEAD must be non-zero in 4-wire SPI mode */

  spi_putreg(cfg, ASCLIN_FRAMECON_OFFSET,
             ASCLIN_FRAMECON_MODE_SPI |
             ASCLIN_FRAMECON_MSB |
             (1u << ASCLIN_FRAMECON_LEAD_SHIFT) |
             (1u << ASCLIN_FRAMECON_STOP_SHIFT) |
             (1u << ASCLIN_FRAMECON_IDLE_SHIFT));

  spi_putreg(cfg, ASCLIN_DATCON_OFFSET, ASCLIN_DATCON_DATLEN(priv->nbits));

  /* SPOL = 1: SLSO idle high.  Glitch filter (DEPTH) stays off in SPI. */

  reg = (priv->rx_alti & ASCLIN_IOCR_ALTI_MASK) | ASCLIN_IOCR_SPOL;

  if (priv->mode == SPIDEV_MODE2 || priv->mode == SPIDEV_MODE3)
    {
      reg |= ASCLIN_IOCR_CPOL;
    }

  if (cfg->loopback)
    {
      reg |= ASCLIN_IOCR_LB;
    }

  spi_putreg(cfg, ASCLIN_IOCR_OFFSET, reg);

  spi_putreg(cfg, ASCLIN_TXFIFOCON_OFFSET,
             ASCLIN_TXFIFOCON_FLUSH | ASCLIN_TXFIFOCON_ENO |
             ASCLIN_TXFIFOCON_FM_COMBINED |
             (wide ? ASCLIN_SPI_INW_2 : ASCLIN_TXFIFOCON_INW_1));

  spi_putreg(cfg, ASCLIN_RXFIFOCON_OFFSET,
             ASCLIN_RXFIFOCON_FLUSH | ASCLIN_RXFIFOCON_ENI |
             (wide ? ASCLIN_SPI_OUTW_2 : ASCLIN_RXFIFOCON_OUTW_1));

  spi_putreg(cfg, ASCLIN_FLAGSENABLE_OFFSET, 0);
  spi_putreg(cfg, ASCLIN_FLAGSCLEAR_OFFSET, ASCLIN_SPI_FLAGSCLEAR_ALL);

  return OK;
}

static int spi_reconfigure(struct aurix_spi_priv_s *priv)
{
  const struct aurix_spi_config_s *cfg = priv->config;
  int ret;

  ret = spi_set_clk(cfg, ASCLIN_CSR_CLKSEL_NONE);
  if (ret < 0)
    {
      return ret;
    }

  ret = spi_configure(priv);

  /* Always restore the clock, even if the divider search failed */

  spi_set_clk(cfg, cfg->clk_src);
  return ret;
}

static int spi_hw_init(struct aurix_spi_priv_s *priv)
{
  const struct aurix_spi_config_s *cfg = priv->config;
  uint32_t timeout;
  int ret;

#ifdef CONFIG_ARCH_CHIP_FAMILY_TC3X
  /* CLC is ENDINIT protected on TC3xx */

  aurix_cpu_endinit_enable(false);
  putreg32(0, cfg->base + ASCLIN_CLC_OFFSET);
  aurix_cpu_endinit_enable(true);
#else
  putreg32(0, cfg->base + ASCLIN_CLC_OFFSET);
#endif

  for (timeout = SPI_POLL_TIMEOUT; timeout > 0; timeout--)
    {
      if (!(spi_getreg(cfg, ASCLIN_CLC_OFFSET) & ASCLIN_CLC_DISS))
        {
          break;
        }
    }

  if (timeout == 0)
    {
      spierr("ERROR: ASCLIN%d module enable timeout\n", cfg->asclin);
      return -ETIMEDOUT;
    }

  if (cfg->loopback)
    {
      priv->rx_alti = ASCLIN_IOCR_ALTI_A;
    }
  else
    {
      ret = board_aurix_setup_asclin_spi_pin(cfg->bus);
      if (ret < 0)
        {
          spierr("ERROR: SPI bus %d pin setup failed: %d\n", cfg->bus, ret);
          return ret;
        }

      priv->rx_alti = (uint8_t)ret;
    }

  ret = spi_set_clk(cfg, ASCLIN_CSR_CLKSEL_NONE);
  if (ret < 0)
    {
      return ret;
    }

#ifdef CONFIG_ARCH_CHIP_FAMILY_TC3X
  /* Enter INIT and pulse the clock before selecting SPI mode */

  spi_putreg(cfg, ASCLIN_FRAMECON_OFFSET, ASCLIN_FRAMECON_MODE_INIT);

  ret = spi_set_clk(cfg, cfg->clk_src);
  if (ret < 0)
    {
      return ret;
    }

  ret = spi_set_clk(cfg, ASCLIN_CSR_CLKSEL_NONE);
  if (ret < 0)
    {
      return ret;
    }
#endif

  ret = spi_configure(priv);
  if (ret < 0)
    {
      return ret;
    }

  ret = spi_set_clk(cfg, cfg->clk_src);
  if (ret < 0)
    {
      return ret;
    }

  /* TC uses the extended-error IRQ, not the TX FIFO IRQ. */

  up_disable_irq(TRICORE_ASCLIN_ERIRQ(cfg->asclin));
  ret = irq_attach(TRICORE_ASCLIN_ERIRQ(cfg->asclin), spi_interrupt, priv);
  if (ret < 0)
    {
      spierr("ERROR: ASCLIN%d IRQ attach failed: %d\n", cfg->asclin, ret);
      spi_set_clk(cfg, ASCLIN_CSR_CLKSEL_NONE);
      return ret;
    }

  priv->initialized = true;
  spiinfo("ASCLIN%d SPI bus %d initialized (base=0x%08lx freq=%lu lb=%d)\n",
          cfg->asclin, cfg->bus, (unsigned long)cfg->base,
          (unsigned long)priv->actual_freq, cfg->loopback);

  return OK;
}

static int spi_interrupt(int irq, void *context, void *arg)
{
  struct aurix_spi_priv_s *priv = arg;
  const struct aurix_spi_config_s *cfg = priv->config;
  irqstate_t flags;
  uint32_t pending;

  flags = spin_lock_irqsave(&priv->slock);
  pending = spi_getreg(cfg, ASCLIN_FLAGS_OFFSET) &
            spi_getreg(cfg, ASCLIN_FLAGSENABLE_OFFSET);

  if ((pending & ASCLIN_FLAGS_TC) != 0)
    {
      spi_putreg(cfg, ASCLIN_FLAGSENABLE_OFFSET, 0);
      spi_putreg(cfg, ASCLIN_FLAGSCLEAR_OFFSET, ASCLIN_FLAGSCLEAR_TCC);
      priv->completed = true;
      nxsem_post(&priv->done);
    }

  spin_unlock_irqrestore(&priv->slock, flags);
  return OK;
}

static int spi_exchange_word(struct aurix_spi_priv_s *priv,
                             uint32_t txword, uint32_t *rxword)
{
  const struct aurix_spi_config_s *cfg = priv->config;
  irqstate_t flags;
  uint32_t timeout;
  int ret;

  if (up_interrupt_context())
    {
      spierr("ERROR: ASCLIN SPI requires thread context\n");
      return -EPERM;
    }

  flags = spin_lock_irqsave(&priv->slock);
  if (!priv->initialized || priv->faulted || priv->actual_freq == 0)
    {
      spin_unlock_irqrestore(&priv->slock, flags);
      spierr("ERROR: ASCLIN%d SPI unavailable\n", cfg->asclin);
      return -EIO;
    }

  /* Allow the frame time plus scheduling/interrupt latency. */

  timeout = MSEC2TICK(SPI_IRQ_TIMEOUT_MS +
              ((priv->nbits + 3u) * 1000u + priv->actual_freq - 1u) /
              priv->actual_freq);

  nxsem_reset(&priv->done, 0);
  priv->completed = false;
  spi_putreg(cfg, ASCLIN_FLAGSENABLE_OFFSET, 0);
  spi_putreg(cfg, ASCLIN_FLAGSCLEAR_OFFSET, ASCLIN_FLAGSCLEAR_TCC);

  /* Enabling the SRC clears pending requests, so do it before starting. */

  up_enable_irq(TRICORE_ASCLIN_ERIRQ(cfg->asclin));
  spi_putreg(cfg, ASCLIN_FLAGSENABLE_OFFSET, ASCLIN_FLAGSENABLE_TCE);
  spi_putreg(cfg, ASCLIN_TXDATA_OFFSET, txword);
  spin_unlock_irqrestore(&priv->slock, flags);

  ret = nxsem_tickwait_uninterruptible(&priv->done, timeout);

  flags = spin_lock_irqsave(&priv->slock);
  spi_putreg(cfg, ASCLIN_FLAGSENABLE_OFFSET, 0);
  up_disable_irq(TRICORE_ASCLIN_ERIRQ(cfg->asclin));

  /* Completion may race with the semaphore timeout. */

  if (priv->completed)
    {
      *rxword = spi_getreg(cfg, ASCLIN_RXDATA_OFFSET);
      ret = OK;
    }
  else
    {
      ret = ret < 0 ? ret : -EIO;
      priv->faulted = true;
    }

  spin_unlock_irqrestore(&priv->slock, flags);

  if (ret < 0)
    {
      spierr("ERROR: ASCLIN%d SPI transfer failed: %d; restart required\n",
             cfg->asclin, ret);

      /* Do not let a late frame completion satisfy a subsequent transfer. */

      spi_set_clk(cfg, ASCLIN_CSR_CLKSEL_NONE);
    }

  return ret;
}

static void spi_xfer(struct aurix_spi_priv_s *priv, const void *txbuffer,
                     void *rxbuffer, size_t nwords)
{
  const struct aurix_spi_config_s *cfg = priv->config;
  const uint8_t *tx8 = txbuffer;
  const uint16_t *tx16 = txbuffer;
  uint8_t *rx8 = rxbuffer;
  uint16_t *rx16 = rxbuffer;
  size_t i;

  /* Flush once per burst; flushing between frames corrupts the shifter */

  spi_putreg(cfg, ASCLIN_TXFIFOCON_OFFSET,
             spi_getreg(cfg, ASCLIN_TXFIFOCON_OFFSET) |
             ASCLIN_TXFIFOCON_FLUSH);
  spi_putreg(cfg, ASCLIN_RXFIFOCON_OFFSET,
             spi_getreg(cfg, ASCLIN_RXFIFOCON_OFFSET) |
             ASCLIN_RXFIFOCON_FLUSH);
  spi_putreg(cfg, ASCLIN_FLAGSCLEAR_OFFSET, ASCLIN_SPI_FLAGSCLEAR_ALL);

  for (i = 0; i < nwords; i++)
    {
      uint32_t txword;
      uint32_t rxword;

      if (txbuffer == NULL)
        {
          txword = 0xffffu;
        }
      else if (priv->nbits <= 8)
        {
          txword = tx8[i];
        }
      else
        {
          txword = tx16[i];
        }

      if (spi_exchange_word(priv, txword, &rxword) < 0)
        {
          return;
        }

      if (rxbuffer != NULL)
        {
          if (priv->nbits <= 8)
            {
              rx8[i] = (uint8_t)rxword;
            }
          else
            {
              rx16[i] = (uint16_t)rxword;
            }
        }
    }
}

static int aurix_spi_lock(FAR struct spi_dev_s *dev, bool lock)
{
  struct aurix_spi_priv_s *priv = (struct aurix_spi_priv_s *)dev;

  return lock ? nxmutex_lock(&priv->lock) : nxmutex_unlock(&priv->lock);
}

static void aurix_spi_select(FAR struct spi_dev_s *dev, uint32_t devid,
                             bool selected)
{
  struct aurix_spi_priv_s *priv = (struct aurix_spi_priv_s *)dev;

  spiinfo("devid=%lu selected=%d\n", (unsigned long)devid, selected);

  board_aurix_asclin_spi_select(priv->config->bus, devid, selected);
}

static uint32_t aurix_spi_setfrequency(FAR struct spi_dev_s *dev,
                                       uint32_t frequency)
{
  struct aurix_spi_priv_s *priv = (struct aurix_spi_priv_s *)dev;

  if (priv->frequency == frequency && priv->actual_freq != 0)
    {
      return priv->actual_freq;
    }

  priv->frequency = frequency;
  spi_reconfigure(priv);

  spiinfo("frequency=%lu actual=%lu\n",
          (unsigned long)frequency, (unsigned long)priv->actual_freq);

  return priv->actual_freq;
}

static void aurix_spi_setmode(FAR struct spi_dev_s *dev,
                              enum spi_mode_e mode)
{
  struct aurix_spi_priv_s *priv = (struct aurix_spi_priv_s *)dev;

  if (priv->mode == mode)
    {
      return;
    }

  /* ASCLIN shifts on the leading edge (CPHA = 1); only CPOL is selectable */

  if (mode == SPIDEV_MODE0 || mode == SPIDEV_MODE2)
    {
      spiwarn("WARNING: ASCLIN SPI cannot do CPHA=0, mode %d\n", mode);
    }

  priv->mode = mode;
  spi_reconfigure(priv);
}

static void aurix_spi_setbits(FAR struct spi_dev_s *dev, int nbits)
{
  struct aurix_spi_priv_s *priv = (struct aurix_spi_priv_s *)dev;

  if (nbits < 2 || nbits > 16)
    {
      spierr("ERROR: invalid nbits=%d (must be 2..16)\n", nbits);
      return;
    }

  if (priv->nbits == nbits)
    {
      return;
    }

  priv->nbits = nbits;
  spi_reconfigure(priv);
}

static uint8_t aurix_spi_status(FAR struct spi_dev_s *dev, uint32_t devid)
{
  return SPI_STATUS_PRESENT;
}

static uint32_t aurix_spi_send(FAR struct spi_dev_s *dev, uint32_t wd)
{
  uint32_t rxword = 0;

  spi_exchange_word((struct aurix_spi_priv_s *)dev, wd, &rxword);
  return rxword;
}

#ifdef CONFIG_SPI_EXCHANGE
static void aurix_spi_exchange(FAR struct spi_dev_s *dev,
                               FAR const void *txbuffer,
                               FAR void *rxbuffer, size_t nwords)
{
  spi_xfer((struct aurix_spi_priv_s *)dev, txbuffer, rxbuffer, nwords);
}
#else
static void aurix_spi_sndblock(FAR struct spi_dev_s *dev,
                               FAR const void *buffer, size_t nwords)
{
  spi_xfer((struct aurix_spi_priv_s *)dev, buffer, NULL, nwords);
}

static void aurix_spi_recvblock(FAR struct spi_dev_s *dev,
                                FAR void *buffer, size_t nwords)
{
  spi_xfer((struct aurix_spi_priv_s *)dev, NULL, buffer, nwords);
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

int weak_function board_aurix_setup_asclin_spi_pin(int bus)
{
  return -ENOSYS;
}

void weak_function board_aurix_asclin_spi_select(int bus, uint32_t devid,
                                                 bool selected)
{
}

FAR struct spi_dev_s *aurix_asclin_spibus_initialize(int bus)
{
  struct aurix_spi_priv_s *priv;
  int ret;

  switch (bus)
    {
#ifdef CONFIG_TC4X_ASCLIN3_SPI
      case 0:
        priv = &g_spi0_priv;
        break;
#endif
#ifdef CONFIG_TC3X_ASCLIN1_SPI
      case 1:
        priv = &g_spi1_priv;
        break;
#endif
#ifdef CONFIG_TC3X_ASCLIN2_SPI
      case 2:
        priv = &g_spi2_priv;
        break;
#endif
#ifdef CONFIG_TC3X_ASCLIN3_SPI
      case 3:
        priv = &g_spi3_priv;
        break;
#endif
      default:
        spierr("ERROR: unsupported ASCLIN SPI bus %d\n", bus);
        return NULL;
    }

  if (priv->initialized)
    {
      return &priv->spidev;
    }

  ret = spi_hw_init(priv);
  if (ret < 0)
    {
      spierr("ERROR: SPI bus %d init failed: %d\n", bus, ret);
      return NULL;
    }

  return &priv->spidev;
}
