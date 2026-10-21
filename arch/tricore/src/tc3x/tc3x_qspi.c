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
#include "aurix_qspi.h"
#include "hardware/tc3x_qspi.h"
#include "tc3x_qspi.h"

#ifndef CONFIG_TC3X_QSPI_FSPB_HZ
#  define CONFIG_TC3X_QSPI_FSPB_HZ   100000000u
#endif

#define TC3X_QSPI_POLL_TIMEOUT        1000000u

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

/* "common" MUST be the first member: &priv->common.spidev == &priv so the
 * ops-table cast (struct aurix_qspi_priv_s *)dev stays valid.
 */

struct tc3x_qspi_priv_s
{
  struct aurix_qspi_priv_s          common;
  const struct tc3x_qspi_config_s  *config;
};

static int      tc3x_qspi_isr(int irq, FAR void *context, FAR void *arg);

static const struct spi_ops_s g_tc3x_qspi_ops =
{
  .lock         = aurix_qspi_lock,
  .select       = aurix_qspi_select,
  .setfrequency = aurix_qspi_setfrequency,
#ifdef CONFIG_SPI_DELAY_CONTROL
  .setdelay     = NULL,
#endif
  .setmode      = aurix_qspi_setmode,
  .setbits      = aurix_qspi_setbits,
#ifdef CONFIG_SPI_HWFEATURES
  .hwfeatures   = NULL,
#endif
  .status       = aurix_qspi_status,
#ifdef CONFIG_SPI_CMDDATA
  .cmddata      = NULL,
#endif
  .send         = aurix_qspi_send,
#ifdef CONFIG_SPI_EXCHANGE
  .exchange     = aurix_qspi_exchange,
#else
  .sndblock     = aurix_qspi_sndblock,
  .recvblock    = aurix_qspi_recvblock,
#endif
#ifdef CONFIG_SPI_TRIGGER
  .trigger      = NULL,
#endif
  .registercallback = NULL,
};

/* QSPI bus instances (one config/regmap struct per enabled module) -------*/

/* Regmap fields that are identical for every QSPI module; only base and
 * bus vary, so each instance adds just those two.
 */

#define TC3X_QSPI_REGMAP(n)                                            \
{                                                                      \
  .base                 = TC3X_QSPI_BASE(n),                           \
  .bus                  = (n),                                         \
  .baconentry_off       = TC3X_QSPI_BACONENTRY_OFFSET,                 \
  .dataentry_off        = TC3X_QSPI_DATAENTRY_OFFSET(0),               \
  .rxexit_off           = TC3X_QSPI_RXEXIT_OFFSET,                     \
  .status_off           = TC3X_QSPI_STATUS_OFFSET,                     \
  .flagsclear_off       = TC3X_QSPI_FLAGSCLEAR_OFFSET,                 \
  .flagsclear_all_mask  = TC3X_QSPI_FLAGSCLEAR_TXC |                   \
                          TC3X_QSPI_FLAGSCLEAR_RXC |                   \
                          TC3X_QSPI_FLAGSCLEAR_USRC |                  \
                          TC3X_QSPI_FLAGSCLEAR_ERRORCLEAR_MASK,        \
  .globalcon1_off       = TC3X_QSPI_GLOBALCON1_OFFSET,                 \
  .ssoc_off             = TC3X_QSPI_SSOC_OFFSET,                       \
  .rxfifolevel_mask     = TC3X_QSPI_STATUS_RXFIFOLEVEL_MASK,           \
  .txfm_shift           = TC3X_QSPI_GLOBALCON1_TXFM_SHIFT,             \
  .rxfm_shift           = TC3X_QSPI_GLOBALCON1_RXFM_SHIFT,             \
  .lpre = 1, .lead = 4, .tpre = 1, .trail = 4, .ipre = 2, .idle = 4,   \
  .econ0_off            = TC3X_QSPI_ECON_OFFSET(0),                    \
  .baud_div             = 2,                                           \
  .log_isr_errors       = true,                                        \
}

#ifdef CONFIG_TC3X_QSPI2_MASTER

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

static const struct aurix_qspi_regmap_s g_qspi2_regmap =
  TC3X_QSPI_REGMAP(2);

static struct tc3x_qspi_priv_s g_qspi2_priv =
{
  .common =
    {
      .spidev      = { .ops = &g_tc3x_qspi_ops },
      .regmap      = &g_qspi2_regmap,
      .lock        = NXMUTEX_INITIALIZER,
      .frequency   = 1000000u,
      .actual_freq = 0u,
      .mode        = SPIDEV_MODE1,
      .nbits       = 16,
      .cs          = CONFIG_TC3X_QSPI2_DEFAULT_CS,
      .initialized = false,
    },
  .config      = &g_qspi2_config,
};

#endif

#ifdef CONFIG_TC3X_QSPI3_MASTER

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

static const struct aurix_qspi_regmap_s g_qspi3_regmap =
  TC3X_QSPI_REGMAP(3);

static struct tc3x_qspi_priv_s g_qspi3_priv =
{
  .common =
    {
      .spidev      = { .ops = &g_tc3x_qspi_ops },
      .regmap      = &g_qspi3_regmap,
      .lock        = NXMUTEX_INITIALIZER,
      .frequency   = 1000000u,
      .actual_freq = 0u,
      .mode        = SPIDEV_MODE0,
      .nbits       = 8,
      .cs          = CONFIG_TC3X_QSPI3_DEFAULT_CS,
      .initialized = false,
    },
  .config      = &g_qspi3_config,
};

#endif

#ifdef CONFIG_TC3X_QSPI4_MASTER

static const struct tc3x_qspi_config_s g_qspi4_config =
{
  .base       = TC3X_QSPI4_BASE,
  .fspb       = CONFIG_TC3X_QSPI_FSPB_HZ,
  .bus        = 4,
  .default_cs = CONFIG_TC3X_QSPI4_DEFAULT_CS,
  .mris       = 1,
  .srpn_tx    = CONFIG_TC3X_QSPI4_TXIRQ,
  .srpn_rx    = CONFIG_TC3X_QSPI4_RXIRQ,
  .srpn_err   = CONFIG_TC3X_QSPI4_ERIRQ,
};

static const struct aurix_qspi_regmap_s g_qspi4_regmap =
  TC3X_QSPI_REGMAP(4);

static struct tc3x_qspi_priv_s g_qspi4_priv =
{
  .common =
    {
      .spidev      = { .ops = &g_tc3x_qspi_ops },
      .regmap      = &g_qspi4_regmap,
      .lock        = NXMUTEX_INITIALIZER,
      .frequency   = 1000000u,
      .actual_freq = 0u,
      .mode        = SPIDEV_MODE0,
      .nbits       = 8,
      .cs          = CONFIG_TC3X_QSPI4_DEFAULT_CS,
      .initialized = false,
    },
  .config      = &g_qspi4_config,
};

#endif

/* fSCLK = fSPB / ((Q+1) * (A+1)); A=1 (divide-by-2), 6-bit Q. */

static int qspi_hw_init(struct tc3x_qspi_priv_s *priv)
{
  const struct tc3x_qspi_config_s *cfg = priv->config;
  const struct aurix_qspi_regmap_s *rm = priv->common.regmap;
  uint32_t timeout;
  uint32_t globalcon;

  priv->common.fclk       = cfg->fspb;
  priv->common.default_cs = cfg->default_cs;

  /* CLC.DISR = 0 in an EndInit-protected window, then poll DISS clear. */

  aurix_cpu_endinit_enable(false);
  aurix_qspi_modreg(rm, TC3X_QSPI_CLC_OFFSET, 0u, TC3X_QSPI_CLC_DISR);
  aurix_cpu_endinit_enable(true);

  timeout = TC3X_QSPI_POLL_TIMEOUT;
  while (timeout--)
    {
      if (!(aurix_qspi_getreg(rm, TC3X_QSPI_CLC_OFFSET) & TC3X_QSPI_CLC_DISS))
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
   * while software queues the next BACONENTRY in a chained transfer --
   * see Zephyr aurix driver commit 72cb3a18).
   */

  globalcon = TC3X_QSPI_GLOBALCON_TQ(0)
            | TC3X_QSPI_GLOBALCON_EXPECT(15)
            | TC3X_QSPI_GLOBALCON_MS_MASTER
            | TC3X_QSPI_GLOBALCON_EN
            | TC3X_QSPI_GLOBALCON_CLKSEL
            | TC3X_QSPI_GLOBALCON_RESETS_SM;
  aurix_qspi_putreg(rm, TC3X_QSPI_GLOBALCON_OFFSET, globalcon);

  aurix_qspi_putreg(rm, TC3X_QSPI_GLOBALCON1_OFFSET, 0u);  /* single FIFO entry */

  aurix_qspi_putreg(rm, TC3X_QSPI_PISEL_OFFSET,
              TC3X_QSPI_PISEL_MRIS(cfg->mris));

  aurix_qspi_reconfigure(&priv->common);

  aurix_qspi_putreg(rm, TC3X_QSPI_FLAGSCLEAR_OFFSET,
              TC3X_QSPI_FLAGSCLEAR_TXC |
              TC3X_QSPI_FLAGSCLEAR_RXC |
              TC3X_QSPI_FLAGSCLEAR_USRC |
              TC3X_QSPI_FLAGSCLEAR_ERRORCLEAR_MASK);

  nxsem_init(&priv->common.sem_transfer, 0, 0);

  irq_attach(cfg->srpn_tx, tc3x_qspi_isr, priv);
  irq_attach(cfg->srpn_rx, tc3x_qspi_isr, priv);
  irq_attach(cfg->srpn_err, tc3x_qspi_isr, priv);

  up_enable_irq(cfg->srpn_tx);
  up_enable_irq(cfg->srpn_rx);
  up_enable_irq(cfg->srpn_err);

  priv->common.initialized = true;
  spiinfo("QSPI%u initialized base=0x%08lx fSPB=%lu Hz\n",
          cfg->bus, (unsigned long)cfg->base, (unsigned long)cfg->fspb);

  return OK;
}

static int tc3x_qspi_isr(int irq, FAR void *context, FAR void *arg)
{
  struct tc3x_qspi_priv_s *priv = (struct tc3x_qspi_priv_s *)arg;

  UNUSED(irq);
  UNUSED(context);

  return aurix_qspi_isr_core(&priv->common);
}

FAR struct spi_dev_s *tc3x_qspibus_initialize(int bus)
{
  struct tc3x_qspi_priv_s *priv = NULL;
  int ret;

  switch (bus)
    {
#ifdef CONFIG_TC3X_QSPI2_MASTER
      case 2:
        priv = &g_qspi2_priv;
        break;
#endif
#ifdef CONFIG_TC3X_QSPI3_MASTER
      case 3:
        priv = &g_qspi3_priv;
        break;
#endif
#ifdef CONFIG_TC3X_QSPI4_MASTER
      case 4:
        priv = &g_qspi4_priv;
        break;
#endif
      default:
        spierr("QSPI: bus %d not enabled\n", bus);
        return NULL;
    }

  if (priv->common.initialized)
    {
      return &priv->common.spidev;
    }

  ret = qspi_hw_init(priv);
  if (ret < 0)
    {
      spierr("QSPI%d: hw_init failed: %d\n", bus, ret);
      return NULL;
    }

  return &priv->common.spidev;
}
