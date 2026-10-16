/****************************************************************************
 * arch/tricore/src/tc4x/tc4x_qspi.c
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
#include <inttypes.h>
#include <stdint.h>
#include <stdio.h>
#include <stdbool.h>
#include <string.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/arch.h>
#include <nuttx/mutex.h>
#include <nuttx/spi/spi.h>

#include <nuttx/irq.h>
#include <nuttx/semaphore.h>
#include <nuttx/clock.h>

#include "tricore_internal.h"
#include "tricore_irq.h"
#include "aurix_qspi.h"
#include "hardware/tc4x_qspi.h"
#include "tc4x_qspi.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifndef CONFIG_TC4X_QSPI_FPER_HZ
#  define CONFIG_TC4X_QSPI_FPER_HZ   200000000u  /* TC4Dx fPER = 200 MHz */
#endif

#define TC4X_QSPI_POLL_TIMEOUT        1000000u

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct tc4x_qspi_config_s
{
  uintptr_t base;       /* QSPI module base address                        */
  uint32_t  fper;       /* fPER clock driving the QSPI module (Hz)        */
  uint8_t   bus;        /* NuttX SPI bus number                            */
  uint8_t   default_cs; /* Default hardware SLSO index (0..15)             */
  uint8_t   mris;       /* MRST input port selector (0..7)                 */
  uint16_t  srpn_tx;    /* TX interrupt node index (IRQ_QSPIwTX)           */
  uint16_t  srpn_rx;    /* RX interrupt node index (IRQ_QSPIwRX)           */
  uint16_t  srpn_err;   /* Error interrupt node index (IRQ_QSPIwERR)       */
};

/* "common" MUST be the first member: &priv->common.spidev == &priv so the
 * ops-table cast (struct aurix_qspi_priv_s *)dev stays valid.
 */

struct tc4x_qspi_priv_s
{
  struct aurix_qspi_priv_s          common;
  const struct tc4x_qspi_config_s  *config;

  /* ISR diagnostic counters (cleared at start of each exchange) */

  volatile uint32_t isr_tx_count;   /* Number of TXF ISR invocations         */
  volatile uint32_t isr_rx_count;   /* Number of RXF ISR invocations         */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static uint32_t tc4x_qspi_send(FAR struct spi_dev_s *dev, uint32_t wd);
static int      tc4x_qspi_isr(int irq, FAR void *context, FAR void *arg);
static void     tc4x_qspi_exchange(FAR struct spi_dev_s *dev,
                                   FAR const void *txbuffer,
                                   FAR void *rxbuffer, size_t nwords);
#ifndef CONFIG_SPI_EXCHANGE
static void     tc4x_qspi_sndblock(FAR struct spi_dev_s *dev,
                                   FAR const void *buffer, size_t nwords);
static void     tc4x_qspi_recvblock(FAR struct spi_dev_s *dev,
                                    FAR void *buffer, size_t nwords);
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct spi_ops_s g_tc4x_qspi_ops =
{
  .lock             = aurix_qspi_lock,
  .select           = aurix_qspi_select,
  .setfrequency     = aurix_qspi_setfrequency,
#ifdef CONFIG_SPI_DELAY_CONTROL
  .setdelay         = NULL,
#endif
  .setmode          = aurix_qspi_setmode,
  .setbits          = aurix_qspi_setbits,
#ifdef CONFIG_SPI_HWFEATURES
  .hwfeatures       = NULL,
#endif
  .status           = aurix_qspi_status,
#ifdef CONFIG_SPI_CMDDATA
  .cmddata          = NULL,
#endif
  .send             = tc4x_qspi_send,
#ifdef CONFIG_SPI_EXCHANGE
  .exchange         = tc4x_qspi_exchange,
#else
  .sndblock         = tc4x_qspi_sndblock,
  .recvblock        = tc4x_qspi_recvblock,
#endif
#ifdef CONFIG_SPI_TRIGGER
  .trigger          = NULL,
#endif
  .registercallback = NULL,
};

/* Per-bus config/regmap and state instances */

/* Regmap fields that are identical for every QSPI module; only base and
 * bus vary, so each instance adds just those two.
 */

#define TC4X_QSPI_REGMAP(n)                                            \
{                                                                      \
  .base                 = TC4X_QSPI_BASE(n),                           \
  .bus                  = (n),                                         \
  .baconentry_off       = TC4X_QSPI_BACONENTRY_OFFSET,                 \
  .dataentry_off        = TC4X_QSPI_DATAENTRY_OFFSET(0),               \
  .rxexit_off           = TC4X_QSPI_RXEXIT_OFFSET,                     \
  .status_off           = TC4X_QSPI_STATUS_OFFSET,                     \
  .flagsclear_off       = TC4X_QSPI_FLAGSCLEAR_OFFSET,                 \
  .flagsclear_all_mask  = TC4X_QSPI_FLAGSCLEAR_TXC  |                  \
                          TC4X_QSPI_FLAGSCLEAR_RXC  |                  \
                          TC4X_QSPI_FLAGSCLEAR_PT1C |                  \
                          TC4X_QSPI_FLAGSCLEAR_PT2C |                  \
                          TC4X_QSPI_FLAGSCLEAR_USRC |                  \
                          TC4X_QSPI_FLAGSCLEAR_ERRORCLEAR_MASK,        \
  .globalcon1_off       = TC4X_QSPI_GLOBALCON1_OFFSET,                 \
  .ssoc_off             = TC4X_QSPI_SSOC_OFFSET,                       \
  .rxfifolevel_mask     = TC4X_QSPI_STATUS_RXFIFOLEVEL_MASK,           \
  .txfm_shift           = TC4X_QSPI_GLOBALCON1_TXFM_SHIFT,             \
  .rxfm_shift           = TC4X_QSPI_GLOBALCON1_RXFM_SHIFT,             \
  .lpre = 1, .lead = 4, .tpre = 1, .trail = 7, .ipre = 2, .idle = 4,   \
  .econ0_off            = TC4X_QSPI_ECON_OFFSET(0),                    \
  .baud_div             = 4,                                           \
  .log_isr_errors       = false,                                       \
}

#ifdef CONFIG_TC4X_QSPI0_MASTER
static const struct tc4x_qspi_config_s g_qspi0_config =
{
  .base       = TC4X_QSPI0_BASE,
  .fper       = CONFIG_TC4X_QSPI_FPER_HZ,
  .bus        = 0,
  .default_cs = CONFIG_TC4X_QSPI0_DEFAULT_CS,
  .mris       = CONFIG_TC4X_QSPI0_MRIS,
  .srpn_tx    = CONFIG_TC4X_QSPI0_TXIRQ,
  .srpn_rx    = CONFIG_TC4X_QSPI0_RXIRQ,
  .srpn_err   = CONFIG_TC4X_QSPI0_ERIRQ,
};

static const struct aurix_qspi_regmap_s g_qspi0_regmap =
  TC4X_QSPI_REGMAP(0);

static struct tc4x_qspi_priv_s g_qspi0_priv =
{
  .common =
    {
      .spidev      = { .ops = &g_tc4x_qspi_ops },
      .regmap      = &g_qspi0_regmap,
      .lock        = NXMUTEX_INITIALIZER,
      .frequency   = 1000000u,
      .actual_freq = 0u,
      .mode        = SPIDEV_MODE0,
      .nbits       = 8,
      .cs          = CONFIG_TC4X_QSPI0_DEFAULT_CS,
      .initialized = false,
    },
  .config      = &g_qspi0_config,
};
#endif /* CONFIG_TC4X_QSPI0_MASTER */

#ifdef CONFIG_TC4X_QSPI1_MASTER
static const struct tc4x_qspi_config_s g_qspi1_config =
{
  .base       = TC4X_QSPI1_BASE,
  .fper       = CONFIG_TC4X_QSPI_FPER_HZ,
  .bus        = 1,
  .default_cs = CONFIG_TC4X_QSPI1_DEFAULT_CS,
  .mris       = CONFIG_TC4X_QSPI1_MRIS,
  .srpn_tx    = CONFIG_TC4X_QSPI1_TXIRQ,
  .srpn_rx    = CONFIG_TC4X_QSPI1_RXIRQ,
  .srpn_err   = CONFIG_TC4X_QSPI1_ERIRQ,
};

static const struct aurix_qspi_regmap_s g_qspi1_regmap =
  TC4X_QSPI_REGMAP(1);

static struct tc4x_qspi_priv_s g_qspi1_priv =
{
  .common =
    {
      .spidev      = { .ops = &g_tc4x_qspi_ops },
      .regmap      = &g_qspi1_regmap,
      .lock        = NXMUTEX_INITIALIZER,
      .frequency   = 1000000u,
      .actual_freq = 0u,
      .mode        = SPIDEV_MODE0,
      .nbits       = 8,
      .cs          = CONFIG_TC4X_QSPI1_DEFAULT_CS,
      .initialized = false,
    },
  .config      = &g_qspi1_config,
};
#endif /* CONFIG_TC4X_QSPI1_MASTER */

#ifdef CONFIG_TC4X_QSPI2_MASTER
static const struct tc4x_qspi_config_s g_qspi2_config =
{
  .base       = TC4X_QSPI2_BASE,
  .fper       = CONFIG_TC4X_QSPI_FPER_HZ,
  .bus        = 2,
  .default_cs = CONFIG_TC4X_QSPI2_DEFAULT_CS,
  .mris       = CONFIG_TC4X_QSPI2_MRIS,
  .srpn_tx    = CONFIG_TC4X_QSPI2_TXIRQ,
  .srpn_rx    = CONFIG_TC4X_QSPI2_RXIRQ,
  .srpn_err   = CONFIG_TC4X_QSPI2_ERIRQ,
};

static const struct aurix_qspi_regmap_s g_qspi2_regmap =
  TC4X_QSPI_REGMAP(2);

static struct tc4x_qspi_priv_s g_qspi2_priv =
{
  .common =
    {
      .spidev      = { .ops = &g_tc4x_qspi_ops },
      .regmap      = &g_qspi2_regmap,
      .lock        = NXMUTEX_INITIALIZER,
      .frequency   = 1000000u,
      .actual_freq = 0u,
      .mode        = SPIDEV_MODE0,
      .nbits       = 8,
      .cs          = CONFIG_TC4X_QSPI2_DEFAULT_CS,
      .initialized = false,
    },
  .config      = &g_qspi2_config,
};
#endif /* CONFIG_TC4X_QSPI2_MASTER */

#ifdef CONFIG_TC4X_QSPI3_MASTER
static const struct tc4x_qspi_config_s g_qspi3_config =
{
  .base       = TC4X_QSPI3_BASE,
  .fper       = CONFIG_TC4X_QSPI_FPER_HZ,
  .bus        = 3,
  .default_cs = CONFIG_TC4X_QSPI3_DEFAULT_CS,
  .mris       = CONFIG_TC4X_QSPI3_MRIS,
  .srpn_tx    = CONFIG_TC4X_QSPI3_TXIRQ,
  .srpn_rx    = CONFIG_TC4X_QSPI3_RXIRQ,
  .srpn_err   = CONFIG_TC4X_QSPI3_ERIRQ,
};

static const struct aurix_qspi_regmap_s g_qspi3_regmap =
  TC4X_QSPI_REGMAP(3);

static struct tc4x_qspi_priv_s g_qspi3_priv =
{
  .common =
    {
      .spidev      = { .ops = &g_tc4x_qspi_ops },
      .regmap      = &g_qspi3_regmap,
      .lock        = NXMUTEX_INITIALIZER,
      .frequency   = 1000000u,
      .actual_freq = 0u,
      .mode        = SPIDEV_MODE0,
      .nbits       = 8,
      .cs          = CONFIG_TC4X_QSPI3_DEFAULT_CS,
      .initialized = false,
    },
  .config      = &g_qspi3_config,
};
#endif /* CONFIG_TC4X_QSPI3_MASTER */

#ifdef CONFIG_TC4X_QSPI4_MASTER
static const struct tc4x_qspi_config_s g_qspi4_config =
{
  .base       = TC4X_QSPI4_BASE,
  .fper       = CONFIG_TC4X_QSPI_FPER_HZ,
  .bus        = 4,
  .default_cs = CONFIG_TC4X_QSPI4_DEFAULT_CS,
  .mris       = CONFIG_TC4X_QSPI4_MRIS,
  .srpn_tx    = CONFIG_TC4X_QSPI4_TXIRQ,
  .srpn_rx    = CONFIG_TC4X_QSPI4_RXIRQ,
  .srpn_err   = CONFIG_TC4X_QSPI4_ERIRQ,
};

static const struct aurix_qspi_regmap_s g_qspi4_regmap =
  TC4X_QSPI_REGMAP(4);

static struct tc4x_qspi_priv_s g_qspi4_priv =
{
  .common =
    {
      .spidev      = { .ops = &g_tc4x_qspi_ops },
      .regmap      = &g_qspi4_regmap,
      .lock        = NXMUTEX_INITIALIZER,
      .frequency   = 1000000u,
      .actual_freq = 0u,
      .mode        = SPIDEV_MODE0,
      .nbits       = 8,
      .cs          = CONFIG_TC4X_QSPI4_DEFAULT_CS,
      .initialized = false,
    },
  .config      = &g_qspi4_config,
};
#endif /* CONFIG_TC4X_QSPI4_MASTER */

#ifdef CONFIG_TC4X_QSPI5_MASTER
static const struct tc4x_qspi_config_s g_qspi5_config =
{
  .base       = TC4X_QSPI5_BASE,
  .fper       = CONFIG_TC4X_QSPI_FPER_HZ,
  .bus        = 5,
  .default_cs = CONFIG_TC4X_QSPI5_DEFAULT_CS,
  .mris       = CONFIG_TC4X_QSPI5_MRIS,
  .srpn_tx    = CONFIG_TC4X_QSPI5_TXIRQ,
  .srpn_rx    = CONFIG_TC4X_QSPI5_RXIRQ,
  .srpn_err   = CONFIG_TC4X_QSPI5_ERIRQ,
};

static const struct aurix_qspi_regmap_s g_qspi5_regmap =
  TC4X_QSPI_REGMAP(5);

static struct tc4x_qspi_priv_s g_qspi5_priv =
{
  .common =
    {
      .spidev      = { .ops = &g_tc4x_qspi_ops },
      .regmap      = &g_qspi5_regmap,
      .lock        = NXMUTEX_INITIALIZER,
      .frequency   = 1000000u,
      .actual_freq = 0u,
      .mode        = SPIDEV_MODE0,
      .nbits       = 8,
      .cs          = CONFIG_TC4X_QSPI5_DEFAULT_CS,
      .initialized = false,
    },
  .config      = &g_qspi5_config,
};
#endif /* CONFIG_TC4X_QSPI5_MASTER */

#ifdef CONFIG_TC4X_QSPI6_MASTER
static const struct tc4x_qspi_config_s g_qspi6_config =
{
  .base       = TC4X_QSPI6_BASE,
  .fper       = CONFIG_TC4X_QSPI_FPER_HZ,
  .bus        = 6,
  .default_cs = CONFIG_TC4X_QSPI6_DEFAULT_CS,
  .mris       = CONFIG_TC4X_QSPI6_MRIS,
  .srpn_tx    = CONFIG_TC4X_QSPI6_TXIRQ,
  .srpn_rx    = CONFIG_TC4X_QSPI6_RXIRQ,
  .srpn_err   = CONFIG_TC4X_QSPI6_ERIRQ,
};

static const struct aurix_qspi_regmap_s g_qspi6_regmap =
  TC4X_QSPI_REGMAP(6);

static struct tc4x_qspi_priv_s g_qspi6_priv =
{
  .common =
    {
      .spidev      = { .ops = &g_tc4x_qspi_ops },
      .regmap      = &g_qspi6_regmap,
      .lock        = NXMUTEX_INITIALIZER,
      .frequency   = 1000000u,
      .actual_freq = 0u,
      .mode        = SPIDEV_MODE0,
      .nbits       = 8,
      .cs          = CONFIG_TC4X_QSPI6_DEFAULT_CS,
      .initialized = false,
    },
  .config      = &g_qspi6_config,
};
#endif /* CONFIG_TC4X_QSPI6_MASTER */

#ifdef CONFIG_TC4X_QSPI7_MASTER
static const struct tc4x_qspi_config_s g_qspi7_config =
{
  .base       = TC4X_QSPI7_BASE,
  .fper       = CONFIG_TC4X_QSPI_FPER_HZ,
  .bus        = 7,
  .default_cs = CONFIG_TC4X_QSPI7_DEFAULT_CS,
  .mris       = CONFIG_TC4X_QSPI7_MRIS,
  .srpn_tx    = CONFIG_TC4X_QSPI7_TXIRQ,
  .srpn_rx    = CONFIG_TC4X_QSPI7_RXIRQ,
  .srpn_err   = CONFIG_TC4X_QSPI7_ERIRQ,
};

static const struct aurix_qspi_regmap_s g_qspi7_regmap =
  TC4X_QSPI_REGMAP(7);

static struct tc4x_qspi_priv_s g_qspi7_priv =
{
  .common =
    {
      .spidev      = { .ops = &g_tc4x_qspi_ops },
      .regmap      = &g_qspi7_regmap,
      .lock        = NXMUTEX_INITIALIZER,
      .frequency   = 1000000u,
      .actual_freq = 0u,
      .mode        = SPIDEV_MODE0,
      .nbits       = 8,
      .cs          = CONFIG_TC4X_QSPI7_DEFAULT_CS,
      .initialized = false,
    },
  .config      = &g_qspi7_config,
};
#endif /* CONFIG_TC4X_QSPI7_MASTER */

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/* Enter PROTE CONFIG state; caller must restore RUN (0x0C) when done. */

static void qspi_enter_config(const struct tc4x_qspi_config_s *cfg)
{
  uintptr_t prote = cfg->base + TC4X_QSPI_PROTE_OFFSET;

  if ((getreg32(prote) & 0x07u) == 4u)
    {
      putreg32(0x09u, prote);      /* CONFIG state + SWEN */
    }
}

/* One-time hardware init: enable CLC, open ACCEN, configure GLOBALCON/
 * GLOBALCON1/PISEL/ECONz/SSOC, then set GLOBALCON.EN to start the SM.
 */

static int qspi_hw_init(struct tc4x_qspi_priv_s *priv)
{
  const struct tc4x_qspi_config_s *cfg = priv->config;
  const struct aurix_qspi_regmap_s *rm = priv->common.regmap;
  uint32_t timeout;
  uint32_t globalcon_base;

  priv->common.fclk       = cfg->fper;
  priv->common.default_cs = cfg->default_cs;

  /* Enable module clock via PROTE */

  qspi_enter_config(cfg);
  aurix_qspi_modreg(rm, TC4X_QSPI_CLC_OFFSET, 0u, TC4X_QSPI_CLC_DISR);
  putreg32(0x0cu, cfg->base + TC4X_QSPI_PROTE_OFFSET); /* RUN state + SWEN */

  /* Poll CLC.DISS until the module clock is running */

  timeout = TC4X_QSPI_POLL_TIMEOUT;
  while (timeout > 0u &&
         (aurix_qspi_getreg(rm, TC4X_QSPI_CLC_OFFSET) & TC4X_QSPI_CLC_DISS))
    {
      timeout--;
    }

  if (timeout == 0u)
    {
      spierr("QSPI%u: CLC enable timeout\n", cfg->bus);
      return -ETIMEDOUT;
    }

  /* Unlock ACCEN_WRA and ACCEN_RDA for full CPU access */

  qspi_enter_config(cfg);
  aurix_qspi_putreg(rm, TC4X_QSPI_ACCEN_WRA_OFFSET, 0xffffffffu);
  aurix_qspi_putreg(rm, TC4X_QSPI_ACCEN_RDA_OFFSET, 0xffffffffu);
  putreg32(0x0cu, cfg->base + TC4X_QSPI_PROTE_OFFSET); /* RUN state + SWEN */

  /* GLOBALCON: set CLKSEL first (required before RESETS), EN=0 (PAUSE) */

  globalcon_base = TC4X_QSPI_GLOBALCON_TQ(0u)
                 | TC4X_QSPI_GLOBALCON_EXPECT(15u)
                 | TC4X_QSPI_GLOBALCON_CLKSEL;

#ifdef CONFIG_TC4X_QSPI4_LOOPBACK
  if (cfg->base == TC4X_QSPI4_BASE)
    {
      globalcon_base |= TC4X_QSPI_GLOBALCON_LB;
    }
#endif

  aurix_qspi_putreg(rm, TC4X_QSPI_GLOBALCON_OFFSET, globalcon_base);

  /* RESETS=01b: flush SM + FIFOs before enabling */

  aurix_qspi_putreg(rm, TC4X_QSPI_GLOBALCON_OFFSET,
              globalcon_base | TC4X_QSPI_GLOBALCON_RESETS_SM);

  /* Poll STATUS.PHASE == WAIT to confirm reset complete */

  timeout = TC4X_QSPI_POLL_TIMEOUT;
  while (timeout > 0u &&
         (aurix_qspi_getreg(rm, TC4X_QSPI_STATUS_OFFSET) &
          TC4X_QSPI_STATUS_PHASE_MASK) != TC4X_QSPI_STATUS_PHASE_WAIT)
    {
      timeout--;
    }

  if (timeout == 0u)
    {
      spierr("QSPI%u: RESETS did not clear (SM not in WAIT)\n", cfg->bus);
      return -ETIMEDOUT;
    }

  /* Clear RESETS, keep CLKSEL/LB, EN=0 */

  aurix_qspi_putreg(rm, TC4X_QSPI_GLOBALCON_OFFSET, globalcon_base);

  /* GLOBALCON1: cleared at init; all fields programmed per-transfer. */

  aurix_qspi_putreg(rm, TC4X_QSPI_GLOBALCON1_OFFSET, 0u);

  /* PISEL: select MRST receive input */

  aurix_qspi_putreg(rm, TC4X_QSPI_PISEL_OFFSET,
              TC4X_QSPI_PISEL_MRIS(cfg->mris));

  /* Apply default ECONz and SSOC */

  aurix_qspi_reconfigure(&priv->common);

  /* Set EN=1: transition SM from PAUSE to RUN */

  aurix_qspi_putreg(rm, TC4X_QSPI_GLOBALCON_OFFSET,
              globalcon_base | TC4X_QSPI_GLOBALCON_EN);

  /* Clear any stale event flags */

  aurix_qspi_putreg(rm, TC4X_QSPI_FLAGSCLEAR_OFFSET,
              TC4X_QSPI_FLAGSCLEAR_TXC    |
              TC4X_QSPI_FLAGSCLEAR_RXC    |
              TC4X_QSPI_FLAGSCLEAR_USRC   |
              TC4X_QSPI_FLAGSCLEAR_PT1C   |
              TC4X_QSPI_FLAGSCLEAR_PT2C   |
              TC4X_QSPI_FLAGSCLEAR_ERRORCLEAR_MASK);

  priv->common.initialized = true;

  /* Transfer semaphore (starts locked). */

  nxsem_init(&priv->common.sem_transfer, 0, 0);

  irq_attach(TC4X_QSPI_SRC_TX_NODE(cfg->bus), tc4x_qspi_isr, priv);
  irq_attach(TC4X_QSPI_SRC_RX_NODE(cfg->bus), tc4x_qspi_isr, priv);
  irq_attach(TC4X_QSPI_SRC_ER_NODE(cfg->bus), tc4x_qspi_isr, priv);

  up_enable_irq(TC4X_QSPI_SRC_TX_NODE(cfg->bus));
  up_enable_irq(TC4X_QSPI_SRC_RX_NODE(cfg->bus));
  up_enable_irq(TC4X_QSPI_SRC_ER_NODE(cfg->bus));

  return OK;
}

/* Thin ISR wrapper: keeps the tc4x-only diagnostic counters, otherwise
 * delegates the shared TXF/RXF/error/semaphore handling to the common
 * core.
 */

static int tc4x_qspi_isr(int irq, FAR void *context, FAR void *arg)
{
  struct tc4x_qspi_priv_s *priv = (struct tc4x_qspi_priv_s *)arg;
  const struct aurix_qspi_regmap_s *rm = priv->common.regmap;

  UNUSED(irq);
  UNUSED(context);

  if (aurix_qspi_getreg(rm, rm->status_off) & AURIX_QSPI_STATUS_TXF)
    {
      priv->isr_tx_count++;
    }

  if (aurix_qspi_getreg(rm, rm->status_off) & AURIX_QSPI_STATUS_RXF)
    {
      priv->isr_rx_count++;
    }

  return aurix_qspi_isr_core(&priv->common);
}

/****************************************************************************
 * NuttX SPI lower-half ops
 ****************************************************************************/

/* Exchange a block of data over the SPI bus; also owns the tc4x-only
 * diagnostic counter reset (isr_tx_count/isr_rx_count) before handing
 * off to the shared FIFO/ISR core.
 */

static void tc4x_qspi_exchange(FAR struct spi_dev_s *dev,
                               FAR const void *txbuffer,
                               FAR void *rxbuffer, size_t nwords)
{
  struct tc4x_qspi_priv_s *priv = (struct tc4x_qspi_priv_s *)dev;

  priv->isr_tx_count = 0u;
  priv->isr_rx_count = 0u;

  aurix_qspi_exchange(dev, txbuffer, rxbuffer, nwords);
}

static uint32_t tc4x_qspi_send(FAR struct spi_dev_s *dev, uint32_t wd)
{
  struct tc4x_qspi_priv_s *priv = (struct tc4x_qspi_priv_s *)dev;
  uint32_t rx = 0u;

  priv->isr_tx_count = 0u;
  priv->isr_rx_count = 0u;

  if (aurix_qspi_transfer(dev, &wd, &rx, 1u) < 0)
    {
      return 0u;
    }

  return rx;
}

#ifndef CONFIG_SPI_EXCHANGE
static void tc4x_qspi_sndblock(FAR struct spi_dev_s *dev,
                               FAR const void *buffer, size_t nwords)
{
  tc4x_qspi_exchange(dev, buffer, NULL, nwords);
}

static void tc4x_qspi_recvblock(FAR struct spi_dev_s *dev,
                                FAR void *buffer, size_t nwords)
{
  tc4x_qspi_exchange(dev, NULL, buffer, nwords);
}
#endif /* !CONFIG_SPI_EXCHANGE */

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/* Initialize the selected QSPI bus and return a handle that can be passed
 * directly to the SPI framework.  Subsequent calls with the same bus
 * number return the cached, already-initialized handle.
 */

FAR struct spi_dev_s *tc4x_qspibus_initialize(int bus)
{
  struct tc4x_qspi_priv_s *priv = NULL;
  int ret;

  switch (bus)
    {
#ifdef CONFIG_TC4X_QSPI0_MASTER
      case 0:
        priv = &g_qspi0_priv;
        break;
#endif
#ifdef CONFIG_TC4X_QSPI1_MASTER
      case 1:
        priv = &g_qspi1_priv;
        break;
#endif
#ifdef CONFIG_TC4X_QSPI2_MASTER
      case 2:
        priv = &g_qspi2_priv;
        break;
#endif
#ifdef CONFIG_TC4X_QSPI3_MASTER
      case 3:
        priv = &g_qspi3_priv;
        break;
#endif
#ifdef CONFIG_TC4X_QSPI4_MASTER
      case 4:
        priv = &g_qspi4_priv;
        break;
#endif
#ifdef CONFIG_TC4X_QSPI5_MASTER
      case 5:
        priv = &g_qspi5_priv;
        break;
#endif
#ifdef CONFIG_TC4X_QSPI6_MASTER
      case 6:
        priv = &g_qspi6_priv;
        break;
#endif
#ifdef CONFIG_TC4X_QSPI7_MASTER
      case 7:
        priv = &g_qspi7_priv;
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
