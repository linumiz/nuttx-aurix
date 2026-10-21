/****************************************************************************
 * arch/tricore/src/aurix/tricore_qspi_slave.c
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

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <errno.h>
#include <debug.h>
#include <sys/param.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/spinlock.h>
#include <nuttx/spi/slave.h>

#include "tricore_internal.h"
#include "tricore_qspi_slave.h"

#if defined(CONFIG_ARCH_CHIP_FAMILY_TC4X)
#  include "hardware/tc4x_qspi.h"
#  define QSPI_(name)             TC4X_QSPI_##name
#  define QSPI_BASE(bus)          TC4X_QSPI##bus##_BASE
#  define QSPI_SLAVE_FIFO_DEPTH   8u
#elif defined(CONFIG_ARCH_CHIP_FAMILY_TC3X)
#  include "hardware/tc3x_qspi.h"
#  include "tricore_stm.h"
#  define QSPI_(name)             TC3X_QSPI_##name
#  define QSPI_BASE(bus)          TC3X_QSPI##bus##_BASE
#  define QSPI_SLAVE_FIFO_DEPTH   4u
#else
#  error "QSPI slave: chip family not supported"
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define QSPI_SLAVE_POLL_TIMEOUT  1000000u
#define QSPI_SLAVE_BUFSIZE       CONFIG_TRICORE_QSPI_SLAVE_BUFSIZE
#define QSPI_SLAVE_BUFMASK       (QSPI_SLAVE_BUFSIZE - 1u)
#define QSPI_SLAVE_FILLER        0xffu

/* TC3x: TXFIFO writes during a RESETS (10 slow clocks) are lost */

#define QSPI_SLAVE_RESET_NS      200u

#if (QSPI_SLAVE_BUFSIZE & QSPI_SLAVE_BUFMASK) != 0
#  error "CONFIG_TRICORE_QSPI_SLAVE_BUFSIZE must be a power of two"
#endif

/* Slave mode only supports ECON0 and SPI mode 1 (CPOL=0, CPH=1) */

#define QSPI_SLAVE_CS            0u
#define QSPI_SLAVE_ECON          (QSPI_(ECON_Q)(0x10u) | \
                                  QSPI_(ECON_A)(1u)    | \
                                  QSPI_(ECON_C)(1u)    | \
                                  QSPI_(ECON_CPH))

/* BACON only takes effect together with a data word */

#define QSPI_SLAVE_BACON         (QSPI_(BACON_LAST) | \
                                  QSPI_(BACON_MSB)  | \
                                  QSPI_(BACON_DL)(8u))

#define QSPI_SLAVE_GLOBALCON     (QSPI_(GLOBALCON_CLKSEL) | \
                                  QSPI_(GLOBALCON_MS_SLAVE))

#define QSPI_SLAVE_ERRORS        (QSPI_(ERR_TXFIFO_UNF) | \
                                  QSPI_(ERR_RXFIFO_OVF) | \
                                  QSPI_(ERR_SLSI_MISPLACED))

#define QSPI_SLAVE_GLOBALCON1    (QSPI_SLAVE_ERRORS            | \
                                  QSPI_(GLOBALCON1_TXEN)    | \
                                  QSPI_(GLOBALCON1_RXEN)    | \
                                  QSPI_(GLOBALCON1_PT2EN)   | \
                                  QSPI_(GLOBALCON1_PT2_EOF) | \
                                  (1u << QSPI_(GLOBALCON1_RXFM_SHIFT)))

#define QSPI_SLAVE_FLAGS_ALL     (QSPI_(FLAGSCLEAR_ERRORCLEAR_MASK) | \
                                  QSPI_(FLAGSCLEAR_TXC)  | \
                                  QSPI_(FLAGSCLEAR_RXC)  | \
                                  QSPI_(FLAGSCLEAR_PT1C) | \
                                  QSPI_(FLAGSCLEAR_PT2C) | \
                                  QSPI_(FLAGSCLEAR_USRC))

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct qspi_slave_config_s
{
  uintptr_t base;
  uint8_t   bus;
};

struct qspi_slave_priv_s
{
  struct spi_slave_ctrlr_s          ctrlr;   /* Must be first */
  const struct qspi_slave_config_s *config;
  struct spi_slave_dev_s           *dev;
  spinlock_t                        lock;
  gpio_pinset_t                     slsi;
  bool                              initialized;
  bool                              filler;

  uint32_t                          tx_head;
  uint32_t                          tx_tail;
  uint32_t                          tx_hw;
  uint32_t                          rx_head;
  uint32_t                          rx_tail;
  uint32_t                          frame_rx;

#ifdef CONFIG_DEBUG_SPI_ERROR
  uint32_t                          frames;
  uint32_t                          rx_dropped;
  uint32_t                          err_txunf;
  uint32_t                          err_rxovf;
  uint32_t                          err_slsi;
#endif

  uint8_t                          *tx_buf;
  uint8_t                          *rx_buf;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static void qspi_slave_bind(struct spi_slave_ctrlr_s *ctrlr,
                            struct spi_slave_dev_s *dev,
                            enum spi_slave_mode_e mode, int nbits);
static void qspi_slave_unbind(struct spi_slave_ctrlr_s *ctrlr);
static int  qspi_slave_enqueue(struct spi_slave_ctrlr_s *ctrlr,
                               const void *data, size_t nwords);
static bool qspi_slave_qfull(struct spi_slave_ctrlr_s *ctrlr);
static void qspi_slave_qflush(struct spi_slave_ctrlr_s *ctrlr);
static size_t qspi_slave_qpoll(struct spi_slave_ctrlr_s *ctrlr);
static int  qspi_slave_isr(int irq, void *context, void *arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct spi_slave_ctrlrops_s g_qspi_slave_ops =
{
  .bind    = qspi_slave_bind,
  .unbind  = qspi_slave_unbind,
  .enqueue = qspi_slave_enqueue,
  .qfull   = qspi_slave_qfull,
  .qflush  = qspi_slave_qflush,
  .qpoll   = qspi_slave_qpoll,
};

#define QSPI_SLAVE_INSTANCE(num)                                       \
  static uint8_t g_qspi##num##_tx_buf[QSPI_SLAVE_BUFSIZE];             \
  static uint8_t g_qspi##num##_rx_buf[QSPI_SLAVE_BUFSIZE];             \
  static const struct qspi_slave_config_s g_qspi##num##_slave_config = \
  {                                                                    \
    .base    = QSPI_BASE(num),                                         \
    .bus     = num,                                                    \
  };                                                                   \
  static struct qspi_slave_priv_s g_qspi##num##_slave =                \
  {                                                                    \
    .ctrlr.ops = &g_qspi_slave_ops,                                    \
    .config    = &g_qspi##num##_slave_config,                          \
    .lock      = SP_UNLOCKED,                                          \
    .tx_buf    = g_qspi##num##_tx_buf,                                 \
    .rx_buf    = g_qspi##num##_rx_buf,                                 \
  }

#ifdef CONFIG_TC4X_QSPI0_SLAVE
QSPI_SLAVE_INSTANCE(0);
#endif
#ifdef CONFIG_TC4X_QSPI1_SLAVE
QSPI_SLAVE_INSTANCE(1);
#endif
#if defined(CONFIG_TC4X_QSPI2_SLAVE) || defined(CONFIG_TC3X_QSPI2_SLAVE)
QSPI_SLAVE_INSTANCE(2);
#endif
#if defined(CONFIG_TC4X_QSPI3_SLAVE) || defined(CONFIG_TC3X_QSPI3_SLAVE)
QSPI_SLAVE_INSTANCE(3);
#endif
#if defined(CONFIG_TC4X_QSPI4_SLAVE) || defined(CONFIG_TC3X_QSPI4_SLAVE)
QSPI_SLAVE_INSTANCE(4);
#endif
#ifdef CONFIG_TC4X_QSPI5_SLAVE
QSPI_SLAVE_INSTANCE(5);
#endif
#ifdef CONFIG_TC4X_QSPI6_SLAVE
QSPI_SLAVE_INSTANCE(6);
#endif
#ifdef CONFIG_TC4X_QSPI7_SLAVE
QSPI_SLAVE_INSTANCE(7);
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static inline uint32_t qspi_getreg(const struct qspi_slave_config_s *cfg,
                                   uint32_t off)
{
  return getreg32(cfg->base + off);
}

static inline void qspi_putreg(const struct qspi_slave_config_s *cfg,
                               uint32_t off, uint32_t v)
{
  putreg32(v, cfg->base + off);
}

#ifdef CONFIG_ARCH_CHIP_FAMILY_TC3X
/****************************************************************************
 * Name: qspi_slave_reset_wait
 *
 * Description:
 *   Busy-wait QSPI_SLAVE_RESET_NS on the STM0 free-running counter.
 *
 ****************************************************************************/

static void qspi_slave_reset_wait(void)
{
  uint32_t ticks = TRICORE_STM_FREQ / 1000000u * QSPI_SLAVE_RESET_NS /
                   1000u + 1u;
  uint32_t start = getreg32(TRICORE_STM_TIM0(0));

  while (getreg32(TRICORE_STM_TIM0(0)) - start < ticks)
    {
    }
}
#endif

#ifdef CONFIG_ARCH_CHIP_FAMILY_TC4X
/****************************************************************************
 * Name: qspi_slave_prot
 *
 * Description:
 *   Move PROTE between Config (registers writable) and Run.  Only a module
 *   in Run is moved to Config, so Init after reset is left alone.
 *
 ****************************************************************************/

static void qspi_slave_prot(const struct qspi_slave_config_s *cfg,
                            uint32_t from, uint32_t to)
{
  uint32_t prote = qspi_getreg(cfg, QSPI_(PROTE_OFFSET));

  if ((prote & QSPI_(PROT_STATE_MASK)) == from)
    {
      qspi_putreg(cfg, QSPI_(PROTE_OFFSET), QSPI_(PROT_SWEN) | to);
    }
}
#endif

/****************************************************************************
 * Name: qspi_slave_hw_init
 *
 * Description:
 *   Clock the module and configure it as a slave, leaving it in PAUSE
 *   (GLOBALCON.EN=0).  Order follows UM ch.31: SLSIS before MS=slave
 *   (p.6490), state machine reset before slave mode (p.6436), MS before
 *   the first TXFIFO write (p.6492).
 *
 ****************************************************************************/

static int qspi_slave_hw_init(struct qspi_slave_priv_s *priv,
                              const struct tricore_qspi_slave_pins_s *pins)
{
  const struct qspi_slave_config_s *cfg = priv->config;
  uint32_t timeout;

#ifdef CONFIG_ARCH_CHIP_FAMILY_TC4X
  qspi_slave_prot(cfg, QSPI_(PROT_STATE_RUN),
                  QSPI_(PROT_STATE_CONFIG));

  /* EDIS: sleep only with an empty TXFIFO */

  qspi_putreg(cfg, QSPI_(CLC_OFFSET), QSPI_(CLC_EDIS));
#else
  /* TC3x has no PROT; CLC is ENDINIT protected */

  aurix_cpu_endinit_enable(false);
  qspi_putreg(cfg, QSPI_(CLC_OFFSET), QSPI_(CLC_EDIS));
  aurix_cpu_endinit_enable(true);
#endif

  timeout = QSPI_SLAVE_POLL_TIMEOUT;
  while ((qspi_getreg(cfg, QSPI_(CLC_OFFSET)) & QSPI_(CLC_DISS)) &&
         --timeout > 0u)
    {
    }

  if (timeout == 0u)
    {
      spierr("QSPI%u: module clock did not start\n", cfg->bus);
      return -ETIMEDOUT;
    }

  /* TC3x ACCEN is open after reset and Safety ENDINIT protected */

#ifdef CONFIG_ARCH_CHIP_FAMILY_TC4X
  qspi_putreg(cfg, QSPI_(ACCEN_WRA_OFFSET), UINT32_MAX);
  qspi_putreg(cfg, QSPI_(ACCEN_RDA_OFFSET), UINT32_MAX);
#endif

  /* CLKSEL must be set before RESETS can be used (UM p.6493) */

  qspi_putreg(cfg, QSPI_(GLOBALCON_OFFSET), QSPI_(GLOBALCON_CLKSEL));

  qspi_putreg(cfg, QSPI_(PISEL_OFFSET),
              QSPI_(PISEL_SRIS)(pins->sris) |
              QSPI_(PISEL_SCIS)(pins->scis) |
              QSPI_(PISEL_SLSIS)(pins->slsis));

  qspi_putreg(cfg, QSPI_(ECON_OFFSET)(QSPI_SLAVE_CS), QSPI_SLAVE_ECON);
  qspi_putreg(cfg, QSPI_(GLOBALCON1_OFFSET), 0u);

  qspi_putreg(cfg, QSPI_(GLOBALCON_OFFSET),
              QSPI_(GLOBALCON_CLKSEL) | QSPI_(GLOBALCON_RESETS_SM));
  qspi_putreg(cfg, QSPI_(GLOBALCON_OFFSET), QSPI_SLAVE_GLOBALCON);

  qspi_putreg(cfg, QSPI_(FLAGSCLEAR_OFFSET), QSPI_SLAVE_FLAGS_ALL);

#ifdef CONFIG_ARCH_CHIP_FAMILY_TC4X
  qspi_slave_prot(cfg, QSPI_(PROT_STATE_CONFIG),
                  QSPI_(PROT_STATE_RUN));
#endif

  return OK;
}

/****************************************************************************
 * Name: qspi_slave_txlevel / qspi_slave_rxlevel
 ****************************************************************************/

static inline uint32_t
qspi_slave_txlevel(const struct qspi_slave_config_s *cfg)
{
  return (qspi_getreg(cfg, QSPI_(STATUS_OFFSET)) &
          QSPI_(STATUS_TXFIFOLEVEL_MASK)) >>
         QSPI_(STATUS_TXFIFOLEVEL_SHIFT);
}

static inline uint32_t
qspi_slave_rxlevel(const struct qspi_slave_config_s *cfg)
{
  return (qspi_getreg(cfg, QSPI_(STATUS_OFFSET)) &
          QSPI_(STATUS_RXFIFOLEVEL_MASK)) >>
         QSPI_(STATUS_RXFIFOLEVEL_SHIFT);
}

/****************************************************************************
 * Name: qspi_slave_txfill
 *
 * Description:
 *   Move queued TX bytes into the TXFIFO until it is full.  Called with the
 *   lock held.
 *
 ****************************************************************************/

static void qspi_slave_txfill(struct qspi_slave_priv_s *priv)
{
  const struct qspi_slave_config_s *cfg = priv->config;
  uint32_t next = priv->tx_head + priv->tx_hw;
  uint32_t space = QSPI_SLAVE_FIFO_DEPTH - qspi_slave_txlevel(cfg);
  uint32_t n;

  /* Read the level once: MIN() evaluates its arguments twice */

  n = MIN(priv->tx_tail - next, space);

  priv->tx_hw += n;
  while (n-- > 0u)
    {
      qspi_putreg(cfg, QSPI_(DATAENTRY_OFFSET)(0),
                  priv->tx_buf[next++ & QSPI_SLAVE_BUFMASK]);
    }
}

/****************************************************************************
 * Name: qspi_slave_rxdrain
 *
 * Description:
 *   Move received bytes from the RXFIFO to the RX ring.  RXF fires only on
 *   a 0 -> 1 level change, so loop until the FIFO reads empty.  Called with
 *   the lock held.
 *
 ****************************************************************************/

static void qspi_slave_rxdrain(struct qspi_slave_priv_s *priv)
{
  const struct qspi_slave_config_s *cfg = priv->config;
  uint32_t word;

  while (qspi_slave_rxlevel(cfg) > 0u)
    {
      word = qspi_getreg(cfg, QSPI_(RXEXIT_OFFSET));
      priv->frame_rx++;
      if (priv->rx_tail - priv->rx_head < QSPI_SLAVE_BUFSIZE)
        {
          priv->rx_buf[priv->rx_tail++ & QSPI_SLAVE_BUFMASK] = (uint8_t)word;
        }
#ifdef CONFIG_DEBUG_SPI_ERROR
      else
        {
          priv->rx_dropped++;
        }
#endif
    }
}

/****************************************************************************
 * Name: qspi_slave_arm
 *
 * Description:
 *   Prepare the next frame: reset the state machine and both FIFOs, then
 *   load BACON with the oldest unsent byte, or FILLER if none is queued.
 *   Called with the lock held, between frames.
 *
 ****************************************************************************/

static void qspi_slave_arm(struct qspi_slave_priv_s *priv)
{
  const struct qspi_slave_config_s *cfg = priv->config;

#ifdef CONFIG_ARCH_CHIP_FAMILY_TC3X
  /* TC3x drops BACON written after a RESETS in RUN (measured on TC375):
   * reset in PAUSE, queue BACON and one data word, then run.
   */

  qspi_putreg(cfg, QSPI_(GLOBALCON_OFFSET),
              QSPI_SLAVE_GLOBALCON | QSPI_(GLOBALCON_RESETS_SM));
  qspi_slave_reset_wait();
#else
  qspi_putreg(cfg, QSPI_(GLOBALCON_OFFSET),
              QSPI_SLAVE_GLOBALCON | QSPI_(GLOBALCON_EN) |
              QSPI_(GLOBALCON_RESETS_SM));
#endif
  qspi_putreg(cfg, QSPI_(BACONENTRY_OFFSET), QSPI_SLAVE_BACON);

  priv->tx_hw    = 0;
  priv->frame_rx = 0;
  priv->filler   = priv->tx_head == priv->tx_tail;

  if (priv->filler)
    {
      qspi_putreg(cfg, QSPI_(DATAENTRY_OFFSET)(0), QSPI_SLAVE_FILLER);
    }
  else
    {
#ifdef CONFIG_ARCH_CHIP_FAMILY_TC3X
      qspi_putreg(cfg, QSPI_(DATAENTRY_OFFSET)(0),
                  priv->tx_buf[priv->tx_head & QSPI_SLAVE_BUFMASK]);
      priv->tx_hw = 1;
#else
      qspi_slave_txfill(priv);
#endif
    }

#ifdef CONFIG_ARCH_CHIP_FAMILY_TC3X
  qspi_putreg(cfg, QSPI_(GLOBALCON_OFFSET),
              QSPI_SLAVE_GLOBALCON | QSPI_(GLOBALCON_EN));
  qspi_slave_txfill(priv);
#endif
}

/****************************************************************************
 * Name: qspi_slave_endframe
 *
 * Description:
 *   SLSI released: drop the bytes the master clocked out of the TX queue
 *   and arm the next frame.  Returns the number of TX bytes sent.
 *
 ****************************************************************************/

static uint32_t qspi_slave_endframe(struct qspi_slave_priv_s *priv)
{
  uint32_t written = priv->tx_hw + (priv->filler ? 1u : 0u);
  uint32_t level = qspi_slave_txlevel(priv->config);
  uint32_t sent = 0;

  /* An unread BACON also counts in the level */

  if (written > level)
    {
      sent = written - level - (priv->filler ? 1u : 0u);
    }

  priv->tx_head += sent;

#ifdef CONFIG_DEBUG_SPI_ERROR
  priv->frames++;
#endif
  qspi_slave_arm(priv);
  return sent;
}

/****************************************************************************
 * Name: qspi_slave_isr
 *
 * Description:
 *   Shared handler for the TX, RX, ERR and PT nodes.  The frame ends on
 *   PT2 (SLSI deasserted); the TXFIFO is topped up on every other event.
 *
 ****************************************************************************/

static int qspi_slave_isr(int irq, void *context, void *arg)
{
  struct qspi_slave_priv_s *priv = arg;
  const struct qspi_slave_config_s *cfg = priv->config;
  struct spi_slave_dev_s *dev;
  irqstate_t flags;
  uint32_t status;
  uint32_t nrx = 0;
  uint32_t ntx = 0;
  bool endframe;

  UNUSED(irq);
  UNUSED(context);

  flags = spin_lock_irqsave(&priv->lock);

  status = qspi_getreg(cfg, QSPI_(STATUS_OFFSET));
  qspi_putreg(cfg, QSPI_(FLAGSCLEAR_OFFSET),
              status & QSPI_SLAVE_FLAGS_ALL);

#ifdef CONFIG_DEBUG_SPI_ERROR
  priv->err_txunf += (status & QSPI_(ERR_TXFIFO_UNF)) != 0;
  priv->err_rxovf += (status & QSPI_(ERR_RXFIFO_OVF)) != 0;
  priv->err_slsi  += (status & QSPI_(ERR_SLSI_MISPLACED)) != 0;
#endif

  qspi_slave_rxdrain(priv);

  endframe = (status & QSPI_(STATUS_PT2F)) != 0;
  if (endframe)
    {
      nrx = priv->frame_rx;
      ntx = qspi_slave_endframe(priv);
    }
  else
    {
      qspi_slave_txfill(priv);
    }

  dev = priv->dev;
  spin_unlock_irqrestore(&priv->lock, flags);

  if (dev != NULL && nrx > 0u)
    {
      SPIS_DEV_NOTIFY(dev, SPISLAVE_RX_COMPLETE);
    }

  if (dev != NULL && ntx > 0u)
    {
      SPIS_DEV_NOTIFY(dev, SPISLAVE_TX_COMPLETE);
    }

  return OK;
}

/****************************************************************************
 * Name: qspi_slave_irq_enable
 ****************************************************************************/

static void qspi_slave_irq_enable(const struct qspi_slave_config_s *cfg,
                                  bool enable)
{
  int irq;

  for (irq = QSPI_(SRC_TX_NODE)(cfg->bus);
       irq <= QSPI_(SRC_PT_NODE)(cfg->bus); irq++)
    {
      if (enable)
        {
          up_enable_irq(irq);
        }
      else
        {
          up_disable_irq(irq);
        }
    }
}

/****************************************************************************
 * Name: qspi_slave_bind
 *
 * Description:
 *   Bind the SPI slave device, start the module (PAUSE -> RUN) and arm the
 *   first frame.  Only SPI mode 1 exists in slave mode (UM p.6439); 8-bit
 *   words for now.
 *
 ****************************************************************************/

static void qspi_slave_bind(struct spi_slave_ctrlr_s *ctrlr,
                            struct spi_slave_dev_s *dev,
                            enum spi_slave_mode_e mode, int nbits)
{
  struct qspi_slave_priv_s *priv = (struct qspi_slave_priv_s *)ctrlr;
  const struct qspi_slave_config_s *cfg = priv->config;
  irqstate_t flags;

  if (mode != SPISLAVE_MODE1 || nbits != 8)
    {
      spierr("QSPI%u: mode %d / %d bits not supported, need mode 1 / 8\n",
             cfg->bus, mode, nbits);
      return;
    }

  flags = spin_lock_irqsave(&priv->lock);

  priv->dev     = dev;
  priv->tx_head = 0;
  priv->tx_tail = 0;
  priv->rx_head = 0;
  priv->rx_tail = 0;

  qspi_putreg(cfg, QSPI_(GLOBALCON1_OFFSET), QSPI_SLAVE_GLOBALCON1);
  qspi_putreg(cfg, QSPI_(FLAGSCLEAR_OFFSET), QSPI_SLAVE_FLAGS_ALL);
  qspi_slave_arm(priv);

  spin_unlock_irqrestore(&priv->lock, flags);

  qspi_slave_irq_enable(cfg, true);
}

/****************************************************************************
 * Name: qspi_slave_unbind
 *
 * Description:
 *   Stop the module (RUN -> PAUSE), flush the FIFOs and release the SPI
 *   slave device.
 *
 ****************************************************************************/

static void qspi_slave_unbind(struct spi_slave_ctrlr_s *ctrlr)
{
  struct qspi_slave_priv_s *priv = (struct qspi_slave_priv_s *)ctrlr;
  const struct qspi_slave_config_s *cfg = priv->config;
  irqstate_t flags;

  qspi_slave_irq_enable(cfg, false);

  flags = spin_lock_irqsave(&priv->lock);

  qspi_putreg(cfg, QSPI_(GLOBALCON1_OFFSET), 0u);
  qspi_putreg(cfg, QSPI_(GLOBALCON_OFFSET),
              QSPI_SLAVE_GLOBALCON | QSPI_(GLOBALCON_RESETS_SM));
  qspi_putreg(cfg, QSPI_(FLAGSCLEAR_OFFSET), QSPI_SLAVE_FLAGS_ALL);
  priv->dev = NULL;

  spin_unlock_irqrestore(&priv->lock, flags);
}

/****************************************************************************
 * Name: qspi_slave_enqueue
 *
 * Description:
 *   Append bytes to the TX queue.  If the next frame is armed with FILLER
 *   and has not started, re-arm it so the new data goes out first.  SLSI
 *   low means the master has started it: no status bit shows that before
 *   the first byte, and a reset then corrupts the frame.
 *
 ****************************************************************************/

static int qspi_slave_enqueue(struct spi_slave_ctrlr_s *ctrlr,
                              const void *data, size_t nwords)
{
  struct qspi_slave_priv_s *priv = (struct qspi_slave_priv_s *)ctrlr;
  const uint8_t *src = data;
  irqstate_t flags;
  uint32_t tail;
  uint32_t off;
  size_t chunk;
  size_t n;

  flags = spin_lock_irqsave(&priv->lock);
  tail = priv->tx_tail;
  n = MIN(nwords, (size_t)(QSPI_SLAVE_BUFSIZE - (tail - priv->tx_head)));
  spin_unlock_irqrestore(&priv->lock, flags);

  /* Only this function writes past tx_tail: copy without the lock */

  off   = tail & QSPI_SLAVE_BUFMASK;
  chunk = MIN(n, (size_t)(QSPI_SLAVE_BUFSIZE - off));
  memcpy(&priv->tx_buf[off], src, chunk);
  memcpy(priv->tx_buf, src + chunk, n - chunk);

  flags = spin_lock_irqsave(&priv->lock);

  priv->tx_tail = tail + n;
  if (priv->dev != NULL && n > 0)
    {
      if (priv->filler && priv->frame_rx == 0u &&
          aurix_gpio_read(priv->slsi))
        {
          qspi_slave_arm(priv);
        }
      else
        {
          qspi_slave_txfill(priv);
        }
    }

  spin_unlock_irqrestore(&priv->lock, flags);
  return (int)n;
}

/****************************************************************************
 * Name: qspi_slave_qfull
 ****************************************************************************/

static bool qspi_slave_qfull(struct spi_slave_ctrlr_s *ctrlr)
{
  struct qspi_slave_priv_s *priv = (struct qspi_slave_priv_s *)ctrlr;
  irqstate_t flags;
  bool full;

  flags = spin_lock_irqsave(&priv->lock);
  full = priv->tx_tail - priv->tx_head == QSPI_SLAVE_BUFSIZE;
  spin_unlock_irqrestore(&priv->lock, flags);

  return full;
}

/****************************************************************************
 * Name: qspi_slave_qflush
 *
 * Description:
 *   Drop the queued TX bytes that are not yet in the TXFIFO.
 *
 ****************************************************************************/

static void qspi_slave_qflush(struct spi_slave_ctrlr_s *ctrlr)
{
  struct qspi_slave_priv_s *priv = (struct qspi_slave_priv_s *)ctrlr;
  irqstate_t flags;

  flags = spin_lock_irqsave(&priv->lock);
  priv->tx_tail = priv->tx_head + priv->tx_hw;
  spin_unlock_irqrestore(&priv->lock, flags);
}

/****************************************************************************
 * Name: qspi_slave_qpoll
 *
 * Description:
 *   Hand the received bytes to the device; keep what it does not take.
 *   Returns the number of bytes left.
 *
 ****************************************************************************/

static size_t qspi_slave_qpoll(struct spi_slave_ctrlr_s *ctrlr)
{
  struct qspi_slave_priv_s *priv = (struct qspi_slave_priv_s *)ctrlr;
  irqstate_t flags;
  uint32_t head;
  uint32_t off;
  size_t avail;
  size_t chunk;
  size_t taken = 0;

  flags = spin_lock_irqsave(&priv->lock);
  head  = priv->rx_head;
  avail = priv->rx_tail - head;
  spin_unlock_irqrestore(&priv->lock, flags);

  /* The ISR only writes past rx_tail: hand data over without the lock */

  off   = head & QSPI_SLAVE_BUFMASK;
  chunk = MIN(avail, (size_t)(QSPI_SLAVE_BUFSIZE - off));
  if (priv->dev != NULL && chunk > 0)
    {
      taken = SPIS_DEV_RECEIVE(priv->dev, &priv->rx_buf[off], chunk);
      taken = MIN(taken, chunk);
    }

  flags = spin_lock_irqsave(&priv->lock);
  priv->rx_head = head + taken;
  avail = priv->rx_tail - priv->rx_head;
  spin_unlock_irqrestore(&priv->lock, flags);

  return avail;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: tricore_qspi_slave_initialize
 *
 * Description:
 *   Initialize a QSPI module in the slave role.  See tricore_qspi_slave.h.
 *
 ****************************************************************************/

struct spi_slave_ctrlr_s *
tricore_qspi_slave_initialize(int bus,
                              const struct tricore_qspi_slave_pins_s *pins)
{
  struct qspi_slave_priv_s *priv;

  switch (bus)
    {
#ifdef CONFIG_TC4X_QSPI0_SLAVE
      case 0:
        priv = &g_qspi0_slave;
        break;
#endif
#ifdef CONFIG_TC4X_QSPI1_SLAVE
      case 1:
        priv = &g_qspi1_slave;
        break;
#endif
#if defined(CONFIG_TC4X_QSPI2_SLAVE) || defined(CONFIG_TC3X_QSPI2_SLAVE)
      case 2:
        priv = &g_qspi2_slave;
        break;
#endif
#if defined(CONFIG_TC4X_QSPI3_SLAVE) || defined(CONFIG_TC3X_QSPI3_SLAVE)
      case 3:
        priv = &g_qspi3_slave;
        break;
#endif
#if defined(CONFIG_TC4X_QSPI4_SLAVE) || defined(CONFIG_TC3X_QSPI4_SLAVE)
      case 4:
        priv = &g_qspi4_slave;
        break;
#endif
#ifdef CONFIG_TC4X_QSPI5_SLAVE
      case 5:
        priv = &g_qspi5_slave;
        break;
#endif
#ifdef CONFIG_TC4X_QSPI6_SLAVE
      case 6:
        priv = &g_qspi6_slave;
        break;
#endif
#ifdef CONFIG_TC4X_QSPI7_SLAVE
      case 7:
        priv = &g_qspi7_slave;
        break;
#endif
      default:
        spierr("QSPI%d is not configured as a slave\n", bus);
        return NULL;
    }

  if (!priv->initialized)
    {
      if (qspi_slave_hw_init(priv, pins) < 0)
        {
          return NULL;
        }

      priv->slsi = pins->slsi;
      irq_attach(QSPI_(SRC_TX_NODE)(bus), qspi_slave_isr, priv);
      irq_attach(QSPI_(SRC_RX_NODE)(bus), qspi_slave_isr, priv);
      irq_attach(QSPI_(SRC_ER_NODE)(bus), qspi_slave_isr, priv);
      irq_attach(QSPI_(SRC_PT_NODE)(bus), qspi_slave_isr, priv);

      priv->initialized = true;
    }

  return &priv->ctrlr;
}
