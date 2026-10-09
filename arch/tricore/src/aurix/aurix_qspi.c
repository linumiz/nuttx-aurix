/****************************************************************************
 * arch/tricore/src/aurix/aurix_qspi.c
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

/* Shared FIFO/ISR/exchange core for the interrupt-driven AURIX QSPI lower
 * half drivers; operates only on aurix_qspi_priv_s/regmap_s, so it has no
 * chip-specific register or timing knowledge.
 */

#include <nuttx/config.h>

#include <sys/types.h>
#include <stdint.h>
#include <stdbool.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/irq.h>
#include <nuttx/semaphore.h>
#include <nuttx/spi/spi.h>

#include "aurix_qspi.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/* Build the next BACON+DATA pair and push it to the TX FIFO
 * (combined mode).
 */

static void aurix_qspi_isr_txload(FAR struct aurix_qspi_priv_s *priv)
{
  FAR const struct aurix_qspi_regmap_s *rm = priv->regmap;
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

  bacon = aurix_qspi_bacon_base(priv) | (last ? AURIX_QSPI_BACON_LAST : 0u);

  aurix_qspi_putreg(rm, rm->baconentry_off, bacon);
  aurix_qspi_putreg(rm, rm->dataentry_off, tx);

  priv->tx_idx++;
  priv->tx_remaining--;
}

/* Read one word from RXEXIT into rx_buf (single-move mode). */

static void aurix_qspi_isr_rxread(FAR struct aurix_qspi_priv_s *priv)
{
  FAR const struct aurix_qspi_regmap_s *rm = priv->regmap;
  uint32_t rx = aurix_qspi_getreg(rm, rm->rxexit_off);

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

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/* Common BACON fields shared by every frame of a transfer; caller ORs in
 * LAST as needed.  Timing tuning values (lpre/lead/tpre/trail/ipre/idle)
 * come from the per-chip regmap table -- the bit shifts themselves are
 * identical across every AURIX QSPI generation.
 */

uint32_t aurix_qspi_bacon_base(FAR const struct aurix_qspi_priv_s *priv)
{
  FAR const struct aurix_qspi_regmap_s *rm = priv->regmap;

  return ((priv->cs << AURIX_QSPI_BACON_CS_SHIFT) & AURIX_QSPI_BACON_CS_MASK)
       | (((uint32_t)(priv->nbits - 1) << AURIX_QSPI_BACON_DL_SHIFT) &
          AURIX_QSPI_BACON_DL_MASK)
       | AURIX_QSPI_BACON_MSB
       | ((uint32_t)rm->lpre << AURIX_QSPI_BACON_LPRE_SHIFT)
       | (((uint32_t)rm->lead << AURIX_QSPI_BACON_LEAD_SHIFT) &
          AURIX_QSPI_BACON_LEAD_MASK)
       | ((uint32_t)rm->tpre << AURIX_QSPI_BACON_TPRE_SHIFT)
       | (((uint32_t)rm->trail << AURIX_QSPI_BACON_TRAIL_SHIFT) &
          AURIX_QSPI_BACON_TRAIL_MASK)
       | ((uint32_t)rm->ipre << AURIX_QSPI_BACON_IPRE_SHIFT)
       | (((uint32_t)rm->idle << AURIX_QSPI_BACON_IDLE_SHIFT) &
          AURIX_QSPI_BACON_IDLE_MASK);
}

/* Engine-driven /CS: OEN[cs]=1 (engine drives the pad), AOL[cs]=0
 * (active LOW).  Engine holds idle = HIGH between BACON frames and
 * deactivates after BACON.LAST=1.
 */

void aurix_qspi_apply_cs(FAR const struct aurix_qspi_priv_s *priv)
{
  FAR const struct aurix_qspi_regmap_s *rm = priv->regmap;
  uint32_t ssoc = aurix_qspi_getreg(rm, rm->ssoc_off);

  ssoc |=  AURIX_QSPI_SSOC_OEN_BIT(priv->cs);
  ssoc &= ~AURIX_QSPI_SSOC_AOL_BIT(priv->cs);
  aurix_qspi_putreg(rm, rm->ssoc_off, ssoc);
}

/* Drops the previous SLSO output enable before moving to the new slave. */

static bool aurix_qspi_switch_cs(FAR struct aurix_qspi_priv_s *priv,
                                 uint8_t cs)
{
  FAR const struct aurix_qspi_regmap_s *rm = priv->regmap;
  uint32_t ssoc;

  if (cs == priv->cs)
    {
      return false;
    }

  ssoc = aurix_qspi_getreg(rm, rm->ssoc_off);
  ssoc &= ~AURIX_QSPI_SSOC_OEN_BIT(priv->cs);
  aurix_qspi_putreg(rm, rm->ssoc_off, ssoc);

  priv->cs = cs;
  return true;
}

/* SCLK = fclk / ((Q + 1) * baud_div), with A=1, B=0, C=2 in ECON. */

static uint32_t aurix_qspi_compute_econ(
                                 FAR const struct aurix_qspi_priv_s *priv,
                                 uint32_t freq, FAR uint32_t *out_econ)
{
  uint32_t div = priv->regmap->baud_div;
  uint32_t a = 1u;
  uint32_t q;
  uint32_t actual;
  uint32_t econ;

  if (freq == 0u)
    {
      freq = 1000000u;
    }

  q = (priv->fclk + freq * div - 1u) / (freq * div);
  if (q == 0u)
    {
      q = 1u;
    }

  q -= 1u;
  if (q > 63u)
    {
      q = 63u;               /* Q is a 6-bit field */
    }

  actual = priv->fclk / ((q + 1u) * div);

  econ = AURIX_QSPI_ECON_Q(q)
       | AURIX_QSPI_ECON_A(a)
       | AURIX_QSPI_ECON_B(0u)
       | AURIX_QSPI_ECON_C(2u);

  if (priv->mode == SPIDEV_MODE1 || priv->mode == SPIDEV_MODE3)
    {
      econ |= AURIX_QSPI_ECON_CPH;
    }

  if (priv->mode == SPIDEV_MODE2 || priv->mode == SPIDEV_MODE3)
    {
      econ |= AURIX_QSPI_ECON_CPOL;
    }

  *out_econ = econ;
  return actual;
}

/* Recalculate and apply ECONz (baud rate + mode) and SSOC (CS enable)
 * after any change to frequency, mode, nbits, or cs.
 */

void aurix_qspi_reconfigure(FAR struct aurix_qspi_priv_s *priv)
{
  FAR const struct aurix_qspi_regmap_s *rm = priv->regmap;
  uint8_t slot = priv->cs & 0x07u;  /* ECON0..7 only; SLSO N, N+8 share */
  uint32_t econ;

  priv->actual_freq = aurix_qspi_compute_econ(priv, priv->frequency, &econ);
  aurix_qspi_putreg(rm, rm->econ0_off + ((uint32_t)slot * 4u), econ);
  aurix_qspi_apply_cs(priv);

  spiinfo("QSPI%u cs=%u slot=%u mode=%d nbits=%u f=%lu actual=%lu "
          "econ=0x%08lx\n",
          rm->bus, priv->cs, slot, priv->mode, priv->nbits,
          (unsigned long)priv->frequency,
          (unsigned long)priv->actual_freq,
          (unsigned long)econ);
}

void aurix_qspi_select(FAR struct spi_dev_s *dev, uint32_t devid,
                       bool selected)
{
  FAR struct aurix_qspi_priv_s *priv = (FAR struct aurix_qspi_priv_s *)dev;
  uint8_t cs;

  if (SPIDEVID_INDEX(devid) == 0)
    {
      cs = priv->default_cs;
    }
  else
    {
      cs = (uint8_t)(SPIDEVID_INDEX(devid) & 0x0fu);
    }

  if (aurix_qspi_switch_cs(priv, cs))
    {
      aurix_qspi_reconfigure(priv);
    }

  UNUSED(selected); /* Hardware manages assertion timing via BACON */
}

uint32_t aurix_qspi_setfrequency(FAR struct spi_dev_s *dev,
                                 uint32_t frequency)
{
  FAR struct aurix_qspi_priv_s *priv = (FAR struct aurix_qspi_priv_s *)dev;

  if (priv->frequency == frequency && priv->actual_freq != 0u)
    {
      return priv->actual_freq;
    }

  priv->frequency = frequency;
  aurix_qspi_reconfigure(priv);

  return priv->actual_freq;
}

void aurix_qspi_setmode(FAR struct spi_dev_s *dev, enum spi_mode_e mode)
{
  FAR struct aurix_qspi_priv_s *priv = (FAR struct aurix_qspi_priv_s *)dev;

  if (priv->mode == mode)
    {
      return;
    }

  priv->mode = mode;
  aurix_qspi_reconfigure(priv);
}

void aurix_qspi_drain_rx(FAR const struct aurix_qspi_regmap_s *rm)
{
  uint32_t timeout;
  uint32_t status;

  timeout = 16;
  while (timeout--)
    {
      status = aurix_qspi_getreg(rm, rm->status_off);
      if ((status & rm->rxfifolevel_mask) == 0u)
        {
          break;
        }

      (void)aurix_qspi_getreg(rm, rm->rxexit_off);
    }
}

int aurix_qspi_lock(FAR struct spi_dev_s *dev, bool lock)
{
  FAR struct aurix_qspi_priv_s *priv = (FAR struct aurix_qspi_priv_s *)dev;

  return lock ? nxmutex_lock(&priv->lock) : nxmutex_unlock(&priv->lock);
}

void aurix_qspi_setbits(FAR struct spi_dev_s *dev, int nbits)
{
  FAR struct aurix_qspi_priv_s *priv = (FAR struct aurix_qspi_priv_s *)dev;

  if (nbits < 2 || nbits > 32)
    {
      spierr("QSPI%u: invalid nbits=%d (allowed 2..32)\n",
             priv->regmap->bus, nbits);
      return;
    }

  priv->nbits = (uint8_t)nbits;
}

uint8_t aurix_qspi_status(FAR struct spi_dev_s *dev, uint32_t devid)
{
  UNUSED(dev);
  UNUSED(devid);
  return SPI_STATUS_PRESENT;
}

uint32_t aurix_qspi_send(FAR struct spi_dev_s *dev, uint32_t wd)
{
  uint32_t rx = 0u;

  if (aurix_qspi_transfer(dev, &wd, &rx, 1u) < 0)
    {
      return 0u;
    }

  return rx;
}

/* One SPI_EXCHANGE = one CS-held block. LAST=0 on the first nwords-1
 * entries (engine keeps SLSO asserted in EXPECT state); LAST=1 only on
 * the final entry (engine deactivates SLSO at the end of the block).
 */

int aurix_qspi_transfer(FAR struct spi_dev_s *dev, FAR const void *txbuffer,
                        FAR void *rxbuffer, size_t nwords)
{
  FAR struct aurix_qspi_priv_s *priv = (FAR struct aurix_qspi_priv_s *)dev;
  FAR const struct aurix_qspi_regmap_s *rm = priv->regmap;
  irqstate_t irqflags;
  uint32_t gc1;
  int ret;

  if (nwords == 0)
    {
      return OK;
    }

  irqflags = enter_critical_section();

  aurix_qspi_drain_rx(rm);

  aurix_qspi_putreg(rm, rm->flagsclear_off, rm->flagsclear_all_mask);

  priv->tx_buf       = txbuffer;
  priv->rx_buf       = rxbuffer;
  priv->tx_remaining = nwords;
  priv->rx_remaining = nwords;
  priv->tx_idx       = 0u;
  priv->rx_idx       = 0u;

  gc1 = (AURIX_QSPI_FIFO_SINGLE_MOVE_MODE << rm->rxfm_shift)
      | (AURIX_QSPI_FIFO_COMBINED_MODE << rm->txfm_shift)
      | AURIX_QSPI_GLOBALCON1_RXEN;
  aurix_qspi_putreg(rm, rm->globalcon1_off, gc1);

  aurix_qspi_isr_txload(priv);
  priv->transfer_active = true;

  aurix_qspi_modreg(rm, rm->globalcon1_off, AURIX_QSPI_GLOBALCON1_TXEN, 0u);

  leave_critical_section(irqflags);

  ret = nxsem_tickwait_uninterruptible(&priv->sem_transfer, SEC2TICK(2));

  priv->transfer_active = false;
  aurix_qspi_putreg(rm, rm->globalcon1_off, 0u);

  if (ret < 0)
    {
      spierr("QSPI%u: transfer timeout, tx_remaining=%zu rx_remaining=%zu\n",
             rm->bus, priv->tx_remaining, priv->rx_remaining);



      aurix_qspi_drain_rx(rm);
      aurix_qspi_putreg(rm, rm->flagsclear_off, rm->flagsclear_all_mask);
    }

  return ret;
}

void aurix_qspi_exchange(FAR struct spi_dev_s *dev, FAR const void *txbuffer,
                         FAR void *rxbuffer, size_t nwords)
{
  /* struct spi_ops_s::exchange is void; use aurix_qspi_transfer() for status. */

  aurix_qspi_transfer(dev, txbuffer, rxbuffer, nwords);
}

void aurix_qspi_sndblock(FAR struct spi_dev_s *dev, FAR const void *buffer,
                         size_t nwords)
{
  aurix_qspi_exchange(dev, buffer, NULL, nwords);
}

void aurix_qspi_recvblock(FAR struct spi_dev_s *dev, FAR void *buffer,
                          size_t nwords)
{
  aurix_qspi_exchange(dev, NULL, buffer, nwords);
}

/* Shared ISR body for QSPI TX, RX, and ERR nodes.  Loads next BACON+DATA
 * on TXF, drains one word on RXF, clears error flags, and posts
 * sem_transfer once both tx_remaining and rx_remaining reach 0.
 */

int aurix_qspi_isr_core(FAR struct aurix_qspi_priv_s *priv)
{
  FAR const struct aurix_qspi_regmap_s *rm = priv->regmap;
  uint32_t status;

  status = aurix_qspi_getreg(rm, rm->status_off);

  if (status & AURIX_QSPI_STATUS_TXF)
    {
      aurix_qspi_putreg(rm, rm->flagsclear_off, AURIX_QSPI_FLAGSCLEAR_TXC);
      if (priv->tx_remaining > 0u)
        {
          aurix_qspi_isr_txload(priv);
        }
    }

  if (status & AURIX_QSPI_STATUS_RXF)
    {
      aurix_qspi_putreg(rm, rm->flagsclear_off, AURIX_QSPI_FLAGSCLEAR_RXC);
      if (priv->rx_remaining > 0u)
        {
          aurix_qspi_isr_rxread(priv);
        }
    }

  if (status & AURIX_QSPI_STATUS_ERRORFLAGS_MASK)
    {
      if (rm->log_isr_errors)
        {
          spierr("QSPI%u: error flags=0x%03lx\n", rm->bus,
                 (unsigned long)(status & AURIX_QSPI_STATUS_ERRORFLAGS_MASK));
        }

      aurix_qspi_putreg(rm, rm->flagsclear_off,
                        AURIX_QSPI_FLAGSCLEAR_ERRORCLEAR_MASK);
    }

  if (priv->transfer_active &&
      priv->tx_remaining == 0u && priv->rx_remaining == 0u)
    {
      priv->transfer_active = false;
      nxsem_post(&priv->sem_transfer);
    }

  return OK;
}
