/****************************************************************************
 * arch/tricore/src/aurix/aurix_qspi.h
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

/* Common interrupt-driven QSPI core shared across AURIX chip families;
 * per-chip register offsets and timing differences come from the
 * "struct aurix_qspi_regmap_s" supplied by each chip's own driver.
 */

#ifndef __ARCH_TRICORE_SRC_AURIX_AURIX_QSPI_H
#define __ARCH_TRICORE_SRC_AURIX_AURIX_QSPI_H

#include <nuttx/config.h>

#include <sys/types.h>
#include <stdint.h>
#include <stdbool.h>

#include <nuttx/bits.h>
#include <nuttx/mutex.h>
#include <nuttx/semaphore.h>
#include <nuttx/spi/spi.h>

#include "tricore_internal.h"

/* BACON -- bit layout common to every AURIX QSPI generation */

#define AURIX_QSPI_BACON_LAST              BIT(0)
#define AURIX_QSPI_BACON_IPRE_SHIFT        1
#define AURIX_QSPI_BACON_IDLE_SHIFT        4
#define AURIX_QSPI_BACON_IDLE_MASK         GENMASK(6, 4)
#define AURIX_QSPI_BACON_LPRE_SHIFT        7
#define AURIX_QSPI_BACON_LEAD_SHIFT        10
#define AURIX_QSPI_BACON_LEAD_MASK         GENMASK(12, 10)
#define AURIX_QSPI_BACON_TPRE_SHIFT        13
#define AURIX_QSPI_BACON_TRAIL_SHIFT       16
#define AURIX_QSPI_BACON_TRAIL_MASK        GENMASK(18, 16)
#define AURIX_QSPI_BACON_MSB               BIT(21)
#define AURIX_QSPI_BACON_DL_SHIFT          23
#define AURIX_QSPI_BACON_DL_MASK           GENMASK(27, 23)
#define AURIX_QSPI_BACON_CS_SHIFT          28
#define AURIX_QSPI_BACON_CS_MASK           GENMASK(31, 28)

/* ECON -- bit layout common to every AURIX QSPI generation */

#define AURIX_QSPI_ECON_Q_SHIFT            0
#define AURIX_QSPI_ECON_Q_MASK             GENMASK(5, 0)
#define AURIX_QSPI_ECON_Q(v) \
        (((uint32_t)(v) << AURIX_QSPI_ECON_Q_SHIFT) & AURIX_QSPI_ECON_Q_MASK)
#define AURIX_QSPI_ECON_A_SHIFT            6
#define AURIX_QSPI_ECON_A_MASK             GENMASK(7, 6)
#define AURIX_QSPI_ECON_A(v) \
        (((uint32_t)(v) << AURIX_QSPI_ECON_A_SHIFT) & AURIX_QSPI_ECON_A_MASK)
#define AURIX_QSPI_ECON_B_SHIFT            8
#define AURIX_QSPI_ECON_B_MASK             GENMASK(9, 8)
#define AURIX_QSPI_ECON_B(v) \
        (((uint32_t)(v) << AURIX_QSPI_ECON_B_SHIFT) & AURIX_QSPI_ECON_B_MASK)
#define AURIX_QSPI_ECON_C_SHIFT            10
#define AURIX_QSPI_ECON_C_MASK             GENMASK(11, 10)
#define AURIX_QSPI_ECON_C(v) \
        (((uint32_t)(v) << AURIX_QSPI_ECON_C_SHIFT) & AURIX_QSPI_ECON_C_MASK)
#define AURIX_QSPI_ECON_CPH                BIT(12)
#define AURIX_QSPI_ECON_CPOL               BIT(13)

/* STATUS / FLAGSCLEAR / GLOBALCON1 / SSOC -- bits common to every
 * AURIX QSPI generation
 */

#define AURIX_QSPI_STATUS_ERRORFLAGS_MASK  GENMASK(8, 0)
#define AURIX_QSPI_STATUS_TXF              BIT(9)
#define AURIX_QSPI_STATUS_RXF              BIT(10)

#define AURIX_QSPI_FLAGSCLEAR_ERRORCLEAR_MASK GENMASK(8, 0)
#define AURIX_QSPI_FLAGSCLEAR_TXC          BIT(9)
#define AURIX_QSPI_FLAGSCLEAR_RXC          BIT(10)

#define AURIX_QSPI_GLOBALCON1_TXEN         BIT(9)
#define AURIX_QSPI_GLOBALCON1_RXEN         BIT(10)

#define AURIX_QSPI_SSOC_AOL_BIT(n)         BIT(0  + (n))
#define AURIX_QSPI_SSOC_OEN_BIT(n)         BIT(16 + (n))

/* GLOBALCON1.TXFM/RXFM FIFO mode encoding (value, not bit position) */

#define AURIX_QSPI_FIFO_COMBINED_MODE      0u
#define AURIX_QSPI_FIFO_SINGLE_MOVE_MODE   1u

/* Per-instance table of the register offsets and timing tuning that do
 * differ between chip families / modules.  Populated once as a const
 * struct by each chip's own static config table.
 */

struct aurix_qspi_regmap_s
{
  uintptr_t base;
  uint8_t   bus;              /* NuttX SPI bus number (for log messages) */
  uint32_t  baconentry_off;
  uint32_t  dataentry_off;    /* DATAENTRY_OFFSET(0)                     */
  uint32_t  rxexit_off;
  uint32_t  status_off;
  uint32_t  flagsclear_off;
  uint32_t  flagsclear_all_mask; /* mask written to clear all stale flags */
  uint32_t  globalcon1_off;
  uint32_t  ssoc_off;
  uint32_t  econ0_off;        /* ECON0; slot z is econ0_off + z * 4      */
  uint32_t  rxfifolevel_mask; /* already-shifted STATUS field mask       */
  uint32_t  txfm_shift;
  uint32_t  rxfm_shift;
  uint8_t   lpre;             /* BACON timing tuning (per-chip constants)*/
  uint8_t   lead;
  uint8_t   tpre;
  uint8_t   trail;
  uint8_t   ipre;
  uint8_t   idle;
  uint8_t   baud_div;            /* ECON baud rate divisor used for Q      */
  bool      log_isr_errors;      /* tc3x logs ISR error flags, tc4x does not */
};

/* Common QSPI driver state.  MUST be the first member of every chip's
 * private driver struct: "spidev" must sit at offset 0 so that casting
 * FAR struct spi_dev_s * (== &priv->common.spidev) to
 * FAR struct aurix_qspi_priv_s * is valid in every ops callback.
 */

struct aurix_qspi_priv_s
{
  struct spi_dev_s  spidev;
  FAR const struct aurix_qspi_regmap_s *regmap;
  mutex_t           lock;
  uint32_t          fclk;         /* Module input clock (tc3x fSPB, tc4x fPER) */
  uint32_t          frequency;
  uint32_t          actual_freq;
  enum spi_mode_e   mode;
  uint8_t           nbits;
  uint8_t           cs;
  uint8_t           default_cs;   /* SLSO used for SPIDEVID_INDEX() == 0 */
  bool              initialized;

  /* Interrupt-driven transfer state */

  sem_t             sem_transfer;
  volatile bool     transfer_active;
  FAR const void   *tx_buf;
  FAR void         *rx_buf;
  size_t            tx_remaining;
  size_t            rx_remaining;
  size_t            tx_idx;
  size_t            rx_idx;
};

static inline uint32_t aurix_qspi_getreg(FAR const struct aurix_qspi_regmap_s *rm,
                                         uint32_t off)
{
  return getreg32(rm->base + off);
}

static inline void aurix_qspi_putreg(FAR const struct aurix_qspi_regmap_s *rm,
                                     uint32_t off, uint32_t v)
{
  putreg32(v, rm->base + off);
}

static inline void aurix_qspi_modreg(FAR const struct aurix_qspi_regmap_s *rm,
                                     uint32_t off, uint32_t setbits,
                                     uint32_t clrbits)
{
  modreg32(setbits, setbits | clrbits, rm->base + off);
}

/* Shared QSPI core, implemented in aurix_qspi.c */

uint32_t aurix_qspi_bacon_base(FAR const struct aurix_qspi_priv_s *priv);

/* Recomputes ECONz from priv->fclk and reapplies SSOC for the current CS. */

void aurix_qspi_reconfigure(FAR struct aurix_qspi_priv_s *priv);

void aurix_qspi_apply_cs(FAR const struct aurix_qspi_priv_s *priv);

void aurix_qspi_drain_rx(FAR const struct aurix_qspi_regmap_s *rm);

int aurix_qspi_lock(FAR struct spi_dev_s *dev, bool lock);

void aurix_qspi_select(FAR struct spi_dev_s *dev, uint32_t devid,
                       bool selected);

uint32_t aurix_qspi_setfrequency(FAR struct spi_dev_s *dev,
                                 uint32_t frequency);

void aurix_qspi_setmode(FAR struct spi_dev_s *dev, enum spi_mode_e mode);

void aurix_qspi_setbits(FAR struct spi_dev_s *dev, int nbits);

uint8_t aurix_qspi_status(FAR struct spi_dev_s *dev, uint32_t devid);

uint32_t aurix_qspi_send(FAR struct spi_dev_s *dev, uint32_t wd);

/* Returns OK or -ETIMEDOUT; aurix_qspi_exchange() is the void wrapper. */

int aurix_qspi_transfer(FAR struct spi_dev_s *dev, FAR const void *txbuffer,
                        FAR void *rxbuffer, size_t nwords);

void aurix_qspi_exchange(FAR struct spi_dev_s *dev, FAR const void *txbuffer,
                         FAR void *rxbuffer, size_t nwords);

void aurix_qspi_sndblock(FAR struct spi_dev_s *dev, FAR const void *buffer,
                         size_t nwords);

void aurix_qspi_recvblock(FAR struct spi_dev_s *dev, FAR void *buffer,
                          size_t nwords);

int aurix_qspi_isr_core(FAR struct aurix_qspi_priv_s *priv);

#endif /* __ARCH_TRICORE_SRC_AURIX_AURIX_QSPI_H */
