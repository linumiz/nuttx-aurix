/****************************************************************************
 * arch/tricore/src/aurix/tricore_gpt12_cap.h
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

/* Common GPT12 capture lower-half driver types and prototypes.
 * Shared by TC3x and TC4x; each chip provides only a thin wrapper
 * (chip-specific instance data and registration dispatch).
 */

#ifndef __ARCH_TRICORE_SRC_AURIX_TRICORE_GPT12_CAP_H
#define __ARCH_TRICORE_SRC_AURIX_TRICORE_GPT12_CAP_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>
#include <stdbool.h>

#include <nuttx/timers/capture.h>

/* Include the active chip's GPT12 register definitions and GPT12_REG()
 * accessor.
 */

#if defined(CONFIG_TC3X_GPT2_CAP) || defined(CONFIG_TC3X_GPT1_CAP)
#  include "../tc3x/hardware/tc3x_gpt12.h"
#  define GPT12_BASE  CONFIG_TC3X_GPT120_BASE
#  ifndef GPT12_REG
#    define GPT12_REG(off)  (GPT12_BASE + (off))
#  endif
#elif defined(CONFIG_TC4X_GPT2_CAP) || defined(CONFIG_TC4X_GPT1_CAP)
#  include "../tc4x/hardware/tc4x_gpt12.h"
#  define GPT12_BASE  CONFIG_TC4X_GPT120_BASE
#  ifndef GPT12_REG
#    define GPT12_REG(off)  TC4X_GPT12_REG(GPT12_BASE, (off))
#  endif
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Capture state machine */

#define CAP_STATE_IDLE    0u
#define CAP_STATE_RISE1   1u
#define CAP_STATE_FALL    2u
#define CAP_STATE_RISE2   3u

#define GPT12_CAP_DEVPATH_LEN    16
#define GPT12_CAP_CLC_TIMEOUT    100000u

/* Enable aliases - defined when the respective block is enabled. */

#if defined(CONFIG_TC3X_GPT2_CAP) || defined(CONFIG_TC4X_GPT2_CAP)
#  define GPT12_CAP_GPT2_ENABLED
#endif

#if defined(CONFIG_TC3X_GPT1_CAP) || defined(CONFIG_TC4X_GPT1_CAP)
#  define GPT12_CAP_GPT1_ENABLED
#endif

#if defined(CONFIG_TC3X_GPT2_CAP_T3IN) || defined(CONFIG_TC4X_GPT2_CAP_T3IN)
#  define GPT12_CAP_T3IN_ENABLED
#endif

/* T5I prescaler / pin-select aliases - map chip Kconfig names to common
 * symbols used inside tricore_gpt12_cap.c.
 */

#if defined(CONFIG_TC3X_GPT2_CAP)
#  define GPT12_CAP_GPT2_T5I        CONFIG_TC3X_GPT2_CAP_T5I
#  define GPT12_CAP_GPT2_CAPIN_SEL  CONFIG_TC3X_GPT2_CAP_CAPIN_SEL
#elif defined(CONFIG_TC4X_GPT2_CAP)
#  define GPT12_CAP_GPT2_T5I        CONFIG_TC4X_GPT2_CAP_T5I
#  define GPT12_CAP_GPT2_CAPIN_SEL  CONFIG_TC4X_GPT2_CAP_CAPIN_SEL
#endif

#if defined(CONFIG_TC3X_GPT2_CAP_T3IN)
#  define GPT12_CAP_GPT2_T3IN_SEL   CONFIG_TC3X_GPT2_CAP_T3IN_SEL
#elif defined(CONFIG_TC4X_GPT2_CAP_T3IN)
#  define GPT12_CAP_GPT2_T3IN_SEL   CONFIG_TC4X_GPT2_CAP_T3IN_SEL
#endif

/* T3I prescaler alias for GPT1 */

#if defined(CONFIG_TC3X_GPT1_CAP)
#  define GPT12_CAP_GPT1_T3I        CONFIG_TC3X_GPT1_CAP_T3I
#elif defined(CONFIG_TC4X_GPT1_CAP)
#  define GPT12_CAP_GPT1_T3I        CONFIG_TC4X_GPT1_CAP_T3I
#endif

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* Lower-half private state for one GPT12 capture channel.
 * Covers all paths: CAPIN, T3IN (GPT2) and T2IN/T4IN (GPT1).
 * priv->gpt1 selects the hardware path.
 */

struct gpt12_cap_s
{
  struct cap_lowerhalf_s  base;         /* Must be first for upcast */
  uint32_t                freq_hz;      /* Measured frequency */
  uint8_t                 duty_pct;     /* Duty cycle */
  uint32_t                edges;        /* Complete period count */

  /* Three-point state machine */

  uint8_t                 cap_state;    /* CAP_STATE_* */
  uint16_t                t1;           /* First-edge timestamp */
  uint16_t                t2;           /* Second-edge timestamp */

  bool                    running;
  bool                    gpt1;         /* true=GPT1 (T2/T4), false=GPT2 */

  /* GPT2 (T5/CAPREL) fields */

  uint32_t                f_hz;         /* Timer tick frequency */
  bool                    ct3;          /* CT3=1: T3IN trigger; CT3=0: CAPIN */
  bool                    t1_rising;    /* T3IN: true if first edge rising */

  /* GPT1 (T2/T4 + T3 timebase) fields */

  uint16_t                con_offset;   /* TxCON register offset */
  uint16_t                cnt_offset;   /* Tx count register offset */
  int                     srn;          /* NuttX IRQ number */
  uint16_t                pisel_mask;   /* PISEL bits to configure */
  uint16_t                pisel_val;    /* PISEL value to write */

  /* T3IN GPIO pin read (set by chip wrapper; zero if T3IN not used) */

  uintptr_t               t3in_port_in; /* GPIO port IN register address */
  uint8_t                 t3in_pin;     /* Pin bit number within IN register */
};

/****************************************************************************
 * Public Data
 ****************************************************************************/

/* Ops table defined in tricore_gpt12_cap.c */

extern const struct cap_ops_s g_gpt12_cap_ops;

/* fSPB provided by the chip-specific thin wrapper */

extern const uint32_t g_gpt12_cap_fspb_hz;

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/* Clock enable - must be called once before any channel registers */

int gpt12_cap_clk_enable(void);

/* Per-instance register helpers called from the chip thin wrapper */

int gpt12_capin_register(FAR struct gpt12_cap_s *priv, int minor);
int gpt12_t3in_register(FAR struct gpt12_cap_s *priv, int minor);
int gpt12_gpt1_cap_register_inst(FAR struct gpt12_cap_s *priv, int minor);

#endif /* __ARCH_TRICORE_SRC_AURIX_TRICORE_GPT12_CAP_H */
