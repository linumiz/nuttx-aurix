/****************************************************************************
 * arch/tricore/src/tc3x/tc3x_gpt12_cap.c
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
#include <errno.h>
#include <debug.h>

#include "tricore_internal.h"
#include "tricore_gpio.h"
#include "hardware/tc3x_clock.h"
#include "hardware/tc3x_gpt12.h"
#include "hardware/tc3x_port.h"
#include "tc3x_gpt12_cap.h"
#include "tricore_gpt12_cap.h"

/****************************************************************************
 * Public Data
 ****************************************************************************/

/* fSPB for TC3x GPT12 */

const uint32_t g_gpt12_cap_fspb_hz = TC3X_FSPB_TARGET_HZ;

/****************************************************************************
 * Private Data
 ****************************************************************************/

#ifdef CONFIG_TC3X_GPT2_CAP

static struct gpt12_cap_s g_gpt12_cap0 =
{
  .base.ops = &g_gpt12_cap_ops,
  .ct3      = false,
  .srn      = CONFIG_TC3X_GPT2_CAP_CAPREL_SRN,
};

#ifdef CONFIG_TC3X_GPT2_CAP_T3IN
static struct gpt12_cap_s g_gpt12_t3in_cap =
{
  .base.ops = &g_gpt12_cap_ops,
  .ct3      = true,
  .srn      = CONFIG_TC3X_GPT2_CAP_CAPREL_SRN,
};
#endif /* CONFIG_TC3X_GPT2_CAP_T3IN */

#endif /* CONFIG_TC3X_GPT2_CAP */

#ifdef CONFIG_TC3X_GPT1_CAP

#ifdef CONFIG_TC3X_GPT1_CAP_T2
static struct gpt12_cap_s g_gpt1_t2_cap =
{
  .base.ops   = &g_gpt12_cap_ops,
  .gpt1       = true,
  .con_offset = GPT12_T2CON_OFFSET,
  .cnt_offset = GPT12_T2_OFFSET,
  .srn        = CONFIG_TC3X_GPT1_CAP_T2_SRN,

  /* IST2IN is bit 0 of PISEL; value is 0 (T2INA) or 1 (T2INB) */

  .pisel_mask = GPT12_PISEL_IST2IN,
  .pisel_val  = (CONFIG_TC3X_GPT1_CAP_T2IN_SEL != 0) ? GPT12_PISEL_IST2IN
                                                       : 0u,
};
#endif /* CONFIG_TC3X_GPT1_CAP_T2 */

#ifdef CONFIG_TC3X_GPT1_CAP_T4
static struct gpt12_cap_s g_gpt1_t4_cap =
{
  .base.ops   = &g_gpt12_cap_ops,
  .gpt1       = true,
  .con_offset = GPT12_T4CON_OFFSET,
  .cnt_offset = GPT12_T4_OFFSET,
  .srn        = CONFIG_TC3X_GPT1_CAP_T4_SRN,

  /* IST4IN is bits[7:6] of PISEL; value selects T4INA..T4IND */

  .pisel_mask = GPT12_PISEL_IST4IN_MASK,
  .pisel_val  = (uint32_t)CONFIG_TC3X_GPT1_CAP_T4IN_SEL
                << GPT12_PISEL_IST4IN_SHIFT,
};
#endif /* CONFIG_TC3X_GPT1_CAP_T4 */

#endif /* CONFIG_TC3X_GPT1_CAP */

/****************************************************************************
 * Private Functions
 ****************************************************************************/

#ifdef CONFIG_TC3X_GPT2_CAP_T3IN

/* GPIO IN register and pin bit for the T3IN input.
 * Read at RISE1 to determine edge direction for duty correction.
 * IST3IN=0: T3INA = P02.6.  Add entries here for other SEL values.
 */

#if CONFIG_TC3X_GPT2_CAP_T3IN_SEL == 0
#  define GPT12_T3IN_PORT_IN  (AURIX_PORT_ADDR(2u) + PORT_IN_OFFSET)
#  define GPT12_T3IN_PIN_BIT  6u
#else
#  error "GPT12_T3IN_PORT_IN not defined for this TC3X_GPT2_CAP_T3IN_SEL value"
#endif

/****************************************************************************
 * Name: tc3x_gpt12_t3in_register
 *
 *   Set the T3IN GPIO port/pin for level sampling in the ISR, then call
 *   the common gpt12_t3in_register().
 *
 ****************************************************************************/

static int tc3x_gpt12_t3in_register(int minor)
{
  FAR struct gpt12_cap_s *priv = &g_gpt12_t3in_cap;

  priv->t3in_port_in = GPT12_T3IN_PORT_IN;
  priv->t3in_pin     = GPT12_T3IN_PIN_BIT;

  return gpt12_t3in_register(priv, minor);
}

#endif /* CONFIG_TC3X_GPT2_CAP_T3IN */

#ifdef CONFIG_TC3X_GPT1_CAP

/****************************************************************************
 * Name: gpt12_gpt1_cap_register
 *
 *   Select the per-channel instance and call the common
 *   gpt12_gpt1_cap_register_inst().  minor: 2=T2IN, 4=T4IN.
 *
 ****************************************************************************/

static int gpt12_gpt1_cap_register(int minor)
{
  FAR struct gpt12_cap_s *priv;

  switch (minor)
    {
#ifdef CONFIG_TC3X_GPT1_CAP_T2
      case 2:
        priv = &g_gpt1_t2_cap;
        break;
#endif
#ifdef CONFIG_TC3X_GPT1_CAP_T4
      case 4:
        priv = &g_gpt1_t4_cap;
        break;
#endif
      default:
        return -EINVAL;
    }

  return gpt12_gpt1_cap_register_inst(priv, minor);
}

#endif /* CONFIG_TC3X_GPT1_CAP */

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: tc3x_gpt12_cap_register
 *
 *   Unified capture registration entry point.  Dispatches to the
 *   appropriate lower-half based on minor number:
 *
 *     minor == 0          -> CAPIN  (GPT2 T5/CAPREL, CT3=0)
 *     minor == 2 or 4     -> TxIN   (GPT1 T3/T2 or T3/T4)
 *     minor == 3          -> T3IN   (GPT2 T5/CAPREL, CT3=1)
 *
 ****************************************************************************/

int tc3x_gpt12_cap_register(int minor)
{
  int ret;

  ret = gpt12_cap_clk_enable();
  if (ret < 0)
    {
      return ret;
    }

#ifdef CONFIG_TC3X_GPT1_CAP
  if (minor == 2 || minor == 4)
    {
      return gpt12_gpt1_cap_register(minor);
    }
#endif

#ifdef CONFIG_TC3X_GPT2_CAP
#  ifdef CONFIG_TC3X_GPT2_CAP_T3IN
  if (minor == 3)
    {
      return tc3x_gpt12_t3in_register(minor);
    }
#  endif

  return gpt12_capin_register(&g_gpt12_cap0, minor);
#else
  cperr("ERROR: CAPIN not enabled; unsupported minor %d\n", minor);
  return -ENODEV;
#endif /* CONFIG_TC3X_GPT2_CAP */
}
