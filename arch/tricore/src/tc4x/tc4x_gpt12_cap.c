/****************************************************************************
 * arch/tricore/src/tc4x/tc4x_gpt12_cap.c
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

/* TC4x GPT12 capture thin wrapper.
 * Provides chip-specific instance data and dispatches to the common driver
 * in arch/tricore/src/aurix/tricore_gpt12_cap.c.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>
#include <stdbool.h>
#include <errno.h>
#include <debug.h>

#include "tricore_internal.h"
#include "hardware/tc4x_gpt12.h"
#include "hardware/tc4x_port.h"
#include "tc4x_gpt12_cap.h"
#include "tricore_gpt12_cap.h"

/****************************************************************************
 * Public Data
 ****************************************************************************/

/* fSPB for TC4x GPT12 */

const uint32_t g_gpt12_cap_fspb_hz = 80000000u;

/****************************************************************************
 * Private Data
 ****************************************************************************/

#ifdef CONFIG_TC4X_GPT2_CAP

static struct gpt12_cap_s g_gpt12_cap0 =
{
  .base.ops = &g_gpt12_cap_ops,
  .ct3      = false,
  .srn      = CONFIG_TC4X_GPT2_CAP_CAPREL_SRN,
};

#ifdef CONFIG_TC4X_GPT2_CAP_T3IN
static struct gpt12_cap_s g_gpt12_t3in_cap =
{
  .base.ops = &g_gpt12_cap_ops,
  .ct3      = true,
  .srn      = CONFIG_TC4X_GPT2_CAP_CAPREL_SRN,
};
#endif /* CONFIG_TC4X_GPT2_CAP_T3IN */

#endif /* CONFIG_TC4X_GPT2_CAP */

#ifdef CONFIG_TC4X_GPT1_CAP

#ifdef CONFIG_TC4X_GPT1_CAP_T2
static struct gpt12_cap_s g_gpt1_t2_cap =
{
  .base.ops   = &g_gpt12_cap_ops,
  .gpt1       = true,
  .con_offset = GPT12_T2CON_OFFSET,
  .cnt_offset = GPT12_T2_OFFSET,
  .srn        = CONFIG_TC4X_GPT1_CAP_T2_SRN,
  .pisel_mask = GPT12_PISEL_IST2IN,
  .pisel_val  = (CONFIG_TC4X_GPT1_CAP_T2IN_SEL != 0) ? GPT12_PISEL_IST2IN
                                                       : 0u,
};
#endif /* CONFIG_TC4X_GPT1_CAP_T2 */

#ifdef CONFIG_TC4X_GPT1_CAP_T4
static struct gpt12_cap_s g_gpt1_t4_cap =
{
  .base.ops   = &g_gpt12_cap_ops,
  .gpt1       = true,
  .con_offset = GPT12_T4CON_OFFSET,
  .cnt_offset = GPT12_T4_OFFSET,
  .srn        = CONFIG_TC4X_GPT1_CAP_T4_SRN,
  .pisel_mask = GPT12_PISEL_IST4IN_MASK,
  .pisel_val  = (uint32_t)CONFIG_TC4X_GPT1_CAP_T4IN_SEL
                << GPT12_PISEL_IST4IN_SHIFT,
};
#endif /* CONFIG_TC4X_GPT1_CAP_T4 */

#endif /* CONFIG_TC4X_GPT1_CAP */

/****************************************************************************
 * Private Functions
 ****************************************************************************/

#ifdef CONFIG_TC4X_GPT2_CAP_T3IN

/****************************************************************************
 * Name: tc4x_gpt12_t3in_register
 *
 *   Set the T3IN GPIO port/pin for level sampling in the ISR, then call
 *   the common gpt12_t3in_register().
 *
 ****************************************************************************/

static int tc4x_gpt12_t3in_register(int minor)
{
  FAR struct gpt12_cap_s *priv = &g_gpt12_t3in_cap;

  priv->t3in_port_in = AURIX_PORT_ADDR(CONFIG_TC4X_GPT2_CAP_T3IN_PORT)
                       + PORT_IN_OFFSET;
  priv->t3in_pin     = CONFIG_TC4X_GPT2_CAP_T3IN_PIN;

  return gpt12_t3in_register(priv, minor);
}

#endif /* CONFIG_TC4X_GPT2_CAP_T3IN */

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: tc4x_gpt12_cap_register
 *
 *   Unified capture registration entry point for TC4x.
 *
 *   minor:  0 -> CAPIN  (GPT2, /dev/cap0)
 *           2 -> T2IN   (GPT1, /dev/cap2)
 *           3 -> T3IN   (GPT2, /dev/cap3)
 *           4 -> T4IN   (GPT1, /dev/cap4)
 *
 ****************************************************************************/

int tc4x_gpt12_cap_register(int minor)
{
  int ret;

  ret = gpt12_cap_clk_enable();
  if (ret < 0)
    {
      return ret;
    }

  /* EXTRGSEL: select external pin transitions for all capture inputs
   * (all trigger-select fields = 0b0000).  TC4x-only register.
   */

  putreg32(0u, GPT12_REG(GPT12_EXTRGSEL_OFFSET));

#ifdef CONFIG_TC4X_GPT1_CAP
  if (minor == 2)
    {
#  ifdef CONFIG_TC4X_GPT1_CAP_T2
      return gpt12_gpt1_cap_register_inst(&g_gpt1_t2_cap, minor);
#  else
      cperr("ERROR: T2IN not enabled\n");
      return -ENODEV;
#  endif
    }

  if (minor == 4)
    {
#  ifdef CONFIG_TC4X_GPT1_CAP_T4
      return gpt12_gpt1_cap_register_inst(&g_gpt1_t4_cap, minor);
#  else
      cperr("ERROR: T4IN not enabled\n");
      return -ENODEV;
#  endif
    }
#endif /* CONFIG_TC4X_GPT1_CAP */

#ifdef CONFIG_TC4X_GPT2_CAP
#  ifdef CONFIG_TC4X_GPT2_CAP_T3IN
  if (minor == 3)
    {
      return tc4x_gpt12_t3in_register(minor);
    }
#  endif

  return gpt12_capin_register(&g_gpt12_cap0, minor);

#else
  cperr("ERROR: GPT2 capture not enabled; unsupported minor %d\n", minor);
  return -ENODEV;
#endif /* CONFIG_TC4X_GPT2_CAP */
}
