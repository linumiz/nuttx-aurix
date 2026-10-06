/****************************************************************************
 * arch/tricore/src/aurix/tricore_gpt12_cap.c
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

/* Shared GPT12 capture lower-half driver for TC3x and TC4x.
 * All register accesses go through GPT12_REG(offset), resolved at compile
 * time by tricore_gpt12_cap.h to the chip enabled in the build.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <assert.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/bits.h>
#include <nuttx/timers/capture.h>

#include "tricore_internal.h"
#include "tricore_gpt12_cap.h"

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int gpt12_cap_start(FAR struct cap_lowerhalf_s *lower);
static int gpt12_cap_stop(FAR struct cap_lowerhalf_s *lower);
static int gpt12_cap_getduty(FAR struct cap_lowerhalf_s *lower,
                              FAR uint8_t *duty);
static int gpt12_cap_getfreq(FAR struct cap_lowerhalf_s *lower,
                              FAR uint32_t *freq);
static int gpt12_cap_getedges(FAR struct cap_lowerhalf_s *lower,
                               FAR uint32_t *edges);
static int gpt12_cap_ioctl(FAR struct cap_lowerhalf_s *lower,
                            int cmd, unsigned long arg);
static int gpt12_cap_start_hw(FAR struct gpt12_cap_s *priv);
static int gpt12_cap_stop_hw(FAR struct gpt12_cap_s *priv);
static int gpt12_cap_isr(int irq, FAR void *context, FAR void *arg);
static void gpt12_cap_reset_state(FAR struct gpt12_cap_s *priv);
static int  gpt12_cap_do_register(FAR struct gpt12_cap_s *priv, int minor);

extern void aurix_cpu_endinit_enable(bool enable);

/****************************************************************************
 * Private Data
 ****************************************************************************/

const struct cap_ops_s g_gpt12_cap_ops =
{
  .start    = gpt12_cap_start,
  .stop     = gpt12_cap_stop,
  .getduty  = gpt12_cap_getduty,
  .getfreq  = gpt12_cap_getfreq,
  .getedges = gpt12_cap_getedges,
  .ioctl    = gpt12_cap_ioctl,
};

#ifdef GPT12_CAP_GPT2_ENABLED
static bool g_gpt2_caprel_busy;
#endif

#ifdef GPT12_CAP_GPT1_ENABLED
static int g_gpt1_t3_users;
#endif

/****************************************************************************
 * Private Functions (ops)
 ****************************************************************************/

/****************************************************************************
 * Name: gpt12_cap_getduty
 ****************************************************************************/

static int gpt12_cap_getduty(FAR struct cap_lowerhalf_s *lower,
                              FAR uint8_t *duty)
{
  FAR struct gpt12_cap_s *priv = (FAR struct gpt12_cap_s *)lower;

  DEBUGASSERT(duty != NULL);
  *duty = priv->duty_pct;
  return OK;
}

/****************************************************************************
 * Name: gpt12_cap_getfreq
 ****************************************************************************/

static int gpt12_cap_getfreq(FAR struct cap_lowerhalf_s *lower,
                              FAR uint32_t *freq)
{
  FAR struct gpt12_cap_s *priv = (FAR struct gpt12_cap_s *)lower;

  DEBUGASSERT(freq != NULL);
  *freq = priv->freq_hz;
  return OK;
}

/****************************************************************************
 * Name: gpt12_cap_getedges
 ****************************************************************************/

static int gpt12_cap_getedges(FAR struct cap_lowerhalf_s *lower,
                               FAR uint32_t *edges)
{
  FAR struct gpt12_cap_s *priv = (FAR struct gpt12_cap_s *)lower;

  DEBUGASSERT(edges != NULL);
  *edges = priv->edges;
  return OK;
}

/****************************************************************************
 * Name: gpt12_cap_ioctl
 ****************************************************************************/

static int gpt12_cap_ioctl(FAR struct cap_lowerhalf_s *lower,
                            int cmd, unsigned long arg)
{
  UNUSED(lower);
  UNUSED(cmd);
  UNUSED(arg);
  return -ENOTTY;
}

/****************************************************************************
 * Private Functions (helpers)
 ****************************************************************************/

/****************************************************************************
 * Name: gpt12_cap_reset_state
 ****************************************************************************/

static void gpt12_cap_reset_state(FAR struct gpt12_cap_s *priv)
{
  priv->cap_state = CAP_STATE_RISE1;
  priv->t1        = 0u;
  priv->t2        = 0u;
  priv->freq_hz   = 0u;
  priv->duty_pct  = 0u;
  priv->edges     = 0u;
}

/****************************************************************************
 * Name: gpt12_cap_do_register
 ****************************************************************************/

static int gpt12_cap_do_register(FAR struct gpt12_cap_s *priv, int minor)
{
  char devpath[GPT12_CAP_DEVPATH_LEN];
  int  ret;

  snprintf(devpath, sizeof(devpath), "/dev/cap%d", minor);
  ret = cap_register(devpath, &priv->base);
  if (ret < 0)
    {
      cperr("ERROR: cap_register(%s) failed: %d\n", devpath, ret);
    }

  return ret;
}

/****************************************************************************
 * Name: gpt12_cap_isr
 *
 *   Unified capture ISR for GPT1 (T2IN/T4IN) and GPT2 (CAPIN/T3IN).
 *   Advances the three-point state machine on each captured edge.
 *
 ****************************************************************************/

static int gpt12_cap_isr(int irq, FAR void *context, FAR void *arg)
{
  FAR struct gpt12_cap_s *priv = (FAR struct gpt12_cap_s *)arg;
  uint16_t t_cap;
  uint16_t period;
  uint16_t pulse;

  UNUSED(irq);
  UNUSED(context);

  if (priv->gpt1)
    {
      t_cap = (uint16_t)(getreg32(GPT12_REG(priv->cnt_offset)) & 0xffffu);
    }
  else
    {
      /* GPT2: read and clear CAPREL */

      t_cap = (uint16_t)(getreg32(GPT12_REG(GPT12_CAPREL_OFFSET)) &
                         GPT12_CAPREL_MASK);
      putreg32(0u, GPT12_REG(GPT12_CAPREL_OFFSET));
    }

  switch (priv->cap_state)
    {
      case CAP_STATE_RISE1:
        priv->t1 = t_cap;

        if (priv->gpt1)
          {
            modreg32((GPT12_TXCON_TXI_PIN_NEG << GPT12_TXCON_TXI_SHIFT),
                     GPT12_TXCON_TXI_MASK,
                     GPT12_REG(priv->con_offset));
          }
        else if (priv->ct3)
          {
#ifdef GPT12_CAP_T3IN_ENABLED
            /* Sample GPIO to determine edge direction */

            priv->t1_rising =
              (bool)((getreg32(priv->t3in_port_in) >> priv->t3in_pin) & 1u);
#endif
          }
        else
          {
            modreg32(GPT12_T5CON_CI_FALLING, GPT12_T5CON_CI_MASK,
                     GPT12_REG(GPT12_T5CON_OFFSET));
          }

        priv->cap_state = CAP_STATE_FALL;
        break;

      case CAP_STATE_FALL:
        priv->t2 = t_cap;

        if (priv->gpt1)
          {
            modreg32((GPT12_TXCON_TXI_PIN_POS << GPT12_TXCON_TXI_SHIFT),
                     GPT12_TXCON_TXI_MASK,
                     GPT12_REG(priv->con_offset));
          }
        else if (!priv->ct3)
          {
            modreg32(GPT12_T5CON_CI_RISING, GPT12_T5CON_CI_MASK,
                     GPT12_REG(GPT12_T5CON_OFFSET));
          }

        priv->cap_state = CAP_STATE_RISE2;
        break;

      case CAP_STATE_RISE2:
        period = t_cap    - priv->t1;
        pulse  = priv->t2 - priv->t1;

        /* T3IN: RISE1 may have been falling - pulse is LOW time; invert. */

        if (!priv->gpt1 && priv->ct3 && !priv->t1_rising && period > 0u)
          {
            pulse = period - pulse;
          }

        if (period > 0u)
          {
            priv->freq_hz  = priv->f_hz / (uint32_t)period;
            priv->duty_pct =
              (uint8_t)(((uint32_t)pulse * 100u) / (uint32_t)period);
            priv->edges++;
          }

        priv->t1 = t_cap;

        if (priv->gpt1)
          {
            modreg32((GPT12_TXCON_TXI_PIN_NEG << GPT12_TXCON_TXI_SHIFT),
                     GPT12_TXCON_TXI_MASK,
                     GPT12_REG(priv->con_offset));
          }
        else if (!priv->ct3)
          {
            modreg32(GPT12_T5CON_CI_FALLING, GPT12_T5CON_CI_MASK,
                     GPT12_REG(GPT12_T5CON_OFFSET));
          }

        priv->cap_state = CAP_STATE_FALL;
        break;

      default:
        break;
    }

  return OK;
}

/****************************************************************************
 * Name: gpt12_cap_start_hw
 ****************************************************************************/

static int gpt12_cap_start_hw(FAR struct gpt12_cap_s *priv)
{
  irqstate_t flags;
  int        ret;

  if (priv->running)
    {
      return OK;
    }

#ifdef GPT12_CAP_GPT1_ENABLED
  if (priv->gpt1)
    {
      if ((getreg32(GPT12_REG(GPT12_T3CON_OFFSET)) & GPT12_T3CON_T3R) &&
          ((getreg32(GPT12_REG(GPT12_T2CON_OFFSET)) & GPT12_TXCON_TXM_MASK)
           == GPT12_TXCON_TXM_RELOAD))
        {
          cperr("ERROR: GPT1 PWM active; capture cannot start\n");
          return -EBUSY;
        }
    }
  else
#endif
    {
#ifdef GPT12_CAP_GPT2_ENABLED
      if (getreg32(GPT12_REG(GPT12_T6CON_OFFSET)) & GPT12_T6CON_T6R)
        {
          cperr("ERROR: T6 running; GPT2 capture and PWM cannot coexist\n");
          return -EBUSY;
        }
#endif
    }

  flags = enter_critical_section();

#ifdef GPT12_CAP_GPT2_ENABLED
  if (!priv->gpt1 && g_gpt2_caprel_busy)
    {
      leave_critical_section(flags);
      cperr("ERROR: CAPREL in use by another GPT2 channel\n");
      return -EBUSY;
    }
#endif

  gpt12_cap_reset_state(priv);

#ifdef GPT12_CAP_GPT1_ENABLED
  if (priv->gpt1)
    {
      modreg32(GPT12_TXCON_TXM_CAPTURE
               | ((GPT12_TXCON_TXI_PIN_POS << GPT12_TXCON_TXI_SHIFT)
                  & GPT12_TXCON_TXI_MASK),
               GPT12_TXCON_TXM_MASK | GPT12_TXCON_TXI_MASK,
               GPT12_REG(priv->con_offset));

      if (g_gpt1_t3_users == 0)
        {
          putreg32(0u, GPT12_REG(GPT12_T3_OFFSET));
          putreg32(GPT12_T3CON_T3M_TIMER
                   | GPT12_T3CON_BPS1_DIV4
                   | (((GPT12_CAP_GPT1_T3I + 4u) << GPT12_T3CON_T3I_SHIFT)
                      & GPT12_T3CON_T3I_MASK)
                   | GPT12_T3CON_T3R,
                   GPT12_REG(GPT12_T3CON_OFFSET));
        }
    }
  else
#endif
    {
#ifdef GPT12_CAP_GPT2_ENABLED
      modreg32(priv->ct3 ? GPT12_T5CON_CT3 : 0u,
               GPT12_T5CON_CT3,
               GPT12_REG(GPT12_T5CON_OFFSET));

      modreg32(priv->ct3 ? GPT12_T5CON_CI_BOTH : GPT12_T5CON_CI_RISING,
               GPT12_T5CON_CI_MASK,
               GPT12_REG(GPT12_T5CON_OFFSET));
      putreg32(0u, GPT12_REG(GPT12_T5_OFFSET));
      putreg32(0u, GPT12_REG(GPT12_CAPREL_OFFSET));
#endif
    }

  ret = irq_attach(priv->srn, gpt12_cap_isr, priv);
  if (ret < 0)
    {
#ifdef GPT12_CAP_GPT1_ENABLED
      if (priv->gpt1 && g_gpt1_t3_users == 0)
        {
          modreg32(0, GPT12_T3CON_T3R, GPT12_REG(GPT12_T3CON_OFFSET));
        }
#endif
      leave_critical_section(flags);
      cperr("ERROR: irq_attach failed: %d\n", ret);
      return ret;
    }

  up_enable_irq(priv->srn);

#ifdef GPT12_CAP_GPT1_ENABLED
  if (priv->gpt1)
    {
      g_gpt1_t3_users++;
    }
  else
#endif
    {
#ifdef GPT12_CAP_GPT2_ENABLED
      modreg32(GPT12_T5CON_T5R, GPT12_T5CON_T5R,
               GPT12_REG(GPT12_T5CON_OFFSET));
      g_gpt2_caprel_busy = true;
#endif
    }

  priv->running = true;
  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Name: gpt12_cap_stop_hw
 ****************************************************************************/

static int gpt12_cap_stop_hw(FAR struct gpt12_cap_s *priv)
{
  irqstate_t flags;

  if (!priv->running)
    {
      return OK;
    }

  flags = enter_critical_section();

  up_disable_irq(priv->srn);
  irq_detach(priv->srn);

#ifdef GPT12_CAP_GPT1_ENABLED
  if (priv->gpt1)
    {
      g_gpt1_t3_users--;
      if (g_gpt1_t3_users == 0)
        {
          modreg32(0, GPT12_T3CON_T3R, GPT12_REG(GPT12_T3CON_OFFSET));
        }
    }
  else
#endif
    {
#ifdef GPT12_CAP_GPT2_ENABLED
      modreg32(0, GPT12_T5CON_T5R, GPT12_REG(GPT12_T5CON_OFFSET));
      g_gpt2_caprel_busy = false;
#endif
    }

  priv->cap_state = CAP_STATE_IDLE;
  priv->running   = false;

  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Name: gpt12_cap_start
 ****************************************************************************/

static int gpt12_cap_start(FAR struct cap_lowerhalf_s *lower)
{
  return gpt12_cap_start_hw((FAR struct gpt12_cap_s *)lower);
}

/****************************************************************************
 * Name: gpt12_cap_stop
 ****************************************************************************/

static int gpt12_cap_stop(FAR struct cap_lowerhalf_s *lower)
{
  return gpt12_cap_stop_hw((FAR struct gpt12_cap_s *)lower);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gpt12_cap_clk_enable
 *
 *   Enable the GPT12 module clock by writing CLC.DISR=0 under ENDINIT
 *   protection.  Safe to call from multiple register paths.
 *
 ****************************************************************************/

int gpt12_cap_clk_enable(void)
{
  uint32_t i;

  if ((getreg32(GPT12_REG(GPT12_CLC_OFFSET)) & GPT12_CLC_DISS) == 0u)
    {
      return OK;
    }

  aurix_cpu_endinit_enable(false);
  modreg32(0, GPT12_CLC_DISR, GPT12_REG(GPT12_CLC_OFFSET));
  aurix_cpu_endinit_enable(true);

  for (i = 0u; i < GPT12_CAP_CLC_TIMEOUT; i++)
    {
      if ((getreg32(GPT12_REG(GPT12_CLC_OFFSET)) & GPT12_CLC_DISS) == 0u)
        {
          return OK;
        }
    }

  cperr("ERROR: GPT12 clock enable timeout\n");
  return -EIO;
}

#ifdef GPT12_CAP_GPT2_ENABLED

/****************************************************************************
 * Name: gpt12_gpt2_t5_init
 *
 *   Configure T5 as free-running timer for GPT2 capture.
 *   Sets BPS2=div2 in T6CON, writes T5CON, clears T5/CAPREL.
 *
 ****************************************************************************/

static void gpt12_gpt2_t5_init(FAR struct gpt12_cap_s *priv)
{
  modreg32(GPT12_T6CON_BPS2_DIV2, GPT12_T6CON_BPS2_MASK,
           GPT12_REG(GPT12_T6CON_OFFSET));

  /* f_T5 = (fSPB / 2) >> T5I */

  priv->f_hz = (g_gpt12_cap_fspb_hz / 2u) >> GPT12_CAP_GPT2_T5I;

  putreg32(GPT12_T5CON_T5M_TIMER
           | ((GPT12_CAP_GPT2_T5I << GPT12_T5CON_T5I_SHIFT)
              & GPT12_T5CON_T5I_MASK)
           | GPT12_T5CON_CI_RISING
           | GPT12_T5CON_T5SC,
           GPT12_REG(GPT12_T5CON_OFFSET));

  putreg32(0u, GPT12_REG(GPT12_T5_OFFSET));
  putreg32(0u, GPT12_REG(GPT12_CAPREL_OFFSET));
}

/****************************************************************************
 * Name: gpt12_capin_register
 *
 *   Configure PISEL.ISCAPIN, init T5, register /dev/capN for CAPIN.
 *
 ****************************************************************************/

int gpt12_capin_register(FAR struct gpt12_cap_s *priv, int minor)
{
  modreg32(((uint32_t)GPT12_CAP_GPT2_CAPIN_SEL << GPT12_PISEL_ISCAPIN_SHIFT)
           & GPT12_PISEL_ISCAPIN_MASK,
           GPT12_PISEL_ISCAPIN_MASK,
           GPT12_REG(GPT12_PISEL_OFFSET));

  gpt12_gpt2_t5_init(priv);
  return gpt12_cap_do_register(priv, minor);
}

#ifdef GPT12_CAP_T3IN_ENABLED

/****************************************************************************
 * Name: gpt12_t3in_register
 *
 *   Configure PISEL.IST3IN, init T5, register /dev/capN for T3IN.
 *   CT3 is set/cleared in start().  Shares T5/CAPREL with CAPIN.
 *
 ****************************************************************************/

int gpt12_t3in_register(FAR struct gpt12_cap_s *priv, int minor)
{
  modreg32(((uint32_t)GPT12_CAP_GPT2_T3IN_SEL << GPT12_PISEL_IST3IN_SHIFT)
           & GPT12_PISEL_IST3IN_MASK,
           GPT12_PISEL_IST3IN_MASK,
           GPT12_REG(GPT12_PISEL_OFFSET));

  gpt12_gpt2_t5_init(priv);
  return gpt12_cap_do_register(priv, minor);
}

#endif /* GPT12_CAP_T3IN_ENABLED */
#endif /* GPT12_CAP_GPT2_ENABLED */

#ifdef GPT12_CAP_GPT1_ENABLED

/****************************************************************************
 * Name: gpt12_gpt1_cap_register_inst
 *
 *   Configure PISEL, T3CON, TxCON and compute f_hz for one GPT1 capture
 *   channel.  minor: 2=T2IN, 4=T4IN.
 *
 ****************************************************************************/

int gpt12_gpt1_cap_register_inst(FAR struct gpt12_cap_s *priv, int minor)
{
  /* PISEL: select TxIN physical pin */

  modreg32(priv->pisel_val, priv->pisel_mask,
           GPT12_REG(GPT12_PISEL_OFFSET));

  /* T3CON: timer mode, BPS1=div4, T3I prescaler (hw field = T3I_cfg + 4).
   * T3R is omitted here; set in start_hw when first user arrives.
   * Idempotent when both T2 and T4 channels register.
   */

  putreg32(GPT12_T3CON_T3M_TIMER
           | GPT12_T3CON_BPS1_DIV4
           | (((GPT12_CAP_GPT1_T3I + 4u) << GPT12_T3CON_T3I_SHIFT)
              & GPT12_T3CON_T3I_MASK),
           GPT12_REG(GPT12_T3CON_OFFSET));

  /* TxCON: capture mode, armed for rising edge */

  putreg32(GPT12_TXCON_TXM_CAPTURE
           | ((GPT12_TXCON_TXI_PIN_POS << GPT12_TXCON_TXI_SHIFT)
              & GPT12_TXCON_TXI_MASK),
           GPT12_REG(priv->con_offset));

  /* f_T3 = (fSPB/4) >> (T3I_cfg + 4) */

  priv->f_hz = (g_gpt12_cap_fspb_hz / 4u) >> (GPT12_CAP_GPT1_T3I + 4u);

  putreg32(0u, GPT12_REG(GPT12_T3_OFFSET));

  return gpt12_cap_do_register(priv, minor);
}

#endif /* GPT12_CAP_GPT1_ENABLED */
