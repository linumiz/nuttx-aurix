/****************************************************************************
 * arch/tricore/src/common/tricore_irq.c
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

#include <stdbool.h>
#include <stdint.h>
#include <assert.h>
#include <debug.h>
#include <strings.h>

#include <nuttx/arch.h>
#include <nuttx/atomic.h>
#include <nuttx/bits.h>
#include <nuttx/irq.h>

#include <sys/types.h>
#include <arch/arch.h>
#include <arch/barriers.h>
#include "tricore_irq.h"
#include "tricore_bmp.h"

#if defined(CONFIG_ARCH_CHIP_FAMILY_TC3X) && defined(CONFIG_TC3X_SMU_IRQ)
#  include <arch/irq.h>
#endif
#include "tricore_internal.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

static inline uint32_t tricore_srcr_read(int irq)
{
  return getreg32(TRICORE_IR_GET_SRC(irq));
}

static inline void tricore_srcr_write(int irq, uint32_t val)
{
  putreg32(val, TRICORE_IR_GET_SRC(irq));
}

#if defined(CONFIG_SMP) && defined(CONFIG_ARCH_CHIP_FAMILY_TC3X)
static atomic_t g_tricore_irq_routed[TRICORE_IRQ_ROUTED_WORDS];
#endif

#ifdef CONFIG_SMP
static bool tricore_irq_is_routed(int irq)
{
#if defined(CONFIG_ARCH_CHIP_FAMILY_TC4X)
  return SRCR_TOS_GET(tricore_srcr_read(irq)) != SRCR_TOS_UNROUTED;
#else
  return (atomic_read(&g_tricore_irq_routed[irq / TRICORE_IRQ_ROUTED_BITS]) &
          BIT(irq % TRICORE_IRQ_ROUTED_BITS)) != 0;
#endif
}

static void tricore_irq_set_routed(int irq)
{
#if defined(CONFIG_ARCH_CHIP_FAMILY_TC3X)
  atomic_fetch_or(&g_tricore_irq_routed[irq / TRICORE_IRQ_ROUTED_BITS],
                  BIT(irq % TRICORE_IRQ_ROUTED_BITS));
#else
  UNUSED(irq);
#endif
}
#endif

static void tricore_enable_irq_tos(int irq, uint32_t tos)
{
  uint32_t regval = tricore_srcr_read(irq);

  regval |= SRCR_IOVCLR;
  if (!TRICORE_IRQ_IS_GPSR(irq))
    {
      regval |= SRCR_CLRR;
    }

#if defined(CONFIG_ARCH_CHIP_FAMILY_TC3X)
  regval |= SRCR_SWSCLR;
#endif

  regval &= ~SRCR_SRPN_MASK;
  regval |= ((uint32_t)irq << SRCR_SRPN_SHIFT) & SRCR_SRPN_MASK;

  regval &= ~SRCR_TOS_MASK;
  regval |= (tos << SRCR_TOS_SHIFT) & SRCR_TOS_MASK;

  regval |= SRCR_SRE;
  tricore_srcr_write(irq, regval);
}

/****************************************************************************
 * Name: tricore_route_irq_to_dma
 *
 * Description:
 *   Route a peripheral service request to the DMA instead of a CPU.  The SRC
 *   TOS field selects the DMA0 service provider and SRPN selects the DMA
 *   channel that the request triggers.  Used to drive a DMA channel from a
 *   peripheral (e.g. the ASCLIN TX/RX FIFO) rather than raising a CPU
 *   interrupt.  'channel' is the DMA channel the request will trigger.
 *
 ****************************************************************************/

void tricore_route_irq_to_dma(int irq, unsigned int channel)
{
  uint32_t regval = tricore_srcr_read(irq);

  regval |= SRCR_CLRR | SRCR_IOVCLR;
#if defined(CONFIG_ARCH_CHIP_FAMILY_TC3X)
  regval |= SRCR_SWSCLR;
#endif

  regval &= ~(SRCR_TOS_MASK | SRCR_SRPN_MASK);
#if defined(CONFIG_ARCH_CHIP_FAMILY_TC4X)
  regval |= (0x7u << SRCR_TOS_SHIFT) & SRCR_TOS_MASK;   /* DMA0 service prov. */
#else
  regval |= (0x1u << SRCR_TOS_SHIFT) & SRCR_TOS_MASK;   /* DMA service prov.  */
#endif
  regval |= ((uint32_t)channel << SRCR_SRPN_SHIFT) & SRCR_SRPN_MASK;
  regval |= SRCR_SRE;

  tricore_srcr_write(irq, regval);
}

void up_irq_enable(void)
{
  TRICORE_IRQ_ENABLE();
}

void up_irqinitialize(void)
{
  /* TC3xx Application Reset does not reset SRC registers.
   * Disable SMU IRQs before TRICORE_IRQ_ENABLE() to prevent a spurious
   * interrupt firing before irq_attach() registers the handler.
   */

#if defined(CONFIG_ARCH_CHIP_FAMILY_TC3X) && defined(CONFIG_TC3X_SMU_IRQ)
  up_disable_irq(TC3X_IRQ_SMU0);
  up_disable_irq(TC3X_IRQ_SMU1);
  up_disable_irq(TC3X_IRQ_SMU2);
#endif

  TRICORE_IRQ_ENABLE();
}

void up_disable_irq(int irq)
{
  uint32_t regval = tricore_srcr_read(irq);

  regval &= ~SRCR_SRE;
  tricore_srcr_write(irq, regval);
}

void up_enable_irq(int irq)
{
  uint32_t tos;

  tos = TRICORE_IR_GET_TOS(tricore_cpu_index());

#ifdef CONFIG_SMP
  if (irq >= 0 && irq < NR_IRQS && tricore_irq_is_routed(irq))
    {
      tos = SRCR_TOS_GET(tricore_srcr_read(irq));
    }
#endif

  tricore_enable_irq_tos(irq, tos);
}

#ifdef CONFIG_ARCH_HAVE_IRQTRIGGER
void up_trigger_irq(int irq, cpu_set_t cpuset)
{
  uint32_t regval;

  (void)cpuset;

  UP_DSB();

  regval = tricore_srcr_read(irq);
  regval |= SRCR_SETR;
  tricore_srcr_write(irq, regval);
}

#endif /* CONFIG_ARCH_HAVE_IRQTRIGGER */

void up_affinity_irq(int irq, cpu_set_t cpuset)
{
  uint32_t regval;
  uint32_t tos;
  int cpu;

  cpu = ffs(cpuset) - 1;
  if (irq < 0 || irq >= NR_IRQS || cpu < 0 ||
      cpu >= CONFIG_ARCH_TRICORE_CPU_COUNT)
    {
      return;
    }

  tos = TRICORE_IR_GET_TOS((uint32_t)cpu);

#ifdef CONFIG_SMP
  tricore_irq_set_routed(irq);
  regval = tricore_srcr_read(irq);
  if ((regval & SRCR_SRE) == 0)
    {
      regval &= ~SRCR_TOS_MASK;
      regval |= (tos << SRCR_TOS_SHIFT) & SRCR_TOS_MASK;
      tricore_srcr_write(irq, regval);

      return;
    }
#else
  UNUSED(regval);
#endif

  up_disable_irq(irq);
  tricore_enable_irq_tos(irq, tos);
}

int up_prioritize_irq(int irq, int priority)
{
  uint32_t regval;

  regval = tricore_srcr_read(irq);
  regval &= ~SRCR_SRPN_MASK;
  regval |= ((uint32_t)priority << SRCR_SRPN_SHIFT) & SRCR_SRPN_MASK;
  tricore_srcr_write(irq, regval);

  return 0;
}
