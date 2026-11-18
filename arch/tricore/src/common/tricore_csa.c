/****************************************************************************
 * arch/tricore/src/common/tricore_csa.c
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
#include <stdint.h>
#include <string.h>

#include <nuttx/arch.h>
#include <arch/arch.h>
#include <nuttx/tls.h>
#include <arch/irq.h>

#include "tricore_internal.h"

#ifdef CONFIG_SMP
#  include <nuttx/spinlock.h>
#  include "tricore_bmp.h"
#  include "tricore_smp.h"
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

#ifdef CONFIG_SMP
static spinlock_t g_csa_return_lock[CONFIG_SMP_NCPUS];
static uintptr_t g_csa_return_head[CONFIG_SMP_NCPUS];
static uintptr_t g_csa_return_tail[CONFIG_SMP_NCPUS];
static volatile bool g_csa_reclaim_req[CONFIG_SMP_NCPUS];
static uint32_t g_csa_switches[CONFIG_SMP_NCPUS];
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

#ifdef CONFIG_SMP
static inline_function int tricore_csa_owner(uintptr_t link)
{
  int cpu;

  cpu = TRICORE_SMP_CPU_OF_CORE(TRICORE_SMP_DSPR_SEG_TOP -
                                (int)((link & FCX_FCXS_MASK) >> FCX_FCXS));
  if (cpu < 0 || cpu >= CONFIG_SMP_NCPUS)
    {
      return -1;
    }

  return cpu;
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: tricore_alloc_csa
 ****************************************************************************/

uintptr_t *tricore_alloc_csa(uintptr_t pc, uintptr_t sp,
                             uintptr_t psw, bool irqsave)
{
  uintptr_t *plcsa;
  uintptr_t *pucsa;
  uint32_t val;
  irqstate_t flags;

  TRICORE_IRQ_DISABLE_AND_SAVE(flags);
  TRICORE_MFCR(TRICORE_CPU_FCX, val);

  plcsa = (uintptr_t *)tricore_csa2addr(val);
  pucsa = (uintptr_t *)tricore_csa2addr(plcsa[REG_UPCXI]);

  TRICORE_MTCR(TRICORE_CPU_FCX, pucsa[REG_UPCXI]);

  TRICORE_IRQ_RESTORE(flags);

  memset(pucsa, 0, TC_CONTEXT_SIZE);
  memset(plcsa, 0, TC_CONTEXT_SIZE);

  pucsa[REG_SP]  = sp;
  pucsa[REG_PSW] = psw;
  pucsa[REG_UPC] = pc;

  plcsa[REG_LPC]   = pc;
  plcsa[REG_LPCXI] = (PCXI_UL | tricore_addr2csa(pucsa));

  if (!irqsave)
    {
      plcsa[REG_LPCXI] |= PCXI_PIE;
    }

  return (uintptr_t *)tricore_addr2csa(plcsa);
}

/****************************************************************************
 * Name: tricore_reclaim_csa
 ****************************************************************************/

void tricore_reclaim_csa(uintptr_t pcxi)
{
  uintptr_t head, tail, free;
  uintptr_t *next;

  /* A pointer to the first CSA in the list of CSAs consumed by the task is
   * stored in the first element of the tasks TCB structure (where the stack
   * pointer would be on a traditional stack based architecture).
   */

  head = pcxi & FCX_FREE;

  /* Mask off everything in the CSA link field other than the address.  If
   * the address is NULL, then the CSA is not linking anywhere and there is
   * nothing to do.
   */

  tail = head;

  /* Convert the link value to contain just a raw address and store this
   * in a local variable.
   */

  next = tricore_csa2addr(tail);

  /* Iterate over the CSAs that were consumed as part of the task.  The
   * first field in the CSA is the pointer to then next CSA.  Mask off
   * everything in the pointer to the next CSA, other than the link address.
   * If this is NULL, then the CSA currently being pointed to is the last in
   * the chain.
   */

  while ((next[0] & FCX_FREE) != 0)
    {
      /* Clear all bits of the pointer to the next in the chain, other
       * than the address bits themselves.
       */

      next[0] = next[0] & FCX_FREE;

      /* Move the pointer to point to the next CSA in the list. */

      tail = next[0];

      /* Update the local pointer to the CSA. */

      next = tricore_csa2addr(tail);
    }

  /* Look up the current free CSA head. */

  TRICORE_MFCR(TRICORE_CPU_FCX, free);

  /* Join the current Free onto the Tail of what is being reclaimed. */

  tricore_csa2addr(tail)[0] = free;

  /* Move the head of the reclaimed into the Free. */

  TRICORE_MTCR(TRICORE_CPU_FCX, head);
}

#ifdef CONFIG_SMP
static void tricore_csa_take_returns(int me)
{
  uintptr_t head;
  uintptr_t tail;
  uintptr_t fcx;
  irqstate_t flags;

  if (g_csa_return_head[me] == 0)
    {
      return;
    }

  flags = spin_lock_irqsave(&g_csa_return_lock[me]);
  head = g_csa_return_head[me];
  tail = g_csa_return_tail[me];
  g_csa_return_head[me] = 0;
  g_csa_return_tail[me] = 0;

  if (head != 0)
    {
      TRICORE_MFCR(TRICORE_CPU_FCX, fcx);
      tricore_csa2addr(tail)[0] = fcx & FCX_FREE;
      TRICORE_MTCR(TRICORE_CPU_FCX, head);
    }

  spin_unlock_irqrestore(&g_csa_return_lock[me], flags);
}

static bool tricore_csa_give_foreign(int me, unsigned int limit)
{
  uintptr_t head[CONFIG_SMP_NCPUS];
  uintptr_t tail[CONFIG_SMP_NCPUS];
  uintptr_t *prev;
  uintptr_t *addr;
  uintptr_t link;
  uintptr_t next;
  uintptr_t fcx;
  uintptr_t lcx;
  unsigned int count;
  irqstate_t flags;
  int owner;
  int cpu;

  for (cpu = 0; cpu < CONFIG_SMP_NCPUS; cpu++)
    {
      head[cpu] = 0;
      tail[cpu] = 0;
    }

  flags = up_irq_save();

  TRICORE_MFCR(TRICORE_CPU_FCX, fcx);
  TRICORE_MFCR(TRICORE_CPU_LCX, lcx);

  prev = NULL;
  link = fcx & FCX_FREE;
  lcx &= FCX_FREE;
  count = 0;

  while (link != 0 && link != lcx && count < limit)
    {
      addr  = tricore_csa2addr(link);
      next  = addr[0] & FCX_FREE;
      owner = tricore_csa_owner(link);

      if (owner >= 0 && owner != me)
        {
          if (prev == NULL)
            {
              TRICORE_MTCR(TRICORE_CPU_FCX, next);
            }
          else
            {
              prev[0] = next;
            }

          addr[0] = head[owner];
          head[owner] = link;
          if (tail[owner] == 0)
            {
              tail[owner] = link;
            }
        }
      else
        {
          prev = addr;
          count++;
        }

      link = next;
    }

  up_irq_restore(flags);

  for (cpu = 0; cpu < CONFIG_SMP_NCPUS; cpu++)
    {
      if (head[cpu] == 0)
        {
          continue;
        }

      flags = spin_lock_irqsave(&g_csa_return_lock[cpu]);
      tricore_csa2addr(tail[cpu])[0] = g_csa_return_head[cpu];
      if (g_csa_return_tail[cpu] == 0)
        {
          g_csa_return_tail[cpu] = tail[cpu];
        }

      g_csa_return_head[cpu] = head[cpu];
      spin_unlock_irqrestore(&g_csa_return_lock[cpu], flags);
    }

  return count < limit;
}

static void tricore_csa_ask_reclaim(int me)
{
  int cpu;

  for (cpu = 0; cpu < CONFIG_SMP_NCPUS; cpu++)
    {
      if (cpu != me && !g_csa_reclaim_req[cpu])
        {
          g_csa_reclaim_req[cpu] = true;
          up_trigger_irq(TRICORE_SMP_IPI_IRQ(cpu), 0);
        }
    }
}

void tricore_csa_balance(void)
{
  int me = this_cpu();

  tricore_csa_take_returns(me);
  tricore_csa_give_foreign(me, TRICORE_SMP_CSA_SCAN_ALL);
}

void tricore_csa_switch_balance(void)
{
  int me = this_cpu();

  tricore_csa_take_returns(me);

  g_csa_switches[me]++;
  if ((g_csa_switches[me] % TRICORE_SMP_CSA_LOW_EVERY) != 0)
    {
      tricore_csa_give_foreign(me, TRICORE_SMP_CSA_SWITCH_SCAN);

      return;
    }

  if (tricore_csa_give_foreign(me, TRICORE_SMP_CSA_LOW_WATER))
    {
      tricore_csa_ask_reclaim(me);
    }
}

void tricore_csa_reclaim_ipi(void)
{
  int me = this_cpu();

  if (!g_csa_reclaim_req[me])
    {
      return;
    }

  g_csa_reclaim_req[me] = false;
  tricore_csa_balance();
}
#endif
