/****************************************************************************
 * arch/tricore/src/common/tricore_cpustart.c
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

#include <debug.h>
#include <errno.h>
#include <stdint.h>
#include <strings.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/kmalloc.h>
#include <nuttx/sched.h>

#include "sched/sched.h"
#include "init/init.h"
#include "tricore_internal.h"
#include "tricore_bmp.h"
#include "tricore_smp.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#if CONFIG_ARCH_TRICORE_CPU_COUNT != CONFIG_SMP_NCPUS
#  error "CONFIG_ARCH_TRICORE_CPU_COUNT must equal CONFIG_SMP_NCPUS"
#endif

#define TRICORE_SMP_STACK_ALIGN     8
#define TRICORE_SMP_FIRST_SECONDARY 1

#if (CONFIG_ARCH_INTERRUPTSTACK % TRICORE_SMP_STACK_ALIGN) != 0 || \
    (CONFIG_IDLETHREAD_STACKSIZE % TRICORE_SMP_STACK_ALIGN) != 0
#  error "The interrupt and idle stack sizes must be multiples of 8"
#endif

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

#ifdef CONFIG_BMP
int CONFIG_TRICORE_BMP_CPU0_ENTRYPOINT(int argc, char *argv[]);
int CONFIG_TRICORE_BMP_CPU1_ENTRYPOINT(int argc, char *argv[]);
#ifdef CONFIG_TRICORE_BMP_CPU2_ENTRYPOINT
int CONFIG_TRICORE_BMP_CPU2_ENTRYPOINT(int argc, char *argv[]);
#endif
#ifdef CONFIG_TRICORE_BMP_CPU3_ENTRYPOINT
int CONFIG_TRICORE_BMP_CPU3_ENTRYPOINT(int argc, char *argv[]);
#endif
#ifdef CONFIG_TRICORE_BMP_CPU4_ENTRYPOINT
int CONFIG_TRICORE_BMP_CPU4_ENTRYPOINT(int argc, char *argv[]);
#endif
#ifdef CONFIG_TRICORE_BMP_CPU5_ENTRYPOINT
int CONFIG_TRICORE_BMP_CPU5_ENTRYPOINT(int argc, char *argv[]);
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const main_t g_tricore_smp_entry[] =
{
  CONFIG_TRICORE_BMP_CPU0_ENTRYPOINT,
  CONFIG_TRICORE_BMP_CPU1_ENTRYPOINT,
#ifdef CONFIG_TRICORE_BMP_CPU2_ENTRYPOINT
  CONFIG_TRICORE_BMP_CPU2_ENTRYPOINT,
#endif
#ifdef CONFIG_TRICORE_BMP_CPU3_ENTRYPOINT
  CONFIG_TRICORE_BMP_CPU3_ENTRYPOINT,
#endif
#ifdef CONFIG_TRICORE_BMP_CPU4_ENTRYPOINT
  CONFIG_TRICORE_BMP_CPU4_ENTRYPOINT,
#endif
#ifdef CONFIG_TRICORE_BMP_CPU5_ENTRYPOINT
  CONFIG_TRICORE_BMP_CPU5_ENTRYPOINT,
#endif
};

static const char * const g_tricore_smp_name[] =
{
  "cpu0_main", "cpu1_main", "cpu2_main", "cpu3_main", "cpu4_main",
  "cpu5_main"
};
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

#ifdef CONFIG_BMP
static int tricore_smp_spawn(int cpu)
{
  FAR struct tcb_s *tcb;
  int ret;

  if (cpu < 0 || cpu >= CONFIG_SMP_NCPUS)
    {
      return -EINVAL;
    }

  tcb = kmm_zalloc(sizeof(struct tcb_s));
  if (tcb == NULL)
    {
      return -ENOMEM;
    }

  tcb->flags = TCB_FLAG_TTYPE_TASK | TCB_FLAG_FREE_TCB;

  ret = nxtask_init(tcb, g_tricore_smp_name[cpu], CONFIG_INIT_PRIORITY,
                    NULL, CONFIG_INIT_STACKSIZE, g_tricore_smp_entry[cpu],
                    NULL, NULL, NULL);
  if (ret < 0)
    {
      kmm_free(tcb);

      return ret;
    }

  tcb->affinity = (cpu_set_t)1 << cpu;
  nxtask_activate(tcb);

  return OK;
}
#endif

static int tricore_smp_ipi_handler(int irq, FAR void *context,
                                   FAR void *arg)
{
  FAR struct tcb_s *rtcb;
  FAR struct tcb_s *tcb;
  int cpu;

  cpu = this_cpu();
  rtcb = current_task(cpu);

  tricore_csa_reclaim_ipi();
  nxsched_smp_call_handler(irq, context, arg);
  nxsched_process_delivered(cpu);

  tcb = current_task(cpu);
  if (tcb != rtcb)
    {
      tricore_restorestate(tcb->xcp.regs);
    }

  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

int up_cpu_idlestack(int cpu, FAR struct tcb_s *tcb, size_t stack_size)
{
  uintptr_t top;

  if (tcb == NULL || cpu <= 0 || cpu >= CONFIG_SMP_NCPUS ||
      stack_size > CONFIG_IDLETHREAD_STACKSIZE)
    {
      return -EINVAL;
    }

  top = TRICORE_SMP_CPU_DSPR(cpu) + TRICORE_SMP_USTACK_TOP;

  tcb->stack_alloc_ptr = (FAR void *)(top - CONFIG_IDLETHREAD_STACKSIZE);
  tcb->stack_base_ptr  = tcb->stack_alloc_ptr;
  tcb->adj_stack_size  = CONFIG_IDLETHREAD_STACKSIZE;

  return OK;
}

int up_cpu_start(int cpu)
{
  if (cpu <= 0 || cpu >= CONFIG_SMP_NCPUS)
    {
      return -EINVAL;
    }

  if (cpu == TRICORE_SMP_FIRST_SECONDARY)
    {
      tricore_bmp_release(cpu);
    }

  return OK;
}

int up_send_smp_sched(int cpu)
{
  if (cpu < 0 || cpu >= CONFIG_SMP_NCPUS)
    {
      return -EINVAL;
    }

  up_trigger_irq(TRICORE_SMP_IPI_IRQ(cpu), 0);

  return OK;
}

void up_send_smp_call(cpu_set_t cpuset)
{
  int cpu;

  for (; cpuset != 0; cpuset &= ~((cpu_set_t)1 << cpu))
    {
      cpu = ffs(cpuset) - 1;
      up_send_smp_sched(cpu);
    }
}

void tricore_bmp_grant(uintptr_t accen, unsigned int cpu)
{
  if (cpu >= CONFIG_SMP_NCPUS)
    {
      return;
    }

  modreg32(TRICORE_BMP_TAGS(cpu), TRICORE_BMP_TAGS(cpu), accen);
}

void tricore_smp_initialize(void)
{
  int cpu;

  for (cpu = 0; cpu < CONFIG_SMP_NCPUS; cpu++)
    {
      irq_attach(TRICORE_SMP_IPI_IRQ(cpu), tricore_smp_ipi_handler, NULL);
      up_affinity_irq(TRICORE_SMP_IPI_IRQ(cpu), (cpu_set_t)1 << cpu);
      up_enable_irq(TRICORE_SMP_IPI_IRQ(cpu));
    }
}

void tricore_cpu_boot(int cpu)
{
  if (cpu + 1 < CONFIG_SMP_NCPUS)
    {
      tricore_bmp_release(cpu + 1);
    }

  up_irq_enable();

  nx_idle_trampoline();
}

#ifdef CONFIG_BMP
int tricore_bmp_noapp_main(int argc, char *argv[])
{
  if (argv == NULL)
    {
      return -EINVAL;
    }

  return 0;
}

int tricore_bmp_main(int argc, char *argv[])
{
  int cpu;
  int ret;

  if (argv == NULL)
    {
      return -EINVAL;
    }

  for (cpu = 1; cpu < CONFIG_SMP_NCPUS; cpu++)
    {
      if (g_tricore_smp_entry[cpu] == tricore_bmp_noapp_main)
        {
          continue;
        }

      ret = tricore_smp_spawn(cpu);
      if (ret < 0)
        {
          serr("ERROR: CPU%d entry point failed: %d\n", cpu, ret);
        }
    }

  return CONFIG_TRICORE_BMP_CPU0_ENTRYPOINT(argc, argv);
}
#endif
