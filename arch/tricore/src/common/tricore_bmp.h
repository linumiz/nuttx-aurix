/****************************************************************************
 * arch/tricore/src/common/tricore_bmp.h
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

#ifndef __ARCH_TRICORE_SRC_COMMON_TRICORE_BMP_H
#define __ARCH_TRICORE_SRC_COMMON_TRICORE_BMP_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>

#include <nuttx/bits.h>
#include <arch/arch.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define TRICORE_SEG_SHIFT           28
#define TRICORE_SEG_MASK            GENMASK(31, 28)
#define TRICORE_SEG_CACHED_RAM      0x9u
#define TRICORE_SEG_UNCACHED_RAM    0xbu

#if defined(CONFIG_ARCH_CHIP_FAMILY_TC3X)
#  define TRICORE_CORE_ID_CPU5      6
#  define TRICORE_GPSR_SRC_BASE     612
#else
#  define TRICORE_GPSR_SRC_BASE     1304
#endif

#define TRICORE_GPSR_GROUP_SIZE     8
#define TRICORE_GPSR_NGROUPS        8

#define TRICORE_BMP_TAGS(cpu)       (0x3u << ((cpu) * 2))
#define TRICORE_BMP_TAGS_ALL(n)     ((0x1u << ((n) * 2)) - 1)

#define TRICORE_BMP_IPI_IRQ(to, from) \
  (TRICORE_GPSR_SRC_BASE + ((to) * TRICORE_GPSR_GROUP_SIZE) + (from))

#define TRICORE_IRQ_IS_GPSR(irq) \
  ((irq) >= TRICORE_GPSR_SRC_BASE && \
   (irq) < TRICORE_GPSR_SRC_BASE + \
           (TRICORE_GPSR_NGROUPS * TRICORE_GPSR_GROUP_SIZE))

#ifdef CONFIG_SMP
#  define TRICORE_BMP_NCPUS         CONFIG_SMP_NCPUS
#else
#  define TRICORE_BMP_NCPUS         1
#endif

#ifndef __ASSEMBLY__

/****************************************************************************
 * Inline Functions
 ****************************************************************************/

static inline unsigned int tricore_core_id(void)
{
  unsigned int id;

  TRICORE_MFCR(TRICORE_CPU_CORE_ID, id);

  return id & TRICORE_CPU_CORE_ID_MASK;
}

static inline unsigned int tricore_cpu_index(void)
{
  unsigned int id = tricore_core_id();

#if defined(CONFIG_ARCH_CHIP_FAMILY_TC3X)
  if (id == TRICORE_CORE_ID_CPU5)
    {
      id--;
    }
#endif

  return id;
}

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef CONFIG_SMP
void tricore_bmp_release(unsigned int cpu);
void tricore_bmp_grant(uintptr_t accen, unsigned int cpu);
#endif

#ifdef CONFIG_BMP
int tricore_bmp_main(int argc, char *argv[]);
int tricore_bmp_noapp_main(int argc, char *argv[]);
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_TRICORE_SRC_COMMON_TRICORE_BMP_H */
