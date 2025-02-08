/****************************************************************************
 * arch/tricore/src/common/tricore_initialize.c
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

#include <nuttx/arch.h>
#include <nuttx/bits.h>
#include <nuttx/board.h>
#include <nuttx/init.h>

#ifdef CONFIG_ARCH_LEDS
#  include <arch/board/board.h>
#endif

#include "tricore_internal.h"
#include "tricore_bmp.h"
#include "tricore_smp.h"

/****************************************************************************
 * Public Data
 ****************************************************************************/

volatile uintptr_t *g_current_regs[CONFIG_SMP_NCPUS];

/****************************************************************************
 * Private Functions
 ****************************************************************************/

#if defined(CONFIG_STACK_COLORATION) && CONFIG_ARCH_INTERRUPTSTACK > 15
static inline void up_color_intstack(void)
{
  uint32_t *ptr = (uint32_t *)g_intstackalloc;
  ssize_t size;

  for (size = (CONFIG_ARCH_INTERRUPTSTACK & ~15);
       size > 0;
       size -= sizeof(uint32_t))
    {
      *ptr++ = INTSTACK_COLOR;
    }
}
#else
#  define up_color_intstack()
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

void up_initialize(void)
{
  up_color_intstack();

  aurix_earlyserialinit();
  aurix_serialinit();

#ifdef CONFIG_SMP
  tricore_smp_initialize();
#endif

#ifdef CONFIG_ARCH_LEDS
  /* Indicate that hardware interrupts are now enabled */

  board_autoled_on(LED_IRQSENABLED);
#endif
}

#if defined(CONFIG_ARCH_CHIP_FAMILY_TC4X)
#  define IFX_CPUn_REG(n) (0xf8800000 + 0x40000 * (n))
#elif defined(CONFIG_ARCH_CHIP_FAMILY_TC3X)
#  define IFX_TC3X_CPU5           5
#  define IFX_TC3X_CPU5_REG       0xf88c0000
#  define IFX_CPUn_REG(n) ((n) == IFX_TC3X_CPU5 ? IFX_TC3X_CPU5_REG : \
                           (0xf8800000 + 0x20000 * (n)))
#else
#  error "Unknown AURIX chip family for IFX_CPUn_REG"
#endif

#define IFX_CPU_HALT                BIT(0)
#define IFX_CPU_PC_OFF              0x1fe08
#define IFX_CPU_SYSCON_OFF          0x1fe14
#define IFX_CPU_BOOTCON(n)          (IFX_CPUn_REG(n) + 0x1fe60)
#define IFX_CPU_PC(n)               (IFX_CPUn_REG(n) + IFX_CPU_PC_OFF)

#define IFX_CPU_SYSCON(n)           (IFX_CPUn_REG(n) + IFX_CPU_SYSCON_OFF)
#define IFX_CPU_SYSCON_BHALT        BIT(24)

#define IFX_CPU_PROTSPRSE(n)        (IFX_CPUn_REG(n) + 0xe008)
#define IFX_CPU_ACCENSPRCFG_WRA(n)  (IFX_CPUn_REG(n) + 0xe020)
#define IFX_CPU_ACCENSPRCFG_WRB(n)  (IFX_CPUn_REG(n) + 0xe024)

#define IFX_CPU_PROTDLMUSE(n)       (IFX_CPUn_REG(n) + 0xe048)
#define IFX_CPU_ACCENDLMUCFG_WRA(n) (IFX_CPUn_REG(n) + 0xe060)
#define IFX_CPU_ACCENDLMUCFG_WRB(n) (IFX_CPUn_REG(n) + 0xe064)

#define IFX_CPU_PROTSFRSE(n)        (IFX_CPUn_REG(n) + 0xe088)
#define IFX_CPU_ACCENSFRCFG_WRA(n)  (IFX_CPUn_REG(n) + 0xe0a0)

#define IFX_CPU_PROTSTMSE(n)        (IFX_CPUn_REG(n) + 0xe0d8)
#define IFX_CPU_ACCENSTMCFG_WRA(n)  (IFX_CPUn_REG(n) + 0xe0e0)

#define IFX_CPU_PROT_RANGE(c)       ((c) << 8)

#if defined(CONFIG_SMP) && defined(CONFIG_ARCH_CHIP_FAMILY_TC4X)
#  define IFX_CPU_PROT_SWEN         BIT(3)
#  define IFX_CPU_PROT_STATE_CONFIG 1
#  define IFX_CPU_PROT_STATE_RUN    4
#  define IFX_CPU_PROT_STM_SEL      1
#  define IFX_CPU_PROT_STM(state)   (IFX_CPU_PROT_RANGE(IFX_CPU_PROT_STM_SEL) | \
                                     IFX_CPU_PROT_SWEN | (state))
#  define IFX_CPU_TAGS(n)           (0x3u << ((n) * 2))
#  define IFX_CPU_TAGS_ALL(cnt)     ((0x1u << ((cnt) * 2)) - 1)

#  define IFX_IR_INT_BASE           (0xf0030000 + CONFIG_TC4X_PERI_MMAP_OFFSET)
#  define IFX_IR_TOS_STRIDE         0x30
#  define IFX_IR_TOS_ACCENSCFG_WRA(z) \
     (IFX_IR_INT_BASE + 0x300 + ((z) * IFX_IR_TOS_STRIDE))
#  define IFX_IR_TOS_ACCENSCTRL_WRA(z) \
     (IFX_IR_INT_BASE + 0x318 + ((z) * IFX_IR_TOS_STRIDE))
#endif

#if ((defined(CPU) && (CPU == 0)) || defined(CONFIG_SMP)) && \
    defined(CONFIG_ARCH_CHIP_FAMILY_TC3X)

/* CPU5 does not follow the 0x20000 stride the other cores use, so the bases
 * are tabulated rather than computed.
 */

static const uintptr_t g_tc3x_cpu_base[6] =
{
  0xf8800000u,
  0xf8820000u,
  0xf8840000u,
  0xf8860000u,
  0xf8880000u,
  0xf88c0000u,
};
#endif

#if defined(CPU) && (CPU == 0)
extern const unsigned int _flash_banks[];
#endif

#ifdef CONFIG_SMP
extern void __start(void);
#endif

static void tricore_enable_sfr_access(int n)
{
  putreg32(0, IFX_CPU_PROTSFRSE(n));
  putreg32(0xffffffffu, IFX_CPU_ACCENSFRCFG_WRA(n));

#if defined(CONFIG_SMP) && defined(CONFIG_ARCH_CHIP_FAMILY_TC4X)
  putreg32(IFX_CPU_PROT_STM(IFX_CPU_PROT_STATE_RUN), IFX_CPU_PROTSTMSE(n));
  putreg32(IFX_CPU_PROT_STM(IFX_CPU_PROT_STATE_CONFIG),
           IFX_CPU_PROTSTMSE(n));
  modreg32(IFX_CPU_TAGS(n), IFX_CPU_TAGS(n), IFX_CPU_ACCENSTMCFG_WRA(n));
  putreg32(IFX_CPU_PROT_STM(IFX_CPU_PROT_STATE_RUN), IFX_CPU_PROTSTMSE(n));

  modreg32(IFX_CPU_TAGS_ALL(TRICORE_BMP_NCPUS),
           IFX_CPU_TAGS_ALL(TRICORE_BMP_NCPUS), IFX_IR_TOS_ACCENSCFG_WRA(n));
  modreg32(IFX_CPU_TAGS_ALL(TRICORE_BMP_NCPUS) | IFX_CPU_TAGS(n),
           IFX_CPU_TAGS_ALL(TRICORE_BMP_NCPUS) | IFX_CPU_TAGS(n),
           IFX_IR_TOS_ACCENSCTRL_WRA(n));
#else
  /* Allow the whole 0-7 range */

  putreg32(IFX_CPU_PROT_RANGE(0x7), IFX_CPU_PROTSTMSE(n));
  putreg32(0xffffffffu, IFX_CPU_ACCENSTMCFG_WRA(n));
#endif

  /* Allow the whole 0-15 range */

  putreg32(IFX_CPU_PROT_RANGE(0xf), IFX_CPU_PROTDLMUSE(n));
  putreg32(0xffffffffu, IFX_CPU_ACCENDLMUCFG_WRA(n));
  putreg32(0xffffffffu, IFX_CPU_ACCENDLMUCFG_WRB(n));

  /* Allow the whole 0-15 range */

  putreg32(IFX_CPU_PROT_RANGE(0xf), IFX_CPU_PROTSPRSE(n));
  putreg32(0xffffffffu, IFX_CPU_ACCENSPRCFG_WRA(n));
  putreg32(0xffffffffu, IFX_CPU_ACCENSPRCFG_WRB(n));
}

#ifdef CONFIG_SMP
void tricore_bmp_release(unsigned int cpu)
{
#if defined(CONFIG_ARCH_CHIP_FAMILY_TC4X)
  uintptr_t hreg;
#else
  uintptr_t base;
  uint32_t syscon;
#endif

  if (cpu == 0 || cpu >= TRICORE_BMP_NCPUS)
    {
      return;
    }

#if defined(CONFIG_ARCH_CHIP_FAMILY_TC4X)
  hreg = IFX_CPU_BOOTCON(cpu);
  if (getreg32(hreg) & IFX_CPU_HALT)
    {
      putreg32((uintptr_t)__start, IFX_CPU_PC(cpu));
      modreg32(0, IFX_CPU_HALT, hreg);
    }
#else
  base = g_tc3x_cpu_base[cpu];
  syscon = getreg32(base + IFX_CPU_SYSCON_OFF);
  if (syscon & IFX_CPU_SYSCON_BHALT)
    {
      putreg32((uintptr_t)__start, base + IFX_CPU_PC_OFF);
      putreg32(syscon & ~IFX_CPU_SYSCON_BHALT, base + IFX_CPU_SYSCON_OFF);
    }
#endif
}
#endif

void tricore_start(int current_cpu)
{
  if (current_cpu == 0)
    {
      int i;

      tricore_enable_sfr_access(0);
      for (i = 1; i < CONFIG_ARCH_TRICORE_CPU_COUNT; i++)
        {
          tricore_enable_sfr_access(i);
        }
    }

#ifdef CONFIG_ARCH_HAVE_FPU
  tricore_fpuinit();
#endif

#ifdef CONFIG_SMP
  if (current_cpu != 0)
    {
      tricore_cpu_boot(up_cpu_index());
    }
#endif

#if defined(CPU) && (CPU == 0) && defined(CONFIG_ARCH_CHIP_FAMILY_TC4X)
  if (current_cpu == 0)
    {
      int i;

      for (i = 1; i < CONFIG_TRICORE_AMP_NUM_CPUS; i++)
        {
          uintptr_t hreg = IFX_CPU_BOOTCON(i);

          if (getreg32(hreg))
            {
              putreg32(_flash_banks[i], IFX_CPU_PC(i));
              modreg32(0, IFX_CPU_HALT, hreg);
            }
        }
    }
#elif defined(CPU) && (CPU == 0) && defined(CONFIG_ARCH_CHIP_FAMILY_TC3X)
  if (current_cpu == 0)
    {
      int i;

      for (i = 1; i < CONFIG_TRICORE_AMP_NUM_CPUS; i++)
        {
          uintptr_t base = g_tc3x_cpu_base[i];
          uint32_t syscon;

          putreg32(_flash_banks[i], base + 0x1fe08);

          syscon = getreg32(base + 0x1fe14);
          if (syscon & IFX_CPU_SYSCON_BHALT)
            {
              putreg32(syscon & ~IFX_CPU_SYSCON_BHALT, base + 0x1fe14);
            }
        }
    }
#endif

#if defined(CPU) && (CPU != 0)
  {
    extern int amp_secondary_main(int argc, char *argv[]);

    amp_secondary_main(0, NULL);
  }
  for (; ; );
#else
#ifdef CONFIG_ARCH_LEDS
  /* Initialize LEDs and signal that NuttX is starting */

  board_autoled_initialize();
  board_autoled_on(LED_STARTED);
#endif

#ifdef CONFIG_BUILD_PROTECTED
  tricore_userspace();
#endif

#ifdef CONFIG_ARCH_USE_MPU
  tricore_mpuinit();
#endif

  nx_start();
#endif
}
