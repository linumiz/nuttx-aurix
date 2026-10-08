/****************************************************************************
 * arch/tricore/src/common/tricore_mpuinit.c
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

#include <sys/param.h>

#include <nuttx/nuttx.h>
#include <arch/mpu.h>

#include "tricore_internal.h"
#include "hardware/tricore_dmu.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The CPU scratchpads hold the context save areas and the boot and interrupt
 * stacks.  dsram0 and psram0 are not contiguous; one range spans both, which
 * costs nothing because the gap is unmapped and faults on the bus anyway.
 */

#define TRICORE_CPU_SRAM_BASE  TRICORE_CFG_DSPR0_START
#define TRICORE_CPU_SRAM_SIZE  (0x00110000)

/* Peripheral space */

#define TRICORE_PERIPH_BASE    (0xf0000000)
#define TRICORE_PERIPH_SIZE    (0xffffffff - TRICORE_PERIPH_BASE)

/* DF0 and the command sequence interpreter share one 1 MB window */

#define TRICORE_DFLASH_SIZE    (0x00100000)

#define ALL_CPUS               (0xffffffff)

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* Bus-master buffers; only some linker scripts provide this section */

extern uint8_t _sdma_data[] weak_data;
extern uint8_t _edma_data[] weak_data;

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: tricore_mpuinit
 *
 * Description:
 *   Program the protection sets from the memory map and enable the MPU.
 *   Called from tricore_start() before nx_start().
 *
 ****************************************************************************/

void tricore_mpuinit(void)
{
  /* Every range is open to the kernel.  The application set executes and
   * reads flash and reads kernel RAM here; the address environment adds the
   * rest per task.  It never executes RAM: applications run from flash.
   */

  const struct mpu_region_s table[] =
  {
    {
      .base   = CONFIG_FLASH_START,
      .size   = CONFIG_FLASH_SIZE,
      .cpuset = ALL_CPUS,
      .flags  =
        {
          [MPU_KSET]   = REGION_TYPE_CODE | REGION_ATTR_XE,
          [MPU_APPSET] = REGION_TYPE_CODE | REGION_ATTR_XE,
        },
    },
    {
      /* .rodata sits inside .text and .data is loaded from flash, so
       * flash needs a data range with read enable as well as the code
       * range.  Kernel libc in the application set reads it too.
       */

      .base   = CONFIG_FLASH_START,
      .size   = CONFIG_FLASH_SIZE,
      .cpuset = ALL_CPUS,
      .flags  =
        {
          [MPU_KSET]   = REGION_TYPE_DATA | REGION_ATTR_RE,
          [MPU_APPSET] = REGION_TYPE_DATA | REGION_ATTR_RE,
        },
    },
    {
      /* Kernel libc running in the application set reads kernel state,
       * such as the running task and the interrupt context, without a
       * system call.
       */

      .base   = TRICORE_CPU_SRAM_BASE,
      .size   = TRICORE_CPU_SRAM_SIZE,
      .cpuset = ALL_CPUS,
      .flags  =
        {
          [MPU_KSET]   = REGION_TYPE_DATA | REGION_ATTR_RW,
          [MPU_APPSET] = REGION_TYPE_DATA | REGION_ATTR_RE,
        },
    },
    {
      .base   = (uintptr_t)_sheap,
      .size   = (uintptr_t)_eheap - (uintptr_t)_sheap,
      .cpuset = ALL_CPUS,
      .flags  =
        {
          [MPU_KSET]   = REGION_TYPE_DATA | REGION_ATTR_RW,
          [MPU_APPSET] = REGION_TYPE_DATA | REGION_ATTR_RE,
        },
    },
    {
      .base   = TRICORE_PERIPH_BASE,
      .size   = TRICORE_PERIPH_SIZE,
      .cpuset = ALL_CPUS,
      .flags  =
        {
          [MPU_KSET] = REGION_TYPE_DATA | REGION_ATTR_RW,
        },
    },
    {
      .base   = DMU_DFLASH_DEFAULT_BASE,
      .size   = TRICORE_DFLASH_SIZE,
      .cpuset = ALL_CPUS,
      .flags  =
        {
          [MPU_KSET] = REGION_TYPE_DATA | REGION_ATTR_RW,
        },
    },
#ifdef CONFIG_ELF_FIXUP
    {
      /* Fixed-address module RAM: the loader fills it and the kernel
       * side of every call from a module reads and writes it.
       */

      .base   = CONFIG_ELF_FIXUP_RAM_START,
      .size   = CONFIG_ELF_FIXUP_RAM_SIZE,
      .cpuset = ALL_CPUS,
      .flags  =
        {
          [MPU_KSET] = REGION_TYPE_DATA | REGION_ATTR_RW,
        },
    },
#endif
    {
      /* Bus-master buffers; cpuset 0 skips the range when the linker
       * script has no such section.
       */

      .base   = (uintptr_t)_sdma_data,
      .size   = ALIGN_UP(_edma_data - _sdma_data, 8),
      .cpuset = _edma_data > _sdma_data ? ALL_CPUS : 0,
      .flags  =
        {
          [MPU_KSET] = REGION_TYPE_DATA | REGION_ATTR_RW,
        },
    },
  };

  mpu_initialize(table, nitems(table));
}
