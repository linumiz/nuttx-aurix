/****************************************************************************
 * boards/tricore/tc3x/a2g-tc375-lite/src/tc375_qspi.c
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

#include <nuttx/config.h>

#include <stdint.h>
#include <stdbool.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/arch.h>
#include <nuttx/spi/spi.h>
#include <nuttx/spi/spi_transfer.h>

#include "tricore_gpio.h"
#include "tc3x_qspi.h"

#if defined(CONFIG_TC3X_QSPI3_MASTER) || defined(CONFIG_TC3X_QSPI4_MASTER)

#ifdef CONFIG_TC3X_QSPI3_MASTER
static void tc375_qspi3_pinmux(void)
{
  aurix_config_gpio(AURIX_GPIO(2, 5, GPIO_INPUT,  GPIO_PULL_UP));
  aurix_config_gpio(AURIX_GPIO(2, 6, GPIO_PERIPH, GPIO_ALT3));
  aurix_config_gpio(AURIX_GPIO(2, 7, GPIO_PERIPH, GPIO_ALT3));
  aurix_config_gpio(AURIX_GPIO(2, 4, GPIO_INPUT,  GPIO_PULL_UP));
  up_mdelay(2);
  aurix_config_gpio(AURIX_GPIO(2, 4, GPIO_PERIPH, GPIO_ALT3));
}
#endif

#ifdef CONFIG_TC3X_QSPI4_MASTER
/* X1 header (TC37x DS Table 2-29): P22.0 MTSR, P22.3 SCLK, P22.2 SLSO3
 * on ALT3, P22.1 MRSTB input (MRIS=1).
 */

static void tc375_qspi4_pinmux(void)
{
  aurix_config_gpio(AURIX_GPIO(22, 1, GPIO_INPUT,  GPIO_PULL_UP));
  aurix_config_gpio(AURIX_GPIO(22, 0, GPIO_PERIPH, GPIO_ALT3));
  aurix_config_gpio(AURIX_GPIO(22, 3, GPIO_PERIPH, GPIO_ALT3));
  aurix_config_gpio(AURIX_GPIO(22, 2, GPIO_PERIPH, GPIO_ALT3));
}
#endif

static int tc375_qspi_register(int bus)
{
  FAR struct spi_dev_s *dev;

  dev = tc3x_qspibus_initialize(bus);
  if (dev == NULL)
    {
      _err("QSPI%d: bus initialize failed\n", bus);
      return -ENODEV;
    }

#ifdef CONFIG_SPI_DRIVER
  {
    int ret = spi_register(dev, bus);
    if (ret < 0)
      {
        _err("QSPI%d: spi_register(%d) failed: %d\n", bus, bus, ret);
        return ret;
      }
  }
#endif

  return OK;
}

int tc375_qspi_initialize(void)
{
  static bool s_initialized;
  int ret = OK;

  if (s_initialized)
    {
      return OK;
    }

#ifdef CONFIG_TC3X_QSPI3_MASTER
  tc375_qspi3_pinmux();
  ret = tc375_qspi_register(3);
  if (ret < 0)
    {
      return ret;
    }
#endif

#ifdef CONFIG_TC3X_QSPI4_MASTER
  tc375_qspi4_pinmux();
  ret = tc375_qspi_register(4);
  if (ret < 0)
    {
      return ret;
    }
#endif

  s_initialized = true;
  return ret;
}

#endif /* CONFIG_TC3X_QSPI3_MASTER || CONFIG_TC3X_QSPI4_MASTER */
