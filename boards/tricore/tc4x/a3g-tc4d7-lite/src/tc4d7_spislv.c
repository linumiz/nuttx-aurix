/****************************************************************************
 * boards/tricore/tc4x/a3g-tc4d7-lite/src/tc4d7_spislv.c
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

#include <errno.h>
#include <debug.h>

#include <nuttx/spi/slave.h>

#include "tricore_gpio.h"
#include "tricore_qspi_slave.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

#ifdef CONFIG_TC4X_QSPI4_SLAVE
/* QSPI4 slave on the X1 header (TC4Dx DS Table 48): P22.3 SCLKB,
 * P22.0 MTSRB, P22.2 SLSIB in, P22.1 MRST out (ALT3).  Variant B is
 * SRIS/SCIS = 1 and SLSIS = 2 (SLSIS 0 means no input).
 */

static const struct tricore_qspi_slave_pins_s g_qspi4_slave_pins =
{
  .slsi  = AURIX_GPIO(22, 2, GPIO_INPUT, GPIO_PULL_UP),
  .sris  = 1,
  .scis  = 1,
  .slsis = 2,
};

static void tc4d7_qspi4_slave_pinmux(void)
{
  aurix_config_gpio(AURIX_GPIO(22, 3, GPIO_INPUT, GPIO_PULL_DOWN));
  aurix_config_gpio(AURIX_GPIO(22, 0, GPIO_INPUT, GPIO_PULL_NONE));
  aurix_config_gpio(g_qspi4_slave_pins.slsi);
  aurix_config_gpio(AURIX_GPIO(22, 1, GPIO_PERIPH, GPIO_ALT3)
                    | GPIO_PERIPH_OWN_PAD);
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: tc4d7_spislv_bringup
 *
 * Description:
 *   Configure the pins of each QSPI module in the slave role, initialize
 *   the controller and register it as /dev/spislvN.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int tc4d7_spislv_bringup(void)
{
#ifdef CONFIG_TC4X_QSPI4_SLAVE
  struct spi_slave_ctrlr_s *ctrlr;
  int ret = OK;

  tc4d7_qspi4_slave_pinmux();
  ctrlr = tricore_qspi_slave_initialize(4, &g_qspi4_slave_pins);
  if (ctrlr == NULL)
    {
      spierr("QSPI4: slave initialize failed\n");
      return -ENODEV;
    }

#  ifdef CONFIG_SPI_SLAVE_DRIVER
  ret = spi_slave_register(ctrlr, 4);
  if (ret < 0)
    {
      spierr("QSPI4: spi_slave_register failed: %d\n", ret);
    }
#  endif

  return ret;
#else
  return OK;
#endif
}
