/****************************************************************************
 * boards/tricore/tc3x/a2g-tc397xa-3v3-tft/src/tc397_asclin_spi.c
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

#include <stdint.h>
#include <stdbool.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/spi/spi.h>
#include <nuttx/spi/spi_transfer.h>

#include "tricore_gpio.h"
#include "tricore_asclin.h"
#include "tricore_asclin_spi.h"

#ifdef CONFIG_TC3X_ASCLIN3_SPI

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* ASCLIN3 on the X103 header; P00.1 is ARXE (IOCR.ALTI = E). */

#define TC397_SPI_MOSI  AURIX_GPIO(0, 0, GPIO_PERIPH, GPIO_ALT3)
#define TC397_SPI_MISO  AURIX_GPIO(0, 1, GPIO_INPUT,  GPIO_PULL_NONE)
#define TC397_SPI_SCLK  AURIX_GPIO(0, 2, GPIO_PERIPH, GPIO_ALT2)
#define TC397_SPI_CS    (AURIX_GPIO(0, 3, GPIO_OUTPUT, GPIO_ALT0) | \
                         GPIO_OUTPUT_HIGH)

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: board_aurix_setup_asclin_spi_pin
 *
 * Description:
 *   Configure the ASCLIN SPI pins for the given bus.
 *
 * Returned Value:
 *   The ASCLIN IOCR.ALTI receive input selection on success; -ENODEV if
 *   the bus is not supported by this board.
 *
 ****************************************************************************/

int board_aurix_setup_asclin_spi_pin(int bus)
{
  if (bus != 3)
    {
      return -ENODEV;
    }

  aurix_config_gpio(TC397_SPI_MOSI);
  aurix_config_gpio(TC397_SPI_MISO);
  aurix_config_gpio(TC397_SPI_SCLK);
  aurix_config_gpio(TC397_SPI_CS);

  return ASCLIN_IOCR_ALTI_E;
}

/****************************************************************************
 * Name: board_aurix_asclin_spi_select
 *
 * Description:
 *   Assert or de-assert the chip-select GPIO for the given bus.
 *
 ****************************************************************************/

void board_aurix_asclin_spi_select(int bus, uint32_t devid, bool selected)
{
  if (bus == 3)
    {
      aurix_gpio_write(TC397_SPI_CS, !selected);
    }
}

/****************************************************************************
 * Name: tc397_asclin_spi_initialize
 *
 * Description:
 *   Initialize ASCLIN3 as SPI bus 3 and, if enabled, register /dev/spi3.
 *
 ****************************************************************************/

int tc397_asclin_spi_initialize(void)
{
  FAR struct spi_dev_s *spi = aurix_asclin_spibus_initialize(3);

  if (spi == NULL)
    {
      return -ENODEV;
    }

#ifdef CONFIG_TRICORE_ASCLIN_SPI_CHARDEV
  return spi_register(spi, 3);
#else
  return OK;
#endif
}

#endif /* CONFIG_TC3X_ASCLIN3_SPI */
