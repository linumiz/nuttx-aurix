/****************************************************************************
 * arch/tricore/src/aurix/tricore_asclin_spi.h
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

#ifndef __ARCH_TRICORE_SRC_AURIX_TRICORE_ASCLIN_SPI_H
#define __ARCH_TRICORE_SRC_AURIX_TRICORE_ASCLIN_SPI_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <stdint.h>
#include <stdbool.h>
#include <nuttx/spi/spi.h>

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: aurix_asclin_spibus_initialize
 *
 * Description:
 *   Initialize an ASCLIN module in SPI master mode (FRAMECON.MODE = SPI)
 *   and return a reference to the SPI interface.  Chip select is driven
 *   by the board through board_aurix_asclin_spi_select(), not by the
 *   hardware ASLSO signal.
 *
 * Input Parameters:
 *   bus - SPI bus number.  TC3x: the ASCLIN instance
 *         (CONFIG_TC3X_ASCLINn_SPI).  TC4x: 0 for CONFIG_TC4X_ASCLIN3_SPI.
 *
 * Returned Value:
 *   A pointer to the SPI bus interface on success; NULL on failure.
 *
 ****************************************************************************/

FAR struct spi_dev_s *aurix_asclin_spibus_initialize(int bus);

/****************************************************************************
 * Name: board_aurix_setup_asclin_spi_pin
 *
 * Description:
 *   Board hook.  Configure the MOSI (ATX), SCLK (ASCLK), CS and MISO (ARX)
 *   pins of the given SPI bus.  Not called when loopback is enabled.  The
 *   weak default returns -ENOSYS.
 *
 * Returned Value:
 *   The IOCR.ALTI value (ASCLIN_IOCR_ALTI_x) selecting the MISO input, or
 *   a negated errno on failure.
 *
 ****************************************************************************/

int board_aurix_setup_asclin_spi_pin(int bus);

/****************************************************************************
 * Name: board_aurix_asclin_spi_select
 *
 * Description:
 *   Board hook.  Assert (selected = true) or release the chip select for
 *   devid.  The weak default does nothing.
 *
 ****************************************************************************/

void board_aurix_asclin_spi_select(int bus, uint32_t devid, bool selected);

#endif /* __ARCH_TRICORE_SRC_AURIX_TRICORE_ASCLIN_SPI_H */
