/****************************************************************************
 * arch/tricore/src/aurix/tricore_qspi_slave.h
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

#ifndef __ARCH_TRICORE_SRC_AURIX_TRICORE_QSPI_SLAVE_H
#define __ARCH_TRICORE_SRC_AURIX_TRICORE_QSPI_SLAVE_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>

#include <nuttx/spi/slave.h>

#include "tricore_gpio.h"

#ifndef __ASSEMBLY__

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* Board wiring of a slave module.  The PISEL fields pick the pin variant
 * (0 = A, 1 = B, ...; SLSIS: 0 = none, 1 = A, ...) that pinmux configured.
 */

struct tricore_qspi_slave_pins_s
{
  gpio_pinset_t slsi;        /* Slave select pin, read before a re-arm */
  uint8_t       sris;        /* PISEL.SRIS: MTSR input */
  uint8_t       scis;        /* PISEL.SCIS: SCLK input */
  uint8_t       slsis;       /* PISEL.SLSIS: slave select input */
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: tricore_qspi_slave_initialize
 *
 * Description:
 *   Initialize a QSPI module in the slave role.  The module is clocked and
 *   configured but stays in PAUSE until the controller is bound.  Pins must
 *   be configured by the board before calling this function.
 *
 * Input Parameters:
 *   bus  - QSPI module number (0-7).
 *   pins - The module's input selection and slave select pin.
 *
 * Returned Value:
 *   The slave controller on success; NULL if the module is not configured
 *   for the slave role or its clock does not start.
 *
 ****************************************************************************/

struct spi_slave_ctrlr_s *
tricore_qspi_slave_initialize(int bus,
                              const struct tricore_qspi_slave_pins_s *pins);

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_TRICORE_SRC_AURIX_TRICORE_QSPI_SLAVE_H */
