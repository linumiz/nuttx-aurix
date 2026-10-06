/****************************************************************************
 * arch/tricore/src/tc4x/tc4x_egtm_capture.h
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
 ****************************************************************************/

#ifndef __ARCH_TRICORE_SRC_TC4X_TC4X_EGTM_CAPTURE_H
#define __ARCH_TRICORE_SRC_TC4X_TC4X_EGTM_CAPTURE_H

#include <nuttx/config.h>

#include "tricore_gpio.h"

#ifdef CONFIG_TC4X_EGTM_CAPTURE_LOWERHALF

/* Bind a TIM channel to /dev/cap<minor>. */

int tc4x_egtm_capture_register(int minor,
                                uint8_t cluster, uint8_t ch,
                                gpio_pinset_t pin,
                                uint8_t input_src, int irq);

#endif /* CONFIG_TC4X_EGTM_CAPTURE_LOWERHALF */
#endif /* __ARCH_TRICORE_SRC_TC4X_TC4X_EGTM_CAPTURE_H */
