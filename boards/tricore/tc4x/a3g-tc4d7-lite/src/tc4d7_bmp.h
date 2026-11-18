/****************************************************************************
 * boards/tricore/tc4x/a3g-tc4d7-lite/src/tc4d7_bmp.h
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

#ifndef __BOARDS_TRICORE_TC4X_A3G_TC4D7_LITE_SRC_TC4D7_BMP_H
#define __BOARDS_TRICORE_TC4X_A3G_TC4D7_LITE_SRC_TC4D7_BMP_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef CONFIG_TC4D7_CAN0_CPU
#  define TC4D7_CAN0_CPU  CONFIG_TC4D7_CAN0_CPU
#else
#  define TC4D7_CAN0_CPU  0
#endif

#ifdef CONFIG_TC4D7_ETH0_CPU
#  define TC4D7_ETH0_CPU  CONFIG_TC4D7_ETH0_CPU
#else
#  define TC4D7_ETH0_CPU  0
#endif

#endif /* __BOARDS_TRICORE_TC4X_A3G_TC4D7_LITE_SRC_TC4D7_BMP_H */
