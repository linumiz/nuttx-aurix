/****************************************************************************
 * include/nuttx/net/tc4x_geth.h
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

#ifndef __INCLUDE_NUTTX_NET_TC4X_GETH_H
#define __INCLUDE_NUTTX_NET_TC4X_GETH_H

#include <nuttx/compiler.h>

#include <stdbool.h>
#include <stdint.h>

enum tc4x_geth_dre_state_e
{
  TC4X_GETH_DRE_UNINITIALIZED = 0,
  TC4X_GETH_DRE_READY,
  TC4X_GETH_DRE_ATTACHED,
  TC4X_GETH_DRE_RUNNING,
};

struct tc4x_geth_dre_config_s
{
  uintptr_t tx_desc;
  uintptr_t rx_desc;
  uint16_t descriptor_count;
  uint16_t rx_buffer_size;
};

int tc4x_geth_dre_attach(
  FAR const struct tc4x_geth_dre_config_s *config);
int tc4x_geth_dre_start(void);
int tc4x_geth_dre_stop(void);
int tc4x_geth_dre_get_state(FAR enum tc4x_geth_dre_state_e *state);

/* Provided by the board: PHY0 copper and SerDes link towards MAC0. */

int tc4x_geth_dre_link_status(FAR bool *link_up);

#endif /* __INCLUDE_NUTTX_NET_TC4X_GETH_H */
