# ##############################################################################
# arch/tricore/src/aurix/CMakeLists.txt
#
# SPDX-License-Identifier: Apache-2.0
#
# Licensed to the Apache Software Foundation (ASF) under one or more contributor
# license agreements.  See the NOTICE file distributed with this work for
# additional information regarding copyright ownership.  The ASF licenses this
# file to you under the Apache License, Version 2.0 (the "License"); you may not
# use this file except in compliance with the License.  You may obtain a copy of
# the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
# WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
# License for the specific language governing permissions and limitations under
# the License.
#
# ##############################################################################

set(SRCS)

if(CONFIG_TRICORE_UART0 OR CONFIG_TRICORE_UART1)
  list(APPEND SRCS tricore_serial.c)
endif()

if(CONFIG_DEV_GPIO)
  list(APPEND SRCS tricore_gpio_lower.c)
endif()

if(CONFIG_I2C)
  list(APPEND SRCS tricore_i2c.c)
endif()

if(CONFIG_CAN_MCAN)
  list(APPEND SRCS tricore_mcmcan.c)
endif()

if(CONFIG_TRICORE_FLASH_MTD)
  list(APPEND SRCS tricore_flash.c)
endif()

if(CONFIG_TC3X_GPT1_CAP OR CONFIG_TC3X_GPT2_CAP OR CONFIG_TC4X_GPT1_CAP OR CONFIG_TC4X_GPT2_CAP)
  list(APPEND SRCS tricore_gpt12_cap.c)
endif()

if(CONFIG_TC3X_QSPI_MASTER OR CONFIG_TC4X_QSPI_MASTER)
  list(APPEND SRCS aurix_qspi.c)
endif()

if(CONFIG_TRICORE_ASCLIN_SPI)
  list(APPEND SRCS tricore_asclin_spi.c)
endif()

if(CONFIG_TRICORE_QSPI_SLAVE)
  list(APPEND SRCS tricore_qspi_slave.c)
endif()

target_sources(arch PRIVATE ${SRCS})
