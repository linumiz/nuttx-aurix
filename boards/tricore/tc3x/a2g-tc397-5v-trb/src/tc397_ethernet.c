/****************************************************************************
 * boards/tricore/tc3x/a2g-tc397-5v-trb/src/tc397_ethernet.c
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
#include <stdio.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/arch.h>
#include <nuttx/board.h>
#include <nuttx/sched.h>
#include <nuttx/net/mii.h>
#include <nuttx/net/gmii.h>
#include <nuttx/net/mdio.h>

#include "tricore_gpio.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define TC397_PHY_NAME            "RTL8211FI"
#define TC397_GETH_INTF           0
#define TC397_MDIO_PORT           0
#define TC397_PHY_ADDR_COUNT      32
#define TC397_PHY_ID_NONE         0x0000
#define TC397_PHY_ID_FLOAT        0xffff
#define TC397_PAD_RGMII           3
#define TC397_PHY_RESET_POLLS     50
#define TC397_PHY_RESET_POLL_USEC 10000
#define TC397_PHY_ANEG_POLLS      50
#define TC397_PHY_ANEG_POLL_USEC  100000

#define TC397_RGMII_OUT(pin, alt) \
  AURIX_GPIO_FULL(GPIO_PORT11, pin, GPIO_PERIPH, alt, 0, 0, \
                  TC397_PAD_RGMII, 0, GPIO_PERIPH_OWN_PAD)

#define TC397_RGMII_IN(pin) \
  AURIX_GPIO_FULL(GPIO_PORT11, pin, GPIO_INPUT, GPIO_PULL_NONE, 0, 0, \
                  TC397_PAD_RGMII, 0, GPIO_PERIPH_OWN_PAD)

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

struct mdio_bus_s *dwxgmac_mdio_bus_initialize(uint8_t port, uintptr_t base);
int tc3x_geth_init(int intf);
int tc397_ethernet_initialize(void);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const gpio_pinset_t g_tc397_geth_pins[] =
{
  TC397_RGMII_OUT(GPIO_PIN0, GPIO_ALT6),
  TC397_RGMII_OUT(GPIO_PIN1, GPIO_ALT6),
  TC397_RGMII_OUT(GPIO_PIN2, GPIO_ALT6),
  TC397_RGMII_OUT(GPIO_PIN3, GPIO_ALT6),
  TC397_RGMII_OUT(GPIO_PIN4, GPIO_ALT7),
  TC397_RGMII_OUT(GPIO_PIN6, GPIO_ALT6),
  TC397_RGMII_IN(GPIO_PIN5),
  TC397_RGMII_IN(GPIO_PIN7),
  TC397_RGMII_IN(GPIO_PIN8),
  TC397_RGMII_IN(GPIO_PIN9),
  TC397_RGMII_IN(GPIO_PIN10),
  TC397_RGMII_IN(GPIO_PIN11),
  TC397_RGMII_IN(GPIO_PIN12),
  AURIX_GPIO(GPIO_PORT12, GPIO_PIN0, GPIO_PERIPH, GPIO_ALT6),
  AURIX_GPIO(GPIO_PORT12, GPIO_PIN1, GPIO_INPUT, GPIO_PULL_NONE),
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static void tc397_config_geth_pins(void)
{
  size_t i;

  for (i = 0; i < sizeof(g_tc397_geth_pins) / sizeof(g_tc397_geth_pins[0]);
       i++)
    {
      aurix_config_gpio(g_tc397_geth_pins[i]);
    }
}

static int tc397_phy_scan(FAR struct mdio_bus_s *mdio)
{
  uint16_t id1;
  uint16_t id2;
  uint8_t addr;

  if (mdio == NULL)
    {
      return -EINVAL;
    }

  for (addr = 0; addr < TC397_PHY_ADDR_COUNT; addr++)
    {
      id1 = TC397_PHY_ID_NONE;
      id2 = TC397_PHY_ID_NONE;
      mdio_read(mdio, addr, MII_PHYID1, &id1);
      mdio_read(mdio, addr, MII_PHYID2, &id2);
      if (id1 != TC397_PHY_ID_NONE && id1 != TC397_PHY_ID_FLOAT)
        {
          printf("%s at addr %u (id1=0x%04x id2=0x%04x)\n",
                 TC397_PHY_NAME, addr, id1, id2);

          return addr;
        }
    }

  printf("%s: no PHY on the MDIO bus\n", TC397_PHY_NAME);

  return -ENODEV;
}

static int tc397_phy_wait(FAR struct mdio_bus_s *mdio, uint8_t addr,
                          uint8_t reg, uint16_t mask, bool set, int polls,
                          useconds_t usec)
{
  uint16_t val;
  int ret;
  int i;

  if (mdio == NULL)
    {
      return -EINVAL;
    }

  for (i = 0; i < polls; i++)
    {
      ret = mdio_read(mdio, addr, reg, &val);
      if (ret < 0)
        {
          return ret;
        }

      if (((val & mask) != 0) == set)
        {
          return OK;
        }

      nxsched_usleep(usec);
    }

  return -ETIMEDOUT;
}

static int tc397_init_phy(FAR struct mdio_bus_s *mdio)
{
  uint16_t physr;
  uint16_t speed;
  uint8_t addr;
  int ret;

  if (mdio == NULL)
    {
      return -EINVAL;
    }

  ret = tc397_phy_scan(mdio);
  if (ret < 0)
    {
      return ret;
    }

  addr = (uint8_t)ret;

  ret = mdio_write(mdio, addr, MII_MCR, MII_MCR_RESET);
  if (ret < 0)
    {
      return ret;
    }

  ret = tc397_phy_wait(mdio, addr, MII_MCR, MII_MCR_RESET, false,
                       TC397_PHY_RESET_POLLS, TC397_PHY_RESET_POLL_USEC);
  if (ret < 0)
    {
      printf("%s: reset timeout\n", TC397_PHY_NAME);

      return ret;
    }

  ret = mdio_write(mdio, addr, MII_MCR, MII_MCR_ANENABLE |
                   MII_MCR_ANRESTART);
  if (ret < 0)
    {
      return ret;
    }

  ret = tc397_phy_wait(mdio, addr, MII_MSR, MII_MSR_ANEGCOMPLETE, true,
                       TC397_PHY_ANEG_POLLS, TC397_PHY_ANEG_POLL_USEC);
  if (ret < 0)
    {
      printf("%s: autoneg not complete, link comes up later\n",
             TC397_PHY_NAME);

      return OK;
    }

  ret = mdio_read(mdio, addr, GMII_RTL8211F_PHYSR_A43, &physr);
  if (ret == OK)
    {
      speed = physr & GMII_RTL8211F_PHYSR_SPEED_MASK;
      printf("%s: link %s Mbps\n", TC397_PHY_NAME,
             speed == GMII_RTL8211F_PHYSR_1000MBPS ? "1000" :
             speed == GMII_RTL8211F_PHYSR_100MBPS ? "100" : "10");
    }

  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

int tc397_ethernet_initialize(void)
{
  FAR struct mdio_bus_s *mdio;
  int ret;

  tc397_config_geth_pins();

  ret = tc3x_geth_init(TC397_GETH_INTF);
  if (ret < 0)
    {
      nerr("ERROR: tc3x_geth_init failed: %d\n", ret);

      return ret;
    }

  mdio = dwxgmac_mdio_bus_initialize(TC397_MDIO_PORT, CONFIG_DWXGMAC_BASE);
  if (mdio == NULL)
    {
      return -ENODEV;
    }

  return tc397_init_phy(mdio);
}
