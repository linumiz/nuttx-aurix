/****************************************************************************
 * arch/tricore/src/tc4x/tc4x_egtm_capture.c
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

#include <nuttx/config.h>

#include <errno.h>
#include <debug.h>
#include <stdio.h>

#include <nuttx/arch.h>
#include <nuttx/semaphore.h>
#include <nuttx/timers/capture.h>

#include "hardware/tc4x_egtm.h"
#include "tricore_gpio.h"
#include "tc4x_egtm.h"
#include "tc4x_egtm_capture.h"

#ifdef CONFIG_TC4X_EGTM_CAPTURE_LOWERHALF

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define TC4X_CAP_MAX_MINORS (EGTM_NCLUSTERS * EGTM_TIM_NCHANNELS)
#define TC4X_CAP_SAMPLE_RETRIES 100

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct tc4x_cap_dev_s
{
  struct cap_lowerhalf_s base;  /* must be first for upcast */
  uint8_t  cluster;
  uint8_t  ch;
  int      irq;
  sem_t    sample_sem;
  uint8_t  sample_valid;
  uint8_t  duty;
  uint32_t freq;
  uint32_t edges;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int tc4x_cap_start(FAR struct cap_lowerhalf_s *lower);
static int tc4x_cap_stop(FAR struct cap_lowerhalf_s *lower);
static int tc4x_cap_isr(int irq, FAR void *context, FAR void *arg);
static int tc4x_cap_getduty(FAR struct cap_lowerhalf_s *lower,
                             FAR uint8_t *duty);
static int tc4x_cap_getfreq(FAR struct cap_lowerhalf_s *lower,
                             FAR uint32_t *freq);
static int tc4x_cap_getedges(FAR struct cap_lowerhalf_s *lower,
                              FAR uint32_t *edges);
static int tc4x_cap_update(FAR struct tc4x_cap_dev_s *p);
static int tc4x_cap_ioctl(FAR struct cap_lowerhalf_s *lower,
                           int cmd, unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct cap_ops_s g_tc4x_cap_ops =
{
  .start    = tc4x_cap_start,
  .stop     = tc4x_cap_stop,
  .getduty  = tc4x_cap_getduty,
  .getfreq  = tc4x_cap_getfreq,
  .getedges = tc4x_cap_getedges,
  .ioctl    = tc4x_cap_ioctl,
};

static struct tc4x_cap_dev_s g_cap[TC4X_CAP_MAX_MINORS];

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static int tc4x_cap_start(FAR struct cap_lowerhalf_s *lower)
{
  FAR struct tc4x_cap_dev_s *p = (FAR struct tc4x_cap_dev_s *)lower;

  p->sample_valid = 0;
  tc4x_egtm_tim_setup(p->cluster, p->ch, p->irq,
                       p->irq >= 0 ? tc4x_cap_isr : NULL);
  return OK;
}

static int tc4x_cap_stop(FAR struct cap_lowerhalf_s *lower)
{
  FAR struct tc4x_cap_dev_s *p = (FAR struct tc4x_cap_dev_s *)lower;

  p->sample_valid = 0;
  tc4x_egtm_tim_stop(p->cluster, p->ch);
  return OK;
}

static int tc4x_cap_isr(int irq, FAR void *context, FAR void *arg)
{
  uint8_t cluster = (uint8_t)((uintptr_t)arg >> 8);
  uint8_t channel = (uint8_t)(uintptr_t)arg;
  int minor;

  UNUSED(irq);
  UNUSED(context);

  for (minor = 0; minor < TC4X_CAP_MAX_MINORS; minor++)
    {
      FAR struct tc4x_cap_dev_s *p = &g_cap[minor];

      if (p->base.ops != NULL && p->cluster == cluster &&
          p->ch == channel)
        {
          nxsem_post(&p->sample_sem);
          break;
        }
    }

  return OK;
}

static int tc4x_cap_update(FAR struct tc4x_cap_dev_s *p)
{
  uint32_t period;
  uint32_t high;
  int retries;

  if (p->irq >= 0)
    {
      while (nxsem_trywait(&p->sample_sem) == 0)
        {
        }

      if (nxsem_tickwait(&p->sample_sem, MSEC2TICK(100)) < 0)
        {
          return -ENODATA;
        }

      tc4x_egtm_tim_read(p->cluster, p->ch, &period, &high,
                          &p->edges);
    }
  else
    {
      period = 0;

      for (retries = 0; retries < TC4X_CAP_SAMPLE_RETRIES; retries++)
        {
          tc4x_egtm_tim_read(p->cluster, p->ch, &period, &high,
                              &p->edges);
          if (period != 0)
            {
              break;
            }

          up_mdelay(1);
        }
    }

  if (period == 0)
    {
      return -ENODATA;
    }

  p->duty = (uint8_t)(((uint64_t)high * 100u + period / 2u) / period);
  p->freq = (uint32_t)CONFIG_TC4X_EGTM_CAPTURE_F_HZ / period;
  p->sample_valid = 1;
  return OK;
}

static int tc4x_cap_getduty(FAR struct cap_lowerhalf_s *lower,
                             FAR uint8_t *duty)
{
  FAR struct tc4x_cap_dev_s *p = (FAR struct tc4x_cap_dev_s *)lower;

  if (!p->sample_valid && tc4x_cap_update(p) < 0)
    {
      return -ENODATA;
    }

  *duty = p->duty;
  return OK;
}

static int tc4x_cap_getfreq(FAR struct cap_lowerhalf_s *lower,
                             FAR uint32_t *freq)
{
  FAR struct tc4x_cap_dev_s *p = (FAR struct tc4x_cap_dev_s *)lower;

  if (!p->sample_valid && tc4x_cap_update(p) < 0)
    {
      return -ENODATA;
    }

  *freq = p->freq;
  return OK;
}

static int tc4x_cap_getedges(FAR struct cap_lowerhalf_s *lower,
                              FAR uint32_t *edges)
{
  FAR struct tc4x_cap_dev_s *p = (FAR struct tc4x_cap_dev_s *)lower;

  if (!p->sample_valid && tc4x_cap_update(p) < 0)
    {
      return -ENODATA;
    }

  *edges = p->edges;
  p->sample_valid = 0;
  return OK;
}

static int tc4x_cap_ioctl(FAR struct cap_lowerhalf_s *lower,
                           int cmd, unsigned long arg)
{
  UNUSED(lower); UNUSED(cmd); UNUSED(arg);
  return -ENOTTY;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: tc4x_egtm_capture_register
 *
 * Description:
 *   Bind TIM[cluster]_CH[ch] to /dev/cap<minor>. First call also brings up
 *   eGTM. Returns -EBUSY if the minor slot is already bound.
 *
 ****************************************************************************/

int tc4x_egtm_capture_register(int minor,
                                uint8_t cluster, uint8_t ch,
                                gpio_pinset_t pin,
                                uint8_t input_src, int irq)
{
  char devpath[12];
  int ret;

  if (minor < 0 || minor >= TC4X_CAP_MAX_MINORS)
    {
      return -EINVAL;
    }

  if (cluster >= EGTM_NCLUSTERS || ch >= EGTM_TIM_NCHANNELS)
    {
      return -EINVAL;
    }

  if (g_cap[minor].base.ops != NULL)
    {
      return -EBUSY;
    }

  tc4x_egtm_init(1);

  ret = nxsem_init(&g_cap[minor].sample_sem, 0, 0);
  if (ret < 0)
    {
      return ret;
    }

  g_cap[minor].cluster   = cluster;
  g_cap[minor].ch        = ch;
  g_cap[minor].irq       = irq;
  g_cap[minor].base.ops  = &g_tc4x_cap_ops;

  aurix_config_gpio(pin);
  tc4x_egtm_tim_insel_set(cluster, ch, input_src);

  snprintf(devpath, sizeof(devpath), "/dev/cap%d", minor);
  ret = cap_register(devpath, &g_cap[minor].base);
  if (ret < 0)
    {
      g_cap[minor].base.ops = NULL;
      nxsem_destroy(&g_cap[minor].sample_sem);
    }

  return ret;
}

#endif /* CONFIG_TC4X_EGTM_CAPTURE_LOWERHALF */
