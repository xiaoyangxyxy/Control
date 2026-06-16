/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2025-05-06     PC       the first version
 */
#ifndef MODULE_SENSOR_SENSOR_MAG_H_
#define MODULE_SENSOR_SENSOR_MAG_H_

#include <rtthread.h>
#include <drv_common.h>
#include <rtdevice.h>
#include "module/sensor/sensor_hub.h"

#ifdef __cplusplus
extern "C" {
#endif

sensor_mag_t *sensor_mag_init(const char* mag_dev_name);
rt_err_t sensor_mag_measure(sensor_mag_t *sensor_mag_dev, float buffer[3]);
void sensor_mag_set_rotation(sensor_mag_t *sensor_mag_dev, const float rotation[9]);
void sensor_mag_set_offset(sensor_mag_t *sensor_mag_dev, const float offset[3]);
void sensor_mag_correct(sensor_mag_t *sensor_mag_dev, const float src[3], float dst[3]);

#ifdef __cplusplus
}
#endif


#endif /* MODULE_SENSOR_SENSOR_MAG_H_ */
