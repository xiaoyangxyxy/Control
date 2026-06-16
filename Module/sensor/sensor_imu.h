/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2025-05-04     PC       the first version
 */
#ifndef MODULE_SENSOR_SENSOR_IMU_H_
#define MODULE_SENSOR_SENSOR_IMU_H_

#include <rtthread.h>
#include <rtdevice.h>
#include "sensor_hub.h"
// #include "fmt_def.h"

#ifdef __cplusplus
extern "C" {
#endif

sensor_imu_t * sensor_imu_init(const char* imu_dev_name,const char* pwm_dev_name);
void sensor_set_rotation(sensor_imu_t *sensor_imu_dev, const float rotation_gyr[9],const float rotation_acc[9]);
void sensor_set_offset(sensor_imu_t *sensor_imu_dev, const float offset_gry[3],const float offset_acc[3]);
void sensor_correct(sensor_imu_t *sensor_imu_dev,  float src_gyr[3], float dst_gyr[3], float src_acc[3], float dst_acc[3]);
rt_err_t sensor_measure(sensor_imu_t *sensor_imu_dev, float buffer_gyr[3],float buffer_acc[3]);

#ifdef __cplusplus
}
#endif



#endif /* MODULE_SENSOR_SENSOR_IMU_H_ */
