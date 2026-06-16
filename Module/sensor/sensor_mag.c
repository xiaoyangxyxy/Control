/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2025-05-06     PC       the first version
 */
#include "sensor_mag.h"
#include "dev_mag.h"

/**
 * @brief Set mag rotation matrix
 *
 * @param dev
 * @param mag_dev Mag sensor device
 * @param rotation Mag rotation matrix (3x3)
 */
void sensor_mag_set_rotation(sensor_mag_t *sensor_mag_dev, const float rotation[9])
{
    sensor_mag_dev->rotation[0][0] = rotation[0];
    sensor_mag_dev->rotation[0][1] = rotation[1];
    sensor_mag_dev->rotation[0][2] = rotation[2];
    sensor_mag_dev->rotation[1][0] = rotation[3];
    sensor_mag_dev->rotation[1][1] = rotation[4];
    sensor_mag_dev->rotation[1][2] = rotation[5];
    sensor_mag_dev->rotation[2][0] = rotation[6];
    sensor_mag_dev->rotation[2][1] = rotation[7];
    sensor_mag_dev->rotation[2][2] = rotation[8];
}

/**
 * @brief Set mag offset
 *
 * @param mag_dev Mag sensor device
 * @param offset Mag offset
 */
void sensor_mag_set_offset(sensor_mag_t *sensor_mag_dev, const float offset[3])
{
    sensor_mag_dev->offset[0] = offset[0];
    sensor_mag_dev->offset[1] = offset[1];
    sensor_mag_dev->offset[2] = offset[2];
}

/**
 * @brief Correct mag data based on offset and rotation matrix
 *
 * @param mag_dev Mag sensor device
 * @param src Original mag data
 * @param dst Corrected mag data
 */
void sensor_mag_correct(sensor_mag_t *sensor_mag_dev, const float src[3], float dst[3])
{

    float temp[3];

    temp[0] = src[0] - sensor_mag_dev->offset[0];
    temp[1] = src[1] - sensor_mag_dev->offset[1];
    temp[2] = src[2] - sensor_mag_dev->offset[2];

    dst[0] = sensor_mag_dev->rotation[0][0] * temp[0] + sensor_mag_dev->rotation[0][1] * temp[1] + sensor_mag_dev->rotation[0][2] * temp[2];
    dst[1] = sensor_mag_dev->rotation[1][0] * temp[0] + sensor_mag_dev->rotation[1][1] * temp[1] + sensor_mag_dev->rotation[1][2] * temp[2];
    dst[2] = sensor_mag_dev->rotation[2][0] * temp[0] + sensor_mag_dev->rotation[2][1] * temp[1] + sensor_mag_dev->rotation[2][2] * temp[2];
}

/**
 * @brief Measure scaled mag data (gauss)
 *
 * @param mag_dev Mag sensor device
 * @param buffer Data buffer
 * @return fmt_err_t FMT_EOK for success
 */
rt_err_t sensor_mag_measure(sensor_mag_t *sensor_mag_dev, float buffer[3])
{
    rt_size_t r_byte;

    r_byte = rt_device_read(sensor_mag_dev->mag_dev, 0, (void*)buffer, 12);

    return r_byte == 12 ? RT_EOK : RT_ERROR;
}

/**
 * @brief Initialize magetometer sensor device
 *
 * @param mag_dev_name Magnetometer device name
 * @return sensor_mag_t Magnetometer sensor device
 */
sensor_mag_t *sensor_mag_init(const char* mag_dev_name)
{
    sensor_mag_t *sensor_mag_dev = (sensor_mag_t *)rt_malloc(sizeof(sensor_mag_t));
    RT_ASSERT(sensor_mag_dev != NULL);

    sensor_mag_dev->mag_dev = rt_device_find(mag_dev_name);

    RT_ASSERT(sensor_mag_dev->mag_dev);

    RT_ASSERT(rt_device_open(sensor_mag_dev->mag_dev, RT_DEVICE_OFLAG_RDWR)==RT_EOK);

    return sensor_mag_dev;
}