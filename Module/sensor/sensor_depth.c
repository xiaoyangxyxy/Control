//
// Created by PC on 2025/10/1.
//
#include <rtthread.h>
#include <rtdevice.h>
#include "sensor_depth.h"

/**
 * @brief Set depth offset
 *
 * @param depth_dev Depth sensor device
 * @param offset Depth offset (m)
 */
void sensor_depth_set_offset(sensor_depth_t *sensor_depth_dev, float offset)
{
    sensor_depth_dev->offset = offset;
}

/**
 * @brief Correct depth data based on offset
 *
 * @param depth_dev Depth sensor device
 * @param src Original depth data
 * @param dst Corrected depth data
 */
void sensor_depth_correct(sensor_depth_t *sensor_depth_dev, float src, float *dst)
{
    *dst = src - sensor_depth_dev->offset;
}

/**
 * @brief Measure depth (meter)
 *
 * @param depth_dev Depth sensor device
 * @param buffer Data buffer (float pointer)
 * @return rt_err_t RT_EOK for success
 */
rt_err_t sensor_depth_measure(sensor_depth_t *sensor_depth_dev, float *buffer)
{
    rt_size_t r_byte;

    r_byte = rt_device_read(sensor_depth_dev->depth_dev, 0, (void*)buffer, sizeof(float));



    return r_byte == sizeof(float) ? RT_EOK : RT_ERROR;
}

/**
 * @brief Initialize depth sensor device
 *
 * @param depth_dev_name Depth device name
 * @return sensor_depth_t* Depth sensor handle
 */
sensor_depth_t *sensor_depth_init(const char* depth_dev_name)
{
    sensor_depth_t *sensor_depth_dev = (sensor_depth_t *)rt_malloc(sizeof(sensor_depth_t));
    RT_ASSERT(sensor_depth_dev != NULL);
    if (sensor_depth_dev == RT_NULL)return RT_NULL;
    sensor_depth_dev->depth_dev = rt_device_find(depth_dev_name);
    if (sensor_depth_dev->depth_dev == RT_NULL) {
        rt_free(sensor_depth_dev);
        return RT_NULL;
    }

    RT_ASSERT(rt_device_open(sensor_depth_dev->depth_dev, RT_DEVICE_OFLAG_RDWR) == RT_EOK);

    sensor_depth_dev->offset = 0.0f; // 默认无偏移

    return sensor_depth_dev;
}
