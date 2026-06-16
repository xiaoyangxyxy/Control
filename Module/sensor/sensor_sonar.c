//
// Created by PC on 2025/11/2.
//
#include "sensor_sonar.h"

/**
 * @brief 设置声纳测距偏移
 *
 * @param sensor_sonar_dev 声纳传感器设备
 * @param offset 偏移量（单位：米）
 */
void sensor_sonar_set_offset(sensor_sonar_t *sensor_sonar_dev, float offset)
{
    sensor_sonar_dev->offset = offset;
}

/**
 * @brief 对测距数据进行偏移修正
 *
 * @param sensor_sonar_dev 声纳传感器设备
 * @param src 原始测距数据
 * @param dst 修正后的测距数据
 */
void sensor_sonar_correct(sensor_sonar_t *sensor_sonar_dev, float src, float *dst)
{
    *dst = src - sensor_sonar_dev->offset;
}

/**
 * @brief 进行一次声纳测距（单位：米）
 *
 * @param sensor_sonar_dev 声纳传感器设备
 * @param buffer 存放测距结果（float 指针）
 * @return rt_err_t RT_EOK 表示成功
 */
rt_err_t sensor_sonar_measure(sensor_sonar_t *sensor_sonar_dev, float *buffer)
{
    rt_size_t r_byte;

    if (!sensor_sonar_dev || !buffer) return RT_ERROR;

    /* 从 HAL 层读取测距结果，长度为 6 个 float */
    r_byte = rt_device_read(sensor_sonar_dev->sonar_dev, 0, (void*)buffer, sizeof(float) * 6);

    return (r_byte == sizeof(float) * 6) ? RT_EOK : RT_ERROR;
}

/**
 * @brief 初始化声纳传感器接口
 *
 * @param sonar_dev_name HAL 注册的 sonar 设备名（例如 "sonar0"）
 * @return sensor_sonar_t* 声纳传感器句柄
 */
sensor_sonar_t *sensor_sonar_init(const char *sonar_dev_name)
{
    sensor_sonar_t *sensor_sonar_dev = (sensor_sonar_t *)rt_malloc(sizeof(sensor_sonar_t));
    RT_ASSERT(sensor_sonar_dev != RT_NULL);
    if (sensor_sonar_dev == RT_NULL)
        return RT_NULL;

    sensor_sonar_dev->sonar_dev = rt_device_find(sonar_dev_name);
    if (sensor_sonar_dev->sonar_dev == RT_NULL)
    {
        rt_free(sensor_sonar_dev);
        return RT_NULL;
    }

    /* 打开声纳设备 */
    RT_ASSERT(rt_device_open(sensor_sonar_dev->sonar_dev, RT_DEVICE_OFLAG_RDWR) == RT_EOK);

    /* 默认偏移为 0 */
    sensor_sonar_dev->offset = 0.0f;

    rt_kprintf("[Sonar Sensor] init success: %s\n", sonar_dev_name);

    return sensor_sonar_dev;
}