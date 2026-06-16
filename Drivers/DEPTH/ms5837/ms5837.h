//
// Created by PC on 2025/10/1.
//

#ifndef RTTHREAD_MS583_H
#define RTTHREAD_MS583_H
#ifdef __cplusplus
extern "C" {
#endif

#include <rtthread.h>
#include <rtdevice.h>
#include "dev_depth.h"

/* MS5837 device structure */
typedef struct
{
    depth_dev_t depth_dev;                   /* RT-Thread depth device */
    struct rt_i2c_bus_device *i2c;           /* I2C 总线设备 */
    rt_uint8_t slave_addr;                   /* I2C 地址 */
    uint16_t C1, C2, C3, C4, C5, C6; // PROM coefficients
    float offset_pressure;                    /* 空气零点压力 */
    float last_depth;                         /* 用于简单滤波 */
} ms5837_device_t;

/* 初始化 MS5837 设备
 *
 * bus_name: I2C 总线名称
 * addr: I2C 从设备地址
 * sensor_name: 在 RT-Thread 中注册的设备名
 */
rt_err_t ms5837_init(const char *bus_name, rt_uint8_t addr, const char *sensor_name);

#ifdef __cplusplus
}
#endif
#endif //RTTHREAD_MS583_H