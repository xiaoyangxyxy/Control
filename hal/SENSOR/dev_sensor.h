//
// Created by PC on 2025/11/21.
//

#ifndef RTTHREAD_SENSOR_H
#define RTTHREAD_SENSOR_H


#include <rtdevice.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 可选：传感器类型定义，仅用于调试/标识，不用于数据分发 */
enum sensor_type
{
    SENSOR_TYPE_UNKNOWN = 0,
    SENSOR_TYPE_TEMP_HUMIDITY,   /* 温湿度传感器 */
    SENSOR_TYPE_VOLT_CURR,       /* 电压/电流传感器 */
};

typedef enum sensor_type sensor_type_t;

/* 每一类传感器单独的数据结构，供底层驱动和上层直接使用 */
struct sensor_temp_humi_data
{
    float temperature; /* 摄氏度 */
    float humidity;    /* 百分比（0-100） */
};

typedef struct sensor_temp_humi_data sensor_temp_humi_data_t;

struct sensor_volt_curr_data
{
    float voltage; /* 单位：伏 */
    float current; /* 单位：安 */
    float power;   /* 单位：瓦 */
};

typedef struct sensor_volt_curr_data sensor_volt_curr_data_t;

struct sensor_device
{
    struct rt_device parent;
    const struct sensor_ops *ops;
    void *user_data;
    /* 可选：设备类型，仅用于识别/调试，不强制在上层做类型分发 */
    sensor_type_t type;
};

typedef struct sensor_device * sensor_device_t;

/* 可选的通用 control 命令（你目前主要通过 read，不强制使用） */
#define SENSOR_CMD_GET_TYPE    0x01  /* args: int * (output sensor_type_t) */

/* 设备操作集：read 为主数据接口，control 为可选扩展 */
struct sensor_ops
{
    rt_size_t (*read)(sensor_device_t dev, rt_off_t pos, void *buffer, rt_size_t size);
    rt_err_t  (*control)(sensor_device_t dev, int cmd, void *args);
};

/* 注册设备 */
rt_err_t hal_sensor_register(struct sensor_device *dev,
                            const char *name,
                            const struct sensor_ops *ops,
                            void *user_data);

#ifdef __cplusplus
}
#endif
#endif //RTTHREAD_SENSOR_H