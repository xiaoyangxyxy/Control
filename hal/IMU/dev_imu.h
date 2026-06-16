//
// Created by PC on 2025/9/11.
//

#ifndef MODULES_IMU_H
#define MODULES_IMU_H

#include <rtdevice.h>
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif
struct imu_device;
/* 操作函数表 */
struct imu_ops
{
    rt_ssize_t (*read)(struct imu_device *imu, rt_off_t pos, void *buffer, rt_size_t size);
    rt_ssize_t (*write)(struct imu_device *imu, rt_off_t pos, const void *buffer, rt_size_t size);
    rt_err_t   (*control)(struct imu_device *imu, int cmd, void *args);
};
typedef struct imu_ops imu_ops_t;
/* IMU 设备结构体 */
struct imu_device
{
    struct rt_device parent;
    struct imu_ops *ops;
    void *user_data;
};
typedef struct imu_device imu_device_t;
typedef struct
{
    uint32_t timestamp_ms;   // 时间戳（毫秒）
    float accel[3];          // 加速度 [ax, ay, az] m/s²
    float gyro[3];           // 陀螺仪 [gx, gy, gz] rad/s
    float temperature;       // 可选：温度 °C
} imu_message_t;
/**
 * @brief 注册IMU设备
 *
 * @param dev imu_device_t 指针
 * @param name 设备名字
 * @return int 0: 成功, 非0: 失败
 */
int imu_device_register(imu_device_t *dev, const char *name);

#ifdef __cplusplus
}
#endif
#endif //MODULES_IMU_H