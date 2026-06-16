/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2025-05-04     PC       the first version
 */
#include "sensor_hub.h"
#include "sensor_imu.h"
#include "dev_imu.h"
#include "pid.h"

struct rt_device_pwm *imu_heater_dev;

static pid_ctrl_t temp_pid;
/**
 * @brief Set gyro rotation matrix
 *
 * @param sensor_imu_dev
 * @param rotation_gyr
 * @param rotation_acc
 * @param imu_dev IMU sensor device
 * @param rotation Gyro rotation matrix (3x3)
 */
void sensor_set_rotation(sensor_imu_t *sensor_imu_dev, const float rotation_gyr[9],const float rotation_acc[9])
{
    sensor_imu_dev->gyr_rotation[0][0] = rotation_gyr[0];
    sensor_imu_dev->gyr_rotation[0][1] = rotation_gyr[1];
    sensor_imu_dev->gyr_rotation[0][2] = rotation_gyr[2];
    sensor_imu_dev->gyr_rotation[1][0] = rotation_gyr[3];
    sensor_imu_dev->gyr_rotation[1][1] = rotation_gyr[4];
    sensor_imu_dev->gyr_rotation[1][2] = rotation_gyr[5];
    sensor_imu_dev->gyr_rotation[2][0] = rotation_gyr[6];
    sensor_imu_dev->gyr_rotation[2][1] = rotation_gyr[7];
    sensor_imu_dev->gyr_rotation[2][2] = rotation_gyr[8];


    sensor_imu_dev->acc_rotation[0][0] = rotation_acc[0];
    sensor_imu_dev->acc_rotation[0][1] = rotation_acc[1];
    sensor_imu_dev->acc_rotation[0][2] = rotation_acc[2];
    sensor_imu_dev->acc_rotation[1][0] = rotation_acc[3];
    sensor_imu_dev->acc_rotation[1][1] = rotation_acc[4];
    sensor_imu_dev->acc_rotation[1][2] = rotation_acc[5];
    sensor_imu_dev->acc_rotation[2][0] = rotation_acc[6];
    sensor_imu_dev->acc_rotation[2][1] = rotation_acc[7];
    sensor_imu_dev->acc_rotation[2][2] = rotation_acc[8];
}

/**
 * @brief 设置陀螺仪和加速度计的零偏
 *
 * @param sensor_imu_dev IMU传感器设备指针
 * @param offset_gry 陀螺仪零偏数组，长度为3
 * @param offset_acc 加速度计零偏数组，长度为3
 */
void sensor_set_offset(sensor_imu_t *sensor_imu_dev, const float offset_gry[3],const float offset_acc[3])
{
    sensor_imu_dev->gyr_offset[0] = offset_gry[0];
    sensor_imu_dev->gyr_offset[1] = offset_gry[1];
    sensor_imu_dev->gyr_offset[2] = offset_gry[2];

    sensor_imu_dev->acc_offset[0] = offset_acc[0];
    sensor_imu_dev->acc_offset[1] = offset_acc[1];
    sensor_imu_dev->acc_offset[2] = offset_acc[2];
}

/**
 * @brief Correct gyro data based on offset and rotation matrix
 *
 * @param imu_dev IMU sensor device
 * @param src Original gyro data
 * @param dst Corrected gyro data
 */
void sensor_correct(sensor_imu_t *sensor_imu_dev,  float src_gyr[3], float dst_gyr[3], float src_acc[3], float dst_acc[3])
{
    float temp1[3];

    temp1[0] = src_gyr[0] - sensor_imu_dev->gyr_offset[0];
    temp1[1] = src_gyr[1] - sensor_imu_dev->gyr_offset[1];
    temp1[2] = src_gyr[2] - sensor_imu_dev->gyr_offset[2];

    dst_gyr[0] = sensor_imu_dev->gyr_rotation[0][0] * temp1[0] + sensor_imu_dev->gyr_rotation[0][1] * temp1[1] + sensor_imu_dev->gyr_rotation[0][2] * temp1[2];
    dst_gyr[1] = sensor_imu_dev->gyr_rotation[1][0] * temp1[0] + sensor_imu_dev->gyr_rotation[1][1] * temp1[1] + sensor_imu_dev->gyr_rotation[1][2] * temp1[2];
    dst_gyr[2] = sensor_imu_dev->gyr_rotation[2][0] * temp1[0] + sensor_imu_dev->gyr_rotation[2][1] * temp1[1] + sensor_imu_dev->gyr_rotation[2][2] * temp1[2];


    float temp2[3];

    temp2[0] =src_acc[0] - sensor_imu_dev->acc_offset[0];
    temp2[1] = src_acc[1] - sensor_imu_dev->acc_offset[1];
    temp2[2] = src_acc[2] - sensor_imu_dev->acc_offset[2];

    dst_acc[0] = sensor_imu_dev->acc_rotation[0][0] * temp2[0] + sensor_imu_dev->acc_rotation[0][1] * temp2[1] + sensor_imu_dev->acc_rotation[0][2] * temp2[2];
    dst_acc[1] = sensor_imu_dev->acc_rotation[1][0] * temp2[0] + sensor_imu_dev->acc_rotation[1][1] * temp2[1] + sensor_imu_dev->acc_rotation[1][2] * temp2[2];
    dst_acc[2] = sensor_imu_dev->acc_rotation[2][0] * temp2[0] + sensor_imu_dev->acc_rotation[2][1] * temp2[1] + sensor_imu_dev->acc_rotation[2][2] * temp2[2];
}

/**
 * @brief 测量 IMU 传感器数据（陀螺仪 + 加速度计），并可选进行温度控制
 *
 * 该函数从 IMU 设备读取一帧完整数据（包含 gyro、accel、temperature），
 * 将陀螺仪和加速度计数据分别拷贝到调用者提供的缓冲区中。
 * 若启用了 IMU_PWM_HEATER_ENABLE 宏，还会根据当前温度与目标温度的偏差，
 * 通过 PID 控制器调节 PWM 加热器占空比，实现 IMU 恒温控制。
 *
 * @param sensor_imu_dev IMU 传感器设备指针（由 sensor_imu_init 初始化）
 * @param buffer_gyr      输出：陀螺仪数据缓冲区，单位 rad/s，长度 3（x, y, z）
 * @param buffer_acc      输出：加速度计数据缓冲区，单位 m/s²，长度 3（x, y, z）
 * @return RT_EOK  读取成功（读取字节数与期望一致）
 * @return RT_ERROR 读取失败（读取字节数不匹配）
 */
rt_err_t sensor_measure(sensor_imu_t *sensor_imu_dev, float buffer_gyr[3], float buffer_acc[3])
{
    rt_size_t r_size;
    float buffer[6];
    imu_message_t message = {0};  /* 清零消息结构体，用于接收 IMU 数据 */

    /* 参数有效性检查：设备指针不能为空 */
    RT_ASSERT(sensor_imu_dev != RT_NULL);

    /* 从 IMU 设备读取一帧数据（包含 gyro、accel、temperature） */
    r_size = rt_device_read(sensor_imu_dev->imu_dev, 0, (void*)&message, sizeof(message));
    // rt_ssize_t read_bytes = rt_device_read(sensor_imu_dev[0]->imu_dev, 0, &message, sizeof(message));

    /* 将读取到的陀螺仪数据拷贝到输出缓冲区 */
    buffer_gyr[0] = message.gyro[0];
    buffer_gyr[1] = message.gyro[1];
    buffer_gyr[2] = message.gyro[2];

    /* 将读取到的加速度计数据拷贝到输出缓冲区 */
    buffer_acc[0] = message.accel[0];
    buffer_acc[1] = message.accel[1];
    buffer_acc[2] = message.accel[2];

#ifdef IMU_PWM_HEATER_ENABLE
    /* 恒温控制：PID 计算 PWM 占空比，加热 IMU 至目标温度 */
    pid_calculate(&temp_pid, IMU_TARGET_TEMPERATURE, message.temperature, 1);
    rt_pwm_set_pulse(imu_heater_dev, 1, (uint32_t)(temp_pid.output));
#endif

    /* 校验读取字节数：与 message 结构体大小一致则成功，否则返回错误 */
    return r_size == sizeof(message) ? RT_EOK : RT_ERROR;
}

/**
 * @brief Set accel rotation matrix
 *
 * @param imu_dev IMU sensor device
 * @param rotation Accel rotation matrix (3x3)
 */
// void sensor_acc_set_rotation(sensor_imu_t imu_dev, const float rotation[9])
// {
//     imu_dev->acc_rotation[0][0] = rotation[0];
//     imu_dev->acc_rotation[0][1] = rotation[1];
//     imu_dev->acc_rotation[0][2] = rotation[2];
//     imu_dev->acc_rotation[1][0] = rotation[3];
//     imu_dev->acc_rotation[1][1] = rotation[4];
//     imu_dev->acc_rotation[1][2] = rotation[5];
//     imu_dev->acc_rotation[2][0] = rotation[6];
//     imu_dev->acc_rotation[2][1] = rotation[7];
//     imu_dev->acc_rotation[2][2] = rotation[8];
// }

/**
 * @brief Set accel offset
 *
 * @param imu_dev IMU sensor device
 * @param offset Accel offset
 */
// void sensor_acc_set_offset(sensor_imu_t imu_dev, const float offset[3])
// {
//     imu_dev->acc_offset[0] = offset[0];
//     imu_dev->acc_offset[1] = offset[1];
//     imu_dev->acc_offset[2] = offset[2];
// }

/**
 * @brief Correct accel data based on offset and rotation matrix
 *
 * @param imu_dev IMU sensor device
 * @param src Original accel data
 * @param dst Corrected accel data
 */
// void sensor_acc_correct(sensor_imu_t imu_dev, const float src[3], float dst[3])
// {
//     float temp[3];
//
//     temp[0] = src[0] - imu_dev->acc_offset[0];
//     temp[1] = src[1] - imu_dev->acc_offset[1];
//     temp[2] = src[2] - imu_dev->acc_offset[2];
//
//     dst[0] = imu_dev->acc_rotation[0][0] * temp[0] + imu_dev->acc_rotation[0][1] * temp[1] + imu_dev->acc_rotation[0][2] * temp[2];
//     dst[1] = imu_dev->acc_rotation[1][0] * temp[0] + imu_dev->acc_rotation[1][1] * temp[1] + imu_dev->acc_rotation[1][2] * temp[2];
//     dst[2] = imu_dev->acc_rotation[2][0] * temp[0] + imu_dev->acc_rotation[2][1] * temp[1] + imu_dev->acc_rotation[2][2] * temp[2];
// }

/**
 * @brief Measure scaled accel data (m/s2)
 *
 * @param imu_dev IMU sensor device
 * @param buffer Data buffer
 * @return fmt_err_t FMT_EOK for success
 */
// fmt_err_t sensor_acc_measure(sensor_imu_t imu_dev, float buffer[3])
// {
//     rt_size_t r_size;
//
//     RT_ASSERT(imu_dev != NULL);
//
//     r_size = rt_device_read(imu_dev->acc_dev, 0, (void*)buffer, 12);
//
//     return r_size == 12 ? FMT_EOK : FMT_ERROR;
// }

/**
 * @brief Initialize imu sensor device
 *
 * @param gyr_dev_name Gyroscope device name
 * @param acc_dev_name Accelerometer device name
 * @return sensor_imu_t IMU sensor device
 */
sensor_imu_t * sensor_imu_init(const char* imu_dev_name, const char* pwm_dev_name)
{
    sensor_imu_t *sensor_imu_dev = (sensor_imu_t *)rt_malloc(sizeof(struct sensor_imu));
    RT_ASSERT(sensor_imu_dev != NULL);

    // 查找 IMU 设备
    sensor_imu_dev->imu_dev = rt_device_find(imu_dev_name);
    RT_ASSERT(sensor_imu_dev->imu_dev != NULL);

    // 打开 IMU 设备
    RT_ASSERT(rt_device_open(sensor_imu_dev->imu_dev, RT_DEVICE_OFLAG_RDWR) == RT_EOK);

    //温控
#ifdef IMU_PWM_HEATER_ENABLE
    imu_heater_dev = (struct rt_device_pwm *)rt_device_find(pwm_dev_name);
    pid_init(&temp_pid,IMU_PID_KP*100,IMU_PID_KI*100,IMU_PID_KD,0,500000);
    rt_pwm_set_period(imu_heater_dev,1,500000);
    rt_pwm_enable(imu_heater_dev,1);
#endif
    // 返回初始化后的 IMU 设备结构
    return sensor_imu_dev;
}
