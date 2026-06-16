/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2025-05-04     PC       the first version
 */
#ifndef MODULE_SENSOR_SENSOR_HUB_H_
#define MODULE_SENSOR_SENSOR_HUB_H_

#include <rtthread.h>
#include <rtdevice.h>
#ifdef __cplusplus
extern "C" {
#endif

#define RAW_TEMPERATURE_POS 0
#define RAW_PRESSURE_POS    1
#define COLLECT_DATA_POS    2
#define GYR_RAW_POS         0
#define GYR_SCALE_POS       1
#define ACC_RAW_POS         2
#define ACC_SCALE_POS       3
#define MAG_RAW_POS         4
#define MAG_SCLAE_POS       5

//common cmd
#define SENSOR_GET_DEVICE_ID 0x00
//acc,mag cmd
#define SENSOR_SET_ACC_RANGE      0x01
#define SENSOR_SET_ACC_SAMPLERATE 0x02
#define SENSOR_SET_MAG_RANGE      0x03
#define SENSOR_SET_MAG_SAMPLERATE 0x04
//gyr cmd
#define SENSOR_SET_GYR_RANGE 0x20
//baro cmd
#define SENSOR_CONVERSION  0x30
#define SENSOR_IS_CONV_FIN 0x31

#define MAX_IMU_DEV_NUM 2
#define MAX_MAG_DEV_NUM 2
#define MAX_DEPTH_DEV_NUM 2
#define MAX_SONAR_DEV_NUM 2




typedef struct sensor_imu {
    rt_device_t imu_dev;
    float gyr_rotation[3][3];
    float gyr_offset[3];
    float acc_rotation[3][3];
    float acc_offset[3];
}sensor_imu_t;



typedef struct sensor_mag {
    rt_device_t mag_dev;
    float rotation[3][3];
    float offset[3];
}sensor_mag_t;


typedef struct sensor_depth{
    rt_device_t depth_dev;
    float offset;   /* 深度偏移（零点校准用） */
    float scale;    /* 压力转深度的比例系数 */
} sensor_depth_t;

/* 声纳传感器结构体 */
typedef struct sensor_sonar
{
    rt_device_t sonar_dev;   /* HAL 层注册的 sonar 设备 */
    float offset;            /* 测距偏移（零点校准用，单位：米） */
    float scale;             /* 单位转换系数（可选，例如 mm -> m） */
} sensor_sonar_t;

typedef struct {
    uint32_t timestamp_ms;
    float gyr_B_radDs[3];
    float acc_B_mDs2[3];
} imu_data_t;

typedef struct {
    uint32_t timestamp_ms;
    float mag_B_gauss[3];
} mag_data_t;

typedef struct {
    uint32_t timestamp_ms;  /* 时间戳 */
    float depth_m;          /* 深度，单位：米 */
    float temperature_c;    /* 温度（可选，看深度计是否支持） */
} depth_data_t;

typedef struct {
    uint32_t timestamp_ms;   /* 时间戳 */
    uint8_t  id;             /* 测深仪机号 */
    float    data[6];        /* 声纳测量数据：
                               data[0] = 最近目标距离
                               data[1] = 最近目标强度
                               data[2] = 最强目标距离
                               data[3] = 最强目标强度
                               data[4] = 最远目标距离
                               data[5] = 最远目标强度
                            */
} sonar_data_t;


extern sensor_imu_t    *sensor_imu_dev[MAX_IMU_DEV_NUM];
extern sensor_mag_t    *sensor_mag_dev[MAX_MAG_DEV_NUM];
extern sensor_depth_t    *sensor_depth_dev[MAX_DEPTH_DEV_NUM];
extern sensor_sonar_t *sensor_sonar_dev[MAX_SONAR_DEV_NUM];



void sensor_collect(void);
// void icm42688p(float gyro[3], float accel[3], float *temperate);
uint8_t icm42688_init(void);
uint8_t  ist8310(void);
//fmt_err_t advertise_sensor_imu(uint8_t id);
//fmt_err_t advertise_sensor_mag(uint8_t id);
//fmt_err_t advertise_sensor_baro(uint8_t id);
//fmt_err_t advertise_sensor_airspeed(uint8_t id);
//fmt_err_t advertise_sensor_gps(uint8_t id);
//fmt_err_t advertise_sensor_optflow(uint8_t id);
//fmt_err_t advertise_sensor_rangefinder(uint8_t id);
//fmt_err_t register_sensor_imu(const char* gyr_dev_name, const char* acc_dev_name, uint8_t id);
//fmt_err_t register_sensor_mag(const char* dev_name, uint8_t id);
//fmt_err_t register_sensor_barometer(const char* dev_name);
//fmt_err_t register_sensor_airspeed(const char* dev_name);
//fmt_err_t register_sensor_gps(const char* dev_name);

#ifdef __cplusplus
}
#endif

#endif /* MODULE_SENSOR_SENSOR_HUB_H_ */
