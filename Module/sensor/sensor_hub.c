/*
#include <ICM42688P_ART.h>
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
#include "light_matrix.h"
#include "fast_math_functions.h"
#include "butter.h"
#include "rtdef.h"
#include <arm_math.h>  //
#include "uMCN.h"
#include "rotation.h"
#include "sensor_mag.h"
#include "ist8310.h"
#include "systime.h"
#include "param.h"
#include "dev_imu.h"
#include "sensor_depth.h"
#include "sensor_sonar.h"

MCN_DEFINE(sensor_imu0_raw, sizeof(imu_data_t));
MCN_DEFINE(sensor_imu0, sizeof(imu_data_t));

MCN_DEFINE(sensor_imu1_0, sizeof(imu_data_t));
MCN_DEFINE(sensor_imu1, sizeof(imu_data_t));

MCN_DEFINE(sensor_mag0_raw, sizeof(mag_data_t));
MCN_DEFINE(sensor_mag0, sizeof(mag_data_t));

MCN_DEFINE(sensor_mag1_0, sizeof(mag_data_t));
MCN_DEFINE(sensor_mag1, sizeof(mag_data_t));

MCN_DEFINE(sensor_depth0, sizeof(depth_data_t));
MCN_DEFINE(sensor_sonar0, sizeof(sonar_data_t));

#define MAX_IMU_DEV_NUM 2
#define MAX_MAG_DEV_NUM 2

sensor_imu_t      *sensor_imu_dev[MAX_IMU_DEV_NUM] = { NULL };
sensor_mag_t      *sensor_mag_dev[MAX_MAG_DEV_NUM] = { NULL };
sensor_depth_t    *sensor_depth_dev[MAX_DEPTH_DEV_NUM]= { NULL };
sensor_sonar_t *sensor_sonar_dev[MAX_SONAR_DEV_NUM] = {NULL};

static Butter3* butter3_gyr[MAX_IMU_DEV_NUM][3];
static Butter3* butter3_acc[MAX_IMU_DEV_NUM][3];


DEFINE_TIMETAG(imu_interval, 1);
DEFINE_TIMETAG(mag_interval, 10);
DEFINE_TIMETAG(depth_interval, 10);
DEFINE_TIMETAG(sonar_interval, 500);


static int echo_sensor_imu(void* param)
{
    rt_err_t  err;
    imu_data_t imu_report;

    err = mcn_copy_from_hub((McnHub*)param, &imu_report);

    if (err != RT_EOK) {
        return -1;
    }

    rt_kprintf("gyr:%f %f %f acc:%f %f %f\n",
                   imu_report.gyr_B_radDs[0],
                   imu_report.gyr_B_radDs[1],
                   imu_report.gyr_B_radDs[2],
                   imu_report.acc_B_mDs2[0],
                   imu_report.acc_B_mDs2[1],
                   imu_report.acc_B_mDs2[2]);

    return 0;
}

static int echo_sensor_depth(void* param)
{
    rt_err_t  err;
    depth_data_t depth_report;

    err = mcn_copy_from_hub((McnHub*)param, &depth_report);

    if (err != RT_EOK) {
        return -1;
    }

    // rt_kprintf("gyr:%f %f %f acc:%f %f %f\n",
    //                imu_report.gyr_B_radDs[0],
    //                imu_report.gyr_B_radDs[1],
    //                imu_report.gyr_B_radDs[2],
    //                imu_report.acc_B_mDs2[0],
    //                imu_report.acc_B_mDs2[1],
    //                imu_report.acc_B_mDs2[2]);

    return 0;
}

static int echo_sensor_mag(void* param)
{
    rt_err_t  err;
    mag_data_t mag_report;

    err = mcn_copy_from_hub((McnHub*)param, &mag_report);

    if (err != RT_EOK) {
        return -1;
    }

//    console_printf("mag:%f %f %f\n",
//                   mag_report.mag_B_gauss[0],
//                   mag_report.mag_B_gauss[1],
//                   mag_report.mag_B_gauss[2]);

    return 0;
}

static void dcm_from_euler(const float rpy[3], float dcm[9])
{
    float cosPhi = arm_cos_f32(rpy[0]);
    float sinPhi = arm_sin_f32(rpy[0]);
    float cosThe = arm_cos_f32(rpy[1]);
    float sinThe = arm_sin_f32(rpy[1]);
    float cosPsi = arm_cos_f32(rpy[2]);
    float sinPsi = arm_sin_f32(rpy[2]);

    dcm[0] = cosThe * cosPsi;
    dcm[1] = -cosPhi * sinPsi + sinPhi * sinThe * cosPsi;
    dcm[2] = sinPhi * sinPsi + cosPhi * sinThe * cosPsi;

    dcm[3] = cosThe * sinPsi;
    dcm[4] = cosPhi * cosPsi + sinPhi * sinThe * sinPsi;
    dcm[5] = -sinPhi * cosPsi + cosPhi * sinThe * sinPsi;

    dcm[6] = -sinThe;
    dcm[7] = sinPhi * cosThe;
    dcm[8] = cosPhi * cosThe;
}

static void imu_rotation_init(uint8_t id)
{
    Mat   level_rot;
    Mat   gyr_rot;
    Mat   acc_rot, acc_scale;
    float val_level_rot[9];
    float level_rpy[3];
    param_get_float("CALIB","LEVEL_XOFF", &level_rpy[0]);
    param_get_float("CALIB","LEVEL_YOFF", &level_rpy[1]);
    param_get_float("CALIB","LEVEL_ZOFF", &level_rpy[2]);

//    PARAM_GET_FLOAT(CALIB, LEVEL_XOFF, &level_rpy[0]);
//    PARAM_GET_FLOAT(CALIB, LEVEL_YOFF, &level_rpy[1]);
//    PARAM_GET_FLOAT(CALIB, LEVEL_ZOFF, &level_rpy[2]);

    /* Create Matrix */
    MatCreate(&gyr_rot, 3, 3);
    MatCreate(&acc_scale, 3, 3);
    MatCreate(&level_rot, 3, 3);
    MatCreate(&acc_rot, 3, 3);

    /* Get level calibration dcm */
    dcm_from_euler(level_rpy, val_level_rot);

    /* Init matrix value */
    MatSetVal(&level_rot, val_level_rot);
    MatSetVal(&gyr_rot, val_level_rot);

    if (id == 0) {
        float val_acc0_scale[9];
        param_get_float("CALIB","ACC0_XXSCALE", &val_acc0_scale[0]);
        param_get_float("CALIB","ACC0_XYSCALE", &val_acc0_scale[1]);
        param_get_float("CALIB","ACC0_XZSCALE", &val_acc0_scale[2]);
        param_get_float("CALIB","ACC0_XYSCALE", &val_acc0_scale[3]);
        param_get_float("CALIB","ACC0_YYSCALE", &val_acc0_scale[4]);
        param_get_float("CALIB","ACC0_YZSCALE", &val_acc0_scale[5]);
        param_get_float("CALIB","ACC0_XZSCALE", &val_acc0_scale[6]);
        param_get_float("CALIB","ACC0_YZSCALE", &val_acc0_scale[7]);
        param_get_float("CALIB","ACC0_ZZSCALE", &val_acc0_scale[8]);
//        PARAM_GET_FLOAT(CALIB, ACC0_XXSCALE, &val_acc0_scale[0]);
//        PARAM_GET_FLOAT(CALIB, ACC0_XYSCALE, &val_acc0_scale[1]);
//        PARAM_GET_FLOAT(CALIB, ACC0_XZSCALE, &val_acc0_scale[2]);
//        PARAM_GET_FLOAT(CALIB, ACC0_XYSCALE, &val_acc0_scale[3]);
//        PARAM_GET_FLOAT(CALIB, ACC0_YYSCALE, &val_acc0_scale[4]);
//        PARAM_GET_FLOAT(CALIB, ACC0_YZSCALE, &val_acc0_scale[5]);
//        PARAM_GET_FLOAT(CALIB, ACC0_XZSCALE, &val_acc0_scale[6]);
//        PARAM_GET_FLOAT(CALIB, ACC0_YZSCALE, &val_acc0_scale[7]);
//        PARAM_GET_FLOAT(CALIB, ACC0_ZZSCALE, &val_acc0_scale[8]);
        /* calculate rotation matrix */
        MatSetVal(&acc_scale, val_acc0_scale);
        MatMul(&level_rot, &acc_scale, &acc_rot);
        /* set rotation */
        sensor_set_rotation(sensor_imu_dev[id], gyr_rot.buffer, acc_rot.buffer);
    }
//        else if (id == 1) {
//        float val_acc1_scale[] = {
//                PARAM_GET_FLOAT(CALIB, ACC1_XXSCALE), PARAM_GET_FLOAT(CALIB, ACC1_XYSCALE), PARAM_GET_FLOAT(CALIB, ACC1_XZSCALE), PARAM_GET_FLOAT(CALIB, ACC1_XYSCALE), PARAM_GET_FLOAT(CALIB, ACC1_YYSCALE), PARAM_GET_FLOAT(CALIB, ACC1_YZSCALE), PARAM_GET_FLOAT(CALIB, ACC1_XZSCALE), PARAM_GET_FLOAT(CALIB, ACC1_YZSCALE), PARAM_GET_FLOAT(CALIB, ACC1_ZZSCALE)
//        };
//        /* calculate rotation matrix */
//        MatSetVal(&acc_scale, val_acc1_scale);
//        MatMul(&level_rot, &acc_scale, &acc_rot);
//        /* set rotation */
//        sensor_gyr_set_rotation(imu_dev[id], gyr_rot.buffer);
//        sensor_acc_set_rotation(imu_dev[id], acc_rot.buffer);
//    }
        else {
        RT_ASSERT(false);
    }

    /* Delete matrix */
    MatDelete(&gyr_rot);
    MatDelete(&acc_rot);
    MatDelete(&acc_scale);
    MatDelete(&level_rot);
}
static void mag_rotation_init(uint8_t id)
{
    Mat   level_rot;
    Mat   mag_rot, mag_scale;
    float val_level_rot[9];
    float level_rpy[3];

    param_get_float("CALIB","LEVEL_XOFF", &level_rpy[0]);
    param_get_float("CALIB","LEVEL_YOFF", &level_rpy[1]);
    param_get_float("CALIB","LEVEL_ZOFF", &level_rpy[2]);

//    PARAM_GET_FLOAT(CALIB, LEVEL_XOFF, &level_rpy[0]);
//    PARAM_GET_FLOAT(CALIB, LEVEL_YOFF, &level_rpy[1]);
//    PARAM_GET_FLOAT(CALIB, LEVEL_ZOFF, &level_rpy[2]);

    /* Create Matrix */
    MatCreate(&mag_scale, 3, 3);
    MatCreate(&level_rot, 3, 3);
    MatCreate(&mag_rot, 3, 3);

    /* Get level calibration dcm */
    dcm_from_euler(level_rpy, val_level_rot);

    /* Init matrix value */
    MatSetVal(&level_rot, val_level_rot);

    if (id == 0) {
        float val_mag0_scale[9];

        param_get_float("CALIB","MAG0_XXSCALE", &val_mag0_scale[0]);
        param_get_float("CALIB","MAG0_XYSCALE", &val_mag0_scale[1]);
        param_get_float("CALIB","MAG0_XZSCALE", &val_mag0_scale[2]);
        param_get_float("CALIB","MAG0_XYSCALE", &val_mag0_scale[3]);
        param_get_float("CALIB","MAG0_YYSCALE", &val_mag0_scale[4]);
        param_get_float("CALIB","MAG0_YZSCALE", &val_mag0_scale[5]);
        param_get_float("CALIB","MAG0_XZSCALE", &val_mag0_scale[6]);
        param_get_float("CALIB","MAG0_YZSCALE", &val_mag0_scale[7]);
        param_get_float("CALIB","MAG0_ZZSCALE", &val_mag0_scale[8]);

//        PARAM_GET_FLOAT(CALIB, MAG0_XXSCALE, &val_mag0_scale[0]);
//        PARAM_GET_FLOAT(CALIB, MAG0_XYSCALE, &val_mag0_scale[1]);
//        PARAM_GET_FLOAT(CALIB, MAG0_XZSCALE, &val_mag0_scale[2]);
//        PARAM_GET_FLOAT(CALIB, MAG0_XYSCALE, &val_mag0_scale[3]);
//        PARAM_GET_FLOAT(CALIB, MAG0_YYSCALE, &val_mag0_scale[4]);
//        PARAM_GET_FLOAT(CALIB, MAG0_YZSCALE, &val_mag0_scale[5]);
//        PARAM_GET_FLOAT(CALIB, MAG0_XZSCALE, &val_mag0_scale[6]);
//        PARAM_GET_FLOAT(CALIB, MAG0_YZSCALE, &val_mag0_scale[7]);
//        PARAM_GET_FLOAT(CALIB, MAG0_ZZSCALE, &val_mag0_scale[8]);

        /* Calculate rotation matrix */
        MatSetVal(&mag_scale, val_mag0_scale);
        MatMul(&level_rot, &mag_scale, &mag_rot);
        /* Set rotation */
        sensor_mag_set_rotation(sensor_mag_dev[id], mag_rot.buffer);
    }
//    else if (id == 1) {
//        float val_mag1_scale[] = {
//            PARAM_GET_FLOAT(CALIB, MAG1_XXSCALE), PARAM_GET_FLOAT(CALIB, MAG1_XYSCALE), PARAM_GET_FLOAT(CALIB, MAG1_XZSCALE), PARAM_GET_FLOAT(CALIB, MAG1_XYSCALE), PARAM_GET_FLOAT(CALIB, MAG1_YYSCALE), PARAM_GET_FLOAT(CALIB, MAG1_YZSCALE), PARAM_GET_FLOAT(CALIB, MAG1_XZSCALE), PARAM_GET_FLOAT(CALIB, MAG1_YZSCALE), PARAM_GET_FLOAT(CALIB, MAG1_ZZSCALE)
//        };
//        /* Calculate rotation matrix */
//        MatSetVal(&mag_scale, val_mag1_scale);
//        MatMul(&level_rot, &mag_scale, &mag_rot);
//        /* Set rotation */
//        sensor_mag_set_rotation(mag_dev[id], mag_rot.buffer);
//    }
    else {
        RT_ASSERT(false);
    }

    /* Delete matrix */
    MatDelete(&mag_rot);
    MatDelete(&mag_scale);
    MatDelete(&level_rot);
}

static void imu_offset_init(uint8_t id)
{
    if (id == 0) {
        float gyr0_offset[3];
        param_get_float("CALIB","MAG0_XOFF", &gyr0_offset[0]);
        param_get_float("CALIB","GYRO0_YOFF", &gyr0_offset[1]);
        param_get_float("CALIB","GYRO0_ZOFF", &gyr0_offset[2]);

//        PARAM_GET_FLOAT(CALIB, GYRO0_XOFF, &gyr0_offset[0]);
//        PARAM_GET_FLOAT(CALIB, GYRO0_YOFF, &gyr0_offset[1]);
//        PARAM_GET_FLOAT(CALIB, GYRO0_ZOFF, &gyr0_offset[2]);

        float acc0_offset[3];
        param_get_float("CALIB","ACC0_XOFF", &acc0_offset[0]);
        param_get_float("CALIB","ACC0_YOFF", &acc0_offset[1]);
        param_get_float("CALIB","ACC0_ZOFF", &acc0_offset[2]);

//        PARAM_GET_FLOAT(CALIB, ACC0_XOFF, &acc0_offset[0]);
//        PARAM_GET_FLOAT(CALIB,  ACC0_YOFF, &acc0_offset[1]);
//        PARAM_GET_FLOAT(CALIB, ACC0_ZOFF, &acc0_offset[2]);

        /* Set offset */
        sensor_set_offset(sensor_imu_dev[id], gyr0_offset,acc0_offset);
    }
//    else if (id == 1) {
//        float gyr1_offset[] = {
//                0.015f, -0.018f, 0.003f
//        };
//        float acc1_offset[] = {
//                0.03f, -0.05f, 0.08f
//        };
//        /* Set offset */
//        sensor_gyr_set_offset(imu_dev[id], gyr1_offset);
//        sensor_acc_set_offset(imu_dev[id], acc1_offset);
//    }
    else {
        RT_ASSERT(false);
    }
}

static void mag_offset_init(uint8_t id)
{
    if (id == 0) {
        float mag0_offset[3];

        param_get_float("CALIB","MAG0_XOFF", &mag0_offset[0]);
        param_get_float("CALIB","MAG0_YOFF", &mag0_offset[1]);
        param_get_float("CALIB","MAG0_ZOFF", &mag0_offset[2]);

//        PARAM_GET_FLOAT(CALIB, MAG0_XOFF, &mag0_offset[0]);
//        PARAM_GET_FLOAT(CALIB, MAG0_YOFF, &mag0_offset[1]);
//        PARAM_GET_FLOAT(CALIB, MAG0_ZOFF, &mag0_offset[2]);

        /* Set offset */
        sensor_mag_set_offset(sensor_mag_dev[id], mag0_offset);
    }
//    else if (id == 1) {
//        float mag1_offset[] = {
//            PARAM_GET_FLOAT(CALIB, MAG1_XOFF), PARAM_GET_FLOAT(CALIB, MAG1_YOFF), PARAM_GET_FLOAT(CALIB, MAG1_ZOFF)
//        };
//        /* Set offset */
//        sensor_mag_set_offset(mag_dev[id], mag1_offset);
//    }
    else {
        RT_ASSERT(false);
    }
}

static void imu_filter_init(uint8_t id)
{
    RT_ASSERT(id < MAX_IMU_DEV_NUM);

    /* 30Hz cut-off frequency, 1000Hz sampling frequency */
    float B30[4] = { 0.00069934964990098214, 0.0020980489497029464, 0.0020980489497029464, 0.00069934964990098214 };
    float A30[4] = { 1.0, -2.6235518066052381, 2.31468258108911, -0.685535977284664 };

    // /* 25Hz cut-off frequency, 1000Hz sampling frequency */
    // float B25[4] = { 0.00041654613907576854, 0.0012496384172273056, 0.0012496384172273056, 0.00041654613907576854 };
    // float A25[4] = { 1.0, -2.6861573965481433, 2.4196551109664726, -0.730165345305723 };

    // /* 20Hz cut-off frequency, 1000Hz sampling frequency */
    // float B20[4] = { 0.0002196062112253816, 0.00065881863367614479, 0.00065881863367614479, 0.0002196062112253816 };
    // float A20[4] = { 1.0, -2.7488358092146759, 2.5282312191425591, -0.7776385602380802 };

    butter3_gyr[id][0] = butter3_filter_create(B30, A30);
    butter3_gyr[id][1] = butter3_filter_create(B30, A30);
    butter3_gyr[id][2] = butter3_filter_create(B30, A30);
    RT_ASSERT(butter3_gyr[id][0] != NULL);
    RT_ASSERT(butter3_gyr[id][1] != NULL);
    RT_ASSERT(butter3_gyr[id][2] != NULL);

    butter3_acc[id][0] = butter3_filter_create(B30, A30);
    butter3_acc[id][1] = butter3_filter_create(B30, A30);
    butter3_acc[id][2] = butter3_filter_create(B30, A30);
    RT_ASSERT(butter3_acc[id][0] != NULL);
    RT_ASSERT(butter3_acc[id][1] != NULL);
    RT_ASSERT(butter3_acc[id][2] != NULL);
}

static void mag_filter_init(uint8_t id)
{
    /* do nothing */
}

rt_err_t advertise_sensor_imu(uint8_t id)
{
    switch (id) {
    case 0:
        mcn_advertise(MCN_HUB(sensor_imu0_raw), echo_sensor_imu);
        mcn_advertise(MCN_HUB(sensor_imu0), echo_sensor_imu);
//        FMT_TRY(mcn_advertise(MCN_HUB(sensor_imu0_raw), echo_sensor_imu));
//        FMT_TRY(mcn_advertise(MCN_HUB(sensor_imu0), echo_sensor_imu));
        break;
    default:
        return RT_EINVAL;
    }

    return RT_EOK;
}

/**
 * @brief Advertise sensor mag topic
 *
 * @param id sensor id
 * @return fmt_err_t FMT_EOK for success
 */
rt_err_t advertise_sensor_mag(uint8_t id)
{
    switch (id) {
    case 0:
        mcn_advertise(MCN_HUB(sensor_mag0_raw), echo_sensor_mag);
        mcn_advertise(MCN_HUB(sensor_mag0), echo_sensor_mag);
//        FMT_TRY(mcn_advertise(MCN_HUB(sensor_mag0_raw), echo_sensor_mag));
//        FMT_TRY(mcn_advertise(MCN_HUB(sensor_mag0), echo_sensor_mag));
        break;
    default:
        return RT_EINVAL;
    }

    return RT_EOK;
}

rt_err_t advertise_sensor_depth(uint8_t id)
{
    switch (id) {
    case 0:
        mcn_advertise(MCN_HUB(sensor_depth0), echo_sensor_depth);
        mcn_advertise(MCN_HUB(sensor_sonar0), NULL);
        //        FMT_TRY(mcn_advertise(MCN_HUB(sensor_mag0_raw), echo_sensor_mag));
        //        FMT_TRY(mcn_advertise(MCN_HUB(sensor_mag0), echo_sensor_mag));
        break;
    default:
        return RT_EINVAL;
    }

    return RT_EOK;
}

/**
 * @brief Register imu sensor
 *
 * @param imu_dev_name Gyroscope device name
 * @param acc_dev_name Accelerometer device name
 * @param id Sensor id to be registered, start from 0
 * @return fmt_err_t FMT_EOK for success
 */
rt_err_t register_sensor_imu(const char* imu_dev_name, uint8_t id,const char* pwm_dev_name)
{
    RT_ASSERT(id < MAX_IMU_DEV_NUM);

    advertise_sensor_imu(id);
    sensor_imu_dev[id] = sensor_imu_init(imu_dev_name,pwm_dev_name);
    if (sensor_imu_dev[id] == NULL) {
        return RT_ERROR;
    }

    /* Initialize imu rotation matrix */
    imu_rotation_init(id);
    /* Initialize imu offset */
    imu_offset_init(id);
    /* Initialize imu filter */
    imu_filter_init(id);

    return advertise_sensor_mag(id);
}

/**
 * @brief Register magnetometer sensor
 *
 * @param dev_name Magnetometer device name
 * @param id Sensor id to be registered, start from 0
 * @return fmt_err_t FMT_EOK for success
 */
rt_err_t register_sensor_mag(const char* dev_name, uint8_t id)
{
    RT_ASSERT(id < MAX_MAG_DEV_NUM);

    sensor_mag_dev[id] = sensor_mag_init(dev_name);
    if (sensor_mag_dev[id] == NULL) {
        return RT_ERROR;
    }
    advertise_sensor_mag(id);
    /* Initialize mag rotation matrix */
    mag_rotation_init(id);
    /* Initialize mag offset */
    mag_offset_init(id);
    /* Initialize mag filter */
    mag_filter_init(id);
    return RT_EOK;
}

rt_err_t register_sensor_depth(const char* dev_name, uint8_t id)
{
    RT_ASSERT(id < MAX_DEPTH_DEV_NUM);

    sensor_depth_dev[id] = sensor_depth_init(dev_name);
    if (sensor_depth_dev[id] == NULL) {
        return RT_ERROR;
    }

    /* 发布深度话题 */
    advertise_sensor_depth(id);

    /* 初始化深度 offset/scale */
    // depth_offset_init(id);
    // depth_scale_init(id);

    return RT_EOK;
}

/* 声纳注册函数 */
rt_err_t register_sensor_sonar(const char* dev_name, uint8_t id)
{
    RT_ASSERT(id < MAX_SONAR_DEV_NUM);

    /* 初始化声纳传感器 */
    sensor_sonar_dev[id] = sensor_sonar_init(dev_name);
    if (sensor_sonar_dev[id] == NULL)
    {
        rt_kprintf("[SensorHub] Failed to init sonar %d (%s)\n", id, dev_name);
        return RT_ERROR;
    }

    rt_kprintf("[SensorHub] Sonar %d (%s) registered successfully\n", id, dev_name);

    /* 发布声纳测距话题（可选，根据你的上层消息机制实现） */
    // advertise_sensor_sonar(id);

    /* 初始化偏移或校准（可选） */
    // sensor_sonar_set_offset(sensor_sonar_dev[id], 0.0f);

    return RT_EOK;
}

/**
 * @brief Collect sensor data
 * @note Should be invoked periodically. e.g, at 1KHz
 */
//定时读取 IMU、磁力计、深度计、声呐 4 种传感器数据 → 校准、滤波 → 发布出去给别人用
// 传感器采集主函数：所有传感器都在这里读取
void sensor_collect(void)
{
    // 临时数组 temp1：用来存放 校准后的陀螺仪数据
    float  temp1[3];
    // 临时数组 temp2：用来存放 校准后的加速度数据
    float  temp2[3];

    // 定义一个 IMU 数据结构体，用来装陀螺、加速度、时间
    imu_data_t imu_data;

    // 板子旋转方向：0=不旋转（固定值，不用管）
    uint8_t  board_rot=0;

    // ==============================================
    // 【第一段：读取 IMU 传感器（陀螺仪 + 加速度计）】
    // ==============================================
    // 检查：是不是到了 IMU 读取时间（定时读取，比如 1ms 一次）
    if (check_timetag(TIMETAG(imu_interval)))
    {
        // 给数据打上时间戳（现在是第几毫秒）
        imu_data.timestamp_ms = systime_now_ms();

        // --------------------
        // 读取第 0 号 IMU
        // --------------------
        // 如果 IMU0 设备存在（不为空）
        if (sensor_imu_dev[0] != NULL)
        {
            // 调用读取函数 → 读取成功返回 RT_EOK
            if (sensor_measure(sensor_imu_dev[0], imu_data.gyr_B_radDs,imu_data.acc_B_mDs2) == RT_EOK)
            {
                // 【读到数据了！】

                // 旋转数据方向（让传感器方向和板子方向一致）
                rotation(board_rot, &imu_data.gyr_B_radDs[0], &imu_data.gyr_B_radDs[1], &imu_data.gyr_B_radDs[2]);
                rotation(board_rot, &imu_data.acc_B_mDs2[0], &imu_data.acc_B_mDs2[1], &imu_data.acc_B_mDs2[2]);

                // 发布【原始数据】给别人用（未校准、未滤波）
                //把最新的 IMU 数据，贴到 IMU0 公告栏（频道）上
                mcn_publish(MCN_HUB(sensor_imu0_raw), &imu_data);

                // ====================
                // 【步骤1：校准数据】
                // ====================
                sensor_correct(sensor_imu_dev[0], &(imu_data.gyr_B_radDs[0]), temp1, &(imu_data.acc_B_mDs2[0]), temp2);

                // 把校准后的数据放回 imu_data
                imu_data.gyr_B_radDs[0] = temp1[0];
                imu_data.gyr_B_radDs[1] = temp1[1];
                imu_data.gyr_B_radDs[2] = temp1[2];

                imu_data.acc_B_mDs2[0] = temp2[0];
                imu_data.acc_B_mDs2[1] = temp2[1];
                imu_data.acc_B_mDs2[2] = temp2[2];

                // ====================
                // 【步骤2：滤波（去噪）】
                // ====================
                imu_data.gyr_B_radDs[0] = butter3_filter_process(imu_data.gyr_B_radDs[0], butter3_gyr[0][0]);
                imu_data.gyr_B_radDs[1] = butter3_filter_process(imu_data.gyr_B_radDs[1], butter3_gyr[0][1]);
                imu_data.gyr_B_radDs[2] = butter3_filter_process(imu_data.gyr_B_radDs[2], butter3_gyr[0][2]);

                imu_data.acc_B_mDs2[0]  = butter3_filter_process(imu_data.acc_B_mDs2[0], butter3_acc[0][0]);
                imu_data.acc_B_mDs2[1]  = butter3_filter_process(imu_data.acc_B_mDs2[1], butter3_acc[0][1]);
                imu_data.acc_B_mDs2[2]  = butter3_filter_process(imu_data.acc_B_mDs2[2], butter3_acc[0][2]);

                // 发布【校准 + 滤波后】的优质数据
                mcn_publish(MCN_HUB(sensor_imu0), &imu_data);
            }
        }

        // --------------------
        // 读取第 1 号 IMU（和 IMU0 完全一样）
        // --------------------
        if (sensor_imu_dev[1] != RT_NULL)
        {
            if (sensor_measure(sensor_imu_dev[1], imu_data.gyr_B_radDs, imu_data.acc_B_mDs2) == RT_EOK)
            {
                rotation(board_rot, &imu_data.gyr_B_radDs[0], &imu_data.gyr_B_radDs[1], &imu_data.gyr_B_radDs[2]);
                rotation(board_rot, &imu_data.acc_B_mDs2[0], &imu_data.acc_B_mDs2[1], &imu_data.acc_B_mDs2[2]);

                mcn_publish(MCN_HUB(sensor_imu1_0), &imu_data);

                // 校准
                sensor_correct(sensor_imu_dev[1], imu_data.gyr_B_radDs, temp1, imu_data.acc_B_mDs2, temp2);
                imu_data.gyr_B_radDs[0] = temp1[0];
                imu_data.gyr_B_radDs[1] = temp1[1];
                imu_data.gyr_B_radDs[2] = temp1[2];
                imu_data.acc_B_mDs2[0] = temp2[0];
                imu_data.acc_B_mDs2[1] = temp2[1];
                imu_data.acc_B_mDs2[2] = temp2[2];

                // 滤波
                imu_data.gyr_B_radDs[0] = butter3_filter_process(imu_data.gyr_B_radDs[0], butter3_gyr[1][0]);
                imu_data.gyr_B_radDs[1] = butter3_filter_process(imu_data.gyr_B_radDs[1], butter3_gyr[1][1]);
                imu_data.gyr_B_radDs[2] = butter3_filter_process(imu_data.gyr_B_radDs[2], butter3_gyr[1][2]);
                imu_data.acc_B_mDs2[0]  = butter3_filter_process(imu_data.acc_B_mDs2[0], butter3_acc[1][0]);
                imu_data.acc_B_mDs2[1]  = butter3_filter_process(imu_data.acc_B_mDs2[1], butter3_acc[1][1]);
                imu_data.acc_B_mDs2[2]  = butter3_filter_process(imu_data.acc_B_mDs2[2], butter3_acc[1][2]);

                // 发布优质数据
                mcn_publish(MCN_HUB(sensor_imu1), &imu_data);
            }
        }
    }

    // ==============================================
    // 【第二段：读取磁力计（电子罗盘，测方向）】
    // ==============================================
    // 定义磁力计数据结构体
    mag_data_t mag_data;

    // 检查：是不是到了磁力计读取时间
    if (check_timetag(TIMETAG(mag_interval)))
    {
        // 打时间戳
        mag_data.timestamp_ms = systime_now_ms();

        // 读取第 0 号磁力计
        if (sensor_mag_dev[0] != NULL)
        {
            // 读取成功
            if (sensor_mag_measure(sensor_mag_dev[0], mag_data.mag_B_gauss) == RT_EOK)
            {
                // 方向对齐
                rotation(board_rot, &mag_data.mag_B_gauss[0], &mag_data.mag_B_gauss[1], &mag_data.mag_B_gauss[2]);

                // 发布原始数据
                mcn_publish(MCN_HUB(sensor_mag0_raw), &mag_data);

                // 校准
                sensor_mag_correct(sensor_mag_dev[0], mag_data.mag_B_gauss, temp1);
                mag_data.mag_B_gauss[0] = temp1[0];
                mag_data.mag_B_gauss[1] = temp1[1];
                mag_data.mag_B_gauss[2] = temp1[2];

                // 发布校准后数据
                mcn_publish(MCN_HUB(sensor_mag0), &mag_data);
            }
        }

        // 读取第1号磁力计（同上）
        if (sensor_mag_dev[1] != NULL) {
            if (sensor_mag_measure(sensor_mag_dev[1], mag_data.mag_B_gauss) == RT_EOK) {
                rotation(board_rot, &mag_data.mag_B_gauss[0], &mag_data.mag_B_gauss[1], &mag_data.mag_B_gauss[2]);
                mcn_publish(MCN_HUB(sensor_mag1_0), &mag_data);

                sensor_mag_correct(sensor_mag_dev[1], mag_data.mag_B_gauss, temp1);
                mag_data.mag_B_gauss[0] = temp1[0];
                mag_data.mag_B_gauss[1] = temp1[1];
                mag_data.mag_B_gauss[2] = temp1[2];

                mcn_publish(MCN_HUB(sensor_mag1), &mag_data);
            }
        }
    }

    // ==============================================
    // 【第三段：读取深度计（测水深/高度）】
    // ==============================================
    // 定义深度数据结构体
    depth_data_t depth_data;

    // 检查：是不是到了深度计读取时间
    if (check_timetag(TIMETAG(depth_interval)))
    {
        // 如果深度计设备存在
        if (sensor_depth_dev[0] != NULL) {
            // 读取深度数据 → 成功才继续
            if (sensor_depth_measure(sensor_depth_dev[0], &depth_data.depth_m) == RT_EOK) {
                // 发布深度数据
                mcn_publish(MCN_HUB(sensor_depth0), &depth_data);
            }
        }
    }

    // ==============================================
    // 【第四段：读取声呐（测障碍物距离）】
    // ==============================================
    // 定义声呐数据结构体
    sonar_data_t sonar_data;
    //check_timetag：定时执行
    // 检查：是不是到了声呐读取时间
    if (check_timetag(TIMETAG(sonar_interval)))
    {
        // 打时间戳
        sonar_data.timestamp_ms = systime_now_ms();

        // 如果声呐设备存在
        if (sensor_sonar_dev[0] != NULL)
        {
            // 读取成功
            if (sensor_sonar_measure(sensor_sonar_dev[0], sonar_data.data) == RT_EOK)
            {
                // 发布声呐数据（距离、强度）
                mcn_publish(MCN_HUB(sensor_sonar0), &sonar_data);
            }
        }
    }
}

static int sensor_hub_init(void)
{
    register_sensor_imu("imu0", 0,"pwm13");
    register_sensor_mag("mag0", 0);
    register_sensor_depth("depth0", 0);
    register_sensor_sonar("sonar0", 0);  // 新增声纳传感器注册
    return 0;
}
INIT_COMPONENT_EXPORT(sensor_hub_init);