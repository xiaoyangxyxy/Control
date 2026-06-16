/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2025-05-05     PC       the first version
 */
#include <rtthread.h>
#include <rtdevice.h>
#include"uMCN.h"
#include"sensor_hub.h"
#include"ins.h"
#include "ins_interface.h"

#include "ekf.h"
#include "fms_types.h"
#include "systime.h"

MCN_DEFINE(ins_output, sizeof(INS_Out_Bus));

// MCN_DECLARE(ins_output);
MCN_DECLARE(sensor_mag0);
MCN_DECLARE(sensor_imu0);
MCN_DECLARE(sensor_depth0);
MCN_DECLARE(sensor_sonar0);

static uint8_t imu_data_updated;
static uint8_t mag_data_updated;
static uint8_t depth_data_updated;
static uint8_t sonar_data_updated;
/* INS output bus */

static struct INS_Handler {
    McnNode_t imu_sub_node_t;
    McnNode_t mag_sub_node_t;
    McnNode_t depth_sub_node_t;
    McnNode_t sonar_sub_node_t;


    imu_data_t imu_report;
    mag_data_t mag_report;
    depth_data_t depth_report;
    sonar_data_t sonar_report;
} ins_handle;

static McnNode_t dvl_odometry_nod;
MCN_DECLARE(dvl_odometry);
DVL_Odometry_Bus dvl_report;


struct Quaternion {
    double w, x, y, z;
};

struct EulerAngles {
    double roll, pitch, yaw;
};


model_info_t ins_model_info;

static inline float constrain_f32(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static EKF_State ekf;
static uint8_t ekf_init_flag = 0;
void ins_interface_step(uint32_t timestamp)
{
    //ekf系统初始化
    // if(!ekf_init_flag)
    // {
    //     ekf_init(&ekf);
    //     ekf_init_flag = 1;
    // }
    // /* get sensor data */
    // static uint32_t last_time_ms = 0;
    // uint32_t now_ms = systime_now_ms();
    // if (last_time_ms == 0)
    // {
    //     last_time_ms = now_ms;
    //     return;
    // }
    //
    // float dt = (now_ms - last_time_ms) * 0.001f;
    // dt = constrain_f32(dt, 0.001f, 0.03f);
    // last_time_ms = now_ms;
    if (ins_handle.imu_sub_node_t!=RT_NULL&&mcn_poll(ins_handle.imu_sub_node_t)) {

        mcn_copy(MCN_HUB(sensor_imu0), ins_handle.imu_sub_node_t, &ins_handle.imu_report);

        INS_U.IMU.gyr_x = ins_handle.imu_report.gyr_B_radDs[0];
        INS_U.IMU.gyr_y = ins_handle.imu_report.gyr_B_radDs[1];
        INS_U.IMU.gyr_z = ins_handle.imu_report.gyr_B_radDs[2];
        INS_U.IMU.acc_x = ins_handle.imu_report.acc_B_mDs2[0];
        INS_U.IMU.acc_y = ins_handle.imu_report.acc_B_mDs2[1];
        INS_U.IMU.acc_z = ins_handle.imu_report.acc_B_mDs2[2];
        // INS_U.IMU.timestamp = time_now - ins_handle.start_time;
        // INS_U.IMU.timestamp = timestamp;

        imu_data_updated = 1;

        // //efk预测
        // float gyro[3];
        // float accel[3];
        //
        // gyro[0] = ins_handle.imu_report.gyr_B_radDs[0];
        // gyro[1] = ins_handle.imu_report.gyr_B_radDs[1];
        // gyro[2] = ins_handle.imu_report.gyr_B_radDs[2];
        //
        // accel[0] = ins_handle.imu_report.acc_B_mDs2[0];
        // accel[1] = ins_handle.imu_report.acc_B_mDs2[1];
        // accel[2] = ins_handle.imu_report.acc_B_mDs2[2];
        //
        // /* EKF预测 */
        // ekf_predict(&ekf, accel, gyro, dt);
    }

    if (ins_handle.mag_sub_node_t!=RT_NULL&&mcn_poll(ins_handle.mag_sub_node_t)) {
        mcn_copy(MCN_HUB(sensor_mag0), ins_handle.mag_sub_node_t, &ins_handle.mag_report);

        INS_U.MAG.mag_x = ins_handle.mag_report.mag_B_gauss[0];
        INS_U.MAG.mag_y = ins_handle.mag_report.mag_B_gauss[1];
        INS_U.MAG.mag_z = ins_handle.mag_report.mag_B_gauss[2];
        INS_U.MAG.timestamp = timestamp;
        mag_data_updated = 1;

        // float mx = ins_handle.mag_report.mag_B_gauss[0];
        // float my = ins_handle.mag_report.mag_B_gauss[1];
        //
        // float yaw = atan2f(my, mx);
        //
        // ekf_update_mag(&ekf, yaw, 0.05f);
    }else {

    }

    if (ins_handle.depth_sub_node_t!=RT_NULL&&mcn_poll(ins_handle.depth_sub_node_t)) {
        mcn_copy(MCN_HUB(sensor_depth0), ins_handle.depth_sub_node_t, &ins_handle.depth_report);
        depth_data_updated = 1;

        float depth = ins_handle.depth_report.depth_m;

        // float depth_var = 0.05f;
        //
        // ekf_update_depth(&ekf, depth, depth_var);
    }else {

    }
    if (ins_handle.sonar_sub_node_t!=RT_NULL&&mcn_poll(ins_handle.sonar_sub_node_t)) {
        mcn_copy(MCN_HUB(sensor_sonar0), ins_handle.sonar_sub_node_t, &ins_handle.sonar_report);
        sonar_data_updated = 1;

        // float sonar1 = ins_handle.sonar_report.data[0];
        // float sonar2 = ins_handle.sonar_report.data[1];

        // float depth_var = 0.05f;
        //
        // ekf_update_depth(&ekf, depth, depth_var);
    }else {

    }
    if (dvl_odometry_nod!=RT_NULL&&mcn_poll(dvl_odometry_nod)) {
        mcn_copy(MCN_HUB(dvl_odometry),dvl_odometry_nod, &dvl_report);
        float vel_body[3];

        // vel_body[0] = dvl_report.velocity_x;
        // vel_body[1] = dvl_report.velocity_y;
        // vel_body[2] = dvl_report.velocity_z;
        // // dvl_report.yaw_rate;
        //
        // float R_dvl[3][3] =
        // {
        //     {0.01f,0,0},
        //     {0,0.01f,0},
        //     {0,0,0.01f}
        // };

        // ekf_update_dvl(&ekf, vel_body, R_dvl);
        INS_Y.INS_Out.vx=dvl_report.velocity_x;
        INS_Y.INS_Out.vy=dvl_report.velocity_y;
        INS_Y.INS_Out.vz=dvl_report.velocity_z;
    }


    MadgwickAHRSupdate(INS_U.IMU.gyr_x,INS_U.IMU.gyr_y,INS_U.IMU.gyr_z,INS_U.IMU.acc_x, INS_U.IMU.acc_y, INS_U.IMU.acc_z,INS_U.MAG.mag_x,INS_U.MAG.mag_y, INS_U.MAG.mag_z);
    ins_get_euler_angles_rad(&INS_Y.INS_Out.psi,&INS_Y.INS_Out.theta,&INS_Y.INS_Out.phi);


    /* ---------- gyro LPF ---------- */
    static float p_lpf = 0.0f;
    static float q_lpf = 0.0f;
    static float r_lpf = 0.0f;

    const float GYR_LPF_ALPHA = 0.8f;   // 可调参数

    p_lpf = GYR_LPF_ALPHA * p_lpf
          + (1.0f - GYR_LPF_ALPHA) * INS_U.IMU.gyr_x;

    q_lpf = GYR_LPF_ALPHA * q_lpf
          + (1.0f - GYR_LPF_ALPHA) * INS_U.IMU.gyr_y;

    r_lpf = GYR_LPF_ALPHA * r_lpf
          + (1.0f - GYR_LPF_ALPHA) * INS_U.IMU.gyr_z;

    /* ---------- 输出到 INS ---------- */
    INS_Y.INS_Out.p = p_lpf*57.3f;   // roll_rate  (deg/s)
    INS_Y.INS_Out.q = q_lpf*57.3f;   // pitch_rate (deg/s)
    INS_Y.INS_Out.r = r_lpf*57.3f;   // yaw_rate   (deg/s)
    // rt_kprintf("%.3f\n",INS_Y.INS_Out.r);

    INS_Y.INS_Out.ax = dvl_report.position_x;


    const float theta_scale = 1.571f / 1.498f;   // 或直接写 1.0486f
    INS_Y.INS_Out.theta *= theta_scale;
    INS_Y.INS_Out.theta *=57.3f;

    INS_Y.INS_Out.phi*=57.3f;
    INS_Y.INS_Out.psi*=57.3f;

    // rt_kprintf("%.3f\n",INS_Y.INS_Out.psi);
    // float depth_fused, vel_z;
    // INS_Out_Bus ins_out = INS_Y.INS_Out;
    // float depth_sensor = ins_handle.depth_report.depth_m;  // 若是alt_0基准，注意转换
    //
    // INS_FuseDepth(&ins_out, 0.01f, depth_sensor, &depth_fused, &vel_z);

    INS_Y.INS_Out.h_R = ins_handle.depth_report.depth_m;//0.0;  // 更新融合深度
    INS_Y.INS_Out.ay=dvl_report.position_y;
    // INS_Y.INS_Out.psi=dvl_report.yaw_rate;

    /* publish INS output */
    mcn_publish(MCN_HUB(ins_output), &(INS_Y.INS_Out));
    // rt_kprintf("yaw : %.3f, pitch : %.3f, roll : %.3f  ay=%.3f,deep=%.3f\r\n",INS_Y.INS_Out.psi,INS_Y.INS_Out.theta,INS_Y.INS_Out.phi,INS_Y.INS_Out.ay,INS_Y.INS_Out.h_R);
    // INS_Out_Bus ins_out;
    // rt_kprintf("ay=%.3f\n",INS_Y.INS_Out.ay);
    // rt_kprintf("Copy result: %d\n", mcn_copy_from_hub(MCN_HUB(ins_output), &ins_out));
}
MCN_DECLARE(sensor_imu0);

void ins_interface_init(void)
{
    ins_model_info.period = 10U;
    ins_handle.imu_sub_node_t = mcn_subscribe(MCN_HUB(sensor_imu0),NULL, NULL);
    ins_handle.mag_sub_node_t = mcn_subscribe(MCN_HUB(sensor_mag0), NULL,NULL);
    ins_handle.depth_sub_node_t = mcn_subscribe(MCN_HUB(sensor_depth0), NULL,NULL);
    ins_handle.sonar_sub_node_t = mcn_subscribe(MCN_HUB(sensor_sonar0), NULL,NULL);
    dvl_odometry_nod = mcn_subscribe(MCN_HUB(dvl_odometry), NULL,NULL);

    mcn_advertise(MCN_HUB(ins_output), NULL);
//    mcn_advertise(MCN_HUB(external_pos), external_pos_echo);
//
//    ins_handle.imu_sub_node_t = mcn_subscribe(MCN_HUB(sensor_imu0), NULL);
//    ins_handle.mag_sub_node_t = mcn_subscribe(MCN_HUB(sensor_mag0), NULL);


//    INS_init();

//    init_parameter();
}
