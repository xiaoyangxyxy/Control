//
// Created by 17506 on 2026/3/10.
//

#ifndef RTTHREAD_EKF_H
#define RTTHREAD_EKF_H
#include <rtthread.h>
#include <rtdevice.h>

#include "ekf_math.h"
#include <string.h>
#ifdef __cplusplus
extern "C" {
#endif
#define STATE_DIM 16

typedef struct
{
    float p[3];
    float v[3];
    float q[4];
    float bg[3];
    float ba[3];

    float P[STATE_DIM][STATE_DIM];

} EKF_State;

/* 初始化 */
void ekf_init(EKF_State *ekf);

/* 预测 */
void ekf_predict(EKF_State *ekf,
                 float accel[3],
                 float gyro[3],
                 float dt);

/* 更新 */
void ekf_update_dvl(EKF_State *ekf,
                    float vel_body[3],
                    float R_meas[3][3]);

void ekf_update_depth(EKF_State *ekf,
                      float depth,
                      float var);

void ekf_update_mag(EKF_State *ekf,
                    float yaw,
                    float var);

/* 数学工具 */
void quat_integrate(float q[4], float w[3], float dt);
void quat_to_rot(float q[4], float R[3][3]);
void quat_normalize(float q[4]);

#ifdef __cplusplus
}
#endif
#endif //RTTHREAD_EKF_H