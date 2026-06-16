//
// Created by 17506 on 2026/3/16.
//
#include "ekf.h"

void ekf_update_mag(EKF_State *ekf,
                    float yaw,
                    float var)
{

    float q0=ekf->q[0];
    float q1=ekf->q[1];
    float q2=ekf->q[2];
    float q3=ekf->q[3];

    float yaw_pred=
        atan2(2*(q0*q3+q1*q2),
              1-2*(q2*q2+q3*q3));

    float y=yaw-yaw_pred;

    float S=ekf->P[8][8]+var;

    float K=ekf->P[8][8]/S;

    ekf->q[3]+=K*y;

    quat_normalize(ekf->q);
}

// EKF_State ekf;
//
// ekf_init(&ekf);
//
// while(1)
// {
//
//     imu_read(accel,gyro);
//
//     ekf_predict(&ekf,accel,gyro,dt);
//
//     if(dvl_valid)
//         ekf_update_dvl(&ekf,
//                        dvl_vel,
//                        dvl_cov);
//
//     if(depth_valid)
//         ekf_update_depth(&ekf,
//                          depth,
//                          depth_var);
//
//     if(mag_valid)
//         ekf_update_mag(&ekf,
//                        yaw,
//                        yaw_var);
// }