//
// Created by 17506 on 2026/3/16.
//
#include "ekf.h"

void ekf_init(EKF_State *ekf)
{
    for(int i=0;i<3;i++)
    {
        ekf->p[i] = 0;
        ekf->v[i] = 0;
        ekf->bg[i] = 0;
        ekf->ba[i] = 0;
    }

    ekf->q[0] = 1;
    ekf->q[1] = 0;
    ekf->q[2] = 0;
    ekf->q[3] = 0;

    for(int i=0;i<STATE_DIM;i++)
        for(int j=0;j<STATE_DIM;j++)
        {
            if(i==j)
                ekf->P[i][j] = 0.1f;
            else
                ekf->P[i][j] = 0;
        }
}


/* 四元数归一化 */
void quat_normalize(float q[4])
{
    float n = sqrt(q[0]*q[0] + q[1]*q[1] +
                   q[2]*q[2] + q[3]*q[3]);

    for(int i=0;i<4;i++)
        q[i] /= n;
}


/* 四元数积分 */
void quat_integrate(float q[4], float w[3], float dt)
{
    float qdot[4];

    qdot[0] = 0.5f * (-q[1]*w[0] - q[2]*w[1] - q[3]*w[2]);
    qdot[1] = 0.5f * ( q[0]*w[0] + q[2]*w[2] - q[3]*w[1]);
    qdot[2] = 0.5f * ( q[0]*w[1] - q[1]*w[2] + q[3]*w[0]);
    qdot[3] = 0.5f * ( q[0]*w[2] + q[1]*w[1] - q[2]*w[0]);

    for(int i=0;i<4;i++)
        q[i] += qdot[i] * dt;

    quat_normalize(q);
}


/* 四元数转旋转矩阵 */
void quat_to_rot(float q[4], float R[3][3])
{
    float q0=q[0], q1=q[1], q2=q[2], q3=q[3];

    R[0][0]=1-2*(q2*q2+q3*q3);
    R[0][1]=2*(q1*q2-q0*q3);
    R[0][2]=2*(q1*q3+q0*q2);

    R[1][0]=2*(q1*q2+q0*q3);
    R[1][1]=1-2*(q1*q1+q3*q3);
    R[1][2]=2*(q2*q3-q0*q1);

    R[2][0]=2*(q1*q3-q0*q2);
    R[2][1]=2*(q2*q3+q0*q1);
    R[2][2]=1-2*(q1*q1+q2*q2);
}