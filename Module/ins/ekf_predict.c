#include "ekf.h"

void ekf_predict(EKF_State *ekf,
                 float accel[3],
                 float gyro[3],
                 float dt)
{
    float w[3];
    float a[3];

    for(int i=0;i<3;i++)
    {
        w[i]=gyro[i]-ekf->bg[i];
        a[i]=accel[i]-ekf->ba[i];
    }

    quat_integrate(ekf->q,w,dt);

    float R[3][3];
    quat_to_rot(ekf->q,R);

    float acc_n[3];

    for(int i=0;i<3;i++)
    {
        acc_n[i]=
            R[i][0]*a[0]+
            R[i][1]*a[1]+
            R[i][2]*a[2];
    }

    acc_n[2]+=9.81f;

    for(int i=0;i<3;i++)
        ekf->v[i]+=acc_n[i]*dt;

    for(int i=0;i<3;i++)
        ekf->p[i]+=ekf->v[i]*dt;

    /* --------- P传播 -------- */

    float F[STATE_DIM][STATE_DIM]={0};

    for(int i=0;i<STATE_DIM;i++)
        F[i][i]=1;

    for(int i=0;i<3;i++)
        F[i][i+3]=dt;

    float FP[STATE_DIM][STATE_DIM];
    float FT[STATE_DIM][STATE_DIM];
    float FPFt[STATE_DIM][STATE_DIM];

    mat_mul(STATE_DIM,STATE_DIM,STATE_DIM,
            F,ekf->P,FP);

    mat_transpose(STATE_DIM,STATE_DIM,F,FT);

    mat_mul(STATE_DIM,STATE_DIM,STATE_DIM,
            FP,FT,FPFt);

    float Q[STATE_DIM][STATE_DIM]={0};

    float imu_noise=0.01f;

    for(int i=0;i<STATE_DIM;i++)
        Q[i][i]=imu_noise;

    mat_add(STATE_DIM,STATE_DIM,
            FPFt,Q,ekf->P);
}