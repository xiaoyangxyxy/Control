#include "ekf.h"

void ekf_update_dvl(EKF_State *ekf,
                    float vel_body[3],
                    float R_meas[3][3])
{

    float Rnb[3][3];
    quat_to_rot(ekf->q,Rnb);

    float Rbn[3][3];

    for(int i=0;i<3;i++)
        for(int j=0;j<3;j++)
            Rbn[i][j]=Rnb[j][i];

    float v_pred[3];

    for(int i=0;i<3;i++)
    {
        v_pred[i]=
            Rbn[i][0]*ekf->v[0]+
            Rbn[i][1]*ekf->v[1]+
            Rbn[i][2]*ekf->v[2];
    }

    float y[3];

    for(int i=0;i<3;i++)
        y[i]=vel_body[i]-v_pred[i];

    float H[3][STATE_DIM]={0};

    for(int i=0;i<3;i++)
        for(int j=0;j<3;j++)
            H[i][j+3]=Rbn[i][j];

    float HT[STATE_DIM][3];
    mat_transpose(3,STATE_DIM,H,HT);

    float HP[3][STATE_DIM];
    mat_mul(3,STATE_DIM,STATE_DIM,
            H,ekf->P,HP);

    float S[3][3];
    float HPHt[3][3];

    mat_mul(3,3,STATE_DIM,
            HP,HT,HPHt);

    mat_add(3,3,
            HPHt,R_meas,S);

    float Sinv[3][3];
    mat_inv3(S,Sinv);

    float PHt[STATE_DIM][3];
    mat_mul(STATE_DIM,3,STATE_DIM,
            ekf->P,HT,PHt);

    float K[STATE_DIM][3];

    mat_mul(STATE_DIM,3,3,
            PHt,Sinv,K);

    for(int i=0;i<STATE_DIM;i++)
        for(int j=0;j<3;j++)
            ((float*)ekf)[i]+=K[i][j]*y[j];
}