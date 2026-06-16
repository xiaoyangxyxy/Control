//
// Created by 17506 on 2026/3/16.
//
#include "ekf.h"

void ekf_update_depth(EKF_State *ekf,
                      float depth,
                      float var)
{

    float y=depth-ekf->p[2];

    float H[STATE_DIM]={0};
    H[2]=1;

    float S=ekf->P[2][2]+var;

    float K[STATE_DIM];

    for(int i=0;i<STATE_DIM;i++)
        K[i]=ekf->P[i][2]/S;

    for(int i=0;i<STATE_DIM;i++)
        ((float*)ekf)[i]+=K[i]*y;
}