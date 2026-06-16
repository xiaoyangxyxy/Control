//
// Created by 17506 on 2026/3/16.
//

#ifndef RTTHREAD_EKF_MATH_H
#define RTTHREAD_EKF_MATH_H
#include <rtthread.h>
#include <rtdevice.h>

#include <math.h>
#include <string.h>
#ifdef __cplusplus
extern "C" {
#endif
void mat_mul(int r,int c,int k,
             float A[r][k],
             float B[k][c],
             float C[r][c]);

void mat_transpose(int r,int c,
               float A[r][c],
               float AT[c][r]);

void mat_add(int r,int c,
         float A[r][c],
         float B[r][c],
         float C[r][c]);
void mat_inv3(float A[3][3], float Ainv[3][3]);
#ifdef __cplusplus
}
#endif
#endif //RTTHREAD_EKF_MATH_H