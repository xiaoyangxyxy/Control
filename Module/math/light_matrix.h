/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2025-05-04     PC       the first version
 */
#ifndef MODULE_MATH_LIGHT_MATRIX_H_
#define MODULE_MATH_LIGHT_MATRIX_H_

#include <rtthread.h>
#include <rtdevice.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MAT_TYPE   float
#define MAT_MALLOC rt_malloc
#define MAT_FREE   rt_free
//#define MAT_PRINTF console_printf

typedef struct {
    int row, col;
    MAT_TYPE** element;
    MAT_TYPE* buffer;
} Mat;

Mat* MatCreate(Mat* mat, int row, int col);
void MatDelete(Mat* mat);
Mat* MatSetVal(Mat* mat, MAT_TYPE* val);
void MatDump(const Mat* mat);

Mat* MatZeros(Mat* mat);
Mat* MatEye(Mat* mat);

Mat* MatAdd(Mat* src1, Mat* src2, Mat* dst);
Mat* MatSub(Mat* src1, Mat* src2, Mat* dst);
Mat* MatMul(Mat* src1, Mat* src2, Mat* dst);
Mat* MatTrans(Mat* src, Mat* dst);
MAT_TYPE MatDet(Mat* mat);
Mat* MatAdj(Mat* src, Mat* dst);
Mat* MatInv(Mat* src, Mat* dst);

MAT_TYPE MatNorm(Mat* mat);
void MatEig(Mat* mat, MAT_TYPE* eig_val, Mat* eig_vec, MAT_TYPE eps, int njt);

void MatCopy(Mat* src, Mat* dst);

#ifdef __cplusplus
}
#endif



#endif /* MODULE_MATH_LIGHT_MATRIX_H_ */
