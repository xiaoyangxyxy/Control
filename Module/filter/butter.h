/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2025-05-04     PC       the first version
 */
#ifndef MODULE_FILTER_BUTTER_H_
#define MODULE_FILTER_BUTTER_H_

#include <rtthread.h>
#include <rtdevice.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float A[4];
    float B[4];
    float X[4];
    float Y[4];
} Butter3;

/* butter lpf filter */
Butter3* butter3_filter_create(float b[4], float a[4]);
float butter3_filter_process(float in, Butter3* butter);

#ifdef __cplusplus
extern "C" {
#endif


#endif /* MODULE_FILTER_BUTTER_H_ */
