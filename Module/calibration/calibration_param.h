/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2025-05-08     PC       the first version
 */
#ifndef MODULE_CALIBRATION_CALIBRATION_PARAM_H_
#define MODULE_CALIBRATION_CALIBRATION_PARAM_H_
#include "param.h"

/* define parameters */
static param_t __param_list[] = {
    /* GYRO_CAL = GYRO - OFFSET */
    PARAM_FLOAT(GYRO0_XOFF, 0.0, false),
    PARAM_FLOAT(GYRO0_YOFF, 0.0, false),
    PARAM_FLOAT(GYRO0_ZOFF, 0.0, false),
    /* ACC_CAL = ROT_M * (ACC-OFFSET)
               |  XX  XY  XZ |
       ROT_M = |  XY  YY  YZ |
               |  XZ  YZ  ZZ |   */
    PARAM_FLOAT(ACC0_XOFF, 0.0, false),
    PARAM_FLOAT(ACC0_YOFF, 0.0, false),
    PARAM_FLOAT(ACC0_ZOFF, 0.0, false),
    PARAM_FLOAT(ACC0_XXSCALE, 1.0, false),
    PARAM_FLOAT(ACC0_YYSCALE, 1.0, false),
    PARAM_FLOAT(ACC0_ZZSCALE, 1.0, false),
    PARAM_FLOAT(ACC0_XYSCALE, 0.0, false),
    PARAM_FLOAT(ACC0_XZSCALE, 0.0, false),
    PARAM_FLOAT(ACC0_YZSCALE, 0.0, false),
    /* MAG_CAL = ROT_M * (MAG-OFFSET)
               |  XX  XY  XZ |
       ROT_M = |  XY  YY  YZ |
               |  XZ  YZ  ZZ |   */
    PARAM_FLOAT(MAG0_XOFF, 0.0, false),
    PARAM_FLOAT(MAG0_YOFF, 0.0, false),
    PARAM_FLOAT(MAG0_ZOFF, 0.0, false),
    PARAM_FLOAT(MAG0_XXSCALE, 1.0, false),
    PARAM_FLOAT(MAG0_YYSCALE, 1.0, false),
    PARAM_FLOAT(MAG0_ZZSCALE, 1.0, false),
    PARAM_FLOAT(MAG0_XYSCALE, 0.0, false),
    PARAM_FLOAT(MAG0_XZSCALE, 0.0, false),
    PARAM_FLOAT(MAG0_YZSCALE, 0.0, false),

    PARAM_FLOAT(GYRO1_XOFF, 0.0, false),
    PARAM_FLOAT(GYRO1_YOFF, 0.0, false),
    PARAM_FLOAT(GYRO1_ZOFF, 0.0, false),

    PARAM_FLOAT(ACC1_XOFF, 0.0, false),
    PARAM_FLOAT(ACC1_YOFF, 0.0, false),
    PARAM_FLOAT(ACC1_ZOFF, 0.0, false),
    PARAM_FLOAT(ACC1_XXSCALE, 1.0, false),
    PARAM_FLOAT(ACC1_YYSCALE, 1.0, false),
    PARAM_FLOAT(ACC1_ZZSCALE, 1.0, false),
    PARAM_FLOAT(ACC1_XYSCALE, 0.0, false),
    PARAM_FLOAT(ACC1_XZSCALE, 0.0, false),
    PARAM_FLOAT(ACC1_YZSCALE, 0.0, false),

    PARAM_FLOAT(MAG1_XOFF, 0.0, false),
    PARAM_FLOAT(MAG1_YOFF, 0.0, false),
    PARAM_FLOAT(MAG1_ZOFF, 0.0, false),
    PARAM_FLOAT(MAG1_XXSCALE, 1.0, false),
    PARAM_FLOAT(MAG1_YYSCALE, 1.0, false),
    PARAM_FLOAT(MAG1_ZZSCALE, 1.0, false),
    PARAM_FLOAT(MAG1_XYSCALE, 0.0, false),
    PARAM_FLOAT(MAG1_XZSCALE, 0.0, false),
    PARAM_FLOAT(MAG1_YZSCALE, 0.0, false),
    /* Level Calibration. Roll,Pitch,Yaw offset in rad */
    PARAM_FLOAT(LEVEL_XOFF, 0.0, false),
    PARAM_FLOAT(LEVEL_YOFF, 0.0, false),
    PARAM_FLOAT(LEVEL_ZOFF, 0.0, false),
};
PARAM_GROUP_DEFINE(CALIB, __param_list);


#endif /* MODULE_CALIBRATION_CALIBRATION_PARAM_H_ */
