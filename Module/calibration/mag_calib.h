/*
 * Copyright (c) 2006-2025, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2025-10-01     Pandafeng-HHU    Magnetometer calibration module header
 */

#ifndef RTTHREAD_MAG_CALIB_H
#define RTTHREAD_MAG_CALIB_H

#include "sensor_calib_common.h"

// Magnetometer calibration context
typedef struct {
    uint8_t status;
    uint8_t position_flags[6];
    uint32_t sample_count;
    acc_position_t current_position;
    double kalman_v[9];
    double kalman_p[81];
    calib_result_t result;
} mag_calib_ctx_t;

// Function prototypes
rt_err_t mag_calib_init(mag_calib_ctx_t* ctx);
rt_err_t mag_calib_run(mag_calib_ctx_t* ctx);
rt_err_t mag_calib_finish(mag_calib_ctx_t* ctx);

#endif /* RTTHREAD_MAG_CALIB_H */