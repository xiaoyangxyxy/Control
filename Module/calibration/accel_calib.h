/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#ifndef RTTHREAD_ACCEL_CALIB_H
#define RTTHREAD_ACCEL_CALIB_H

#include "sensor_calib_common.h"

// Accelerometer calibration context
typedef struct {
    uint8_t position_flags[ACC_POS_MAX];
    uint32_t sample_counts[ACC_POS_MAX];
    acc_position_t current_position;
    double kalman_v[9];
    double kalman_p[81];
    calib_result_t result;
    jitter_detect_t jitter_detector;
} accel_calib_ctx_t;

// Function prototypes
rt_err_t accel_calib_init(accel_calib_ctx_t* ctx);
rt_err_t accel_calib_run(accel_calib_ctx_t* ctx);
rt_err_t accel_calib_finish(accel_calib_ctx_t* ctx);
calib_status_t accel_calib_get_status(accel_calib_ctx_t* ctx);
rt_err_t accel_calib_get_progress(accel_calib_ctx_t* ctx, uint8_t* completed_positions, uint8_t* total_positions);
void accel_calib_print_status(accel_calib_ctx_t* ctx);

#endif /* RTTHREAD_ACCEL_CALIB_H */