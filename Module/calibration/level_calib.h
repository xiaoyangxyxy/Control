/*
 * Copyright (c) 2006-2025, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2025-10-01     Pandafeng-HHU    Level calibration module header
 */

#ifndef RTTHREAD_LEVEL_CALIB_H
#define RTTHREAD_LEVEL_CALIB_H

#include "sensor_calib_common.h"

// Level calibration context
typedef struct {
    uint32_t sample_count;
    uint32_t start_time;
    uint8_t retry_count;
    float roll_offset;
    float pitch_offset;
    calib_result_t result;
} level_calib_ctx_t;

// Function prototypes
rt_err_t level_calib_init(level_calib_ctx_t* ctx);
rt_err_t level_calib_run(level_calib_ctx_t* ctx);
rt_err_t level_calib_finish(level_calib_ctx_t* ctx);


#endif /* RTTHREAD_LEVEL_CALIB_H */