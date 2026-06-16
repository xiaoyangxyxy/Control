//
// Created by PC on 2025/10/1.
//

#ifndef RTTHREAD_GYRO_CALIB_H
#define RTTHREAD_GYRO_CALIB_H

#include "sensor_calib_common.h"

// Gyroscope calibration context
typedef struct {
    uint32_t sample_count;
    float sum[3];
    calib_result_t result;
    jitter_detect_t jitter_detector;
} gyro_calib_ctx_t;

// Function prototypes
rt_err_t gyro_calib_init(gyro_calib_ctx_t* ctx);
rt_err_t gyro_calib_run(gyro_calib_ctx_t* ctx);
rt_err_t gyro_calib_finish(gyro_calib_ctx_t* ctx);

#endif //RTTHREAD_GYRO_CALIB_H