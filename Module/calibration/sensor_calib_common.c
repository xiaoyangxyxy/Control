/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "sensor_calib_common.h"

// MCN declarations
MCN_DECLARE(sensor_imu0);
MCN_DECLARE(sensor_imu0_raw);
MCN_DECLARE(sensor_mag0_raw);
MCN_DECLARE(ins_output);

rt_err_t calib_save_parameters(const char* sensor_prefix, const calib_result_t* result)
{
    char param_name[32];
    rt_err_t ret = RT_EOK;
    
    // Save bias parameters
    const char* bias_suffixes[] = {"XOFF", "YOFF", "ZOFF"};
    for (int i = 0; i < 3; i++) {
        rt_snprintf(param_name, sizeof(param_name), "%s_%s", sensor_prefix, bias_suffixes[i]);
        if (param_set_float("CALIB", param_name, result->bias[i]) != RT_EOK) {
            rt_kprintf("Failed to save %s\n", param_name);
            ret = -RT_ERROR;
        }
    }
    
    // Save scale matrix parameters (if applicable)
    if (rt_strstr(sensor_prefix, "ACC") || rt_strstr(sensor_prefix, "MAG")) {
        const char* scale_suffixes[] = {"XXSCALE", "XYSCALE", "XZSCALE", 
                                       "YYSCALE", "YZSCALE", "ZZSCALE"};
        int scale_indices[] = {0, 3, 6, 4, 7, 8};
        
        for (int i = 0; i < 6; i++) {
            rt_snprintf(param_name, sizeof(param_name), "%s_%s", sensor_prefix, scale_suffixes[i]);
            if (param_set_float("CALIB", param_name, result->scale_matrix[scale_indices[i]]) != RT_EOK) {
                rt_kprintf("Failed to save %s\n", param_name);
                ret = -RT_ERROR;
            }
        }
    }
    
    return ret;
}

void calib_print_result(const calib_result_t* result)
{
    rt_kprintf("=== %s Calibration Result ===\n", result->sensor_name);
    rt_kprintf("Status: %s\n", (result->status == CALIB_STATUS_COMPLETE) ? "SUCCESS" : "FAILED");
    rt_kprintf("Bias: [%.6f, %.6f, %.6f]\n", 
               result->bias[0], result->bias[1], result->bias[2]);
    
    if (rt_strstr(result->sensor_name, "ACC") || rt_strstr(result->sensor_name, "MAG")) {
        rt_kprintf("Scale Matrix:\n");
        rt_kprintf("  [%.6f, %.6f, %.6f]\n", result->scale_matrix[0], result->scale_matrix[3], result->scale_matrix[6]);
        rt_kprintf("  [%.6f, %.6f, %.6f]\n", result->scale_matrix[1], result->scale_matrix[4], result->scale_matrix[7]);
        rt_kprintf("  [%.6f, %.6f, %.6f]\n", result->scale_matrix[2], result->scale_matrix[5], result->scale_matrix[8]);
    }
    rt_kprintf("===============================\n");
}

void calib_init_kalman_parameters(double* p_matrix, double* v_vector, uint8_t sensor_type)
{
    // Clear arrays
    rt_memset(p_matrix, 0, 81 * sizeof(double));
    rt_memset(v_vector, 0, 9 * sizeof(double));
    
    // Initialize P matrix diagonal elements
    if (sensor_type == 0) { // Accelerometer
        p_matrix[0] = p_matrix[10] = p_matrix[20] = 10.0;  // Position variance
        p_matrix[30] = p_matrix[40] = p_matrix[50] = 0.0;  // Orientation variance
        p_matrix[60] = p_matrix[70] = p_matrix[80] = 1.0;  // Scale variance
    } else { // Magnetometer
        p_matrix[0] = p_matrix[10] = p_matrix[20] = 10.0;  // Position variance
        p_matrix[30] = p_matrix[40] = p_matrix[50] = 1.0;  // Orientation variance
        p_matrix[60] = p_matrix[70] = p_matrix[80] = 1.0;  // Scale variance
    }
}

acc_position_t calib_detect_acc_position(void)
{
    imu_data_t imu_data;
    static acc_position_t prev_position = ACC_POS_IDLE;
    static uint16_t stable_count = 0;
    
    if (mcn_copy_from_hub(MCN_HUB(sensor_imu0), &imu_data) != RT_EOK) {
        return ACC_POS_IDLE;
    }
    
    float* acc = imu_data.acc_B_mDs2;
    acc_position_t current_position = ACC_POS_IDLE;
    
    // Determine position based on dominant axis
    if (fabsf(acc[0]) > ACC_THRESHOLD_MAX && 
        fabsf(acc[1]) < ACC_THRESHOLD_MIN && 
        fabsf(acc[2]) < ACC_THRESHOLD_MIN) {
        current_position = (acc[0] < 0) ? ACC_POS_FRONT : ACC_POS_BACK;
    } else if (fabsf(acc[1]) > ACC_THRESHOLD_MAX && 
               fabsf(acc[0]) < ACC_THRESHOLD_MIN && 
               fabsf(acc[2]) < ACC_THRESHOLD_MIN) {
        current_position = (acc[1] < 0) ? ACC_POS_RIGHT : ACC_POS_LEFT;
    } else if (fabsf(acc[2]) > ACC_THRESHOLD_MAX && 
               fabsf(acc[0]) < ACC_THRESHOLD_MIN && 
               fabsf(acc[1]) < ACC_THRESHOLD_MIN) {
        current_position = (acc[2] > 0) ? ACC_POS_UP : ACC_POS_DOWN;
    }
    // Check for stability
    if (current_position == prev_position && current_position != ACC_POS_IDLE) {
        stable_count++;
        if (stable_count >= (1000 / CALIB_TIME_INTERVAL)) {
            return current_position;
        }
    } else {
        stable_count = 0;
        prev_position = current_position;
    }
    
    return ACC_POS_IDLE;
}

void calib_detect_jitter(jitter_detect_t* jitter_ctx)
{
    imu_data_t imu_data;
    
    if (mcn_copy_from_hub(MCN_HUB(sensor_imu0), &imu_data) != RT_EOK) {
        return;
    }
    
    if (jitter_ctx->sample_count++ < JITTER_SAMPLE_COUNT) {
        float gyr_diff[3];
        for (int i = 0; i < 3; i++) {
            gyr_diff[i] = imu_data.gyr_B_radDs[i] - jitter_ctx->gyr_history[i];
            if (fabsf(gyr_diff[i]) > JITTER_THRESHOLD) {
                jitter_ctx->jitter_count++;
            }
        }
    } else {
        // Evaluate jitter condition
        jitter_ctx->has_jitter = (jitter_ctx->jitter_count >= 10) ? 1 : 0;
        
        // Reset counters
        jitter_ctx->sample_count = 0;
        jitter_ctx->jitter_count = 0;
    }
    
    // Update history
    for (int i = 0; i < 3; i++) {
        jitter_ctx->gyr_history[i] = imu_data.gyr_B_radDs[i];
    }
}

void calib_report_progress(const char* sensor_name, uint32_t current, uint32_t total)
{
    int progress = (current * 100) / total;
    rt_kprintf("%s calibration progress: %d%% (%lu/%lu)\n", 
               sensor_name, progress, current, total);
}