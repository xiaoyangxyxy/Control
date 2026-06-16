/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "accel_calib.h"
#include "sensor_calib_common.h"

// MCN declarations
MCN_DECLARE(sensor_imu0);
MCN_DECLARE(sensor_imu0_raw);

rt_err_t accel_calib_init(accel_calib_ctx_t* ctx)
{
    if (ctx == RT_NULL) {
        return -RT_EINVAL;
    }

    // 清零所有数据
    rt_memset(ctx, 0, sizeof(accel_calib_ctx_t));

    // 设置传感器名称
    rt_strncpy(ctx->result.sensor_name, "Accelerometer", sizeof(ctx->result.sensor_name));

    // 初始化状态
    ctx->result.status = CALIB_STATUS_IDLE;
    ctx->current_position = ACC_POS_IDLE;

    // 初始化 Kalman 滤波器参数
    calib_init_kalman_parameters(ctx->kalman_p, ctx->kalman_v, 0); // 0 for accelerometer

    // 初始化抖动检测器
    rt_memset(&ctx->jitter_detector, 0, sizeof(jitter_detect_t));

    rt_kprintf("=== Accelerometer Calibration Initialized ===\n");
    rt_kprintf("You will need to place the sensor in 6 different positions:\n");
    rt_kprintf("UP, DOWN, LEFT, RIGHT, FRONT, BACK\n");
    rt_kprintf("Keep each position stable for complete data collection.\n");

    return RT_EOK;
}

// 清除指定行数
static void clear_screen_lines(int lines)
{
    for (int i = 0; i < lines; i++)
    {
        rt_kprintf("\033[1A"); // 光标上移1行
        rt_kprintf("\033[2K"); // 清除整行
    }
}


static void print_calibration_progress_box(accel_calib_ctx_t* ctx, rt_bool_t is_update)
{
    const char* pos_names[] = {"UP   ", "DOWN ", "LEFT ", "RIGHT", "FRONT", "BACK "};

    if (is_update) {
        clear_screen_lines(16); // 固定刷新 15 行
    }

    rt_kprintf("+----------------------------------------------------------+\n");
    rt_kprintf("|              Accelerometer Calibration Status           |\n");
    rt_kprintf("+----------------------------------------------------------+\n");

    for (int i = 0; i < 6; i++) {
        char progress_bar[21] = {0};
        uint32_t progress = (ctx->sample_counts[i] * 20) / CALIB_COUNT_ACC;

        for (int j = 0; j < 20; j++)
            progress_bar[j] = (j < progress) ? '#' : '.';

        char status_char = ' ';
        if (ctx->position_flags[i])
            status_char = '*';
        else if (ctx->current_position == i)
            status_char = '>';

        rt_kprintf("| %c %s: [%s] %3d%% (%4d/%d) |\n",
                   status_char,
                   pos_names[i],
                   progress_bar,
                   (ctx->sample_counts[i] * 100) / CALIB_COUNT_ACC,
                   ctx->sample_counts[i],
                   CALIB_COUNT_ACC);
    }

    rt_kprintf("+----------------------------------------------------------+\n");

    uint8_t completed_positions = 0;
    for (int i = 0; i < 6; i++)
        if (ctx->position_flags[i]) completed_positions++;

    uint32_t overall_progress = (completed_positions * 100) / 6;

    rt_kprintf("| Overall Progress: %d/6 positions completed (%3d%%)       |\n",
               completed_positions, overall_progress);

    if (ctx->current_position != ACC_POS_IDLE)
        rt_kprintf("| Current Position: %s                                     |\n",
                   pos_names[ctx->current_position]);
    else
        rt_kprintf("| Current Position: NONE - Place sensor in position        |\n");

    if (ctx->jitter_detector.has_jitter)
        rt_kprintf("| WARNING: Movement detected! Keep sensor steady!         |\n");
    else
        rt_kprintf("| Status: Sensor stable - good for calibration            |\n");

    rt_kprintf("+----------------------------------------------------------+\n");

    // 下一步提示
    if (completed_positions < 6) {
        rt_kprintf("| Next: ");
        for (int i = 0; i < 6; i++) {
            if (!ctx->position_flags[i]) {
                rt_kprintf("Place sensor in %s position and keep steady", pos_names[i]);
                break;
            }
        }
        rt_kprintf(" |\n");
    } else {
        rt_kprintf("| All positions completed! Processing calibration data... |\n");
    }

    rt_kprintf("+----------------------------------------------------------+\n");
}

rt_err_t accel_calib_run(accel_calib_ctx_t* ctx)
{
    if (ctx == RT_NULL) {
        return -RT_EINVAL;
    }

    rt_kprintf("Starting accelerometer calibration...\n");
    rt_kprintf("Please position the sensor UP and wait 5 seconds...\n");
    rt_thread_mdelay(5000);

    ctx->result.status = CALIB_STATUS_RUNNING;

    calibration_initialize();

    print_calibration_progress_box(ctx, RT_FALSE);

    uint32_t last_update_time = rt_tick_get();
    const uint32_t update_interval = rt_tick_from_millisecond(500); // 每 500ms 刷新
    rt_bool_t position_changed = RT_FALSE;

    while (ctx->result.status == CALIB_STATUS_RUNNING) {
        calib_detect_jitter(&ctx->jitter_detector);
        acc_position_t temp_pos = calib_detect_acc_position();

        if (!ctx->jitter_detector.has_jitter && temp_pos != ACC_POS_IDLE) {
            if (ctx->current_position != temp_pos) {
                ctx->current_position = temp_pos;
                position_changed = RT_TRUE;
            }

            if (ctx->sample_counts[ctx->current_position] < CALIB_COUNT_ACC) {
                imu_data_t imu_report;
                if (mcn_copy_from_hub(MCN_HUB(sensor_imu0_raw), &imu_report) != RT_EOK) {
                    rt_kprintf("Failed to get IMU data\n");
                    ctx->result.status = CALIB_STATUS_ERROR;
                    return -RT_ERROR;
                }

                double next_v[9], next_p[81];
                ellipsoid_fit_step(imu_report.acc_B_mDs2[0],
                                   imu_report.acc_B_mDs2[1],
                                   imu_report.acc_B_mDs2[2],
                                   ctx->kalman_v,
                                   ctx->kalman_p,
                                   0.001,
                                   next_v,
                                   next_p);

                for (uint8_t i = 0; i < 9; i++) ctx->kalman_v[i] = next_v[i];
                for (uint8_t i = 0; i < 81; i++) ctx->kalman_p[i] = next_p[i];

                ctx->sample_counts[ctx->current_position]++;
            } else {
                if (!ctx->position_flags[ctx->current_position]) {
                    ctx->position_flags[ctx->current_position] = 1;
                    position_changed = RT_TRUE;
                }
            }

            // 刷新显示
            if ((rt_tick_get() - last_update_time > update_interval) || position_changed) {
                print_calibration_progress_box(ctx, RT_TRUE);
                last_update_time = rt_tick_get();
                position_changed = RT_FALSE;
            }

            // 检查是否完成
            uint8_t all_complete = 1;
            for (uint8_t i = 0; i < 6; i++) {
                if (!ctx->position_flags[i]) {
                    all_complete = 0;
                    break;
                }
            }

            if (all_complete) {
                ctx->result.status = CALIB_STATUS_COMPLETE;
                break;
            }
        }

        rt_thread_mdelay(THREAD_DELAY_MS);
    }

    return RT_EOK;
}


rt_err_t accel_calib_finish(accel_calib_ctx_t* ctx)
{
    if (ctx == RT_NULL || ctx->result.status != CALIB_STATUS_COMPLETE) {
        return -RT_ERROR;
    }

    // Solve calibration using ellipsoid fit
    creal_T transform_matrix[9];
    double temp_u[9];
    creal_T radii[3];

    // 使用临时 double 数组来接收 bias
    double temp_bias[3];

    ellipsoid_fit_solve(ctx->kalman_v,
                       transform_matrix,
                       temp_bias,  // 使用 double 数组
                       temp_u,
                       radii);

    // 将 double bias 转换为 float
    for (int i = 0; i < 3; i++) {
        ctx->result.bias[i] = (float)temp_bias[i];
    }

    // Extract real parts of transformation matrix
    for (uint8_t i = 0; i < 9; i++) {
        ctx->result.scale_matrix[i] = (float)transform_matrix[i].re;
    }

    // Save parameters
    rt_err_t ret = calib_save_parameters("ACC0", &ctx->result);
    if (ret != RT_EOK) {
        ctx->result.status = CALIB_STATUS_ERROR;
        rt_kprintf("Failed to save accelerometer calibration parameters\n");
        return ret;
    }

    // Print final results
    rt_kprintf("\n+============================================================+\n");
    rt_kprintf("|          Accelerometer Calibration Complete!              |\n");
    rt_kprintf("+============================================================+\n");

    calib_print_result(&ctx->result);

    rt_kprintf("Calibration parameters saved successfully!\n");

    return RT_EOK;
}

// 添加状态获取函数
calib_status_t accel_calib_get_status(accel_calib_ctx_t* ctx)
{
    if (ctx == RT_NULL) {
        return CALIB_STATUS_ERROR;
    }
    return ctx->result.status;
}

// 添加进度获取函数
rt_err_t accel_calib_get_progress(accel_calib_ctx_t* ctx, uint8_t* completed_positions, uint8_t* total_positions)
{
    if (ctx == RT_NULL || completed_positions == RT_NULL || total_positions == RT_NULL) {
        return -RT_EINVAL;
    }

    *total_positions = 6;
    *completed_positions = 0;

    for (int i = 0; i < 6; i++) {
        if (ctx->position_flags[i]) {
            (*completed_positions)++;
        }
    }

    return RT_EOK;
}

// 添加状态打印函数
void accel_calib_print_status(accel_calib_ctx_t* ctx)
{
    if (ctx == RT_NULL) {
        rt_kprintf("Invalid accelerometer calibration context\n");
        return;
    }

    print_calibration_progress_box(ctx, RT_FALSE);
}