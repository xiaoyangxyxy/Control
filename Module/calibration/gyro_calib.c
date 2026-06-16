/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "gyro_calib.h"

MCN_DECLARE(sensor_imu0_raw);

// 清屏函数
static void clear_screen_lines(uint8_t lines)
{
    rt_kprintf("\033[%dA", lines);
    rt_kprintf("\033[0J");
}

static void print_gyro_calibration_progress(gyro_calib_ctx_t* ctx, rt_bool_t is_update)
{
    // 如果是更新显示，先清除之前的内容
    if (is_update) {
        clear_screen_lines(8);  // 清除进度框的行数
    }

    uint32_t progress_percent = (ctx->sample_count * 100) / CALIB_COUNT_GYR;
    uint32_t progress_bar_length = (ctx->sample_count * 40) / CALIB_COUNT_GYR;

    rt_kprintf("+----------------------------------------------------------+\n");
    rt_kprintf("|                Gyroscope Calibration Status             |\n");
    rt_kprintf("+----------------------------------------------------------+\n");

    // 创建进度条
    char progress_bar[41] = {0};
    for (int i = 0; i < 40; i++) {
        if (i < progress_bar_length) {
            progress_bar[i] = '#';
        } else {
            progress_bar[i] = '.';
        }
    }

    rt_kprintf("| Progress: [%s] %3d%% |\n", progress_bar, progress_percent);
    rt_kprintf("| Samples:  %4d / %4d                                   |\n",
               ctx->sample_count, CALIB_COUNT_GYR);

    if (ctx->jitter_detector.has_jitter) {
        rt_kprintf("| WARNING: Movement detected! Keep device stationary!     |\n");
    } else {
        rt_kprintf("| Status: Device stable - collecting data...              |\n");
    }

    rt_kprintf("+----------------------------------------------------------+\n");

    if (ctx->sample_count < CALIB_COUNT_GYR) {
        uint32_t estimated_time = (CALIB_COUNT_GYR - ctx->sample_count) * THREAD_DELAY_MS / 1000;
        rt_kprintf("Estimated time remaining: %d seconds\n", estimated_time);
    } else {
        rt_kprintf("Data collection complete! Processing results...\n");
    }
}

rt_err_t gyro_calib_init(gyro_calib_ctx_t* ctx)
{
    rt_memset(ctx, 0, sizeof(gyro_calib_ctx_t));
    rt_strncpy(ctx->result.sensor_name, "GYRO", sizeof(ctx->result.sensor_name));
    ctx->result.status = CALIB_STATUS_IDLE;

    rt_kprintf("=== Gyroscope Calibration Started ===\n");
    rt_kprintf("Please keep the device stationary during calibration.\n");
    rt_kprintf("Calibration will take approximately %d seconds.\n\n",
               (CALIB_COUNT_GYR * THREAD_DELAY_MS) / 1000);

    return RT_EOK;
}

rt_err_t gyro_calib_run(gyro_calib_ctx_t* ctx)
{
    ctx->result.status = CALIB_STATUS_RUNNING;

    // 初始显示进度
    print_gyro_calibration_progress(ctx, RT_FALSE);

    uint32_t last_update_time = rt_tick_get();
    const uint32_t update_interval = rt_tick_from_millisecond(500); // 每500ms更新一次

    while (ctx->sample_count < CALIB_COUNT_GYR) {
        imu_data_t imu_data;

        if (mcn_copy_from_hub(MCN_HUB(sensor_imu0_raw), &imu_data) != RT_EOK) {
            ctx->result.status = CALIB_STATUS_ERROR;
            return -RT_ERROR;
        }

        // 检测抖动
        calib_detect_jitter(&ctx->jitter_detector);

        // Accumulate samples
        for (int i = 0; i < 3; i++) {
            ctx->sum[i] += imu_data.gyr_B_radDs[i];
        }

        ctx->sample_count++;

        // 定时更新进度显示
        if (rt_tick_get() - last_update_time > update_interval) {
            print_gyro_calibration_progress(ctx, RT_TRUE);
            last_update_time = rt_tick_get();
        }

        rt_thread_mdelay(THREAD_DELAY_MS);
    }

    // 最终更新进度显示
    print_gyro_calibration_progress(ctx, RT_TRUE);

    return RT_EOK;
}

rt_err_t gyro_calib_finish(gyro_calib_ctx_t* ctx)
{
    // Calculate bias
    for (int i = 0; i < 3; i++) {
        ctx->result.bias[i] = ctx->sum[i] / CALIB_COUNT_GYR;
    }

    ctx->result.status = CALIB_STATUS_COMPLETE;

    // Save parameters
    rt_err_t ret = calib_save_parameters("GYRO0", &ctx->result);
    if (ret != RT_EOK) {
        ctx->result.status = CALIB_STATUS_ERROR;
        return ret;
    }

    // Print final results
    rt_kprintf("\n");
    rt_kprintf("+============================================================+\n");
    rt_kprintf("|             Gyroscope Calibration Complete!               |\n");
    rt_kprintf("+============================================================+\n");

    calib_print_result(&ctx->result);
    
    return RT_EOK;
}