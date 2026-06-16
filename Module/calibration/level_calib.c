/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "level_calib.h"

MCN_DECLARE(ins_output);

// 清屏函数
static void clear_progress_display(void)
{
    for (int i = 0; i < 10; i++) {
        rt_kprintf("\033[1A\033[K");
    }
}

static void print_level_progress_box(level_calib_ctx_t* ctx, rt_bool_t is_update)
{
    if (is_update) {
        clear_progress_display();
    }

    uint32_t progress_percent = (ctx->sample_count * 100) / CALIB_COUNT_LEVEL;
    uint32_t progress_bar = (ctx->sample_count * 40) / CALIB_COUNT_LEVEL;

    char bar[41] = {0};
    for (int i = 0; i < 40; i++) {
        if (i < progress_bar) {
            bar[i] = '#';
        } else {
            bar[i] = '-';
        }
    }

    rt_kprintf("+----------------------------------------------------------+\n");
    rt_kprintf("|                Level Calibration Status                 |\n");
    rt_kprintf("+----------------------------------------------------------+\n");
    rt_kprintf("| Progress: [%s] %3d%% |\n", bar, progress_percent);
    rt_kprintf("| Samples:  %4d / %4d                                 |\n",
               ctx->sample_count, CALIB_COUNT_LEVEL);
    rt_kprintf("| Roll Offset:  %8.4f degrees                        |\n",
               ctx->roll_offset * 57.2958f); // 转换为度数
    rt_kprintf("| Pitch Offset: %8.4f degrees                        |\n",
               ctx->pitch_offset * 57.2958f);
    rt_kprintf("| Retries: %d                                             |\n",
               ctx->retry_count);
    rt_kprintf("| Status: Keep device level and stationary               |\n");
    rt_kprintf("+----------------------------------------------------------+\n");
}

rt_err_t level_calib_init(level_calib_ctx_t* ctx)
{
    rt_memset(ctx, 0, sizeof(level_calib_ctx_t));
    rt_strncpy(ctx->result.sensor_name, "Level", sizeof(ctx->result.sensor_name));
    ctx->result.status = CALIB_STATUS_IDLE;
    ctx->start_time = systime_now_ms();

    rt_kprintf("=== Level Calibration Started ===\n");
    rt_kprintf("Please place the device on a level surface.\n");
    rt_kprintf("Keep it stationary during calibration.\n");

    return RT_EOK;
}

rt_err_t level_calib_run(level_calib_ctx_t* ctx)
{
    ctx->result.status = CALIB_STATUS_RUNNING;

    float min_angle[2] = {10.0f, 10.0f};
    float max_angle[2] = {-10.0f, -10.0f};
    float roll_off_current, pitch_off_current;

    // 获取当前偏移值
    param_get_float("CALIB", "LEVEL_XOFF", &roll_off_current);
    param_get_float("CALIB", "LEVEL_YOFF", &pitch_off_current);

    if (ctx->sample_count == 0 && ctx->retry_count == 0) {
        min_angle[0] = min_angle[1] = 10.0f;
        max_angle[0] = max_angle[1] = -10.0f;
    }

    // 初始显示
    print_level_progress_box(ctx, RT_FALSE);

    uint32_t last_update_time = rt_tick_get();
    const uint32_t update_interval = rt_tick_from_millisecond(500);

    while (ctx->sample_count < CALIB_COUNT_LEVEL && ctx->result.status == CALIB_STATUS_RUNNING) {
        INS_Out_Bus ins_out;

        if (mcn_copy_from_hub(MCN_HUB(ins_output), &ins_out) == RT_EOK) {
            // 添加现有偏移
            ctx->roll_offset += (ins_out.phi + roll_off_current);
            ctx->pitch_offset += (ins_out.theta + pitch_off_current);
            ctx->sample_count++;

            // 记录最小/最大角度以检测抖动
            if (ins_out.phi < min_angle[0]) {
                min_angle[0] = ins_out.phi;
            }
            if (ins_out.phi > max_angle[0]) {
                max_angle[0] = ins_out.phi;
            }
            if (ins_out.theta < min_angle[1]) {
                min_angle[1] = ins_out.theta;
            }
            if (ins_out.theta > max_angle[1]) {
                max_angle[1] = ins_out.theta;
            }

            // 检测抖动
            if (max_angle[0] - min_angle[0] > LEVEL_JITTER_THRESHOLD ||
                max_angle[1] - min_angle[1] > LEVEL_JITTER_THRESHOLD) {
                // 检测到抖动，重置并重试
                ctx->retry_count++;
                if (ctx->retry_count > 10) {
                    rt_kprintf("Level calibration failed - too much movement detected\n");
                    ctx->result.status = CALIB_STATUS_ERROR;
                    return -RT_ERROR;
                } else {
                    rt_kprintf("Movement detected, restarting calibration (retry %d/10)\n", ctx->retry_count);
                    ctx->sample_count = 0;
                    ctx->start_time = systime_now_ms();
                    ctx->roll_offset = ctx->pitch_offset = 0.0f;
                    ctx->roll_offset = ctx->pitch_offset = 0.0f;
                    min_angle[0] = min_angle[1] = 10.0f;
                    max_angle[0] = max_angle[1] = -10.0f;
                }
            }

            // 定时更新显示
            if (rt_tick_get() - last_update_time > update_interval) {
                print_level_progress_box(ctx, RT_TRUE);
                last_update_time = rt_tick_get();
            }
        }

        rt_thread_mdelay(THREAD_DELAY_MS);
    }

    if (ctx->sample_count >= CALIB_COUNT_LEVEL) {
        ctx->result.status = CALIB_STATUS_COMPLETE;
    }

    return RT_EOK;
}

rt_err_t level_calib_finish(level_calib_ctx_t* ctx)
{
    if (ctx == RT_NULL || ctx->result.status != CALIB_STATUS_COMPLETE) {
        return -RT_ERROR;
    }

    // 计算平均偏移
    ctx->roll_offset /= ctx->sample_count;
    ctx->pitch_offset /= ctx->sample_count;

    // 检查偏移是否在合理范围内
    if (fabsf(ctx->roll_offset) > LEVEL_ANGLE_THRESHOLD) {
        rt_kprintf("Excessive roll angle detected: %.4f degrees\n",
                   ctx->roll_offset * 57.2958f);
        ctx->result.status = CALIB_STATUS_ERROR;
        return -RT_ERROR;
    } else if (fabsf(ctx->pitch_offset) > LEVEL_ANGLE_THRESHOLD) {
        rt_kprintf("Excessive pitch angle detected: %.4f degrees\n",
                   ctx->pitch_offset * 57.2958f);
        ctx->result.status = CALIB_STATUS_ERROR;
        return -RT_ERROR;
    }

    // 保存偏移值
    ctx->result.bias[0] = ctx->roll_offset;  // Roll offset
    ctx->result.bias[1] = ctx->pitch_offset; // Pitch offset
    ctx->result.bias[2] = 0.0f;              // Not used

    // 保存参数
    if (param_set_float("CALIB", "LEVEL_XOFF", ctx->roll_offset) != RT_EOK ||
        param_set_float("CALIB", "LEVEL_YOFF", ctx->pitch_offset) != RT_EOK) {
        rt_kprintf("Failed to save level calibration parameters\n");
        ctx->result.status = CALIB_STATUS_ERROR;
        return -RT_ERROR;
    }

    // 打印最终结果
    rt_kprintf("\n+============================================================+\n");
    rt_kprintf("|              Level Calibration Complete!                  |\n");
    rt_kprintf("+============================================================+\n");
    rt_kprintf("Roll Offset:  %.6f radians (%.4f degrees)\n",
               ctx->roll_offset, ctx->roll_offset * 57.2958f);
    rt_kprintf("Pitch Offset: %.6f radians (%.4f degrees)\n",
               ctx->pitch_offset, ctx->pitch_offset * 57.2958f);
    rt_kprintf("Level calibration parameters saved successfully!\n");

    return RT_EOK;
}