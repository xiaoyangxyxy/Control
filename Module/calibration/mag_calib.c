/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "mag_calib.h"
#include "sensor_calib_common.h"

MCN_DECLARE(sensor_mag0_raw);
MCN_DECLARE(sensor_imu0_raw);
// 清除屏幕行数的函数
static void clear_screen_lines(int lines)
{
    for (int i = 0; i < lines; i++) {
        rt_kprintf("\033[1A\033[K");
    }
}

static void print_mag_calibration_progress(mag_calib_ctx_t* ctx, rt_bool_t is_update)
{
    const char* pos_names[] = {"DOWN ", "FRONT", "LEFT ", "UP   ", "BACK ", "RIGHT"};
    const char* status_text[] = {"IDLE", "DETECTING", "COLLECTING", "COMPLETE"};

    // 如果是更新，清除之前的显示（15行）
    if (is_update) {
        clear_screen_lines(16);
    }

    rt_kprintf("+----------------------------------------------------------+\n");
    rt_kprintf("|                Magnetometer Calibration                 |\n");
    rt_kprintf("+----------------------------------------------------------+\n");

    for (int i = 0; i < 6; i++) {
        char status_char = ' ';
        const char* status_str = "PENDING";

        if (ctx->position_flags[i]) {
            status_char = '*';
            status_str = "DONE   ";
        } else if (ctx->current_position == i) {
            status_char = '>';
            status_str = "ACTIVE ";
        }

        rt_kprintf("| %c %s: %-7s                                     |\n",
                   status_char, pos_names[i], status_str);
    }

    rt_kprintf("+----------------------------------------------------------+\n");

    // 计算完成的位置数
    uint8_t completed = 0;
    for (int i = 0; i < 6; i++) {
        if (ctx->position_flags[i]) completed++;
    }

    rt_kprintf("| Progress: %d/6 positions completed                      |\n", completed);
    rt_kprintf("| Status: %s                                          |\n",
               ctx->status < 4 ? status_text[ctx->status] : "UNKNOWN");

    if (ctx->current_position != ACC_POS_IDLE) {
        rt_kprintf("| Current: %s - Rotate around this axis               |\n",
                   pos_names[ctx->current_position]);
    } else {
        rt_kprintf("| Current: Place sensor in required position              |\n");
    }

    rt_kprintf("| Samples: %4d/%d collected                            |\n",
               ctx->sample_count, CALIB_COUNT_MAG);
    rt_kprintf("+----------------------------------------------------------+\n");

    // 提示信息
    if (completed < 6) {
        rt_kprintf("Instruction: Rotate device around the detected axis\n");
    } else {
        rt_kprintf("All rotations completed! Processing calibration...\n");
    }
}

rt_err_t mag_calib_init(mag_calib_ctx_t* ctx)
{
    if (ctx == RT_NULL) {
        return -RT_EINVAL;
    }

    rt_memset(ctx, 0, sizeof(mag_calib_ctx_t));
    rt_strncpy(ctx->result.sensor_name, "Magnetometer", sizeof(ctx->result.sensor_name));
    ctx->result.status = CALIB_STATUS_IDLE;
    ctx->current_position = ACC_POS_IDLE;

    // 初始化Kalman参数
    calib_init_kalman_parameters(ctx->kalman_p, ctx->kalman_v, 1); // 1 for magnetometer

    rt_kprintf("=== Magnetometer Calibration Started ===\n");
    rt_kprintf("You need to rotate the device in 6 different orientations.\n");
    rt_kprintf("Follow the on-screen instructions.\n");
    rt_thread_mdelay(2000);

    return RT_EOK;
}

rt_err_t mag_calib_run(mag_calib_ctx_t* ctx)
{
    if (ctx == RT_NULL) {
        return -RT_EINVAL;
    }

    ctx->result.status = CALIB_STATUS_RUNNING;
    calibration_initialize();
    ctx->status = 1; // DETECTING状态

    // 初始显示
    print_mag_calibration_progress(ctx, RT_FALSE);

    uint32_t last_update_time = rt_tick_get();
    const uint32_t update_interval = rt_tick_from_millisecond(1000);
    while (ctx->result.status == CALIB_STATUS_RUNNING) {
        switch (ctx->status) {
        case 1: { // DETECTING - 检测位置
            acc_position_t temp_pos = calib_detect_acc_position();

            // 检查每个需要的位置
            if (temp_pos == ACC_POS_DOWN && !ctx->position_flags[0]) {
                ctx->current_position = 0; // DOWN
                ctx->sample_count = 0;
                ctx->status = 2; // COLLECTING
            } else if (temp_pos == ACC_POS_FRONT && !ctx->position_flags[1]) {
                ctx->current_position = 1; // FRONT
                ctx->sample_count = 0;
                ctx->status = 2;
            } else if (temp_pos == ACC_POS_LEFT && !ctx->position_flags[2]) {
                ctx->current_position = 2; // LEFT
                ctx->sample_count = 0;
                ctx->status = 2;
            } else if (temp_pos == ACC_POS_UP && !ctx->position_flags[3]) {
                ctx->current_position = 3; // UP
                ctx->sample_count = 0;
                ctx->status = 2;
            } else if (temp_pos == ACC_POS_BACK && !ctx->position_flags[4]) {
                ctx->current_position = 4; // BACK
                ctx->sample_count = 0;
                ctx->status = 2;
            } else if (temp_pos == ACC_POS_RIGHT && !ctx->position_flags[5]) {
                ctx->current_position = 5; // RIGHT
                ctx->sample_count = 0;
                ctx->status = 2;
            }
        } break;

        case 2: { // COLLECTING - 收集数据
            imu_data_t imu_report;
            uint8_t should_collect = 0;

            if (mcn_copy_from_hub(MCN_HUB(sensor_imu0_raw), &imu_report) != RT_EOK) {
                ctx->result.status = CALIB_STATUS_ERROR;
                return -RT_ERROR;
            }

            // 检查是否在旋转 - 根据当前位置检查对应轴的旋转
            switch (ctx->current_position) {
                case 0: // DOWN
                case 3: // UP
                    if (fabsf(imu_report.gyr_B_radDs[2]) >= GYR_ROTAT_THRESHOLD) {
                        should_collect = 1;
                    }
                    break;
                case 1: // FRONT
                case 4: // BACK
                    if (fabsf(imu_report.gyr_B_radDs[0]) >= GYR_ROTAT_THRESHOLD) {
                        should_collect = 1;
                    }
                    break;
                case 2: // LEFT
                case 5: // RIGHT
                    if (fabsf(imu_report.gyr_B_radDs[1]) >= GYR_ROTAT_THRESHOLD) {
                        should_collect = 1;
                    }
                    break;
            }

            if (should_collect) {
                mag_data_t mag_report;

                if (mcn_copy_from_hub(MCN_HUB(sensor_mag0_raw), &mag_report) != RT_EOK) {
                    ctx->result.status = CALIB_STATUS_ERROR;
                    return -RT_ERROR;
                }

                // 执行椭球拟合步骤
                double next_v[9], next_p[81];
                ellipsoid_fit_step(mag_report.mag_B_gauss[0],
                                 mag_report.mag_B_gauss[1],
                                 mag_report.mag_B_gauss[2],
                                 ctx->kalman_v,
                                 ctx->kalman_p,
                                 0.001,
                                 next_v,
                                 next_p);

                // 更新Kalman参数
                for (uint8_t i = 0; i < 9; i++) {
                    ctx->kalman_v[i] = next_v[i];
                }

                for (uint8_t i = 0; i < 81; i++) {
                    ctx->kalman_p[i] = next_p[i];
                }

                if (++ctx->sample_count >= CALIB_COUNT_MAG) {
                    ctx->position_flags[ctx->current_position] = 1;

                    // 检查是否所有位置都完成
                    uint8_t all_done = 1;
                    for (int i = 0; i < 6; i++) {
                        if (!ctx->position_flags[i]) {
                            all_done = 0;
                            break;
                        }
                    }

                    if (all_done) {
                        ctx->status = 3; // COMPLETE
                        ctx->result.status = CALIB_STATUS_COMPLETE;
                        break;
                    } else {
                        ctx->status = 1; // 回到DETECTING状态
                        ctx->current_position = ACC_POS_IDLE;
                    }
                }
            }
        } break;

        default:
            break;
        }

        // 定时或事件触发更新显示
        if (rt_tick_get() - last_update_time > update_interval ) {
            print_mag_calibration_progress(ctx, RT_TRUE);
            last_update_time = rt_tick_get();
        }
        rt_thread_mdelay(THREAD_DELAY_MS);
    }
    // 最终更新显示
    print_mag_calibration_progress(ctx, RT_TRUE);

    return RT_EOK;
}

rt_err_t mag_calib_finish(mag_calib_ctx_t* ctx)
{
    if (ctx == RT_NULL || ctx->result.status != CALIB_STATUS_COMPLETE) {
        return -RT_ERROR;
    }

    // 解算校准结果
    creal_T transform_matrix[9];
    double temp_u[9];
    creal_T radii[3];
    double temp_bias[3];

    ellipsoid_fit_solve(ctx->kalman_v,
                       transform_matrix,
                       temp_bias,
                       temp_u,
                       radii);

    // 转换结果
    for (int i = 0; i < 3; i++) {
        ctx->result.bias[i] = (float)temp_bias[i];
    }

    for (uint8_t i = 0; i < 9; i++) {
        ctx->result.scale_matrix[i] = transform_matrix[i].re;
    }

    // 保存参数
    rt_err_t ret = calib_save_parameters("MAG0", &ctx->result);
    if (ret != RT_EOK) {
        ctx->result.status = CALIB_STATUS_ERROR;
        return ret;
    }

    // 打印结果
    rt_kprintf("\n");
    rt_kprintf("+============================================================+\n");
    rt_kprintf("|            Magnetometer Calibration Complete!           |\n");
    rt_kprintf("+============================================================+\n");

    calib_print_result(&ctx->result);

    return RT_EOK;
}