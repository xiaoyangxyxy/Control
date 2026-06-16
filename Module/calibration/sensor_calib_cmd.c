/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2025-10-01     Refactor     New sensor calibration command interface
 */

#include "sensor_calib_common.h"
#include "gyro_calib.h"
#include "accel_calib.h"
#include "mag_calib.h"
#include "level_calib.h"

static void show_usage(const char* cmd_name)
{
    rt_kprintf("Sensor Calibration Tool\n");
    rt_kprintf("Usage: %s <command> [options]\n\n", cmd_name);
    rt_kprintf("Commands:\n");
    rt_kprintf("  gyro     - Calibrate gyroscope\n");
    rt_kprintf("  accel    - Calibrate accelerometer\n");
    rt_kprintf("  mag      - Calibrate magnetometer\n");
    rt_kprintf("  level    - Calibrate level (horizon)\n");
    rt_kprintf("  all      - Calibrate all sensors\n");
    rt_kprintf("  status   - Show calibration status\n");
    rt_kprintf("  help     - Show this help message\n");
    rt_kprintf("\nExamples:\n");
    rt_kprintf("  %s gyro\n", cmd_name);
    rt_kprintf("  %s accel\n", cmd_name);
    rt_kprintf("  %s all\n", cmd_name);
}

static rt_err_t run_gyro_calibration(void)
{
    gyro_calib_ctx_t gyro_ctx;
    rt_err_t ret;

    ret = gyro_calib_init(&gyro_ctx);
    if (ret != RT_EOK) return ret;

    ret = gyro_calib_run(&gyro_ctx);
    if (ret != RT_EOK) return ret;

    return gyro_calib_finish(&gyro_ctx);
}

static rt_err_t run_accel_calibration(void)
{
    accel_calib_ctx_t accel_ctx;
    rt_err_t ret;

    ret = accel_calib_init(&accel_ctx);
    if (ret != RT_EOK) return ret;

    ret = accel_calib_run(&accel_ctx);
    if (ret != RT_EOK) return ret;

    return accel_calib_finish(&accel_ctx);
}

static rt_err_t run_mag_calibration(void)
{
    mag_calib_ctx_t mag_ctx;
    rt_err_t ret;

    ret = mag_calib_init(&mag_ctx);
    if (ret != RT_EOK) return ret;

    ret = mag_calib_run(&mag_ctx);
    if (ret != RT_EOK) return ret;

    return mag_calib_finish(&mag_ctx);
}
static rt_err_t run_level_calibration(void)
{
    level_calib_ctx_t level_ctx;
    rt_err_t ret;

    ret = level_calib_init(&level_ctx);
    if (ret != RT_EOK) return ret;

    ret = level_calib_run(&level_ctx);
    if (ret != RT_EOK) return ret;

    return level_calib_finish(&level_ctx);
}
static rt_err_t run_all_calibrations(void)
{
    rt_kprintf("=== Starting Complete Sensor Calibration ===\n");

    rt_err_t ret;

    // 1. Gyroscope calibration
    rt_kprintf("\n1/4: Starting gyroscope calibration...\n");
    ret = run_gyro_calibration();
    if (ret != RT_EOK) {
        rt_kprintf("Gyroscope calibration failed!\n");
        return ret;
    }

    // 2. Accelerometer calibration
    rt_kprintf("\n2/4: Starting accelerometer calibration...\n");
    ret = run_accel_calibration();
    if (ret != RT_EOK) {
        rt_kprintf("Accelerometer calibration failed!\n");
        return ret;
    }
    // 3. Magnetometer calibration
    rt_kprintf("\n3/4: Starting magnetometer calibration...\n");
    ret = run_mag_calibration();
    if (ret != RT_EOK) {
        rt_kprintf("Magnetometer calibration failed!\n");
        return ret;
    }
    // 4. Level calibration
    rt_kprintf("\n4/4: Starting level calibration...\n");
    ret = run_level_calibration();
    if (ret != RT_EOK) {
        rt_kprintf("Level calibration failed!\n");
        return ret;
    }

    // Add magnetometer and level calibrations here...

    rt_kprintf("\n=== All Sensor Calibrations Complete ===\n");
    return RT_EOK;
}

int sensor_calib(int argc, char** argv)
{
    if (argc < 2) {
        show_usage(argv[0]);
        return -1;
    }

    const char* command = argv[1];
    rt_err_t result = RT_EOK;

    if (rt_strcmp(command, "gyro") == 0) {
        result = run_gyro_calibration();
    }
    else if (rt_strcmp(command, "accel") == 0) {
        result = run_accel_calibration();
    }
    else if (rt_strcmp(command, "mag") == 0) {
        result = run_mag_calibration();
    }
    else if (rt_strcmp(command, "level") == 0) {
        result = run_level_calibration();
    }
    else if (rt_strcmp(command, "all") == 0) {
        result = run_all_calibrations();
    }
    else if (rt_strcmp(command, "status") == 0) {
        rt_kprintf("Calibration status check not implemented yet.\n");
        result = -RT_ERROR;
    }
    else if (rt_strcmp(command, "help") == 0) {
        show_usage(argv[0]);
    }
    else {
        rt_kprintf("Unknown command: %s\n", command);
        show_usage(argv[0]);
        return -1;
    }

    if (result == RT_EOK) {
        rt_kprintf("Command executed successfully!\n");
    } else {
        rt_kprintf("Command failed with error code: %d\n", result);
    }

    return result;
}

MSH_CMD_EXPORT(sensor_calib, "Sensor calibration tool - gyro/accel/mag/level/all/status/help");