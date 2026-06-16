//
// Created by PC on 2025/10/1.
//

#ifndef RTTHREAD_SENSOR_CALIB_COMMON_H
#define RTTHREAD_SENSOR_CALIB_COMMON_H

#include <rtthread.h>
#include <rtdevice.h>
#include "module/sensor/sensor_hub.h"
#include "ins.h"
#include "module/sensor/sensor_mag.h"
#include "uMCN.h"
#include "calibration.h"
#include "param.h"
#include "systime.h"

// Calibration constants
#define CALIB_COUNT_GYR         200
#define CALIB_COUNT_ACC         200
#define CALIB_COUNT_MAG         200
#define CALIB_COUNT_LEVEL       200
#define ACC_THRESHOLD_MAX       8.8f
#define ACC_THRESHOLD_MIN       2.0f
#define GYR_ROTAT_THRESHOLD     0.5f
#define CALIB_TIME_INTERVAL     20
#define JITTER_THRESHOLD        0.8f
#define LEVEL_ANGLE_THRESHOLD   0.8f
#define LEVEL_JITTER_THRESHOLD  0.25f
#define PROGRESS_UPDATE_RATIO   10
#define JITTER_SAMPLE_COUNT     20
#define THREAD_DELAY_MS         10

// Calibration status
typedef enum {
    CALIB_STATUS_IDLE = 0,
    CALIB_STATUS_RUNNING,
    CALIB_STATUS_COMPLETE,
    CALIB_STATUS_ERROR
} calib_status_t;

// Accelerometer position enumeration
typedef enum {
    ACC_POS_UP = 0,
    ACC_POS_DOWN,
    ACC_POS_LEFT,
    ACC_POS_RIGHT,
    ACC_POS_FRONT,
    ACC_POS_BACK,
    ACC_POS_IDLE,
    ACC_POS_MAX
} acc_position_t;

// Common calibration result structure
typedef struct {
    float bias[3];
    float scale_matrix[9];
    calib_status_t status;
    char sensor_name[16];
} calib_result_t;

// Jitter detection context
typedef struct {
    float gyr_history[3];
    uint16_t sample_count;
    uint16_t jitter_count;
    uint8_t has_jitter;
} jitter_detect_t;

// Function prototypes
rt_err_t calib_save_parameters(const char* sensor_prefix, const calib_result_t* result);
void calib_print_result(const calib_result_t* result);
void calib_init_kalman_parameters(double* p_matrix, double* v_vector, uint8_t sensor_type);
acc_position_t calib_detect_acc_position(void);
void calib_detect_jitter(jitter_detect_t* jitter_ctx);
void calib_report_progress(const char* sensor_name, uint32_t current, uint32_t total);

#endif //RTTHREAD_SENSOR_CALIB_COMMON_H