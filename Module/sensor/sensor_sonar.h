//
// Created by PC on 2025/11/2.
//

#ifndef RTTHREAD_SENSOR_SONAR_H
#define RTTHREAD_SENSOR_SONAR_H
#ifdef __cplusplus
extern "C" {
#endif
#include "sensor_hub.h"

/* 设置测距偏移量（单位：m） */
void sensor_sonar_set_offset(sensor_sonar_t *sensor_sonar_dev, float offset);

/* 对测距结果进行偏移修正 */
void sensor_sonar_correct(sensor_sonar_t *sensor_sonar_dev, float src, float *dst);

/* 进行一次测距，返回测得距离（单位：m） */
rt_err_t sensor_sonar_measure(sensor_sonar_t *sensor_sonar_dev, float *buffer);

/* 初始化声纳传感器接口 */
sensor_sonar_t *sensor_sonar_init(const char *sonar_dev_name);

#ifdef __cplusplus
}
#endif
#endif //RTTHREAD_SENSOR_SONAR_H