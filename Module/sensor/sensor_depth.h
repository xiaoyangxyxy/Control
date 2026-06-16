//
// Created by PC on 2025/10/1.
//

#ifndef RTTHREAD_SENSOR_DEPTH_H
#define RTTHREAD_SENSOR_DEPTH_H
#ifdef __cplusplus
extern "C" {
#endif
#include "sensor_hub.h"

void sensor_depth_set_offset(sensor_depth_t *sensor_depth_dev, float offset);
void sensor_depth_correct(sensor_depth_t *sensor_depth_dev, float src, float *dst);
rt_err_t sensor_depth_measure(sensor_depth_t *sensor_depth_dev, float *buffer);
sensor_depth_t *sensor_depth_init(const char* depth_dev_name);

#ifdef __cplusplus
}
#endif
#endif //RTTHREAD_SENSOR_DEPTH_H