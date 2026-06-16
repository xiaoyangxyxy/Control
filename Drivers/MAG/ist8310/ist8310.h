//
// Created by PC on 2025/9/26.
//

#ifndef RTTHREAD_IST8310_H
#define RTTHREAD_IST8310_H

#ifdef __cplusplus
extern "C" {
#endif

#include <rtthread.h>
#include <rtdevice.h>
#include "dev_mag.h"
typedef struct {
    mag_dev_t mag_dev;
    struct rt_i2c_bus_device *i2c;
    rt_uint8_t slave_addr;
}ist8310_device_t;


// rt_err_t ist8310_init(const char *bus_name, rt_uint8_t addr,const char *sensor_name);

#ifdef __cplusplus
}
#endif
#endif //RTTHREAD_IST8310_H