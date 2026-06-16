//
// Created by PC on 2025/11/21.
//

#ifndef RTTHREAD_INA266_H
#define RTTHREAD_INA266_H

#ifdef __cplusplus
extern "C" {
#endif
#include <rtthread.h>
#include <rtdevice.h>
#include "hal/SENSOR/dev_sensor.h"

#define INA226_ADDR_DEFAULT        (0x45)   // 默认7位地址
#define INA226_REG_CONFIG          (0x00)
#define INA226_REG_SHUNT_VOLTAGE   (0x01)
#define INA226_REG_BUS_VOLTAGE     (0x02)
#define INA226_REG_POWER           (0x03)
#define INA226_REG_CURRENT         (0x04)
#define INA226_REG_CALIBRATION     (0x05)

struct ina226_device {
    struct sensor_device parent;      /* 直接继承 sensor_device */
    struct rt_i2c_bus_device *i2c;
    rt_uint8_t addr;
};

typedef struct ina226_device *ina226_device_t;

sensor_device_t ina226_register(const char *bus_name, rt_uint8_t addr, const char *sensor_name);
//rt_err_t ina226_read_voltage(ina226_device_t dev, float *voltage_v);
//rt_err_t ina226_read_current(ina226_device_t dev, float *current_a);
//rt_err_t ina226_read_power(ina226_device_t dev, float *power_w);

#ifdef __cplusplus
}
#endif
#endif //RTTHREAD_INA266_H