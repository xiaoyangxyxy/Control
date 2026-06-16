#ifndef SHT30_H
#define SHT30_H

#include <rtthread.h>
#include <rtdevice.h>
#include "hal/SENSOR/dev_sensor.h"  // 复用现有的 sensor框架接口

#define SHT30_ADDR_DEFAULT  0x44  // ADDR pin connected to logic low
#define SHT30_ADDR_ALT      0x45  // ADDR pin connected to logic high

/* 常用命令 */
#define SHT30_CMD_MEAS_CLOCKSTR_H   0x2C06
#define SHT30_CMD_MEAS_CLOCKSTR_M   0x2C0D
#define SHT30_CMD_MEAS_CLOCKSTR_L   0x2C10
#define SHT30_CMD_MEAS_POLLING_H    0x2400
#define SHT30_CMD_MEAS_POLLING_M    0x240B
#define SHT30_CMD_MEAS_POLLING_L    0x2416
#define SHT30_CMD_SOFT_RESET        0x30A2

struct sht30_device
{
    struct sensor_device parent;
    struct rt_i2c_bus_device *i2c;
    rt_uint8_t addr;
};

typedef struct sht30_device *sht30_device_t;

sensor_device_t sht30_register(const char *bus_name, rt_uint8_t addr, const char *sensor_name);

#endif

