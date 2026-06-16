//
// Created by PC on 2025/9/26.
//
/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2025-05-04     PC       the first version
 */
#include "ist8310.h"
#include "rtthread.h"
#include <rtdevice.h>
#include "HAL/mag/dev_mag.h"

// #define DRV_DBG(...)                   console_printf(__VA_ARGS__)
#define DRV_DBG(...)

#define IST8310_I2C_ADDR 0x0E

#define REG_WHOAMI       0x00
#define REG_STAT1        0x02
#define REG_DATA_OUT_X_L 0x03
#define REG_DATA_OUT_X_H 0x04
#define REG_DATA_OUT_Y_L 0x05
#define REG_DATA_OUT_Y_H 0x06
#define REG_DATA_OUT_Z_L 0x07
#define REG_DATA_OUT_Z_H 0x08
#define REG_STAT2        0x09
#define REG_CTRL1        0x0a
#define REG_CTRL2        0x0b
#define REG_TEMP_L       0x1c
#define REG_TEMP_H       0x1d
#define REG_CTRL3        0x41
#define REG_CTRL4        0x42

#define CTRL1_ODR_SINGLE 0x01 /* Single measurement mode */
#define CTRL1_ODR_10_HZ  0x03
#define CTRL1_ODR_20_HZ  0x05
#define CTRL1_ODR_50_HZ  0x07
#define CTRL1_ODR_100_HZ 0x06
#define CTRL1_ODR_200_HZ 0x0B

#define CTRL2_SRST 0x01 /* Software reset */

#define CTRL3_SAMPLEAVG_16 0x24 /* Sample Averaging 16 */
#define CTRL3_SAMPLEAVG_8  0x1b /* Sample Averaging 8 */
#define CTRL3_SAMPLEAVG_4  0x12 /* Sample Averaging 4 */
#define CTRL3_SAMPLEAVG_2  0x09 /* Sample Averaging 2 */
#define CTRL4_SRPD         0xC0 /* Set Reset Pulse Duration */

#define IST8310_DEVICE_ID      0x10
#define IST8310_SCALE_TO_GAUSS 0.003f

#define IST8310_CONFIG_DEFAULT                              \
    {                                                       \
        100,                /* 100hz sample rate */         \
            50,             /* 16 times average */          \
            MAG_RANGE_16GA, /* xy +-16guess, z +-25guess */ \
    }

//static mag_i2c_device_t mag_dev;
static float _range_scale = IST8310_SCALE_TO_GAUSS;

rt_weak void ist8310_user_calibrate(float data[3]);

/* Re-implement this function to define customized rotation */
rt_weak void ist8310_rotate_to_frd(float* data)
{
    /* do nothing */
}

rt_err_t ist8310_write_reg(ist8310_device_t *dev, uint8_t reg, uint8_t val)
{
    rt_size_t ret;
    rt_uint8_t buffer[2];
    struct rt_i2c_msg msgs;
    buffer[0] = reg;
    buffer[1] = val;

    msgs.addr  =dev->slave_addr;  // 从设备地址
    msgs.flags = RT_I2C_WR;
    msgs.buf = buffer;
    msgs.len = 2;

    ret = rt_i2c_transfer(dev->i2c, &msgs, 1);
    return ret == 1 ? RT_EOK : RT_ERROR;
}

rt_err_t ist8310_read_regs(ist8310_device_t *dev, uint8_t reg, uint8_t* buffer, uint16_t count)
{
    rt_size_t ret;
    struct rt_i2c_msg msgs[2];
//    struct rt_i2c_device* i2c_device = (struct rt_i2c_device*)i2c_dev;

    msgs[0].addr  = dev->slave_addr;  // 从设备地址
    msgs[0].flags = RT_I2C_WR;
    msgs[0].buf = &reg;
    msgs[0].len = 1;

    msgs[1].addr  = dev->slave_addr;  // 从设备地址
    msgs[1].flags = RT_I2C_RD;
    msgs[1].buf = buffer;
    msgs[1].len = count;

    ret = rt_i2c_transfer(dev->i2c, msgs, 2);

    return ret == 2 ? RT_EOK : RT_ERROR;
}

rt_err_t ist8310_read_reg(ist8310_device_t *dev, uint8_t reg, uint8_t* buffer)
{


    rt_size_t ret;
    struct rt_i2c_msg msgs[2];
//    struct rt_i2c_device* i2c_device = (struct rt_i2c_device*)i2c_dev;

    msgs[0].addr  = dev->slave_addr;  // 从设备地址
    msgs[0].flags = RT_I2C_WR;
    msgs[0].buf = &reg;
    msgs[0].len = 1;

    msgs[1].addr  = dev->slave_addr;  // 从设备地址
    msgs[1].flags = RT_I2C_RD ;
    msgs[1].buf = buffer;
    msgs[1].len = 1;

    ret = rt_i2c_transfer(dev->i2c, msgs, 2);

    return ret == 2 ? RT_EOK : RT_ERROR;
}


static rt_err_t ist8310_raw_measure(ist8310_device_t *dev,int16_t mag[3])
{
    uint8_t buffer[6];

    ist8310_read_regs(dev, REG_DATA_OUT_X_L, buffer, sizeof(buffer));


    /* swap the data */
    mag[0] = ((int16_t)buffer[1] << 8) | (int16_t)buffer[0];
    mag[1] = ((int16_t)buffer[3] << 8) | (int16_t)buffer[2];
    mag[2] = ((int16_t)buffer[5] << 8) | (int16_t)buffer[4];
    /* start next measurement */
    // RT_TRY(i2c_write_reg(i2c_dev, REG_CTRL1, CTRL1_ODR_SINGLE));

    return RT_EOK;
}

static rt_err_t ist83410_measure(ist8310_device_t *dev,float mag[3])
{
    int16_t raw[3];

    ist8310_raw_measure(dev,raw);

    mag[0] = _range_scale * raw[0];
    mag[1] = _range_scale * raw[1];
    mag[2] = _range_scale * raw[2];

    ist8310_rotate_to_frd(mag);

    if (ist8310_user_calibrate != RT_NULL) {
        /* do user defined calibration */
        ist8310_user_calibrate(mag);
    }

    return RT_EOK;
}

static rt_size_t ist8310_read(mag_dev_t *mag, rt_off_t pos, void* data, rt_size_t size)
{
    if (data == RT_NULL) {
        return 0;
    }
    ist8310_device_t *dev = (ist8310_device_t *)(mag->parent.user_data);

    if (ist83410_measure(dev,((float*)data)) != RT_EOK) {
        return 0;
    }

    return size;
}

const static struct mag_ops __mag_ops = {
    NULL,
    NULL,
    ist8310_read,
};

rt_err_t ist8310_init(const char *bus_name, rt_uint8_t addr,const char *mag_name){
    ist8310_device_t *dev = rt_calloc(1, sizeof(ist8310_device_t));
    if (!dev)
        return RT_NULL;
    dev->i2c = rt_i2c_bus_device_find(bus_name);
    if(!(dev->i2c))
        return RT_NULL;
    dev->slave_addr = addr;

    uint8_t device_id;

    uint8_t ret = ist8310_read_reg(dev, REG_WHOAMI, &device_id);
    if (device_id != IST8310_DEVICE_ID) {
        rt_kprintf("ret : %d,ist8310 unmatched id: 0x%x\n", ret,device_id);
        return RT_ERROR;
    }

    ist8310_write_reg(dev, REG_CTRL2, CTRL2_SRST);
    rt_thread_mdelay(10);
    /* configure control register 3 */
    ist8310_write_reg(dev, REG_CTRL3, CTRL3_SAMPLEAVG_16);

    /* configure control register 4 */
    ist8310_write_reg(dev, REG_CTRL4, CTRL4_SRPD);
    /* set output data rate */

    ist8310_write_reg(dev, REG_CTRL1, CTRL1_ODR_200_HZ);

    uint8_t reg = 0;
    ist8310_read_reg(dev, REG_CTRL1, &reg);

    static struct mag_device mag_dev = {
        .ops = &__mag_ops,
        .config = IST8310_CONFIG_DEFAULT,
        .bus_type = MAG_I2C_BUS_TYPE
    };
//    mag_dev_t mag_dev = rt_calloc(1, sizeof(struct mag_device));
//    mag_dev->bus_type = MAG_I2C_BUS_TYPE;


    hal_mag_register(&mag_dev, mag_name,RT_DEVICE_FLAG_RDWR, (void*)dev);



    return RT_EOK;

}

static int  ist8310(void)
{
    return ist8310_init(MAG_I2C_NAME, IST8310_I2C_ADDR, "mag0");
}

INIT_DEVICE_EXPORT(ist8310);