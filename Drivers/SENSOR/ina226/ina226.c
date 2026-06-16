//
// Created by PC on 2025/11/21.
//
#include "ina226.h"
#define INA226_CALIBRATION_VALUE   1677  /* 示例值，根据分流电阻与量程配置 */

/* I2C 寄存器读写辅助函数 */
static rt_err_t ina226_write_reg(ina226_device_t dev, rt_uint8_t reg, rt_uint16_t val)
{
    rt_uint8_t buf[3] = {reg, (rt_uint8_t)(val >> 8), (rt_uint8_t)(val & 0xFF)};
    return (rt_i2c_master_send(dev->i2c, dev->addr, RT_I2C_WR, buf, sizeof(buf)) == sizeof(buf)) ? RT_EOK : -RT_ERROR;
}

static rt_err_t ina226_read_reg(ina226_device_t dev, rt_uint8_t reg, rt_uint16_t *val)
{
    rt_uint8_t buf[2];

    if (rt_i2c_master_send(dev->i2c, dev->addr, RT_I2C_WR, &reg, 1) != 1)
        return -RT_ERROR;
    if (rt_i2c_master_recv(dev->i2c, dev->addr, RT_I2C_RD, buf, sizeof(buf)) != sizeof(buf))
        return -RT_ERROR;

    *val = ((rt_uint16_t)buf[0] << 8) | buf[1];
    return RT_EOK;
}

/* 读取单个物理量的内部工具函数 */
static rt_err_t ina226_read_bus_voltage(ina226_device_t dev, float *voltage_v)
{
    rt_uint16_t raw;
    if (ina226_read_reg(dev, INA226_REG_BUS_VOLTAGE, &raw) != RT_EOK)
        return -RT_ERROR;

    raw &= 0x7FFFU;                      /* 去掉溢出位 */
    *voltage_v = raw * 1.25e-3f;         /* 每 LSB 1.25 mV */
    return RT_EOK;
}

static rt_err_t ina226_read_current(ina226_device_t dev, float *current_a)
{
    rt_uint16_t raw;
    if (ina226_read_reg(dev, INA226_REG_CURRENT, &raw) != RT_EOK)
        return -RT_ERROR;

    /* 原始值为有符号，单位取决于校准值；此处示例按 0.00061035 A/LSB 计算 */
    *current_a = (rt_int16_t)raw * 0.00061035f;
    return RT_EOK;
}

static rt_err_t ina226_read_power(ina226_device_t dev, float *power_w)
{
    rt_uint16_t raw;
    if (ina226_read_reg(dev, INA226_REG_POWER, &raw) != RT_EOK)
        return -RT_ERROR;

    /* 功率寄存器 LSB = 25 * 电流 LSB，本例中约 25 * 0.00061035A * V -> W */
    *power_w = (float)raw * 0.00061035f * 25.0f;
    return RT_EOK;
}

/* sensor 框架的 read 回调：通过 buffer 返回通用电压/电流/功率结构体 */
static rt_size_t ina226_read_data(sensor_device_t sdev, rt_off_t pos, void *buffer, rt_size_t size)
{
    RT_UNUSED(pos);

    if (!sdev || !buffer)
        return 0;

    if (size < sizeof(sensor_volt_curr_data_t))
        return 0;

    /* sdev 实际上就是 &ina226_device->parent，user_data 指向 ina226_device */
    ina226_device_t ina_dev = (ina226_device_t)(sdev->user_data);
    if (!ina_dev)
        return 0;

    sensor_volt_curr_data_t *data = (sensor_volt_curr_data_t *)buffer;

    if (ina226_read_bus_voltage(ina_dev, &data->voltage) != RT_EOK)
        return 0;
    if (ina226_read_current(ina_dev, &data->current) != RT_EOK)
        return 0;
    if (ina226_read_power(ina_dev, &data->power) != RT_EOK)
        return 0;

    return sizeof(sensor_volt_curr_data_t);
}

static const struct sensor_ops ina226_ops =
{
    .read    = ina226_read_data,
    .control = RT_NULL,  /* 当前不使用 control，保留接口 */
};

/* 实际执行 INA226 初始化并注册为一个 sensor_device，read 返回 sensor_volt_curr_data_t */
sensor_device_t ina226_register(const char *bus_name, rt_uint8_t addr, const char *sensor_name)
{
    /* 分配并初始化带有 sensor_device parent 的 INA226 设备对象 */
    ina226_device_t dev = (ina226_device_t)rt_calloc(1, sizeof(struct ina226_device));
    if (!dev)
        return RT_NULL;

    dev->i2c = rt_i2c_bus_device_find(bus_name);
    if (!dev->i2c)
    {
        rt_kprintf("INA226: cannot find I2C bus %s\n", bus_name);
        rt_free(dev);
        return RT_NULL;
    }

    dev->addr = addr;

    /* 写入校准寄存器：实际应用需根据分流电阻与量程重新计算 */
    if (ina226_write_reg(dev, INA226_REG_CALIBRATION, INA226_CALIBRATION_VALUE) != RT_EOK)
    {
        rt_kprintf("INA226: write calibration failed\n");
        rt_free(dev);
        return RT_NULL;
    }

    /* 设置 parent 上的类型标记（可选） */
    dev->parent.type = SENSOR_TYPE_VOLT_CURR;

    /* 注册时：
       - dev 参数为 &ina226_device->parent
       - user_data 指向实际的 ina226_device 对象
     */
    if (hal_sensor_register(&dev->parent, sensor_name, &ina226_ops, dev) != RT_EOK)
    {
        rt_kprintf("INA226: register sensor %s failed\n", sensor_name);
        rt_free(dev);
        return RT_NULL;
    }

    return &dev->parent;
}
// todo : 在Kconfig添加配置项，允许用户选择是否启用 INA226 驱动，以及配置总线和地址等参数
/* 无参初始化函数，供设备阶段自动初始化使用 */
static int ina226_init(void)
{
    /* 这里可以根据你的实际硬件修改总线名、地址和设备名 */
    if (ina226_register("i2c2", INA226_ADDR_DEFAULT, "Power_Monitor") == RT_NULL)
    {
        rt_kprintf("INA226: init failed\n");
        return -RT_ERROR;
    }

    return 0;
}

/* 通过 RT-Thread 的设备初始化宏在设备阶段自动调用 ina226_init */
INIT_DEVICE_EXPORT(ina226_init);
