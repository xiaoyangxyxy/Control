//
// Created by PC on 2025/10/9.
//
//
// Created by PC on 2025/10/09.
// 电机 HAL 驱动注册层
//

#include "dev_motor.h"

/* 电机初始化函数 */
static rt_err_t hal_motor_init(struct rt_device *dev)
{
    rt_err_t ret = RT_EOK;
    RT_ASSERT(dev != RT_NULL);

    // motor_dev_t *motor = (motor_dev_t *)dev;

    /* 应用配置（如果底层实现了 motor_config） */
    // if (motor->ops && motor->ops->motor_config) {
    //     ret = motor->ops->motor_config(motor, &motor->config);
    // }

    return ret;
}

static rt_ssize_t hal_motor_write(struct rt_device *dev,
                                  rt_off_t pos,
                                  const void *buffer,
                                  rt_size_t size)
{
    rt_size_t wb = 0;
    RT_ASSERT(dev != RT_NULL);

    motor_dev_t *motor = (motor_dev_t *)dev;

    if (motor->ops && motor->ops->motor_write && size) {
        wb = motor->ops->motor_write(motor, pos, buffer, size);
    }

    return wb;
}

/* 电机读函数（例如读取转速、电流等） */
static rt_ssize_t hal_motor_read(struct rt_device *dev,
                                 rt_off_t pos,
                                 void *buffer,
                                 rt_size_t size)
{
    rt_size_t rb = 0;
    RT_ASSERT(dev != RT_NULL);

    motor_dev_t *motor = (motor_dev_t *)dev;

    if (motor->ops && motor->ops->motor_read && size) {
        rb = motor->ops->motor_read(motor, pos, buffer, size);
    }

    return rb;
}

/* 电机控制函数（例如启动、停止、设定速度） */
static rt_err_t hal_motor_control(struct rt_device *dev,
                                  int cmd,
                                  void *args)
{
    rt_err_t ret = RT_EOK;
    RT_ASSERT(dev != RT_NULL);

    motor_dev_t *motor = dev->user_data;

    if (motor->ops && motor->ops->motor_control) {
        ret = motor->ops->motor_control(motor, cmd, args);
    }

    return ret;
}

/**
 * @brief 注册一个电机设备
 *
 * @param motor 电机设备对象
 * @param name  设备名称（如 "fdcan_esc" 或 "dronecan_esc"）
 * @param flag  设备标志（RT_DEVICE_FLAG_RDWR 等）
 * @param user_data 用户自定义数据指针（例如 CAN 设备句柄）
 * @return rt_err_t  RT_EOK 表示成功
 */
rt_err_t hal_motor_register(motor_dev_t *motor, const char *name, rt_uint32_t flag, void *user_data)
{
    rt_err_t ret;
    struct rt_device *device;

    RT_ASSERT(motor != RT_NULL);

    device = &(motor->parent);

    /* 区分电机通信类型（可扩展） */
    if (motor->bus_type == MOTOR_TYPE_FDCAN_MOTOR)
        device->type = RT_Device_Class_CAN;
    else if (motor->bus_type == MOTOR_TYPE_DRONECAN_ESC)
        device->type = RT_Device_Class_Miscellaneous;
    else
        device->type = RT_Device_Class_Miscellaneous;
    /* 绑定回调接口 */
    device->init = hal_motor_init;
    device->open = RT_NULL;
    device->close = RT_NULL;
    device->read = hal_motor_read;
    device->write = hal_motor_write;
    device->control = hal_motor_control;
    device->user_data = user_data;

    /* 注册到系统设备表中 */
    ret = rt_device_register(device, name, flag);
    if (ret != RT_EOK)
    {
        rt_kprintf("[FDCAN MOTOR] Register device %s failed, ret=%d\n", name, ret);
    }
    else
    {
        rt_kprintf("[FDCAN MOTOR] Register device %s success!\n", name);
    }
    return ret;
}
