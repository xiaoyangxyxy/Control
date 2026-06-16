//
// Created by PC on 2025/11/21.
//
#include "dev_sensor.h"

static rt_err_t sensor_init(rt_device_t dev)
{
    return RT_EOK;
}

static rt_err_t sensor_open(rt_device_t dev, rt_uint16_t oflag)
{
    return RT_EOK;
}

static rt_err_t sensor_close(rt_device_t dev)
{
    return RT_EOK;
}

static rt_ssize_t sensor_read(rt_device_t dev, rt_off_t pos, void *buffer, rt_size_t size)
{
    rt_ssize_t rb = 0;
    struct sensor_device *sdev = (struct sensor_device *)dev->user_data;
    if (sdev && sdev->ops && sdev->ops->read && size)
    {
        rt_size_t tmp = sdev->ops->read(sdev, pos, buffer, size);
        rb = (rt_ssize_t)tmp;
    }
    return rb;
}

static rt_err_t sensor_control(rt_device_t dev, int cmd, void *args)
{
    struct sensor_device *sdev;

    if (!dev || !dev->user_data)
        return -RT_ERROR;

    sdev = (struct sensor_device *)dev->user_data;

    /* 处理通用命令：获取设备类型 */
    if (cmd == SENSOR_CMD_GET_TYPE)
    {
        if (args == RT_NULL)
            return -RT_ERROR;
        /* 将类型写回调用者（以 int 形式返回） */
        *((int *)args) = (int)(sdev->type);
        return RT_EOK;
    }

    /* 若设备驱动实现了 control，则转发 */
    if (sdev->ops && sdev->ops->control)
    {
        return sdev->ops->control(sdev, cmd, args);
    }

    return -RT_ENOSYS;
}
rt_err_t hal_sensor_register(struct sensor_device *dev,
                             const char *name,
                             const struct sensor_ops *ops,
                             void *user_data)
{
    if (!dev || !name || !ops)
        return -RT_ERROR;

    dev->ops = ops;
    dev->user_data = user_data;

    dev->parent.type        = RT_Device_Class_Sensor;
    dev->parent.init        = sensor_init;
    dev->parent.open        = sensor_open;
    dev->parent.close       = sensor_close;
    dev->parent.read        = sensor_read;
    dev->parent.write       = RT_NULL;
    dev->parent.control     = sensor_control;
    dev->parent.user_data   = (void *)dev;

    /* 如果注册前没有设置类型，默认 UNKNOWN */
    if (dev->type == 0)
        dev->type = SENSOR_TYPE_UNKNOWN;

    return rt_device_register(&dev->parent, name, RT_DEVICE_FLAG_RDONLY);
}
