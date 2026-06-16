//
// Created by PC on 2025/9/26.
//

#include "dev_depth.h"   // 原来的 dev_mag.h 改成 dev_depth.h

static rt_err_t hal_depth_init(struct rt_device* dev)
{
    rt_err_t ret = RT_EOK;
    RT_ASSERT(dev != RT_NULL);

    depth_dev_t *depth = (depth_dev_t *)dev;
    /* apply configuration */
    if (depth->ops->depth_config) {
        ret = depth->ops->depth_config(depth, &depth->config);
    }

    return ret;
}

static rt_ssize_t hal_depth_read(struct rt_device* dev,
                                 rt_off_t pos,
                                 void* buffer,
                                 rt_size_t size)
{
    rt_size_t rb = 0;

    RT_ASSERT(dev != RT_NULL);

    depth_dev_t *depth = (depth_dev_t *)dev;

    if (depth->ops->depth_read && size) {
        rb = depth->ops->depth_read(depth, pos, buffer, size);
    }

    return rb;
}

static rt_err_t hal_depth_control(struct rt_device* dev,
                                  int cmd,
                                  void* args)
{
    rt_err_t ret = RT_EOK;

    RT_ASSERT(dev != RT_NULL);

    depth_dev_t *depth = (depth_dev_t *)dev;

    if (depth->ops->depth_control) {
        ret = depth->ops->depth_control(depth, cmd, args);
    }

    return ret;
}

/**
 * @brief register a depth device
 *
 * @param depth depth device
 * @param name device name
 * @param flag device flag
 * @param data device data
 * @return rt_err_t RT_EOK for success
 */
rt_err_t hal_depth_register(depth_dev_t *depth, const char* name, rt_uint32_t flag, void* data)
{
    rt_err_t ret;
    struct rt_device* device;

    RT_ASSERT(depth != RT_NULL);

    device = &(depth->parent);

    device->type = (depth->bus_type == DEPTH_SPI_BUS_TYPE) ? RT_Device_Class_SPIDevice : RT_Device_Class_I2CBUS;
    device->ref_count = 0;
    device->rx_indicate = RT_NULL;
    device->tx_complete = RT_NULL;

    device->init = hal_depth_init;
    device->open = RT_NULL;
    device->close = RT_NULL;
    device->read = hal_depth_read;
    device->write = RT_NULL;
    device->control = hal_depth_control;
    device->user_data = data;

    /* register device to system */
    ret = rt_device_register(device, name, flag);

    return ret;
}
