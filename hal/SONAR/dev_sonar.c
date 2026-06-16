//
// Created by PC on 2025/11/02.
// Sonar HAL 层实现（模仿 dev_depth）
//

#include "dev_sonar.h"   // 改为你自己的头文件

// /* 初始化函数 */
// static rt_err_t hal_sonar_init(struct rt_device* dev)
// {
//     rt_err_t ret = RT_EOK;
//     RT_ASSERT(dev != RT_NULL);
//
//     sonar_dev_t *sonar = (sonar_dev_t *)dev;
//
//     /* 应用配置（如果定义了 config 函数） */
//     // if (sonar->ops->sonar_config)
//     // {
//     //     ret = sonar->ops->sonar_config(sonar, &sonar->config);
//     // }
//
//     return ret;
// }

/* 读取函数 */
/* HAL 层读取函数 */
static rt_ssize_t hal_sonar_read(struct rt_device* dev,
                                 rt_off_t pos,
                                 void* buffer,
                                 rt_size_t size)
{
    rt_size_t rb = 0;

    RT_ASSERT(dev != RT_NULL);
    RT_ASSERT(buffer != RT_NULL);

    sonar_dev_t *sonar = (sonar_dev_t *)dev;

    // rt_kprintf("sonar=%p, sonar->ops=%p\n", sonar, sonar ? sonar->ops : NULL);
    //
    // rt_kprintf("user_data=%p\n", sonar->parent.user_data);
    /* 调用底层 ops 读取函数 */
    if (sonar->ops->sonar_read && size >= sizeof(float) * 6)
    {
        rb = sonar->ops->sonar_read(sonar, pos, buffer, size);
    }

    return rb;
}


// /* 控制函数 */
// static rt_err_t hal_sonar_control(struct rt_device* dev,
//                                   int cmd,
//                                   void* args)
// {
//     // rt_err_t ret = RT_EOK;
//     //
//     // RT_ASSERT(dev != RT_NULL);
//     //
//     // sonar_dev_t *sonar = (sonar_dev_t *)dev;
//     //
//     // if (sonar->ops->sonar_control)
//     // {
//     //     ret = sonar->ops->sonar_control(sonar, cmd, args);
//     // }
//
//     return ret;
// }

/**
 * @brief 注册声纳设备
 *
 * @param sonar sonar device
 * @param name device name
 * @param flag device flag
 * @param data user data (内部使用指针)
 * @return rt_err_t RT_EOK for success
 */
rt_err_t hal_sonar_register(sonar_dev_t *sonar, const char* name, rt_uint32_t flag, void* data)
{
    rt_err_t ret;
    struct rt_device* device;

    RT_ASSERT(sonar != RT_NULL);

    device = &(sonar->parent);

    /* 根据总线类型设置 RT-Thread 设备类型 */
    device->type = (sonar->bus_type == SONAR_UART_BUS_TYPE) ?
                    RT_Device_Class_Char : RT_Device_Class_Miscellaneous;
    device->ref_count = 0;
    device->rx_indicate = RT_NULL;
    device->tx_complete = RT_NULL;

    device->init = RT_NULL;
    device->open = RT_NULL;
    device->close = RT_NULL;
    device->read = hal_sonar_read;
    device->write = RT_NULL;
    device->control = RT_NULL;
    device->user_data = data;

    /* 向 RT-Thread 注册设备 */
    ret = rt_device_register(device, name, flag);
    if (ret == RT_EOK)
    {
        rt_kprintf("[Sonar] Device '%s' registered successfully.\n", name);
    }
    else
    {
        rt_kprintf("[Sonar] Failed to register device '%s', err=%d\n", name, ret);
    }

    return ret;
}
