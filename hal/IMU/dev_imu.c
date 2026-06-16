#include "dev_imu.h"
#include <rtthread.h>
#include <string.h>

/* 默认操作函数 */
static rt_err_t imu_device_init(rt_device_t dev)
{
    // 如果有硬件初始化需求，可以在这里调用
    return RT_EOK;
}

static rt_err_t imu_device_open(rt_device_t dev, rt_uint16_t oflag)
{
    return RT_EOK;
}

static rt_err_t imu_device_close(rt_device_t dev)
{
    return RT_EOK;
}

/**
 * @brief  IMU 设备的读取函数
 * @param  dev    指向 RT-Thread 设备对象的指针（rt_device_t）
 * @param  pos    读取的起始位置（一般可忽略，具体看驱动实现）
 * @param  buffer 数据读取缓冲区指针
 * @param  size   读取的数据长度（字节数）
 * @return 实际读取到的数据长度，失败返回 -1
 *
 * 说明：
 * 1. 通过强转获取 imu_device_t 指针。
 * 2. 检查 ops 及 read 函数指针是否有效，调用具体驱动的 read 方法。
 * 3. 若参数无效或未实现，返回 -1。
 */
static rt_ssize_t imu_device_read(rt_device_t dev, rt_off_t pos, void *buffer, rt_size_t size)
{
    if (dev == RT_NULL || buffer == RT_NULL)
        return 0;
    imu_device_t *imu = (imu_device_t *)dev->user_data;
    // rt_kprintf("imu->ops=%p, imu->ops->read=%p\n", imu->ops, imu->ops ? imu->ops->read : 0);
    if (imu->ops && imu->ops->read)
        return imu->ops->read(imu, pos, buffer, size);
    return -1;
}


static rt_ssize_t imu_device_write(rt_device_t dev, rt_off_t pos, const void *buffer, rt_size_t size)
{
    // IMU 一般不写数据
    return 0;
}

/**
 * @brief  IMU 设备的控制函数
 * @param  dev   指向 RT-Thread 设备对象的指针（rt_device_t）
 * @param  cmd   控制命令（用户自定义，如设置采样率、开启中断等）
 * @param  args  命令参数指针
 * @return 操作结果，成功返回 RT_EOK，失败返回 RT_ERROR
 *
 * 说明：
 * 1. 检查 dev 和 cmd 是否有效，若无效返回 RT_ERROR。
 * 2. 通过强转获取 imu_device_t 指针。
 * 3. 检查 ops 及 control 函数指针是否有效，调用具体驱动的 control 方法。
 * 4. 若未实现，返回 RT_ERROR。
 */
static rt_err_t imu_device_control(rt_device_t dev, int cmd, void *args)
{
    // TODO: 用户自定义控制函数，如改变采样率、开启中断等
    if (dev == RT_NULL || cmd == RT_NULL)
        return RT_ERROR;

    imu_device_t *imu = (imu_device_t *)dev;
    if (imu->ops && imu->ops->control)
        return imu->ops->control(imu, cmd, args);
    return RT_ERROR;
}


/**
 * @brief 注册IMU设备
 */
int imu_device_register(imu_device_t *dev, const char *name)
{
    if (dev == RT_NULL || name == RT_NULL)
        return -RT_ERROR;

    dev->parent.type        = RT_Device_Class_Char;  // 字符设备
    dev->parent.init        = imu_device_init;
    dev->parent.open        = imu_device_open;
    dev->parent.close       = imu_device_close;
    dev->parent.read        = imu_device_read;
    dev->parent.write       = imu_device_write;
    dev->parent.control     = imu_device_control;
    dev->parent.user_data   = dev;
    return rt_device_register(&dev->parent, name, RT_DEVICE_FLAG_RDWR);
}

//单元测试
//
// int test_imu_device(void)
// {
//     // imu_device_t imu_dev = (imu_device_t)rt_malloc(sizeof(struct imu_device));
//     // if (imu_dev == RT_NULL)
//     // {
//     //     rt_kprintf("Failed to allocate memory for imu_device.\n");
//     //     return -1;
//     // }
//     // memset(imu_dev, 0, sizeof(struct imu_device));
//     // imu_dev->user_data = RT_NULL;
//     imu_message_t message = {0};
//         rt_device_t dev = rt_device_find("imu0");
//         if (dev)
//         {
//             rt_device_open(dev, RT_DEVICE_FLAG_RDWR);
//             // rt_kprintf("11111 \n");
//             // uint8_t data[10]={0};
//             rt_ssize_t read_bytes = rt_device_read(dev, 0, &message, sizeof(message));
//             rt_kprintf("Read  bytes from IMU device%d  %f.\n", message.timestamp_ms,message.accel[0]);
//
//              rt_device_close(dev);
//             // rt_kprintf("11111 \n");
//         }
// }

// INIT_APP_EXPORT(test_imu_device);
