//
// Created by PC on 2025/11/2.
//

#ifndef RTTHREAD_DEV_SONAR_H
#define RTTHREAD_DEV_SONAR_H
#include <rtthread.h>
#include <rtdevice.h>

#ifdef __cplusplus
extern "C" {
#endif

    /* 电机类型定义 */
#define SONAR_UART_BUS_TYPE   1


/* 主设备结构体 */
struct sonar_device
{
    struct rt_device parent;
    uint8_t bus_type;
    struct sonar_ops *ops;
    void *config;
};

typedef struct sonar_device sonar_dev_t;


struct sonar_ops
{
    /**
     * @brief sonar read data function
     * @param dev sonar device
     * @param pos read pos, can be used to identify data type, e.g., raw or filtered
     * @param buffer read data buffer, normally a pointer to float[]
     * @param size read data size
    */
    rt_size_t (*sonar_read)(sonar_dev_t *dev, rt_off_t pos, void* buffer, rt_size_t size);
};

/* 注册函数 */
rt_err_t hal_sonar_register(sonar_dev_t *sonar, const char* name, rt_uint32_t flag, void* data);

#ifdef __cplusplus
}
#endif
#endif //RTTHREAD_DEV_SONAR_H