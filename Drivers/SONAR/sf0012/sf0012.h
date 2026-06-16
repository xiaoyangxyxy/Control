//
// Created by PC on 2025/11/2.
//

#ifndef RTTHREAD_SF0012_H
#define RTTHREAD_SF0012_H

#ifdef __cplusplus
extern "C" {
#endif
#include "rtthread.h"
#include "rtdevice.h"
#include "dev_sonar.h"


/* SF0012 sonar device structure */
typedef struct
{
    sonar_dev_t sonar_dev;         /* RT-Thread sonar device */
    struct rt_device *uart;        /* UART 设备指针 */
    float dist[3];                 /* 0=near, 1=strong, 2=far */
    float amp[3];                  /* 对应的信号强度 */
    rt_sem_t rx_sem;               /* 接收信号量 */
} sf0012_device_t;

rt_err_t hal_sonar_register(struct sonar_device *sonar, const char *name,
                            rt_uint32_t flag, void *user_data);
#ifdef __cplusplus
}
#endif
#endif //RTTHREAD_SF0012_H