//
// Created by PC on 2025/10/18.
//

#ifndef RTTHREAD_FDCAN_MOTOR_H
#define RTTHREAD_FDCAN_MOTOR_H

#include <rtthread.h>
#include <rtdevice.h>
#include "dev_motor.h"


#ifdef __cplusplus
extern "C" {
#endif


#define HEARTBEAT_PERIOD_MS    500

    /* 默认电机极对数：如若不同电机不一样，也可以扩展成传参 */
    //#define POLE_PAIRS  2
#ifndef POLE_PAIRS
#define POLE_PAIRS      2
#endif

    /* 用户 write 时需要向设备写入一个 int32_t rpm */
#define MOTOR_WRITE_BUFSZ    sizeof(int32_t)

    /* 注册一个电机设备：
       - Motor_Name: 注册后的设备名，例如 "motor1"/"motor2"…
       - CAN_DEV_NAME: 底层 CAN 设备名，比如 "fdcan1"
       - can_id: 驱动器拨码开关对应的标准 ID (0～0x7FF)
       返回 RT_EOK 表示成功，其他值表示失败 */
    rt_err_t motor_hw_init(const char *Motor_Name,
                           const char *CAN_DEV_NAME,
                           uint8_t      can_id);

    /* -------------- control 命令定义 (供 rt_device_control 调用) -------------- */
    /* 查询电压，返回 float：单位 V */
#define MOTOR_READ_VOLTAGE      0x10
    /* 查询电机电流，返回 float：单位 A */
#define MOTOR_READ_CURRENT      0x11
    /* 查询温度，返回 float：单位 °C */
#define MOTOR_READ_TEMPERATURE  0x12
    /* 查询当前转速，返回 int：单位 rpm */
#define MOTOR_READ_SPEED        0x13

int drv_motor_actuator_init(void);
int fdcan_motor_thread_init(void);

// struct motor_device
// {
//     struct rt_device parent;       /* RT 设备基类 */
//     rt_device_t      can_dev;      /* 底层 CAN 句柄 */
//     uint16_t         can_id;       /* 驱动器 ID（标准 11 位） */
//
//     /* 心跳线程相关 */
//     rt_thread_t      hb_thread;           /* 线程控制块 */
//     char             hb_thread_name[16];  /* 固定 16 字节 */
// };
// typedef struct motor_device *motor_dev_t;
#ifdef __cplusplus
}
#endif
#endif //RTTHREAD_FDCAN_MOTOR_H