//
// Created by PC on 2025/10/9.
//

#ifndef RTTHREAD_ACTUATOR_H
#define RTTHREAD_ACTUATOR_H
#include <rtthread.h>
#include <rtdevice.h>

#ifdef __cplusplus
extern "C" {
#endif

    /* 电机类型定义 */
#define MOTOR_TYPE_FDCAN_MOTOR    1
#define MOTOR_TYPE_DRONECAN_ESC 2

#define MOTOR_ARM_CMD        0x01
#define MOTOR_ARMED_CMD       0x01
#define MOTOR_DISARMED_CMD       0x0


#define MOTOR_CMD_DISABLE        0x02
#define MOTOR_CMD_SET_SPEED      0x03
    /* 默认配置 */
#define MOTOR_CONFIG_DEFAULT                        \
{                                                \
1000,   /* 默认最大转速 RPM */               \
0,      /* 默认最小转速 RPM */               \
0,      /* 默认空闲功率(%) */               \
MOTOR_TYPE_FDCAN_MOTOR, /* 默认类型 */         \
}

typedef enum
{
    MOROT_DISARMED = 0x00,
    MOROT_ARMED= 0x01,
}MOTOR_ARM_STATE;

/* 电机设备配置结构体 */
struct motor_configure
{
    rt_int32_t max_rpm;     /* 最大转速 */
    rt_int32_t min_rpm;     /* 最小转速 */
    rt_uint8_t idle_power;  /* 空闲功率（百分比） */
    rt_uint8_t motor_type;  /* 电机类型（FDCAN/DroneCAN） */
};

typedef struct
{
    rt_uint8_t motor_num;   /* 电机编号 */
    float rpm;              /* 当前转速 */
    float current;          /* 当前电流 */
    float voltage;          /* 当前电压 */
    float temperature;      /* 当前温度 */
}motor_info;

/* 电机设备主结构体 */
struct motor_device
{
    struct rt_device parent;                /* 继承自RT设备系统 */
    const struct motor_ops *ops;            /* 电机操作函数集合 */
    struct motor_configure config;          /* 电机配置 */
    MOTOR_ARM_STATE armed_flag;           /* 电机上锁标志 */
    rt_uint8_t motor_num;
    rt_uint8_t bus_type;                    /* 通信总线类型（如FDCAN、DroneCAN） */
    rt_uint32_t can_id;
    void *user_data;                        /* 用户私有数据（可为 fdcan 设备句柄等） */
};

typedef struct motor_device motor_dev_t;


    /* 电机驱动操作函数 */
struct motor_ops
{
    /**
     * @brief 电机配置函数（可选）
     * @param dev 电机设备指针
     * @param cfg 电机配置结构体
     */
    rt_err_t (*motor_write)(motor_dev_t *dev, rt_off_t pos,
                                    const void *buffer,
                                  rt_size_t size);
    /**
     * @brief 电机控制函数（例如启动/停止/设定速度等）
     * @param dev 电机设备指针
     * @param cmd 控制命令
     * @param arg 命令参数（可选）
     */
    rt_err_t (*motor_control)(motor_dev_t *dev, int cmd, void *arg);

    /**
     * @brief 电机状态读取函数（例如获取当前转速、电流、电压等）
     * @param dev 电机设备指针
     * @param pos 数据类型（可自定义）
     * @param data 存放读取结果的缓冲区
     * @param size 数据长度
     */
    rt_size_t (*motor_read)(motor_dev_t *dev, rt_off_t pos, void *data, rt_size_t size);
};

/* 电机注册接口 */
rt_err_t hal_motor_register(motor_dev_t *motor, const char *name, rt_uint32_t flag, void *user_data);

#ifdef __cplusplus
}
#endif
#endif //RTTHREAD_ACTUATOR_H