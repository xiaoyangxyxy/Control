//
// Created by PC on 2025/10/18.
//
#include "fdcan_motor.h"

#include <string.h>

/*-----------------------
  写操作：buffer 指向 int32_t rpm
  1) erpm = rpm × POLE_PAIRS
  2) 组帧 {0x02, erpm>>24, erpm>>16, erpm>>8, erpm>>0}
  3) 通过 rt_device_write(can_dev, …) 发送
-----------------------*/
#define MAX_MOTOR_NUM 8
static motor_dev_t *motor_list[MAX_MOTOR_NUM];
static int motor_count = 0;
static rt_device_t can_dev = RT_NULL;

/* 注册电机到全局列表 */
static void register_motor_to_list(motor_dev_t *m)
{
    if (motor_count < MAX_MOTOR_NUM)
    {
        motor_list[motor_count++] = m;
    }
}
static rt_err_t motor_write(motor_dev_t *dev, rt_off_t pos,const void *buffer,rt_size_t size)
{
    RT_ASSERT(dev);
    RT_ASSERT(buffer);

    int32_t  rpm, erpm;
    struct rt_can_msg msg;

    if (size < sizeof(int32_t))
        return 0;


    if ( dev->armed_flag != MOROT_ARMED)
    {
        rt_kprintf("[FDCAN-MOTOR] ID=0x%03X is disarmed, ignore write\n", dev->can_id);
        return 0;
    }

    memcpy(&rpm, buffer, sizeof(int32_t));
    erpm = rpm * POLE_PAIRS;

    msg.id      = dev->can_id;
    msg.ide     = RT_CAN_STDID;
    msg.rtr     = RT_CAN_DTR;
    msg.len     = 5;
    msg.data[0] = 0x02;
    msg.data[1] = (uint8_t)((erpm >> 24) & 0xFF);
    msg.data[2] = (uint8_t)((erpm >> 16) & 0xFF);
    msg.data[3] = (uint8_t)((erpm >>  8) & 0xFF);
    msg.data[4] = (uint8_t)((erpm >>  0) & 0xFF);
    msg.fd_frame = CAN_CLASSIC_FRAME;

    rt_device_t can_dev = (rt_device_t)(dev->user_data);
    // rt_kprintf("motor_dev = 0x%08X, user_data = 0x%08X\n", motor_dev, ((motor_dev_t *)motor_dev)->user_data);

    if (rt_device_write(can_dev, 0, &msg, sizeof(msg)) <= 0)
        return 0;
    return RT_EOK;
}

/*-------------------------------------
  motor_read() : 读取电机状态
  功能：通过发送查询帧 → 读取反馈 → 返回数据
  参数：
    dev  - 电机设备
    pos  - 查询命令（如 MOTOR_READ_VOLTAGE 等）
    buffer - 存放返回数据的缓冲区指针
    size - 缓冲区大小（一般不用管）
  返回值：
    RT_EOK 表示成功，负值表示失败
-------------------------------------*/
static rt_size_t motor_read(motor_dev_t *dev, rt_off_t pos,void *buffer,rt_size_t size)
{
    RT_ASSERT(dev);
    RT_ASSERT(buffer);

    motor_dev_t motor;
    struct rt_can_msg tx_msg, rx_msg;
    rt_err_t ret = -RT_ERROR;

    rt_device_t can_dev = (rt_device_t)(dev->user_data);

    tx_msg.id   = dev->can_id;
    tx_msg.ide  = RT_CAN_STDID;
    tx_msg.rtr  = RT_CAN_DTR;
    tx_msg.len  = 2;
    tx_msg.data[0] = 0x0F;

    switch (pos)
    {
    case MOTOR_READ_VOLTAGE:
    {
        tx_msg.data[1] = 0x04; /* query_code */
        if (rt_device_write(can_dev, 0, &tx_msg, sizeof(tx_msg)) <= 0)
            break;
        rt_thread_mdelay(10);

        if (rt_device_read(can_dev, 0, &rx_msg, sizeof(rx_msg)) > 0 &&
            rx_msg.id == dev->can_id &&
            rx_msg.len >= 4 &&
            rx_msg.data[0] == 0x0F &&
            rx_msg.data[1] == 0x04)
        {
            uint16_t raw = ((uint16_t)rx_msg.data[2] << 8) | rx_msg.data[3];
            float *pvolt = (float *)buffer;
            *pvolt = raw / 100.0f;
            ret = RT_EOK;
        }
        break;
    }

    case MOTOR_READ_CURRENT:
    {
        tx_msg.data[1] = 0x05;
        if (rt_device_write(can_dev, 0, &tx_msg, sizeof(tx_msg)) <= 0)
            break;
        rt_thread_mdelay(10);

        if (rt_device_read(can_dev, 0, &rx_msg, sizeof(rx_msg)) > 0 &&
            rx_msg.id == dev->can_id &&
            rx_msg.len >= 4 &&
            rx_msg.data[0] == 0x0F &&
            rx_msg.data[1] == 0x05)
        {
            int16_t raw = ((int16_t)rx_msg.data[2] << 8) | rx_msg.data[3];
            float *pcurr = (float *)buffer;
            *pcurr = raw * 0.01f; /* 转成 A */
            ret = RT_EOK;
        }
        break;
    }

    case MOTOR_READ_TEMPERATURE:
    {
        tx_msg.data[1] = 0x07;
        if (rt_device_write(can_dev, 0, &tx_msg, sizeof(tx_msg)) <= 0)
            break;
        rt_thread_mdelay(10);

        if (rt_device_read(can_dev, 0, &rx_msg, sizeof(rx_msg)) > 0 &&
            rx_msg.id == dev->can_id &&
            rx_msg.len >= 4 &&
            rx_msg.data[0] == 0x0F &&
            rx_msg.data[1] == 0x07)
        {
            int16_t raw = ((int16_t)rx_msg.data[2] << 8) | rx_msg.data[3];
            float *ptemp = (float *)buffer;
            *ptemp = raw / 10.0f; /* 转成 ℃ */
            ret = RT_EOK;
        }
        break;
    }

    case MOTOR_READ_SPEED:
    {
        tx_msg.data[1] = 0x01;
        if (rt_device_write(can_dev, 0, &tx_msg, sizeof(tx_msg)) <= 0)
            break;
        rt_thread_mdelay(10);

        if (rt_device_read(can_dev, 0, &rx_msg, sizeof(rx_msg)) > 0 &&
            rx_msg.id == dev->can_id &&
            rx_msg.len >= 6 &&
            rx_msg.data[0] == 0x0F &&
            rx_msg.data[1] == 0x01)
        {
            int32_t erpm = ((int32_t)rx_msg.data[2] << 24)
                         | ((int32_t)rx_msg.data[3] << 16)
                         | ((int32_t)rx_msg.data[4] << 8)
                         | ((int32_t)rx_msg.data[5]);
            int32_t *prpm = (int32_t *)buffer;
            *prpm = erpm / POLE_PAIRS;
            ret = RT_EOK;
        }
        break;
    }

    default:
        ret = -RT_ERROR;
        break;
    }

    return (ret == RT_EOK) ? size : 0;
}


/*-------------------------------------
  电机控制函数：
  通过 rt_device_control() 调用
  目前只支持 ARM / DISARM 开关
-------------------------------------*/
static rt_err_t motor_control(motor_dev_t *dev, int cmd, void *arg)
{
    RT_ASSERT(dev);

    rt_err_t result = RT_EOK;

    /* 1️⃣ 获取电机设备句柄 */
    rt_device_t can_dev = (rt_device_t)(dev->user_data);
    // RT_ASSERT(motor != RT_NULL);

    /* 2️⃣ 根据命令号处理 */
    switch (cmd)
    {
        /*---------------------------------
          ARM / DISARM 控制命令
          args -> (MOTOR_ARM_STATE *) ，取值 0 或 1
        ----------------------------------*/
    case MOTOR_ARMED_CMD:
        {
            RT_ASSERT(arg);
            MOTOR_ARM_STATE state = *(MOTOR_ARM_STATE *)arg;

            dev->armed_flag = state;

            if (state ==MOROT_ARMED)
            {
                rt_kprintf("[FDCAN-MOTOR] ID=0x%03X Armed\n", dev->can_id);
            }
            else
            {
                rt_kprintf("[FDCAN-MOTOR] ID=0x%03X Disarmed\n", dev->can_id);
            }
            break;
        }

        /*---------------------------------
          后续可扩展的控制命令入口，例如：
          - 设置模式
          - 清故障
          - 复位等
        ----------------------------------*/
    // case MOTOR_CTRL_RESET:
    //     {
    //         rt_kprintf("[FDCAN-MOTOR] ID=0x%03X reset command received\n", motor->can_id);
    //         // TODO: 可以发送复位帧或者执行内部重启逻辑
    //         break;
    //     }

    default:
        rt_kprintf("[FDCAN-MOTOR] Unknown cmd=%d\n", cmd);
        result = -RT_ERROR;
        break;
    }

    return result;
}

/*-------------------------------------
  单独封装心跳发送函数
-------------------------------------*/
static void send_motor_heartbeat(motor_dev_t *motor)
{
    if (!motor || !motor->user_data)
        return;

    struct rt_can_msg msg;
    msg.id = motor->can_id;
    msg.ide = RT_CAN_STDID;
    msg.rtr = RT_CAN_DTR;
    msg.len = 1;
    msg.data[0] = 0x00;
    msg.fd_frame = CAN_CLASSIC_FRAME;

    rt_device_t can_dev = (rt_device_t)motor->user_data;
    int ret = rt_device_write(can_dev, 0, &msg, sizeof(msg));

    // if (ret > 0)
    //     // rt_kprintf("[HB] ID=0x%03X sent\n", motor->can_id);
    // else
    //     rt_kprintf("[HB] ID=0x%03X failed, ret=%d\n", motor->can_id, ret);
}

static void motor_heartbeat_manager(void *parameter)
{
    // motor_dev_t *motor = (motor_dev_t*)parameter;
    // if (!motor || !motor->user_data)
    // {
    //     rt_kprintf("[HB] motor or CAN device is NULL!\n");
    //     return;
    // }
    //
    // struct rt_can_msg msg;
    // msg.id = motor->can_id;
    //
    // msg.ide = RT_CAN_STDID;
    // msg.rtr = RT_CAN_DTR;
    // msg.len = 1;
    // msg.data[0] = 0x00;
    // msg.fd_frame = CAN_CLASSIC_FRAME;
    //
    // rt_device_t can_dev = (rt_device_t)motor->user_data;
    //
    // while (1)
    // {
    //     int ret = rt_device_write(can_dev, 0, &msg, sizeof(msg));
    //     if(ret > 0)
    // rt_kprintf("heartbeat sent, ID=0x%03X\n", motor->can_id);
    // else
    //     rt_kprintf("hb[ID=0x%03X] send failed, ret=%d\n", motor->can_id, ret);
    //     rt_thread_mdelay(HEARTBEAT_PERIOD_MS);
    // }

    while (1)
    {
        for (int i = 0; i < motor_count; i++)
        {
            motor_dev_t *m = motor_list[i];
            if (m && m->armed_flag == MOROT_ARMED)
                send_motor_heartbeat(m);
        }
        rt_thread_mdelay(HEARTBEAT_PERIOD_MS);
    }
}
/*-----------------------------------------------
 * 设备注册部分
 *----------------------------------------------*/
static const struct motor_ops motor_ops = {
    .motor_write  = motor_write,
    .motor_control = motor_control,
    .motor_read    = motor_read,
};

int drv_motor_actuator_init(void)
{
    /* 初始化 CAN 设备，只打开一次 */
    if (!can_dev)
    {
        can_dev = rt_device_find("fdcan1");
        if (can_dev == RT_NULL)
        {
            rt_kprintf("Can't find fdcan1!\n");
            return -1;
        }
        if (rt_device_open(can_dev, RT_DEVICE_FLAG_INT_RX | RT_DEVICE_FLAG_INT_TX) != RT_EOK)
        {
            rt_kprintf("Failed to open fdcan1!\n");
            return -1;
        }
        rt_kprintf("fdcan1 opened successfully\n");
    }

    /* 示例注册 2 个电机（可扩展） */
    uint8_t ids[] = {127, 126};
    for (int i = 0; i < sizeof(ids); i++)
    {
        motor_dev_t *motor_dev = rt_calloc(1, sizeof(motor_dev_t));
        if (!motor_dev) continue;

        motor_dev->ops = &motor_ops;
        motor_dev->bus_type = MOTOR_TYPE_FDCAN_MOTOR;
        motor_dev->config = (struct motor_configure)MOTOR_CONFIG_DEFAULT;
        motor_dev->armed_flag = MOROT_DISARMED;
        motor_dev->motor_num = 1;
        motor_dev->can_id = ids[i];
        motor_dev->user_data = can_dev;

        char dev_name[16];
        rt_snprintf(dev_name, sizeof(dev_name), "fdcan_motor%d", i+1);

        hal_motor_register(motor_dev, dev_name, RT_DEVICE_FLAG_RDWR, motor_dev);
        register_motor_to_list(motor_dev);

        rt_kprintf("[FDCAN-MOTOR] Registered %s (ID=0x%03X)\n", dev_name, motor_dev->can_id);
    }

    /* 启动统一心跳线程 */
    static rt_thread_t tid = RT_NULL;
    if (tid == RT_NULL)
    {
        tid = rt_thread_create("motor_hb",
                               motor_heartbeat_manager,
                               RT_NULL,
                               1024, 11, 10);
        if (tid)
            rt_thread_startup(tid);
    }

    return 0;
}
INIT_DEVICE_EXPORT(drv_motor_actuator_init);



