//
// Created by PC on 2025/9/19.
//
#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>

//#define UNIT_TEST_IMU
//#define UNIT_TEST_FDCAN


#ifdef UNIT_TEST_IMU
#include "dev_imu.h"
static void imu_test_entry(void *parameter)
{
    rt_kprintf("imu0 test start\r\n");

    rt_device_t dev = rt_device_find("imu0");
    if (dev == RT_NULL)
    {
        rt_kprintf("imu0 device not found!\n");
        return;
    }

    imu_message_t msg = rt_malloc(sizeof(*msg));
    if (!msg)
    {
        rt_kprintf("malloc failed!\n");
        return;
    }
    rt_device_open(dev, RT_DEVICE_FLAG_RDONLY);
    rt_kprintf("imu0 test start\r\n");
    while (1)
    {
        rt_size_t len = rt_device_read(dev, 0, msg, sizeof(*msg));
        if (len == sizeof(*msg))
        {
            rt_kprintf("[IMU] accel: %.3f %.3f %.3f  gyro: %.3f %.3f %.3f  temperature %.1f ts=%u\n",
                       msg->accel[0], msg->accel[1], msg->accel[2],
                       msg->gyro[0],  msg->gyro[1],  msg->gyro[2],
                       msg->temperature,
                       msg->timestamp_ms);
        }
        else
        {
            rt_kprintf("[IMU] read failed\n");
        }

        rt_thread_mdelay(100); /* 100ms 采样一次 */
    }
}
int imu_test_start(void)
{
    rt_thread_t tid;

    tid = rt_thread_create("imu_test",          /* 线程名字 */
                           imu_test_entry,      /* 入口函数 */
                           RT_NULL,             /* 参数 */
                           2048,                /* 栈大小 */
                           20,                  /* 优先级 (数值越小优先级越高) */
                           10);                 /* 时间片 */

    if (tid != RT_NULL)
    {
        rt_thread_startup(tid);
        return RT_EOK;
    }
    else
    {
        rt_kprintf("imu_test thread create failed!\n");
        return -RT_ERROR;
    }
}
INIT_APP_EXPORT(imu_test_start);


#endif

#ifdef UNIT_TEST_FDCAN

#define CAN_DEVICE_NAME "fdcan1"
#define TEST_LOOP_COUNT 1000

static struct rt_device *can_dev;
static struct rt_semaphore rx_sem_obj;
rt_sem_t rx_sem = &rx_sem_obj;           // 指针类型

/* CAN 接收回调函数 */
static rt_err_t can_rx_callback(rt_device_t dev, rt_size_t size)
{
    static struct rt_can_msg  rx_msg;
    /* 收到数据后释放信号量 */
    if (rt_device_read(can_dev, 0, &rx_msg, sizeof(rx_msg)) == sizeof(rx_msg))
    {
        rt_kprintf("RX %s ID=0x%X LEN=%d Data=",
                   rx_msg.ide ? "EXT" : "STD",
                   rx_msg.id,
                   rx_msg.len);
        for (int i = 0; i < rx_msg.len; i++)
            rt_kprintf("%02X ", rx_msg.data[i]);
        rt_kprintf("\n");
    }
    // rt_sem_release(&rx_sem);
    return RT_EOK;
}

/* CAN 循环测试任务 */
static void can_loopback_task(void *parameter)
{
    rt_err_t ret;

    can_dev = rt_device_find(CAN_DEVICE_NAME);
    if (!can_dev)
    {
        rt_kprintf("CAN device %s not found!\n", CAN_DEVICE_NAME);
        return;
    }

    /* 初始化信号量 */
    rt_sem_init(rx_sem, "can_test", 0, RT_IPC_FLAG_FIFO);

    /* 设置接收回调函数 */
    // rt_device_set_rx_indicate(can_dev, can_rx_callback);

    /* 打开 CAN 设备 (启用收发中断) */
    ret = rt_device_open(can_dev, RT_DEVICE_FLAG_INT_RX | RT_DEVICE_FLAG_INT_TX);
    if (ret != RT_EOK)
    {
        rt_kprintf("CAN open failed!\n");
        return;
    }

    rt_kprintf("CAN loopback+listen test start...\n");

    while (1) {


        rt_sem_take(rx_sem, RT_WAITING_FOREVER);

        static uint32_t count = 0;
        struct rt_can_msg tx_msg, rx_msg;

        /* --- 准备一帧标准帧数据 --- */
        tx_msg.id = 0x127;             // 11-bit ID
        tx_msg.ide = RT_CAN_STDID;     // 标准帧
        tx_msg.rtr = RT_CAN_DTR;       // 数据帧
        tx_msg.len = 8;                // 数据长度
        tx_msg.fd_frame = CAN_CLASSIC_FRAME;           // 经典 CAN 帧
        for (int i = 0; i < 8; i++)
            tx_msg.data[i] = 0xAA;

        /* 发送 */
        if (rt_device_write(can_dev, 0, &tx_msg, sizeof(tx_msg)) != sizeof(tx_msg))
        {
            rt_kprintf("Send STD frame failed!\n");
        }
        else
        {
            // rt_kprintf("TX loop %d: OK\n", count++);
        }

        /* 等待接收信号量（由回调释放） */
        // if (rt_sem_take(&rx_sem, rt_tick_from_millisecond(100)) == RT_EOK)
        // {
        //
        // }
        // else
        // {
        //     rt_kprintf("RX timeout at loop %d\n", loop);
        // }

        // rt_thread_mdelay(10); // 每次循环间隔
    }


    rt_device_close(can_dev);
    // rt_sem_detach(&rx_sem);
}

/* 启动线程 */
int can_loopback_task_start(void)
{
    rt_thread_t tid = rt_thread_create(
        "can_loop",
        can_loopback_task,
        RT_NULL,
        1024 * 4,
        25,
        10
    );

    if (tid != RT_NULL)
        rt_thread_startup(tid);

    return 0;
}

INIT_APP_EXPORT(can_loopback_task_start);


#include <rtthread.h>
#include <sys/socket.h> /* 使用BSD socket，需要包含socket.h头文件 */
#include <netdb.h>
#include <sys/select.h> /* 使用 dfs select 功能  */
#include <string.h>
#include <finsh.h>

#endif
