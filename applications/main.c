/*
 * Copyright (c) 2006-2018, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2019-03-05     whj4674672   first version
 */

#include <rtthread.h>
#include <rtdevice.h>
#include "stm32h7xx_hal.h"



#include "task_vehicle_pipe_robot.h"
#include "ist8310.h"
#include "dev_imu.h"
#include "dev_motor.h"
#include "sensor_hub.h"
#include "uavcan.equipment.esc.Status.h"
// #include "dronecan_esc.h"
#include "actuator_cmd.h"
#include "dronecan_esc.h"
#include "ina226.h"
// #include "drivers/dev_serial_v2.h"
#include "Drivers/FDCAN/fdcan_motor/fdcan_motor.h"
// #include "fdcan.h"
#include "drv_gpio.h"
#include"sf0012.h"

typedef struct {
    float temperature;
    float humidity;
    float voltage;
    float current;
    float power;
}sensor;

sensor current_sensor;


// static struct uavcan_equipment_esc_Status esc_data[ESC_COUNT_MAX];

static void read_power_monitor_sensor(rt_device_t dev)
{
    float data[3] = {0}; // [0] = bus voltage (V), [1] = current (A), [2] = power (W)
    rt_size_t read_size = rt_device_read(dev, 0, data, 3);
    if (read_size == 3)
    {
        current_sensor.voltage = data[0];  // 单位：V
        current_sensor.current = data[1];  // 单位：A
        current_sensor.power   = data[2];  // 单位：W

        // 可选调试输出
        rt_kprintf("Voltage: %.2f V, Current: %.2f A, Power: %.2f W\n", data[0], data[1], data[2]);
    }
    else
    {
        rt_kprintf("Failed to read INA226 data (read_size = %d)\n", read_size);
    }
}
int main(void)
{

    // ina226_init("i2c2",0x45,"Power_Monitor");
    // //
    // rt_device_t power_monitor_dev = rt_device_find("Power_Monitor");
    // if (power_monitor_dev == RT_NULL)
    // {
    //     rt_kprintf("Failed to find Power_Monitor device\n");
    //     // return ;
    // }
    // // 打开设备
    // if (rt_device_open(power_monitor_dev, RT_DEVICE_FLAG_RDONLY) != RT_EOK)
    // {
    //     rt_kprintf("Failed to open Power_Monitor device\n");
    //     // return ;
    // }

    // rt_kprintf("Failed to open Power_Monit22222222222or device\n");
    // int16_t current_rpm[4] = {0};

    // rt_device_t motor_dev;
    // motor_dev = rt_device_find("esc_dronecan");
    // if (motor_dev == RT_NULL)
    // {
    //     rt_kprintf("Can't find motor device: esc_dronecan\n");
    //     return -RT_ERROR;
    // }
    // if (rt_device_open(motor_dev, RT_DEVICE_FLAG_RDWR) != RT_EOK)
    // {
    //     return -RT_ERROR;
    // }
    // MOTOR_ARM_STATE flag = MOROT_ARMED;
    // rt_device_control(motor_dev,MOTOR_ARMED_CMD,&flag);
    // rt_thread_mdelay(6000);
    while (1)
    {
        // read_power_monitor_sensor(power_monitor_dev);
        // send_ac6tuator_cmd();
        // int16_t throttle[4] = {2293,2293,2293,2293};
        // // int16_t throttle[4] = {0,0,0,0};
        // rt_device_write(motor_dev,0,(void *)throttle,sizeof(throttle));
        // rt_thread_mdelay(10);
        // if (get_actuator_rpm(current_rpm) == RT_EOK)
        // {
        //     // for (int i = 0; i < 4; i++)
        //     // {
        // rt_kprintf("Curren222222t111111111111111 RPM: \r\n");
        //            current_rpm[0],
        //            current_rpm[1],
        //            current_rpm[2],
        //            current_rpm[3]);
        //     // }
        // }
            /* 写入控制量 */
            // send_actuator_cmd();
        // }
        // sensor_collect();
        // //
        // for (int i = 0; i <4; i++)
        // {
        //     if (esc_online[i])
        //     {
        // rt_kprintf("[ESC %d] rpm=\n");
        //                    esc_data[i].esc_index,
        //                    esc_data[i].rpm,
        //                    esc_data[i].current,
        //                    esc_data[i].voltage,
        //                    esc_data[i].temperature);
        //     }
        // }

        rt_thread_mdelay(1000);
    }
    return 0;
}

// #define UART_NAME       "uart2"
// #define RS485_DE_RE_PIN GET_PIN(D, 3)
// #define BUF_SIZE        64
//
// static rt_device_t uart_dev = RT_NULL;
// static struct rt_semaphore rx_sem;
//
// /* ========== RS485 发送函数 ========== */
// static void rs485_send(const uint8_t *data, rt_size_t len)
// {
//     rt_pin_write(RS485_DE_RE_PIN, PIN_HIGH); // 切换到发送
//     for (rt_size_t i = 0; i < len; i++)
//     {
//         rt_device_write(uart_dev, 0, &data[i], 1);
//         rt_thread_mdelay(1);
//     }
//     rt_thread_mdelay(2);
//     rt_pin_write(RS485_DE_RE_PIN, PIN_LOW);  // 切回接收
// }
//
// /* ========== UART RX 回调 ========== */
// static rt_err_t uart_rx_callback(rt_device_t dev, rt_size_t size)
// {
//     rt_sem_release(&rx_sem);
//     return RT_EOK;
// }
//
// /* ========== 数据解析函数 ========== */
// static void sonar_parse_frame(uint8_t *frame)
// {
//     // 校验头部
//     if (frame[0] != 0xAB || frame[1] != 0xA0 || frame[2] != 0x0D)
//     {
//         rt_kprintf("[Sonar] Frame header error!\n");
//         return;
//     }
//
//     // 校验 XOR
//     uint8_t xor_val = 0;
//     for (int i = 0; i < 16; i++)
//         xor_val ^= frame[i];
//
//     if (xor_val != frame[16])
//     {
//         rt_kprintf("[Sonar] XOR check failed! Calc=%02X Recv=%02X\n", xor_val, frame[16]);
//         return;
//     }
//
//     // 解析数据
//     uint8_t id = frame[3];
//     uint16_t dist_near = (frame[4] << 8) | frame[5];
//     uint16_t amp_near  = (frame[6] << 8) | frame[7];
//     uint16_t dist_str  = (frame[8] << 8) | frame[9];
//     uint16_t amp_str   = (frame[10] << 8) | frame[11];
//     uint16_t dist_far  = (frame[12] << 8) | frame[13];
//     uint16_t amp_far   = (frame[14] << 8) | frame[15];
//
//     rt_kprintf("\n[Sonar] ID=%d\n", id);
//     rt_kprintf("[Sonar] Near : %d mm  (Amp=%d)\n", dist_near, amp_near);
//     rt_kprintf("[Sonar] Strong: %d mm  (Amp=%d)\n", dist_str, amp_str);
//     rt_kprintf("[Sonar] Far  : %d mm  (Amp=%d)\n", dist_far, amp_far);
//     rt_kprintf("[Sonar] Frame OK ✅\n\n");
// }
//
// /* ========== 接收线程 ========== */
// static void rs485_recv_thread(void *parameter)
// {
//     uint8_t buf[BUF_SIZE];
//     static uint8_t frame[17];
//     static int frame_pos = 0;
//
//     while (1)
//     {
//         if (rt_sem_take(&rx_sem, RT_WAITING_FOREVER) == RT_EOK)
//         {
//             int len = rt_device_read(uart_dev, 0, buf, sizeof(buf));
//             for (int i = 0; i < len; i++)
//             {
//                 uint8_t ch = buf[i];
//
//                 // 搜寻帧头
//                 if (frame_pos == 0 && ch != 0xAB)
//                     continue;
//
//                 frame[frame_pos++] = ch;
//
//                 if (frame_pos == 17)
//                 {
//                     sonar_parse_frame(frame);
//                     frame_pos = 0;
//                 }
//             }
//         }
//     }
// }
//
// /* ========== 发送线程 ========== */
// static void rs485_send_thread(void *parameter)
// {
//     const uint8_t cmd[6] = {0xAA, 0xA0, 0x00, 0x00, 0x00, 0x0A};
//
//     while (1)
//     {
//         rt_kprintf("[STM32] Send measure cmd: ");
//         for (int i = 0; i < 6; i++) rt_kprintf("%02X ", cmd[i]);
//         rt_kprintf("\n");
//
//         // rs485_send(cmd, sizeof(cmd));
//
//         rt_thread_mdelay(2000);
//     }
// }
//
// /* ========== 初始化函数 ========== */
// int sonar_rs485_test_init(void)
// {
//     uart_dev = rt_device_find(UART_NAME);
//     if (!uart_dev)
//     {
//         rt_kprintf("Cannot find device: %s\n", UART_NAME);
//         return -RT_ERROR;
//     }
//
//     struct serial_configure config = RT_SERIAL_CONFIG_DEFAULT;
//     config.baud_rate = BAUD_RATE_9600;
//     config.data_bits = DATA_BITS_8;
//     config.stop_bits = STOP_BITS_1;
//     config.parity    = PARITY_NONE;
//     rt_device_control(uart_dev, RT_DEVICE_CTRL_CONFIG, &config);
//
//     rt_pin_mode(RS485_DE_RE_PIN, PIN_MODE_OUTPUT);
//     rt_pin_write(RS485_DE_RE_PIN, PIN_LOW);
//
//     rt_device_open(uart_dev, RT_DEVICE_FLAG_INT_RX);
//     rt_device_set_rx_indicate(uart_dev, uart_rx_callback);
//
//     rt_sem_init(&rx_sem, "rx_sem", 0, RT_IPC_FLAG_FIFO);
//
//     rt_thread_t rx_tid = rt_thread_create("rs485_recv", rs485_recv_thread, RT_NULL, 2048, 20, 10);
//     if (rx_tid) rt_thread_startup(rx_tid);
//
//     rt_thread_t tx_tid = rt_thread_create("rs485_send", rs485_send_thread, RT_NULL, 2048, 20, 10);
//     if (tx_tid) rt_thread_startup(tx_tid);
//
//     rt_kprintf("[RS485] Sonar test ready (9600 8N1)\n");
//     return RT_EOK;
// }
// // INIT_APP_EXPORT(sonar_rs485_test_init);