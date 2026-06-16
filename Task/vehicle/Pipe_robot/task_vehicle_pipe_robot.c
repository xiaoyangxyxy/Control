/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2025-05-11     PC       the first version
 */
#include "task_vehicle_pipe_robot.h"

#define EVENT_VEHICLE_UPDATE (1 << 0)
static struct rt_timer timer_vehicle;
static struct rt_event event_vehicle;

rt_thread_t vehicle_thread_handle;

static void timer_vehicle_update(void* parameter)
{
    rt_event_send(&event_vehicle, EVENT_VEHICLE_UPDATE);
}

void task_vehicle_entry(void* parameter)
{
    static uint32_t time_start = 0;
    uint32_t time_now;
    rt_err_t res;
    rt_uint32_t recv_set = 0;
    uint32_t timestamp;
    uint32_t wait_set = EVENT_VEHICLE_UPDATE;
    while (1) {
        res = rt_event_recv(&event_vehicle, wait_set, RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR, RT_WAITING_FOREVER, &recv_set);
        if (res == RT_EOK) {
             if (recv_set & EVENT_VEHICLE_UPDATE) {
                 time_now = systime_now_ms();
                 /* record loop start time */
                 if (time_start == 0) {
                     time_start = time_now;
                 }
                 /* the model simulation start from 0, so we calcualtet the timestamp relative to start time */
                 timestamp = time_now - time_start;


                 sensor_collect();//数据采集

                 /* run INS model */
                 PERIOD_EXECUTE3(ins_step,ins_model_info.period, time_now, ins_interface_step(timestamp););//传感器姿态解算
                 PERIOD_EXECUTE3(fms_step, fms_model_info.period, time_now, fms_interface_step(timestamp););//上位机数据解析
                 PERIOD_EXECUTE3(control_step, control_model_info.period, time_now, control_interface_step(timestamp););//控制解算
                 // PERIOD_EXECUTE3(actuator_send, 20, time_now,send_actuator_cmd(););
                 send_actuator_cmd();//电机油门输出
             }
         }

    }
}


int vehicle_task_init(void){


    if (rt_event_init(&event_vehicle, "vehicle", RT_IPC_FLAG_FIFO) != RT_EOK) {
        return RT_ERROR;
    }
    actuator_cmd_init();
    rt_thread_mdelay(6000);
    // actuator_init();
    /* 创建线程，名称是 ins ，入口是 ins_thread_entry */
    vehicle_thread_handle = rt_thread_create("vehicle",
                                        task_vehicle_entry,NULL,
                                        10 * 1024,8, 10);

    /* 如果获得线程控制块，启动这个线程 */
    if (vehicle_thread_handle != RT_NULL)
       rt_thread_startup(vehicle_thread_handle);

    rt_timer_init(&timer_vehicle, "vehicle", timer_vehicle_update, RT_NULL, 1, RT_TIMER_FLAG_PERIODIC | RT_TIMER_FLAG_HARD_TIMER);
    if (rt_timer_start(&timer_vehicle) != RT_EOK) {
        return RT_ERROR;
    }

    ins_interface_init();
    control_interface_init();
    fms_interface_init();
    return 0;
}
INIT_APP_EXPORT(vehicle_task_init);
