#include "ins.h"
#include "rtthread.h"
#include "uMCN.h"
#include "mavlink_tcp.h"
#include "systime.h"
#include "hal/SENSOR/dev_sensor.h" /* sensor_volt_curr_data_t */
#define MAX_HUB_COUNT 8

typedef struct {
    struct mcn_hub * hub;                         // MCN Hub 指针
    void (*pack_func)(void* data, mavlink_message_t* msg); // 封装函数
    uint32_t period_ms;                     // 发送周期
    uint32_t last_send_time;                // 上次发送时间
} mav_hub_cfg_t;

static mav_hub_cfg_t hub_list[MAX_HUB_COUNT];
static int hub_count = 0;

// ----------------- MAVLink 封装函数 -----------------

// 姿态 + 角速度
void ins_attitude_pack(void* data, mavlink_message_t* msg)
{
    INS_Out_Bus* ins_out = (INS_Out_Bus*)data;
    mavlink_msg_attitude_pack(
        MAVLINK_SYSTEM_ID,                  // sysid
        1,                // compid
        msg,
        systime_now_ms(),
        ins_out->psi *57.29577951308232f, // yaw (rad to deg)
        ins_out->theta *57.29577951308232f, // pitch (rad to deg)
        ins_out->phi *57.29577951308232f, // roll
        0,
        0,
        0
    );
}

//深度计
void ins_depth_pack(void* data, mavlink_message_t* msg)
{
    INS_Out_Bus* ins_out = (INS_Out_Bus*)data;

    // 如果数据有效
    if (ins_out) {
        mavlink_msg_named_value_float_pack(
            MAVLINK_SYSTEM_ID,      // sysid
            1,                      // compid
            msg,
            systime_now_ms(),       // 时间戳
            "Depth",                // 名称（6字符内）
            ins_out->h_R            // 深度值，单位: m
        );
    }
}

//电机数据
void send_esc_status(void* data, mavlink_message_t* msg)
{
    // TODO: 创建 MCN_HUB(esc_status) 并在此处订阅
    // 目前仅为测试代码，发送假数据
    uint64_t time_usec = systime_now_us();
    // ESC_Data* esc_data = (ESC_Data*)data;
    int32_t rpm = 1111;
    float voltage = 16.2f;
    float current = 17.2f;

    for (uint8_t i = 0; i < 8; i++)
    {
        mavlink_msg_esc_status_pack(
    MAVLINK_SYSTEM_ID,
    1,
    msg,
    i,
    time_usec,
    &rpm,
    &voltage,
    &current
);

        // 注意这里不要直接发送，交给线程统一发送
        mavlink_tcp_send(msg);
    }
}

//todo 修改对应的参数
void heartbeat_pack(void* data, mavlink_message_t* msg)
{
    mavlink_msg_heartbeat_pack(
        MAVLINK_SYSTEM_ID,
        0,
        msg,
        MAV_TYPE_GENERIC,
        MAV_AUTOPILOT_GENERIC,
        MAV_MODE_MANUAL_ARMED,
        0,
        MAV_STATE_ACTIVE);
}

// 电源监测（电压/电流/功率）
// voltage: V, current: A, power: W
static void monitor_power_pack(void* data, mavlink_message_t* msg)
{
    const sensor_volt_curr_data_t* vcp = (const sensor_volt_curr_data_t*)data;

    /* MAVLink BATTERY_STATUS 主要字段：
     *  - voltages[]: mV (uint16_t)
     *  - current_battery: cA (int16_t)
     *  本项目的 monitor_power 给的是总线电压/电流/功率，更贴近电池/母线状态。
     */
    uint16_t voltages[10];
    for (int i = 0; i < 10; i++) voltages[i] = UINT16_MAX; /* UINT16_MAX 表示未知 */

    float v = vcp ? vcp->voltage : 0.0f;
    float a = vcp ? vcp->current : 0.0f;

    int32_t mv = (int32_t)(v * 1000.0f);
    if (mv < 0) mv = 0;
    if (mv > 65534) mv = 65534;
    voltages[0] = (uint16_t)mv;

    int32_t ca = (int32_t)(a * 100.0f);
    if (ca < -32768) ca = -32768;
    if (ca > 32767) ca = 32767;

    uint16_t voltages_ext[4];
    for (int i = 0; i < 4; i++) voltages_ext[i] = 0;

    mavlink_msg_battery_status_pack(
        MAVLINK_SYSTEM_ID,
        1,
        msg,
        0, /* id */
        MAV_BATTERY_FUNCTION_ALL,
        MAV_BATTERY_TYPE_UNKNOWN,
        INT16_MAX, /* temperature unknown */
        voltages,
        (int16_t)ca,
        -1, /* current_consumed unknown */
        -1, /* energy_consumed unknown */
        -1, /* battery_remaining unknown */
        0,  /* time_remaining unknown */
        MAV_BATTERY_CHARGE_STATE_UNDEFINED,
        voltages_ext,
        0,  /* mode */
        0   /* fault_bitmask */
    );
}


// 添加 Hub 接口
void mavlink_add_hub(struct mcn_hub * hub, void (*pack_func)(void*, mavlink_message_t*), uint32_t period_ms)
{
    if (hub_count < MAX_HUB_COUNT)
    {
        hub_list[hub_count].hub = hub;
        hub_list[hub_count].pack_func = pack_func;
        hub_list[hub_count].period_ms = period_ms;
        hub_list[hub_count].last_send_time = 0;
        hub_count++;
    }
}

MCN_DECLARE(ins_output);
MCN_DECLARE(monitor_power);
MCN_DECLARE(monitor_temp_humi);

// forward declaration for humidity-only pack
static void monitor_humi_pack(void* data, mavlink_message_t* msg);
// 初始化所有 hub（运行时调用）
void mavlink_tx_hub_init(void)
{
    // MCN_DECLARE(ins_output) 必须在其他地方声明
    /* 姿态数据 100Hz */
    mavlink_add_hub(MCN_HUB(ins_output), ins_attitude_pack, 10);

    /* 深度数据 10Hz，复用 ins_output 数据源 */
    mavlink_add_hub(MCN_HUB(ins_output), ins_depth_pack, 100);

    /* 心跳包 1Hz，无数据源 */
    mavlink_add_hub(RT_NULL, heartbeat_pack, 1000);

    // mavlink_add_hub(RT_NULL, send_esc_status, 50);

    /* 电源监测：电压/电流（BATTERY_STATUS） 5Hz */
    mavlink_add_hub(MCN_HUB(monitor_power), monitor_power_pack, 200);

    /* 温湿度：仅湿度（NAMED_VALUE_FLOAT: "SHT_H"），5Hz */
    mavlink_add_hub(MCN_HUB(monitor_temp_humi), monitor_humi_pack, 200);

    for (int i = 0; i < hub_count; i++)
    {
        if (hub_list[i].hub)
            mcn_subscribe(hub_list[i].hub, NULL, NULL);
    }
    // 如果以后有新的 hub，只需再次调用 mavlink_add_hub
}

// humidity-only pack: fill a single NAMED_VALUE_FLOAT with name "SHT_H"
static void monitor_humi_pack(void* data, mavlink_message_t* msg)
{
    const sensor_temp_humi_data_t *th = (const sensor_temp_humi_data_t *)data;
    float humi = th ? th->humidity : 0.0f;
    mavlink_msg_named_value_float_pack(
        MAVLINK_SYSTEM_ID,
        1,
        msg,
        systime_now_ms(),
        "SHT_H",
        humi
    );
}

// ----------------- 发送线程 -----------------

static void mavlink_tx_thread(void* parameter)
{
    mavlink_message_t msg;

    while (1)
    {
        uint32_t now = systime_now_ms();

        for (int i = 0; i < hub_count; i++)
        {
            if (now - hub_list[i].last_send_time >= hub_list[i].period_ms)
            {
                /* 根据最大 hub 数据类型调整大小（现状保持不引入动态分配） */
                uint8_t data_buf[128];
                void *data = (void*)data_buf;

                if (hub_list[i].hub == RT_NULL)
                {
                    // hub_list[i].pack_func(data, &msg);
                    // mavlink_tcp_send(&msg);
                }
                else if (mcn_copy_from_hub(hub_list[i].hub, data) == RT_EOK)
                {
                    hub_list[i].pack_func(data, &msg);
                    mavlink_tcp_send(&msg);
                }
                else
                {
                    // rt_kprintf("mcn_copy_from_hub failed\r\n");
                }

                hub_list[i].last_send_time = now;
            }
        }

        rt_thread_mdelay(10); // 10ms 精度循环
    }
}

// ----------------- 初始化函数 -----------------

int  mavlink_tx_init(void)
{
    // 初始化 hub 列表
    mavlink_tx_hub_init();
    // 创建发送线程
    rt_thread_t tid = rt_thread_create("mav_tx",
                                       mavlink_tx_thread,
                                       RT_NULL,
                                       2048,
                                       15,
                                       10);
    if (tid != RT_NULL)
        rt_thread_startup(tid);
    return 0;
}
// INIT_APP_EXPORT(mavlink_tx_init);