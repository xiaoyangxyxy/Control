//
// Created by PC on 2025/10/26.
//
#include "actuator_cmd.h"

#include "controller.h"
#include "stm32h7xx_hal.h"

MCN_DECLARE(control_output);

static McnNode_t         _control_out_nod;
int motor_enable_flag = 0;   // 0 = 停止, 1 = 启动
int pitch_ctrl_enable = 0;   // 0 = 关闭, 1 = 运行

static rt_device_t motor_dev = RT_NULL;;
static struct uavcan_equipment_esc_Status esc_data[ESC_COUNT_MAX];

static pid_ctrl_t pid_rpm;


/* === 上次输出（油门） === */
static int16_t last_throttle[8] = {2293,2293,2293,2293,2293,2293,2293,2293};


/* === 悬停油门基准 === */
#define HOVER_THR -2293
static const int16_t THR_MIN = -3000;
static const int16_t THR_MAX =  3000;

static inline int16_t constrain_f(int16_t v, int16_t lo, int16_t hi) {
    return (v < lo) ? lo : ( (v > hi) ? hi : v );
}

// #define STOP_RPM_TH    80         // 换向时判定停下的阈值
// #define BRAKE_TIME_MAX 200        // 换向刹车最大时间(ms)
// #define RAMP_LIMIT     80         // 每周期最大油门变化量(防突变)
//
// typedef enum {
//     DIR_STOP = 0,
//     DIR_FWD  = 1,
//     DIR_REV  = -1
// } motor_dir_t;
//
// typedef enum {
//     S_IDLE = 0,
//     S_BRAKE,
//     S_RAMP
// } motor_state_t;
//
// static motor_dir_t cur_dir[8] = {0};
// static motor_state_t state[8] = {0};
// static uint32_t brake_timer[8] = {0};
//
// rt_err_t send_actuator_cmd(void)
// {
//     static int initialized = 0;
//     static Control_Out_Bus control_out;
//     int16_t current_rpm[8] = {0};
//     int16_t throttle[8] = {0};
//     static uint32_t last_time = 0;
//
//     uint32_t now = systime_now_ms();
//     float dt = (now - last_time) / 1000.0f;
//
//     /* 第一次调用，仅初始化时间 */
//     if (last_time == 0)
//     {
//         last_time = now;
//         return RT_EOK;
//     }
//     last_time = now;
//
//     /* 关闭动力时输出零 */
//     if (!motor_enable_flag)
//     {
//         memset(throttle, 0, sizeof(throttle));
//         rt_device_write(motor_dev, 0, throttle, sizeof(throttle));
//         return RT_EOK;
//     }
//
//     /* 初始化 hover */
//     if (initialized < 20)
//     {
//         for (int i = 0; i < 8; i++)
//             last_throttle[i] = HOVER_THR;
//         initialized++;
//         rt_device_write(motor_dev, 0, throttle, sizeof(throttle));
//         return RT_EOK;
//     }
//
//     /* 读取目标 */
//     if (mcn_poll(_control_out_nod))
//     {
//         rt_mutex_take(control_output_mutex, RT_WAITING_FOREVER);
//         mcn_copy(MCN_HUB(control_output), _control_out_nod, &control_out);
//         rt_mutex_release(control_output_mutex);
//     }
//
//     /* 读取当前 RPM（正值） */
//     if (get_actuator_rpm(current_rpm) != RT_EOK)
//         return -RT_ERROR;
//
//     /* ---------- 8 路闭环 ---------- */
//     for (int i = 0; i < 8; i++)
//     {
//         float target_rpm_signed = control_out.actuator_rmp[i]; // 允许正负
//         float target_mag = fabsf(target_rpm_signed);            // 幅值
//         float meas_mag = (float)current_rpm[i];                 // 正值测量
//
//         motor_dir_t target_dir =
//             (target_rpm_signed > 0) ? DIR_FWD :
//             (target_rpm_signed < 0) ? DIR_REV : DIR_STOP;
//
//         /* 换向逻辑：如果目标方向与当前方向不同 → 进入刹车模式 */
//         if (target_dir != cur_dir[i])
//         {
//             if (state[i] != S_BRAKE)
//             {
//                 state[i] = S_BRAKE;
//                 brake_timer[i] = 0;
//
//                 /* 刹车时立即输出 0 油门 */
//                 throttle[i] = 0;
//                 last_throttle[i] = 0;
//
//                 /* 重置 PID 避免风积 */
//                 // pid_reset(&pid_rpm[i]);
//                 continue;
//             }
//         }
//
//         /* 刹车阶段：等待 motor 停下来 */
//         if (state[i] == S_BRAKE)
//         {
//             throttle[i] = 0;
//             last_throttle[i] = 0;
//
//             if (meas_mag < STOP_RPM_TH || brake_timer[i] > BRAKE_TIME_MAX)
//             {
//                 cur_dir[i] = target_dir;
//                 state[i] = S_RAMP;
//                 // pid_reset(&pid_rpm[i]);
//             }
//             else
//             {
//                 brake_timer[i] += (uint32_t)(dt * 1000);
//             }
//
//             continue;
//         }
//
//         /* 正常加速/运行 */
//         if (state[i] == S_RAMP)
//         {
//             /* PID 只控制幅值 */
//             float delta_thr = pid_calculate(&pid_rpm,
//                                             target_mag,
//                                             meas_mag,
//                                             dt);
//
//             /* 增量式输出 */
//             int16_t u = last_throttle[i] + (int16_t)delta_thr;
//
//             /* 方向：正负 throttle */
//             if (cur_dir[i] == DIR_REV)
//                 u = -abs(u);
//             else if (cur_dir[i] == DIR_FWD)
//                 u = abs(u);
//             else
//                 u = 0;
//
//             /* 限幅 */
//             if (u > THR_MAX) u = THR_MAX;
//             if (u < -THR_MAX) u = -THR_MAX;
//
//             /* 斜坡限制（防突变） */
//             if (u - last_throttle[i] > RAMP_LIMIT)
//                 u = last_throttle[i] + RAMP_LIMIT;
//             if (last_throttle[i] - u > RAMP_LIMIT)
//                 u = last_throttle[i] - RAMP_LIMIT;
//
//             throttle[i] = u;
//             last_throttle[i] = u;
//         }
//     }
//
//     /* 写入电调 */
//     rt_device_write(motor_dev, 0, throttle, sizeof(throttle));
//
//     return RT_EOK;
// }
uint16_t initialized = 0;
uint16_t time_yaw=0;
extern uint8_t yaw_flag;
extern uint8_t FMS_Mode;
extern uint8_t destination_flag;
uint8_T vx_flag=0;
/* === 主函数：速度闭环控制 === */
rt_err_t send_actuator_cmd(void)
{
    static Control_Out_Bus control_out;
    int16_t current_rpm[8] = {0};
    int16_t throttle[8] = {0};
    static uint32_t last_time = 0;
    uint32_t now = systime_now_ms();
    float dt = (now - last_time) / 1000.0f;
    if (last_time == 0)
    {
        // 第一次调用，初始化 last_time，不进行 PID 计算。
        last_time = now;
         return RT_EOK;  // 直接退出
    }
    // 更新 last_time
    last_time = now;
    // rt_kprintf("dt = %.4f s\n", dt);

    if (!motor_enable_flag)
    {
        for (int i = 0; i < 8; i++)
            throttle[i] = 0;

        rt_device_write(motor_dev, 0, (void *)throttle, sizeof(throttle));
        // rt_kprintf("[actuator] motor disabled, output all zero.\n");
        return RT_EOK;
    }

    /* --- 第一次运行时初始化油门基准 --- */
    if (FMS_Mode==2&&initialized<500)
    {
        // for (int i = 0; i < 4; i++)
            // throttle[0] = 0;
        initialized++;
        throttle[0]=0;
        throttle[1]=0;
        throttle[2]=0;
        throttle[3]=0;
        throttle[4]=0;
        throttle[5]=0;
        throttle[6]=0;
        throttle[7]=0;
        rt_device_write(motor_dev, 0, (void *)throttle, sizeof(throttle));

        // rt_kprintf("[speed loop] 初始化悬停油门基准: %d\n", HOVER_THR);
        return RT_EOK;
    }
    if (FMS_Mode==2&&initialized<600)
    {
        // for (int i = 0; i < 4; i++)
        initialized++;
        throttle[0]=-1600;
        throttle[1]=-1600;
        throttle[2]=-1600;
        throttle[3]=-1600;
        throttle[4]=0;
        throttle[5]=0;
        throttle[6]=0;
        throttle[7]=0;
        rt_device_write(motor_dev, 0, (void *)throttle, sizeof(throttle));
        return RT_EOK;
    }

    /* --- 1) 获取目标转速 --- */
    if (!mcn_poll(_control_out_nod))
    {
        // rt_kprintf("mcn_pollttp fail\n");
        // return -RT_ERROR;
    }
    else
    {
        rt_mutex_take(control_output_mutex, RT_WAITING_FOREVER);
        mcn_copy(MCN_HUB(control_output), _control_out_nod, &control_out);
        rt_mutex_release(control_output_mutex);
    }

        /* --- 2) 读取当前实际转速 --- */
        if (get_actuator_rpm(current_rpm) != RT_EOK)
        {
            rt_kprintf("[rpm] fail\n");
            return -RT_ERROR;
        }

        // rt_kprintf("actuator_rmp: [%d]\n",
        //        control_out.actuator_rmp[0]);

        /* --- 3) 执行四路 PID 闭环 --- */
    for (int i = 0; i < 8; i++)
    {
        // float target_rpm = control_out.actuator_rmp[i];   // 目标正负转速
        // float measured = (float)current_rpm[i];            // 实测为正值
        //
        // /* --- 使用目标的符号恢复方向 --- */
        // float direction = (last_throttle[i] >= 0) ? 1.0f : -1.0f;
        // float signed_rpm = direction * measured;
        //
        // /* --- PID --- */
        // float delta = pid_calculate(&pid_rpm, target_rpm, signed_rpm, dt);
        //
        int16_t new_thr = (int16_t)control_out.actuator_rmp[i];
        //
        // /* --- 限幅 --- */
        // if (new_thr > THR_MAX) new_thr = THR_MAX;
        // if (new_thr < THR_MIN) new_thr = THR_MIN;
        //
        throttle[i] = new_thr;
        // last_throttle[i] = new_thr;
    }

    // if(yaw_flag==0&&FMS_Mode==2)
    // {
    //     // time_yaw=0;
    //     throttle[4]=0;
    //     throttle[5]=0;
    //     throttle[6]=0;
    //     throttle[7]=0;
    // }
    // static uint16_t i=0;
    // if (destination_flag==1&&i<50)
    // {
    //     throttle[4]=0;
    //     throttle[5]=0;
    //     throttle[6]=0;
    //     throttle[7]=0;
    //
    //     i++;
    // }

    // throttle[0]=-1600;
    // throttle[1]=-1600;
    // throttle[2]=-1600;
    // throttle[3]=-1600;
    // if (vx_flag)
    // {
    //     throttle[4]=2200;
    //     throttle[5]=2200;
    //     throttle[6]=2200;
    //     throttle[7]=2200;
    // }
    // else
    // {
    //     throttle[4]=0;
    //     throttle[5]=0;
    //     throttle[6]=0;
    //     throttle[7]=0;
    //
    // }

        // /* --- 4) 写入电调设备 --- */
        rt_device_write(motor_dev, 0, (void *)throttle, sizeof(throttle));

        /* --- 5) 调试输出 --- */
        // rt_kprintf("[speed loop] target: %d %d %d %d | "
        //             "rpm: %d %d %d %d | thr: %d %d %d %d\n",
        //             control_out.actuator_rmp[0], control_out.actuator_rmp[1],
        //             control_out.actuator_rmp[2], control_out.actuator_rmp[3],
        //             current_rpm[0], current_rpm[1], current_rpm[2], current_rpm[3],
        //             throttle[0], throttle[1], throttle[2], throttle[3]);

    return RT_EOK;
}

rt_err_t get_actuator_rpm(int16_t *rpm_array)
{
    if (motor_dev == RT_NULL)
    {
        rt_kprintf("[actuator_cmd] ⚠️ 电调设备未初始化\n");
        return -RT_ERROR;
    }

    if (rpm_array == RT_NULL)
        return -RT_ERROR;

    /* 从设备读取 ESC 数据 */
    // rt_size_t size = rt_device_read(motor_dev, 0, esc_data, sizeof(esc_data));
    // rt_device_read(motor_dev, 0, esc_data, sizeof(esc_data));

    rt_size_t read_bytes = rt_device_read(motor_dev, 0, esc_data, sizeof(esc_data));
    int esc_count = read_bytes / sizeof(struct uavcan_equipment_esc_Status);

    if (esc_count == 0)
    {
        rt_kprintf("[actuator_cmd] ⚠️ 读取电调数据失败\n");
        return -RT_EIO;
    }

    /* 提取 RPM 数据 */
    for (int i = 0; i < 8; i++)
    {
        rpm_array[i] = (int16_t)esc_data[i].rpm;
    }
    static uint16_t esc_debug_cnt = 0;

    // esc_debug_cnt++;
    //
    // if (esc_debug_cnt >= 25)   // 25 * 20ms = 500ms
    // {
    //     esc_debug_cnt = 0;
    //
    //     rt_kprintf(
    //         "[ESC] err=%lu  V=%.2f V  I=%.2f A  T=%.1f C\n",
    //         esc_data[0].error_count,
    //         esc_data[0].voltage,
    //         esc_data[0].current,
    //         esc_data[0].temperature
    //     );
    // }

    return RT_EOK;
}

/*----------------------------------*/
/* 初始化函数：打开 DroneCAN 电调设备 */
/*----------------------------------*/
rt_err_t actuator_cmd_init(void)
{
    _control_out_nod = mcn_subscribe(MCN_HUB(control_output), NULL,NULL);


    motor_dev = rt_device_find("esc_dronecan");
    if (motor_dev == RT_NULL)
    {
        rt_kprintf("[actuator_cmd] ❌ 找不到设备: esc_dronecan\n");
        return -RT_ERROR;
    }

    if (rt_device_open(motor_dev, RT_DEVICE_FLAG_RDWR) != RT_EOK)
    {
        rt_kprintf("[actuator_cmd] ❌ 打开设备失败\n");
        return -RT_ERROR;
    }



    /* 电调上电解锁（ARM） */
    MOTOR_ARM_STATE flag = MOROT_ARMED;
    rt_device_control(motor_dev, MOTOR_ARMED_CMD, &flag);

    rt_kprintf("[actuator_cmd] ✅ 电调初始化完成并已解锁\n");
    /* 初始化速度环 PID 参数 */
    pid_init(&pid_rpm, 0.01f, 0.000f, 0.00f, -600, 600);


    return RT_EOK;
}




static void show_motor_usage(const char* cmd)
{
    rt_kprintf("Usage: %s <command>\n", cmd);
    rt_kprintf("Commands:\n");
    rt_kprintf("  start     - Enable motors\n");
    rt_kprintf("  stop      - Disable motors\n");
    rt_kprintf("  status    - Show current motor status\n");
    rt_kprintf("  help      - Show this help message\n");
}

int motor_ctrl(int argc, char** argv)
{
    if (argc < 2) {
        show_motor_usage(argv[0]);
        return -RT_ERROR;
    }

    const char* command = argv[1];
    rt_err_t result = RT_EOK;

    /* ---------- 电机启停 ---------- */
    if (rt_strcmp(command, "start") == 0)
    {
        motor_enable_flag = 1;
        rt_kprintf("Motors ENABLED. Pitch control is OFF by default.\n");
    }
    else if (rt_strcmp(command, "stop") == 0)
    {
        motor_enable_flag = 0;
        pitch_ctrl_enable = 0;   // ⭐ 关键：停电机必停 pitch
        rt_kprintf("Motors DISABLED. Pitch control DISABLED.\n");
    }
    else if (rt_strcmp(command, "status") == 0)
    {
        rt_kprintf("Motor: %s | Pitch: %s\n",
                   motor_enable_flag ? "ENABLED" : "DISABLED",
                   (motor_enable_flag && pitch_ctrl_enable) ? "ENABLED" : "DISABLED");
    }

    /* ---------- pitch 环控制 ---------- */
    else if (rt_strcmp(command, "pitch") == 0)
    {
        if (argc < 3)
        {
            rt_kprintf("Usage: %s pitch [on|off|status]\n", argv[0]);
            return -RT_ERROR;
        }

        if (rt_strcmp(argv[2], "on") == 0)
        {
            if (!motor_enable_flag)
            {
                rt_kprintf("ERROR: Motor is not enabled. Start motor first.\n");
                return -RT_ERROR;
            }

            pitch_ctrl_enable = 1;
            rt_kprintf("Pitch control ENABLED.\n");
        }
        else if (rt_strcmp(argv[2], "off") == 0)
        {
            pitch_ctrl_enable = 0;
            rt_kprintf("Pitch control DISABLED.\n");
        }
        else if (rt_strcmp(argv[2], "status") == 0)
        {
            rt_kprintf("Pitch control: %s\n",
                       (motor_enable_flag && pitch_ctrl_enable) ? "ENABLED" : "DISABLED");
        }
        else
        {
            rt_kprintf("Unknown pitch command: %s\n", argv[2]);
            return -RT_ERROR;
        }
    }

    /* ---------- vx 环控制 ---------- */
    else if (rt_strcmp(command, "vx") == 0)
    {
        if (argc < 3)
        {
            rt_kprintf("Usage: %s vx [0|1|2|3|status]\n", argv[0]);
            return -RT_ERROR;
        }

        if (rt_strcmp(argv[2], "0") == 0)
        {
            vx_flag = 0;
            rt_kprintf("Vx control DISABLED.\n");
        }
        else if (rt_strcmp(argv[2], "1") == 0)
        {
            vx_flag = 1;
            rt_kprintf("Vx mode 1 ENABLED.\n");
        }
        else if (rt_strcmp(argv[2], "2") == 0)
        {
            vx_flag = 2;
            rt_kprintf("Vx mode 2 ENABLED.\n");
        }
        else if (rt_strcmp(argv[2], "3") == 0)
        {
            vx_flag = 3;
            rt_kprintf("Vy PID control ENABLED.\n");
        }
        else if (rt_strcmp(argv[2], "status") == 0)
        {
            switch (vx_flag)
            {
            case 0:
                rt_kprintf("Vx control: DISABLED\n");
                break;

            case 1:
                rt_kprintf("Vx control: MODE 1\n");
                break;

            case 2:
                rt_kprintf("Vx control: MODE 2\n");
                break;

            case 3:
                rt_kprintf("Vx control: VY PID MODE\n");
                break;

            default:
                rt_kprintf("Vx control: UNKNOWN (%d)\n", vx_flag);
                break;
            }
        }
        else
        {
            rt_kprintf("Unknown vx command: %s\n", argv[2]);
            return -RT_ERROR;
        }
    }

    /* ---------- 帮助 ---------- */
    else if (rt_strcmp(command, "help") == 0)
    {
        show_motor_usage(argv[0]);
    }
    else
    {
        rt_kprintf("Unknown command: %s\n", command);
        show_motor_usage(argv[0]);
        return -RT_ERROR;
    }

    return result;
}


MSH_CMD_EXPORT(motor_ctrl, "Motor control tool - start/stop/status/help");
