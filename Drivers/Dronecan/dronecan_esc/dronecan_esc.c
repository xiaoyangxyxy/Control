// #include "uMCN.h"
#include "dronecan_esc.h"

#include "uMCN.h"
#include "dronecan.h"



motor_dev_t* motor_dev ;
MCN_DEFINE(mcn_esc_cmd, (sizeof(rt_int16_t)*ESC_COUNT_MAX));

static struct uavcan_equipment_esc_Status esc_status[ESC_COUNT_MAX];
bool esc_online[ESC_COUNT_MAX] = {false, false};
static bool esc_updated[ESC_COUNT_MAX] = {false};
/*-----------------------------------------------
 * UAVCAN 消息封装
 *----------------------------------------------*/

void sendArmingStatus(void)
{
    struct uavcan_equipment_safety_ArmingStatus msg;
    static rt_uint8_t g_arming_status_transfer_id = 0;
    if (motor_dev == NULL)return;

    if (motor_dev->armed_flag == MOROT_ARMED)
    {
        msg.status = UAVCAN_EQUIPMENT_SAFETY_ARMINGSTATUS_STATUS_FULLY_ARMED;
    }else
    {
        msg.status = UAVCAN_EQUIPMENT_SAFETY_ARMINGSTATUS_STATUS_DISARMED;

    }
    uint8_t buf[UAVCAN_EQUIPMENT_SAFETY_ARMINGSTATUS_MAX_SIZE];
    uint32_t size = uavcan_equipment_safety_ArmingStatus_encode(&msg, buf);

    canardBroadcast(&g_canard,
                    UAVCAN_EQUIPMENT_SAFETY_ARMINGSTATUS_SIGNATURE,
                    UAVCAN_EQUIPMENT_SAFETY_ARMINGSTATUS_ID,
                    &g_arming_status_transfer_id,
                    CANARD_TRANSFER_PRIORITY_HIGH,
                    buf, (uint16_t)size);
}

static void sendSafetyState(bool unlock)
{
    struct ardupilot_indication_SafetyState state;
    static rt_uint8_t g_safety_state_transfer_id = 0;
    state.status = unlock ? ARDUPILOT_INDICATION_SAFETYSTATE_STATUS_SAFETY_OFF
                          : ARDUPILOT_INDICATION_SAFETYSTATE_STATUS_SAFETY_ON;

    uint8_t buffer[ARDUPILOT_INDICATION_SAFETYSTATE_MAX_SIZE];
    uint32_t size = ardupilot_indication_SafetyState_encode(&state, buffer);

    canardBroadcast(&g_canard,
                    ARDUPILOT_INDICATION_SAFETYSTATE_SIGNATURE,
                    ARDUPILOT_INDICATION_SAFETYSTATE_ID,
                    &g_safety_state_transfer_id,
                    CANARD_TRANSFER_PRIORITY_HIGH,
                    buffer,
                    (uint16_t)size);
    g_safety_state_transfer_id = (g_safety_state_transfer_id + 1) & 31;
}

void sendEscCommand(int16_t *cmd_array)
{
    struct uavcan_equipment_esc_RawCommand msg;
    static rt_uint8_t g_esc_cmd_transfer_id = 0;

    if (cmd_array == RT_NULL)
        return;

    /* 设置命令数组长度 */
    msg.cmd.len = motor_dev->motor_num;

    /* 拷贝命令数据 */
    for (uint8_t i = 0; i < motor_dev->motor_num; i++)
    {
        /* DroneCAN ESC命令单位为int16_t（推力或转速值）
           例如：1000~2000；可根据你的控制逻辑调整 */
        msg.cmd.data[i] = cmd_array[i];
    }

    /* 编码并发送广播 */
    uint8_t buf[UAVCAN_EQUIPMENT_ESC_RAWCOMMAND_MAX_SIZE];
    uint32_t size = uavcan_equipment_esc_RawCommand_encode(&msg, buf);

    canardBroadcast(&g_canard,
                    UAVCAN_EQUIPMENT_ESC_RAWCOMMAND_SIGNATURE,
                    UAVCAN_EQUIPMENT_ESC_RAWCOMMAND_ID,
                    &g_esc_cmd_transfer_id,
                    CANARD_TRANSFER_PRIORITY_HIGH,
                    buf, (uint16_t)size);

    /* 更新传输ID */
    g_esc_cmd_transfer_id = (g_esc_cmd_transfer_id + 1) & 31;

    // struct uavcan_equipment_esc_RawCommand cmd;
    // cmd.cmd.len = 2;
    // cmd.cmd.data[0] = 2000;
    // cmd.cmd.data[1] = 2000;    // 推力值（-8192 ~ 8191）
    // uint8_t buffer[UAVCAN_EQUIPMENT_ESC_RAWCOMMAND_MAX_SIZE];
    // uint32_t size = uavcan_equipment_esc_RawCommand_encode(&cmd, buffer);
    //
    // canardBroadcast(&g_canard,
    //                 UAVCAN_EQUIPMENT_ESC_RAWCOMMAND_SIGNATURE,
    //                 UAVCAN_EQUIPMENT_ESC_RAWCOMMAND_ID,
    //                 &g_esc_cmd_transfer_id,
    //                 20,
    //                 buffer,
    //                 (uint16_t)size);
    // g_esc_cmd_transfer_id = (g_esc_cmd_transfer_id + 1) & 31;
}

/*-----------------------------------------------
 * motor_dev 框架接口实现
 *----------------------------------------------*/
static rt_err_t esc_write(motor_dev_t *dev, rt_off_t pos,const void *buffer,rt_size_t size)
{
    RT_ASSERT(dev);
    RT_ASSERT(buffer);
    // buffer 是上层传来的电机指令数组（float/int16_t 都行）
    rt_int16_t command_buf[ESC_COUNT_MAX] = {0};
    for (rt_size_t i = 0; i < size/sizeof(command_buf[0]); i++)
    {
        command_buf[i]= *((rt_int16_t *)(buffer)+i);
    }
    // 发布 esc_cmd 话题，让 DroneCAN 线程能接收到
    rt_err_t res = mcn_publish(MCN_HUB(mcn_esc_cmd), command_buf);
    if (res != RT_EOK)
    {
        rt_kprintf("ESC: publish esc_cmd failed! err=%d\n", res);
    }


    return RT_EOK;
}

static rt_err_t esc_control(motor_dev_t *dev, int cmd, void *arg)
{
    RT_ASSERT(dev);
    rt_kprintf("control test\r\n");
    switch (cmd)
    {
    case MOTOR_ARMED_CMD:
        RT_ASSERT(arg);
        dev->armed_flag = *(MOTOR_ARM_STATE *)arg;
        rt_kprintf("[ESC] %d\n",dev->armed_flag);
        break;
    default:
        rt_kprintf("[ESC] Unknown cmd=%d\n", cmd);
        return -RT_ERROR;
    }
    return RT_EOK;
}
static void esc_status_callback(CanardRxTransfer* transfer)
{
    struct uavcan_equipment_esc_Status status;
    if (uavcan_equipment_esc_Status_decode(transfer, &status) == 0)
    {
        uint8_t idx = status.esc_index;
        if (idx < ESC_COUNT_MAX)
        {
            // 临界区保护，防止 esc_read() 同时访问
            rt_base_t level = rt_hw_interrupt_disable();
            esc_status[idx] = status;
            esc_online[idx] = true;
            esc_updated[idx] = true;
            rt_hw_interrupt_enable(level);
        }
        // rt_kprintf("[ESC %d] rpm=%d current=%.2f voltage=%.2f temp=%.2f\n",
        //                       esc_status[0].esc_index,
        //                       esc_status[0].rpm,
        //                       esc_status[0].current,
        //                       esc_status[0].voltage,
        //                       esc_status[0].temperature);
    }
}

static rt_size_t esc_read(motor_dev_t *dev, rt_off_t pos, void *data, rt_size_t size)
{
    RT_ASSERT(dev);
    RT_ASSERT(data);
    /* 进入临界区，防止 ISR 更新 esc_status[] */
    rt_base_t level = rt_hw_interrupt_disable();

    rt_size_t count = 8;   // 假设为 8
    rt_size_t bytes = count * sizeof(struct uavcan_equipment_esc_Status);

    if (size >= bytes)
    {
        memcpy(data, esc_status, bytes);
        rt_hw_interrupt_enable(level);
        return bytes;   // 返回拷贝的字节数（8个 ESC）
    }

    rt_hw_interrupt_enable(level);
    return 0;
}

// void esc_status_callback();

/*-----------------------------------------------
 * 设备注册部分
 *----------------------------------------------*/
static const struct motor_ops esc_ops = {
    .motor_write  = esc_write,
    .motor_control = esc_control,
    .motor_read    = esc_read,
};


int drv_esc_actuator_init(void)
{
    motor_dev = rt_calloc(1, sizeof(motor_dev_t));
    if (!motor_dev)
        return -1;
    motor_dev->ops = &esc_ops;
    motor_dev->bus_type = MOTOR_TYPE_DRONECAN_ESC;
    motor_dev->config = (struct motor_configure)MOTOR_CONFIG_DEFAULT;
    motor_dev->armed_flag = MOROT_DISARMED;
    motor_dev->motor_num = 8;
    // motor_dev->parent.user_data = ;

    mcn_advertise(MCN_HUB(mcn_esc_cmd), NULL);


    // dronecan_register_callback(UAVCAN_EQUIPMENT_ESC_STATUS_ID, esc_status_callback);
    rt_kprintf("[ESC] Registering DroneCAN ESC device...\n");
    return hal_motor_register(motor_dev, "esc_dronecan", RT_DEVICE_FLAG_RDWR, motor_dev);
}
INIT_DEVICE_EXPORT(drv_esc_actuator_init);




static McnNode_t esc_sub = RT_NULL;   // ✅ 使用 McnNode_t 替代 mcn_sub_t

#define ESC_TIMEOUT_MS 100

#define DRONECAN_TASK_TIMER_MS 20

#define ARMSTATUS_INTERVAL_MS 40
#define SAFETY_INTERVAL_MS    400

#define ESC_STOP_CMD   0
#define ESC_IDLE_CMD   1350      // 你实测的中值
#define ESC_SPIN_MIN   1300      // ⚠️ 关键：最小可稳定转动油门


static void dronecan_esc_entry(void *parameter)
{
    int32_t dronecan_armstatus_timer = ARMSTATUS_INTERVAL_MS;
    int32_t dronecan_safety_timer = SAFETY_INTERVAL_MS;

    static int16_t esc_cmd[ESC_COUNT_MAX]  = {0};
    static int16_t zero_cmd[ESC_COUNT_MAX] = {0};
    static int16_t idle_cmd[ESC_COUNT_MAX] = {0};
    static int16_t stop_cmd[ESC_COUNT_MAX] = {0};

    uint32_t last_update_time = 0;         // 最近一次有效消息的时间戳
    rt_sem_t esc_cmd_sem = rt_sem_create("esc_cmd_sem", 1, RT_IPC_FLAG_FIFO);
    /* 订阅话题 */
    esc_sub = mcn_subscribe(MCN_HUB(mcn_esc_cmd), esc_cmd_sem, NULL);
    for (int i = 0; i < ESC_COUNT_MAX; i++)
    {
        stop_cmd[i] = ESC_STOP_CMD;
        idle_cmd[i] = ESC_IDLE_CMD;
        zero_cmd[i] = ESC_STOP_CMD;
    }
     idle_cmd[0]=1350;
    idle_cmd[1]=1360;
    idle_cmd[2]=1270;
     idle_cmd[3]=1290;
    if (esc_sub == RT_NULL)
    {
        rt_kprintf("ESC: subscribe esc_cmd failed!\n");
        return;
    }
    rt_int16_t init_cnt = 20;
    while (init_cnt--)
    {
        {
            /* 未ARMED：始终发送全零 */
            sendEscCommand(zero_cmd);
            dronecan_send_pending_frames();
        }
        rt_thread_mdelay(100);
    }
    while (1)
    {
        if (dronecan_armstatus_timer <=0 )
        {
            dronecan_armstatus_timer = ARMSTATUS_INTERVAL_MS;
            sendArmingStatus();
            dronecan_send_pending_frames();
        }
        // if (dronecan_safety_timer <=0 )
        // {
        //     dronecan_safety_timer = SAFETY_INTERVAL_MS;
        //     sendSafetyState(ARDUPILOT_INDICATION_SAFETYSTATE_STATUS_SAFETY_OFF);
        //     dronecan_send_pending_frames();
        // }
        dronecan_safety_timer-=DRONECAN_TASK_TIMER_MS;
        dronecan_armstatus_timer-=DRONECAN_TASK_TIMER_MS;

        if (motor_dev && motor_dev->armed_flag == MOROT_ARMED)
        {
            /* 尝试从uMCN读取新的电机命令 */
            if (mcn_poll_sync(esc_sub, DRONECAN_TASK_TIMER_MS))
            {
                // 收到新消息
                if (mcn_copy(MCN_HUB(mcn_esc_cmd), esc_sub, esc_cmd) != RT_EOK)
                {
                    rt_kprintf("ESC: copy esc_cmd failed!\n");
                }
                for (int i = 0; i < ESC_COUNT_MAX; i++)
                {
                    int16_t cmd  = esc_cmd[i];
                    int16_t idle = idle_cmd[i];

                    /* 1️⃣ 明确停机 */
                    if (cmd == 0)
                    {
                        esc_cmd[i] = ESC_STOP_CMD;
                        continue;
                    }

                    /* 2️⃣ 正转：0 < cmd < +idle */
                    if (cmd > 0 && cmd < abs(idle))
                    {
                        esc_cmd[i] = abs(idle);
                        continue;
                    }

                    /* 3️⃣ 反转：0 > cmd > -idle */
                    if (cmd < 0 && cmd > -abs(idle))
                    {
                        esc_cmd[i] = -abs(idle);
                        continue;
                    }

                    /* 4️⃣ 其余情况：直接放行 */
                }
                // rt_kprintf("11111111111111111111esc rev cmd %d %d %d %d\r\n",esc_cmd[0],esc_cmd[1],esc_cmd[2],esc_cmd[3]);
                sendEscCommand(esc_cmd);
                dronecan_send_pending_frames();
                // rt_kprintf("1!\n");
            }
            else
            {
                // rt_kprintf("0!\n");
                // 超时未收到新消息
                sendEscCommand(stop_cmd);
                dronecan_send_pending_frames();
            }
        }
        else
        {
            // rt_kprintf("0!\n");
            /* 未ARMED：始终发送全零 */
            sendEscCommand(stop_cmd);
            dronecan_send_pending_frames();
        }


        rt_thread_mdelay(DRONECAN_TASK_TIMER_MS);
    }
}

int dronecan_esc_task_init(void)
{

    dronecan_register_callback(UAVCAN_EQUIPMENT_ESC_STATUS_ID, esc_status_callback);
    rt_thread_t tid = rt_thread_create("can_hb",
                                       dronecan_esc_entry,
                                       RT_NULL,
                                       2048,
                                       9,
                                       10);
    if (tid)
        rt_thread_startup(tid);

    return 0;
}
INIT_APP_EXPORT(dronecan_esc_task_init); // 系统启动时自动运行