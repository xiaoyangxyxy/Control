// #include "rtthread.h"
// #include "canard.h"
//
//
// #include "uavcan.protocol.NodeStatus.h"
// #include "uavcan.equipment.esc.RawCommand.h"
// #include "uavcan.equipment.esc.Status.h"
//
// #include <string.h>   // memcpy
// #include <ipc/completion.h>
// #include "drivers/dev_can.h"
//
// #include "uavcan.equipment.safety.ArmingStatus.h"
// #include "ardupilot.indication.SafetyState.h"
//
// static uint8_t g_arming_status_transfer_id = 0;
// static uint8_t g_safety_state_transfer_id = 0;
//
//
//
//
//
// rt_device_t dronecan_dev;
// static struct rt_semaphore rx_sem;   // 接收信号量
//
// /// ----------------- 全局变量 -----------------
// static CanardInstance g_canard;
// static uint8_t g_canard_memory_pool[2048];   // 内存池
//
// static uint8_t g_node_status_transfer_id = 0;
// static uint8_t g_esc_cmd_transfer_id     = 0;
//
// // ----------------- CAN 接收回调 -----------------
// static rt_err_t can_rx_callback(rt_device_t dev, rt_size_t size)
// {
//     (void)dev; (void)size;
//     rt_sem_release(&rx_sem);
//     return RT_EOK;
// }
//
// /// ----------------- 硬件发送函数（需你实现） -----------------
// static int16_t sendCanFrame(const CanardCANFrame* txf)
// {
//     if (!dronecan_dev){rt_kprintf("sendCanFrame1");return -1;}
//     if (!txf) {rt_kprintf("sendCanFrame2");return -1;}
//
//     struct rt_can_msg msg;
//
//     msg.id = txf->id & CANARD_CAN_FRAME_MAX_CAN_ID; // 截取有效 29-bit ID
//     msg.ide = (txf->id & CANARD_CAN_FRAME_EFF) ? RT_CAN_EXTID : RT_CAN_STDID;
//     msg.rtr = RT_CAN_DTR; // 数据帧
//     msg.len = txf->data_len <= 8 ? txf->data_len : 8; // classic CAN 最多 8 字节
//     memcpy(msg.data, txf->data, msg.len);
//     msg.fd_frame = CAN_CLASSIC_FRAME; // 保持经典 CAN
//
//     /* 使用 RT-Thread CAN 驱动发送 */
//     if (rt_device_write(dronecan_dev, 0, &msg, sizeof(msg)) != sizeof(msg))
//     {
//         rt_kprintf("sendCanFrame: failed ID=0x%X len=%d\n", msg.id, msg.len);
//         return -1;
//     }
//
//     // rt_kprintf("sendCanFrame: OK ID=0x%X len=%d\n", msg.id, msg.len);
//     return 0;
// }
//
// /// ----------------- 回调：是否接收某个消息 -----------------
// static bool shouldAcceptTransfer(const CanardInstance* ins,
//                                  uint64_t* out_data_type_signature,
//                                  uint16_t data_type_id,
//                                  CanardTransferType transfer_type,
//                                  uint8_t source_node_id)
// {
//     (void)ins; (void)transfer_type; (void)source_node_id;
//
//     if (data_type_id == UAVCAN_EQUIPMENT_ESC_STATUS_ID)
//     {
//         *out_data_type_signature = UAVCAN_EQUIPMENT_ESC_STATUS_SIGNATURE;
//         return true;
//     }
//     if (data_type_id ==  UAVCAN_PROTOCOL_NODESTATUS_ID)
//     {
//         *out_data_type_signature = UAVCAN_PROTOCOL_NODESTATUS_SIGNATURE;
//         return true;
//     }
//
//     return false;
// }
//
// #define ESC_COUNT 2
//
// // 存储两个电调的状态
// static struct uavcan_equipment_esc_Status esc_status[ESC_COUNT];
// static bool esc_online[ESC_COUNT] = {false, false};
//
// /// ----------------- 回调：接收消息 -----------------
// static void onTransferReceived(CanardInstance* ins,
//                                CanardRxTransfer* transfer)
// {
//     (void)ins;
//
//     if (transfer->data_type_id == UAVCAN_EQUIPMENT_ESC_STATUS_ID)
//     {
//         struct uavcan_equipment_esc_Status status;
//         if (uavcan_equipment_esc_Status_decode(transfer, &status)==0)
//         {
//             uint8_t idx = status.esc_index;
//             if (idx < ESC_COUNT)
//             {
//                 esc_status[idx] = status;   // 更新状态
//                 esc_online[idx] = true;     // 标记在线
//             }
//             rt_kprintf("[ESC Status] rpm=%d current=%.2f voltage=%.2f  temperature=%.2f  power_rating_pct=%d esc_index=%d \n",
//                        esc_status[0].rpm,
//                        esc_status[0].current,
//                        esc_status[1].voltage,
//                        esc_status[1].temperature,
//                        esc_status[1].power_rating_pct,
//                        esc_status[1].esc_index);
//         }
//
//     }
//     if  (transfer->data_type_id == UAVCAN_PROTOCOL_NODESTATUS_ID)
//     {
//         struct uavcan_protocol_NodeStatus status;
//         if (uavcan_protocol_NodeStatus_decode(transfer, &status)==0)
//         {
//             rt_kprintf("[NodeStatus] uptime=%d health=%d mode=%d\n",
//                        status.uptime_sec,
//                        status.health,
//                        status.mode);
//         }
//     }
// }
//
// /// ----------------- 初始化 -----------------
// static void dronecan_init(void)
// {
//     canardInit(&g_canard,
//                g_canard_memory_pool,
//                sizeof(g_canard_memory_pool),
//                onTransferReceived,
//                shouldAcceptTransfer,
//                NULL);
//
//     g_canard.node_id = 42;   // 本节点 Node ID
//
// }
//
// /// ----------------- 发送 NodeStatus -----------------
// static void sendNodeStatus(void)
// {
//     struct uavcan_protocol_NodeStatus status;
//     status.uptime_sec = (uint32_t)(rt_tick_get() / RT_TICK_PER_SECOND);
//     status.health = UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK;
//     status.mode   = UAVCAN_PROTOCOL_NODESTATUS_MODE_OPERATIONAL;
//     status.sub_mode = 0;
//     status.vendor_specific_status_code = 0;
//
//     uint8_t buffer[UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE];
//     uint32_t size = uavcan_protocol_NodeStatus_encode(&status, buffer);
//
//     canardBroadcast(&g_canard,
//                     UAVCAN_PROTOCOL_NODESTATUS_SIGNATURE,
//                     UAVCAN_PROTOCOL_NODESTATUS_ID,
//                     &g_node_status_transfer_id,
//                     CANARD_TRANSFER_PRIORITY_LOW,
//                     buffer,
//                     (uint16_t)size);
//     g_node_status_transfer_id = (g_node_status_transfer_id + 1) & 31;
// }
//
// static void sendSafetyState(bool unlock)
// {
//     struct ardupilot_indication_SafetyState state;
//     state.status = unlock ? ARDUPILOT_INDICATION_SAFETYSTATE_STATUS_SAFETY_OFF
//                           : ARDUPILOT_INDICATION_SAFETYSTATE_STATUS_SAFETY_ON;
//
//     uint8_t buffer[ARDUPILOT_INDICATION_SAFETYSTATE_MAX_SIZE];
//     uint32_t size = ardupilot_indication_SafetyState_encode(&state, buffer);
//
//     canardBroadcast(&g_canard,
//                     ARDUPILOT_INDICATION_SAFETYSTATE_SIGNATURE,
//                     ARDUPILOT_INDICATION_SAFETYSTATE_ID,
//                     &g_safety_state_transfer_id,
//                     CANARD_TRANSFER_PRIORITY_HIGH,
//                     buffer,
//                     (uint16_t)size);
//     g_safety_state_transfer_id = (g_safety_state_transfer_id + 1) & 31;
// }
// /// ----------------- 发送 ArmingStatus -----------------
// static void sendArmingStatus(uint8_t status_value)
// {
//     struct uavcan_equipment_safety_ArmingStatus msg;
//     msg.status = status_value;   // 0=DISARMED, 1=ARMED, 2=STANDBY 等
//
//     uint8_t buffer[UAVCAN_EQUIPMENT_SAFETY_ARMINGSTATUS_MAX_SIZE];
//     uint32_t size = uavcan_equipment_safety_ArmingStatus_encode(&msg, buffer);
//
//     canardBroadcast(&g_canard,
//                     UAVCAN_EQUIPMENT_SAFETY_ARMINGSTATUS_SIGNATURE,
//                     UAVCAN_EQUIPMENT_SAFETY_ARMINGSTATUS_ID,
//                     &g_arming_status_transfer_id,
//                     CANARD_TRANSFER_PRIORITY_HIGH,
//                     buffer,
//                     (uint16_t)size);
//     g_arming_status_transfer_id = (g_arming_status_transfer_id + 1) & 31;
// }
//
//
// /// ----------------- 发送 ESC 命令 -----------------
// static void sendEscCommand(int16_t thrust)
// {
//     struct uavcan_equipment_esc_RawCommand cmd;
//     cmd.cmd.len = 2;             // 只控制一个电调
//     cmd.cmd.data[0] = 1500;    // 推力值（-8192 ~ 8191）
//     cmd.cmd.data[1] = 500;    // 推力值（-8192 ~ 8191）
//     // cmd.cmd.data[2] = 1500;    // 推力值（-8192 ~ 8191）
//     // cmd.cmd.data[3] = 1500;    // 推力值（-8192 ~ 8191）
//     uint8_t buffer[UAVCAN_EQUIPMENT_ESC_RAWCOMMAND_MAX_SIZE];
//     uint32_t size = uavcan_equipment_esc_RawCommand_encode(&cmd, buffer);
//
//     canardBroadcast(&g_canard,
//                     UAVCAN_EQUIPMENT_ESC_RAWCOMMAND_SIGNATURE,
//                     UAVCAN_EQUIPMENT_ESC_RAWCOMMAND_ID,
//                     &g_esc_cmd_transfer_id,
//                     20,
//                     buffer,
//                     (uint16_t)size);
//     g_esc_cmd_transfer_id = (g_esc_cmd_transfer_id + 1) & 31;
// }
// static rt_err_t can_rx_ind(rt_device_t dev, rt_size_t size)
// {
//     (void)dev;
//     (void)size;
//
//     struct rt_can_msg msg;
//     if (rt_device_read(dronecan_dev, 0, &msg, sizeof(msg)) > 0)
//     {
//         // DroneCAN 转换
//         if (msg.rtr == RT_CAN_RTR) {
//             return RT_EOK;   // 丢弃远程帧
//         }
//
//         CanardCANFrame rx_frame;
//         rx_frame.id = msg.id;
//         if (msg.ide == RT_CAN_EXTID) {
//             rx_frame.id |= CANARD_CAN_FRAME_EFF;  // 必须标记扩展帧
//         }
//
//         rx_frame.data_len = (msg.len > 8) ? 8 : msg.len;
//         memcpy(rx_frame.data, msg.data, rx_frame.data_len);
//
//         rx_frame.iface_id = 0;
//
//         uint64_t ts_usec = rt_tick_get() * (1000000ULL / RT_TICK_PER_SECOND);
//
//         int res = canardHandleRxFrame(&g_canard, &rx_frame, ts_usec);
//         if (res < 0) {
//             rt_kprintf("canardHandleRxFrame error=%d\n", res);
//         }
//     }
//
//     return RT_EOK;
// }
//
// static void dronecan_sem_init(void)
// {
//     rt_sem_init(&rx_sem, "rx_sem", 0, RT_IPC_FLAG_FIFO);
// }
//
//
// #define CAN_DEVICE_NAME "fdcan1"
// /// ----------------- 主任务线程 -----------------
// static void dronecan_task(void *parameter)
// {
//     int16_t thrust = 0;
//     int16_t step   = 500;
//     dronecan_dev = rt_device_find(CAN_DEVICE_NAME);
//     if (!dronecan_dev)
//     {
//         rt_kprintf("CAN device %s not found!\n", CAN_DEVICE_NAME);
//         return;
//     }
//     rt_err_t ret;
//     ret = rt_device_open(dronecan_dev, RT_DEVICE_FLAG_INT_RX | RT_DEVICE_FLAG_INT_TX);
//     if (ret != RT_EOK)
//     {
//         rt_kprintf("CAN open failed!\n");
//         return;
//     }
//     rt_device_set_rx_indicate(dronecan_dev, can_rx_ind);
//
//     for (uint8_t i = 0 ; i <20 ;i ++)
//     {
//         sendEscCommand(thrust);
//
//         for (const CanardCANFrame* txf = canardPeekTxQueue(&g_canard);
//                 txf;
//                 txf = canardPeekTxQueue(&g_canard))
//         {
//              sendCanFrame(txf);
//              canardPopTxQueue(&g_canard);
//         }
//         rt_thread_mdelay(100);
//     }
//
//     sendArmingStatus(UAVCAN_EQUIPMENT_SAFETY_ARMINGSTATUS_STATUS_FULLY_ARMED);
//     for (const CanardCANFrame* txf = canardPeekTxQueue(&g_canard);
//     txf;
//     txf = canardPeekTxQueue(&g_canard))
//     {
//         sendCanFrame(txf);
//         canardPopTxQueue(&g_canard);
//     }
//
//     while (1)
//     {
//         static uint32_t ms = 0 ;
//         if (ms %1000 ==0 )
//         {
//             sendNodeStatus();
//             sendArmingStatus(UAVCAN_EQUIPMENT_SAFETY_ARMINGSTATUS_STATUS_FULLY_ARMED);
//             for (const CanardCANFrame* txf = canardPeekTxQueue(&g_canard);
//                     txf;
//                     txf = canardPeekTxQueue(&g_canard))
//             {
//                 sendCanFrame(txf);
//                 canardPopTxQueue(&g_canard);
//             }
//         }
//         sendEscCommand(thrust);
//         // thrust += step;
//         if (thrust > 2000) { thrust = 2000; step = -100; }
//         if (thrust < -2000)    { thrust = -2000;    step = 100;  }
//
//         // 处理待发送队列
//         for (const CanardCANFrame* txf = canardPeekTxQueue(&g_canard);
//              txf;
//              txf = canardPeekTxQueue(&g_canard))
//         {
//             sendCanFrame(txf);
//             canardPopTxQueue(&g_canard);
//         }
//         ms += 10;
//         rt_thread_mdelay(10); // 10Hz 更新 ESC，1Hz 更新 NodeStatus
//     }
// }
//
// /// ----------------- 启动入口 -----------------
// int dronecan_start(void)
// {
//     dronecan_init();
//     dronecan_sem_init();
//     rt_thread_t tid = rt_thread_create("dronecan",
//                                        dronecan_task,
//                                        RT_NULL,
//                                        4096,
//                                        10,
//                                        10);
//     if (tid != RT_NULL) rt_thread_startup(tid);
//     return 0;
// }
// INIT_APP_EXPORT(dronecan_start);
