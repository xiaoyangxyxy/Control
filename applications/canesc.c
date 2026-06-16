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
// #define CAN_DEVICE_NAME "fdcan1"
//
// #define ESC_COUNT 2      //电调数
//
// #define ESC_CTRL_ARM        0x01
// #define ESC_CTRL_DISARM     0x02
//
// // 存储两个电调的状态
// static struct uavcan_equipment_esc_Status esc_status[ESC_COUNT];
// static bool esc_online[ESC_COUNT] = {false, false};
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
// static uint8_t g_arming_status_transfer_id = 0;
// static uint8_t g_safety_state_transfer_id = 0;
//
// struct esc_device
// {
//     struct rt_device parent;
// };
// static struct esc_device esc_dev;
//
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
//     if (!dronecan_dev || !txf) return -1;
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
             // if (idx < ESC_COUNT)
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
// static void sendEscCommand(int16_t cmd0, int16_t cmd1)
// {
//     struct uavcan_equipment_esc_RawCommand cmd;
//     cmd.cmd.len = ESC_COUNT;
//     cmd.cmd.data[0] = cmd0;
//     cmd.cmd.data[1] = cmd1;    // 推力值（-8192 ~ 8191）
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
// static int16_t thrust[8] = {0};     /* 推力数组 */
//
// static void dronecan_sem_init(void)
// {
//     rt_sem_init(&rx_sem, "rx_sem", 0, RT_IPC_FLAG_FIFO);
// }
// static rt_mutex_t thrust_mutex = RT_NULL;
// static int mutex_init(void)
// {
//     /* 创建一个互斥锁 */
//     thrust_mutex = rt_mutex_create("thrust_mutex", RT_IPC_FLAG_PRIO);
//     if (thrust_mutex == RT_NULL)
//     {
//         rt_kprintf("Failed to create mutex!\n");
//         return -1;
//     }
//     rt_kprintf("Mutex created successfully!\n");
//     return 0;
// }
// int thrust_set(int index, int16_t value)
// {
//     if (index < 0 || index >= 8)
//     {
//         rt_kprintf("Invalid thrust index: %d\n", index);
//         return -1;
//     }
//
//     if (rt_mutex_take(thrust_mutex, RT_WAITING_FOREVER) == RT_EOK)
//     {
//         thrust[index] = value;
//         rt_mutex_release(thrust_mutex);
//         return 0;
//     }
//     else
//     {
//         rt_kprintf("Failed to lock thrust mutex!\n");
//         return -1;
//     }
// }
//
//
//
// static void esc_task(void *parameter)
// {
//
//     int step = 100;
//     mutex_init();
//     // for (uint8_t i = 0; i < 20; i++)
//     // {
//     //     sendEscCommand(50, 50);
//     //
//     //     for (const CanardCANFrame* txf = canardPeekTxQueue(&g_canard);
//     //          txf;
//     //          txf = canardPeekTxQueue(&g_canard))
//     //     {
//     //         sendCanFrame(txf);
//     //         canardPopTxQueue(&g_canard);
//     //     }
//     //     rt_thread_mdelay(100);
//     //
//     // }
//
//     // sendArmingStatus(UAVCAN_EQUIPMENT_SAFETY_ARMINGSTATUS_STATUS_FULLY_ARMED);
//
//     for (const CanardCANFrame* txf = canardPeekTxQueue(&g_canard);
//      txf;
//      txf = canardPeekTxQueue(&g_canard))
//     {
//         sendCanFrame(txf);
//         canardPopTxQueue(&g_canard);
//     }
//     rt_thread_mdelay(10);
//     // thrust0 = 100;
//     // thrust1 = 100;
//     while (1)
//     {
//         static uint32_t ms = 0;
//         if (rt_mutex_take(my_mutex, RT_WAITING_FOREVER) == RT_EOK)
//         {
//
//
//
//
//             if (ms % 1500 ==0)
//             {
//                 sendArmingStatus(UAVCAN_EQUIPMENT_SAFETY_ARMINGSTATUS_STATUS_FULLY_ARMED);
//                 sendNodeStatus();
//                  sendEscCommand(thrust0, thrust1);
//
//                 for (const CanardCANFrame* txf = canardPeekTxQueue(&g_canard);
//                      txf;
//                      txf = canardPeekTxQueue(&g_canard))
//                 {
//                     sendCanFrame(txf);
//                     canardPopTxQueue(&g_canard);
//                 }
//             }
//             // sendArmingStatus(UAVCAN_EQUIPMENT_SAFETY_ARMINGSTATUS_STATUS_FULLY_ARMED);
//             sendEscCommand(thrust0, thrust1);
//             for (const CanardCANFrame* txf = canardPeekTxQueue(&g_canard);
//              txf;
//              txf = canardPeekTxQueue(&g_canard))
//             {
//                 sendCanFrame(txf);
//                 canardPopTxQueue(&g_canard);
//             }
//             thrust0 += step;
//             thrust1 += step;
//             if (thrust0 > 2000) { thrust0 = 2000; step = -100; }
//             if (thrust0 < -2000) { thrust0 = -2000; step = 100; }
//             ms+=10;
//             rt_thread_mdelay(10); // 20Hz
//         }
//         rt_mutex_release(my_mutex);  /* 释放互斥锁 */
//     }
//
// }
//
//
//
// /* ================== RT-Thread 设备接口实现 ================== */
// static rt_err_t esc_init(rt_device_t dev) { return RT_EOK; }
//
// static rt_err_t esc_open(rt_device_t dev, rt_uint16_t oflag)
// {
//     dronecan_dev = rt_device_find(CAN_DEVICE_NAME);
//     if (!dronecan_dev) return -RT_ERROR;
//
//     if (rt_device_open(dronecan_dev, RT_DEVICE_FLAG_INT_RX | RT_DEVICE_FLAG_INT_TX) != RT_EOK)
//         return -RT_ERROR;
//     dronecan_init();
//     rt_device_set_rx_indicate(dronecan_dev, can_rx_ind);
//
//
//     rt_thread_t tid = rt_thread_create("esc_task", esc_task, NULL, 4096, 10, 10);
//     if (tid) rt_thread_startup(tid);
//     return RT_EOK;
// }
//
// static rt_err_t esc_close(rt_device_t dev) { return RT_EOK; }
//
// static rt_ssize_t esc_read(rt_device_t dev, rt_off_t pos, void* buffer, rt_size_t size)
// {
//     if (pos >= ESC_COUNT) return 0;
//     if (!esc_online[pos]) return 0;
//
//     if (size >= sizeof(struct uavcan_equipment_esc_Status))
//     {
//         memcpy(buffer, &esc_status[pos], sizeof(struct uavcan_equipment_esc_Status));
//         return sizeof(struct uavcan_equipment_esc_Status);
//     }
//     return 0;
// }
//
// static rt_ssize_t esc_write(rt_device_t dev, rt_off_t pos, const void* buffer, rt_size_t size)
// {
//     if (size != sizeof(int16_t)) return 0;
//
//     int16_t val = *(int16_t*)buffer;
//
//     sendEscCommand(1500, 500);
//
//
//     for (const CanardCANFrame* txf = canardPeekTxQueue(&g_canard);
//               txf;
//               txf = canardPeekTxQueue(&g_canard))
//          {
//              sendCanFrame(txf);
//              canardPopTxQueue(&g_canard);
//          }
//     return size;
// }
//
// static rt_err_t esc_control(rt_device_t dev, int cmd, void *args)
// {
//     switch (cmd)
//     {
//     case ESC_CTRL_ARM:
//         sendArmingStatus(UAVCAN_EQUIPMENT_SAFETY_ARMINGSTATUS_STATUS_FULLY_ARMED);
//         break;
//     case ESC_CTRL_DISARM:
//         sendArmingStatus(UAVCAN_EQUIPMENT_SAFETY_ARMINGSTATUS_STATUS_DISARMED);
//         break;
//     default:
//         return -RT_ERROR;
//     }
//     return RT_EOK;
// }
// int esc_device_init(void)
// {
//     esc_dev.parent.type    = RT_Device_Class_Miscellaneous;
//     esc_dev.parent.init    = esc_init;
//     esc_dev.parent.open    = esc_open;
//     esc_dev.parent.close   = esc_close;
//     esc_dev.parent.read    = esc_read;
//     esc_dev.parent.write   = esc_write;
//     esc_dev.parent.control = esc_control;
//
//     return rt_device_register(&esc_dev.parent, "esc", RT_DEVICE_FLAG_RDWR);
// }
// INIT_DEVICE_EXPORT(esc_device_init);
//
// ----------------- 主任务线程 -----------------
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
//         // sendEscCommand(thrust);
//
//         for (const CanardCANFrame* txf = canardPeekTxQueue(&g_canard);
//                 txf;
//                 txf = canardPeekTxQueue(&g_canard))
//         {
//             sendCanFrame(txf);
//             canardPopTxQueue(&g_canard);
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
//         // sendEscCommand(thrust);
//         thrust += step;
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
// struct esc_status {
//     int32_t rpm;
//     float current;
//     float voltage;
//     float temperature;
// };
// int esc_test(void)
// {
//     rt_err_t ret;
//     rt_device_t dev = RT_NULL;
//
//     // 获取 ESC 设备句柄
//     dev = rt_device_find("esc");
//     if (!dev) {
//         rt_kprintf("ESC device not found!\n");
//         return -1;
//     }
//
//     // 1. 初始化设备
//     ret = esc_init(dev);
//     if (ret != RT_EOK) {
//         rt_kprintf("ESC init failed!\n");
//         return -1;
//     }
//
//     // 2. 打开设备
//     ret = esc_open(dev, RT_DEVICE_FLAG_RDWR);
//     if (ret != RT_EOK) {
//         rt_kprintf("ESC open failed!\n");
//         return -1;
//     }
//
//     // 3. ARM 电调
//     // ret = esc_control(dev, ESC_CTRL_ARM, RT_NULL);
//     // if (ret != RT_EOK) {
//     //     rt_kprintf("ESC ARM failed!\n");
//     //     return -1;
//     // }
//
//     rt_kprintf("ESC armed successfully.\n");
//     //     for (uint8_t i = 0 ; i <20 ;i ++)
//     //  {
//     //      // sendEscCommand(thrust);
//     //
//     //      for (const CanardCANFrame* txf = canardPeekTxQueue(&g_canard);
//     //              txf;
//     //              txf = canardPeekTxQueue(&g_canard))
//     //      {
//     //          sendCanFrame(txf);
//     //          canardPopTxQueue(&g_canard);
//     //      }
//     //      rt_thread_mdelay(100);
//     //  }
//     //
//     //  sendArmingStatus(UAVCAN_EQUIPMENT_SAFETY_ARMINGSTATUS_STATUS_FULLY_ARMED);
//     //  for (const CanardCANFrame* txf = canardPeekTxQueue(&g_canard);
//     //  txf;
//     //  txf = canardPeekTxQueue(&g_canard))
//     //  {
//     //      sendCanFrame(txf);
//     //      canardPopTxQueue(&g_canard);
//     //  }
//     // // 4. 循环写入推力并读取状态
//     // int16_t thrust[2] = {1000, 1500};
//     // struct esc_status status[2];
//     return 0;
//
// }
// INIT_APP_EXPORT(esc_test);