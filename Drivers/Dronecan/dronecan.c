#include "dev_motor.h"
#include "dronecan_esc.h"
#include <rtthread.h>
#include <rtdevice.h>
#include <string.h>
#include "canard.h"
#include "dronecan.h"

#include "uavcan.protocol.NodeStatus.h"
#include "uavcan.equipment.esc.RawCommand.h"
#include "uavcan.equipment.esc.Status.h"
#include "uavcan.equipment.safety.ArmingStatus.h"
#include "ardupilot.indication.SafetyState.h"

/*-----------------------------------------------
 * 基本定义
 *----------------------------------------------*/
#define COUNT                 1
#define DRONECAN_NODE_ID         42
#define DRONECAN_CALLBACK_MAX    16

/*-----------------------------------------------
 * 全局变量
 *----------------------------------------------*/
CanardInstance g_canard;
static uint8_t g_canard_memory_pool[2048];
static rt_device_t dronecan_dev = RT_NULL;

static struct rt_mutex g_tx_mutex;     // 发送互斥
static struct rt_mutex g_cb_mutex;     // 回调注册互斥


typedef struct
{
    uint16_t data_type_id;
    dronecan_callback_t callback;
} dronecan_callback_entry_t;

static dronecan_callback_entry_t g_callbacks[DRONECAN_CALLBACK_MAX];
static uint8_t g_callback_count = 0;

/*-----------------------------------------------
 * ESC 状态存储
 *----------------------------------------------*/

/*-----------------------------------------------
 * 基础函数实现
 *----------------------------------------------*/
int sendCanFrame(const CanardCANFrame *txf)
{
    if (!dronecan_dev || !txf) return -1;

    struct rt_can_msg msg;
    msg.id = txf->id & CANARD_CAN_FRAME_MAX_CAN_ID;
    msg.ide = (txf->id & CANARD_CAN_FRAME_EFF) ? RT_CAN_EXTID : RT_CAN_STDID;
    msg.rtr = RT_CAN_DTR;
    msg.len = txf->data_len <= 8 ? txf->data_len : 8;
    memcpy(msg.data, txf->data, msg.len);
    msg.fd_frame = CAN_CLASSIC_FRAME;

    if (rt_device_write(dronecan_dev, 0, &msg, sizeof(msg)) != sizeof(msg))
        return -1;

    return 0;
}

void dronecan_send_pending_frames(void)
{
    rt_mutex_take(&g_tx_mutex, RT_WAITING_FOREVER);
    for (const CanardCANFrame* txf = canardPeekTxQueue(&g_canard);
         txf;
         txf = canardPeekTxQueue(&g_canard))
    {
        sendCanFrame(txf);
        canardPopTxQueue(&g_canard);
    }
    rt_mutex_release(&g_tx_mutex);
}

/*-----------------------------------------------
 * 回调注册与分发机制
 *----------------------------------------------*/
int dronecan_register_callback(uint16_t data_type_id, dronecan_callback_t cb)
{
    if (g_callback_count >= DRONECAN_CALLBACK_MAX)
    {
        rt_mutex_release(&g_cb_mutex);
        return -RT_EFULL;
    }

    g_callbacks[g_callback_count].data_type_id = data_type_id;
    g_callbacks[g_callback_count].callback = cb;
    g_callback_count++;
    return RT_EOK;
}

/*-----------------------------------------------
 * shouldAcceptTransfer 回调
 *----------------------------------------------*/
static bool shouldAcceptTransfer(const CanardInstance* ins,
                                 uint64_t* out_data_type_signature,
                                 uint16_t data_type_id,
                                 CanardTransferType transfer_type,
                                 uint8_t source_node_id)
{
    (void)ins;
    (void)transfer_type;
    (void)source_node_id;

    switch (data_type_id)
    {
    case UAVCAN_EQUIPMENT_ESC_STATUS_ID:
        *out_data_type_signature = UAVCAN_EQUIPMENT_ESC_STATUS_SIGNATURE;
        return true;

    case UAVCAN_PROTOCOL_NODESTATUS_ID:
        *out_data_type_signature = UAVCAN_PROTOCOL_NODESTATUS_SIGNATURE;
        return true;

    default:
        return false;
    }
}
/*-----------------------------------------------
 * onTransferReceived 分发机制
 *----------------------------------------------*/
static void onTransferReceived(CanardInstance* ins, CanardRxTransfer* transfer)
{
    (void)ins;
    for (int i = 0; i < g_callback_count; i++)
    {
        if (g_callbacks[i].data_type_id == transfer->data_type_id)
        {
            if (g_callbacks[i].callback)
                g_callbacks[i].callback(transfer);
            break;
        }
    }
}

/*-----------------------------------------------
 * 接收 CAN 帧
 *----------------------------------------------*/
static rt_err_t can_rx_ind(rt_device_t dev, rt_size_t size)
{
    struct rt_can_msg msg;
    if (rt_device_read(dev, 0, &msg, sizeof(msg)) <= 0)
        return RT_EOK;

    CanardCANFrame rx_frame;
    rx_frame.id = msg.id;
    if (msg.ide == RT_CAN_EXTID)
        rx_frame.id |= CANARD_CAN_FRAME_EFF;
    rx_frame.data_len = msg.len;
    memcpy(rx_frame.data, msg.data, msg.len);
    rx_frame.iface_id = 0;

    uint64_t ts_usec = rt_tick_get() * (1000000ULL / RT_TICK_PER_SECOND);
    canardHandleRxFrame(&g_canard, &rx_frame, ts_usec);
    return RT_EOK;
}

/*-----------------------------------------------
 * 初始化
 *----------------------------------------------*/
int dronecan_init(void)
{
    canardInit(&g_canard,
               g_canard_memory_pool,
               sizeof(g_canard_memory_pool),
               onTransferReceived,
               shouldAcceptTransfer,
               NULL);

    g_canard.node_id = DRONECAN_NODE_ID;

    rt_mutex_init(&g_tx_mutex, "dc_tx", RT_IPC_FLAG_FIFO);
    dronecan_dev = rt_device_find(DRONECAN_FDCAN_NAME);
    if (!dronecan_dev)
    {
        rt_kprintf("[DroneCAN] CAN device %s not found!\n", DRONECAN_FDCAN_NAME);
        return -1;
    }

    if (rt_device_open(dronecan_dev, RT_DEVICE_FLAG_INT_RX | RT_DEVICE_FLAG_INT_TX) != RT_EOK)
    {
        rt_kprintf("[DroneCAN] open CAN failed\n");
        return -1;
    }

    rt_device_set_rx_indicate(dronecan_dev, can_rx_ind);
}

// /*-----------------------------------------------
//  * 示例：ESC 状态消息回调函数
//  *----------------------------------------------*/


/*-----------------------------------------------
 * 示例：NodeStatus 回调函数
 *----------------------------------------------*/
static void node_status_callback(CanardRxTransfer* transfer)
{
    struct uavcan_protocol_NodeStatus st;
    if (uavcan_protocol_NodeStatus_decode(transfer, &st) == 0)
    {
        // rt_kprintf("[Node %d] uptime=%ds health=%d mode=%d\n",
        //            transfer->source_node_id,
        //            st.uptime_sec,
        //            st.health,
        //            st.mode);
    }
}


static void sendNodeStatus(void)
{
    struct uavcan_protocol_NodeStatus status;
    static uint8_t g_node_status_transfer_id = 0;
    status.uptime_sec = (uint32_t)(rt_tick_get() / RT_TICK_PER_SECOND);
    status.health = UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK;
    status.mode   = UAVCAN_PROTOCOL_NODESTATUS_MODE_OPERATIONAL;
    status.sub_mode = 0;
    status.vendor_specific_status_code = 0;

    uint8_t buffer[UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE];
    uint32_t size = uavcan_protocol_NodeStatus_encode(&status, buffer);

    canardBroadcast(&g_canard,
                    UAVCAN_PROTOCOL_NODESTATUS_SIGNATURE,
                    UAVCAN_PROTOCOL_NODESTATUS_ID,
                    &g_node_status_transfer_id,
                    CANARD_TRANSFER_PRIORITY_LOW,
                    buffer,
                    (uint16_t)size);
    g_node_status_transfer_id = (g_node_status_transfer_id + 1) % 31;

}

// === NodeStatus 周期发送线程 ===
static void dronecan_status_thread(void *parameter)
{
    while (1)
    {
        sendNodeStatus();
        dronecan_send_pending_frames();
        /* UAVCAN 规范建议 1 Hz 周期发送 NodeStatus */
        rt_thread_mdelay(1000);
        /* 如果需要发送缓冲队列中的帧，这里调用 */

    }
}

// === 线程创建接口 ===
int dronecan_status_thread_init(void)
{
    rt_thread_t tid;

    tid = rt_thread_create("dc_status",
                           dronecan_status_thread,
                           RT_NULL,
                           1024,
                           11,
                           10);

    if (tid != RT_NULL)
    {
        rt_thread_startup(tid);
        return 0;
    }
    else
    {
        return -1;
    }
}

/*-----------------------------------------------
 * 应用初始化入口
 *----------------------------------------------*/
int dronecan_app_init(void)
{
    dronecan_register_callback(UAVCAN_PROTOCOL_NODESTATUS_ID, node_status_callback);
    dronecan_status_thread_init();
    rt_kprintf("[DroneCAN] Initialized, node id=%d\n", DRONECAN_NODE_ID);
    return 0;
}
INIT_APP_EXPORT(dronecan_app_init);
INIT_DEVICE_EXPORT(dronecan_init);
