//
// Created by PC on 2025/10/10.
//

#ifndef RTTHREAD_DRONECAN_H
#define RTTHREAD_DRONECAN_H
#include <rtthread.h>
#include <rtdevice.h>
#include <string.h>
#include "canard.h"

#include "uavcan.protocol.NodeStatus.h"
#include "uavcan.equipment.esc.RawCommand.h"
#include "uavcan.equipment.esc.Status.h"
#include "uavcan.equipment.safety.ArmingStatus.h"

#ifdef __cplusplus
extern "C" {
#endif


#define CAN_DEVICE_NAME   "fdcan1"
#define DRONECAN_NODE_ID  42
#define DRONECAN_COUNT          2

extern CanardInstance g_canard;
typedef void (*dronecan_callback_t)(CanardRxTransfer* transfer);

// void dronecan_init(void);
int sendCanFrame(const CanardCANFrame *txf);
int dronecan_register_callback(uint16_t data_type_id, dronecan_callback_t cb);



#ifdef __cplusplus
}
#endif
#endif //RTTHREAD_DRONECAN_H