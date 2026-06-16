//
// Created by PC on 2025/10/3.
//

#ifndef RTTHREAD_DRONECAN_ESC_H
#define RTTHREAD_DRONECAN_ESC_H
#include "dev_motor.h"
#include "dronecan_esc.h"
#include <rtthread.h>
#include <rtdevice.h>
#include <string.h>
#include "canard.h"

#include "uavcan.protocol.NodeStatus.h"
#include "uavcan.equipment.esc.RawCommand.h"
#include "uavcan.equipment.esc.Status.h"
#include "uavcan.equipment.safety.ArmingStatus.h"
#include "ardupilot.indication.SafetyState.h"

#ifdef __cplusplus
extern "C" {
#endif


#define ESC_COUNT_MAX 10

extern bool esc_online[ESC_COUNT_MAX];

/* ESC actuator 初始化函数 */
int drv_esc_actuator_init(void);
void dronecan_send_pending_frames(void);
// void sendArmingStatus(void);
// void sendEscCommand(int16_t *cmd_array);

#ifdef __cplusplus
}
#endif
#endif //RTTHREAD_DRONECAN_ESC_H