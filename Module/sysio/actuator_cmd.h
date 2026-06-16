//
// Created by PC on 2025/10/26.
//

#ifndef RTTHREAD_ACTUATOR_CMD_H
#define RTTHREAD_ACTUATOR_CMD_H
#include <rtthread.h>
#include <rtdevice.h>
#include "uavcan.equipment.esc.Status.h"
#include "dronecan_esc.h"
#include"uMCN.h"
#include "control_interfaces.h"
#include"pid.h"
#include "systime.h"
#ifdef __cplusplus
extern "C" {
#endif

rt_err_t actuator_cmd_init(void);
rt_err_t send_actuator_cmd(void);
rt_err_t get_actuator_rpm(int16_t *rpm_array);

#ifdef __cplusplus
}
#endif
#endif //RTTHREAD_ACTUATOR_CMD_H