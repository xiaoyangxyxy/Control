/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2025-05-11     PC       the first version
 */
#ifndef TASK_VEHICLE_TASK_VEHICLE_H_
#define TASK_VEHICLE_TASK_VEHICLE_H_

#include <rtthread.h>
#include <rtdevice.h>
#include "systime.h"
#include "ins_interface.h"
#include "sensor_hub.h"
#include "control_interfaces.h"
#include "fms_interface.h"
#include "actuator_cmd.h"

int vehicle_task_init(void);



#endif /* TASK_VEHICLE_TASK_VEHICLE_H_ */
