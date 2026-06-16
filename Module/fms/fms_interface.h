//
// Created by PC on 2025/10/17.
//

#ifndef RTTHREAD_FMS_INTERFACE_H
#define RTTHREAD_FMS_INTERFACE_H
#include <rtthread.h>
#include <rtdevice.h>

#include "control_interfaces.h"
#include "ins.h"

#ifdef __cplusplus
extern "C" {
#endif
extern  model_info_t fms_model_info;
void fms_interface_init(void);
void fms_interface_step(uint32_t timestamp);
#ifdef __cplusplus
}
#endif

#endif //RTTHREAD_CONTROL_INTERFACES_H