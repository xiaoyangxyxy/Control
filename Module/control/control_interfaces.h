//
// Created by PC on 2025/10/15.
//

#ifndef RTTHREAD_CONTROL_INTERFACES_H
#define RTTHREAD_CONTROL_INTERFACES_H
#include <rtthread.h>
#include <rtdevice.h>
#include "ins_interface.h"
#include "dev_motor.h"



#ifdef __cplusplus
extern "C" {
#endif

extern rt_mutex_t control_output_mutex;
extern model_info_t control_model_info;



typedef struct {
    uint32_t timestamp;
    int16_t actuator_rmp[16];
} Control_Out_Bus;

void control_interface_init(void);

void control_interface_step(uint32_t timestamp);
int motor_init(void);

#ifdef __cplusplus
}
#endif

#endif //RTTHREAD_CONTROL_INTERFACES_H