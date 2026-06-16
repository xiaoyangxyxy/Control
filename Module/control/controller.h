//
// Created by PC on 2025/10/15.
//

#ifndef RTTHREAD_CONTROLLER_H
#define RTTHREAD_CONTROLLER_H
#include <rtthread.h>
#include <rtdevice.h>

#include "control_interfaces.h"
#include "ins.h"
#include "actuator_cmd.h"
#include "fms_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* External outputs (root outports fed by signals with default storage) */
typedef struct {
Control_Out_Bus Control_Out;         /* '<Root>/Control_Out' */
} ExtY_Controller_T;

typedef struct {
    FMS_Out_Bus FMS_Out;                 /* '<Root>/FMS_Out' */
    INS_Out_Bus INS_Out;                 /* '<Root>/INS_Out' */
    DVL_Odometry_Bus Dvl_Odometry;
} ExtU_Controller_T;
void fun(float out_rpm_delta[8], float dt);
typedef struct {
    float kp, ki, kd;
    float integral;
    float last_error;
    float out_min, out_max;
} PID_t;

void Controller_step(void);
void pid_outer_init(void);

#define constrain(x, min, max) ((x) < (min) ? (min) : ((x) > (max) ? (max) : (x)))


extern ExtU_Controller_T Controller_U;
extern ExtY_Controller_T Controller_Y;

#ifdef __cplusplus
}
void Controller_step(void);
#endif
#endif //RTTHREAD_CONTROLLER_H