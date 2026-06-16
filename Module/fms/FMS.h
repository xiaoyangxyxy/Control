//
// Created by 17506 on 2026/2/27.
//

#ifndef RTTHREAD_FMS_H
#define RTTHREAD_FMS_H
#include <rtthread.h>
#include <rtdevice.h>

#include "fms_types.h"
#ifdef __cplusplus
extern "C" {
#endif
typedef struct {
    Pilot_Cmd_Bus Pilot_Cmd;             /* '<Root>/Pilot_Cmd' */
    Auto_Ctrl_Target  Auto_Target;
    // GCS_Cmd_Bus GCS_Cmd;                 /* '<Root>/GCS_Cmd' */
    // Auto_Cmd_Bus Auto_Cmd;               /* '<Root>/Auto_Cmd' */
    // Mission_Data_Bus Mission_Data;       /* '<Root>/Mission_Data' */
    // INS_Out_Bus INS_Out;                 /* '<Root>/INS_Out' */
    // Control_Out_Bus Control_Out;         /* '<Root>/Control_Out' */
} ExtU_FMS_T;

/* External outputs (root outports fed by signals with default storage) */
typedef struct {
    FMS_Out_Bus FMS_Out;                 /* '<Root>/FMS_Out' */
} ExtY_FMS_T;
typedef enum
{
    FMS_MODE_NONE      = 0,
    FMS_MODE_MANUAL    = 1,
    FMS_MODE_OFFBOARD  = 2,
    FMS_MODE_HOLD      = 3,
    FMS_MODE_ALTCTL    = 4,
    FMS_MODE_POSCTL    = 5,
} FMS_Mode_e;

/* External inputs (root inport signals with default storage) */
extern ExtU_FMS_T FMS_U;
extern ExtY_FMS_T FMS_Y;

void FMS_step(void);
#ifdef __cplusplus
    extern "C" {
#endif
#endif //RTTHREAD_FMS_H