//
// Created by 17506 on 2026/2/27.
//
#include"FMS.h"

#include <string.h>

extern uint8_t FMS_Mode;

ExtU_FMS_T FMS_U;
ExtY_FMS_T FMS_Y;


#define MAX_VEL_X      1.0f     // m/s
#define MAX_VEL_Y      1.0f
#define MAX_VEL_Z      1.0f
#define MAX_YAW_RATE   1.5f    // deg/s

void FMS_step(void)
{
    memset(&FMS_Y.FMS_Out, 0, sizeof(FMS_Y.FMS_Out));

    FMS_Y.FMS_Out.timestamp = FMS_U.Pilot_Cmd.timestamp;

    switch(FMS_Mode)
    {
        /* ================= MANUAL ================= */
    case 1:

        /* -------- Stick 映射 -------- */

        FMS_Y.FMS_Out.u_cmd =
            FMS_U.Pilot_Cmd.stick_forward * MAX_VEL_X;

        FMS_Y.FMS_Out.v_cmd =
            FMS_U.Pilot_Cmd.stick_right * MAX_VEL_Y;

        FMS_Y.FMS_Out.w_cmd =
            FMS_U.Pilot_Cmd.stick_up * MAX_VEL_Z;

        FMS_Y.FMS_Out.psi_rate_cmd =
            FMS_U.Pilot_Cmd.stick_yaw * MAX_YAW_RATE;

        // FMS_Y.FMS_Out.reset=FMS_U.Pilot_Cmd.mode;

        break;


        /* ================= OFFBOARD ================= */
    case 2:

        FMS_Y.FMS_Out.u_cmd =
            FMS_U.Auto_Target.x;

        FMS_Y.FMS_Out.v_cmd =
            FMS_U.Auto_Target.y;

        FMS_Y.FMS_Out.w_cmd =
            FMS_U.Auto_Target.z;

        FMS_Y.FMS_Out.psi_rate_cmd =
            FMS_U.Auto_Target.yaw_rate;

        FMS_Y.FMS_Out.reset=FMS_U.Pilot_Cmd.mode;


        break;


    default:
        /* 安全模式：全部归零 */
        FMS_Y.FMS_Out.cmd_mask = 0;
        break;
    }
}