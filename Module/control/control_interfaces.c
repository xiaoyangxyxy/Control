//
// Created by PC on 2025/10/15.
//
#include "control_interfaces.h"
#include"uMCN.h"
#include "controller.h"
#include "FMS.h"
#include "fms_types.h"

MCN_DECLARE(ins_output);
MCN_DECLARE(fms_output);
MCN_DECLARE(pilot_cmd);
MCN_DECLARE(dvl_odometry);

MCN_DEFINE(control_output, sizeof(Control_Out_Bus));


static McnNode_t ins_out_nod;
static McnNode_t pilot_cmd_nod;
static McnNode_t dvl_odometry_nod;

model_info_t control_model_info;
static McnNode_t pilot_cmd_nod;
static McnNode_t fms_out_nod;

rt_mutex_t control_output_mutex = RT_NULL;

static inline float constrain_f32(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}





extern int initialized;
extern uint8_t FMS_Mode;


static int thrust_to_rpm(float t)
{
    float rpm;

    if (fabs(t) < 0.05f)
    {
        rpm = 0;
    }
    else
    {
        rpm = t * 4000;

        if (fabs(rpm) < 1600)
        {
            rpm = (rpm > 0) ? 1600 : -1600;
        }
    }
    if (rpm > 4000) rpm = 4000;
    if (rpm < -4000) rpm = -4000;
    return rpm;
}
// ----- 差速控制参数 -----

void control_interface_step(uint32_t timestamp)
{
    Pilot_Cmd_Bus pilot_cmd;

    // rt_device_write(motor_dev1, 0, &throttle1, sizeof(throttle1));
    // rt_device_write(motor_dev2, 0, &throttle2, sizeof(throttle2));
    // if (mcn_poll(fms_out_nod)) {
    //     mcn_copy(MCN_HUB(fms_output), fms_out_nod, &Controller_U.FMS_Out);
    // }
    //
    if (ins_out_nod!=RT_NULL&&mcn_poll(ins_out_nod)) {
        mcn_copy(MCN_HUB(ins_output), ins_out_nod, &Controller_U.INS_Out);
    }
    if (fms_out_nod != RT_NULL && mcn_poll(fms_out_nod)) {
        mcn_copy(MCN_HUB(fms_output), fms_out_nod, &Controller_U.FMS_Out);
    }
    if (dvl_odometry_nod!=RT_NULL&&mcn_poll(dvl_odometry_nod)) {
        mcn_copy(MCN_HUB(dvl_odometry),dvl_odometry_nod, &Controller_U.Dvl_Odometry);
    }

        // rt_kprintf("xxxxxFMS cmd: u=%.2f v=%.2f w=%.2f \n",
        // Controller_U.Dvl_Odometry.velocity_x,
        // Controller_U.Dvl_Odometry.velocity_y,
        // Controller_U.Dvl_Odometry.velocity_z);
    // if (Controller_U.FMS_Out.reset&0x02)
    // {
    //     initialized=1;
    // }
    // else
    // {
    //     initialized=0;
    // }
    //
    if (FMS_Mode==2)
    {
           Controller_step();
                  // 当前前后速度
        // rt_kprintf("%.8f\n", Controller_U.INS_Out.vx);
        // Controller_Y.Control_Out.actuator_rmp[0]=0;
        // Controller_Y.Control_Out.actuator_rmp[1]=0;
        // Controller_Y.Control_Out.actuator_rmp[2]=0;
        // Controller_Y.Control_Out.actuator_rmp[3]=0;
        // Controller_Y.Control_Out.actuator_rmp[4]=0;
        // Controller_Y.Control_Out.actuator_rmp[5]=0;
        // Controller_Y.Control_Out.actuator_rmp[6]=0;
        // Controller_Y.Control_Out.actuator_rmp[7]=0;
    }
    else if (FMS_Mode==1)
    {
             // rt_kprintf("recv target yaokong\n");
        static uint32_t last_time_ms = 0;
        uint32_t now_ms = systime_now_ms();
        if (last_time_ms == 0)
        {
            last_time_ms = now_ms;
            return;
        }

        float dt = (now_ms - last_time_ms) * 0.001f;
        dt = constrain_f32(dt, 0.001f, 0.03f);
        last_time_ms = now_ms;
        float delta_rpm[8] = {0};
        fun(delta_rpm, dt);   // 计算姿态补偿
        static float COS45 =0.70710678f;
        float Fx = Controller_U.FMS_Out.u_cmd;
        float Fy = Controller_U.FMS_Out.v_cmd;
        float Fz = Controller_U.FMS_Out.w_cmd;
        float Mz = Controller_U.FMS_Out.psi_rate_cmd;


            float T[8];

            T[0] = Fz;// + delta_rpm[0];
            T[1] = Fz ;//+ delta_rpm[1];
            T[2] = Fz ;//+ delta_rpm[2];
            T[3] = Fz ;//+ delta_rpm[3];

            T[4] = COS45*Fx - COS45*Fy - 0.32f*Mz;
            T[5] = COS45*Fx + COS45*Fy + 0.32f*Mz;
            T[6] = COS45*Fx + COS45*Fy - 0.32f*Mz;
            T[7] = COS45*Fx - COS45*Fy + 0.32f*Mz;

            // for(int i=0;i<8;i++)
            // {
            Controller_Y.Control_Out.actuator_rmp[0] = thrust_to_rpm(T[0])-delta_rpm[0];
            Controller_Y.Control_Out.actuator_rmp[1] = thrust_to_rpm(T[1])-delta_rpm[1];
            Controller_Y.Control_Out.actuator_rmp[2] = thrust_to_rpm(T[2])-delta_rpm[2];
            Controller_Y.Control_Out.actuator_rmp[3] = thrust_to_rpm(T[3])-delta_rpm[3];
            for (int i=0;i<4;i++)
            {
                if (abs(Controller_Y.Control_Out.actuator_rmp[i]) < 1450)
                {
                    Controller_Y.Control_Out.actuator_rmp[i] = 0;
                }
            }
            Controller_Y.Control_Out.actuator_rmp[4] = thrust_to_rpm(T[4]);
            Controller_Y.Control_Out.actuator_rmp[5] = thrust_to_rpm(T[5]);
            Controller_Y.Control_Out.actuator_rmp[6] = thrust_to_rpm(T[6]);
            Controller_Y.Control_Out.actuator_rmp[7] = thrust_to_rpm(T[7]);
            // }
        //     rt_kprintf("FMS cmd: u=%.2f v=%.2f w=%.2f yaw_rate=%d\n",
        // delta_rpm[0],
        // delta_rpm[2],
        //  Controller_U.INS_Out.theta,
        // Controller_Y.Control_Out.actuator_rmp[0]);

        /* 垂直推进器 */
        //     Controller_Y.Control_Out.actuator_rmp[0] = Fz + delta_rpm[0];
        //     Controller_Y.Control_Out.actuator_rmp[1] = Fz + delta_rpm[1];
        //     Controller_Y.Control_Out.actuator_rmp[2] = Fz + delta_rpm[2];
        //     Controller_Y.Control_Out.actuator_rmp[3] = Fz + delta_rpm[3];
        //
        // /* 水平推进器 */
        // Controller_Y.Control_Out.actuator_rmp[4] = COS45*Fx + COS45*Fy + 0.32*Mz;
        // Controller_Y.Control_Out.actuator_rmp[5] = COS45*Fx - COS45*Fy - 0.32*Mz;
        // Controller_Y.Control_Out.actuator_rmp[6] = COS45*Fx - COS45*Fy + 0.32*Mz;
        // Controller_Y.Control_Out.actuator_rmp[7] = COS45*Fx + COS45*Fy - 0.32*Mz;
        //
    }
    else
    {
        Controller_Y.Control_Out.actuator_rmp[0]=0;
        Controller_Y.Control_Out.actuator_rmp[1]=0;
        Controller_Y.Control_Out.actuator_rmp[2]=0;
        Controller_Y.Control_Out.actuator_rmp[3]=0;
        Controller_Y.Control_Out.actuator_rmp[4]=0;
        Controller_Y.Control_Out.actuator_rmp[5]=0;
        Controller_Y.Control_Out.actuator_rmp[6]=0;
        Controller_Y.Control_Out.actuator_rmp[7]=0;
    }
    // --- 关键：所有写 control_output 的地方加锁 ---
    rt_mutex_take(control_output_mutex, RT_WAITING_FOREVER);
    mcn_publish(MCN_HUB(control_output), &Controller_Y.Control_Out);
    rt_mutex_release(control_output_mutex);

}





void control_interface_init(void)
{
    control_model_info.period =20U;
    // control_model_info.info   = (char*)CONTROL_EXPORT.model_info;

    mcn_advertise(MCN_HUB(control_output), NULL);

    fms_out_nod = mcn_subscribe(MCN_HUB(fms_output), NULL, NULL);
    pilot_cmd_nod  = mcn_subscribe(MCN_HUB(pilot_cmd), NULL,NULL);
    dvl_odometry_nod = mcn_subscribe(MCN_HUB(dvl_odometry), NULL,NULL);


    ins_out_nod = mcn_subscribe(MCN_HUB(ins_output), NULL, NULL);

    control_output_mutex = rt_mutex_create("ctrl_out", RT_IPC_FLAG_PRIO);
    RT_ASSERT(control_output_mutex != RT_NULL);


    // Control_Out_ID = mlog_get_bus_id("Control_Out");
    // FMT_ASSERT(Control_Out_ID >= 0);

    pid_outer_init();

    // init_parameter();//加载flash里的控制参数
}

