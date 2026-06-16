//
// Created by PC on 2025/10/15.
// 运动控制终端命令
//

#include "control_cmd.h"

#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "pid.h"

/* ================================================================
 * 来自 controller.c 的 extern 变量
 * ================================================================ */

/* ---- PID 参数 ---- */
extern float vz_kp, vz_ki, vz_kd;
extern float vx_kp, vx_ki, vx_kd;
extern float vx_p_kp, vx_p_ki, vx_p_kd;
extern float vy_p_kp, vy_p_ki, vy_p_kd;
extern float px_kp, px_ki, px_kd;
extern float vy_kp, vy_ki, vy_kd;
extern float yaw_angle_kp, yaw_angle_ki, yaw_angle_kd;
extern float yaw_rate_kp, yaw_rate_ki, yaw_rate_kd;
extern float MASS, kV;
extern float target_vx;

/* ---- PID 实例 (供 set_pid 调用 pid_*_init) ---- */
extern pid_inc_t pid_depth;
extern pid_inc_t pid_vx;
extern pid_inc_t pid_vy;
extern pid_ctrl_t pid_yaw_angle;
extern pid_ctrl_t pid_yaw_rate;
extern pid_ctrl_t pid_vx_p;
extern pid_ctrl_t pid_vy_p;
extern pid_ctrl_t pid_px;

/* ================================================================
 * yaw_ctrl — 偏航控制 启停
 * ================================================================ */
void yaw_ctrl(int argc, char **argv)
{
    if (argc < 2)
    {
        rt_kprintf("Usage: yaw_ctrl start|stop\n");
        return;
    }

    if (strcmp(argv[1], "start") == 0)
    {
        yaw_flag = 1;
        rt_kprintf("yaw control STARTED\n");
    }
    else if (strcmp(argv[1], "stop") == 0)
    {
        yaw_flag = 0;
        rt_kprintf("yaw control STOPPED\n");
    }
    else
    {
        rt_kprintf("Unknown cmd: %s\n", argv[1]);
        rt_kprintf("Usage: yaw_ctrl start|stop\n");
    }
}

MSH_CMD_EXPORT(yaw_ctrl, yaw control start/stop);

/* ================================================================
 * set_pid — 运行时 PID 调参
 * ================================================================ */
void set_pid(int argc, char **argv)
{
    if (argc != 5)
    {
        printf("Usage: set_pid [vz|vx|vy|yaw_rate|yaw_angle] kp ki kd\n");
        return;
    }

    float kp = atof(argv[2]);
    float ki = atof(argv[3]);
    float kd = atof(argv[4]);

    if (strcmp(argv[1], "vz") == 0)
    {
        vz_kp = kp; vz_ki = ki; vz_kd = kd;
        pid_inc_init(&pid_depth, kp, ki, kd, -600, 600);
    }
    else if (strcmp(argv[1], "vx") == 0)
    {
        vx_kp = kp; vx_ki = ki; vx_kd = kd;
        MASS=kp;
        kV=ki;
        target_vx=kd;

        pid_inc_init(&pid_vx, kp, ki, kd, -600, 600);
    }
    else if (strcmp(argv[1], "vx_p") == 0)
    {
        vx_p_kp = kp;vx_p_ki = ki; vx_p_kd = kd;
        pid_attitude_init(&pid_vx_p, kp, ki, kd, -600, 600);
    }
    else if (strcmp(argv[1], "vy_p") == 0)
    {
          vy_p_kp = kp;vy_p_ki = ki; vy_p_kd = kd;
        pid_attitude_init(&pid_vy_p, kp, ki, kd, -600, 600);
    }
    else if (strcmp(argv[1], "px") == 0)
    {
        px_kp = kp; px_ki = ki; px_kd = kd;
        pid_attitude_init(&pid_px, kp, ki, kd, -0.3f, 0.3f);
    }
    else if (strcmp(argv[1], "vy") == 0)
    {
        vy_kp = kp; vy_ki = ki; vy_kd = kd;
        pid_inc_init(&pid_vy, kp, ki, kd, -600, 600);
    }
    else if (strcmp(argv[1], "yaw_rate") == 0)
    {
        yaw_rate_kp = kp;
        yaw_rate_ki = ki;
        yaw_rate_kd = kd;

        pid_attitude_init(
            &pid_yaw_rate,
            kp, ki, kd,
            -1200.0f,
             1200.0f
        );
    }
    else if (strcmp(argv[1], "yaw_angle") == 0)
    {
        yaw_angle_kp = kp;
        yaw_angle_ki = ki;
        yaw_angle_kd = kd;

        pid_attitude_init(
            &pid_yaw_angle,
            kp, ki, kd,
            -60.0f,
             60.0f
        );
    }
    else
    {
        printf("Unknown PID type\n");
        return;
    }

    printf("%s PID updated: kp=%.3f ki=%.3f kd=%.3f\n",
           argv[1], kp, ki, kd);
}
MSH_CMD_EXPORT(set_pid, set any pid);

/* ================================================================
 * show_pid — 显示当前 PID 参数
 * ================================================================ */
void show_pid(void)
{
    printf("====== PID Parameters ======\n");

    printf("VZ  -> kp: %.3f  ki: %.3f  kd: %.3f\n", vz_kp, vz_ki, vz_kd);
    printf("MASS: %.3f  kV: %.3f  target_vx:%.3f\n",MASS, kV,target_vx);
    printf("VY  -> kp: %.3f  ki: %.3f  kd: %.3f\n", vy_kp, vy_ki, vy_kd);
    printf("VX_P  -> kp: %.3f  ki: %.3f  kd: %.3f\n", vx_p_kp, vx_p_ki, vx_p_kd);
    printf("VY_P  -> kp: %.3f  ki: %.3f  kd: %.3f\n", vy_p_kp, vy_p_ki, vy_p_kd);
    printf("PX  -> kp: %.3f  ki: %.3f  kd: %.3f\n", px_kp, px_ki, px_kd);

    printf("YAW_ANGLE -> kp: %.3f  ki: %.3f  kd: %.3f\n",
           yaw_angle_kp, yaw_angle_ki, yaw_angle_kd);
    printf("YAW_RATE  -> kp: %.3f  ki: %.3f  kd: %.3f\n",
           yaw_rate_kp, yaw_rate_ki, yaw_rate_kd);

    printf("============================\n");
}
MSH_CMD_EXPORT(show_pid, show all pid parameters);
