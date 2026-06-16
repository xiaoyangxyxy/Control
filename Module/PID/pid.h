#ifndef __PID_H__
#define __PID_H__

#include <rtthread.h>

// 位置式（pid_ctrl_t）
typedef struct
{
    float kp;        /* 比例系数 */
    float ki;        /* 积分系数 */
    float kd;        /* 微分系数 */

    float setpoint;  /* 目标值 */
    float measured;  /* 当前测量值 */
    float error;     /* 当前误差 */
    float last_error;/* 上一次误差 */
    float integral;  /* 积分项 */

    float i_min;     // ★ 新增
    float i_max;     // ★ 新增

    float output;    /* 输出值 */
    float out_min;   /* 输出最小值 */
    float out_max;   /* 输出最大值 */
} pid_ctrl_t;

//FX位置环
float pid_y_center_calculate(pid_ctrl_t *pid,float setpoint,float measurement,float dt);



/* 初始化PID */
void pid_init(pid_ctrl_t *pid, float kp, float ki, float kd, float out_min, float out_max);


/* 计算PID输出 */
float pid_calculate(pid_ctrl_t *pid, float setpoint, float measured, float dt);

/* 重置PID */
void pid_reset(pid_ctrl_t *pid);

/*---------------------------------------------
 * 增量式 PID 控制器（全新结构）
 *--------------------------------------------*/
typedef struct
{
    float kp;
    float ki;
    float kd;

    float setpoint;         /* 目标值 */
    float measured;         /* 实际值 */

    float error;            /* e(k) */
    float last_error;       /* e(k-1) */
    float last_last_error;  /* e(k-2) */

    float delta_output;     /* Δu(k) */
    float output;           /* 最终输出 u(k) */

    float out_min;
    float out_max;

} pid_inc_t;

/* 增量式接口 */
void pid_inc_init(pid_inc_t *pid, float kp, float ki, float kd, float out_min, float out_max);
float pid_inc_calculate(pid_inc_t *pid, float setpoint, float measured,float dt);
void pid_inc_reset(pid_inc_t *pid);


//姿态环PID,采用位置式的
void pid_attitude_init(pid_ctrl_t *pid,
                       float kp,
                       float ki,
                       float kd,
                       float out_min,
                       float out_max);

float pid_attitude_calculate(
    pid_ctrl_t *pid,
    float target,
    float angle,
    float rate,
    float dt);

float pid_yaw_calculate(
    pid_ctrl_t *pid,
    float target,
    float angle,
    float rate,
    float dt);
float pid_pitch_angle_calculate(
    pid_ctrl_t *pid,
    float pitch_target,
    float pitch,
    float dt);
float pid_pitch_rate_calculate(
    pid_ctrl_t *pid,
    float pitch_rate_target,
    float pitch_rate,
    float dt);

float pid_roll_angle_calculate(
    pid_ctrl_t *pid,
    float roll_target,
    float roll,
    float dt);
float pid_roll_rate_calculate(
    pid_ctrl_t *pid,
    float roll_rate_target,
    float roll_rate,
    float dt);

float pid_yaw_rate_calculate(
    pid_ctrl_t *pid,
    float rate_target,
    float rate,
    float dt);

float pid_yaw_angle_calculate(
    pid_ctrl_t *pid,
    float target,
    float angle,
    float dt);


float pid_ctrl_calculate(pid_ctrl_t *pid,
                         float setpoint,
                         float measured,
                         float dt);

float pid_pos_calculate(pid_ctrl_t *pid, float setpoint, float measured, float dt);

#endif /* __PID_H__ */
