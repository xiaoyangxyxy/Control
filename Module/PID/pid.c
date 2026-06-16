#include "pid.h"

#include <math.h>

static inline float constrain_f32(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

void pid_init(pid_ctrl_t *pid, float kp, float ki, float kd, float out_min, float out_max)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->out_min = out_min;
    pid->out_max = out_max;
    pid->setpoint = 0.0f;
    pid->measured = 0.0f;
    pid->error = 0.0f;
    pid->last_error = 0.0f;
    pid->integral = 0.0f;
    pid->output = 0.0f;
    pid->i_min=0.0f;     // ★ 新增
    pid->i_max=0.0f;     // ★ 新增
}

float pid_calculate(pid_ctrl_t *pid, float setpoint, float measured, float dt)
{
    pid->setpoint = setpoint;
    pid->measured = measured;

    float err = setpoint - measured;
    pid->integral += err * dt;
    float derivative = (err - pid->last_error) / dt;

    pid->output = pid->kp * err + pid->ki * pid->integral + pid->kd * derivative;

    // 限幅
    if (pid->output > pid->out_max) pid->output = pid->out_max;
    if (pid->output < pid->out_min) pid->output = pid->out_min;

    pid->error = err;
    pid->last_error = err;

    return pid->output;
}

void pid_reset(pid_ctrl_t *pid)
{
    pid->error = 0.0f;
    pid->last_error = 0.0f;
    pid->integral = 0.0f;
    pid->output = 0.0f;
}


/*==============================================
 * 增量式 PID（你新加的）
 * u(k) = u(k-1) + Δu(k)
 * Δu(k) = kp*[e(k)-e(k-1)] + ki*e(k) + kd*[e(k)-2e(k-1)+e(k-2)]
 *==============================================*/
void pid_inc_init(pid_inc_t *pid, float kp, float ki, float kd, float out_min, float out_max)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;

    pid->out_min = out_min;
    pid->out_max = out_max;

    pid->setpoint = 0.0f;
    pid->measured = 0.0f;

    pid->error = 0.0f;
    pid->last_error = 0.0f;
    pid->last_last_error = 0.0f;

    pid->delta_output = 0.0f;
    pid->output = 0.0f;
}

float pid_inc_calculate(pid_inc_t *pid, float setpoint, float measured,float dt)
{
    pid->setpoint = setpoint;
    pid->measured = measured;

    float e  = setpoint - measured;     /* e(k)   */
    float e1 = pid->last_error;         /* e(k-1) */
    float e2 = pid->last_last_error;    /* e(k-2) */


    /* --- 增量式 PID（含 dt） --- */
    float du =
          pid->kp * (e - e1)
        + pid->ki * e * dt
        + pid->kd * (e - 2.0f * e1 + e2) / dt;

    pid->delta_output = du;

    /* u(k) = u(k-1) + Δu(k) */
    pid->output += du;

    /* --- 输出限幅 --- */
    if (pid->output > pid->out_max) pid->output = pid->out_max;
    if (pid->output < pid->out_min) pid->output = pid->out_min;

    /* --- 更新历史误差 --- */
    pid->last_last_error = pid->last_error;
    pid->last_error      = e;

    return pid->output;
}

void pid_inc_reset(pid_inc_t *pid)
{
    pid->error = 0.0f;
    pid->last_error = 0.0f;
    pid->last_last_error = 0.0f;

    pid->delta_output = 0.0f;
    pid->output = 0.0f;
}

float pid_yaw_calculate(
    pid_ctrl_t *pid,
    float target,
    float angle,
    float rate,
    float dt)
{
    float err = target - angle;

    /* -------- yaw：条件积分 -------- */
    if (fabsf(err) < 15.0f)
    {
        pid->integral += err * dt;
        pid->integral = constrain_f32(pid->integral,
                                      pid->i_min,
                                      pid->i_max);
    }

    float d_term = -pid->kd * rate;

    float output =
          pid->kp * err
        + pid->ki * pid->integral
        + d_term;

    return constrain_f32(output,
                          pid->out_min,
                          pid->out_max);
}

float pid_pitch_angle_calculate(
    pid_ctrl_t *pid,
    float pitch_target,
    float pitch,
    float dt)
{
    float err = pitch_target - pitch;

    /* 条件积分，防止大角度积死 */
    if (fabsf(err) < 20.0f)
    {
        pid->integral += err * dt;
        pid->integral = constrain_f32(pid->integral,
                                      pid->i_min,
                                      pid->i_max);
    }

    float output =
          pid->kp * err
        + pid->ki * pid->integral;

    return constrain_f32(output,
                          pid->out_min,
                          pid->out_max);
}

float pid_pitch_rate_calculate(
    pid_ctrl_t *pid,
    float pitch_rate_target,
    float pitch_rate,
    float dt)
{
    float err = pitch_rate_target - pitch_rate;

    pid->integral += err * dt;
    pid->integral = constrain_f32(pid->integral,
                                  pid->i_min,
                                  pid->i_max);

    float output =
          pid->kp * err
        + pid->ki * pid->integral
        - pid->kd * pitch_rate;   // 可选 D

    return constrain_f32(output,
                          pid->out_min,
                          pid->out_max);
}

float pid_roll_angle_calculate(
    pid_ctrl_t *pid,
    float roll_target,
    float roll,
    float dt)
{
    float err = roll_target - roll;

    if (fabsf(err) < 20.0f)
    {
        pid->integral += err * dt;
        pid->integral = constrain_f32(pid->integral,
                                      pid->i_min,
                                      pid->i_max);
    }

    float output =
          pid->kp * err
        + pid->ki * pid->integral;

    return constrain_f32(output,
                          pid->out_min,
                          pid->out_max);
}

float pid_roll_rate_calculate(
    pid_ctrl_t *pid,
    float roll_rate_target,
    float roll_rate,
    float dt)
{
    float err = roll_rate_target - roll_rate;

    pid->integral += err * dt;
    pid->integral = constrain_f32(pid->integral,
                                  pid->i_min,
                                  pid->i_max);

    float output =
          pid->kp * err
        + pid->ki * pid->integral
        - pid->kd * roll_rate;

    return constrain_f32(output,
                          pid->out_min,
                          pid->out_max);
}


float pid_yaw_angle_calculate(
    pid_ctrl_t *pid,
    float target,
    float angle,
    float dt)
{
    float err = target - angle;

    /* -------- 条件积分，防止大角度积死 -------- */
    if (fabsf(err) < 20.0f)
    {
        pid->integral += err * dt;
        pid->integral = constrain_f32(pid->integral,
                                      pid->i_min,
                                      pid->i_max);
    }

    float output =
          pid->kp * err
        + pid->ki * pid->integral;

    return constrain_f32(output,
                          pid->out_min,
                          pid->out_max);
}

float pid_yaw_rate_calculate(
    pid_ctrl_t *pid,
    float rate_target,
    float rate,
    float dt)
{
    float err = rate_target - rate;

    pid->integral += err * dt;
    pid->integral = constrain_f32(pid->integral,
                                  pid->i_min,
                                  pid->i_max);

    float output =
          pid->kp * err
        + pid->ki * pid->integral;

    return constrain_f32(output,
                          pid->out_min,
                          pid->out_max);
}


//姿态pid
float pid_attitude_calculate(
    pid_ctrl_t *pid,
    float target,
    float angle,
    float rate,
    float dt)
{
    float err = target - angle;

    // 积分
    pid->integral += err * dt;
    pid->integral = constrain_f32(pid->integral,
                                  pid->i_min,
                                  pid->i_max);

    // 姿态 D 项：直接用陀螺
    float d_term = -pid->kd * rate;

    float output =
          pid->kp * err
        + pid->ki * pid->integral
        + d_term;

    // 输出限幅
    output = constrain_f32(output,
                            pid->out_min,
                            pid->out_max);

    return output;
}

void pid_attitude_init(pid_ctrl_t *pid,
                       float kp,
                       float ki,
                       float kd,
                       float out_min,
                       float out_max)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;

    pid->out_min = out_min;
    pid->out_max = out_max;

    pid->i_max=200.0f;
    pid->i_min=-200.0f;

    pid->setpoint   = 0.0f;
    pid->measured   = 0.0f;
    pid->error      = 0.0f;
    pid->last_error = 0.0f;
    pid->integral   = 0.0f;
    pid->output     = 0.0f;
}

float pid_y_center_calculate(
        pid_ctrl_t *pid,
        float setpoint,
        float measurement,
        float dt)
{
    // 1. 更新目标 & 测量
    pid->setpoint = setpoint;
    pid->measured = measurement;

    // 2. 误差
    pid->error = pid->setpoint - pid->measured;

    // 3. 积分（带限幅）
    pid->integral += pid->error * dt;

    if (pid->integral > pid->i_max) pid->integral = pid->i_max;
    if (pid->integral < pid->i_min) pid->integral = pid->i_min;

    // 4. 微分（对测量，抗噪声❗）
    float derivative = -(pid->measured - pid->last_error) / dt;

    // 5. PID 输出
    pid->output =
            pid->kp * pid->error +
            pid->ki * pid->integral +
            pid->kd * derivative;

    // 6. 输出限幅
    if (pid->output > pid->out_max) pid->output = pid->out_max;
    if (pid->output < pid->out_min) pid->output = pid->out_min;

    // 7. 保存历史（注意这里存的是 measurement ❗）
    pid->last_error = pid->measured;

    return pid->output;
}
//位置环
float pid_ctrl_calculate(pid_ctrl_t *pid,
                         float setpoint,
                         float measured,
                         float dt)
{
    pid->setpoint = setpoint;
    pid->measured = measured;

    // --- 误差 ---
    float error = setpoint - measured;
    pid->error = error;

    // --- 积分 ---
    pid->integral += error * dt;

    // 积分限幅（防 windup）
    if (pid->integral > pid->i_max) pid->integral = pid->i_max;
    if (pid->integral < pid->i_min) pid->integral = pid->i_min;

    // --- 微分 ---
    float derivative = (error - pid->last_error) / dt;

    // --- PID 输出 ---
    float output =
          pid->kp * error
        + pid->ki * pid->integral
        + pid->kd * derivative;

    // --- 输出限幅 ---
    if (output > pid->out_max) output = pid->out_max;
    if (output < pid->out_min) output = pid->out_min;

    pid->output = output;

    // --- 更新历史 ---
    pid->last_error = error;

    return output;
}


/***************************位置式pid速度环****************************/
float pid_pos_calculate(pid_ctrl_t *pid, float setpoint, float measured, float dt)
{
    pid->setpoint = setpoint;
    pid->measured = measured;

    // 当前误差
    pid->error = setpoint - measured;

    // 积分累加，并限幅防风up
    pid->integral += pid->error * dt;
    if(pid->integral > pid->i_max) pid->integral = pid->i_max;
    if(pid->integral < pid->i_min) pid->integral = pid->i_min;

    // PID 位置式输出
    pid->output = pid->kp * pid->error
                + pid->ki * pid->integral
                + pid->kd * (pid->error - pid->last_error) / dt;

    // 输出限幅
    if(pid->output > pid->out_max) pid->output = pid->out_max;
    if(pid->output < pid->out_min) pid->output = pid->out_min;

    // 保存历史误差
    pid->last_error = pid->error;

    return pid->output;
}

/***************************物理模型调整了，机器人做些配重处理，pitch加了双环控制，用了矩阵分配，没有建立世界坐标系********************/
//
// Created by PC on 2025/10/15.
//
// #include "controller.h"
// // #include "dronecan_esc.h"
// extern rt_device_t motor_dev;
// extern int pitch_ctrl_enable;
//
// #define YAW_RPM_MIN  1400
//
// #define COS45 0.70710678f
// #define LZ    0.32f   // 前后 45° 推进器到质心距离（Yaw）
// #define LY 0.32f   // 前后推进器到质心的距离（你量一个，单位 m）
// #define LX 0.13f   // 左右推进器到质心的距离
//
// #define LOG_DIV 10   // 20ms * 10 = 200ms
//
// ExtU_Controller_T Controller_U;
// ExtY_Controller_T Controller_Y;
//
// // =================== PID 控制器 ===================
// static pid_inc_t pid_depth;
// static pid_ctrl_t pid_pitch;
// static pid_ctrl_t pid_roll;
//
// static pid_ctrl_t pid_yaw_angle;   // 外环：角度 → 角速度
// static pid_ctrl_t pid_yaw_rate;    // 内环：角速度 → 力矩
// static pid_ctrl_t pid_pitch_angle;
// static pid_ctrl_t pid_pitch_rate;
//
// static pid_ctrl_t pid_roll_angle;
// static pid_ctrl_t pid_roll_rate;
//
//
//
// static float target_depth = 1.45f;
// static float pitch_target = -25.0f;
// static float roll_target  = 0.0f;
// static float yaw_target = -134.0f;  // 目标航向（度）
//
//
// float heave_d = 0.0f;
// static const int16_t RPM_MIN = -4000;
// static const int16_t RPM_MAX =  4000;
// static const int16_t HOVER_MAX[4] = {
//     -1330,  // 前左
//     -1350,  // 前右
//     -1300,  // 后左
//     -1300   // 后右
// };
// static const int16_t HOVER_RPM[4] = {
//     -1600,  // 前左
//     -1600,  // 前右
//     -1600,  // 后左
//     -1600   // 后右
// };
// // -2200,  // 前左
// // -2200,  // 前右
// // -1850,  // 后左
// // -1900
// typedef enum {
//     MOTOR_FR = 0,
//     MOTOR_FL = 1,
//     MOTOR_RR = 2,
//     MOTOR_RL = 3,
// } motor_id_t;
// int16_t target_rpm[8];
// float heave_cmd_total = 0.0f;
//
// /**********矩阵加入****************************/
// #define N_THRUSTERS 8
// #define N_DOF 6
//
// static const float B[6][8] =
// {
//     /* Fx */ { 0, 0, 0, 0,  COS45,  COS45, COS45, COS45 },
//     /* Fy */ { 0, 0, 0, 0, COS45,  -COS45,  -COS45, COS45 },
//     /* Fz */ { 1, 1, 1, 1,  0,      0,      0,      0      },
//
//     /* Mx (roll, about X)  */ { -LX, +LX, -LX, +LX,  0, 0, 0, 0 },
//     /* My (pitch, about Y) */ { LY, LY, -LY, -LY,  0, 0, 0, 0 },
//     /* Mz (yaw)            */ {  0,   0,   0,   0, LZ, -LZ, LZ, -LZ }
// };
//
// static void mat6x8_mul_vec8(
//         const float A[6][8],
//         const float x[8],
//         float y[6])
// {
//     for (int i = 0; i < 6; i++)
//     {
//         y[i] = 0.0f;
//         for (int j = 0; j < 8; j++)
//             y[i] += A[i][j] * x[j];
//     }
// }
//
// static void mat8x6_transpose(
//         const float B[6][8],
//         float BT[8][6])
// {
//     for (int i = 0; i < 6; i++)
//         for (int j = 0; j < 8; j++)
//             BT[j][i] = B[i][j];
// }
//
//
//
// static inline int16_t constrain_f(int16_t v, int16_t lo, int16_t hi) {
//     return (v < lo) ? lo : ( (v > hi) ? hi : v );
// }
// static inline float constrain_f32(float v, float lo, float hi)
// {
//     if (v < lo) return lo;
//     if (v > hi) return hi;
//     return v;
// }
// static inline float deadband(float v, float db) {
//     return (fabsf(v) < db) ? 0.0f : v;
// }
//
// static inline float yaw_error_deg(float target, float current)
// {
//     float err = target - current;
//
//     if (err > 180.0f)  err -= 360.0f;
//     if (err < -180.0f) err += 360.0f;
//
//     return err;
// }
//
//
//
// extern int motor_enable_flag ;   // 0 = 停止, 1 = 启动
// // 初始化 PID（在系统启动时调用）
// void pid_outer_init(void)
// {
//     pid_inc_init(&pid_depth, 6.0f, 0.05f, 0.0f, -600.0f, 600.0f);
//
//   // 姿态 PID
//     pid_attitude_init(&pid_pitch, 5.0f, 1.0f, 0.0f, -300.0f, 300.0f);   // pitch PID
//     pid_attitude_init(&pid_roll,  5.0f, 0.15f, 0.4f, -300.0f, 300.0f);   // roll PID
//     // pid_attitude_init(&pid_yaw,  1.2f, 0.06f, 0.6f, -300.0f, 300.0f);   // yaw PID
//
//     /* ---------- yaw 外环（角度） ---------- */
//     pid_attitude_init(
//         &pid_yaw_angle,
//         1.2f,    // kp_angle
//         0.1f,    // ki_angle（很小）
//         0.0f,    // kd_angle = 0 ❗
//         -30.0f,  // 输出 = 目标角速度 (deg/s)
//          30.0f
//     );
//
//     /* ---------- yaw 内环（角速度） ---------- */
//     pid_attitude_init(
//         &pid_yaw_rate,
//         150.0f,    // kp_rate
//         0.05f,   // ki_rate（可选）
//         0.12f,    // kd_rate = 0（水下通常不需要）
//         -600.0f, // 输出 = Mz
//          600.0f
//     );
//
//     /* ---------- pitch 外环（角度 → 角速度） ---------- */
//     pid_attitude_init(
//         &pid_pitch_angle,
//         1.5f,     // kp_angle
//         0.0f,    // ki_angle
//         0.0f,     // kd = 0
//         -2.0f,   // deg/s
//          2.0f
//     );
//
//     /* ---------- pitch 内环（角速度 → My） ---------- */
//     pid_attitude_init(
//         &pid_pitch_rate,
//         300.0f,
//         0.05f,
//         0.12f,
//         -700.0f,
//          700.0f
//     );
//
//     /* ---------- roll 外环 ---------- */
//     pid_attitude_init(
//         &pid_roll_angle,
//         2.0f,
//         0.03f,
//         0.0f,
//         -15.0f,
//          15.0f
//     );
//
//     /* ---------- roll 内环 ---------- */
//     pid_attitude_init(
//         &pid_roll_rate,
//         30.0f,
//         0.0f,
//         1.5f,
//         -300.0f,
//          300.0f
//     );
// }
// extern int initialized ;
// static int16_t prev_target_rpm[4] = {-2293,-2293,-2293,-2293};
//
// typedef struct
// {
//     float Fx;   // 前向力
//     float Fy;   // 侧向力
//     float Fz;   // 垂向力（深度）
//     float Mx;   // Roll 力矩
//     float My;   // Pitch 力矩
//     float Mz;   // Yaw 力矩
// } wrench_t;
//
// static void allocator_matrix(
//         const wrench_t *cmd,
//         float thrust[8])
// {
//     float wrench[6] =
//     {
//         cmd->Fx,
//         cmd->Fy,
//         cmd->Fz,
//         cmd->Mx,
//         cmd->My,
//         cmd->Mz
//     };
//
//     static float BT[8][6];
//     static int initialized = 0;
//
//     if (!initialized)
//     {
//         mat8x6_transpose(B, BT);
//         initialized = 1;
//     }
//
//     /* 简化伪逆：T = Bᵀ * wrench */
//     for (int i = 0; i < 8; i++)
//     {
//         thrust[i] = 0.0f;
//         for (int j = 0; j < 6; j++)
//             thrust[i] += BT[i][j] * wrench[j];
//     }
// }
//
//
// static void thrust_to_rpm(
//         const float thrust[8],
//         int16_t rpm[8])
// {
//     for (int i = 0; i < 4; i++)
//     {
//         rpm[i] = HOVER_RPM[i] - (int16_t)(thrust[i]);
//         rpm[i] = constrain_f(rpm[i],  RPM_MIN, HOVER_MAX[i]);
//     }
//
//     /* 45° 推进器 */
//     for (int i = 4; i < 8; i++)
//     {
//         int16_t raw = 1600 + (int16_t)(thrust[i]);
//
//         if (raw > 0 && raw < YAW_RPM_MIN)
//             raw = YAW_RPM_MIN;
//         else if (raw < 0 && raw > -YAW_RPM_MIN)
//             raw = -YAW_RPM_MIN;
//
//         rpm[i] = constrain_f(raw, RPM_MIN, RPM_MAX);
//     }
// }
// float pitch_rate_target;
// static void controller_update(wrench_t *cmd, float dt)
// {
//     /* ---------- 深度控制 → Fz ---------- */
//     static float last_depth = 0.0f;
//     static float depth_rate_f = 0.0f;
//
//     float depth = Controller_U.INS_Out.h_R;
//     float depth_err = target_depth - depth;
//
//     float raw_rate = (depth - last_depth) / dt;
//     last_depth = depth;
//
//     raw_rate = constrain_f32(raw_rate, -0.5f, 0.5f);
//     depth_rate_f += 0.2f * (raw_rate - depth_rate_f);
//
//     float u_pi = pid_inc_calculate(&pid_depth, target_depth, depth, dt);
//     /* 原始向下推力 */
//     float Fz_cmd = u_pi * 80.0f;
//
//     // /* 单向约束：只能向下 */
//     // if (Fz_cmd < 0.0f)
//     //     Fz_cmd = 0.0f;
//
//     /* 最大下推限制（防止 ESC 过流） */
//     // Fz_cmd = constrain_f32(Fz_cmd, 0.0f, 300.0f);
//
//     cmd->Fz = Fz_cmd;
//
//
//
//     /* ---------- 姿态控制 ---------- */
//     float pitch = Controller_U.INS_Out.theta;
//     float roll  = Controller_U.INS_Out.phi;
//     float yaw      = Controller_U.INS_Out.psi;
//
//     float pitch_rate = Controller_U.INS_Out.q;
//     float roll_rate  = Controller_U.INS_Out.p;
//     float yaw_rate = Controller_U.INS_Out.r;
//
//     /* ---------- pitch 双环 ---------- */
//     float pitch_err = pitch_target - pitch;
//
//     /* ---------- pitch 双环 ---------- */
//     if (pitch_ctrl_enable==1)
//     {
//          pitch_rate_target =pid_pitch_angle_calculate(
//                 &pid_pitch_angle,
//                 pitch_target,
//                 pitch,
//                 dt);
//         // pitch_rate_target =-3.0f;   // 初始先设 0
//         cmd->My =pid_pitch_rate_calculate(
//             &pid_pitch_rate,
//             pitch_rate_target,
//             pitch_rate,
//             dt);
//     }
//     else{ cmd->My =0.0f;}
//
//
//     /* ---------- roll 双环 ---------- */
//     float roll_rate_target =pid_roll_angle_calculate(
//             &pid_roll_angle,
//             roll_target,
//             roll,
//             dt);
//
//     cmd->Mx =0.0f;
//         // pid_roll_rate_calculate(
//         //     &pid_roll_rate,
//         //     roll_rate_target,
//         //     roll_rate,
//         //     dt);
//
//     /* ---------- 姿态控制 ---------- */
//
//     // cmd->My = pid_attitude_calculate(
//     //               &pid_pitch,
//     //               pitch_target,
//     //               pitch,
//     //               pitch_rate,
//     //               dt);
//     //
//     // cmd->Mx = pid_attitude_calculate(
//     //               &pid_roll,
//     //               roll_target,
//     //               roll,
//     //               roll_rate,
//     //               dt);
//
//
//
//     /* ---------- yaw 外环 ---------- */
//     float yaw_err = yaw_error_deg(yaw_target, yaw);
//
//     float yaw_rate_target = pid_yaw_angle_calculate(
//                                 &pid_yaw_angle,
//                                 0.0f,
//                                 yaw_err,
//                                 dt);
//
//     yaw_rate_target = constrain_f32(yaw_rate_target, -30.0f, 30.0f);
//
//     /* ---------- yaw 内环：角速度 → 力矩 ---------- */
//     cmd->Mz =pid_yaw_rate_calculate(
//                   &pid_yaw_rate,
//                   yaw_rate_target,
//                   yaw_rate,
//                   dt);
//
//
//
//     /* ---------- 目前不用的通道 ---------- */
//     cmd->Fx = 0.0f;
//     cmd->Fy = 0.0f;
// }
//
// void Controller_step(void)
// {
//     if (!motor_enable_flag) return;
//     if (initialized < 600) return;
//
//     static uint32_t last_time_ms = 0;
//     uint32_t now_ms = systime_now_ms();
//     if (last_time_ms == 0)
//     {
//         last_time_ms = now_ms;
//         return;
//     }
//
//     float dt = (now_ms - last_time_ms) * 0.001f;
//     dt = constrain_f32(dt, 0.001f, 0.03f);
//     last_time_ms = now_ms;
//
//     if (Controller_U.INS_Out.h_R>10.0||Controller_U.INS_Out.h_R<-10.0)
//     {
//         rt_kprintf("|heave_cmd_total = xxx\n");return;
//     }
//     else
//     {
//         // rt_kprintf("|heave_cmd_total = yyy\n");
//     }
//     /* ---------- 控制器 ---------- */
//     wrench_t cmd = {0};
//     controller_update(&cmd, dt);
//
//     /* ---------- 分配 ---------- */
//     float thrust[8];
//     allocator_matrix(&cmd, thrust);
//
//     /* ---------- 执行 ---------- */
//     thrust_to_rpm(thrust, target_rpm);
//
//     for (int i = 0; i < 8; i++)
//         Controller_Y.Control_Out.actuator_rmp[i] = target_rpm[i];
//
//     static uint8_t log_cnt = 0;
//     log_cnt++;
//
//         if (log_cnt >= LOG_DIV)
//         {
//             log_cnt = 0;
//
//             float yaw      = Controller_U.INS_Out.psi;
//             float yaw_rate = Controller_U.INS_Out.r;
//             float yaw_err = yaw_error_deg(yaw_target, yaw);
//             // float yaw_rate_target=20.0f;
//             /* ---------- 姿态控制 ---------- */
//             float pitch = Controller_U.INS_Out.theta;
//             float roll  = Controller_U.INS_Out.phi;
//             // float yaw      = Controller_U.INS_Out.psi;
//
//             float pitch_rate = Controller_U.INS_Out.q;
//             float roll_rate  = Controller_U.INS_Out.p;
//             // float yaw_rate = Controller_U.INS_Out.r;
//
//             float pitch_err = pitch_target - pitch;
//             float p_term = pid_pitch.kp * pitch_err;
//             float d_term = -pid_pitch.kd * pitch_rate;
//             // float pitch_rate_target = -3.0f;
//             if (pitch_ctrl_enable==0)
//             {
//                 rt_kprintf(
//                     "[DEPTH] z=%.2f z_t=%.2f err=%.2f | Fz=%.1f | rpm=[%d %d %d %d]\n",
//                     Controller_U.INS_Out.h_R,
//                     target_depth,
//                     target_depth-Controller_U.INS_Out.h_R,
//                     cmd.Fz,
//                     target_rpm[0],
//                     target_rpm[1],
//                     target_rpm[2],
//                     target_rpm[3]
//                 );
//             }
//             else
//             {
//                     rt_kprintf(
//                       "[PITCH_OUT] z=%.2f"
//                       "th=%.2f th_t=%.2f | "
//                       "q=%.2f q_t=%.2f | "
//                       "My=%.1f | "
//                       "rpm=[%d %d %d %d]\n",
//                       Controller_U.INS_Out.h_R,
//                       pitch,
//                       pitch_target,
//                       pitch_rate,
//                       pitch_rate_target,
//                       cmd.My,
//                       target_rpm[0],
//                       target_rpm[1],
//                       target_rpm[2],
//                       target_rpm[3]
//                 );
//
//
//             }
//
//
//         }
//
// }




/************pitch 和roll=0时的基础模型，yaw是双环控制，参数微调，定深度和定角度和定姿态可全部实现，yaw内环D要有，要不然会抖动********/
//
// Created by PC on 2025/10/15.
//
// #include "controller.h"
// // #include "dronecan_esc.h"
//  extern rt_device_t motor_dev;
//
// #define YAW_RPM_MIN  1400
//
// #define COS45 0.70710678f
// #define LZ    0.32f   // 前后 45° 推进器到质心距离（Yaw）
// #define LY 0.32f   // 前后推进器到质心的距离（你量一个，单位 m）
// #define LX 0.13f   // 左右推进器到质心的距离
//
// #define LOG_DIV 10   // 20ms * 10 = 200ms
//
// ExtU_Controller_T Controller_U;
// ExtY_Controller_T Controller_Y;
//
// // =================== PID 控制器 ===================
// static pid_inc_t pid_depth;
// static pid_ctrl_t pid_pitch;
// static pid_ctrl_t pid_roll;
// // static pid_ctrl_t pid_yaw;
// static pid_ctrl_t pid_yaw_angle;   // 外环：角度 → 角速度
// static pid_ctrl_t pid_yaw_rate;    // 内环：角速度 → 力矩
//
//
// static float target_depth = 1.3f;
// static float pitch_target = 0.0f;
// static float roll_target  = 0.0f;
// static float yaw_target = -134.0f;  // 目标航向（度）
//
//
// float heave_d = 0.0f;
// static const int16_t RPM_MIN = -4000;
// static const int16_t RPM_MAX =  4000;
// static const int16_t HOVER_RPM[4] = {
//     -2200,  // 前左
//     -2200,  // 前右
//     -1850,  // 后左
//     -1900   // 后右
// };
// typedef enum {
//     MOTOR_FR = 0,
//     MOTOR_FL = 1,
//     MOTOR_RR = 2,
//     MOTOR_RL = 3,
// } motor_id_t;
// int16_t target_rpm[8];
// float heave_cmd_total = 0.0f;
//
// static inline int16_t constrain_f(int16_t v, int16_t lo, int16_t hi) {
//     return (v < lo) ? lo : ( (v > hi) ? hi : v );
// }
// static inline float constrain_f32(float v, float lo, float hi)
// {
//     if (v < lo) return lo;
//     if (v > hi) return hi;
//     return v;
// }
// static inline float deadband(float v, float db) {
//     return (fabsf(v) < db) ? 0.0f : v;
// }
//
// static inline float yaw_error_deg(float target, float current)
// {
//     float err = target - current;
//
//     if (err > 180.0f)  err -= 360.0f;
//     if (err < -180.0f) err += 360.0f;
//
//     return err;
// }
//
//
//
// extern int motor_enable_flag ;   // 0 = 停止, 1 = 启动
// // 初始化 PID（在系统启动时调用）
// void pid_outer_init(void)
// {
//     pid_inc_init(&pid_depth, 10.0f, 0.5f, 0.0f, -600.0f, 600.0f);
//
//   // 姿态 PID
//     pid_attitude_init(&pid_pitch, 5.0f, 1.0f, 0.0f, -300.0f, 300.0f);   // pitch PID
//     pid_attitude_init(&pid_roll,  0.8f, 0.15f, 0.4f, -300.0f, 300.0f);   // roll PID
//     // pid_attitude_init(&pid_yaw,  1.2f, 0.06f, 0.6f, -300.0f, 300.0f);   // yaw PID
//
//     /* ---------- yaw 外环（角度） ---------- */
//     pid_attitude_init(
//         &pid_yaw_angle,
//         1.2f,    // kp_angle
//         0.1f,    // ki_angle（很小）
//         0.0f,    // kd_angle = 0 ❗
//         -30.0f,  // 输出 = 目标角速度 (deg/s)
//          30.0f
//     );
//
//     /* ---------- yaw 内环（角速度） ---------- */
//     pid_attitude_init(
//         &pid_yaw_rate,
//         150.0f,    // kp_rate
//         0.05f,   // ki_rate（可选）
//         0.1f,    // kd_rate = 0（水下通常不需要）
//         -600.0f, // 输出 = Mz
//          600.0f
//     );
// }
// extern int initialized ;
// static int16_t prev_target_rpm[4] = {-2293,-2293,-2293,-2293};
//
// typedef struct
// {
//     float Fx;   // 前向力
//     float Fy;   // 侧向力
//     float Fz;   // 垂向力（深度）
//     float Mx;   // Roll 力矩
//     float My;   // Pitch 力矩
//     float Mz;   // Yaw 力矩
// } wrench_t;
//
// static void allocator_vertical(
//         const wrench_t *cmd,
//         float thrust[8])
// {
//     float Fz_q = cmd->Fz * 0.25f;
//     float My_q =cmd->My / (2.0f * LY);
//     float Mx_q =cmd->Mx / (2.0f * LX);
//
//     // 0: FR  1: FL  2: RR  3: RL
//     thrust[MOTOR_FR] = Fz_q + My_q + Mx_q;
//     thrust[MOTOR_FL] = Fz_q + My_q - Mx_q;
//     thrust[MOTOR_RR] = Fz_q - My_q + Mx_q;
//     thrust[MOTOR_RL] = Fz_q - My_q - Mx_q;
//
//     /* ---------- 45° 推进器（Fx / Fy / Mz） ---------- */
//     float Fx_q = cmd->Fx * 0.25f / COS45;
//     float Fy_q = cmd->Fy * 0.25f / COS45;
//     float Mz_q = cmd->Mz / (4.0f * LZ * COS45);
//
//     // T5: 前右
//     thrust[4] = +Fx_q - Fy_q + Mz_q;
//
//     // T6: 前左
//     thrust[5] = +Fx_q + Fy_q - Mz_q;
//
//     // T7: 后右
//     thrust[6] = +Fx_q + Fy_q + Mz_q;
//
//     // T8: 后左
//     thrust[7] = +Fx_q - Fy_q - Mz_q;
// }
//
// static void thrust_to_rpm(
//         const float thrust[8],
//         int16_t rpm[8])
// {
//     for (int i = 0; i < 4; i++)
//     {
//         rpm[i] = HOVER_RPM[i] - (int16_t)(thrust[i]);
//         rpm[i] = constrain_f(rpm[i], RPM_MIN, RPM_MAX);
//     }
//
//     /* 45° 推进器 */
//     for (int i = 4; i < 8; i++)
//     {
//         int16_t raw = 1600 + (int16_t)(thrust[i]);
//
//         if (raw > 0 && raw < YAW_RPM_MIN)
//             raw = YAW_RPM_MIN;
//         else if (raw < 0 && raw > -YAW_RPM_MIN)
//             raw = -YAW_RPM_MIN;
//
//         rpm[i] = constrain_f(raw, RPM_MIN, RPM_MAX);
//     }
// }
//
// static void controller_update(wrench_t *cmd, float dt)
// {
//     /* ---------- 深度控制 → Fz ---------- */
//     static float last_depth = 0.0f;
//     static float depth_rate_f = 0.0f;
//
//     float depth = Controller_U.INS_Out.h_R;
//     float depth_err = target_depth - depth;
//
//     float raw_rate = (depth - last_depth) / dt;
//     last_depth = depth;
//
//     raw_rate = constrain_f32(raw_rate, -0.5f, 0.5f);
//     depth_rate_f += 0.2f * (raw_rate - depth_rate_f);
//
//     float u_pi = pid_inc_calculate(&pid_depth, target_depth, depth, dt);
//     float u_d  = -3.0f * depth_rate_f;
//
//     cmd->Fz = (u_pi + u_d) * 80.0f;   // 保留你现在验证过的倍率
//
//
//     /* ---------- 姿态控制 ---------- */
//     float pitch = Controller_U.INS_Out.theta;
//     float roll  = Controller_U.INS_Out.phi;
//     float yaw      = Controller_U.INS_Out.psi;
//
//     float pitch_rate = Controller_U.INS_Out.q;
//     float roll_rate  = Controller_U.INS_Out.p;
//     float yaw_rate = Controller_U.INS_Out.r;
//
//     cmd->My = pid_attitude_calculate(
//                   &pid_pitch,
//                   pitch_target,
//                   pitch,
//                   pitch_rate,
//                   dt);
//
//     cmd->Mx = pid_attitude_calculate(
//                   &pid_roll,
//                   roll_target,
//                   roll,
//                   roll_rate,
//                   dt);
//
//     /* ---------- yaw 外环 ---------- */
//     float yaw_err = yaw_error_deg(yaw_target, yaw);
//
//     float yaw_rate_target = pid_yaw_angle_calculate(
//                                 &pid_yaw_angle,
//                                 0.0f,
//                                 yaw_err,
//                                 dt);
//
//     yaw_rate_target = constrain_f32(yaw_rate_target, -30.0f, 30.0f);
//
//     /* ---------- yaw 内环：角速度 → 力矩 ---------- */
//     cmd->Mz = pid_yaw_rate_calculate(
//                   &pid_yaw_rate,
//                   yaw_rate_target,
//                   yaw_rate,
//                   dt);
//
//
//
//     /* ---------- 目前不用的通道 ---------- */
//     cmd->Fx = 0.0f;
//     cmd->Fy = 0.0f;
// }
//
// void Controller_step(void)
// {
//     if (!motor_enable_flag) return;
//     if (initialized < 700) return;
//
//     static uint32_t last_time_ms = 0;
//     uint32_t now_ms = systime_now_ms();
//     if (last_time_ms == 0)
//     {
//         last_time_ms = now_ms;
//         return;
//     }
//
//     float dt = (now_ms - last_time_ms) * 0.001f;
//     dt = constrain_f32(dt, 0.001f, 0.03f);
//     last_time_ms = now_ms;
//
//     if (Controller_U.INS_Out.h_R>10.0||Controller_U.INS_Out.h_R<-10.0)
//     {
//         rt_kprintf("|heave_cmd_total = xxx\n");return;
//     }
//     else
//     {
//         // rt_kprintf("|heave_cmd_total = yyy\n");
//     }
//     /* ---------- 控制器 ---------- */
//     wrench_t cmd = {0};
//     controller_update(&cmd, dt);
//
//     /* ---------- 分配 ---------- */
//     float thrust[8];
//     allocator_vertical(&cmd, thrust);
//
//     /* ---------- 执行 ---------- */
//     thrust_to_rpm(thrust, target_rpm);
//
//     for (int i = 0; i < 8; i++)
//         Controller_Y.Control_Out.actuator_rmp[i] = target_rpm[i];
//
//     static uint8_t log_cnt = 0;
//     log_cnt++;
//
//         if (log_cnt >= LOG_DIV)
//         {
//             log_cnt = 0;
//
//             float yaw      = Controller_U.INS_Out.psi;
//             float yaw_rate = Controller_U.INS_Out.r;
//             float yaw_err = yaw_error_deg(yaw_target, yaw);
//             float yaw_rate_target=20.0f;
//             /* ---------- 姿态控制 ---------- */
//             float pitch = Controller_U.INS_Out.theta;
//             float roll  = Controller_U.INS_Out.phi;
//             // float yaw      = Controller_U.INS_Out.psi;
//
//             float pitch_rate = Controller_U.INS_Out.q;
//             float roll_rate  = Controller_U.INS_Out.p;
//             // float yaw_rate = Controller_U.INS_Out.r;
//
//             float pitch_err = pitch_target - pitch;
//             float p_term = pid_pitch.kp * pitch_err;
//             float d_term = -pid_pitch.kd * pitch_rate;
//
//             rt_kprintf(
//                 "[PITCH] ang=%.2f err=%.2f rate=%.2f "
//                 "P=%.2f D=%.2f My=%.2f,T1=%d,T3=%d,target_deep=%.2f\n",
//                 roll,
//                 pitch_err,
//                 pitch_rate,
//                 p_term,
//                 d_term,
//                 cmd.My,
//                 target_rpm[0],
//                 target_rpm[2],
//                 Controller_U.INS_Out.h_R
//             );
//
//         }
//
// }


/**********定深度，效果更好一点，推进器初始值需要更改一下*************************/
// //
// // Created by PC on 2025/10/15.
// //
// #include "controller.h"
// // #include "dronecan_esc.h"
// extern rt_device_t motor_dev;
//
// #define LY 0.32f   // 前后推进器到质心的距离（你量一个，单位 m）
// #define LX 0.13f   // 左右推进器到质心的距离
//
// #define LOG_DIV 20   // 20ms * 10 = 200ms
//
// #define DEG2RAD (0.017453292f)
//
// /*
//  * Pitch 前馈力矩系数
//  * 用你 -30° 实测值反推：
//  *   My(-30°) ≈ -55
//  *   K = 110
//  */
// #define K_PITCH_BIAS 165.0f
//
// static inline float pitch_bias(float pitch_target_deg)
// {
//     return K_PITCH_BIAS * sinf(pitch_target_deg * DEG2RAD);
// }
//
// ExtU_Controller_T Controller_U;
// ExtY_Controller_T Controller_Y;
//
// // =================== PID 控制器 ===================
// static pid_inc_t pid_depth;
// static pid_ctrl_t pid_pitch;
// static pid_ctrl_t pid_roll;
//
// static float target_depth = 1.6f;
// static float pitch_target = -30.0f;
// static float roll_target  = 0.0f;
//
// float heave_d = 0.0f;
// static const int16_t RPM_MIN = -4000;
// static const int16_t RPM_MAX =  4000;
// // static const int16_t HOVER_RPM[8] = {//pitch=0.0
// //     -2150,  // 前左
// //     -2200,  // 前右
// //     -1850,  // 后左
// //     -1900,  // 后右
// //     0,
// //     0,
// //     0,
// //     0
// // };
// static const int16_t HOVER_RPM[8] = {
//     -2030,  // 前左
//     -1980,  // 前右
//     -2010,  // 后左
//     -2060,  // 后右
//     -1900,
//     -1900,
//     -1900,
//     -1900
// };
// typedef enum {
//     MOTOR_FR = 0,
//     MOTOR_FL = 1,
//     MOTOR_RR = 2,
//     MOTOR_RL = 3,
// } motor_id_t;
// int16_t target_rpm[8];
// float heave_cmd_total = 0.0f;
//
// static inline int16_t constrain_f(int16_t v, int16_t lo, int16_t hi) {
//     return (v < lo) ? lo : ( (v > hi) ? hi : v );
// }
// static inline float constrain_f32(float v, float lo, float hi)
// {
//     if (v < lo) return lo;
//     if (v > hi) return hi;
//     return v;
// }
// static inline float deadband(float v, float db) {
//     return (fabsf(v) < db) ? 0.0f : v;
// }
// extern int motor_enable_flag ;   // 0 = 停止, 1 = 启动
// // 初始化 PID（在系统启动时调用）
// void pid_outer_init(void)
// {
//     pid_inc_init(&pid_depth, 5.0f, 0.2f, 0.0f, -600.0f, 600.0f);
//
//   // 姿态 PID
//     pid_attitude_init(&pid_pitch, 3.0f, 1.0f, 1.8f, -300.0f, 300.0f);   // pitch PID
//     pid_attitude_init(&pid_roll,  0.8f, 0.15f, 0.4f, -300.0f, 300.0f);   // roll PID
// }
// extern int initialized ;
// static int16_t prev_target_rpm[4] = {-2293,-2293,-2293,-2293};
//
// typedef struct
// {
//     float Fx;   // 前向力
//     float Fy;   // 侧向力
//     float Fz;   // 垂向力（深度）
//     float Mx;   // Roll 力矩
//     float My;   // Pitch 力矩
//     float Mz;   // Yaw 力矩
// } wrench_t;
//
// static void allocator_vertical(
//         const wrench_t *cmd,
//         float thrust[8])
// {
//     float pitch = Controller_U.INS_Out.theta * DEG2RAD;
//     float cos_pitch = constrain_f32(cosf(pitch), 0.85f, 1.0f);
//     float sin_pitch = sinf(pitch);
//     float k_45 = constrain_f32(fabsf(sin_pitch), 0.0f, 0.6f);
//
//     /* ---------- 45° 权重（低通） ---------- */
//     static float k45_f = 0.0f;
//     float k45_raw = constrain_f32(fabsf(sin_pitch), 0.0f, 0.6f);
//     k45_f += 0.1f * (k45_raw - k45_f);
//
//
//     float Fz_vert = cmd->Fz * 0.65f;   // 60% 给垂推
//     float Fz_45   = cmd->Fz * 0.35f;   // 40% 给 45°
//
//
//     float Fz_q = (Fz_vert / cos_pitch) * 0.25f;
//
//     /* ---------- pitch 力矩分担 ---------- */
//     float My_vert = cmd->My * 0.7f;   // 70% 给垂推
//     float My_45   = cmd->My * 0.3f;   // 30% 给 45°
//
//     float My_q = My_vert / (2.0f * LY);
//     float Mx_q = cmd->Mx / (2.0f * LX);
//
//
//     // 防止 My 吃掉深度
//     // float My_q_limit = 0.7f * fabsf(Fz_q);
//     // My_q = constrain_f32(My_q, -My_q_limit, My_q_limit);
//
//
//     // 0: FR  1: FL  2: RR  3: RL
//     thrust[MOTOR_FR] = Fz_q + My_q + Mx_q;
//     thrust[MOTOR_FL] = Fz_q + My_q - Mx_q;
//     thrust[MOTOR_RR] = Fz_q - My_q + Mx_q;
//     thrust[MOTOR_RL] = Fz_q - My_q - Mx_q;
//
//     float Fz_45_q = Fz_45 * k_45 * 0.25f;
//
//     thrust[4] += Fz_45_q;   // 右前
//     thrust[5] += Fz_45_q;   // 左前
//     thrust[6] -= Fz_45_q;   // 右后
//     thrust[7] -= Fz_45_q;   // 左后
//
// }
//
// static void thrust_to_rpm(
//         const float thrust[8],
//         int16_t rpm[8])
// {
//     for (int i = 0; i < 4; i++)
//     {
//         rpm[i] = HOVER_RPM[i] - (int16_t)(thrust[i]);
//         rpm[i] = constrain_f(rpm[i], RPM_MIN, RPM_MAX);
//     }
//
//     for (int i = 4; i < 8; i++)
//     {
//         rpm[i] =HOVER_RPM[i]-(int16_t)(thrust[i]);   // 注意符号方向
//         rpm[i] = constrain_f(rpm[i], RPM_MIN, RPM_MAX);
//     }
// }
//
// static void controller_update(wrench_t *cmd, float dt)
// {
//     /* ---------- 深度控制 → Fz ---------- */
//     static float last_depth = 0.0f;
//     static float depth_rate_f = 0.0f;
//
//     float depth = Controller_U.INS_Out.h_R;
//     float depth_err = target_depth - depth;
//
//     if (depth < 1.2f)
//         pitch_target = -20.0f;
//     else if (depth < 1.4f)
//         pitch_target = -25.0f;
//     else
//         pitch_target = -30.0f;
//
//     float raw_rate = (depth - last_depth) / dt;
//     last_depth = depth;
//
//     raw_rate = constrain_f32(raw_rate, -0.5f, 0.5f);
//     depth_rate_f += 0.2f * (raw_rate - depth_rate_f);
//
//     float u_pi = pid_inc_calculate(&pid_depth, target_depth, depth, dt);
//     float u_d  = -3.0f * depth_rate_f;
//
//     cmd->Fz = (u_pi + u_d) * 80.0f;   // 保留你现在验证过的倍率
//
//
//     /* ---------- 姿态控制 ---------- */
//     float pitch = Controller_U.INS_Out.theta;
//     float roll  = Controller_U.INS_Out.phi;
//
//     float pitch_rate = Controller_U.INS_Out.q;
//     float roll_rate  = Controller_U.INS_Out.p;
//
//     float pitch_err = pitch_target - pitch;
//     float My_ff = K_PITCH_BIAS * sinf(pitch_err * DEG2RAD);
//     float My_pid = pid_attitude_calculate(
//                        &pid_pitch,
//                        pitch_target,
//                        pitch,
//                        pitch_rate,
//                        dt);
//
//     cmd->My = My_ff + My_pid;
//
//     cmd->Mx = pid_attitude_calculate(
//                   &pid_roll,
//                   roll_target,
//                   roll,
//                   roll_rate,
//                   dt);
//
//     /* ---------- 目前不用的通道 ---------- */
//     cmd->Fx = 0.0f;
//     cmd->Fy = 0.0f;
//     cmd->Mz = 0.0f;
// }
//
// void Controller_step(void)
// {
//     if (!motor_enable_flag) return;
//     if (initialized < 900) return;
//
//     static uint32_t last_time_ms = 0;
//     uint32_t now_ms = systime_now_ms();
//     if (last_time_ms == 0)
//     {
//         last_time_ms = now_ms;
//         return;
//     }
//
//     float dt = (now_ms - last_time_ms) * 0.001f;
//     dt = constrain_f32(dt, 0.001f, 0.03f);
//     last_time_ms = now_ms;
//
//     if (Controller_U.INS_Out.h_R>10.0||Controller_U.INS_Out.h_R<-10.0)
//     {
//         rt_kprintf("|heave_cmd_total = xxx\n");return;
//     }
//     else
//     {
//         // rt_kprintf("|heave_cmd_total = yyy\n");
//     }
//     /* ---------- 控制器 ---------- */
//     wrench_t cmd = {0};
//     controller_update(&cmd, dt);
//
//     /* ---------- 分配 ---------- */
//     float thrust[8];
//     allocator_vertical(&cmd, thrust);
//
//     /* ---------- 执行 ---------- */
//     thrust_to_rpm(thrust, target_rpm);
//
//     for (int i = 0; i < 8; i++)
//         Controller_Y.Control_Out.actuator_rmp[i] = target_rpm[i];
//
//     static uint8_t log_cnt = 0;
//     log_cnt++;
//
//     static uint8_t dbg_page = 0;
//
//     if (log_cnt >= LOG_DIV)
//     {
//         log_cnt = 0;
//         dbg_page ^= 1;   // 0/1 交替
//
//         float pitch_rad = Controller_U.INS_Out.theta * DEG2RAD;
//         float cos_pitch = cosf(pitch_rad);
//         float sin_pitch = sinf(pitch_rad);
//
//         float Fz_vert = cmd.Fz * 0.6f;
//         float Fz_45   = cmd.Fz * 0.4f;
//
//         float Fz_vert_q = (Fz_vert / cos_pitch) * 0.25f;
//         float Fz_45_q   = Fz_45 * fabsf(sin_pitch) * 0.25f;
//
//         float My_ff  = pitch_bias(pitch_target);
//         float My_pid = cmd.My - My_ff;
//         float pitch_err = pitch_target - Controller_U.INS_Out.theta;
//
//     //     rt_kprintf(
//     //     "[DP] z=%.2f / %.2f  | pitch=%.2f / %.2f\n",
//     //     Controller_U.INS_Out.h_R,     // 当前深度
//     //     target_depth,                 // 目标深度
//     //     Controller_U.INS_Out.theta,   // 当前俯仰角（deg）
//     //     pitch_target                  // 目标俯仰角（deg）
//     // );
//
//         if (dbg_page == 0)
//         {
//             rt_kprintf(
//                 "[DBG] z=%.2f tgt=%.1f | pitch=%.2f err=%.2f | "
//                 "My=%.1f (ff=%.1f pid=%.1f)\n",
//                 Controller_U.INS_Out.h_R,
//                 pitch_target,
//                 Controller_U.INS_Out.theta,
//                 pitch_err,
//                 cmd.My,
//                 My_ff,
//                 My_pid
//             );
//         }
//         else
//         {
//             rt_kprintf(
//                 "      Fz=%.0f | V=%.0f 45=%.0f | "
//                 "Vq=%.1f 45q=%.1f | dRPMv=%d dRPM45=%d\n",
//                 cmd.Fz,
//                 Fz_vert,
//                 Fz_45,
//                 Fz_vert_q,
//                 Fz_45_q,
//                 target_rpm[MOTOR_FR] - target_rpm[MOTOR_RR],
//                 target_rpm[4] - target_rpm[6]
//             );
//         }
//     }
// }


// /*******************************深度环和姿态环差不多定型，俯仰角度抬不上去***************************************/
// extern rt_device_t motor_dev;
//
// #define LY 0.32f   // 前后推进器到质心的距离（你量一个，单位 m）
// #define LX 0.13f   // 左右推进器到质心的距离
//
// #define LOG_DIV 20   // 20ms * 10 = 200ms
//
// ExtU_Controller_T Controller_U;
// ExtY_Controller_T Controller_Y;
//
// // =================== PID 控制器 ===================
// static pid_inc_t pid_depth;
// static pid_ctrl_t pid_pitch;
// static pid_ctrl_t pid_roll;
//
// static float target_depth = 1.3f;
// static float pitch_target = -30.0f;
// static float roll_target  = 0.0f;
//
// float heave_d = 0.0f;
// static const int16_t RPM_MIN = -4000;
// static const int16_t RPM_MAX =  4000;
// static const int16_t HOVER_RPM[4] = {
//     -2150,  // 前左
//     -2200,  // 前右
//     -1850,  // 后左
//     -1900   // 后右
// };
// typedef enum {
//     MOTOR_FR = 0,
//     MOTOR_FL = 1,
//     MOTOR_RR = 2,
//     MOTOR_RL = 3,
// } motor_id_t;
// int16_t target_rpm[8];
// float heave_cmd_total = 0.0f;
//
// static inline int16_t constrain_f(int16_t v, int16_t lo, int16_t hi) {
//     return (v < lo) ? lo : ( (v > hi) ? hi : v );
// }
// static inline float constrain_f32(float v, float lo, float hi)
// {
//     if (v < lo) return lo;
//     if (v > hi) return hi;
//     return v;
// }
// static inline float deadband(float v, float db) {
//     return (fabsf(v) < db) ? 0.0f : v;
// }
// extern int motor_enable_flag ;   // 0 = 停止, 1 = 启动
// // 初始化 PID（在系统启动时调用）
// void pid_outer_init(void)
// {
//     pid_inc_init(&pid_depth, 10.0f, 0.5f, 0.0f, -600.0f, 600.0f);
//
//   // 姿态 PID
//     pid_attitude_init(&pid_pitch, 3.0f, 1.0f, 1.3f, -300.0f, 300.0f);   // pitch PID
//     pid_attitude_init(&pid_roll,  0.8f, 0.15f, 0.4f, -300.0f, 300.0f);   // roll PID
// }
// extern int initialized ;
// static int16_t prev_target_rpm[4] = {-2293,-2293,-2293,-2293};
//
// typedef struct
// {
//     float Fx;   // 前向力
//     float Fy;   // 侧向力
//     float Fz;   // 垂向力（深度）
//     float Mx;   // Roll 力矩
//     float My;   // Pitch 力矩
//     float Mz;   // Yaw 力矩
// } wrench_t;
//
// static void allocator_vertical(
//         const wrench_t *cmd,
//         float thrust[8])
// {
//     float Fz_q = 70.0f;//cmd->Fz * 0.25f;
//     float My_q = cmd->My / (2.0f * LY);
//     float Mx_q = cmd->Mx / (2.0f * LX);
//
//     // 0: FR  1: FL  2: RR  3: RL
//     thrust[MOTOR_FR] = Fz_q + My_q + Mx_q;
//     thrust[MOTOR_FL] = Fz_q + My_q - Mx_q;
//     thrust[MOTOR_RR] = Fz_q - My_q + Mx_q;
//     thrust[MOTOR_RL] = Fz_q - My_q - Mx_q;
//
//     // 其余推进器暂不用
//     for (int i = 4; i < 8; i++)
//         thrust[i] = 0.0f;
//
//     // 45° 推进器先不用
//     for (int i = 4; i < 8; i++)
//         thrust[i] = 0.0f;
// }
//
// static void thrust_to_rpm(
//         const float thrust[8],
//         int16_t rpm[8])
// {
//     for (int i = 0; i < 4; i++)
//     {
//         rpm[i] = HOVER_RPM[i] - (int16_t)(thrust[i]);
//         rpm[i] = constrain_f(rpm[i], RPM_MIN, RPM_MAX);
//     }
//
//     for (int i = 4; i < 8; i++)
//         rpm[i] = 0;
// }
//
// static void controller_update(wrench_t *cmd, float dt)
// {
//     /* ---------- 深度控制 → Fz ---------- */
//     static float last_depth = 0.0f;
//     static float depth_rate_f = 0.0f;
//
//     float depth = Controller_U.INS_Out.h_R;
//     float depth_err = target_depth - depth;
//
//     float raw_rate = (depth - last_depth) / dt;
//     last_depth = depth;
//
//     raw_rate = constrain_f32(raw_rate, -0.5f, 0.5f);
//     depth_rate_f += 0.2f * (raw_rate - depth_rate_f);
//
//     float u_pi = pid_inc_calculate(&pid_depth, target_depth, depth, dt);
//     float u_d  = -3.0f * depth_rate_f;
//
//     cmd->Fz = (u_pi + u_d) * 80.0f;   // 保留你现在验证过的倍率
//
//
//     /* ---------- 姿态控制 ---------- */
//     float pitch = Controller_U.INS_Out.theta;
//     float roll  = Controller_U.INS_Out.phi;
//
//     float pitch_rate = Controller_U.INS_Out.q;
//     float roll_rate  = Controller_U.INS_Out.p;
//
//     cmd->My = pid_attitude_calculate(
//                   &pid_pitch,
//                   pitch_target,
//                   pitch,
//                   pitch_rate,
//                   dt);
//
//     cmd->Mx = pid_attitude_calculate(
//                   &pid_roll,
//                   roll_target,
//                   roll,
//                   roll_rate,
//                   dt);
//
//     /* ---------- 目前不用的通道 ---------- */
//     cmd->Fx = 0.0f;
//     cmd->Fy = 0.0f;
//     cmd->Mz = 0.0f;
// }
//
// void Controller_step(void)
// {
//     if (!motor_enable_flag) return;
//     if (initialized < 700) return;
//
//     static uint32_t last_time_ms = 0;
//     uint32_t now_ms = systime_now_ms();
//     if (last_time_ms == 0)
//     {
//         last_time_ms = now_ms;
//         return;
//     }
//
//     float dt = (now_ms - last_time_ms) * 0.001f;
//     dt = constrain_f32(dt, 0.001f, 0.03f);
//     last_time_ms = now_ms;
//
//     if (Controller_U.INS_Out.h_R>10.0||Controller_U.INS_Out.h_R<-10.0)
//     {
//         rt_kprintf("|heave_cmd_total = xxx\n");return;
//     }
//     else
//     {
//         // rt_kprintf("|heave_cmd_total = yyy\n");
//     }
//     /* ---------- 控制器 ---------- */
//     wrench_t cmd = {0};
//     controller_update(&cmd, dt);
//
//     /* ---------- 分配 ---------- */
//     float thrust[8];
//     allocator_vertical(&cmd, thrust);
//
//     /* ---------- 执行 ---------- */
//     thrust_to_rpm(thrust, target_rpm);
//
//     for (int i = 0; i < 8; i++)
//         Controller_Y.Control_Out.actuator_rmp[i] = target_rpm[i];
//
//     static uint8_t log_cnt = 0;
//     log_cnt++;
//
//     if (log_cnt >= LOG_DIV)
//     {
//         log_cnt = 0;
//
//         float pitch_err = pitch_target - Controller_U.INS_Out.theta;
//
//         rt_kprintf(
//             "[DBG] z=%.2f pitch=%.2f err=%.2f My=%.1f My/LY=%.1f rpmF=%d rpmR=%d\n",
//             Controller_U.INS_Out.h_R,
//             Controller_U.INS_Out.theta,
//             pitch_err,
//             cmd.My,
//             cmd.My / LY,
//             target_rpm[MOTOR_FR],
//             target_rpm[MOTOR_RR]
//         );
//     }
// }


/*******************************定深控制加姿态平衡微调，***************************************/
// extern rt_device_t motor_dev;
//
// #define MIN_RUN_RPM 1200
// #define LOG_DIV 10   // 20ms * 10 = 200ms
//
// ExtU_Controller_T Controller_U;
// ExtY_Controller_T Controller_Y;
//
// // =================== PID 控制器 ===================
// static pid_inc_t pid_depth;
// static pid_ctrl_t pid_pitch;
// static pid_ctrl_t pid_roll;
//
// static float target_depth = 0.9;
// static float pitch_target = 0.0f;
// static float roll_target  = 0.0f;
//
// float heave_d = 0.0f;
// static const int16_t RPM_MIN = -4000;
// static const int16_t RPM_MAX =  4000;
// static const int16_t HOVER_RPM[4] = {
//     -2150,  // 前左
//     -2200,  // 前右
//     -1850,  // 后左
//     -1900   // 后右
// };
// int16_t target_rpm[4];
// float heave_cmd_total = 0.0f;
//
// static inline int16_t constrain_f(int16_t v, int16_t lo, int16_t hi) {
//     return (v < lo) ? lo : ( (v > hi) ? hi : v );
// }
// static inline float constrain_f32(float v, float lo, float hi)
// {
//     if (v < lo) return lo;
//     if (v > hi) return hi;
//     return v;
// }
// static inline float deadband(float v, float db) {
//     return (fabsf(v) < db) ? 0.0f : v;
// }
// extern int motor_enable_flag ;   // 0 = 停止, 1 = 启动
// // 初始化 PID（在系统启动时调用）
// void pid_outer_init(void)
// {
//     pid_inc_init(&pid_depth, 10.0f, 0.5f, 0.0f, -600.0f, 600.0f);
//
//   // 姿态 PID
//     pid_attitude_init(&pid_pitch, 10.0f, 0.6f, 4.0f, -600.0f, 600.0f);   // pitch PID
//     pid_attitude_init(&pid_roll,  6.0f, 0.15f, 3.0f, -300.0f, 300.0f);   // roll PID
// }
// extern int initialized ;
// static int16_t prev_target_rpm[4] = {-2293,-2293,-2293,-2293};
//
// void Controller_step(void)
// {
//     if (!motor_enable_flag) return;
//     if (initialized<700)
//     {
//         // initialized++;
//         return;
//     }
//     /* --- 1) 计算 dt --- */
//     static uint32_t last_time_ms = 0;
//
//     uint32_t now_ms = systime_now_ms();
//     float dt;
//
//     if (last_time_ms == 0)
//     {
//         last_time_ms = now_ms;
//         return;
//     }
//
//     dt = (now_ms - last_time_ms) * 0.001f;
//     dt = constrain_f32(dt, 0.001f, 0.03f);  // 1ms ~ 20ms
//     last_time_ms = now_ms;
//
//     /* --- 2) 读取传感器 --- */
//     static volatile float depth = 0.0f;
//     depth = Controller_U.INS_Out.h_R;
//     float pitch = Controller_U.INS_Out.theta; // rad
//     float roll  = Controller_U.INS_Out.phi;   // rad
//     float pitch_rate = Controller_U.INS_Out.q;   // rad/s
//     float roll_rate  = Controller_U.INS_Out.p;   // deg/s
//
//
//     /* --- 3) 深度环 PID --- */
//     static float collective_heave = 0.0f;   // 整体垂向推力
//     static float last_depth = 0.0f;
//     static float depth_rate_f = 0.0f;
//
//     float raw_rate = (depth - last_depth) / dt;
//     last_depth = depth;
//
//     // 限幅（物理合理）
//     raw_rate = constrain_f32(raw_rate, -0.5f, 0.5f);
//
//     // 一阶低通滤波
//     depth_rate_f += 0.2f * (raw_rate - depth_rate_f);
//
//
//     float u_pi = pid_inc_calculate(&pid_depth, target_depth, depth, dt);
//     float u_d  = -3.0f * depth_rate_f;
//
//     collective_heave = (u_pi + u_d) * 20.0f;
//
//     // rt_kprintf("|deep=%f;heave_cmd_total = %f\n",depth, heave_cmd_total);
//     if (depth>10.0||depth<-10.0)
//     {
//         rt_kprintf("|heave_cmd_total = xxx\n");return;
//     }
//     else
//     {
//         // rt_kprintf("|heave_cmd_total = yyy\n");
//     }
//
//
//     /* --- 4)姿态pid  --- */
//     static float pitch_trim = 0.0f;  // 单位：rpm 或等效控制量
//
//     float pitch_corr = pid_attitude_calculate(&pid_pitch,pitch_target,pitch,pitch_rate,dt);
//     float roll_corr = pid_attitude_calculate(&pid_roll,roll_target,roll,roll_rate,dt);
//
//     // if (fabsf(pitch_rate) < 0.5f &&
//     // fabsf(depth_err) < 0.1f)
//     // {
//     //     pitch_trim += 0.3f * pitch * dt;   // 系数可再调
//     //     pitch_trim = constrain_f32(pitch_trim, -200.0f, 200.0f);
//     // }
//     /* --- 5) 生成目标转速 --- */
//
//     target_rpm[0] = HOVER_RPM[0] - (int16_t)(collective_heave)- (int16_t)pitch_corr - (int16_t)roll_corr;
//     target_rpm[1] = HOVER_RPM[1] - (int16_t)(collective_heave)- (int16_t)pitch_corr + (int16_t)roll_corr ;
//     target_rpm[2] = HOVER_RPM[2] - (int16_t)(collective_heave)+ (int16_t)pitch_corr - (int16_t)roll_corr ;
//     target_rpm[3] = HOVER_RPM[3] - (int16_t)(collective_heave)+ (int16_t)pitch_corr + (int16_t)roll_corr ;
//     static volatile uint8_t i = 0;
//     for (i = 0; i < 4; i++)
//     {
//         target_rpm[i] = constrain_f(target_rpm[i], RPM_MIN, RPM_MAX);
//         // prev_target_rpm[i] = target_rpm[i];
//     }
//
//     /* --- 6) 写入输出 --- */
//     for (i = 0; i < 4; i++)
//     {
//         // if (target_rpm[i] != 0 && fabsf(target_rpm[i]) < MIN_RUN_RPM)
//         // {
//         //    target_rpm[i] = (target_rpm[i] > 0) ? MIN_RUN_RPM : -MIN_RUN_RPM;
//         // }
//         Controller_Y.Control_Out.actuator_rmp[i] = target_rpm[i];
//     }
//
//     Controller_Y.Control_Out.actuator_rmp[4] = 0;
//     Controller_Y.Control_Out.actuator_rmp[5] = 0;
//     Controller_Y.Control_Out.actuator_rmp[6] = 0;
//     Controller_Y.Control_Out.actuator_rmp[7] = 0;
// //     rt_kprintf(
// //   "[ATT] pitch=%.3f deg | pitch_trim=%.3f | pitch_corr=%.1f | "
// //   "rpm_f=%d rpm_r=%d | depth=%.2f\n",
// //   pitch,
// //   pitch_trim,
// //   pitch_corr,
// //   target_rpm[0],   // 前
// //   target_rpm[2],   // 后
// //   depth
// // );
//     static uint8_t log_cnt = 0;
//     log_cnt++;
//
//     if (log_cnt >= LOG_DIV)
//     {
//         log_cnt = 0;
//
//                 rt_kprintf(
//             "[DEP] z=%.2f err=%.2f rate=%.2f | "
//             "PI=%.1f D=%.1f | "
//             "rpm=%d\n",
//             depth,
//             target_depth - depth,
//             depth_rate_f,
//             u_pi,
//             u_d,
//             target_rpm[0]
// );
//
//     }
//
//
// }
// void Controller_step(void)
// {
//     if (!motor_enable_flag) return;
//     if (initialized<700)
//     {
//         // initialized++;
//         return;
//     }
//     /* --- 1) 计算 dt --- */
//     static uint32_t last_time_ms = 0;
//
//     uint32_t now_ms = systime_now_ms();
//     float dt;
//
//     if (last_time_ms == 0)
//     {
//         last_time_ms = now_ms;
//         return;
//     }
//
//     dt = (now_ms - last_time_ms) * 0.001f;
//     last_time_ms = now_ms;
//
//     /* --- 2) 读取传感器 --- */
//     static volatile float depth = 0.0f;
//     depth = Controller_U.INS_Out.h_R;
//     float pitch = Controller_U.INS_Out.theta; // rad
//     float roll  = Controller_U.INS_Out.phi;   // rad
//     float pitch_rate = Controller_U.INS_Out.q;   // rad/s
//     float roll_rate  = Controller_U.INS_Out.p;   // deg/s
//
//
//     /* --- 3) 深度环 PID --- */
//     static volatile float heave_delta_per_motor = 0.0f;
//     float depth_err = target_depth - depth;
//     static float heave_hold = 0.0f;
//     if (fabsf(depth_err) < 0.03f)   // 3cm 内
//     {
//         heave_hold *= 0.997f;
//         heave_cmd_total = heave_hold;
//     }
//     else
//     {
//         heave_cmd_total = pid_inc_calculate(&pid_depth, target_depth, depth);
//         heave_cmd_total *= 0.995f;  // 每周期轻微衰减
//         heave_hold = heave_cmd_total;
//     }
//
//     // rt_kprintf("|deep=%f;heave_cmd_total = %f\n",depth, heave_cmd_total);
//     if (depth>10.0||depth<-10.0)
//     {
//         rt_kprintf("|heave_cmd_total = xxx\n");return;
//     }
//     else
//     {
//         // rt_kprintf("|heave_cmd_total = yyy\n");
//     }
//     heave_delta_per_motor = heave_cmd_total / 4.0f;
//     heave_d = heave_delta_per_motor;
//
//     /* --- 4)姿态pid  --- */
//     static float pitch_trim = 0.0f;  // 单位：rpm 或等效控制量
//
//     float pitch_corr = pid_attitude_calculate(&pid_pitch,pitch_target,pitch,pitch_rate,dt);
//     float roll_corr = pid_attitude_calculate(&pid_roll,roll_target,roll,roll_rate,dt);
//
//     if (fabsf(pitch_rate) < 0.5f &&
//     fabsf(depth_err) < 0.1f)
//     {
//         pitch_trim += 0.3f * pitch * dt;   // 系数可再调
//         pitch_trim = constrain_f32(pitch_trim, -200.0f, 200.0f);
//     }
//     /* --- 5) 生成目标转速 --- */
//
//     target_rpm[0] = HOVER_RPM[0] - (int16_t)(heave_d)- (int16_t)pitch_corr - (int16_t)roll_corr+ (int16_t)pitch_trim ;
//     target_rpm[1] = HOVER_RPM[1] - (int16_t)(heave_d)- (int16_t)pitch_corr + (int16_t)roll_corr+ (int16_t)pitch_trim ;
//     target_rpm[2] = HOVER_RPM[2] - (int16_t)(heave_d)+ (int16_t)pitch_corr - (int16_t)roll_corr- (int16_t)pitch_trim ;
//     target_rpm[3] = HOVER_RPM[3] - (int16_t)(heave_d)+ (int16_t)pitch_corr + (int16_t)roll_corr- (int16_t)pitch_trim ;
//     static volatile uint8_t i = 0;
//     for (i = 0; i < 4; i++)
//     {
//         target_rpm[i] = constrain_f(target_rpm[i], RPM_MIN, RPM_MAX);
//         // prev_target_rpm[i] = target_rpm[i];
//     }
//
//     /* --- 6) 写入输出 --- */
//     for (i = 0; i < 4; i++)
//     {
//         // if (target_rpm[i] != 0 && fabsf(target_rpm[i]) < MIN_RUN_RPM)
//         // {
//         //    target_rpm[i] = (target_rpm[i] > 0) ? MIN_RUN_RPM : -MIN_RUN_RPM;
//         // }
//         Controller_Y.Control_Out.actuator_rmp[i] = target_rpm[i];
//     }
//
//     Controller_Y.Control_Out.actuator_rmp[4] = 0;
//     Controller_Y.Control_Out.actuator_rmp[5] = 0;
//     Controller_Y.Control_Out.actuator_rmp[6] = 0;
//     Controller_Y.Control_Out.actuator_rmp[7] = 0;
//     rt_kprintf(
//   "[ATT] pitch=%.3f deg | pitch_trim=%.3f | pitch_corr=%.1f | "
//   "rpm_f=%d rpm_r=%d | depth=%.2f\n",
//   pitch,
//   pitch_trim,
//   pitch_corr,
//   target_rpm[0],   // 前
//   target_rpm[2],   // 后
//   depth
// );
//
// }


// typedef struct
// {
//     /* 平移控制量 */
//     float surge;     // 前进
//     float sway;      // 横移
//     float heave;     // 深度
//
//     /* 姿态控制量 */
//     float roll;      // 横滚
//     float pitch;     // 俯仰
//     float yaw;       // 航向
//
// } motion_cmd_t;
// static void mixer_matrix(
//         const motion_cmd_t *cmd,
//         float mix[8])
// {
//     float motion[6] =
//     {
//         cmd->surge,
//         cmd->sway,
//         cmd->heave,
//
//         cmd->roll,
//         cmd->pitch,
//         cmd->yaw
//     };
//
//     static float BT[8][6];
//     static int initialized = 0;
//
//     if (!initialized)
//     {
//         mat8x6_transpose(B, BT);
//         initialized = 1;
//     }
//
//     /* 控制量混控映射 */
//     for (int i = 0; i < 8; i++)
//     {
//         mix[i] = 0.0f;
//
//         for (int j = 0; j < 6; j++)
//         {
//             mix[i] += BT[i][j] * motion[j];
//         }
//     }
// }
// static void mix_to_rpm(
//         const float mix[8],
//         int16_t rpm[8])
// {
//     /* 垂向推进器 */
//     for (int i = 0; i < 4; i++)
//     {
//         rpm[i] =
//             HOVER_RPM[i]
//             - (int16_t)(mix[i]);
//
//         rpm[i] =
//             constrain_f(rpm[i],
//                         RPM_MIN,
//                         RPM_MAX);
//     }
//
//     /* 45°推进器 */
//     for (int i = 4; i < 8; i++)
//     {
//         if (mix[i] > 0)
//         {
//             rpm[i] = 1400 + (int16_t)mix[i];
//         }
//         else if (mix[i] < 0)
//         {
//             rpm[i] = -1400 + (int16_t)mix[i];
//         }
//         else
//         {
//             rpm[i] = 0;
//         }
//
//         rpm[i] =
//             constrain_f(rpm[i],
//                         RPM_MIN,
//                         RPM_MAX);
//     }
// }