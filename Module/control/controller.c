//
// Created by PC on 2025/10/15.
//
//
// Created by PC on 2025/10/15.
//
#include "controller.h"

#include <stdio.h>
// #include "dronecan_esc.h"
extern rt_device_t motor_dev;
extern int pitch_ctrl_enable;
extern uint8_T vx_flag;

#define YAW_RPM_MIN  1400

#define COS45 0.70710678f
#define LZ    0.32f   // 前后 45° 推进器到质心距离（Yaw）
#define LY 0.32f   // 前后推进器到质心的距离（你量一个，单位 m）
#define LX 0.13f   // 左右推进器到质心的距离

#define LOG_DIV 10   // 20ms * 10 = 200ms

ExtU_Controller_T Controller_U;
ExtY_Controller_T Controller_Y;

// =================== PID 控制器 ===================
/* ---------- 深度环 PID ---------- */
pid_inc_t pid_depth;
pid_inc_t pid_position_y;

/* ---------- 前后速度环 PID ---------- */
pid_inc_t pid_vx;
pid_ctrl_t pid_px;
pid_ctrl_t pid_vx_p;
pid_ctrl_t pid_vy_p;


/* ---------- 左右速度环 PID ---------- */
pid_inc_t pid_vy;
pid_ctrl_t pid_pitch;
pid_ctrl_t pid_roll;
pid_ctrl_t pid_y_center;

pid_ctrl_t pid_yaw_angle;   // 外环：角度 → 角速度
pid_ctrl_t pid_yaw_rate;    // 内环：角速度 → 力矩
static pid_ctrl_t pid_pitch_angle;
static pid_ctrl_t pid_pitch_rate;

static pid_ctrl_t pid_roll_angle;
static pid_ctrl_t pid_roll_rate;



static float target_depth = 0.9f;
static float pitch_target = 0.0f;
static float roll_target  = 0.0f;
static float yaw_target = -120.0f;  // 目标航向（度）
float target_vx = 0.0f;//X轴速度
static float target_px = 1.0f;
static float target_vy = 0.1f;
static float target_py = 1.0f;


float heave_d = 0.0f;
static const int16_t RPM_MIN = -4000;
static const int16_t RPM_MAX =  4000;
//防止浮力过大，ROV 猛地上冲、冲出水面；
static const int16_t HOVER_MAX[4] = {
    -1330,  // 前左
    -1350,  // 前右
    -1300,  // 后左
    -1300   // 后右
};
static const int16_t HOVER_RPM[4] = {
    -1600,  // 前左
    -1600,  // 前右
    -1600,  // 后左
    -1600   // 后右
};
static const int16_t RPM_Straight[4] = {
    1950,
    1900,
    1900,
    1900
    // -1600,-1600,+1600,+1600
};
// -2200,  // 前左
// -2200,  // 前右
// -1850,  // 后左
// -1900
typedef enum {
    MOTOR_FR = 0,
    MOTOR_FL = 1,
    MOTOR_RR = 2,
    MOTOR_RL = 3,
} motor_id_t;
int16_t target_rpm[8];
float heave_cmd_total = 0.0f;

/**********矩阵加入****************************/
#define N_THRUSTERS 8
#define N_DOF 6

static const float B[6][8] =
{
    /* Fx */ { 0, 0, 0, 0,  COS45,  COS45, COS45, COS45 },
    /* Fy */ { 0, 0, 0, 0, COS45,  -COS45,  -COS45, COS45 },
    /* Fz */ { 1, 1, 1, 1,  0,      0,      0,      0      },

    /* Mx (roll, about X)  */ { -LX, +LX, -LX, +LX,  0, 0, 0, 0 },
    /* My (pitch, about Y) */ { LY, LY, -LY, -LY,  0, 0, 0, 0 },
    /* Mz (yaw)            */ {  0,   0,   0,   0, LZ, -LZ, LZ, -LZ }
};

static void mat6x8_mul_vec8(
        const float A[6][8],
        const float x[8],
        float y[6])
{
    for (int i = 0; i < 6; i++)
    {
        y[i] = 0.0f;
        for (int j = 0; j < 8; j++)
            y[i] += A[i][j] * x[j];
    }
}

static void mat8x6_transpose(
        const float B[6][8],
        float BT[8][6])
{
    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 8; j++)
            BT[j][i] = B[i][j];
}



static inline int16_t constrain_f(int16_t v, int16_t lo, int16_t hi) {
    return (v < lo) ? lo : ( (v > hi) ? hi : v );
}
static inline float constrain_f32(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}
static inline float deadband(float v, float db) {
    return (fabsf(v) < db) ? 0.0f : v;
}

static inline float yaw_error_deg(float target, float current)
{
    float err = target - current;

    if (err > 180.0f)  err -= 360.0f;
    if (err < -180.0f) err += 360.0f;

    return err;
}



uint8_t yaw_flag = 0;
uint8_t destination_flag = 0;




/* vz PID */
float vz_kp = 9.0f;
float vz_ki = 0.05f;
float vz_kd = 0.0f;

/* vx PID */
float vx_kp = 13.0f;
float vx_ki = 0.50f;
float vx_kd = 2.0f;

/* vx_p PID */
float vx_p_kp = 80.0f;
float vx_p_ki = 0.00f;
float vx_p_kd = 0.0f;
/* vx_p PID */
float vy_p_kp = 500.0f;
float vy_p_ki = 300.0f;
float vy_p_kd = 0.0f;
/* px PID */
float px_kp = 2.0f;
float px_ki = 0.00f;
float px_kd = 0.0f;

/* vy PID */
float vy_kp = 4000.0f;
float vy_ki = 0.05f;
float vy_kd = 0.0f;

float yaw_angle_kp = 1.0f;
float yaw_angle_ki = 0.0f;
float yaw_angle_kd = 0.2f;

float yaw_rate_kp = 90.0f;
float yaw_rate_ki = 0.0f;
float yaw_rate_kd = 0.0f;


float MASS=120.0f,kV=13.0f;







extern int motor_enable_flag ;   // 0 = 停止, 1 = 启动


// 初始化 PID（在系统启动时调用）
void pid_outer_init(void)
{
    /* 深度环 */
    pid_inc_init(&pid_depth, vz_kp, vz_ki, vz_kd, -600.0f, 600.0f);


    /* 前后速度环增量式 */
    // pid_inc_init(&pid_vx, vx_kp, vx_ki, vx_kd, -600.0f, 600.0f);
    /* 前后速度环位置式 */
    pid_attitude_init(&pid_vx_p, vx_p_kp, vx_p_ki, vx_p_kd, -600.0f, 600.0f);
    pid_attitude_init(&pid_vy_p, vy_p_kp, vy_p_ki, vy_p_kd, -600.0f, 600.0f);
    /* 前后位置环 */
    pid_attitude_init(&pid_px, px_kp, px_ki, px_kd, -600.0f, 600.0f);

    pid_attitude_init(&pid_y_center,vy_kp,vy_ki,vy_kd,-500.0f,500.0f);
    /* 左右速度环 */
    // pid_inc_init(&pid_position_y, vy_kp, vy_ki, vy_kd, -600.0f, 600.0f);
  // 姿态 PID
    pid_attitude_init(&pid_pitch, 5.0f, 1.0f, 0.0f, -300.0f, 300.0f);   // pitch PID
    pid_attitude_init(&pid_roll,  5.0f, 0.15f, 0.4f, -300.0f, 300.0f);   // roll PID
    // pid_attitude_init(&pid_yaw,  1.2f, 0.06f, 0.6f, -300.0f, 300.0f);   // yaw PID

    /* ---------- yaw 外环（角度） ---------- */
    pid_attitude_init(
        &pid_yaw_angle,
        yaw_angle_kp,    // kp_angle
        yaw_angle_ki,    // ki_angle（很小）
        yaw_angle_kd,    // kd_angle = 0 ❗
        -60.0f,  // 输出 = 目标角速度 (deg/s)
         60.0f
    );

    /* ---------- yaw 内环（角速度） ---------- */
    pid_attitude_init(
        &pid_yaw_rate,
        yaw_rate_kp,    // kp_rate
        yaw_rate_ki,   // ki_rate（可选）
        yaw_rate_kd,    // kd_rate = 0（水下通常不需要）
        -1200.0f, // 输出 = Mz
         1200.0f
    );


    /* ---------- pitch 外环（角度 → 角速度） ---------- */
    pid_attitude_init(
        &pid_pitch_angle,
        1.5f,     // kp_angle
        0.0f,    // ki_angle
        0.0f,     // kd = 0
        -2.0f,   // deg/s
         2.0f
    );

    /* ---------- pitch 内环（角速度 → My） ---------- */
    pid_attitude_init(
        &pid_pitch_rate,
        300.0f,
        0.05f,
        0.12f,
        -700.0f,
         700.0f
    );

    /* ---------- roll 外环 ---------- */
    pid_attitude_init(
        &pid_roll_angle,
        2.0f,
        0.03f,
        0.0f,
        -15.0f,
         15.0f
    );

    /* ---------- roll 内环 ---------- */
    pid_attitude_init(
        &pid_roll_rate,
        30.0f,
        0.0f,
        1.5f,
        -300.0f,
         300.0f
    );
}

extern int initialized ;

typedef struct
{
    float Fx;   // 前向力
    float Fy;   // 侧向力
    float Fz;   // 垂向力（深度）
    float Mx;   // Roll 力矩
    float My;   // Pitch 力矩
    float Mz;   // Yaw 力矩
} wrench_t;

static void allocator_matrix(
        const wrench_t *cmd,
        float thrust[8])
{
    float wrench[6] =
    {
        cmd->Fx,
        cmd->Fy,
        cmd->Fz,
        cmd->Mx,
        cmd->My,
        cmd->Mz
    };

    static float BT[8][6];
    static int initialized = 0;

    if (!initialized)
    {
        mat8x6_transpose(B, BT);
        initialized = 1;
    }

    /* 简化伪逆：T = Bᵀ * wrench */
    for (int i = 0; i < 8; i++)
    {
        thrust[i] = 0.0f;
        for (int j = 0; j < 6; j++)
            thrust[i] += BT[i][j] * wrench[j];
    }
    static uint8_t thrust_log_cnt = 0;
    thrust_log_cnt++;

    if (thrust_log_cnt >= 10)
    {
        thrust_log_cnt = 0;

        // rt_kprintf(
        //     "[THRUST Fy] t4=%.1f t5=%.1f t6=%.1f t7=%.1f\n",
        //     thrust[4], thrust[5], thrust[6], thrust[7]
        // );
    }
}
#define ESC_DEADZONE   1400
#define THRUST_DB      10.0f
#define THRUST_MAX     800.0f
#define K_THRUST 20000.0f

static int16_t thrust_to_esc(float T)
{
    if (fabsf(T) < THRUST_DB)
        return 0;

    float sign = (T > 0) ? 1.0f : -1.0f;

    /* 1️⃣ 力 → 速度（开方） */
    float v = sqrtf(fabsf(T) / K_THRUST);   // K_THRUST需要你调

    /* 2️⃣ 速度 → RPM（用你测的数据模型） */
    float rpm = v / 0.00028f + 1500.0f;

    return (int16_t)(sign * rpm);
}
static void thrust_to_rpm(
        const float thrust[8],
        int16_t rpm[8])
{
    for (int i = 0; i < 4; i++)
    {
        rpm[i] = HOVER_RPM[i] - (int16_t)(thrust[i]);
        // if (rpm[i]>ESC_DEADZONE)
        // {
        //     rpm[i]=ESC_DEADZONE+(rpm[i]+ESC_DEADZONE);
        // }
        rpm[i] = constrain_f(rpm[i],  RPM_MIN, RPM_MAX);
    }
    /* 45° 推进器 */
    for (int i = 4; i < 8; i++)
    {
        if (thrust[i] > 0)
        {
            rpm[i] = 1400 + (int16_t)thrust[i];
        }
        else if (thrust[i] < 0)
        {
            rpm[i] = -1400 + (int16_t)thrust[i];
        }
        else
        {
            rpm[i] = 0;
        }

        rpm[i] = constrain_f(rpm[i], RPM_MIN, RPM_MAX);
    }
}
float pitch_rate_target;
static float yaw_targeter;
float a=0,b=0,c=0,d=0,f=0,i=0,j=0;
extern float vx_test;
extern float px_test;
extern float vy_test;
extern float py_test;
extern float yaw_test;
static void controller_update(wrench_t *cmd, float dt)
{
    /* ---------- 深度控制 → Fz ---------- */

    static float last_depth = 0.0f;
    static float depth_rate_f = 0.0f;
    float depth = Controller_U.INS_Out.h_R;
    float raw_rate = (depth - last_depth) / dt;
    last_depth = depth;
    raw_rate = constrain_f32(raw_rate, -0.5f, 0.5f);
    depth_rate_f += 0.2f * (raw_rate - depth_rate_f);
    float u_pi = pid_inc_calculate(&pid_depth, target_depth, depth, dt);
    float Fz_cmd =u_pi * 80.0f;
    cmd->Fz = Fz_cmd;

    if (yaw_flag==1)
    {

        static float last_position_y = 0.0f;
        static float position_y_f = 0.0f;

        float position_y = Controller_U.INS_Out.ay;           // 当前左右速度
        float position_y_rate = (position_y - last_position_y) / dt;
        last_position_y = position_y;

        // 限制瞬时速度变化，防抖
        position_y_rate = constrain_f32(position_y_rate, -0.5f, 0.5f);
        position_y_f += 0.2f * (position_y - last_position_y);
        // rt_kprintf("%.2f\n",position_y_f);

        // PID 增量计算
        float u_pi_y = pid_inc_calculate(&pid_vy, 0.3f, position_y, dt);

        // 计算左右推力
        // cmd->Fy = u_pi_y * 50.0f;   // 根据你电机/推进器参数调节增益


        //         static float ey_f = 0.0f;
        //         float ey = Controller_U.INS_Out.ay;
        //         // 一阶低通
        //         ey_f += 0.2f * (ey - ey_f);
        //         if (fabsf(ey_f) < 0.02f)   // 2cm死区（根据你传感器调）
        //         {
        //             ey_f = 0.0f;
        //         }
        //         float Fy_cmd = pid_y_center_calculate(
        //                         &pid_y_center,
        //                         0.3f,   // 目标：居中
        //                         ey_f,
        //                         dt);
        //         cmd->Fy = 0.1f*Fy_cmd*20;
        //         static uint8_t fy_log_cnt = 0;
        //         fy_log_cnt++;
        //
        //         if (fy_log_cnt >= 10)   // 10*20ms = 200ms
        //         {
        //             fy_log_cnt = 0;
        //              rt_kprintf(
        //      "[Y] ey=%.3f  err=%.3f pid_out=%.3f out=%.3f\n",
        //      ey,
        //     pid_y_center.error,
        //     pid_y_center.output,
        //     cmd->Fy
        // );
        //         }
    }
    else{cmd->Fy = 0.0f;}
    cmd->Fy = 0.0f;

    // =========================
    // 位置环_X
    // =========================
if (vx_flag==2)
    {
        float error_px = target_px - px_test;

        float abs_err = fabsf(error_px);

        /* 平方根减速 */
        float v_limit = 0.25f * sqrtf(abs_err);

        /* 限幅 */
        v_limit = constrain_f32(v_limit, 0.02f, 0.20f);

        /* 方向 */
        target_vx = 0 ;// copysignf(v_limit, error_px);

        /* 到点停止 */
        if (abs_err < 0.02f)
            {
                target_vx = 0.0f;
            }

        // 限速
        target_vx = constrain_f32(target_vx, -0.20f, 0.20f);
        /* ---------- 前后速度控制 → Fx ---------- */
        static float last_vx = 0.0f;
        static float vx_f = 0.0f;
        static float pid_vx_integrator = 0.0f;

        // 测量滤波
        float vx_meas = vx_test;
        vx_f += 0.6f * (vx_meas - vx_f);  // 简化为一次轻滤波

        // ---------- 前馈加 PID ----------
        float error_vx = target_vx - vx_f;

        float rpm_ff =
        1400.0f
        + 3600.0f * fabsf(target_vx)
        + 2500.0f * target_vx * target_vx;

        // 2️⃣ PID
        float kp = vx_p_kp;
        float ki = vx_p_ki;

        // 积分
        pid_vx_integrator += ki * error_vx * dt;
        pid_vx_integrator =constrain_f32(pid_vx_integrator, -300.0f, 300.0f);

        // PID 输出
        float Fx_pid = kp * error_vx + pid_vx_integrator;

        // 总输出
        float rpm_cmd =  rpm_ff+Fx_pid;

        /* 方向 */
        if (target_vx < 0.0f)
        {
            rpm_cmd = -rpm_cmd;
        }

        /* 去掉死区偏置，再恢复矩阵总量 */
        if (rpm_cmd > 0.0f)
        {
            cmd->Fx = (rpm_cmd - 1450.0f)  / COS45;
        }
        else
        {
            cmd->Fx = (rpm_cmd + 1450.0f) / COS45;
        }
    }
    // 小速度死区
    if (vx_flag == 0 || fabsf(target_vx) < 0.02f||vx_flag==1) {
        // cmd->Fx = 0.0f;
    }


    if (vx_flag==1&&py_test>-0.5f)
    {
        cmd->Fx =80.0f;
        cmd->Fy = 500.0f;
    }
    else
    {
        cmd->Fy = 0.0f;
    }

    if (vx_flag==0)
    {
        cmd->Fx =0.0f;
        cmd->Fy = 0.0f;
    }


    if (vx_flag==2)
    {
        /* y轴pid */
        static float last_vy = 0.0f;
        static float vy_f = 0.0f;
        static float pid_vy_integrator = 0.0f;

        float vy_meas = vy_test;
        vy_f += 0.6f * (vy_meas - vy_f);

        float error_vy = target_vy - vy_f;


        // 2️⃣ PID
        float kp_vy = vy_kp;
        float ki_vy = vy_ki;

        // 积分
        pid_vy_integrator += ki_vy * error_vy * dt;
        pid_vy_integrator =constrain_f32(pid_vy_integrator, -300.0f, 300.0f);

        // PID 输出
        float Fy_pid = kp_vy * error_vy + pid_vy_integrator;
        rt_kprintf("fy = %.2f\r\n",Fy_pid);
        // 总输出
        float rpm_cmd_vy =   Fy_pid;
        if (target_vx < 0.0f)
        {
            rpm_cmd_vy = -rpm_cmd_vy;
        }

        /* 去掉死区偏置，再恢复矩阵总量 */
        if (rpm_cmd_vy > 0.0f)
        {
            cmd->Fy= rpm_cmd_vy;
            // cmd->Fy = (rpm_cmd_vy - 1450.0f)  / COS45;
        }
        else
        {
            cmd->Fy=  - rpm_cmd_vy;
            // cmd->Fy = (rpm_cmd_vy + 1450.0f) / COS45;
        }
    }

// 小速度死区



    /* 小速度停止 */
    // if (fabsf(target_vy) < 0.02f)
    // {
    // cmd->Fy = 0.0f;
    // }
    a=cmd->Fx;
    // b=error_px;
    // c=vx_f;
    // d=rpm_ff;
    // f=Fx_pid;
    // i=error_vx;
    // j=rpm_cmd;

    /* ---------- 姿态控制 ---------- */
    float pitch = Controller_U.INS_Out.theta;
    float roll  = Controller_U.INS_Out.phi;
    float yaw      = Controller_U.INS_Out.psi;

    float pitch_rate = Controller_U.INS_Out.q;
    float roll_rate  = Controller_U.INS_Out.p;
    float yaw_rate = Controller_U.INS_Out.r;

    /* ---------- pitch 双环 ---------- */
    float pitch_err = pitch_target - pitch;

    /* ---------- pitch 双环 ---------- */

         pitch_rate_target =pid_pitch_angle_calculate(
                &pid_pitch_angle,
                pitch_target,
                pitch,
                dt);
        // pitch_rate_target =-3.0f;   // 初始先设 0
        cmd->My =pid_pitch_rate_calculate(
            &pid_pitch_rate,
            pitch_rate_target,
            pitch_rate,
            dt);
    // cmd->My=0.0f;



    /* ---------- roll 双环 ---------- */
    float roll_rate_target =pid_roll_angle_calculate(
            &pid_roll_angle,
            roll_target,
            roll,
            dt);

    cmd->Mx =0.0f;
        // pid_roll_rate_calculate(
        //     &pid_roll_rate,
        //     roll_rate_target,
        //     roll_rate,
        //     dt);



    /* ---------- yaw 外环 ---------- */
    if (yaw_flag==1)
    {
        float yaw_err = yaw_error_deg(yaw_target,  yaw );

        /* 小角度死区 */
        if (fabsf(yaw_err) < 1.5f)
        {
            yaw_err = 0.0f;
        }

        float yaw_rate_target = pid_yaw_angle_calculate(
                                    &pid_yaw_angle,
                                    0.0f,
                                    yaw_err,
                                    dt);
        // float yaw_rate_target = 10.0f;

        yaw_rate_target = constrain_f32(yaw_rate_target, -15.0f, 15.0f);

         // yaw_rate_target;
        /* ---------- yaw 内环：角速度 → 力矩 ---------- */
        cmd->Mz =pid_yaw_rate_calculate(
                      &pid_yaw_rate,
                      yaw_rate_target,
                      yaw_rate,
                      dt);
        rt_kprintf("%.2f\n",yaw);
        // if ( yaw_err<2.0f|| yaw_err>-2.0f)
        //     cmd->Mz=0.0f;
        float yaw_rate_err =
    yaw_rate_target - yaw_rate;

        //         rt_kprintf(
        //  "[YAW] "
        //  "yaw_tgt=%.1f "
        //  "yaw=%.1f "
        //  "yaw_err=%.1f "
        //  "rate_tgt=%.2f "
        //  "rate=%.2f "
        //  "rate_err=%.2f "
        //  "Mz=%.2f\n",
        //
        //  yaw_target,
        // yaw ,
        //  yaw_err,
        //
        //  yaw_rate_target,
        //  yaw_rate,
        //  yaw_rate_err,
        //
        //  cmd->Mz
        //  );
    }
    else
    {
        cmd->Mz=0.0f;
    }


    /* ---------- 目前不用的通道 ---------- */
    // cmd->Fx = 0.0f;
    rt_kprintf("fy = %.2f,%.2f,%.2f\r\n",cmd->Mz,cmd->Fy,cmd->Fx);
}

void Controller_step(void)
{
    if (destination_flag==1 && Controller_U.INS_Out.ax<=-0.25f)
    {
        yaw_flag=0;
    }
    if (!motor_enable_flag) return;
    if (initialized < 600) return;
    if (Controller_U.INS_Out.ax>=9.0f)
    {
        destination_flag=1;
    }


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

    if (Controller_U.INS_Out.h_R>10.0||Controller_U.INS_Out.h_R<-10.0)
    {
        rt_kprintf("|heave_cmd_total = xxx\n");return;
    }
    else
    {
        // rt_kprintf("|heave_cmd_total = yyy\n");
    }
    /* ---------- 控制器 ---------- */
    wrench_t cmd = {0};
    controller_update(&cmd, dt);

    /* ---------- 分配 ---------- */
    float thrust[8];
    allocator_matrix(&cmd, thrust);

    /* ---------- 执行 ---------- */
    thrust_to_rpm(thrust, target_rpm);

    for (int i = 0; i < 8; i++)
        Controller_Y.Control_Out.actuator_rmp[i] = target_rpm[i];
    // rt_kprintf("rmp=%d\n",Controller_Y.Control_Out.actuator_rmp[0]);

    static uint8_t log_cnt = 0;
    log_cnt++;

    if (log_cnt >= LOG_DIV&&vx_flag==1)
    {
        log_cnt = 0;

        // float err_px = target_px - px_test;
        float err_vx = target_vx - vx_test;

        rt_kprintf(
        "[POS] tgt_p=%d,%d,%d,%d\n",target_rpm[4],target_rpm[5],target_rpm[6],target_rpm[7]
        );
    }


}

void fun(float out_rpm_delta[8], float dt)
{
    /* ---------- 读取IMU ---------- */
    float pitch = Controller_U.INS_Out.theta;
    float roll  = Controller_U.INS_Out.phi;

    float pitch_rate = Controller_U.INS_Out.q;
    float roll_rate  = Controller_U.INS_Out.p;

    /* ---------- 目标角 ---------- */
    const float pitch_target = 0.0f;
    const float roll_target  = 0.0f;

    /* ---------- PID 双环 ---------- */

    /* pitch */
    float pitch_rate_target =
        pid_pitch_angle_calculate(
            &pid_pitch_angle,
            pitch_target,
            pitch,
            dt);

    float My =
        pid_pitch_rate_calculate(
            &pid_pitch_rate,
            pitch_rate_target,
            pitch_rate,
            dt);

    /* roll */
    float roll_rate_target =
        pid_roll_angle_calculate(
            &pid_roll_angle,
            roll_target,
            roll,
            dt);

    float Mx =
        pid_roll_rate_calculate(
            &pid_roll_rate,
            roll_rate_target,
            roll_rate,
            dt);

    /* ---------- 构造 wrench ---------- */

    wrench_t cmd = {0};

    cmd.Fx = 0.0f;
    cmd.Fy = 0.0f;
    cmd.Fz = 0.0f;

    cmd.Mx = 0.0f;
    cmd.My = My;
    cmd.Mz = 0.0f;

    /* ---------- 推力分配 ---------- */

    float thrust[8];

    allocator_matrix(&cmd, thrust);

    /* ---------- thrust → rpm 增量 ---------- */

    for (int i = 0; i < 8; i++)
    {
        out_rpm_delta[i] = thrust[i];
    }
}




