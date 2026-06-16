//
// Created by PC on 2025/10/17.
//

#ifndef RTTHREAD_FMS_TYPES_H
#define RTTHREAD_FMS_TYPES_H

#include <rtthread.h>
#include <rtdevice.h>
#ifdef __cplusplus
extern "C" {
#endif
typedef struct {
    unsigned int timestamp;

    /* Stick value of yaw channel */
    float stick_yaw;

    /* Stick value of throttle channel */
    float stick_throttle;

    /* Stick value of roll chanel */
    float stick_roll;

    /* Stick value of pitch channel */
    float stick_pitch;

    float stick_forward;
    float stick_right;
    float stick_up;

    unsigned int mode;

    /* Operation channel 1 */
    unsigned int cmd_1;

    /* Operation channel 2 */
   unsigned int cmd_2;
} Pilot_Cmd_Bus;

typedef struct {
  /* fms output timestamp */
  unsigned int timestamp;

  /* roll rate command in body frame */
  float p_cmd;

  /* pitch rate command in body frame */
  float q_cmd;

  /* yaw rate command in body frame */
  float r_cmd;

  /* roll command in body frame */
  float phi_cmd;

  /* pitch command in body frame */
  float theta_cmd;

  /* yaw rate command in body frame */
  float psi_rate_cmd;

  /* velocity x command in control frame */
  float u_cmd;

  /* velocity y command in control frame */
  float v_cmd;

  /* velocity z command in control frame */
  float w_cmd;

  /* acceleration x command in control frame */
  float ax_cmd;

  /* acceleration y command in control frame */
  float ay_cmd;

  /* acceleration z command in control frame */
  float az_cmd;

  /* actuator command */
  short actuator_cmd[16];

  /* throttle command */
  short throttle_cmd;

  short cmd_mask;

  /* enum VehicleStatus

     vehicle status:
     0: None
     1: Disarm
     2: Standby
     3: Arm */
  signed char status;


  signed char state;

  signed char ctrl_mode;

  signed char mode;

  /* reset the controller */
  signed char reset;

  /* consumed waypoints */
  signed char wp_consume;

  /* current waypoint */
  signed char wp_current;

  /* enum of PilotMode */
  signed char reserved;

  /* home position [x y h yaw], unit [m m m rad] */
  float home[4];
} FMS_Out_Bus;

typedef struct
{
   uint32_t timestamp;

   float position_x;
   float position_y;
   float position_z;

   float velocity_x;
   float velocity_y;
   float velocity_z;

   float roll_rate;
   float pitch_rate;
   float yaw_rate;

   uint8_t frame_id;
   uint8_t child_frame_id;

} DVL_Odometry_Bus;

typedef enum
{
   CTRL_MODE_UNKNOWN = 0,
   CTRL_MODE_POSITION,
   CTRL_MODE_VELOCITY,
   CTRL_MODE_ACCEL
} ctrl_mode_e;

typedef struct
{
   uint32_t timestamp;

   /* 坐标系 */
   uint8_t frame;

   /* 原始 type_mask（保留） */
   uint16_t type_mask;

   /* 当前控制模式 */
   ctrl_mode_e mode;

   /* ---------- 位置 ---------- */
   float x;
   float y;
   float z;

   /* ---------- 速度 ---------- */
   float vx;
   float vy;
   float vz;

   /* ---------- 加速度 ---------- */
   float ax;
   float ay;
   float az;

   /* ---------- 航向 ---------- */
   uint8_t yaw_valid;
   float   yaw;

   uint8_t yaw_rate_valid;
   float   yaw_rate;

} Auto_Ctrl_Target;
#ifdef __cplusplus
    extern "C" {
#endif

#endif //RTTHREAD_FMS_TYPES_H