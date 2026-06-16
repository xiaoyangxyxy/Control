//
// Created by PC on 2025/10/15.
// 运动控制终端命令 - 头文件
//

#ifndef __CONTROL_CMD_H__
#define __CONTROL_CMD_H__

#include <rtthread.h>

#ifdef __cplusplus
extern "C" {
#endif

/* yaw 控制开关（供 controller.c / actuator_cmd.c extern） */
extern uint8_t yaw_flag;
void set_pid(int argc, char **argv);
void show_pid(void);
void yaw_ctrl(int argc, char **argv);
#ifdef __cplusplus
}
#endif

#endif /* __CONTROL_CMD_H__ */
