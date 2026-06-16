//
// Created by PC on 2025/10/2.
//

#ifndef RTTHREAD_MAVLINK_TCP_H
#define RTTHREAD_MAVLINK_TCP_H

#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <string.h>
#include "sys/select.h"
#include "mavlink.h"
#define MAVLINK_SYSTEM_ID MAVLINK_ID
#define TCP_SERVER_IP     MAVLINK_HOST
#define TCP_SERVER_PORT   MAVLINK_PORT
#define RECV_BUF_SIZE     2048
#define SEND_BUF_SIZE     2048

/* 初始化 MAVLink TCP 客户端线程 */
int mavlink_tcp_init(void);

/* 发送 MAVLink 消息 */
int mavlink_tcp_send(mavlink_message_t *msg);

/* 设置 TCP 接收回调 */
void mavlink_tcp_set_recv_callback(void (*cb)(const char *data, int len));

#endif //RTTHREAD_MAVLINK_TCP_H