#include <rtthread.h>
#include "mavlink_tcp.h"
#include "fms_types.h"
#include "systime.h"
#include "uMCN.h"



MCN_DEFINE(pilot_cmd, sizeof(Pilot_Cmd_Bus));        /* FMS pilot command topic */
MCN_DEFINE(dvl_odometry, sizeof(DVL_Odometry_Bus));   /* DVL odometry topic */
MCN_DEFINE(auto_ctrl_target, sizeof(Auto_Ctrl_Target));

extern int motor_enable_flag;


/* ---------------- 全局变量 ---------------- */
static int tcp_sock = -1;
static rt_thread_t tcp_thread = RT_NULL;
static void (*recv_callback)(const char *data, int len) = RT_NULL;

/* 发送缓冲 */
static char send_buf[SEND_BUF_SIZE];
static int send_len = 0;

/* MAVLink TCP 发送互斥锁 */
static struct rt_mutex mav_send_mutex;
static rt_bool_t mav_send_mutex_init = RT_FALSE;

/* MAVLink 解析状态 */
static mavlink_status_t mav_status;
static mavlink_message_t mav_msg;


/* 用于记录 pilot_cmd 最近一次发布的时间戳 */
static uint32_t pilot_cmd_last_pub_time = 0;

uint8_t FMS_Mode=2;

/* 在 mcn_publish 调用后更新 */
static void pilot_cmd_on_publish(void)
{
    pilot_cmd_last_pub_time = systime_now_ms();
}

/* 模拟 FMT-Firmware 的 pilot_cmd_get_last_pub_timestamp() */
uint32_t pilot_cmd_get_last_pub_timestamp(void)
{
    return pilot_cmd_last_pub_time;
}

/* 用于记录 DVL odometry 最近一次发布的时间戳 */
static uint32_t dvl_odometry_last_pub_time = 0;

/* 在 mcn_publish 调用后更新 */
static void dvl_odometry_on_publish(void)
{
    dvl_odometry_last_pub_time = systime_now_ms();
}

/* 获取 DVL odometry 最近一次发布时间 */
uint32_t dvl_odometry_get_last_pub_timestamp(void)
{
    return dvl_odometry_last_pub_time;
}

/* ---------------- TCP/互斥工具 ---------------- */
static void set_nonblock(int sock)
{
    int flags = fcntl(sock, F_GETFL, 0);
    if (flags < 0) flags = 0;
    fcntl(sock, F_SETFL, flags | O_NONBLOCK);
}

int mavlink_tcp_send_init(void)
{
    return rt_mutex_init(&mav_send_mutex, "mav_send", RT_IPC_FLAG_PRIO);
}

int mavlink_tcp_send(mavlink_message_t *msg)
{
    if (!msg || tcp_sock < 0)
    {
        rt_kprintf("[MAVLink] socket not connected or msg is NULL\n");
        return -1;
    }

    uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
    int len = mavlink_msg_to_send_buffer(buffer, msg);
    int total_sent = 0;

    rt_mutex_take(&mav_send_mutex, RT_WAITING_FOREVER);

    while (total_sent < len)
    {
        int n = send(tcp_sock, buffer + total_sent, len - total_sent, 0);
        if (n > 0)
        {
            total_sent += n;
        }
        else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
        {
            rt_thread_mdelay(1);
            continue;
        }
        else
        {
            rt_kprintf("[MAVLink] send failed: %d\n", errno);
            total_sent = -1;
            break;
        }
    }

    rt_mutex_release(&mav_send_mutex);
    return total_sent;
}

static void tcp_client_set_recv_callback(void (*cb)(const char *data, int len))
{
    recv_callback = cb;
}
float vx_test=0;
float px_test=0;
float vy_test=0;
float py_test=0;
float yaw_test=0;

/* ---------------- MAVLink 回调解析 ---------------- */
static void mavlink_recv_callback(const char *data, int len)
{



    for (int i = 0; i < len; i++)
    {
        uint8_t c = (uint8_t)data[i];
        if (mavlink_parse_char(MAVLINK_COMM_0, c, &mav_msg, &mav_status))
        {
            // rt_kprintf("[MAV] msgid=%d\n", mav_msg.msgid);

            switch (mav_msg.msgid)
            {
                case MAVLINK_MSG_ID_HEARTBEAT:
                {
                    mavlink_heartbeat_t hb;
                    mavlink_msg_heartbeat_decode(&mav_msg, &hb);
                    rt_kprintf("HEARTBEAT: type=%d, autopilot=%d, mode=%d, state=%d\n",
                               hb.type, hb.autopilot, hb.base_mode, hb.system_status);
                    break;
                }
                case MAVLINK_MSG_ID_ATTITUDE:
                {
                    mavlink_attitude_t att;
                    mavlink_msg_attitude_decode(&mav_msg, &att);
                    rt_kprintf("ATTITUDE: roll=%.2f pitch=%.2f yaw=%.2f\n",
                               att.roll, att.pitch, att.yaw);
                    break;
                }
            case MAVLINK_MSG_ID_COMMAND_LONG:
                    {
                        mavlink_command_long_t cmd_long;

                        mavlink_msg_command_long_decode(&mav_msg, &cmd_long);
                        rt_kprintf("COMMAND_LONG cmd: %d   %f\n", cmd_long.command,cmd_long.param1);
                        switch(cmd_long.command)
                        {
                            /* ---------- ARM / DISARM ---------- */
                        case MAV_CMD_COMPONENT_ARM_DISARM://400;
                            {
                                Pilot_Cmd_Bus pilot_cmd = {0};

                                pilot_cmd.timestamp = systime_now_ms();

                                if (cmd_long.param1 == 1.0f)
                                {
                                    /* ARM */
                                   motor_enable_flag = 1;
                                    rt_kprintf("recv target qidong\n");
                                }
                                else
                                {
                                    /* DISARM */
                                    motor_enable_flag = 0;
                                    rt_kprintf("recv target guangbi\n");
                                }
                                break;
                            }
                        case MAV_CMD_DO_SET_MODE://176;
                            {
                                Pilot_Cmd_Bus pilot_cmd = {0};
                                pilot_cmd.timestamp = systime_now_ms();

                                if (cmd_long.param1 == 1.0f)
                                {
                                    FMS_Mode = 1;
                                    rt_kprintf("recv target shoudong2\n");
                                }
                                else if (cmd_long.param1 == 2.0f)
                                {
                                    FMS_Mode = 2;
                                    rt_kprintf("recv target zidong2\n");
                                }

                                mcn_publish(MCN_HUB(pilot_cmd), &pilot_cmd);
                                pilot_cmd_on_publish();

                                break;
                            }

                        }

                        break;
                    }
                case MAVLINK_MSG_ID_MANUAL_CONTROL: {
                        mavlink_manual_control_t manual_control;

                        uint32_t rc_last_pub_timestamp = pilot_cmd_get_last_pub_timestamp();
                        uint32_t time_now = systime_now_ms();

                        mavlink_msg_manual_control_decode(&mav_msg, &manual_control);

                        if ( (time_now - rc_last_pub_timestamp) >= 10)
                            {

                            Pilot_Cmd_Bus pilot_cmd = { 0 };
                            pilot_cmd.timestamp = time_now;

                            // 手柄前后推（x）控制前进后退，左正右负（你可根据实际调整正负）
                            pilot_cmd.stick_forward = (float)manual_control.x / 1000.0f;

                            // 手柄左右摇（r）控制转向（yaw）
                            pilot_cmd.stick_right = (float)manual_control.y / 1000.0f;
                            // 其他不用的置 0
                            pilot_cmd.stick_up = (float)manual_control.z / 1000.0f;
                            pilot_cmd.stick_yaw = (float)manual_control.r/1000.0f;
                            pilot_cmd.mode = manual_control.buttons;
                           //  rt_kprintf("MANUAL x:%d y:%d z:%d r:%d \n",
                           // manual_control.x,
                           // manual_control.y,
                           // manual_control.z,
                           // manual_control.r);

                            /* publish virtual joystick data */
                            // 发布到 MCN
                            mcn_publish(MCN_HUB(pilot_cmd), &pilot_cmd);
                            pilot_cmd_on_publish();   // 更新最后一次发布时间
                        }
                        break;
              }
                case MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED:
                 {
                    mavlink_set_position_target_local_ned_t target;
                    mavlink_msg_set_position_target_local_ned_decode(&mav_msg, &target);
                    // 转换为下位机控制指令结构体（例如位置 / 速度控制模式）
                    Auto_Ctrl_Target ctrl_target = {0};

                    ctrl_target.timestamp = systime_now_ms();
                    ctrl_target.frame     = target.coordinate_frame;
                    ctrl_target.type_mask = target.type_mask;

                    // 根据 type_mask 判断使用位置、速度还是加速度控制
                    // if (!(target.type_mask & 0x07)) {
                    //     // 位置控制（x,y,z 有效）
                        ctrl_target.mode = CTRL_MODE_POSITION;
                        ctrl_target.x = target.x;
                        ctrl_target.y = target.y;
                        ctrl_target.z = target.z;
                        rt_kprintf("target pos x: %.3f y: %.3f z: %.3f\n",
           ctrl_target.x,
           ctrl_target.y,
           ctrl_target.z);
                    // }
                    // else if (!(target.type_mask & 0x38)) {
                    //     // 速度控制（vx,vy,vz 有效）
                    //     ctrl_target.mode = CTRL_MODE_VELOCITY;
                    //     ctrl_target.vx = target.vx;
                    //     ctrl_target.vy = target.vy;
                    //     ctrl_target.vz = target.vz;
                    // }
                    // else if (!(target.type_mask & 0x1C0)) {
                    //     // 加速度控制（afx,afy,afz 有效）
                    //     ctrl_target.mode = CTRL_MODE_ACCEL;
                    //     ctrl_target.ax = target.afx;
                    //     ctrl_target.ay = target.afy;
                    //     ctrl_target.az = target.afz;
                    // } else {
                    //     // 未知控制类型
                    //     ctrl_target.mode = CTRL_MODE_UNKNOWN;
                    // }
                    //
                    // // 航向控制
                    // if (!(target.type_mask & (1 << 10))) {
                    //     ctrl_target.yaw_valid = 1;
                    //     ctrl_target.yaw = target.yaw;
                    // } else if (!(target.type_mask & (1 << 11))) {
                    //     ctrl_target.yaw_rate_valid = 1;
                    //     ctrl_target.yaw_rate = target.yaw_rate;
                    // }

                    // 发布控制目标（例如自动控制任务订阅）
                    mcn_publish(MCN_HUB(auto_ctrl_target), &ctrl_target);

                    break;
                }
            case MAVLINK_MSG_ID_ODOMETRY:
                    {
                        mavlink_odometry_t odom;

                        uint32_t dvl_last_pub_timestamp = dvl_odometry_get_last_pub_timestamp();
                        uint32_t time_now = systime_now_ms();

                        mavlink_msg_odometry_decode(&mav_msg, &odom);

                        /* 控制发布频率，例如 100Hz */
                        if ((time_now - dvl_last_pub_timestamp) >= 10)
                        {
                            DVL_Odometry_Bus dvl_odometry = {0};

                            dvl_odometry.timestamp = time_now;

                            /* position */
                            dvl_odometry.position_x = odom.x;
                            dvl_odometry.position_y = odom.y;
                            dvl_odometry.position_z = odom.z;
                            px_test= odom.x;
                            py_test= odom.y;

                            /* velocity (DVL核心数据) */
                            dvl_odometry.velocity_x = odom.vx;
                            dvl_odometry.velocity_y = odom.vy;
                            dvl_odometry.velocity_z = odom.vz;

                            vx_test=odom.vx;
                            vy_test=odom.vy;

                            /* angular velocity */
                            dvl_odometry.roll_rate  = odom.rollspeed;
                            dvl_odometry.pitch_rate = odom.pitchspeed;
                            dvl_odometry.yaw_rate   = odom.yawspeed;
                            yaw_test= odom.yawspeed;

                            /* frame info */
                            dvl_odometry.frame_id       = odom.frame_id;
                            dvl_odometry.child_frame_id = odom.child_frame_id;

                            /* publish to MCN */
                            mcn_publish(MCN_HUB(dvl_odometry), &dvl_odometry);

                            dvl_odometry_on_publish();

                            /* 调试输出（可选） */
                            // rt_kprintf("DVL pub Sx=%.3f Sy=%.3f Sz=%.3f\n",
                            //           dvl_odometry.yaw_rate,
                            //            dvl_odometry.position_y,
                            //            dvl_odometry.position_z);
                        }

                        break;
                    }
                default:
                    rt_kprintf("Other msgid=%d\n", mav_msg.msgid);
                    break;
            }
        }
    }
}

/* ---------------- TCP 客户端线程 ---------------- */
static void mavlink_thread(void *param)
{
    struct sockaddr_in server_addr;
    char recv_buf[RECV_BUF_SIZE];
    int connected = 0;

    tcp_client_set_recv_callback(mavlink_recv_callback);
    mavlink_tcp_send_init();

    while (1)
    {
        /* ---- 创建 socket 并连接 ---- */
        if (tcp_sock < 0)
        {
            connected = 0;

            tcp_sock = socket(AF_INET, SOCK_STREAM, 0);
            if (tcp_sock < 0)
            {
                rt_thread_mdelay(1000);
                continue;
            }
            set_nonblock(tcp_sock);

            memset(&server_addr, 0, sizeof(server_addr));
            server_addr.sin_family = AF_INET;
            server_addr.sin_port = htons(TCP_SERVER_PORT);
            server_addr.sin_addr.s_addr = inet_addr(TCP_SERVER_IP);

            int res = connect(tcp_sock, (struct sockaddr *)&server_addr, sizeof(server_addr));
            if (res == 0)
            {
                connected = 1;
                rt_kprintf("[TCP] connected immediately\n");
            }
            else if (res < 0 && errno == EINPROGRESS)
            {
                // rt_kprintf("[TCP] connecting in progress...\n");
            }
            else
            {
                closesocket(tcp_sock);
                tcp_sock = -1;
                rt_thread_mdelay(2000);
                continue;
            }
        }

        /* ---- 检查非阻塞连接完成 ---- */
        if (!connected)
        {
            fd_set wfds;
            struct timeval tv = {0, 100 * 1000}; // 100ms
            FD_ZERO(&wfds);
            FD_SET(tcp_sock, &wfds);

            int sel = select(tcp_sock + 1, NULL, &wfds, NULL, &tv);
            if (sel > 0 && FD_ISSET(tcp_sock, &wfds))
            {
                int err = 0;
                socklen_t len = sizeof(err);
                if (getsockopt(tcp_sock, SOL_SOCKET, SO_ERROR, &err, &len) == 0 && err == 0)
                {
                    connected = 1;
                    rt_kprintf("[TCP] connect success\n");
                }
                else
                {
                    // rt_kprintf("[TCP] connect failed: %d\n", err);
                    closesocket(tcp_sock);
                    tcp_sock = -1;
                    rt_thread_mdelay(2000);
                }
            }
            else
            {
                rt_thread_mdelay(100);
            }
            continue;
        }

        /* ---- 已连接，进行收发 ---- */
        fd_set read_fds, write_fds, except_fds;
        FD_ZERO(&read_fds);
        FD_ZERO(&write_fds);
        FD_ZERO(&except_fds);

        FD_SET(tcp_sock, &read_fds);
        FD_SET(tcp_sock, &except_fds);
        if (send_len > 0) FD_SET(tcp_sock, &write_fds);

        struct timeval timeout = {1, 0};
        int sel = select(tcp_sock + 1, &read_fds, &write_fds, &except_fds, &timeout);
        if (sel <= 0)
        {
            if (sel < 0)
            {
                rt_kprintf("[TCP] select error: %d\n", errno);
                closesocket(tcp_sock);
                tcp_sock = -1;
                send_len = 0;
                connected = 0;
            }
            continue;
        }

        if (FD_ISSET(tcp_sock, &except_fds))
        {
            rt_kprintf("[TCP] socket exception\n");
            closesocket(tcp_sock);
            tcp_sock = -1;
            send_len = 0;
            connected = 0;
            continue;
        }

        if (FD_ISSET(tcp_sock, &read_fds))
        {
            int n = recv(tcp_sock, recv_buf, sizeof(recv_buf) - 1, 0);
            if (n > 0)
            {
                if (n >= RECV_BUF_SIZE) n = RECV_BUF_SIZE - 1;
                recv_buf[n] = '\0';
                if (recv_callback) recv_callback(recv_buf, n);
            }
            else
            {
                rt_kprintf("[TCP] server closed or recv error: %d\n", errno);
                closesocket(tcp_sock);
                tcp_sock = -1;
                send_len = 0;
                connected = 0;
            }
        }
    }
}

/* ---------------- 初始化 MAVLink TCP 线程 ---------------- */
int mavlink_tcp_init(void)
{
    mcn_advertise(MCN_HUB(pilot_cmd), NULL);
    mcn_advertise(MCN_HUB(dvl_odometry), NULL);
    mcn_advertise(MCN_HUB(auto_ctrl_target), NULL);

    if (tcp_thread == RT_NULL)
    {
        tcp_thread = rt_thread_create("mavlink_tcp", mavlink_thread, RT_NULL, 4096, 20, 10);
        if (tcp_thread)
            rt_thread_startup(tcp_thread);
        else
            return -1;
    }
    return 0;
}
INIT_APP_EXPORT(mavlink_tcp_init);

