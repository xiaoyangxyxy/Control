# 运动控制框架梳理（Pipe-Robot）

## 1. 当前实装闭环（As-Is）

### 1.1 启动与任务
- `Module/sensor/sensor_hub.c` 通过 `INIT_COMPONENT_EXPORT(sensor_hub_init)` 注册传感器组件。
- `Drivers/Dronecan/dronecan_esc/dronecan_esc.c` 通过 `INIT_DEVICE_EXPORT(drv_esc_actuator_init)` 注册 `esc_dronecan` 设备，并通过 `INIT_APP_EXPORT(dronecan_esc_task_init)` 启动 DroneCAN ESC 线程。
- `Task/vehicle/Pipe_robot/task_vehicle_pipe_robot.c` 通过 `INIT_APP_EXPORT(vehicle_task_init)` 启动车辆主控制线程。

### 1.2 车辆主循环（统一调度）
在 `task_vehicle_entry()` 中，以事件 + 定时器驱动统一周期：
- 每次调度先 `sensor_collect()`（传感采集）。
- `PERIOD_EXECUTE3(ins_step, ins_model_info.period, ...)` 执行 INS。
- `PERIOD_EXECUTE3(control_step, control_model_info.period, ...)` 执行控制器。
- `PERIOD_EXECUTE3(actuator_send, 20, ...)` 下发执行器。

对应位置：
- `Task/vehicle/Pipe_robot/task_vehicle_pipe_robot.c:44`
- `Task/vehicle/Pipe_robot/task_vehicle_pipe_robot.c:47`
- `Task/vehicle/Pipe_robot/task_vehicle_pipe_robot.c:48`
- `Task/vehicle/Pipe_robot/task_vehicle_pipe_robot.c:50`

### 1.3 数据总线与主链路
当前主链路为：
1. 传感器层发布：`sensor_imu0/sensor_mag0/sensor_depth0`
2. INS 层订阅并发布：`ins_output`
3. 控制层订阅 `ins_output`，发布：`control_output`
4. 执行层订阅 `control_output`，写入 `esc_dronecan`
5. DroneCAN ESC 线程发送 `RawCommand` 到电调
6. ESC 状态回传后由 `get_actuator_rpm()` 读取

关键点：
- `MCN_DEFINE(ins_output, ...)`：`Module/ins/ins_interface.c:17`
- `MCN_DEFINE(control_output, ...)`：`Module/control/control_interfaces.c:15`
- `mcn_publish(control_output, ...)`：`Module/control/control_interfaces.c:106`
- `mcn_copy(control_output, ...)`：`Module/sysio/actuator_cmd.c:275`

### 1.4 控制器内容
`Module/control/controller.c` 当前是 6DoF 力/矩控制 + 8 推进器分配：
- 外环/内环：
  - 深度 PI -> `Fz`
  - Pitch 双环（角度 -> 角速度 -> 力矩 `My`）
  - Roll 双环（角度 -> 角速度 -> 力矩 `Mx`）
  - Yaw 双环（角度误差 -> 角速度 -> 力矩 `Mz`）
- 分配器：`wrench(Fx,Fy,Fz,Mx,My,Mz)` -> `thrust[8]` -> `rpm[8]`
- 输出：`Controller_Y.Control_Out.actuator_rmp[8]`

注意：
- `Fx/Fy` 当前被强制置零（速度环结果未生效）。
- FMS 输入到控制器的路径注释较多，当前目标量多为本地固定值（如 `target_depth/yaw_target`）。

### 1.5 执行器路径
- `send_actuator_cmd()` 中：
  - 电机未使能时输出全 0。
  - 预热阶段（`initialized`）有分段固定油门策略。
  - 正常阶段将 `control_output.actuator_rmp[i]` 直接作为 `throttle[i]` 写入设备。
- 底层 `esc_write()` 将命令发布到 `mcn_esc_cmd`，由 `dronecan_esc_entry()` 线程发送。

关键点：
- `motor_enable_flag`：`Module/sysio/actuator_cmd.c:11`
- `send_actuator_cmd()`：`Module/sysio/actuator_cmd.c:193`
- `get_actuator_rpm()`：`Module/sysio/actuator_cmd.c:356`
- `motor_ctrl` 命令行入口：`Module/sysio/actuator_cmd.c:453`

### 1.6 上层指令来源（现状）
- `Task/mavlink/mavlink_tcp.c` 定义并发布：`pilot_cmd`、`dvl_odometry`、`auto_ctrl_target`。
- 但 `mavlink_tcp_init` 当前未 `INIT_APP_EXPORT`（被注释），因此默认启动链路中 MAVLink 任务可能未自动运行。
- `fms_interface_step()` 已实现，但在 vehicle 主循环里 `fms_step` 调度被注释。

## 2. 当前框架的优点与风险

### 2.1 优点
- 统一由 vehicle 任务调度，时序集中、便于观测。
- `uMCN` 作为模块边界，耦合相对可控。
- 控制器已具备 6DoF -> 多推进器分配的基本骨架。

### 2.2 风险/缺口
- 控制入口多处“注释开关”，真实生效路径与设计路径不一致（FMS、DVL、速度环）。
- `controller` 与 `actuator_cmd` 都使用 `initialized` 变量门控，语义耦合隐式且脆弱。
- `send_actuator_cmd()` 当前相当于“直通目标转速”，速度闭环 PID 未真正参与输出。
- 分配器使用 `B^T * wrench` 的简化形式，未做约束优化与缩放，可能导致某些姿态工况下饱和偏置。

## 3. 建议的目标框架（To-Be）

建议按 6 层重构，接口保持 `uMCN`：

1. `Input Layer`（人工/自主输入）
- `pilot_cmd`、`auto_ctrl_target`、任务状态机。

2. `Guidance/FMS Layer`（任务与模式管理）
- 输出统一 `control_target`（位置/速度/姿态/角速率目标）。

3. `State Estimation Layer`（INS + 外部融合）
- 输出统一 `state_estimate`（姿态、角速率、深度、速度、有效标志、时间戳）。

4. `Control Law Layer`（控制律）
- 位置/速度外环、姿态/角速率内环，输出 `wrench_cmd`。

5. `Allocation Layer`（控制分配）
- `wrench_cmd -> motor_rpm_cmd[8]`，集中处理限幅、优先级、抗饱和。

6. `Actuator Layer`（执行与反馈）
- 电机协议发送、ESC 反馈解析、故障检测。

## 4. 最小落地改造顺序

1. 打通真实控制输入
- 取消对固定 `target_*` 的依赖，明确来自 `FMS_Out` 或 `pilot_cmd`。

2. 解耦初始化门控
- 将 `initialized` 拆分为：`actuator_ready`、`control_ready`、`ins_ready`。

3. 恢复速度环生效
- `Fx/Fy` 不再强制置零，接入 DVL 速度反馈并做限幅。

4. 分配器工程化
- 引入归一化和饱和回推（anti-windup feed-back）策略。

5. 增加观测与安全
- 每层发布 `status` 话题（频率、超时、饱和、故障码），并在 vehicle 中统一看门狗。

## 5. 一句话总览

当前系统已具备“传感 -> INS -> 控制 -> 分配 -> 执行 -> 反馈”的完整闭环骨架，但上层指令链路与若干控制环节仍处于半接通状态；按上述分层做最小改造后，可从“可跑”升级到“可维护、可扩展、可验证”。
