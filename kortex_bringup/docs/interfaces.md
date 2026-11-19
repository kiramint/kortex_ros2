# ROS 接口参考

[驱动入口](../README.md) · [控制模式](control-modes.md) · [参数](parameters.md)

名称以下述默认启动为准：节点 `kortex_driver`，无额外命名空间。命令和关节状态话题在代码中使用绝对路径；`~/current_pose`、`~/diagnostics`、`~/emergency_stop` 使用节点私有名称。数组均按驱动配置的七个关节顺序排列。

## 话题

| 名称 | 方向 | ROS 类型 | 说明 |
| --- | --- | --- | --- |
| `/joint_states` | 发布，默认 100 Hz | `sensor_msgs/msg/JointState` | 展开角 rad、速度 rad/s、力矩 N·m |
| `/robot_states` | 发布，默认 50 Hz | `kortex_bringup/msg/RobotState` | 原始角度、故障、工具反馈和周期状态 |
| `/kortex_driver/current_pose` | 发布，10 Hz | `geometry_msgs/msg/PoseStamped` | 模型 FK；位置 m、姿态四元数，frame 为 `base_frame` |
| `/kortex_driver/diagnostics` | 发布，10 Hz | `diagnostic_msgs/msg/DiagnosticArray` | 故障锁定、力矩饱和、IK 保持等 |
| `/servoj` | 订阅 | `kortex_bringup/msg/ServoJ` | 七个关节位置目标及滤波参数 |
| `/servol` | 订阅 | `kortex_bringup/msg/ServoL` | 末端位姿目标及滤波参数 |
| `/speedj` | 订阅 | `kortex_bringup/msg/SpeedJ` | 七个关节速度，rad/s |
| `/send_torque_rt` | 普通模式订阅 | `kortex_bringup/msg/SendTorque` | 七个关节力矩，N·m；阻抗模式不创建 |

命令订阅使用 `rclcpp::SensorDataQoS()`（best effort）；状态发布使用深度 10 的默认 publisher QoS。`current_pose` 的模型 FK 缓存约以 50 Hz 更新，发布为 10 Hz，不能把它当作每个周期同步的关节快照。

## Servo 消息

`ServoJ.msg`：

```text
float64[] position
float64 dt
float64 lookahead_time
float64 gain
```

`ServoL.msg`：

```text
std_msgs/Header header
geometry_msgs/Pose pose
float64 dt
float64 lookahead_time
float64 gain
```

ServoJ 的 `position` 必须恰好七项且有限。位置模式对关节参考限幅；阻抗模式会拒绝超出配置关节范围的 ServoJ 目标。

ServoL 的平移必须有限，四元数必须有限且非零，接收后归一化。`header.frame_id` 为空时使用 `base_frame`，非空时必须完全匹配；不做 TF 转换。`header.stamp` 当前不用于定时执行。滤波字段逐字段选择规则见[流式控制](servo-control.md)。

`SpeedJ.msg` 只有 `float64[] velocity`；`SendTorque.msg` 只有 `float64[] torque`。两者要求七项，并在对应模式中按速度/力矩限幅执行。调用方应提供有限数值。

## 状态单位与角度

| 字段 | 含义 |
| --- | --- |
| `RobotState.control_mode` | `position`、`velocity`、`torque` 或 `cartesian_impedance` |
| `torque_receiver_enabled` | 仅外部 `torque` 模式为 true；阻抗模式为 false |
| `position` | 原始执行器角度，度，范围 [0, 360) |
| `velocity`, `torque` | rad/s、N·m |
| `fault_bank_a/b`, `warning_bank_a/b` | 逐执行器故障/警告位；基座故障位另见 diagnostics |
| `temperature_motor/core` | Kortex 原始温度反馈 |
| `tool_pose_x/y/z` | Kortex 报告的工具平移，m |
| `tool_pose_theta_x/y/z` | Kortex 报告的姿态角，度；不是四元数 |
| `frame_id` | 周期指令帧编号 |
| `cycle_period_ms`, `cycle_jitter_ms` | 实测周期、相对调度时刻的偏差，ms |
| `at_virtual_limit` | 测得展开角越界，或位置指令被限幅；不是机械限位开关 |

`/joint_states.position` 与 `RobotState.position` 的单位和范围不同。joint_1/3/5/7 启动时折到约 ±π，之后按反馈增量展开，配置范围为 ±2π。joint_2/4/6 选择落在各自机械限位内的等价角。多圈状态不跨驱动重启保存，零位没有额外偏移。

`current_pose` 来自安装模型的 FK；`RobotState.tool_pose_*` 来自机械臂工具配置。二者可能使用不同工具定义，不应直接把数值差当成 IK 误差。

## 服务

| 名称 | 类型 | 行为 |
| --- | --- | --- |
| `/enable_torque_receiver` | `std_srvs/srv/SetBool` | 普通模式：true 进入外部 torque，false 返回启动模式；阻抗模式不存在 |
| `/clear_error` | `std_srvs/srv/Trigger` | 普通模式调用 ClearFaults 并重新对齐位置参考；阻抗模式返回失败及重启要求 |
| `/kortex_driver/emergency_stop` | `std_srvs/srv/Trigger` | 仅阻抗模式；请求控制线程执行急停。成功响应表示请求已接收，执行结果看诊断 |

## FollowJointTrajectory

当前 launch 的 action 为 `/kortex_controller/follow_joint_trajectory`，类型 `control_msgs/action/FollowJointTrajectory`。直接用 YAML 运行节点时默认名称不同，详见[参数参考](parameters.md)。

目标需要列出全部七个关节，可重排顺序，不得重复。时间必须递增；位置必须在配置限位内。驱动使用三次 Hermite 插值和逐周期关节限幅；缺省目标容差为 `default_goal_tolerance=0.01 rad`。容差值小于等于零表示该项不检查，不应套用其他驱动的特殊负值语义。运行模式和流式指令互斥规则见[控制模式](control-modes.md)。

## 诊断和查询

诊断字段为 `fault_latched`、`torque_saturated`、`ik_hold_count`、`cycle_period_ms`、`base_fault_a`、`base_fault_b`。故障锁定为 ERROR；当前求解异常或力矩饱和为 WARN。IK 保持次数为累计值，恢复求解后不会清零。

```bash
ros2 interface show kortex_bringup/msg/ServoL
ros2 topic info /servoj --verbose
ros2 topic echo /robot_states --once
ros2 topic echo /kortex_driver/diagnostics --once
ros2 service list -t
ros2 action list -t
```
