# kortex_bringup

Gen3 7 自由度低层驱动。TCP 10000 建立会话，UDP 10001 以约 1 kHz 调用 `BaseCyclic::Refresh`。两个端口各自需要一次 Kortex 会话。

启动后机械臂进入 `LOW_LEVEL_SERVOING`，Web 和手柄在进程退出前不能操作。进程退出时各关节回到位置模式，伺服模式恢复为 `SINGLE_LEVEL_SERVOING`。

Jetson 的 `~/.zshrc` 设置了 `ROS_LOCALHOST_ONLY=1`。查看话题、服务和 action 的终端必须使用相同的变量，并 source 本工作区。改过发现范围后先执行 `ros2 daemon stop`。

## 启动

```bash
source /opt/ros/humble/setup.bash
source /home/wheeltec/kira/kortex_ros2/install/setup.bash
export ROS_LOCALHOST_ONLY=1
ros2 launch kortex_bringup kortex_driver.launch.py \
  robot_ip:=192.168.1.10 control_mode:=position
```

`control_mode` 取 `position` 或 `velocity`。默认参数在 `config/gen3_7dof.yaml`，登录名和密码使用机械臂出厂账号。

显示模型时也要 source 这个工作区，否则会加载没有 ±360° 限位的旧 URDF：

```bash
xacro $(ros2 pkg prefix kortex_description)/share/kortex_description/robots/gen3.xacro \
  dof:=7 vision:=false use_external_cable:=false
```

## 控制模式

同一时刻整臂只有一种模式。

| 来源 | 行为 |
| --- | --- |
| launch `control_mode` | 启动时进入位置或速度模式 |
| `/enable_torque_receiver` 为 true | 切换到力矩模式 |
| `/enable_torque_receiver` 为 false | 回到 launch 选定的模式 |
| 模式不匹配的话题 | 丢弃，不自动切换 |
| 轨迹执行中的 `/servoj` | 丢弃 |

位置模式保持上一条指令。`/speedj` 超过 `speedj_timeout`（默认 0.1 s）没有新消息时速度指令为 0。`/send_torque_rt` 超过 `torque_timeout`（默认 0.05 s）没有新消息时力矩指令为 0。

## 话题、服务和 action

| 名字 | 方向 | 类型 | 内容 |
| --- | --- | --- | --- |
| `/joint_states` | 发布，默认 100 Hz | `sensor_msgs/JointState` | 展开后的关节角，弧度。供 URDF 和 MoveIt 使用 |
| `/robot_states` | 发布，默认 50 Hz | `kortex_bringup/RobotState` | 传感器原始角度、状态和周期抖动 |
| `/servoj` | 订阅 | `kortex_bringup/ServoJ` | 位置目标、`dt`、`lookahead_time`、`gain` |
| `/speedj` | 订阅 | `kortex_bringup/SpeedJ` | 关节速度，rad/s |
| `/send_torque_rt` | 订阅 | `kortex_bringup/SendTorque` | 关节力矩，N·m |
| `/clear_error` | 服务 | `std_srvs/Trigger` | `ClearFaults`，并把位置指令重新对齐到当前反馈 |
| `/enable_torque_receiver` | 服务 | `std_srvs/SetBool` | 进入或退出力矩模式 |
| `follow_joint_trajectory/follow_joint_trajectory` | action | `control_msgs/FollowJointTrajectory` | MoveIt Simple Controller |

命令话题使用 SensorData QoS。`/servoj`、`/speedj`、`/send_torque_rt` 在没有外部指令时不会有数据，但会出现在 `ros2 topic list` 里。action 用 `ros2 action list` 查看。

`/robot_states.position` 是机械臂读到的原始角度，单位是度，范围 [0, 360)。它不是 `/joint_states` 里的展开角度。`velocity` 是 rad/s，`torque` 是 N·m。工具位姿平移单位是米，姿态角是机械臂报告的度。`at_virtual_limit` 表示展开后的角度碰到限位，或本周期指令被限位夹住。

MoveIt 控制器配置在 `config/moveit_controllers.yaml`。`controller_name` 和 `action_ns` 都是 `follow_joint_trajectory`，所以 action 全名是上面那一项。

## 关节角度

Kortex 每次上电报告的角度都在 [0, 360) 度。多圈状态不跨重启保存。

无限旋转关节是 joint_1、joint_3、joint_5、joint_7。零位与执行器零位相同：0° 就是 0 rad。开机时大于 180° 的读数折成负角，因此 `/joint_states` 的初值在 −180°～180°。之后按反馈增量展开，指令限制在 −360°～360°。

有限旋转关节是 joint_2、joint_4、joint_6，限位分别为 ±2.24、±2.57、±2.09 rad。驱动会在传感器的 360° 等价角里选择落在机械限位内的那个值。

Gen3 7 自由度 URDF 中，四个无限旋转关节是 `revolute`，限位 ±2π。原点没有另加零位偏移。

## ServoJ

ServoJ 是驱动内部的离散滤波器，不是 Kortex 原生命令。它运行在位置模式的 1 kHz 循环上。

**33 Hz 指令频率下，推荐使用 `dt=0.03 s`、`lookahead_time=0.1 s`、`gain=300`。**

`dt`、`lookahead_time`、`gain` **逐字段**选择：话题中有限且大于 0 的数值直接生效；未填写（ROS 消息中为 0）、小于等于 0 或非有限值才使用对应节点默认参数。默认值分别为 **0.03 s、0.1 s、300**。`launch/kortex_driver.launch.py` 已列出全部驱动参数，可直接在其中调整；launch 显式配置会覆盖 `config/gen3_7dof.yaml` 中的同名参数，但不会覆盖 ServoJ 话题中的有效正值。例如话题发送 `dt=0.02, lookahead_time=0, gain=500`，实际使用 `0.02, 0.1, 500`。这些节点参数在启动时读取，修改配置后需重启驱动。

`dt` 是每个目标的插值时间，流式发送时通常取发布周期（33 Hz 对应约 0.0303 s），不是驱动的 1 ms 控制周期。软件滤波时间常数为 `tau = lookahead_time * 300 / gain`；增大 lookahead 或减小 gain 会更柔和，同时增加跟随滞后。这里的 gain 不是电机内部增益，也不能直接套用其他厂商的 ServoJ 调参范围。

新目标从上一段在当前时刻的**插值参考位置**继续混合，随后进行一阶滤波、速度和位置限幅。不能从已经滞后的滤波输出重新开始，否则每次收包都会让滤波器误差归零，造成发布频率上的速度脉动。33 Hz、匀速 30°/s、lookahead=0.1、gain=500 的离线复现中，旧算法约在 0～56.8°/s 之间波动；修正后约为 29.7～30.1°/s。这是软件指令仿真，不代表实机声压测量。

调参起点为 `lookahead_time=0.1, gain=300`（tau=0.1 s）。若仍需更柔和，可试 `0.15, 300` 或 `0.1, 200`（两者 tau=0.15 s）。每次只改变一个量并比较声音和跟随误差；不要通过大幅提高 gain 抵消滞后。

## FollowJointTrajectory

目标点按 `time_from_start` 做三次 Hermite 插值。超出关节限位的点返回 `INVALID_GOAL`。未给出的目标容差使用 `default_goal_tolerance`（默认 0.01 rad）。容差小于等于 0 表示不检查。离开位置模式会中止当前目标。

## ServoJ 手动测试

`scripts/servoj_wrist_reciprocate.py` 以 33 Hz 向 `/servoj` 发送指令。joint_5、joint_6、joint_7 从当前角度走到 +30° 再回到起点，其余关节保持不动。驱动需要已经处于位置模式。一次往返默认 2 s，默认余弦轨迹在起点、终点速度为零，峰值约 47.1°/s；`--profile triangle` 可复现原来的三角波目标。脚本检查速度上限和反馈状态，反馈过期、模式变化或执行器故障时停止发送。

```bash
export ROS_LOCALHOST_ONLY=1
python3 /home/wheeltec/kira/kortex_ros2/kortex_bringup/scripts/servoj_wrist_reciprocate.py
```

调参建议先执行有限次数的小幅测试：

```bash
python3 /home/wheeltec/kira/kortex_ros2/kortex_bringup/scripts/servoj_wrist_reciprocate.py \
  --rate 33 --dt 0.03 --lookahead-time 0.1 --gain 300 \
  --stroke-deg 5 --period 4 --cycles 2
```

`--dt` 默认取 `1/rate`；`--lookahead-time` 和 `--gain` 默认发 0，使用驱动默认值。显式指定正值时优先使用话题值。`--dt 0` 可单独验证驱动默认 dt。停止发送后，驱动继续收敛并保持最后的目标。

重新编译安装后也可以执行 `ros2 run kortex_bringup servoj_wrist_reciprocate.py`。完成指定圈数或第一次 Ctrl-C 时，脚本用 `--return-sec`（默认 1.5 s）平滑返回，再保持 `--settle-sec`（默认 1 s），并报告实测回位误差。

## 扩展控制器

`include/kortex_bringup/controller.hpp` 定义位置、速度、力矩三个接口。只有 1 kHz 循环与 Kortex 通信。新控制器实现对应接口，并在该模式的循环分支里调用。ServoJ 和轨迹采样已经接在这条循环上。
