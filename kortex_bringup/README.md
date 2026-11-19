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

`control_mode` 取 `position`、`velocity` 或 `cartesian_impedance`，只在启动时读取。默认参数在 `config/gen3_7dof.yaml`，登录名和密码使用机械臂出厂账号。

显示模型时也要 source 这个工作区，否则会加载没有 ±360° 限位的旧 URDF：

```bash
xacro $(ros2 pkg prefix kortex_description)/share/kortex_description/robots/gen3.xacro \
  dof:=7 vision:=false use_external_cable:=false
```

## 控制模式

同一时刻整臂只有一种模式。

| 来源 | 行为 |
| --- | --- |
| launch `control_mode` | 启动时进入位置、速度或笛卡尔阻抗模式 |
| `/enable_torque_receiver` 为 true | 普通模式下切换到外部力矩模式；阻抗模式不提供此服务 |
| `/enable_torque_receiver` 为 false | 普通模式下回到 launch 选定的模式 |
| 模式不匹配的话题 | 丢弃，不自动切换 |
| 轨迹执行中的 `/servoj` 或 `/servol` | 丢弃 |

位置模式保持上一条指令。`/speedj` 超过 `speedj_timeout`（默认 0.1 s）没有新消息时速度指令为 0。`/send_torque_rt` 超过 `torque_timeout`（默认 0.05 s）没有新消息时力矩指令为 0。

## 话题、服务和 action

| 名字 | 方向 | 类型 | 内容 |
| --- | --- | --- | --- |
| `/joint_states` | 发布，默认 100 Hz | `sensor_msgs/JointState` | 展开后的关节角，弧度。供 URDF 和 MoveIt 使用 |
| `/robot_states` | 发布，默认 50 Hz | `kortex_bringup/RobotState` | 传感器原始角度、状态和周期抖动 |
| `/servoj` | 订阅 | `kortex_bringup/ServoJ` | 关节目标、`dt`、`lookahead_time`、`gain` |
| `/servol` | 订阅 | `kortex_bringup/ServoL` | 基坐标系下的末端位姿和滤波参数 |
| `/speedj` | 订阅 | `kortex_bringup/SpeedJ` | 关节速度，rad/s |
| `/send_torque_rt` | 普通模式订阅 | `kortex_bringup/SendTorque` | 关节力矩，N·m |
| `/clear_error` | 服务 | `std_srvs/Trigger` | `ClearFaults`，并把位置指令重新对齐到当前反馈 |
| `/enable_torque_receiver` | 普通模式服务 | `std_srvs/SetBool` | 进入或退出力矩模式 |
| `/kortex_controller/follow_joint_trajectory`（当前 launch） | action | `control_msgs/FollowJointTrajectory` | MoveIt Simple Controller |

命令话题使用 SensorData QoS。已创建的命令订阅会出现在 `ros2 topic list` 里；阻抗模式不创建 `/send_torque_rt` 订阅。action 用 `ros2 action list` 查看。

`/robot_states.position` 是机械臂读到的原始角度，单位是度，范围 [0, 360)。它不是 `/joint_states` 里的展开角度。`velocity` 是 rad/s，`torque` 是 N·m。工具位姿平移单位是米，姿态角是机械臂报告的度。`at_virtual_limit` 表示展开后的角度碰到限位，或本周期指令被限位夹住。

MoveIt 的控制器配置必须与 `trajectory_action_name` 一致。当前 launch 保留原来的 `kortex_controller/follow_joint_trajectory`；`config/moveit_controllers.yaml` 示例及节点直接运行默认值使用 `follow_joint_trajectory/follow_joint_trajectory`，使用该示例时需对齐 action 名称。

## 关节角度

Kortex 每次上电报告的角度都在 [0, 360) 度。多圈状态不跨重启保存。

无限旋转关节是 joint_1、joint_3、joint_5、joint_7。零位与执行器零位相同：0° 就是 0 rad。开机时大于 180° 的读数折成负角，因此 `/joint_states` 的初值在 −180°～180°。之后按反馈增量展开，指令限制在 −360°～360°。

有限旋转关节是 joint_2、joint_4、joint_6，限位分别为 ±2.24、±2.57、±2.09 rad。驱动会在传感器的 360° 等价角里选择落在机械限位内的那个值。

Gen3 7 自由度 URDF 中，四个无限旋转关节是 `revolute`，限位 ±2π。原点没有另加零位偏移。

## ServoJ

ServoJ 是驱动内部的离散滤波器，不是 Kortex 原生命令。位置模式在 1 kHz 循环中生成关节位置；阻抗模式将关节目标经 FK 转成笛卡尔目标。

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

## ServoL 与笛卡尔阻抗

```bash
ros2 launch kortex_bringup kortex_driver.launch.py control_mode:=cartesian_impedance
```

阻抗算法沿用 `kortex_ros2_api` 中已测试的 Pinocchio 控制器：笛卡尔弹簧阻尼 + 非线性动力学补偿 + 零空间姿态控制。使用附带的 `gen3_2f85.urdf`（含夹爪等固定负载），运行时将非机械臂关节锁定。内部模型采用 `gen3_joint_1..7`，对外关节命名和多圈角度保持当前驱动约定。模型改变后必须重新验证动力学与 IK；SRS 候选生成针对 Gen3 的几何布局。

| 指令 | position | cartesian_impedance | velocity / 外部 torque |
| --- | --- | --- | --- |
| ServoJ | 原有关节位置滤波 | FK 后交给笛卡尔参考生成器 | 忽略 |
| ServoL | 笛卡尔参考 → IK → 关节位置 | 笛卡尔参考 → 阻抗力矩 | 忽略 |
| FollowJointTrajectory | 原有行为 | 拒绝目标 | 原有行为 |

阻抗模式启动时捕获当前末端位姿和零空间姿态。切换执行器模式前先预装初始力矩，并在逐关节切换期间持续发送周期指令，避免切换过程中等待零力矩。ServoJ 只通过 FK 更新末端目标，不改变零空间参考，因此不承诺关节最终到达消息中的每个角度。ServoJ 与 ServoL 共享最新有效指令序列；停止发包后继续收敛并保持最后目标。原 `/servoj` 的参数仍逐字段优先，转换成笛卡尔目标后不会再被 ServoL 默认值覆盖。

`ServoL.msg` 包含 `header`、`pose`、`dt`、`lookahead_time`、`gain`。位置为米，姿态为四元数，有限非零四元数自动归一化。`header.frame_id` 留空或设为 `gen3_base_link`；不进行隐式 TF 转换。`base_frame` 必须为模型原点处的固定坐标系，`control_frame` 默认 `gen3_end_effector_link`。非有限位姿、零四元数、坐标系不匹配的消息被拒绝。QoS 与 ServoJ 相同（SensorData）。

```bash
# 先读取当前位姿，再据此构造小幅目标；不要把全零位置当成保持当前位置。
ros2 topic echo /kortex_driver/current_pose --once
# 消息格式：将 x/y/z、四元数替换成实际目标。
# ros2 topic pub --once /servol kortex_bringup/msg/ServoL \
#   '{header: {frame_id: gen3_base_link}, pose: {position: {x: X, y: Y, z: Z}, orientation: {x: QX, y: QY, z: QZ, w: QW}}, dt: 0.03, lookahead_time: 0.1, gain: 300.0}'
```

ServoL 默认参数为 `0.03 s / 0.1 s / 300`，话题有限正值逐字段覆盖 `servol_*` 默认值；其余值使用对应默认值。平移线性插值、旋转沿最短路径插值，再按 `tau=lookahead_time*300/gain` 平滑。每次收包从上一插值参考继续，滤波状态不重置。

位置模式优先从上一关节参考进行阻尼数值求解；需要时生成近似 SRS 解析候选，再针对真实 URDF 的偏置精修。解析候选不能直接作为硬件指令。最终解检查实际 FK 误差及关节限位，并保持多圈分支连续。速度超限时统一放慢笛卡尔参考推进；IK 失败或超时冻结上一有效关节指令和参考，不强行夹出一个未验证解。此接口没有碰撞检测或路径规划，不保证绕过不可达区域。

### 启动参数

所有参数可在 `kortex_driver.launch.py` 编辑，原有参数值保持不变。阻抗、ServoL 和 IK 新参数为启动参数，修改需重启。

| 参数 | 默认值 |
| --- | --- |
| `servol_dt`, `servol_lookahead_time`, `servol_gain` | `0.03`, `0.1`, `300` |
| `urdf_path` | 包安装目录内 `urdf/gen3_2f85.urdf` |
| `base_frame`, `control_frame` | `gen3_base_link`, `gen3_end_effector_link` |
| `cartesian_stiffness` | `[500,500,500,100,100,100]`，平移 N/m，旋转 N·m/rad |
| `cartesian_damping` | `[20,20,20,4.472135955,4.472135955,4.472135955]` |
| `nullspace_stiffness`, `nullspace_damping` | `5`, `4.472135955` |
| `pseudoinverse_damping` | `0.0001` |
| `impedance_clear_faults_on_startup` | `true`，仅阻抗启动时使用 |
| `ik_max_iterations`, `ik_timeout` | 每个初值最多 `12` 次；每周期总预算 `0.0006 s` |
| `ik_position_tolerance`, `ik_orientation_tolerance` | `0.0001 m`, `0.001 rad`；内部流式精修更严格以避免量化停滞 |
| `ik_damping` | `0.001` |

阻抗输出在动力学补偿后统一按 `max_effort` 限幅；不把 ServoJ 的 gain 当成电机或阻抗刚度。模型已经计算动力学补偿，不能再次叠加一份重力补偿。

### 模式隔离与故障

阻抗模式不创建 `/enable_torque_receiver` 或 `/send_torque_rt` 订阅，没有运行中 enable/disable 入口，`control_mode` 参数只读。`/robot_states.control_mode` 为 `cartesian_impedance`，`torque_receiver_enabled` 为 false。普通位置/速度模式保留现有力矩接收服务。

`/kortex_driver/emergency_stop`（Trigger，仅阻抗模式）请求控制线程执行急停。执行器故障、基座故障、通信异常或非有限力矩也会锁定故障并停止阻抗输出。`/clear_error` 在阻抗模式返回重启要求，不自动恢复力矩；排除故障后重启，重新捕获当前姿态。正常退出恢复位置和 SINGLE_LEVEL_SERVOING。

`/kortex_driver/current_pose` 为模型 FK 位姿；`/kortex_driver/diagnostics` 报告故障锁定、力矩饱和、IK 保持计数和控制周期。保持计数增长时应检查目标可达性、限位及 IK 预算。

### 回归测试

```bash
# ROS Humble 使用系统 Python，避免混入 Conda 的消息扩展。
colcon build --packages-select kortex_bringup --cmake-args -DBUILD_TESTING=ON \
  -DPYTHON_EXECUTABLE=/usr/bin/python3 -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
colcon test --packages-select kortex_bringup
colcon test-result --test-result-base build/kortex_bringup --verbose
python3 -m unittest discover -s kortex_bringup/test -p test_servoj_wrist.py
```

原阻抗公式及模型的来源说明见 `NOTICE` 和 `LICENSE-APACHE-2.0`。

### 2026-11-19 验证记录

- Jetson / ROS Humble 编译通过。29 个 C++ 用例、ROS Python 消息加载测试，以及原 ServoJ 脚本的 4 个 Python 用例通过。`colcon test-result` 汇总为 36 项（包含 CTest 测试套件记录），无错误或失败。
- 检查了原有 23 个 launch 参数值，全部保持不变；新增加 17 个参数，当前声明的 40 个参数全部列在 launch 中。
- 位置模式：33 Hz 发送 2 mm 的 X 方向 ServoL 目标，实际 X 位移 1.986 mm；经 ServoJ / ServoL 返回后，模型 FK 位姿误差 0.077 mm，IK 保持计数 0。采样周期 P95 1.014 ms，最大 1.714 ms。
- 阻抗模式：启动后 1 秒保持段的模型 FK 位姿变化 0.056 mm；2 mm 的 X 目标实际 X 位移 0.476 mm，返回误差 1.363 mm。期间无故障、无力矩饱和；采样周期 P95 1.030 ms，最大 2.214 ms。这是小幅功能及稳定性检查，不是位置精度验收；保持原控制器增益，尚未针对负载或摩擦调参。
- 实机确认阻抗模式不创建外部力矩接收服务/订阅，拒绝轨迹目标及运行中模式参数修改；`clear_error` 返回重启要求；错误 frame 和零四元数被拒绝。两种模式测试后均正常退出。
- 初轮阻抗检查触发了测试脚本的 25 mm 位移保护并急停。随后修正了启动切换期间的周期力矩输出空窗，并让测试在启动稳定后采集相互对应的关节/位姿返回目标，再通过上述复测。未改变原阻抗计算公式或增益。
- 离线覆盖随机 FK/IK、近奇异/近限位、多圈连续性、参考连续性、速度限幅、超时保持、原阻抗公式一致性、故障反馈与力矩限幅。默认 IK 预算的流式基准一次测得 P95 8.0 μs、最大 156.2 μs；该结果不是硬实时保证。

未做大范围轨迹、碰撞规划、长时间负载或声压测试。当前模型/负载变化后应重新验证。原 `kortex_ros2_api` 目录保留用于对照。
