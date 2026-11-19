# 驱动参数参考

[驱动入口](../README.md) · [接口](interfaces.md) · [流式控制](servo-control.md)

## 配置入口和优先级

当前节点声明 **40 个参数**，全部列在 `launch/kortex_driver.launch.py` 的 `Node(parameters=...)` 中。其中仅 `robot_ip`、`control_mode` 声明为 launch 命令行参数：

```bash
ros2 launch kortex_bringup kortex_driver.launch.py --show-args
ros2 launch kortex_bringup kortex_driver.launch.py control_mode:=cartesian_impedance
```

其余参数可编辑该 launch 的字典，重新构建后启动。写出 `servol_gain:=...` 并不会自动覆盖字典里的固定值。

按当前 launch 启动时，加载顺序是 YAML → launch 参数字典，后者覆盖同名 YAML 值。只改 `config/gen3_7dof.yaml` 中的同名参数可能没有效果。流式消息中的 `dt/lookahead_time/gain` 再逐字段选择：消息字段有限且大于零时用消息值，否则用对应节点默认值。

直接运行节点可以显式使用 YAML 和参数覆盖：

```bash
ros2 run kortex_bringup kortex_driver --ros-args \
  --params-file /home/wheeltec/kira/kortex_ros2/kortex_bringup/config/gen3_7dof.yaml \
  -p control_mode:=position \
  -p trajectory_action_name:=kortex_controller/follow_joint_trajectory
```

节点默认关节数组为空，因此不能省略有效的关节配置直接运行。`control_mode` 和本次新增的 17 个 ServoL/模型/阻抗/IK 参数有只读描述符；其余旧参数也仅在启动时读取，没有热更新控制逻辑。不要以 `ros2 param set` 返回成功判断控制参数已经生效。

## 连接与运行（12 项）

下面默认值以当前 launch 为准。

| 参数 | 默认值 | 单位或用途 |
| --- | --- | --- |
| `robot_ip` | `192.168.1.10` | 机械臂 IP；launch 可覆盖 |
| `username` | `admin` | Kortex 登录名 |
| `password` | `admin` | Kortex 登录密码，按设备实际配置修改 |
| `port` | `10000` | TCP |
| `port_realtime` | `10001` | UDP |
| `control_mode` | `position` | `position` / `velocity` / `cartesian_impedance`；只读 |
| `joint_prefix` | 空字符串 | 拼接到对外 `joint_names` 前；不重命名内部 Pinocchio 模型 |
| `cycle_hz` | `1000.0` | Hz，目标控制频率，有限且至少为 1 |
| `joint_state_publish_rate` | `100.0` | Hz，`/joint_states` |
| `robot_state_publish_rate` | `50.0` | Hz，`/robot_states` |
| `speedj_timeout` | `0.1` | s，超时后速度归零 |
| `torque_timeout` | `0.05` | s，超时后外部力矩归零 |

## Servo 与轨迹（8 项）

| 参数 | 默认值 | 单位或用途 |
| --- | --- | --- |
| `servoj_dt` | `0.03` | s，ServoJ 消息缺省目标时间 |
| `servoj_lookahead_time` | `0.1` | s，ServoJ 消息缺省平滑参数 |
| `servoj_gain` | `300.0` | 软件跟随增益 |
| `servol_dt` | `0.03` | s，ServoL 对应缺省值；只读 |
| `servol_lookahead_time` | `0.1` | s，ServoL 对应缺省值；只读 |
| `servol_gain` | `300.0` | ServoL 软件跟随增益；只读 |
| `default_goal_tolerance` | `0.01` | rad，轨迹缺省关节目标容差 |
| `trajectory_action_name` | `kortex_controller/follow_joint_trajectory` | action 名称，可相对节点命名空间解析 |

**action 名称有启动方式差异**：节点声明、`gen3_7dof.yaml` 以及 bringup 包内的旧 `moveit_controllers.yaml` 示例使用 `follow_joint_trajectory/follow_joint_trajectory`。当前 launch 覆盖为 `kortex_controller/follow_joint_trajectory`，与仓库 `kortex_moveit/config/moveit_controllers.yaml` 对齐。修改后用 `ros2 action list -t` 核对。

## 七关节配置（6 项）

所有数组必须恰好七项且长度一致，顺序为机械臂执行器 1～7。

| 参数 | launch 默认值 | 说明 |
| --- | --- | --- |
| `joint_names` | `[joint_1, joint_2, joint_3, joint_4, joint_5, joint_6, joint_7]` | 对外关节名 |
| `unlimited_rotation` | `[1, 0, 1, 0, 1, 0, 1]` | 是否按连续反馈展开；不表示忽略软件限位 |
| `lower_limits` | `[-6.28318530718, -2.24, -6.28318530718, -2.57, -6.28318530718, -2.09, -6.28318530718]` | rad |
| `upper_limits` | `[6.28318530718, 2.24, 6.28318530718, 2.57, 6.28318530718, 2.09, 6.28318530718]` | rad |
| `max_velocity` | `[1.3963, 1.3963, 1.3963, 1.3963, 1.2218, 1.2218, 1.2218]` | rad/s |
| `max_effort` | `[39.0, 39.0, 39.0, 39.0, 9.0, 9.0, 9.0]` | N·m；阻抗合成力矩后也使用此限幅 |

上下限必须有限且 lower < upper，速度和力矩限制必须为有限正值。默认值表示软件配置，不代替当前机械臂状态和具体负载约束。

## 模型与阻抗（9 项，均只读）

| 参数 | 默认值 | 单位或用途 |
| --- | --- | --- |
| `urdf_path` | 安装包的 `urdf/gen3_2f85.urdf` | 必须可读，按内部 `gen3_joint_1..7` 顺序建立七自由度模型 |
| `base_frame` | `gen3_base_link` | 必须是 URDF 原点处的固定 frame；ServoL 输入 frame |
| `control_frame` | `gen3_end_effector_link` | 被控制末端 frame |
| `cartesian_stiffness` | `[500, 500, 500, 100, 100, 100]` | 前三项平移 N/m，后三项旋转 N·m/rad |
| `cartesian_damping` | `[20, 20, 20, 4.472135955, 4.472135955, 4.472135955]` | 平移/旋转阻尼，与刚度同序 |
| `nullspace_stiffness` | `5.0` | 零空间姿态刚度 |
| `nullspace_damping` | `4.472135955` | 零空间速度阻尼 |
| `pseudoinverse_damping` | `0.0001` | 零空间投影所用阻尼 |
| `impedance_clear_faults_on_startup` | `true` | 仅阻抗启动时决定是否调用 ClearFaults |

刚度和阻尼应有限且非负，伪逆阻尼应为有限正值。模型包含固定负载与惯量，非机械臂关节在模型中锁定。替换 URDF、工具、夹爪或负载后需重新验证 FK、IK 和动力学；SRS 解析候选针对当前 Gen3 几何布局。

## IK（5 项，均只读）

| 参数 | 默认值 | 单位或用途 |
| --- | --- | --- |
| `ik_max_iterations` | `12` | 每个初值最多的迭代次数 |
| `ik_timeout` | `0.0006` | s，每周期求解尝试共享的时间预算 |
| `ik_position_tolerance` | `0.0001` | m，位置验收容差；内部流式精修最多使用 1e-7 m 以防量化停滞 |
| `ik_orientation_tolerance` | `0.001` | rad，旋转验收容差；内部流式精修最多使用 1e-6 rad |
| `ik_damping` | `0.001` | 数值精修的阻尼 |

上述参数主要影响位置模式 ServoL；阻抗模式直接使用笛卡尔参考计算力矩，不需要每周期 IK。时间预算通过软件检查实现，不是操作系统硬实时保证。
