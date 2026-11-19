# kortex_moveit

[仓库首页](../README.md) · [模型说明](../kortex_description/readme.md) · [驱动接口](../kortex_bringup/docs/interfaces.md)

Gen3 7 自由度 MoveIt 配置包。规划组为 `Gen3`，关节为 `joint_1..joint_7`，运动学插件为 KDL。实机轨迹通过 `MoveItSimpleControllerManager` 发送到 `kortex_driver` 的 FollowJointTrajectory action。

## 实机接入

各终端都先 source ROS 和本工作区，并统一 `ROS_LOCALHOST_ONLY` / `ROS_DOMAIN_ID`。从以下四个入口分别启动：

```bash
# 终端 1：实机驱动，轨迹执行要求位置模式。
ros2 launch kortex_bringup kortex_driver.launch.py control_mode:=position
```

```bash
# 终端 2：根据实机关节反馈发布模型和 TF，不产生示例关节状态。
ros2 launch kortex_moveit rsp.launch.py
```

```bash
# 终端 3：MoveIt 规划及 action 客户端。
ros2 launch kortex_moveit move_group.launch.py
```

```bash
# 终端 4：交互界面。
ros2 launch kortex_moveit moveit_rviz.launch.py
```

这条路径使用驱动发布的 `/joint_states`，不启动 ros2_control 管理器或 joint_state_publisher_gui。先确认 RViz 状态与机械臂实际姿态一致，再进行规划和执行。只希望检查规划功能时，可在 move_group 启动参数中设置 `allow_trajectory_execution:=false`。

上述入口的配置加载和参数解析已经离线检查；这不等于本次文档整理重新完成了真实轨迹执行验收。

## Action 对齐

`config/moveit_controllers.yaml` 当前配置为：

| 项目 | 值 |
| --- | --- |
| manager | `moveit_simple_controller_manager/MoveItSimpleControllerManager` |
| controller name | `kortex_controller` |
| action namespace | `follow_joint_trajectory` |
| 最终默认 action | `/kortex_controller/follow_joint_trajectory` |
| joints | `joint_1..joint_7` |

它与当前 `kortex_driver.launch.py` 对齐。bringup 包内的旧示例，以及直接用 `gen3_7dof.yaml` 启动节点的默认名为 `/follow_joint_trajectory/follow_joint_trajectory`，两者不要混用。可查询实际接口：

```bash
ros2 action list -t
ros2 param get /kortex_driver trajectory_action_name
ros2 topic echo /joint_states --once
```

自定义 `joint_prefix` 后，SRDF、模型、控制器关节列表与驱动需要一并对齐。笛卡尔阻抗模式不执行 FollowJointTrajectory，应使用 ServoJ/ServoL 接口。

## 模型与配置

| 文件 | 职责 |
| --- | --- |
| `config/gen3.urdf.xacro` | 包含 description 的 `gen3_only.urdf`，并附加本包的 Mock ros2_control 描述 |
| `config/gen3.ros2_control.xacro` | `mock_components/GenericSystem`，用于假硬件路径；不是本仓库实机驱动 |
| `config/gen3.srdf` | `Gen3` 组、`base_link` → `bracelet_link` 运动链、碰撞忽略对和命名姿态 |
| `config/kinematics.yaml` | KDL 运动学配置 |
| `config/joint_limits.yaml` | 规划速度上限；默认速度/加速度缩放均为 0.1 |
| `config/moveit_controllers.yaml` | SimpleControllerManager 与 action 映射 |
| `config/pilz_cartesian_limits.yaml` | Pilz 笛卡尔规划限制 |
| `config/moveit.rviz` | RViz 配置 |
| `.setup_assistant` | 配置包生成信息 |

当前 MoveItConfigsBuilder 优先加载 `config/gen3.urdf.xacro`。仅把其中 ros2_control 标签作为 robot_description 传给 rsp/move_group，不会自动实例化硬件插件；插件由相应控制管理进程启动时使用。

SRDF 中 `Home` 是全零关节的命名目标，不是读取机械臂当前姿态，也不是默认安全回位指令。当前规划模型为裸臂，未包含阻抗模型中的夹爪与附加固定部件；实际使用夹爪或工具时需补充相应碰撞/工具模型。阻抗默认 `gen3_end_effector_link` 与规划链末端 `bracelet_link` 不是同一个 frame 名称。

## 其他 launch 的用途与限制

| 入口 | 用途 |
| --- | --- |
| `setup_assistant.launch.py` | 打开配置助手；重新生成配置时注意保留实机 action 映射 |
| `static_virtual_joint_tfs.launch.py` | 按 SRDF virtual joint 定义发布静态 TF；当前 SRDF 无 virtual joint |
| `warehouse_db.launch.py` | 可选数据库，需要对应 warehouse/MongoDB 环境 |
| `spawn_controllers.launch.py` | 为 ros2_control 生成 spawner，不用于直接 SDK 实机驱动 |
| `demo.launch.py` | 自动生成的假硬件/demo 汇总入口，会启动 ros2_control 和 spawner |

**当前仓库未提供 `config/ros2_controllers.yaml`**，而 Humble 的自动生成 demo 会引用它，因此不能把此 demo 当成已配置完整的假硬件方案，也不能把它当成实机一键启动。需要假硬件执行时应另行补齐 controller_manager 配置并单独验证；当前实机使用本页的四个入口。
