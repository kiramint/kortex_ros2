<!--
* KINOVA (R) KORTEX (TM)
*
* Copyright (c) 2018 Kinova inc. All rights reserved.
*
* This software may be modified and distributed
* under the terms of the BSD 3-Clause license.
*
* Refer to the LICENSE file for details.
*
* -->

# kortex_description

[仓库首页](../README.md) · [MoveIt](../kortex_moveit/README.md) · [驱动参数](../kortex_bringup/docs/parameters.md)

提供 URDF、xacro、STL/DAE 网格和模型显示资源。当前实机驱动验证的是 Gen3 7 自由度；保留的 Gen3 6 自由度、Gen3 Lite 和仿真配置不属于该驱动已验证范围。

## 选择模型

| 文件 | 关节与 frame | 用途与区别 |
| --- | --- | --- |
| `robots/gen3_only.urdf` | `joint_1..7`，`base_link`、`bracelet_link` | 裸臂固定模型，没有 ros2_control 标签；当前 MoveIt 的几何基础 |
| `robots/gen3.xacro` | 默认无前缀，允许 `prefix` | 当前通用 Gen3 入口；展开会包含 ros2_control 描述，但生成模型本身不会连接机械臂 |
| `robots/kinova.urdf.xacro` | 由 arm、prefix 等决定 | `view_robot.launch.py` 使用的通用入口；直接运行时显式传 `name`、`arm` |
| `robots/gen3_2f85.urdf` | `gen3_joint_1..7`，`gen3_base_link`、`gen3_end_effector_link` | 带夹爪及附加固定模型的快照，保留 ros2_control 标签及原关节类型 |
| `kortex_bringup/urdf/gen3_2f85.urdf`（另一包） | 与上述带前缀模型同类 | 驱动 FK/IK/阻抗实际默认读取的独立副本；非机械臂关节在 Pinocchio 中锁定 |

**同名 URDF 不代表同一个使用入口。** 修改 description 包内副本不会自动改变 bringup 包内的动力学模型。模型、工具、惯量或负载变化时需同步核对控制和规划配置。

## 关节限位与命名

当前 `gen3_only.urdf`、Gen3 7 自由度 arm xacro 和驱动参数采用：

| 关节 | 类型/控制范围 | 速度配置 |
| --- | --- | --- |
| 1、3 | revolute，±2π rad | 1.3963 rad/s |
| 5、7 | revolute，±2π rad | 1.2218 rad/s |
| 2 | revolute，±2.24 rad | 1.3963 rad/s |
| 4 | revolute，±2.57 rad | 1.3963 rad/s |
| 6 | revolute，±2.09 rad | 1.2218 rad/s |

Gen3 7 自由度的 1/3/5/7 关节无论 `use_external_cable` 是否为 true，都使用上述 revolute 范围。机械执行器零位仍是关节 0 rad，没有额外偏移；驱动反馈展开规则见[接口参考](../kortex_bringup/docs/interfaces.md)。

带前缀的两份 `gen3_2f85.urdf` 保留 continuous 关节 1/3/5/7，有限关节 2/4/6 的模型范围为 ±2.41/±2.66/±2.23 rad。当前混合 IK 使用**驱动传入的更窄限位**验解，不以这些 URDF 范围替代控制参数。不要把这份动力学模型直接当成当前 MoveIt 限位配置。

`joint_prefix` 只重命名驱动对外关节名，不会自动重命名模型或生成 TF。当前 MoveIt 使用无前缀模型，阻抗内部用 `gen3_` 模型名；ServoL 的 frame 必须匹配驱动 `base_frame`。驱动发布位姿消息，不负责发布两套命名之间的 TF。

## 展开模型

先 source 本工作区，确保 xacro 读取的是本仓库安装的文件：

```bash
ros2 pkg prefix kortex_description
xacro "$(ros2 pkg prefix kortex_description)/share/kortex_description/robots/gen3.xacro" \
  dof:=7 vision:=false use_external_cable:=false > /tmp/kortex_gen3.urdf
```

通用入口的等价示例：

```bash
xacro "$(ros2 pkg prefix kortex_description)/share/kortex_description/robots/kinova.urdf.xacro" \
  name:=gen3 arm:=gen3 dof:=7 > /tmp/kortex_kinova.urdf
```

带 Robotiq 2F-85 时，先安装并 source 外部 `robotiq_description`，再使用当前通用入口：

```bash
xacro "$(ros2 pkg prefix kortex_description)/share/kortex_description/robots/gen3.xacro" \
  dof:=7 gripper:=robotiq_2f_85 use_internal_bus_gripper_comm:=true \
  > /tmp/kortex_gen3_2f85.urdf
```

最后一条依赖外部夹爪包；2026-11-19 文档核对时，该包在目标主机上不可发现。既有固定 URDF 的动力学加载不依赖展开该 xacro，但显示网格仍可能需要外部资源。

## 独立模型显示

```bash
ros2 launch kortex_description view_robot.launch.py robot_type:=gen3 dof:=7
```

它启动 robot_state_publisher、joint_state_publisher_gui 和 RViz，不启动实机驱动。GUI 会发布示例关节状态，因此不要与实机 `/joint_states` 混用；实机显示使用 MoveIt 的 `rsp.launch.py` 和真实驱动反馈。

`view_robot.launch.py` 声明 `robot_type`、`gripper`、`dof` 三个参数。传夹爪时同样需要对应外部依赖。

## Xacro 参数范围

当前 `robots/gen3.xacro` 常用参数：`dof=7`、`vision=false`、`prefix=''`、`gripper=''`、`use_external_cable=false`、`use_fake_hardware=false`、`sim_gazebo=false`、`sim_isaac=false`、`initial_positions_file`。该 xacro 的 `robot_ip` 默认值是历史模型配置 `192.168.11.11`，不控制本仓库 `kortex_driver.launch.py` 的 `192.168.1.10`。

底层 `load_robot` 宏在 `robots/kortex_robot.xacro`：

| 参数组 | 参数 |
| --- | --- |
| 必填结构 | `parent`、origin 子块、`prefix`、`arm`、`gripper`、`gripper_joint_name`、`dof`、`vision` |
| 必填连接描述 | `robot_ip`、`username`、`password`、`port`、`port_realtime`、`session_inactivity_timeout_ms`、`connection_inactivity_timeout_ms` |
| 可选模型/仿真 | `use_fake_hardware`、`fake_sensor_commands`、`sim_gazebo`、`sim_isaac`、`isaac_joint_commands`、`isaac_joint_states`、`use_external_cable`、`initial_positions`、`moveit_active` |
| 可选夹爪 | `use_internal_bus_gripper_comm`、`gripper_max_velocity`、`gripper_max_force`、`gripper_com_port` |

这些是模型宏参数，不是驱动节点参数。当前 `load_robot` 不接受旧 `sim` 参数；保留的 `gen3_robotiq_2f_85.xacro` 等旧包装文件不可直接照旧 ROS 1 文档使用。上游 Gazebo/Isaac/ros2_control 资源保留在仓库，但本次未验证其完整启动链路。

## 来源

[CHANGELOG.rst](CHANGELOG.rst)保留上游版本历史。夹爪适配和许可证分别见 [2F-85](grippers/robotiq_2f_85/README.md)、[2F-140](grippers/robotiq_2f_140/README.md)。本地实机与控制器测试结果见[验证记录](../docs/validation/2026-11-19.md)。
