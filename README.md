# kortex_ros2

Kinova Gen3 7 自由度机械臂的 ROS 2 Humble 工作区。实机驱动通过 Kortex C++ API 的 TCP/UDP 会话直接控制机械臂；支持位置、速度、外部力矩和启动时选择的笛卡尔阻抗模式。

## 从这里开始

| 任务 | 文档 |
| --- | --- |
| 首次安装、编译、连接机械臂 | [安装与启动](docs/getting-started.md) |
| 使用 ServoJ、ServoL 或阻抗控制 | [驱动入口](kortex_bringup/README.md) |
| 查询话题、服务、action 与单位 | [接口参考](kortex_bringup/docs/interfaces.md) |
| 修改控制器参数 | [完整参数表](kortex_bringup/docs/parameters.md) |
| 使用 MoveIt 规划并执行 | [MoveIt 实机接入](kortex_moveit/README.md) |
| 选择 URDF、显示模型、核对坐标系 | [模型说明](kortex_description/readme.md) |
| 回归测试与问题定位 | [测试指南](docs/testing.md)、[故障排查](docs/troubleshooting.md) |
| 查看全部文档 | [文档索引](docs/README.md) |

## 仓库组成

| 包 | 职责 |
| --- | --- |
| [kortex_api](kortex_api/README.md) | 预编译 Kortex C++ API、Linux aarch64 静态库和随附 protobuf |
| [kortex_bringup](kortex_bringup/README.md) | 低层驱动、ServoJ/ServoL、混合 IK、笛卡尔阻抗、FollowJointTrajectory |
| [kortex_description](kortex_description/readme.md) | URDF/xacro、网格、关节限位与模型显示资源 |
| [kortex_moveit](kortex_moveit/README.md) | MoveIt 规划组、运动学、控制器映射与启动入口 |

当前实机驱动要求 **Gen3 7 自由度、Linux aarch64**，已在 Jetson / ROS 2 Humble 上验证。模型目录还保留 Gen3 6 自由度和 Gen3 Lite 资源，这不表示本驱动支持这些机械臂。其他平台会跳过硬件可执行文件；编译控制库和测试仍需 ROS 及 Pinocchio 依赖。

实机通信链路为：应用 → ROS 话题或 action → `kortex_driver` → Kortex API → 机械臂。MoveIt 通过同一个驱动的 action 执行轨迹。实机链路不启动 `ros2_control_node`；模型中保留的 ros2_control 配置及 MoveIt 自动生成的 demo 是另一条路径。

## 已编译工作区的快速启动

下面命令使用 Bash；首次使用先阅读[安装与启动](docs/getting-started.md)。

```bash
source /opt/ros/humble/setup.bash
cd /home/wheeltec/kira/kortex_ros2
source install/setup.bash
export ROS_LOCALHOST_ONLY=1
ros2 launch kortex_bringup kortex_driver.launch.py \
  robot_ip:=192.168.1.10 control_mode:=position
```

选择阻抗模式时，将启动参数设为 `control_mode:=cartesian_impedance`。模式在启动时确定；阻抗运行中不能切换，也不提供外部力矩接收接口。

**33 Hz 流式指令的推荐起点为 `dt=0.03`、`lookahead_time=0.1`、`gain=300`。话题中的有效正值逐字段优先，只有缺省或无效字段才使用驱动默认值。** 详见[ServoJ / ServoL](kortex_bringup/docs/servo-control.md)。

## 验证与来源

[2026-11-19 验证记录](docs/validation/2026-11-19.md)保留了离线测试、实机小幅运动结果和已知边界；单次测试不代表全工作空间精度或硬实时保证。

阻抗控制器与模型的本地来源见 [NOTICE](kortex_bringup/NOTICE) 和 [Apache-2.0 许可证](kortex_bringup/LICENSE-APACHE-2.0)。各包、上游资源和夹爪文件保留各自的许可证声明。[模型上游变更记录](kortex_description/CHANGELOG.rst)记录上游版本历史，不代替本仓库的验证记录。
