# 安装与启动

[文档索引](README.md) · [驱动说明](../kortex_bringup/README.md)

## 环境与依赖

当前验证环境为 Ubuntu / ROS 2 Humble / Jetson aarch64。仓库附带的 Kortex 静态库仅用于 Linux aarch64；`kortex_bringup` 在其他平台跳过硬件驱动可执行文件。

| 用途 | 依赖 |
| --- | --- |
| 构建 | CMake、编译器、colcon、ament、rosidl |
| 驱动 | rclcpp/rclcpp_action、control_msgs、sensor_msgs、std_srvs、geometry_msgs、diagnostic_msgs、ament_index_cpp 等，详见包清单 |
| 笛卡尔计算 | Pinocchio 及其依赖；位置模式也会初始化模型，因此不能省略 |
| Python 接口与测试脚本 | ROS Humble 对应的系统 Python 3.10、rclpy、生成的消息模块 |
| 模型显示 | xacro、robot_state_publisher、joint_state_publisher_gui、RViz |
| MoveIt | moveit_configs_utils、move_group、规划器、运动学插件、SimpleControllerManager、RViz 插件 |
| Robotiq xacro | 外部 `robotiq_description` 包；本仓库没有附带该包 |

依赖清单在各包 `package.xml` 中。可先用 `rosdep check --from-paths kortex_api kortex_bringup kortex_description kortex_moveit --ignore-src` 检查。`kortex_description` 还保留上游仿真和 ros2_control 插件依赖；其安装范围与只使用当前实机驱动不同，见[模型说明](../kortex_description/readme.md)。

## 编译

以下命令在 Bash 中执行。若日常使用 Zsh，可先进入 `bash`，或改用对应的 `setup.zsh`。使用系统 Python，避免混入 Conda 的消息扩展和运行库。

```bash
source /opt/ros/humble/setup.bash
cd /home/wheeltec/kira/kortex_ros2
colcon build --packages-select kortex_api kortex_bringup kortex_description kortex_moveit \
  --cmake-args -DBUILD_TESTING=ON \
  -DPYTHON_EXECUTABLE=/usr/bin/python3 \
  -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

只构建实机驱动与模型时，可从上述包列表去掉 `kortex_moveit`。已有工作区只修改驱动包时使用 `--packages-select kortex_bringup`。

本仓库启动的是 `install/` 中的文件。修改源码下的 launch、YAML、URDF 或文档后重新构建对应包，再 source 安装环境；不要把修改 `install/` 当成永久配置。

确认包来源：

```bash
ros2 pkg prefix kortex_bringup
ros2 pkg prefix kortex_description
ros2 interface show kortex_bringup/msg/ServoL
```

路径应指向本工作区，避免读到其他 overlay 的旧模型或消息。若已有 CMake 缓存绑定了 Conda Python，按[故障排查](troubleshooting.md)处理。

## 网络与 ROS 发现

| 地址/端口 | 当前用途 |
| --- | --- |
| `192.168.20.4` | 当前 Jetson 主机的 SSH 地址，不是默认机械臂地址 |
| `192.168.1.10` | launch 默认机械臂地址，可通过 `robot_ip:=...` 修改 |
| TCP `10000` | 会话、配置及服务调用 |
| UDP `10001` | 低层周期指令与反馈，独立建立 Kortex 会话 |

驱动主机需要能够访问机械臂两个端口。同一机械臂只运行一个低层控制驱动。

本机多终端调试统一使用：

```bash
export ROS_LOCALHOST_ONLY=1
```

所有 ROS 终端还应使用一致的 `ROS_DOMAIN_ID`。跨主机发现时统一调整 `ROS_LOCALHOST_ONLY` 和网络配置；该变量影响 ROS 发现，不改变驱动访问机械臂的 TCP/UDP 地址。改变发现配置后执行 `ros2 daemon stop` 再查询。

## 启动驱动

每个新终端先 source ROS 和本工作区。启动位置模式：

```bash
ros2 launch kortex_bringup kortex_driver.launch.py \
  robot_ip:=192.168.1.10 control_mode:=position
```

速度和阻抗模式分别使用 `control_mode:=velocity`、`control_mode:=cartesian_impedance`。外部 `torque` 不是 launch 的可选值；通过普通模式下的服务切换，见[控制模式](../kortex_bringup/docs/control-modes.md)。

launch 只声明 `robot_ip` 和 `control_mode` 两个命令行参数。其余 38 个驱动参数在 launch 的 `Node(parameters=...)` 中列出，需要在那里修改，或使用自定义参数文件直接运行节点。详细规则见[参数参考](../kortex_bringup/docs/parameters.md)。

在另一个终端检查反馈：

```bash
ros2 topic echo /robot_states --once
ros2 topic echo /joint_states --once
ros2 topic echo /kortex_driver/diagnostics --once
ros2 topic echo /kortex_driver/current_pose --once
ros2 action list -t
```

## 退出和后续操作

正常 Ctrl-C 退出时，驱动停止周期线程并尝试恢复执行器位置模式和 `SINGLE_LEVEL_SERVOING`。底层 SDK 调用失败时不能仅凭进程退出推断硬件已恢复；检查机械臂状态后再使用 Web 或手柄。

阻抗模式故障被锁定，需要排除原因后重启；`/clear_error` 不会在运行中恢复阻抗。日常控制见[ServoJ / ServoL](../kortex_bringup/docs/servo-control.md)，规划执行见[MoveIt](../kortex_moveit/README.md)，测试见[测试指南](testing.md)。
