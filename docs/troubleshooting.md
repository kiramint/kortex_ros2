# 故障排查

[文档索引](README.md) · [接口参考](../kortex_bringup/docs/interfaces.md)

## 看不到话题或加载了旧模型

在相关终端检查工作区 source 顺序、`ROS_LOCALHOST_ONLY` 和 `ROS_DOMAIN_ID` 是否一致，再检查：

```bash
ros2 pkg prefix kortex_bringup
ros2 pkg prefix kortex_description
ros2 node list
ros2 topic list -t
```

包路径应指向本工作区。修改发现范围后执行 `ros2 daemon stop`。本机调试通常使用 `ROS_LOCALHOST_ONLY=1`，跨主机时需统一调整。模型和 launch 修改后需要重新构建，单独 source 不会复制新文件到 `install/`。

## YAML 改了，但运行值没变

当前 launch 在 YAML 后再次显式传入参数字典，字典优先。修改 launch 中的对应值并重新构建，或直接运行节点加载参数文件。只有 `robot_ip` 与 `control_mode` 是 launch 命令行参数，其余同名 `xxx:=...` 不能据此认为有效。

```bash
ros2 param get /kortex_driver servoj_gain
ros2 param get /kortex_driver trajectory_action_name
```

驱动在启动时缓存参数。旧参数的在线设置可能返回成功，却不改变控制逻辑；新参数与模式直接只读。还要检查 Servo 消息自身的有效字段是否覆盖了默认值。

## ServoL Python 消息加载失败

若出现缺少 `create_ros_message_msg__msg__servo_l` 等错误，可能加载了旧生成模块。先 source 本工作区，再运行：

```bash
/usr/bin/python3 kortex_bringup/test/test_ros_interfaces.py
```

本仓库已调整 CMake 顺序：先生成 ROS 消息，再加载 Pinocchio，避免其 eigenpy 依赖改写 Python 扩展后缀。重新构建后仍有错误时，检查旧缓存是否绑定 Conda 的 Python、include 和 library；明确指定系统 Python，并按本机实际路径更新旧缓存后再构建。Humble / Ubuntu aarch64 环境示例：

```bash
colcon build --packages-select kortex_bringup --cmake-args \
  -DPYTHON_EXECUTABLE=/usr/bin/python3 \
  -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DPYTHON_INCLUDE_DIR=/usr/include/python3.10 \
  -DPYTHON_LIBRARY=/usr/lib/aarch64-linux-gnu/libpython3.10.so
source install/setup.bash
```

这里的 library 路径仅适用于上述架构。不要通过覆盖系统库来处理多个 overlay 或 Python 环境混用。

## 驱动连接失败或启动后没有反馈

核对机械臂地址而不是 SSH 主机地址，检查 TCP 10000、UDP 10001 的可达性、登录信息，以及是否有另一驱动占用机械臂。查看终端启动错误；关节数量、数组长度、模型、控制 frame 和非法参数会在启动阶段触发检查。

阻抗启动可能因设备故障失败；`impedance_clear_faults_on_startup` 决定是否在启动时尝试清除。先处理实际故障，再重启，不要依赖重复启动解决持续硬件问题。

## ServoJ / ServoL 没有动作

读取 `/robot_states.control_mode`，确认当前模式接收该话题、没有正在执行的轨迹，也没有锁定故障。核对七关节数组顺序或 ServoL 的 frame 与四元数。停止发包后继续保持最后目标属于设计行为。

若位置模式 ServoL 的 `ik_hold_count` 持续增长，检查目标可达性、限位、当前模型以及 `ik_timeout`；失败时驱动保持旧参考。调大预算会占用更多周期时间，不能当作解决几何不可达性的办法。

电机声音或滞后需要结合运动轨迹和反馈判断。先使用 33 Hz 的 `0.03 / 0.1 / 300` 起点，详见[流式控制](../kortex_bringup/docs/servo-control.md)；软件仿真不能证明声压改善。

## 阻抗模式下服务不存在或 clear_error 返回失败

这是模式隔离行为：不创建 `/enable_torque_receiver` 与 `/send_torque_rt` 订阅。故障锁定后先查看 `/kortex_driver/diagnostics`，排除原因，再重启采集新的参考。`/clear_error` 不会让当前阻抗进程恢复力矩输出。

## MoveIt 能规划但不能执行

确认驱动处于位置模式，并对照实际 action：

```bash
ros2 action list -t
ros2 param get /kortex_driver trajectory_action_name
ros2 topic echo /joint_states --once
```

当前 launch 和 `kortex_moveit` 使用 `/kortex_controller/follow_joint_trajectory`；直接 YAML 运行驱动的默认名不同。还要核对 joint prefix、七个 joint 名称和反馈新鲜度。

不要用自动生成的 `demo.launch.py` 代替实机启动。它会启动 ros2_control 和 spawner，且当前缺少 `kortex_moveit/config/ros2_controllers.yaml`。实机按[MoveIt 文档](../kortex_moveit/README.md)分别启动驱动、rsp、move_group 和 RViz。

## 模型或夹爪 xacro 报错

`robotiq_description` 是外部依赖，仓库内的夹爪宏是适配层。旧 `gen3_robotiq_2f_85.xacro` 使用当前宏不接受的 `sim` 参数；使用[模型文档](../kortex_description/readme.md)列出的当前入口。`kinova.urdf.xacro` 直接展开时显式传 `name` 和 `arm`。

已有的固定阻抗 URDF 可以加载动力学，并不说明 RViz 所需的所有外部网格包也已安装。
