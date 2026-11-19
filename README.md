# kortex_ros2

Kinova Gen3 的 ROS 2 Humble 工作区。低层驱动通过 Kortex C++ API 与机械臂通信，不使用 ros2_control。

| 包 | 内容 |
| --- | --- |
| `kortex_api` | Kortex C++ API 2.8.0 头文件和 Linux aarch64 静态库。库内已包含 protobuf 3.5.1，不要再链接系统 protobuf。 |
| `kortex_bringup` | 1 kHz 驱动、ServoJ、FollowJointTrajectory、启动文件和参数。 |
| `kortex_description` | URDF、网格和 xacro。Gen3 7 自由度的关节限位见该包的 `readme.md`。 |

驱动只在 Linux aarch64 上链接。关节展开、ServoJ 和轨迹采样没有 Kortex 依赖，单元测试可以在其他平台编译。

接口、角度约定和启动方法写在 [kortex_bringup/README.md](kortex_bringup/README.md)。

## 编译

在 Jetson 上：

```bash
source /opt/ros/humble/setup.bash
cd /home/wheeltec/kira/kortex_ros2
colcon build --packages-select kortex_api kortex_bringup kortex_description
source install/setup.bash
```

单元测试不连接机械臂：

```bash
colcon test --packages-select kortex_bringup --event-handlers console_direct+
```

也可以直接运行 `build/kortex_bringup/test_joint_model`、`test_servoj` 和 `test_trajectory`。
