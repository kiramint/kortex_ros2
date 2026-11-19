# Robotiq 2F-140 模型适配

[返回模型文档](../../readme.md)

本目录的 `urdf/robotiq_2f_140_macro.xacro` 包装外部 `robotiq_description` 的 `robotiq_2f_140_macro.urdf.xacro`。需要先安装并 source 该外部包；本目录不是完整夹爪网格与控制驱动。

夹爪资源来自 PickNik Robotics 维护的 ros2_robotiq_gripper 项目。原许可证保留在 [LICENSE](LICENSE)。通过通用 Gen3 xacro 选择 `gripper:=robotiq_2f_140`，完整用法和当前依赖状态见模型文档。

`use_internal_bus_gripper_comm` 与仿真选项决定模型是否附加夹爪 ros2_control 描述。当前 `kortex_bringup` 只控制七个机械臂关节，不因此自动提供夹爪控制接口。
