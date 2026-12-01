# 测试与验证

[文档索引](README.md) · [历史验证](validation/2026-11-19.md)

## 离线回归

从工作区根目录执行，测试本身不连接机械臂。先按[安装指南](getting-started.md)构建并 source 本工作区。

```bash
colcon test --packages-select kortex_bringup --event-handlers console_direct+
colcon test-result --test-result-base build/kortex_bringup --verbose
/usr/bin/python3 -m unittest discover -s kortex_bringup/test -p test_servoj_wrist.py
```

`colcon test` 完成不代表所有用例通过，检查 `colcon test-result` 的错误与失败统计。腕关节脚本的数学回归需要最后一条单独的 unittest 命令；它不会发送运动指令。

| 测试文件 | 主要覆盖 |
| --- | --- |
| `test_joint_model.cpp` | 初始角折叠、跨圈展开、有限关节等价角、虚拟限位 |
| `test_servoj.cpp` | 消息参数优先级、无效字段回退、连续目标、速度与位置限幅 |
| `test_trajectory.cpp` | 轨迹插值、时间和限位检查 |
| `test_cartesian_impedance_controller.cpp` | 七自由度约化模型、平衡点动力学、平移/旋转误差力矩 |
| `test_ee_force_estimator.cpp` | 正装重力、两种关节命名、URDF 质量守恒、静/动力学零外力、已知外力恢复、非法输入 |
| `test_cartesian_control.cpp` | FK/IK、多圈分支、近奇异/限位、超时保持、连续参考、速度限制、公式一致性、力矩/反馈检查及求解时间基准 |
| `test_ros_interfaces.py` | 全部自定义消息的 Python 原生类型支持加载 |
| `test_servoj_wrist.py` | 测试脚本轨迹、方向及速度约束 |

当前 36 个 C++ 用例加 1 个 ROS Python 加载用例由 colcon 运行；另有 4 个脚本 unittest。colcon 汇总还计入 CTest 套件记录，因此显示 44 项，不等于独立 GTest 用例数。

## 配置与模型检查

这些命令不启动驱动、不发送运动目标：

```bash
ros2 launch kortex_bringup kortex_driver.launch.py --show-args
ros2 interface show kortex_bringup/msg/ServoL
xacro "$(ros2 pkg prefix kortex_description)/share/kortex_description/robots/gen3.xacro" \
  dof:=7 vision:=false use_external_cable:=false > /tmp/kortex_gen3.urdf
```

MoveIt 配置可通过 `MoveItConfigsBuilder` 离线加载；模型入口和缺失依赖见[模型文档](../kortex_description/readme.md)及[MoveIt 文档](../kortex_moveit/README.md)。生成 URDF 并不验证真实硬件或完整仿真栈。

## 实机验证顺序

实机测试另行执行，离线回归不会自动启动机械臂。首先确认反馈、控制模式、关节/工具坐标系和当前姿态，再进行有限次数的小幅运动。

1. 位置模式：使用[腕关节脚本](../kortex_bringup/docs/servo-control.md)的小幅示例；验证话题参数优先级与停止后的行为。
2. ServoL：从新鲜当前末端位姿构造小幅目标，检查 FK 跟随误差、返回误差、`ik_hold_count` 及周期时间；再检查 ServoJ/ServoL 交接。
3. 阻抗模式：先记录启动保持段，再用稳定后的对应关节/位姿样本构造小幅目标和返回目标；观察故障、饱和及漂移。
4. 接口隔离：阻抗模式应无外部力矩服务/订阅，轨迹目标被拒绝，`control_mode` 参数修改被拒绝，`clear_error` 返回重启要求。
5. 正常退出并确认机械臂恢复状态。

`current_pose` 为 10 Hz 发布的 FK 缓存，不与每条 `/joint_states` 严格同步。不能混合启动切换前后的首批样本作为两个不同控制接口的返回目标。

## 如何记录结果

记录日期、代码提交、机械臂/主机环境、负载与模型、启动参数、目标幅度/频率、实测误差、周期统计、故障/饱和和测试是否完成。明确区分模型 FK 误差、外部测量误差及机械臂工具反馈；声学结论需要实际声压测量。

已完成的结果移至[带日期的记录](validation/2026-11-19.md)。故障检查的离线用例验证反馈/力矩处理，不代表已覆盖所有硬件故障和恢复场景。
