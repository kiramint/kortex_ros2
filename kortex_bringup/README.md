# kortex_bringup

Gen3 7 自由度低层 ROS 2 驱动。通过 Kortex TCP/UDP 会话直接控制机械臂，目标周期频率为 1 kHz；支持关节位置、关节速度、外部力矩、笛卡尔阻抗和 FollowJointTrajectory。

## 使用入口

| 内容 | 文档 |
| --- | --- |
| 模式选择、指令优先级、超时、故障恢复 | [控制模式](docs/control-modes.md) |
| 话题、服务、action、QoS 和单位 | [接口参考](docs/interfaces.md) |
| 全部驱动参数和配置优先级 | [参数参考](docs/parameters.md) |
| ServoJ 调参、ServoL、混合 IK 和阻抗 | [流式控制](docs/servo-control.md) |
| 由关节力矩估计末端受力 | [接口参考](docs/interfaces.md) 的末端受力估计 |

仓库级的安装、MoveIt、模型、测试及历史验证记录从仓库根目录 `README.md` 和 `docs/README.md` 进入。本包内 `docs/` 随构建安装到包的 share 目录，便于在目标机器查询控制接口。

## 启动

```bash
source /opt/ros/humble/setup.bash
cd /home/wheeltec/kira/kortex_ros2
source install/setup.bash
export ROS_LOCALHOST_ONLY=1
ros2 launch kortex_bringup kortex_driver.launch.py \
  robot_ip:=192.168.1.10 control_mode:=position
```

阻抗模式使用 `control_mode:=cartesian_impedance`，速度模式使用 `control_mode:=velocity`。同一时刻整臂只有一种控制模式。阻抗只在启动时选择，运行中不提供 `/enable_torque_receiver` 服务或 `/send_torque_rt` 订阅。

## 常用约定

- 默认 `/joint_states` 为 `joint_1..joint_7`，位置单位为 rad；`/robot_states.position` 是原始执行器角度，单位为度。
- **33 Hz ServoJ 推荐：`dt=0.03`、`lookahead_time=0.1`、`gain=300`。** 话题中有限且大于零的字段逐字段优先，缺省或无效字段才使用驱动默认值。
- ServoL 在位置模式中经过本地混合 IK 生成关节位置；在阻抗模式中直接更新笛卡尔参考。阻抗 ServoJ 经 FK 更新末端目标，不改变启动时的零空间姿态。
- 当前 launch 的轨迹 action 为 `/kortex_controller/follow_joint_trajectory`，与 `kortex_moveit` 的控制器配置一致。
- 正常退出尝试恢复位置模式和单层伺服；阻抗故障锁定后需要重启。

先读取当前反馈，再据此构造运动目标：

```bash
ros2 topic echo /joint_states --once
ros2 topic echo /kortex_driver/current_pose --once
ros2 topic echo /kortex_driver/diagnostics --once
```

## 控制器来源

阻抗计算和模型来自本机已测试的 `kortex_ros2_api/kortex_bringup_api`，保留原计算公式；本包补充启动模式隔离、流式参考、IK、力矩限幅和诊断。来源说明见 [NOTICE](NOTICE)，相应许可证见 [LICENSE-APACHE-2.0](LICENSE-APACHE-2.0)。
