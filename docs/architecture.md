# 开发与架构

[文档索引](README.md) · [测试指南](testing.md)

## 实机数据流

```mermaid
flowchart LR
    A[应用 ServoJ / ServoL] --> B[kortex_driver 指令仲裁]
    M[MoveIt] -->|FollowJointTrajectory| B
    B -->|位置模式| P[ServoJ 或笛卡尔参考 + IK]
    B -->|阻抗模式| I[笛卡尔参考 + 原阻抗公式]
    P --> H[HardwareClient]
    I -->|max_effort 限幅| H
    H -->|BaseCyclic UDP| R[Gen3]
    R --> H
    H --> S[状态缓存与 ROS 发布]
```

速度模式和外部力矩模式分别从 `/speedj`、`/send_torque_rt` 读取目标，执行对应限幅及超时处理，再进入同一硬件通信层。

## 代码分工

| 文件或目录 | 职责 |
| --- | --- |
| `kortex_api/CMakeLists.txt` | 导出 SDK target、头文件及预编译库 |
| `kortex_bringup/src/hardware_client.cpp` | TCP/UDP 会话、周期交换、执行器模式、故障清除与退出 |
| `kortex_bringup/src/kortex_driver_node.cpp` | 参数、ROS 接口、模式生命周期、命令仲裁、周期线程、状态发布 |
| `joint_model.cpp` | 原始角转换、等价角、跨圈展开 |
| `servoj.cpp` | 字段默认值解析、连续关节参考及滤波 |
| `trajectory_sampler.cpp` | 轨迹准备和 Hermite 采样 |
| `cartesian_control.cpp` | 笛卡尔参考、模型 FK、近似 SRS 候选及真实 URDF 数值精修 |
| `arm_model.cpp` | 从 URDF 建立七自由度约化模型，正装重力固定为 `(0, 0, -9.81)` |
| `cartesian_impedance_controller.cpp` | 沿用参考包的阻抗、非线性动力学和零空间计算 |
| `ee_force_estimator.cpp`、`ee_force_estimator_node.cpp` | 用同一模型和关节力矩估计末端受力；不发送控制指令 |
| `include/kortex_bringup/cartesian_safety.hpp` | 阻抗反馈有效性与合成力矩限幅 |
| `kortex_moveit/config` | 规划模型、SRDF、运动学和 action 映射 |

表中未标包名的 `.cpp` 位于 `kortex_bringup/src/`。

## 线程与状态所有权

ROS 回调验证并复制命令到受锁保护的待处理槽。ServoJ 与 ServoL 使用同一序列，周期线程消费最新目标。状态发布从缓存读取，不在发布回调中求解 IK。

`CartesianControl` 在初始化后由周期线程使用，内部持有 Pinocchio 数据。位置 ServoL 使用可复制的参考状态：试算、IK、速度检查全部成功后提交；失败保持上一次关节命令和参考。

周期 UDP 指令由控制循环发送，**并非所有 Kortex 调用都在该线程**。连接/启动/退出和普通模式切换会调用 TCP 接口；普通模式还有专门的切换线程，服务也会发起故障清除等操作。修改时保留 TCP 互斥和模型数据所有权。

阻抗启动先初始化并预装合成力矩，再让周期线程持续运行，同时逐关节切入力矩模式。阻抗故障锁定后停止周期输出、尝试急停，保持 ROS 诊断可读。运行中不允许进入或离开阻抗模式。

## 扩展时的约束

`include/kortex_bringup/controller.hpp` 保留位置、速度、力矩接口和四种模式枚举；当前控制逻辑主要接在节点的模式分支，并不是一个自动加载插件的 controller_manager。

新增控制分支时需明确其启动/切换策略、接受的消息、停发行为、输入验证、输出限幅和故障恢复，再同步接口、参数与测试。不要在 1 kHz 路径引入远程 IK RPC；不要把近似解析候选跳过真实模型验算直接发送。

模型或工具变化需同时核对可视化、MoveIt、FK/IK、阻抗动力学和末端受力估计。`joint_prefix` 只影响对外关节名，不是靠 prefix 自动构建 TF 映射。阻抗模型使用 `gen3_joint_1..7`。受力估计接受 `joint_1..7` 或 `gen3_joint_1..7`。

末端受力估计是独立节点 `ee_force_estimator`。它只读 `/joint_states` 和 URDF，用 Pinocchio 的 RNEA 与末端雅可比估计 `tool_frame` 下的力旋量和力的范数。它不进入驱动的模式分支，也不向机械臂发送指令。

## 构建与来源

控制数学位于 `kortex_control` 与 `kortex_cartesian` 静态库；硬件可执行文件只在 Linux aarch64 构建。Kortex 的 protobuf 与 Python 消息扩展约束分别见 [SDK](../kortex_api/README.md)和[故障排查](troubleshooting.md)。

阻抗原公式保持在独立文件中，来源见 [NOTICE](../kortex_bringup/NOTICE)。本机参考目录 `/home/wheeltec/kira/kortex_ros2_api` 用于对照，不是当前包的运行时依赖。
