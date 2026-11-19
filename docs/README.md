# 文档索引

[返回仓库首页](../README.md)

## 按使用顺序阅读

1. [安装与启动](getting-started.md)：环境、依赖、编译、网络、启动与退出。
2. [驱动入口](../kortex_bringup/README.md)：控制能力及常用操作。
3. [控制模式与故障行为](../kortex_bringup/docs/control-modes.md)：模式选择、指令互斥、超时和恢复。
4. [ServoJ / ServoL](../kortex_bringup/docs/servo-control.md)：消息、参数优先级、滤波、FK 与 IK。
5. [MoveIt 接入](../kortex_moveit/README.md)：实机 action 对接和自动生成 demo 的边界。
6. [测试指南](testing.md)与[故障排查](troubleshooting.md)。

## 参考资料

| 内容 | 维护位置 |
| --- | --- |
| ROS 接口、QoS、单位、状态字段 | [接口参考](../kortex_bringup/docs/interfaces.md) |
| 全部 40 个驱动参数、launch 与 YAML 差异 | [参数参考](../kortex_bringup/docs/parameters.md) |
| 模型文件、关节名、坐标系、xacro 入口 | [kortex_description](../kortex_description/readme.md) |
| SDK 链接、架构限制、protobuf | [kortex_api](../kortex_api/README.md) |
| 代码分工、线程、控制数据流 | [开发与架构](architecture.md) |
| 历史测试数据 | [2026-11-19 验证记录](validation/2026-11-19.md) |

## 文档维护约定

参数默认值以当前 `kortex_driver.launch.py` 和节点声明为依据；参数表集中维护，其他文档只保留必要的常用值。接口名称以默认节点名 `kortex_driver`、无额外命名空间的启动方式为准。命令示例使用 Bash；路径中的工作区位置可替换。

更新控制行为时同步更新模式表、接口表和相关参数说明；新增测试结果放入带日期的验证记录，区分离线检查、实机测量和未覆盖的场景。上游 CHANGELOG、许可证和来源说明保留原有职责。
