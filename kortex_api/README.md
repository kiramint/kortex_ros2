# kortex_api

[仓库首页](../README.md) · [构建指南](../docs/getting-started.md)

该包把仓库附带的 Kortex C++ API 头文件与预编译静态库导出为 ament/CMake target，供 `kortex_bringup` 链接。它不提供 ROS 节点，也不生成控制话题。

## 文件和目标

| 位置 | 内容 |
| --- | --- |
| `include/client` | Router、Session、TCP/UDP Transport 等客户端类型 |
| `include/client_stubs` | Base、BaseCyclic、ActuatorConfig 等 RPC 客户端 |
| `include/messages` | 随 SDK 附带的消息头文件 |
| `include/google/protobuf` | 随附 protobuf 头文件 |
| `lib/release/libKortexApiCpp.a` | 当前 CMake 实际链接并安装的静态库 |
| `lib/release/libKortexApiCpp_without_protobuf.a` | 保留的另一库文件；当前 target 不选择它 |

导出的 target 为 `kortex_api::kortex_api`，包含头文件搜索路径、`_OS_UNIX`、静态库和 `Threads::Threads`。使用方式：

```cmake
find_package(kortex_api REQUIRED)
target_link_libraries(your_target kortex_api::kortex_api)
```

## 平台与 protobuf

附带库为 Linux aarch64。`kortex_bringup` 按平台条件跳过不兼容主机上的硬件可执行文件；这不会把 SDK 自动转换成其他架构。

当前构建注释标注 SDK 为 2.8.0，使用的归档包含 protobuf 3.5.1。**使用此 target 时不要再链接系统 protobuf。** 更换 SDK 时需要成套核对库、消息和头文件，不能只替换某一个 include 目录。

`package.xml` 中包版本为 `0.0.0`，不是 SDK 版本；`include/client/version.h` 保留 `1.1.6.0` 历史宏，也不能据此认定整个归档的发布版本一致。版本标记与实际二进制兼容性需区分。

## 与驱动的关系

`HardwareClient` 分别建立 TCP 和 UDP 会话；TCP 用于配置，UDP 用于周期交换。周期命令、模式隔离和控制算法位于 `kortex_bringup`，不在此包实现。

第三方头文件、归档及原版权声明保持原样。升级或更换 SDK 后至少重新构建驱动并验证启动/退出、周期反馈和模式切换，参见[测试指南](../docs/testing.md)。
