# ServoJ、ServoL 与笛卡尔阻抗

[驱动入口](../README.md) · [控制模式](control-modes.md) · [消息接口](interfaces.md) · [参数](parameters.md)

## 参数选择

**33 Hz 指令频率下，推荐起点为 `dt=0.03 s`、`lookahead_time=0.1 s`、`gain=300`。**

三项字段独立解析：话题字段有限且大于零时直接使用；未填写（ROS 消息值为 0）、小于等于零或非有限值时才回退对应的 `servoj_*` 或 `servol_*` 默认值。例如消息 `dt=0.02, lookahead_time=0, gain=500` 配合当前默认参数，实际使用 `0.02, 0.1, 500`。

`dt` 是目标插值时间，通常接近消息发布周期，不是 1 ms 的驱动循环周期。滤波时间常数为：

```text
tau = max(lookahead_time × 300 / gain, 0.0001 s)
```

增大 lookahead 或减小 gain 会增加平滑程度和跟随滞后。这里的 gain 是软件滤波增益，不是电机内部增益，也不是阻抗刚度。需要更柔和时可从 `0.15 / 300` 或 `0.1 / 200` 逐项比较；二者时间常数约为 0.15 s。每次只改变一个量，结合跟随误差判断。

## 位置模式 ServoJ

输入为七个展开后的关节位置，单位 rad。新目标从上一段当前的插值参考继续，再进行一阶滤波、关节速度限幅和位置限幅。不能每包从滞后的滤波输出重新起步，否则会在收包频率上产生速度脉动。

停止发送后继续收敛并保持最后目标。该接口是驱动自行实现的离散控制器，不是 Kortex 原生 ServoJ 命令。

## 位置模式 ServoL

ServoL 输入为 `base_frame` 中 `control_frame` 的目标位姿，位置为米、姿态为四元数。平移线性插值、旋转使用最短四元数插值，再进行同样的时间常数平滑；重新指定目标时保留插值和滤波状态。

每周期先尝试以上一关节参考为初值进行数值求解；必要时生成近似 SRS 解析候选，再针对真实 URDF 的偏置精修。解析候选不能直接发送给机械臂。最终解检查实际 FK 误差及关节限位，连续旋转关节选择靠近上一参考的多圈等价角。

若某关节会超过速度上限，统一放慢本次笛卡尔推进；无解、超时或未能满足限速时，保持上一有效关节指令和笛卡尔参考。该接口不做碰撞规划，也不保证跨越奇异位形或绕过不可达区域。

## 阻抗模式

启动后保存当前末端位姿和零空间姿态。ServoL 更新笛卡尔目标；ServoJ 先将其七关节目标经 FK 转为末端目标，随后进入同一个笛卡尔参考生成器。ServoJ 消息解析后的参数继续生效，不会再被 `servol_*` 默认值覆盖。

控制器计算笛卡尔弹簧阻尼、非线性动力学补偿和零空间姿态控制，合成后按 `max_effort` 限幅。ServoJ 不改变零空间参考，因此“发送某组关节角”在此模式表示到达其末端位姿，不表示逐个到达那组角度。

阻抗输出已经包含模型动力学补偿，不应再叠加一份重力补偿。模型、实际负载、摩擦及增益都会影响静态位置误差；不能把位置模式的跟随精度直接套用到柔顺控制。

## 发布目标之前

读取最新关节和末端反馈，明确当前控制模式：

```bash
ros2 topic echo /robot_states --once
ros2 topic echo /joint_states --once
ros2 topic echo /kortex_driver/current_pose --once
ros2 interface show kortex_bringup/msg/ServoL
```

全零位置不是“保持当前位置”。ServoL 的 frame 留空或使用配置的 `base_frame`；不接收其他坐标系下未经转换的位姿。以下仅为消息格式模板，先替换实际位姿后再发布：

```text
header: {frame_id: gen3_base_link}
pose:
  position: {x: X, y: Y, z: Z}
  orientation: {x: QX, y: QY, z: QZ, w: QW}
dt: 0.03
lookahead_time: 0.1
gain: 300.0
```

ServoJ 与 ServoL 按接收顺序共用最新目标，轨迹执行中均被丢弃。使用位置、末端和诊断反馈判断运动结果，不要仅凭已成功 publish 判断机械臂执行成功。

## 腕关节往返脚本

已安装的脚本只用于**位置模式**，从当前关节姿态开始，令 joint_5/6/7 同时往返，其余关节保持。可用以下小幅、有限次数的命令检查：

```bash
ros2 run kortex_bringup servoj_wrist_reciprocate.py \
  --rate 33 --dt 0.03 --lookahead-time 0.1 --gain 300 \
  --stroke-deg 5 --period 4 --cycles 2
```

源码运行方式为 `/usr/bin/python3 kortex_bringup/scripts/servoj_wrist_reciprocate.py`（在工作区根目录），参数相同。

| 选项 | 默认值 | 含义 |
| --- | --- | --- |
| `--rate` | `33` | 发布频率 Hz |
| `--stroke-deg` | `30` | 单向行程，度；按请求正负方向运行，余量不足时缩小行程 |
| `--period` | `2` | 一次往返的秒数 |
| `--profile` | `cosine` | 余弦轨迹；`triangle` 用于复现三角目标 |
| `--dt` | `1/rate` | 消息 dt；显式设 0 可验证驱动回退默认值 |
| `--lookahead-time` | `0` | 消息字段，默认使用驱动值 |
| `--gain` | `0` | 消息字段，默认使用驱动值 |
| `--cycles` | `0` | 0 表示持续运行，正值限制往返圈数 |
| `--return-sec` | `1.5` | 正常结束或第一次 Ctrl-C 后平滑返回时间 |
| `--settle-sec` | `1` | 返回后保持时间 |

脚本检查速度上限、反馈新鲜度、位置模式和执行器故障。异常时停止发包，不保证完成返回；正常返回后报告相对起点的实测关节误差。无参数启动会使用 30° 行程并持续往返。
