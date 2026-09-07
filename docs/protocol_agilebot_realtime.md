# Agilebot / JBT 实时轨迹协议

> **本文定位：** 已接入的线协议。C++ 客户端在 `include/microi_mpc/transport/`。阅读地图见 [README.md](README.md)。  
> 目标机型：JBT（Agilebot GBT）C12A  
> Proto 真源：[`proto/agilebot/motion_trajectory.proto`](../proto/agilebot/motion_trajectory.proto)  
> Python 参考：[`archive/JBT_realtime.py`](../archive/JBT_realtime.py)（SDK 拷贝）  
> 版权：协议定义来自 Agilebot IR.A SDK（© Agilebot Robotics Ltd.）

本文描述 MicroiMPC 将要对接的 **Agilebot 实时轨迹** 线协议。官方 SDK 是 Python；线协议与语言无关，本库在 C++ RT 环中实现客户端。

---

## 1. 通道总览

```text
PC / MicroiMPC                              Controller
────────────────                               ──────────
TCP      IP:5604       ── TrajectorySegment ►  ACK{seq}
UDP      :5605         ◄─ FeedbackJointState   (bind 0.0.0.0:5605)
NNG REQ  ws://IP:5600  ── RPC ──►              可选：enter / FIFO / getJoints
```

| 端口 | 传输 | 用途 |
| --- | --- | --- |
| **5604** | TCP（`TCP_NODELAY`） | 实时轨迹段下发（默认发送路径） |
| **5605** | UDP | 关节反馈流（本机 bind `INADDR_ANY` + 收） |
| **5600** | NNG / nanomsg `Req0` over `ws://` | 可选 RPC。官方文件播放器不用这个口 |

默认 `AgilebotClientConfig::use_rpc = false`：只开 :5604 / :5605，和柜上 `trajectory_control_tcp` 一样。`use_rpc=true` 才拨 `ws://IP:5600`。

GBT 柜端轨迹采样固定为 **1 ms**（`kAgilebotSamplePeriodSeconds`），不支持 2–4 ms 轨迹。一包默认 **16 点**（`kAgilebotPointsPerSegment`），合 **16 ms 播放**。ACK 表示这段已入队，发送是 ACK 驱动，不按 16 ms 墙钟休眠。FIFO / `cache_frame` 约 1–10，只在开 RPC 时能设。QP 无法在 1 ms 内完成，因此柜上 Regulate 每 16 ms 求一次 QP，再把该窗的常 jerk 三次多项式按 1 ms 求值。

---

## 2. 会话流程（默认：TCP-only）

柜上文件播放器只走这条。首包必须是调用方给出的 **command**（`START` / `--start`），不要从伺服猜。

```text
1. （可选）UDP bind 0.0.0.0:5605
2. 预热一个 16 ms 窗口的 computeStep（CBF / OSQP），再 reset 回起点
3. TCP connect :5604（不要在预览窗口开着时先连）
4. 握手：当前 command × 16（seq 0，1 ms 点），等 ACK{0}
   batch 模式强制要有这一步：seq 0 占住 1 ms 时间轴的头 16 个采样
5. 周期（ACK 驱动，不睡 1/16 ms）:
   快照段末 (q,v,a) → 16 ms computeStep 得本窗常 jerk
   → 从段末状态求值 t=1…16 ms 的 16 帧（带解析 v,a）
   → 发前门禁：1 ms 有限差分限幅。碰撞只在 QP 结点 CBF；1 ms 点默认不查
     （`cbf_check_stride=0`；`>0` 才做离线诊断）
   → 一包 TCP → 等 ACK{seq} → 把第 16 帧完整状态写回估计器
   点上的 time_from_start = (seq·16 + i) · 1 ms（名义采样，不是墙钟）
   任一步失败：回滚到快照，发二类停止，返回
6. 收尾段 last_fragment=1，不等 ACK，但留够播放时间再断（drain）：ACK 表示**入队**不是播完，发最后一包时上一段可能还没播，只留一窗会掐掉最后的 1 ms 点、柜端报 `Motion-2008` / `Servo-2024`。`RealtimeLoop` 开反馈（`use_feedback`）时盯 UDP `FeedbackJointState.time_stamp`，轨迹时间越过最后一个发出的采样即证明播完、提前结束；无反馈时按 `drain_after_last_s`（默认 60 ms ≈ 上一段 + 本段 + 余量）计时等满。故障才发二类 stop（长度前缀 -1）
```

柜子只接受 **1 ms** 轨迹采样。把点间隔写成 2–4 ms 或一个整包周期都不会按原轨迹播放，可能触发 `Motion-2008` / `Servo-2024`。协议里没有单独的 dt 字段，周期由相邻 `time_from_start` 隐含。FIFO 计的是**段**数，不是每包点数；`FIFO=1` 也可以一包 16 点，所以示例不再自动把它改成 4。

ACK 表示这段已入队。队列满时健康的柜子也可能压着 ACK 直到腾出槽位，所以 `ack_timeout_s` 低于一个播放窗会误杀正常会话；示例给 0.15 s。启动时 `startup_hold_segments` 个静止包先连续写入 TCP、再依次收 ACK（Python 上柜示例默认 1 包，即 16 ms），避免首个 ACK 或首轮在线计算让 FIFO 见底；`before_send` 用于把开轨迹控制推迟到场景加载和 solver warmup 之后。真正判断后续喂不喂得上的是 `RealtimeLoopConfig::segment_wall_budget_s`：它只算**除 ACK 等待以外**的活（`computeStep` + 填充 + 门禁），默认一个 16 ms 播放窗，连续超预算就停并报欠速风险。

`enter` / `exit` / FIFO / `getJointsFeedBack` 都不走。`use_rpc=true` 才是 §5 的 NNG 会话，只作兼容模式保留。

---

## 3. TCP:5604 帧格式

与 SDK `TCPSocket._send` 一致：

| 字段 | 编码 |
| --- | --- |
| 长度前缀 | 正常包：`uint32` **网络字节序**（`!I`）= protobuf 字节数 |
| | 二类停止：`int32` 小端 `-1`（`struct.pack('i', -1)`）+ 空/停止段 payload |
| 负载 | `TrajectorySegment.SerializeToString()` |

应答：UTF-8 文本

- 正常：`ACK{seq}`（`seq` 为该段 `TrajectorySegment.seq`）
- 停止：`ACK`

### 3.1 `TrajectorySegment` 要点

见 proto。柜上每段默认 **16 个 1 ms 点**（`total_points=16`），`seq` 按段递增，一段一个 ACK。单测 / dry-run 可走 `points_per_segment=1`，但 GBT 真机仍要求相邻轨迹点为 1 ms。`last_fragment=1` 表示整条轨迹结束（最后一包不等 ACK）。

`TrajectoryPoint` 字段（各 `TrajDoubleList`，C12A 为 6 轴）：

- `position_list` — 必需（关节位置；MicroiMPC 库内为 **rad**，与 URDF / Agilebot 约定对齐核对）
- `velocity_list` / `acceleration_list` — 填 MIR **自己规划的**瞬时状态，不是位置的后向差分。
  后向差分比真实导数滞后约半个采样，把它写上线就等于在段接缝处丢掉下一窗必须接续的边界状态。
   安全判定以 command 位置的 1 ms 差分为准（见 §2）。
- `effort_list` / `signal_list` — 可按控制器要求填 0 或省略语义需实测
- `time_from_start` — 相对轨迹起点；本库填 `(seq·N + i) · 1 ms`，不用墙钟 elapsed
- `trajectory_time_stamp` — 整段轨迹起始墙钟（本库目前发 0）

### 3.2 二类停止（SDK `stop_trajectory_control`）

- 长度前缀为 `-1`（signed int32）
- `TrajectorySegment`：空 `point_list`，`total_points=0`，`seq=0`，`last_fragment=0`，时间戳 0
- 期望应答：`ACK`

---

## 4. UDP:5605 反馈

默认：本机 bind `0.0.0.0:5605`（`INADDR_ANY`），非阻塞收 `FeedbackJointState`。官方文件播放器也是这样，不发 subscribe RPC。

`use_rpc=true` 时额外走 RPC：`SET_SUBSCRIBE_JOINT_PARAMS`，`data = "1 <client_ipv4>"` 开始；`"0 <client_ipv4>"` 结束。

`FeedbackJointState`：`position_list` / `velocity_list` / `acceleration_list`（SDK 注释为力矩）+ `time_stamp`。

---

## 5. 控制 RPC（NNG :5600，可选）

默认发送路径不拨这个口。`AgilebotClientConfig::use_rpc = true` 才连 `ws://IP:5600`。连接：`pynng.Req0.dial("ws://{ip}:5600")`。先拉 RPC 表（hash），再按 method 名发请求。

| 逻辑名 | method 字符串 | 请求体 | 响应体 |
| --- | --- | --- | --- |
| Enter | `rpc_motion_control_axis_group_enterTrajectoryControl` | `RequestMessageType.Int32`（`data=0`） | `ResponseMessageType.Uint64`（`data==0` 成功） |
| Exit | `rpc_motion_control_axis_group_exitTrajectory` | `Int32`（`data=0`） | `Uint64` |
| FIFO | `rpc_motion_control_axis_group_setTrajectoryControlFifoSize` | `Int32`（`data=fifo_size`） | `Uint64` |
| Subscribe | `rpc_motion_control_axis_group_setSubscribeJointParams` | `String`（见上） | `Uint64` |
| getJoints | `rpc_motion_control_axis_group_getJointsFeedBack` | `Int32`（`data=1`） | `DoubleList`，**度为单位**。`getJointsFeedbackRad()` 在边界换成 rad |

请求包装见 [`proto/agilebot/rpc/`](../proto/agilebot/rpc/)（本仓库精简子集）。完整 RPC 帧（hash 前缀等）以实现时对照 SDK `Controller._Controller__send_to_controller` 为准。

---

## 6. 与 MicroiMPC 的映射

| MicroiMPC | Agilebot |
| --- | --- |
| `PositionMpc` → 16 ms 窗口常 jerk | 求值为 16 个 1 ms `position_list` + 解析 `velocity/acceleration_list` |
| `StateEstimator` command | 实际发出的第 16 帧完整状态（`setCommandState`） |
| `StateEstimator` servo | UDP `FeedbackJointState`（`getJointsFeedBack` 仅 `use_rpc`） |
| `transport::AgilebotRealtimeClient` | 本协议的 C++ 客户端 |
| `RealtimeLoop` | 柜上：16 ms `computeStep` → 16 个 1 ms 点一包 → `ACK{seq}` |
| `SegmentDiagnostics` | 每包一行：seq / 首末时间 / 各段耗时 / 限幅比 / 最小净空 |
| 默认限幅 | `getJbtC12aDefaultLimits()` |

`computeStep()` 解的是一个 16 ms 窗口，不是一个 1 ms 线点。下一窗唯一可以起步的状态是**实际发出的第 16 个采样**，所以那一帧的 `(q, v, a)` 无条件写回估计器；填充或发送失败则回滚到本拍开始时的快照并停止。Regulate 默认预测时域是 `horizon × dt = 16 × 16 ms = 256 ms`。

库内关节和 GBT **TCP :5604 / UDP :5605** 双向都是 **rad**：`TrajectorySegment.position_list` 为 rad、`velocity_list` 为 rad/s、`acceleration_list` 为 rad/s²；UDP `FeedbackJointState` 也按 rad 解码。唯一例外是 NNG :5600 的 `getJointsFeedBack`：线是 **度**，`getJointsFeedbackRad()` 在边界 `degToRad` 后交给库。`AgilebotRealtimeClient` 不提供单位开关；TCP/UDP 收发都不乘或除 $180/\pi$。`JointWireUnit::Degrees` 仅保留在离线 codec 辅助函数中，不进入 :5604 / :5605。

首包必须是控制器已认的 **command**。默认没有 `getJointsFeedBack`：起点由 `START` / `--start` 给出。`use_rpc` 时那个 RPC 仍是伺服，不是 command；机械臂静止时两者重合，可以用来 `reset()`，运动中禁止拿伺服当第一拍。`RealtimeLoop` 握手先发当前 command（seq 0，柜上是保持点），再 `computeStep`。碰撞只在 QP 结点 CBF；1 ms 填充默认不查净空。QP 失败 / ACK 超时发二类停止，不空转、不重发同一 seq。

上机入口：`example/regulate_realtime.cpp`。Python 封装是 `example/python/regulate_realtime.py`（改文件里的大写变量；默认先 `scene_viz`，关掉窗口后再发），调用同一个 `RealtimeLoop` / `AgilebotRealtimeClient`。OSQP polish 在这条路径上关掉（`polish.c` 的 `printf` 不受 `verbose` 控制）。`CollisionQuery` 仍会分配，不是 RT 安全的；先低速短程。

分四步验收，每步都带 `--trace`（Python 里 `TRACE = True`）并留下抓包、ACK 延迟和示教器报警记录。前两步不含在线 QP，所以它们报警只可能是柜端消费线程、组帧或 ACK 记账的问题：

1. TCP-only 连续保持包：`--start ... --hold 4`。确认 ACK 数远超旧的一点一包失败点、且没有 `Motion-2008` / `Servo-2024`。
2. 离线整条轨迹按同样的 16 点分包重放：`--start ... --replay-deg 2`。第一包发出前整条 1 ms 参考就已经算完（`mirPlanStates`，`hold_seconds=0`），环里没有任何东西会迟到、也不会重规划。末包不足 16 点时用**已经刹停**的末状态补齐，这不是卡住。该模式不做净空查询，因此拒绝 `--cbf`。
3. 短程 Regulate，10% 速度、不开 CBF：`--start ... --delta-deg 2`。看 `work` 是否稳定远低于 16 ms、`limit` 比是否 ≈ 1、跨段 `j1` 是否连续。
4. 再开 `--cbf`。碰撞只在 `computeStep()` 的 QP 结点上；不要把 `cbf_check_stride` 开回 1 来「更安全」——那会把播放窗吃掉。看 `work` 是否稳定低于一窗，不要靠调大 `ack_timeout_s` 掩盖。

本机不带柜子跑同一条路径：`microi_mpc_regulate_realtime --dry-run`（无插座，`computeStep` 对录放总线）或 Python 侧 `CONTROLLER_IP = ""`（只预演 + `scene_viz`）。TCP 收发（`ACK{seq}`、1 ms 抽点、FIFO 满压 ACK、缓存空停 ACK）的行为由 `tests/python/test_regulate_realtime_mock.py` 覆盖。

原则：RT 环、编解码、插座只在 C++；Python 只配置并调用 `RealtimeLoop.run`。不要用 IR.A Python SDK 发轨迹。

---

## 7. 仓库文件

| 路径 | 说明 |
| --- | --- |
| `proto/agilebot/motion_trajectory.proto` | 轨迹段 / 反馈 |
| `proto/agilebot/motion_trajectory.options` | max_count |
| `proto/agilebot/rpc/*` | enter/exit/FIFO/subscribe 最小包装 |
| `archive/JBT_realtime.py` | SDK 行为参考 |
| `tests/python/test_regulate_realtime_mock.py` | 假柜子端行为：ACK 节奏、FIFO、缓存空停 ACK |
