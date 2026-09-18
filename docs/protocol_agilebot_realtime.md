# Agilebot / JBT 实时轨迹协议

| 项目 | 内容 |
| --- | --- |
| 状态 | 已接入的控制柜端通信协议 |
| C++ 客户端 | `include/microi_mpc/transport/` |
| 目标机型 | JBT（Agilebot GBT）C12A |
| Proto 定义 | [`proto/agilebot/motion_trajectory.proto`](../proto/agilebot/motion_trajectory.proto) |
| Python 参考 | [`archive/JBT_realtime.py`](../archive/JBT_realtime.py)（SDK 拷贝） |
| 协议版权 | Agilebot IR.A SDK（© Agilebot Robotics Ltd.） |

本文描述 MicroiMPC 已接入的 **Agilebot 实时轨迹协议**。官方 SDK 是 Python；协议与编程语言无关，本库在 C++ 实时路径中实现客户端。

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
| **5600** | NNG / nanomsg `Req0` over `ws://` | 可选 RPC（远程过程调用）。官方文件播放器不用这个口 |

默认 `AgilebotClientConfig::use_rpc = false`：只开 :5604 / :5605，和控制柜上的 `trajectory_control_tcp` 一样。`use_rpc=true` 才拨 `ws://IP:5600`。

GBT 控制柜的轨迹采样固定为 **1 ms**（`kAgilebotSamplePeriodSeconds`），不支持 2–4 ms 轨迹。一包默认包含 **16 个采样点**（`kAgilebotPointsPerSegment`），对应 16 ms 播放时间。本文把包内第 1～16 个采样点称为第 1～16 帧，“末帧”就是 $t=16\,\mathrm{ms}$ 的第 16 帧。

ACK 只表示该包已经进入控制柜队列。发送节奏由 ACK 推进，不按 16 ms 墙钟休眠。FIFO / `cache_frame` 约为 1～10，且只有启用 RPC 时才能设置。QP（二次规划）无法在 1 ms 内完成，因此 Regulate 每 16 ms 求解一次，再将第一窗口的常 jerk 三次多项式按 1 ms 采样。

---

## 2. 会话流程（默认：TCP-only）

控制柜上的文件播放器只走这条。首包必须是调用方给出的 **command**（`START` / `--start`），不要从伺服猜。

```text
1. （可选）UDP bind 0.0.0.0:5605
2. 预热一个 16 ms 窗口的 computeStep（CBF / OSQP），再 reset 回起点
3. TCP connect :5604（不要在预览窗口开着时先连）
4. 握手：当前 command × 16（seq 0，1 ms 点），等 ACK{0}
   batch 模式强制要有这一步：seq 0 占住 1 ms 时间轴的头 16 个采样
5. 周期（ACK 驱动，不睡 1/16 ms）:
   取段末状态 (q,v,a) 的快照（某一时刻的数据副本）→ 16 ms computeStep 得本窗常 jerk
   → 从段末状态求值 t=1…16 ms 的 16 帧（带解析 v,a）
   → 发前校验：逐帧检查解析 q/v/a/j 关节限幅。碰撞只在 QP 预测点的 CBF（控制屏障函数，用来衡量离碰撞还有多少安全余量）上检查；1 ms 点默认不查
     （`cbf_check_stride=0`；`>0` 才做离线诊断）
   → 一包 TCP → 等 ACK{seq} → 把第 16 帧完整状态写回估计器
   点上的 time_from_start = (seq·16 + i) · 1 ms（按参考轨迹采样，不是墙钟）
   任一步失败：回滚到该快照，发二类停止，返回
6. 收尾段设置 `last_fragment=1`，不等待 ACK，但必须等待实际播放完成后再断开。ACK 只表示入队；发送最后一包时，上一包可能仍未播放。若只等待一个窗口，控制柜可能在最后几个 1 ms 点播放前失去 TCP 连接，并报告 `Motion-2008` 或 `Servo-2024`。启用反馈时，以 UDP `FeedbackJointState.time_stamp` 越过最后一个采样时间为完成条件；无反馈时等待 `drain_after_last_s`，默认 60 ms。只有故障才发送二类停止包（长度前缀 -1）。
```

控制柜只接受 **1 ms** 轨迹采样。把点间隔写成 2–4 ms 或一个整包周期都不会按原轨迹播放，可能触发 `Motion-2008` / `Servo-2024`。协议里没有单独的 dt 字段，周期由相邻 `time_from_start` 隐含。FIFO 计的是**段**数，不是每包点数；`FIFO=1` 也可以一包 16 点，所以示例不再自动把它改成 4。

队列满时，控制柜可能等到出现空槽后才返回 ACK，因此过短的 `ack_timeout_s` 会误判正常会话；实机示例使用 0.15 s。启动时先连续发送 `startup_hold_segments` 个静止包，再依次接收 ACK，避免首次在线计算期间队列耗尽。`before_send` 将进入轨迹控制推迟到场景加载和求解器预热之后。

实时性由 `RealtimeLoopConfig::segment_wall_budget_s` 判断。它只统计 `computeStep`、三次式填充和发送前校验，不包含 ACK 等待；默认预算为一个 16 ms 播放窗口。连续超过预算时停止发送并报告计算速度不足。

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

见 proto。实机上每段默认 **16 个 1 ms 点**（`total_points=16`），`seq` 按段递增，一段一个 ACK。单测 / dry-run 可走 `points_per_segment=1`，但 GBT 真机仍要求相邻轨迹点为 1 ms。`last_fragment=1` 表示整条轨迹结束（最后一包不等 ACK）。

`TrajectoryPoint` 字段（各 `TrajDoubleList`，C12A 为 6 轴）：

- `position_list` — 必需（关节位置；MicroiMPC 库内为 **rad**，与 URDF / Agilebot 约定对齐核对）

- `velocity_list` / `acceleration_list` — 控制器前馈，填 MIR（MicroiRuckig，用于生成参考轨迹的库）**自己规划的**瞬时状态（或常 jerk 三次式的解析值），不是位置的后向差分。控制器只拿它们做控制，不做限幅校验；本库直接检查每个待发帧的解析 q/v/a/j，并把末帧同一份 $(q,v,a)$ 写回下一窗。对位置做后向差分会丢弃决策 jerk 所定义的状态，因此不参与发送校验或状态接续。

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
| `RealtimeLoop` | 实机：16 ms `computeStep` → 16 个 1 ms 点一包 → `ACK{seq}` |
| `SegmentDiagnostics` | 每包一行：seq / 首末时间 / 各段耗时 / 限幅比 / 最小净空 |
| 默认限幅 | `getJbtC12aDefaultLimits()` |

`computeStep()` 解的是一个 16 ms 窗口，不是一个 1 ms 点。下一窗唯一可以起步的状态是**实际发出的第 16 个采样**，所以那一帧的 `(q, v, a)` 无条件写回估计器；填充或发送失败则回滚到本拍开始时的快照并停止。Regulate 默认预测时域是 `horizon × dt = 16 × 16 ms = 256 ms`。

库内关节量，以及 GBT TCP :5604 / UDP :5605 的双向数据，都使用弧度制：位置为 rad，速度为 rad/s，加速度为 rad/s²。`AgilebotRealtimeClient` 不提供单位切换，TCP/UDP 收发也不做角度换算。

唯一例外是 NNG :5600 的 `getJointsFeedBack`，其线上单位为度。`getJointsFeedbackRad()` 在接口边界调用 `degToRad` 后再交给库。`JointWireUnit::Degrees` 仅用于离线编解码辅助函数，不进入 :5604 / :5605。

首包必须使用控制器已接受的 command。默认路径不调用 `getJointsFeedBack`，起点由 `START` 或 `--start` 提供。

启用 `use_rpc` 后，RPC 返回的仍是伺服反馈，不是 command。机械臂静止时两者可以近似重合，可用于 `reset()`；运动中禁止把伺服反馈当作首个命令状态。

`RealtimeLoop` 握手时先发送当前 command（seq 0，实机上为保持点），再执行 `computeStep`。碰撞约束只作用于 QP 预测点，1 ms 填充默认不逐点查询净空。QP 失败或 ACK 超时时发送二类停止，不空转，也不重复发送同一 seq。

上机入口：`example/regulate_realtime.cpp`。Python 封装是 `example/python/regulate_realtime.py`（改文件里的大写变量；默认先 `scene_viz`，关掉窗口后再发），调用同一个 `RealtimeLoop` / `AgilebotRealtimeClient`。OSQP（一种二次规划求解器）的 polish 在这条路径上关掉（`polish.c` 的 `printf` 不受 `verbose` 控制）。`CollisionQuery` 仍会分配，不是实时（RT）安全的；先低速短程。

分四步验收，每步都带 `--trace`（Python 里 `TRACE = True`）并留下抓包、ACK 延迟和示教器报警记录。前两步不含在线 QP，所以它们报警只可能是控制柜端消费线程、组帧或 ACK 记账的问题：

1. TCP-only 连续保持包：`--start ... --hold 4`。确认 ACK 数远超旧的一点一包失败点、且没有 `Motion-2008` / `Servo-2024`。

2. 离线整条轨迹按同样的 16 点分包重放：`--start ... --replay-deg 2`。第一包发出前整条 1 ms 参考就已经算完（`mirPlanStates`，`hold_seconds=0`），环里没有任何东西会迟到、也不会重规划。末包不足 16 点时用**已经刹停**的末状态补齐，这不是卡住。该模式不做净空查询，因此拒绝 `--cbf`。

3. 短程 Regulate，10% 速度、不开 CBF：`--start ... --delta-deg 2`。看 `work` 是否稳定远低于 16 ms、`limit` 比是否 ≈ 1、跨段 `j1` 是否连续。

4. 再开 `--cbf`。碰撞只在 `computeStep()` 的 QP 预测点上；不要把 `cbf_check_stride` 开回 1 来「更安全」——那会占用播放窗的时间。看 `work` 是否稳定低于一窗，不要靠调大 `ack_timeout_s` 掩盖。

本机不带控制柜跑同一条路径：`microi_mpc_regulate_realtime --dry-run`（无套接字，`computeStep` 对录放总线）或 Python 侧 `CONTROLLER_IP = ""`（只预演 + `scene_viz`）。TCP 收发（`ACK{seq}`、1 ms 抽点、FIFO 满压 ACK、缓存空停 ACK）的行为由 `tests/python/test_regulate_realtime_mock.py` 覆盖。

原则：实时环、编解码、套接字只在 C++；Python 只配置并调用 `RealtimeLoop.run`。不要用 IR.A Python SDK 发轨迹。

---

## 7. 仓库文件

| 路径 | 说明 |
| --- | --- |
| `proto/agilebot/motion_trajectory.proto` | 轨迹段 / 反馈 |
| `proto/agilebot/motion_trajectory.options` | max_count |
| `proto/agilebot/rpc/*` | enter/exit/FIFO/subscribe 最小包装 |
| `archive/JBT_realtime.py` | SDK 行为参考 |
| `tests/python/test_regulate_realtime_mock.py` | 假控制柜端行为：ACK 节奏、FIFO、缓存空停 ACK |
