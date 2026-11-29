# Agilebot / JBT 实时轨迹通信规程与底层传输规范

## 摘要

本协议规程明确 **MicroiMPC** 与 JBT / Agilebot（GBT）C12A 工业机器人控制柜之间的**实时网络通信模型、时序同步机制、二进制数据包编解码标准以及安全降级握手协议**。

控制柜按固定 $1\,\mathrm{ms}$ 间隔执行离散轨迹点。本库在 C++ 传输层（`include/microi_mpc/transport/`）实现二进制编解码；每个 $16\,\mathrm{ms}$ 控制窗口求解一次 QP，再对接受的解析三次多项式按 $1\,\mathrm{ms}$ 采样并发送。

---

## 1. 物理拓扑、端口与传输协议栈

```text
  【上位机 MicroiMPC 实时主机】                            【Agilebot 机器人控制柜】
  ────────────────────────────────                         ─────────────────────────
  TCP 客户端 (TCP_NODELAY)   ────── IP:5604 ──────►        TrajectorySegment 队列 (16点/包)
                             ◄───── ACK 确认 ─────        内部轨迹缓存（实际容量待核对）
                                                                   │
  UDP 接收端 (bind 0.0.0.0)  ◄───── IP:5605 ──────        FeedbackJointState 广播流 (1ms)
                                                                   │
  NNG RPC (可选调试通道)     ◄──── ws://IP:5600 ──►        模式切换 / 状态参数查询
```

| 通信端口 | 传输层协议 | 网络参数配置 | 物理功能与业务语义 |
| :--- | :--- | :--- | :--- |
| **TCP: 5604** | TCP 协议 | 开启 `TCP_NODELAY`（禁用 Nagle 算法） | **实时轨迹指令下发主信道**。传输经解析插值的 1 ms 轨迹段（`TrajectorySegment`）。 |
| **UDP: 5605** | UDP 单播/广播 | 本机绑定 `INADDR_ANY:5605` | **伺服状态观测旁路信道**。异步接收底层关节编码器测量流（`FeedbackJointState`），用于时延识别。 |
| **WS: 5600** | NNG / WebSocket | `req0` 请求/响应模型 | **可选远程过程调用（RPC）**。用于进入轨迹模式、调整 FIFO 队列深度或离线参数配置。 |

---

## 2. 宏步窗口（16 ms）与微步微轨迹（1 ms）时序解耦机制

2026-11-25独立静止诊断另支持`--ack-policy observe`：16点／包、固定16 ms释放，
ACK在后台接收，不以单包回复、年龄或待确认数量推进发送。数据限定为63包恒定
位置、零速度／加速度；观察超时只轮询，协议错误、ERR、断连、整周期发送延误和
中断仍故障退出。末包后有限排空观察结束，分开报告发送完成和确认完整性。
它没有删除产品协议的ACK，也未改复位／MPC提交逻辑；不设置柜端缓存，尚无该模式
实机通过结论。见[静止对照](c12b_hardware_adaptation.md)。

### 2.1 采样率适配矛盾与连续解析重构
- **硬件硬约束**：控制柜仅接受时间间隔恒为 **$1\,\mathrm{ms}$** 的轨迹离散采样点，拒绝任何以 $2 \sim 16\,\mathrm{ms}$ 为时间步长的离散跳变点（否则底层伺服环触发加速度溢出报警 `Motion-2008` / `Servo-2024`）；
- **算力现实边界**：基于凸二次规划（QP）与非凸碰撞检测的控制屏障函数计算，单次求解平均耗时约 $1 \sim 3\,\mathrm{ms}$，在数学与硬件上无法支持逐毫秒在线求解；
- **重构架构**：
  MicroiMPC 以宏步周期 $T = 16\,\mathrm{ms}$ 执行一次滚动预测控制，决策出首窗口的最优常加加速度 $w_0^* \in \mathbb{R}^n$。随后，发送层利用解析三次多项式积分公式，在当前控制窗内展开计算包含 16 个高阶连续状态的微轨迹数据包：
  $$q(t) = q_0 + v_0 t + \frac{1}{2} a_0 t^2 + \frac{1}{6} w_0^* t^3, \quad t \in \{1\,\mathrm{ms}, 2\,\mathrm{ms}, \dots, 16\,\mathrm{ms}\}$$

### 2.2 ACK 驱动的流水线推进时序（Event-Driven Pipeline）
1. 主机按轨迹包序号（`seq`）匹配文本`ACK{seq}`。现有产品路径等待相应ACK后推进；
   独立C12B保持诊断另外验证固定16 ms发送与有序ACK接收分线程。
2. **数据ACK是协议确认，不是物理执行完成证明。** 归档厂家SDK核对序号，但没有
   定义当前开发固件究竟在TCP解析、内部转发还是缓存准入的哪一步回复。不得据此
   反推出柜端实际播放占用，或把缓存设置RPC的数值直接解释成16 ms包数。
3. 启动静止保持包用于提供预填余量；是否真正先发多包、柜端何时开始消费以及
   预填是否足够，需要实际时序证据，不能仅凭配置名宣称不会欠载。相对`sleep(16ms)`
   会累积漂移；固定时隙应以单调时钟绝对时间调度，并保留截止及确认检查。

2026-11-24操作者固定节拍保持实测：前两包间隔0.163 ms，第三包约16.235 ms
发送，首ACK仍在20 ms截止前未返回；停止确认成功但控制柜状态检查失败。
此实验不修改产品传输、不设置柜端FIFO，也没有证实固定节拍已解决实机问题。
见[C12B当前证据](c12b_queue_clock_fix.md#当前通信恢复配置及此前结论纠正)。

同日18:26原始TCP进一步读到迟到的ACK1：距第二包发送系统调用返回31.454 ms，
在主机停止帧之后、连接重置之前；两次数据ACK观测间隔15.968 ms。独立保持可选
`progress20`诊断采用首ACK40 ms、后续有待确认包时无有序推进20 ms、单包总等待
52 ms的组合截止，默认`packet20`及产品路径保持。三包主机窗口、固定发送时隙、
失败停止及无FIFO设置保持。这是基于有限观测的诊断对照，不是固件ACK语义或
播放容量的认证。同日18:33该策略实机完成49包／48 ACK后仍被对端重置，末包
等待仅2.655 ms，未触发截止；柜端再次记录轨迹流超时。下一步使用归档厂家示例
字段组合的sdk10／逐包ACK静止对照，不设置FIFO；尚无通信恢复通过结论。

---

## 3. TCP:5604 帧结构与 Proto2 序列化规范

通信封包结构与标准 Agilebot SDK 规范严格二进制兼容：

```text
┌─────────────────────────── TCP 二进制数据帧结构 ───────────────────────────┐
│                                                                            │
│  [帧长度前缀: 4 字节]  [Protobuf 序列化负载数据: N 字节]                   │
│                                                                            │
│  • 正常轨迹段帧:                                                           │
│    长度前缀为大端模式 uint32 (Network Byte Order, !I)，数值等于后续负载字节数 │
│                                                                            │
│  • 二类紧急停止帧 (Category 2 Stop):                                       │
│    长度前缀为小端模式 int32，恒定填充 -1 (0xFFFFFFFF)，附带空负载            │
│                                                                            │
└────────────────────────────────────────────────────────────────────────────┘
```

### 3.1 轨迹点核心字段映射
每个 `TrajectorySegment` 封装包含 16 个 `JointTrajectoryPoint`：
- `positions`：关节目标位置向量（弧度制 $\mathrm{rad}$）；
- `velocities`：解析计算前馈速度（$\mathrm{rad/s}$，用于底层伺服前馈，控制柜不以此作限幅判定）；
- `accelerations`：解析计算前馈加速度（$\mathrm{rad/s^2}$）；
- `time_from_start`：自本轮轨迹启动起的累计微秒时间戳（严格满足 $t_{k+1} - t_k = 1000\,\mu\mathrm{s}$）。

### 3.2 应答

控制柜以 UTF-8 文本应答：

- 正常：`ACK{seq}`（`seq` 为该段 `TrajectorySegment.seq`）
- 停止：`ACK`

### 3.3 `TrajectorySegment` 要点

见 proto。实机上每段默认 **16 个 1 ms 点**（`total_points=16`），`seq` 按段递增，一段一个 ACK。单测 / dry-run 可走 `points_per_segment=1`，但 GBT 真机仍要求相邻轨迹点为 1 ms。`last_fragment=1` 表示整条轨迹结束（最后一包不等 ACK）。

`TrajectoryPoint` 字段（各 `TrajDoubleList`，C12A 为 6 轴）：

- `position_list` — 必需（关节位置；MicroiMPC 库内为 **rad**，与 URDF / Agilebot 约定对齐核对）

- `velocity_list` / `acceleration_list` — 控制器前馈，填 MIR（MicroiRuckig，用于生成参考轨迹的库）**自己规划的**瞬时状态（或常 jerk 三次式的解析值），不是位置的后向差分。控制器只拿它们做控制，不做限幅校验；本库直接检查每个待发帧的解析 q/v/a/j，并把末帧同一份 $(q,v,a)$ 写回下一窗。对位置做后向差分会丢弃决策 jerk 所定义的状态，因此不参与发送校验或状态接续。

- `effort_list` / `signal_list` — 可按控制器要求填 0 或省略语义需实测

- `time_from_start` — 相对轨迹起点；本库填 `(seq·N + i) · 1 ms`，不用墙钟 elapsed

- `trajectory_time_stamp` — 整段轨迹起始墙钟（本库目前发 0）

### 3.4 二类停止（SDK `stop_trajectory_control`）

- 长度前缀为 `-1`（signed int32）
- `TrajectorySegment`：空 `point_list`，`total_points=0`，`seq=0`，`last_fragment=0`，时间戳 0
- 期望应答：`ACK`

若数据包等待超时，迟到的 `ACK{seq}` 可能先于停止回复到达。客户端在一个总等待
预算中消费最多 32 条编号 ACK，只以独立无编号 `ACK` 确认协议停止；缺少该回复仍失败。
停止帧立即发送，其确认等待为 `max(ack_timeout_s,0.1 s)`，与正常数据 ACK 门槛分开，
不会因迟到数据确认而重新计时；ACK 缓冲有 4096 字节上限。
此变更不使已经超时的数据发送恢复，不证明机械臂物理停稳。

### 3.5 异常终止与安全排空（Drain）

在正常任务结束或触发急停时，必须遵循严格的收尾握手时序：
1. **最后数据段标记**：在下发的最后一个轨迹包中置位 `last_fragment = 1`；
2. **底层执行排空（Buffer Draining）**：
   若发送完最后一包后立即强行切断 TCP 连接，底层控制柜内部队列中残留的未执行采样点在失去连接时会突发触发硬件急停报障。
   - **闭环反馈排空**：若开启 UDP 反馈，监控 `FeedbackJointState.time_stamp`，直到其实际回显时间戳超越末帧目标时间戳，判定物理执行完毕；
   - **开环时延等待**：若未开启反馈，实时线程必须阻塞等待排空窗口时长（标称 `drain_after_last_s = 60 ms`，对应上两包时长加通信安全裕度），随后安全优雅释放套接字连接。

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

2026-11-25取得的C12B柜端日志确认，表中FIFO接口实际更新
`trajectory_fifo/trajectory_control_fifo_lower_limit`；不能将数值解释为本项目16 ms
报文的最大缓存包数。历史设置10之后曾改为3、再改为1，且重启继续加载1。
按操作者授权恢复10后，原native16／paced／逐包ACK／20 ms上限的静止保持及场景
复位均通过。当前独立17+10入口在轨迹TCP连接前明确设置10；库默认及原复位、
通讯入口不变，后两者不设置该参数。见[柜端恢复与复测记录](c12b_hardware_adaptation.md)。

使用 RPC 的握手顺序为：**先连接 TCP :5604，再调用 Enter，成功后才发送轨迹**；
退出时在 TCP 仍连接期间调用 Exit，然后关闭 TCP，退出失败也关闭连接。
这与归档 SDK 和厂家公开 SDK A-2.0.1.0 的 `RealTimeTrajectory` 一致。
Enter 拒绝或响应异常时关闭 TCP，不发送轨迹。TCP 连接建立及 Enter 返回成功
均不能替代首包 ACK 或实际执行确认。2026-11-17 修正此前相反的连接／退出顺序，
并以严格本机 TCP+NNG 回环验证；实际 C12B 开发固件兼容性仍待保持测试，
见 [C12B 首包断连记录](c12b_hardware_adaptation.md#2026-11-17-首个保持包断连及修正)。

2026-11-18 C12B 开发固件在握手修正后的默认 16 点保持复测中仍重置首包连接。
独立通讯测试提供显式 `sdk10` 保持诊断：10 点／包、线上点时间戳填零，与厂家公开
Python 示例的报文字段用法相同，内部采样仍为 1 ms；拒绝用于微动。
该对照不改变本库默认 16 点／16 ms 控制窗，当前没有实机通过结论。
见 [复测与对照入口](c12b_hardware_adaptation.md#2026-11-18-握手修正后复测及-sdk-报文对照)。

当前独立 C12B 通讯测试默认仅预填充两包，随后按每包采样时长发送，避免仅凭快速 ACK
不断灌入队列。可显式选用 20～200 ms 诊断 ACK 等待并记录超过 20 ms 的次数；
该诊断选项不更改产品实时配置，也不构成实时周期验证。

当前按用户要求先恢复同日15:32实机成功复位版本：逐包ACK启动，不设置通信缓存
参数，不启用原始跟踪。以下双包先发、缓存1及跟踪属于后续已隔离诊断版的历史记录；
当前`c12b_comm_test.py`不含这些新增选项。软件复原没有改变柜端运行参数。

2026-11-24独立`c12b_reset.py`修正启动顺序：连续发送两包静止保持后依次等待
ACK0、ACK1，保留20 ms上限，再按固定16 ms节拍发送。该版本实机仍首包超时。
当前通信恢复准备在轨迹TCP连接前显式设置库原默认缓存参数1，成功才继续握手；
设置被拒绝不打开轨迹TCP、不自动改时机重试。RPC数值不换算成16 ms播放包容量，
回环FIFO容量独立配置。厂家公开接口没有提供本项目的包数／ACK／占用映射证据。
本机延迟ACK测试不代表确认了实际固件的ACK触发规则，实机效果待静止保持核对。
随后缓存参数1的实机保持也在首ACK超时。`c12b_comm_test.py --trace-wire`只允许
hold，记录原生客户端TCP原始收发与poll（包括停止阶段）；不更改协议、ACK门槛或
运行时约束，但ptrace会影响时序，该日志仅用于诊断。权限检查失败时不连接实机。
见[C12B复位首包记录](c12b_hardware_adaptation.md#复位首包ack超时与启动预填修正2026-11-24)。

---

## 6. 与 MicroiMPC 的映射

| MicroiMPC | Agilebot |
| --- | --- |
| `MPCSolver` → 16 ms 窗口常 jerk | 求值为 16 个 1 ms `position_list` + 解析 `velocity/acceleration_list` |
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

实机入口：`example/regulate_realtime.cpp`。Python 包装为 `example/python/realtime.py --strategy regulate`，控制柜地址由 `CONTROLLER_IP` 设置，其他控制参数位于文件顶部。默认先显示 `scene_viz`，关闭可视化窗口后开始发送；两种入口调用同一套 `RealtimeLoop` / `AgilebotRealtimeClient`。OSQP 的解精修（polish）在该路径上关闭，因为 `polish.c` 的 `printf` 不受 `verbose` 控制。`CollisionQuery` 仍可能分配内存，尚不满足硬实时要求；实机验收从低速、短行程开始。

分四步验收，每步都带 `--trace`（Python 里 `TRACE = True`）并留下抓包、ACK 延迟和示教器报警记录。前两步不含在线 QP，所以它们报警只可能是控制柜端消费线程、组帧或 ACK 记账的问题：

1. TCP-only 连续保持包：`--start ... --hold 4`。确认 ACK 数远超旧的一点一包失败点、且没有 `Motion-2008` / `Servo-2024`。

2. 离线整条轨迹按同样的 16 点分包重放：`--start ... --replay-deg 2`。第一包发出前整条 1 ms 参考就已经算完（`mirPlanStates`，`hold_seconds=0`），环里没有任何东西会迟到、也不会重规划。末包不足 16 点时用**已经刹停**的末状态补齐，这不是卡住。该模式不做净空查询，因此拒绝 `--cbf`。

3. 短程 Regulate，10% 速度、不开 CBF：`--start ... --delta-deg 2`。看 `work` 是否稳定远低于 16 ms、`limit` 比是否 ≈ 1、跨段 `j1` 是否连续。

4. 再开 `--cbf`。碰撞只在 `computeStep()` 的 QP 预测点上；不要把 `cbf_check_stride` 开回 1 来「更安全」——那会占用播放窗的时间。看 `work` 是否稳定低于一窗，不要靠调大 `ack_timeout_s` 掩盖。

本机不带控制柜跑同一条路径：`microi_mpc_regulate_realtime --dry-run`（无套接字，`computeStep` 对录放总线）或 Python 侧 `CONTROLLER_IP = ""`（`realtime.py --strategy regulate`，只预演 + `scene_viz`）。TCP 收发（`ACK{seq}`、1 ms 抽点、FIFO 满压 ACK、缓存空停 ACK）的行为由 `tests/python/test_regulate_realtime_mock.py` 覆盖。

原则：实时环、编解码、套接字只在 C++；Python 只配置并调用 `RealtimeLoop.run`。不要用 IR.A Python SDK 发轨迹。

---

## 7. 仓库文件

| 路径 | 说明 |
| --- | --- |
| `proto/agilebot/motion_trajectory.proto` | 轨迹段 / 反馈 |
| `proto/agilebot/motion_trajectory.options` | max_count |
| `proto/agilebot/rpc/*` | enter/exit/FIFO/subscribe 最小包装 |
| `archive/code/JBT_realtime.py` | SDK 行为参考 |
| `tests/python/test_regulate_realtime_mock.py` | 假控制柜端行为：ACK 节奏、FIFO、缓存空停 ACK |

## 8. 可选的逐周期计算预算

C++ `RealtimeLoopConfig::admit_work_budget` 默认为空，不改变既有时序。显式设置时，
实时环在收齐启动 ACK 后，每个多点包计算前调用一次；调用方返回从回调结束起
可用的剩余非 ACK 工作秒数。实时环把它转换为本轮绝对截止，并限制在最多两个
播放窗内；同一截止覆盖 MIR 参考生成、预测 QP、几何验收和发送前检查。
它不能与闭环专用的 `queued_work_cap_s` 同时使用，也不会自动估计或创造队列余量。

调用方须自行维护已确认的播放时长，并在写包前再检查余量；候选仍须经过原有硬约束
与几何检查。超过标称预算的周期继续计入 `overruns`，连续次数仍受
`max_consecutive_overruns` 控制。只增加允许次数不能绕过预测求解器的本轮截止。
这是合作式的计算截止与准入机制，不能中断任意系统调度或一次已进入的求解调用，
不能作为网络最坏延迟或无欠载证明。

当前独立 C12B 开环入口使用两包共 32 ms 预填、16 ms 标称工作窗，按成功 ACK 的
主机时长估计选择本轮预算，并限制最多一次连续超时；它采用工程发送余量，未保留
完整 ACK 超时。具体假设和验证范围见 [C12B 适配文档](c12b_hardware_adaptation.md)。
