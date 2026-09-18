# MicroiMPC 是什么

本库做**手眼协同的关节空间运动**：视觉给出目标或障碍，规划与跟踪只在关节空间进行，输出是 JBT（Agilebot GBT）C12A 能接收的 1 ms 关节位置流。

## 1. 要接上的两件事

C12A 的轨迹通道以关节 destination position 为准，随点的 velocity / acceleration 只作控制器前馈，控制柜不对它们做限幅校验。限幅、连续性和 1 ms 校验都是本库自己加的执行约束。手眼协同要把两件事接到这条通道上：

| 输入 | 来源 | 库里怎么处理 |
| --- | --- | --- |
| **目标** | 相机看到的工件 / TCP 位姿，或示教关节 | 笛卡尔先用 **MORA 逆解**成关节目标，再 `setGoal`。规划、QP、限幅、发送全部是关节量 |
| **障碍** | 3D 相机点云，或已有 CAD 凸块 | **环境整条链在 MORA**：点云 → 凸分解 → `PlanEnvironment` 快照（某一时刻的完整场景数据副本）。本库只读快照，做距离查询和 CBF（Control Barrier Function，控制屏障函数：衡量离碰撞还剩多少安全余量的函数） |

静态 CNC 单元是当前能跑通的一个场景，不是产品边界。环境按会动来设计。

## 2. 目标永远是关节空间

调用方可以给关节，也可以给笛卡尔。笛卡尔**不会**进 QP 代价，也**不会**在跟踪层做笛卡尔伺服。

```text
笛卡尔位姿 / 带容差位姿 / 轴约束
        │
        ▼
  MORA 逆解（种子 = 当前命令）
        │
        ▼
     关节目标 q_g
        │
        ▼
  SGR（Regulate）→ 窗口 jerk QP + CBF（SCM）→ 1 ms 填充 → 控制柜
```

| 调用方给什么 | 用 MORA 的哪个入口 | 库内变成什么 |
| --- | --- | --- |
| 关节位形 $q_g$ | 不换算 | 直接 `setGoal` |
| TCP 位姿 $T$ | `ComputeIK` / `ComputeClosestIK` | $q_g$ |
| 带容差位姿 | `ComputeIKWithTolerance` | $q_g$ |
| 位置 + 姿态约束（轴对齐 / 平面 / 只位置） | `ComputeIKWithOrientationConstraint` | $q_g$ |

种子取**当前命令位形**，不要取伺服反馈。逆解失败就停在原地并上报，不要偷偷换一组离当前很远的解。

笛卡尔只出现在两处：入口换算（米 / 位姿），以及碰撞几何（米）。命令、限幅、QP 决策量都是 rad。

## 3. 动态障碍

几何层交付的永远是

$$
h(q)=d(q)-d_{\mathrm{safe}},\qquad \nabla_q h = J_v^\top \hat n
$$
障碍从哪来不改变实时控制层（快层）。**环境（装载、点云、分解、增删、快照）全部由 MORA 做**，本库不实现凸分解，也不维护第二份场景。

```text
3D 相机 → 点云 → 滤波 / 分割 → 在线凸分解 → PlanEnvironment 快照     ← MORA
                                                      │
                                                      ▼
                                         CollisionQuery → CBF          ← 本库
```

点云不进 QP。MORA 要补什么见 [mora_todo.md](mora_todo.md)，本库消费约定见 [perception.md](perception.md)。

实时层的 CBF **不会改变绕行路线类别**：直线深穿或障碍突然挡住当前通路时，正确行为是停住并告警，由上层换一个关节目标或一条折线。绕行方向的选择见 [regulate.md](regulate.md) §11.1。

实时控制层与慢速参考层的能力边界见[设计前提](README.md#设计前提)：实时层保证局部安全，慢速参考层负责选择绕行路线。

## 4. 栈

```text
调用方 / 手眼
  ├─ 笛卡尔目标 ── MORA IK ──► 关节 q_g
  └─ 3D 相机 ──► MORA 环境（点云→凸分解→动态层快照）
                                              │
                                              ▼
┌──────────────── microi_mpc (C++) ────────────────┐
│  只读 MORA PlanEnvironment 快照                      │
│  CollisionQuery → (h, ∇q h) → CBF 行                 │
│  SGR（可停目标镇定）→ 可停设定点                     │
│  PositionMpc（窗口常 jerk）→ SafetyLimiter           │
│  RealtimeLoop：1 ms 三次式填充 + 校验 + ACK          │
│  AgilebotRealtimeClient  TCP:5604 / UDP:5605         │
└──────────────────────────────────────────────────────┘
                        │
                        ▼
                 JBT C12A 控制柜
```

IK 入口和动态拓扑快照还没有：今天 `setGoal` 只收关节，场景在启动时通过 `loadScene` 装载；运行期可更新最多 4 个预注册、固定形状障碍的世界位姿，但不能增删或替换凸块。点云与凸分解不在本库。

## 5. 模块

| 模块 | 目录 | 职责 |
| --- | --- | --- |
| Robot model | `robot_model/` | MORA `SpecialRobot`、C12A 限幅、command↔model |
| Estimation | `estimation/` | 已发 command 的 $q,v,a$；servo 只观测 |
| Reference | `reference/` | 可停设定点、`mirPlan` / `mirPlanStates`；0.3.0 移动参考：`NominalWindow` / `ReferenceValidator` / `NominalReferenceMailbox` / `NominalSource`（`MirNominalSource`）/ `StoppableBackup`；0.4.0 `MirRealtimeSource`（运动目标的 MIR 实时信号跟踪） |
| Collision / CBF | `collision/` · `cbf/` | 场景、距离、安全约束行 |
| MPC | `mpc/` | 窗口常 jerk QP + OSQP；`ReferenceMode::{Regulate, Track}` |
| Planner | `planner/` | 离线：`WorkspacePlanner` 直线评测、`RrtPlanner` MORA RRT-Connect 路点链 + `walkViaChain` 逐路点走行（慢速参考层先行，暂无线程） |
| Safety | `safety/` | 位置 / vel / acc / jerk 投影（一步内常加加速度（jerk）下可达到的精确区间） |
| Runtime | `runtime/` | `MicroiMPC` + `RealtimeLoop`；参考策略 `ReferencePolicy::{Regulate, Track}` 与安全执行状态 `ExecutionState::{Following, Deviating, FallbackBraking, Held}` 正交维护；`ControlMode` 仅为兼容压缩视图 |
| Transport | `transport/` | TrajectorySegment / ACK / 反馈 |

语言：实时路径 C++17。Python 只配置并调用 C++，不实现线协议。

## 6. 坐标与模型

| 名称 | 含义 | 用途 |
| --- | --- | --- |
| **command** | 对外命令关节角 **[rad]** | QP / 限幅 / 通信 / IK 种子 |
| **model / URDF** | MORA 机械角 **[rad]**，笛卡尔 **[m]** | FK、IK、Jacobian、碰撞 |

`RobotModelAdapter`：载入 URDF 后走 `SpecialRobot`；未载入时恒等（C12A 一致）。默认限幅 `getJbtC12aDefaultLimits()`。

运行中**不用 servo 替换下一拍 command 起点**。IK 种子、限幅、连续性全部定义在 command 上。

## 7. 与 MORA / MIR 的边界

| 依赖 | 本库用它做什么 | 不让它做什么 |
| --- | --- | --- |
| MORA | FK、IK、Jacobian、凸块距离、场景 | 通信、节拍、QP |
| MIR | **只生成参考轨迹**（位置路径固定；默认固定路点 v/a，RRT 多点管线可优化中间点通过 v/a；Track 参考窗口从已发 command 状态接续）：终点停稳、离线时间参数化、对照基准、0.3.0 `MirNominalSource` 慢线程窗口、0.4.0 `MirRealtimeSource` 运动目标窗口 | 进每窗 QP、避障、改 `CommandState` |

MIR 在本库的定位是**参考轨迹来源**，消费点有四个：

1. **终点停稳**：目标进入可停车集合（从当前状态出发，能在位置、速度、加速度限幅内停下来的状态集合）后，一次 `mirPlanStates` 排出收尾停稳参考并播完（每目标至多一次；失败则继续 QP 三次式，下窗重试）。这是 MIR 在 `Regulate` 下唯一进实时环的地方，但不在每窗 QP 路径上。
2. **离线时间参数化**：`WorkspacePlanner` 的直线排时间、实机 1 ms CSV 导出与 `--replay-deg` 重放。
3. **对照基准**：离线 demo 用 MIR 参考做跟踪 / CBF 对照（如「MIR 基线 2.64 s」）。
4. **Track 参考窗口**（0.3.0）：`MirNominalSource` 在慢线程从最后已发 command 状态生成 `NominalWindow`，经一份只保留最新一帧的缓存（单生产者、单消费者）进入 `Track`；安全仍由 CBF 和 `StoppableBackup` 验证决定，MIR 不读障碍。
5. **运动目标窗口**（0.4.0）：`MirRealtimeSource` 在慢线程把观测到的目标 $(q,v,a)$ 交给 MIR `RealtimeSignalTracker`，采样窗口同样经该缓存进入 `Track`。

每窗 QP 的运动全部来自常 jerk 三次式填充；MIR 不进 QP、不参与避障、不改路点。`Fallback` 用 `StoppableBackup`（内部走 MIR）验证并在执行前检查。

笛卡尔目标的逆解必须用 MORA，种子为当前命令。环境缺口见 [mora_todo.md](mora_todo.md)。

## 8. 线程

本库尚未实现线程管理系统，实时控制仍在调用方的一条线程中执行。加入规划或感知线程前，必须先明确各线程的对象所有权和数据交接协议（只保留最新一帧的缓存），见 [threads.md](threads.md)。

约束：实时层无堆分配目标；场景替换是双缓冲快照；节拍以 ACK / 播放窗为准；MORA 不创建本库的线程。

## 9. 安全

| 条件 | 动作 |
| --- | --- |
| MPC 失败 / 超时 | 回滚；jerk 受限减速或二类停止 |
| ACK 丢失 / 超预算 | 停；不要用空包继续硬发 |
| `max_slack` 抬起 / $h<0$ | 上报；调用方换目标或停，库内不自己继续靠近 |
| 超限 / NaN | 拒绝发送 |

错误命令可导致危险运动。上机前须仿真并遵守控制器规程。

## 10. 做 / 不做

| 做 | 不做 |
| --- | --- |
| 关节空间可停目标镇定（SGR；代码 `Regulate`） | 在 QP 里加笛卡尔跟踪代价 |
| 移动关节参考跟踪 + 已验证刹停回退（0.3.0 `Track` / `Fallback`） | 把参考轨迹当安全论证；CBF 只约束预测 command |
| 窗口级常 jerk QP + 1 ms 发送 | 力矩 / 电流指令 |
| 跟踪层 CBF（静态或动态凸块同一查询） | 把点云直接塞进实时层 |
| 调用 MORA IK 把笛卡尔收成关节（runtime 待接） | 用伺服反馈当命令链起点 |
| 读 MORA 场景快照做 CBF | 在本库做点云、凸分解、环境维护 |

## 11. 和代码的差距

| 已实现 | 还没有 |
| --- | --- |
| 关节 `setGoal` + Regulate + CBF | runtime 的 IK 入口（`setCartesianGoal` 一类） |
| 移动参考 `Track` / `Fallback`：输入准入、参考窗口缓存、每窗回退验证（0.3.0）；运动目标 `MirRealtimeSource`（0.4.0） | 几何路径进度 / 在线路径更新（0.3.0 后续） |
| 离线 `loadScene` 读 MORA 静态单元 | MORA：动态层替换 + 点云在线凸分解 |
| Agilebot 16×1 ms 发送环 | 读动态快照的 CBF（等 MORA 接口） |
| 离线直线评测 `WorkspacePlanner`；离线 RRT 路点链 + 逐路点走行（0.2.0） | 动态环境下的规划线程 / 绕行方向切换触发（接口见 threads.md） |
