# 系统实施路线图与功能完备度审计

## 摘要

**CBF 默认结点配方**：库与 `realtime.py` 统一为 Safety ALL / hard FIRST / stoppable NONE / margin AFTER_FIRST；Decay FIRST / hard NONE / margin ALL。CBF 总开关仍默认关闭，全部软约束实验需要显式设 Safety hard_knots=NONE。

**CBF 结点选择重构（2026-10）**：Safety / Decay 使用嵌套配置，用统一 `KnotSelection::{None,First,AfterFirst,All}` 选择作用结点、硬结点和初始制动裕度结点；每接触的软行共用一个 slack，罚权重位于 `cbf.slack`，硬行各自不接 slack。Stoppable 归入 Safety，delay margin 从新 API 删除。实现与边界见 [terminal_stoppable_cbf_design.md](terminal_stoppable_cbf_design.md)。

**MIR 1.4 realtime 适配（2026-10）**：内部目标参考和 `MirRealtimeSource` 默认使用 Optimized，目标预测配置改为 `look_ahead_time=0.1 s`、`adaptive_horizon=true`、`max_iterations=8`；增加 Predictive（Kalman）模式。CMake 要求 MIR ≥ 1.4；Python 与示例同步，DIRECT 映射为 Fast + 零预测时间并关闭自适应。MPC 的 N+1 解析采样继续由 control period 与 horizon 决定。迁移见 [psf.md](psf.md) §2。

**连杆碰撞改为 `kMixGroup`（2026-10）**：臂与 MRMP 一样按 URDF 的每个 `<convex>` 块装载，不再读 `<convex_hull>` 单壳。工具与静态障碍本来就用声明的凸块。

**硬几何行与软预测裕度分离（2026-10）**：`STEP1_EXACT_HARD` 首步 safety 行使用未扣制动距离的几何 anchor，远期软 safety 与 decay 保留 brake margin；SCP 与 soft-min 同步保存两套 anchor 数据。撤掉临时首步硬下界饱和，真实不可行仍拒绝。SCP 每个结点查询一次，已有 `pair_key` 的行按同一接触对重锚。

**CBF 策略收敛与旧滤波方案清理（2026-10）**：统一使用 `CbfConfig::safety_policy`。`kStep1ExactHard` 的首个预测 safety 行不带 slack，远期 safety 与 decay 行保留 slack；`kSoftRelaxed` 全部可松弛，`kFullHorizonHard` 全部锁零（消融策略）。删除独立 `OneStepSafetyFilter`、其 `BrakeProfile` 依赖与专用测试，以及旧布尔配置别名。运行时只有一个 MPC QP。首步线性化硬行不等于已证明的可停不变集或连续几何安全保证；详见 [collision_avoidance_cbf.md](collision_avoidance_cbf.md)。

**外部运动专项跟进**：非受控附属工具保留 mount-link 元数据并接入外生速度投影；真实双臂间隙导数测试、统一 12 轴去重入口测试和 N=8 动态约束开关测试通过。附属工具专用场景验收仍待补齐。

**外生运动集成跟进**：预测屏障诊断与 SCP/外生位移保持一致；三个双臂 demo 路径接入同时间 q/v 快照，取消额外对臂位姿前推。单结点 safety/decay 动态接近回归通过。

**外生相对运动首版**：动态帧支持世界线/角速度，分实例外部机器人支持解析关节速度；CBF 裕度和 safety/decay 下界使用外生间隙导数，SCP 与 soft-min 同步传递。静态输入默认零速度。自动激活范围、速度过期与完整动态几何验收仍待完成，详见 [relative_motion_cbf.md](relative_motion_cbf.md)。

**外生运动开关**：`CbfConfig::enable_external_motion` 可独立关闭外生速度/位移项；`enable_brake_margin` 不再承担该兼容开关的职责。

**参考与实验逻辑整理**：统一 MIR 诊断快照及有效标志，清理 reset/configure 生命周期；每周期只生成一次 Regulate 参考；同步 `prepareStep()` 成为主入口，bool 重载弃用；发送前失败不再重复写回未改变的 command。扫描组合一旦失败即终止并报告原因，不把部分双臂提交后的轨迹混入成功统计；区分 command–ball 与 command–nominal 状态误差。

**追球预测周期修正（2026-09-25）**：MIR 内部控制步长现在与参考采样周期一起设为控制周期，修复只设 sampling 导致预测仍乘默认 10 ms 的问题。追球误差按命令窗末时刻比较目标。新增低层 MIR 预测诊断与 `tools/probe_ball_prediction.py`；单窗 nominal 偏差小不能排除闭环相位偏差，见 experiments §8.19.1。

**参考时间契约统一**：内置 MIR 与外部窗口都包含样本 0 锚点，QP 首个未来结点和
误差诊断统一使用样本 1。外部窗口仅在成功 commit 后推进；内置 MIR 每周期重建，
不再参与外部窗口的过期/耗尽处理。清除异步参考遗留计数和未使用的 seed 时间，
重新配置或 reset 时清零 seed 序号诊断。详见 [psf.md](psf.md) §4。

**候选解验收（2026-09-22，开发中）**：新增共享 `safety::checkAnalyticState` /
`checkCubicSegment`；离线和发送路径统一比较容差，恒 jerk 段检查端点及内部
q/v 极值。MPC 对原始/裁剪后解计算物理单位行残差，并检查整段预测轨迹。
候选解验收与 solver 收敛标志分离。当前严格验收暴露了现有 CBF 闭环测试的
残差问题，尚未完成收敛修复，不能视为已通过全量回归的产品版本。
C++ 的 `captureFirstRejectedQp(true)` 可在 configure 后启用首个拒绝候选的
内存快照（诊断用途，有分配，无文件 I/O）；尚未捕获 solver 内部 warm-start
历史，也未完成同一失败 QP 的重放归因。详见 [technical.md](technical.md) §8.1。
soft CBF 的 post-clip slack 修复已加入：只修复执行 jerk 造成的 barrier 行残差，
不修复硬 q/v/a/j 行；双臂 6d 默认 200 次迭代仍会因真实硬运动学出盒而拒绝。
这表示有限迭代候选未通过验收，不表示 soft CBF 使 QP 不可行；只要硬运动学
约束有可行点，非负无上界 slack 可以满足有限的 CBF 下界。

后置 jerk filter 已移除（C++ 配置、Python 绑定、低通/slew 逻辑和历史状态）。
运行时使用 MPC 返回的 jerk 计算解析状态，避免滤波改变已验证动作。

2026-09-21 hard-CBF 审计：`MPCSolver` 对 jerk 裁剪后的预测方案置零 slack 并复核
CBF 行，超过 10 μm 的残差返回失败，避免接受违反硬约束的 capped iterate。
这不是持续可行性保证。
实验及原始 QP 独立可行性检查见 [experiments.md](experiments.md) §10。
`CbfConfig::enable_safety_rows` / `enable_decay_rows` 现已通过 C++ 和 Python
独立控制两类约束，默认均开启，供消融实验使用。
默认关闭的 `decay_full_horizon` 已实现全预测时域相邻节点衰减实验；当前
500 mm / 24 行对照仍失败，高迭代预算明显超时，尚不是产品修复方案。

**配置入口收敛（2026-09）**：`MicroiMPCConfig` 只保留
`reference_strategy::{Regulate, Mir, ExternalWindow}` 一个选择器；
`reference_policy` 退化为 `runtime_status()` / `ControlStepResult` 的运行态诊断，
不再可配置。`mpc.reference_mode` 与外部窗口 mailbox 均由策略单向派生。

**目标闭环（2026-09）**：`updateTarget()` 发布最新目标；每个控制周期同步执行
MIR → 校验 → MPC/CBF，从已提交 command 接续，窗口固定为 horizon+1 个状态。
取消内部参考工作线程和异步进度补偿，MIR 纳入 16 ms 工作预算；详见
[psf.md](psf.md)。
低层 `MirRealtimeSource` 同样统一为 `horizon=N` → N+1 个解析状态，
删除实时源的 frame 上限配置、双采样分支和 command 起始状态裁剪。
新应用以 `reference_strategy` 选择 Regulate/MIR；`PositionMpc` 更名为 `MPCSolver`。
发送路径拆为 prepare/commit，移除发送层独立 MIR landing 覆盖。
接口、并发边界和迁移见 [psf.md](psf.md) §2–§3、§11。

**冗余清理（2026-09，历史记录）**：删除 `TrackConfig::enabled`，不再从
`mpc.reference_mode` 反推策略；独立 QP 保留 `ReferenceMode`。`ReferenceBuffer`
的位置读取直接复用状态样本，不再复制位置数组。清除不可达返回代码及只写的设定点缓存。

**PSF 无状态重构（2026-09）**：`ExecutionState` 执行状态机、`ControlMode` 兼容视图、
每窗 `StoppableBackup` 备刹校验、`TrackConfig` 的 deviation / backup 系列字段，
以及由此派生的 `FallbackBraking` / `Held` 轮转与重接续守卫全部删除。`computeStep()`
现在是无状态预测安全滤波器：CBF 行 + 四阶限幅盒是安全边界，`active_cbf` /
`nominal_error_rad` / `reference_age_s` 是纯诊断，参考缺失或过期时用 SGR 可停车
保持设定点停在当前 command。下文 §9 中依赖备刹协议与状态机的段落是 0.3.0 的
历史实施记录，不再是当前架构。

本路线图系统梳理 **MicroiMPC** 核心控制内核、动态参考执行架构、几何安全接口与底层传输栈的**开发进展、版本基线、待决需求与演进技术路径**。

详细算法推导见 [regulate.md](regulate.md)，环境与逆运动学扩展依赖见 [mora_todo.md](mora_todo.md)，实机通信规程见 [protocol_agilebot_realtime.md](protocol_agilebot_realtime.md)。

---

## 1. 核心运动控制流水线全景

系统遵循分层架构设计，支持两套正交的参考策略：
1. **静态目标控制（SGR: Stoppable-Goal Regulation）**：
   通过 `setGoal(q_g)` 设定远端目标，每个控制宏步（$16\,\mathrm{ms}$）基于关节加加速度物理饱和界，将设定点非线性投影至相空间可停车集合，预测时域末端强制收敛至静止状态 $(v_N, a_N) \to (0, 0)$；
2. **动态参考预测安全滤波（PSF）**：
   通过 `MirNominalSource`（静态参考）或 `MirRealtimeSource`（动态目标跟随）在慢速线程生成包含 $(q, v, a, j)$ 全状态时序的参考轨迹窗口（`NominalWindow`），由无锁单生产者-单消费者缓存输入。时域末端允许保持非零巡航速度，参考只进 QP 代价，安全由 CBF 行与四阶限幅盒保证；
3. **安全执行与求解内核**：
   两种模式共用同一套预测时域常加加速度二次规划（QP），在当前构型处计算带符号欧氏距离并构造离散控制屏障函数（CBF）约束行；底层发送层通过解析三次多项式重采样，向 Agilebot 控制柜稳定下发 $1\,\mathrm{ms}$ 连续轨迹流。

---

## 2. 功能完备度审计矩阵（已实现 vs. 待实现）

| 功能子系统 | 生产已就绪基线 (Implemented) | 演进中技术缺口 (Roadmap Target) |
| :--- | :--- | :--- |
| **预测控制求解器** | • 窗口常 jerk 稀疏二次规划，默认 PIQP（`QpBackend::kPiqp`）<br>• Clarabel 与 OSQP 同库可选 | • 基于自适应步长的实时 SQP 求解器 |
| **点目标镇定** | • SGR 相空间可停车集合解析投影算子<br>• 终局时间最优收尾停稳协议（MIR 状态接续） | • 笛卡尔空间直接目标输入封装（`setCartesianGoal`） |
| **几何安全屏障** | • 构型空间离散时间一阶 CBF 不等式<br>• 基于极限减速度投影的动态制动预留裕度（Brake Margin）<br>• 序列凸规划（SCP）多步重锚点迭代机制 | • 三阶高阶屏障函数（HOCBF）代数约束<br>• 显式终端可停车集合硬约束消除软松弛 |
| **动态参考滤波** | • Track / PSF 模式与 `MirRealtimeSource` 实时信号跟踪源<br>• 无状态预测安全滤波（CBF 行 + 限幅盒） | • 弧长几何路径参数化与动态进度调度（RMPCC / `Yielding`）<br>• 跨同伦分支的在线路径自适应更新 |
| **全局路径规划** | • 离线 `WorkspacePlanner`（工作空间直线阻断评估）<br>• 离线 `RrtPlanner`（基于 MORA 场景克隆的 RRT-Connect）<br>• 路点顺行步进控制器（`walkViaChain`） | • 异步常驻在线规划守护线程<br>• 基于停滞信号（`stalled`）的动态自主同伦重规划触发 |
| **硬件协议与传输** | • Agilebot C12A 原生二进制无依赖编解码器（TCP:5604）<br>• UDP:5605 实时伺服状态观测旁路与自适应时延估计<br>• 16 ms 宏步至 1 ms 微步的解析三次多项式保真插值 | • 双控制柜硬件时钟硬同步规程 |
| **环境与感知接入**| • 最多 4 个预注册、固定形状动态障碍物位姿单槽覆盖写缓存 | • 3D 点云在线滤波、快速凸分解与不可变快照原子替换 |

---

## 3. 系统核心模块演进现状

| 模块名称 | 源码路径 | 算法状态与关键数据结构 |
| :--- | :--- | :--- |
| `StateEstimator` | `estimation/` | 跟踪已发解析指令 $(q, v, a)$，为每轮 QP 提供无相移初值；闭环时延交叉相关估计。 |
| `regulateSetpoint`| `reference/` | 基于加加速度极限计算相空间可停车区间 $[\underline{d}, \overline{d}]$，完成目标人工平衡点投影。 |
| `MPCSolver` | `mpc/` | 组装稀疏矩阵，决策变量为分段常加加速度 $w_k$；内嵌变量非量纲化与行平衡缩放。 |
| `SafetyLimiter` | `safety/` | 物理位置、速度、加速度与加加速度四阶限幅盒在单步离散时间上的解析交集投影。 |
| `CollisionQuery` | `collision/` | 层次包围盒碰撞检测，提取最近接触特征对 $(h, \nabla_q h)$；见证点时间迟滞滤波。 |
| `MicroiMPC` | `runtime/` | 统一顶层调度器，无状态预测安全滤波：`ReferencePolicy` 选择参考来源，安全由 CBF 行与限幅盒承担。 |
| `RealtimeLoop` | `runtime/` | 16 ms 宏周期驱动、三次多项式展开、逐毫秒限幅校验与 TCP ACK 流水线管理。 |


MORA 与 MIR 是硬依赖：MIR 只生成参考轨迹（终点停稳、离线时间参数化、对照基准），不进每窗 QP，见 [product.md](product.md) §7。运行期是否用 CBF 由 `CbfConfig::enabled` 决定。

## 4. 实机要点

- 默认 TCP :5604；UDP :5605 可选；`use_rpc` 才拨 NNG :5600。

- batch 要 seq 0 握手。`startup_hold_segments` 先灌静止包。

- 上实机必须带 `--start` / `START`（没有默认 `getJointsFeedBack`）。

- 发前校验：逐个 1 ms frame 检查解析 q/v/a/j 关节盒。

- `segment_wall_budget_s` 只算除 ACK 以外的活；`ack_timeout_s` 不要短于一窗。

- 收尾等待：ACK = 入队不是播完；开反馈按 `FeedbackJointState.time_stamp` 等播完（提前结束），无反馈等 `drain_after_last_s`（默认 60 ms ≈ 上一段 + 本段 + 余量）。不要关反馈又只等一窗就拆 TCP。

- 上机顺序：`--hold` → `--replay-deg`（无 QP）→ 空旷 `--delta-deg` → 再 `--cbf`。四步验收的完整说明在 [protocol_agilebot_realtime.md](protocol_agilebot_realtime.md) §6。

- `TRACE` 已有每包 slack / h / 限幅比 / 求解耗时、真最小间隙与对标识（`min_clearance_m` / `closest_pair`）、对向（`opposing_rows`）、停滞（`stalled`）与未收敛计数（`unconverged_steps`；`max_consecutive_unconverged > 0` 时连续未收敛升格为安全事件停发）。`result.servo_delay_s` 给出 command→servo 延迟（交叉相关），标到 `CbfConfig.brake_delay_s` 后制动裕度才定量成立。光滑值若做了，必须和真距离对照。

## 5. 怎么跑

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure
```

| 入口 | 内容 |
| --- | --- |
| `microi_mpc_direct_p2p_cbf` | 直连 P2P + CBF |
| `microi_mpc_nullspace_escape_experiment` / `_finite_obstacle` | 零空间机制 A/B：park→load 正面阻挡和有限箱场景，见 [experiments.md](experiments.md)“当前零空间实验”；按 1 mm slack 门限停止 |
| `microi_mpc_rrt_regulate` / `python example/python/realtime.py` | `USE_RRT` 对 PSF 和 Regulate 是同一条离线路点链。Regulate 逐点 `set_goal`；PSF 逐点 `update_target`。`USE_RRT=False` 时两条都是起点直达终点 |
| `python example/python/realtime.py --strategy psf` | PSF：每窗由内部 MIR 从当前 command 状态生成名义窗口（`--mode direct|optimize-fast|optimize|predictive`，默认 optimize）→ MPC-CBF 滤波；离线预览 + 可选 scene_viz。`--plot` 画每步命令态的最小距离和各轴 q/v/a/jerk |
| `python example/python/rrt_track_pipeline.py` | RRT 链 → MIR 逐点参考 + settle 切换（位置/速度带、连续包数、超时中止均可配）→ Track 执行；事件触发时重定时当前点，RRT 不再重算 |
| `microi_mpc_regulate_realtime --dry-run` / `--ip` | C++ 发送环 |
| `python example/python/teach_pendant.py` | MORA 示教器记关节 |
| `python example/python/dual_arm.py` | 双臂 P2P 三模式对比：`direct` 12 维直连（中途穿深 −32 mm）/ `6d` 两实例 Track + 事件重规划（到达，+28.7 mm）/ `12d` 统一 12 轴单 QP（到达，+45.4 mm）；`--bench` 计时（12D mean≈6D 两 QP 之和），`--no-cbf`、`--plot`（回放默认开，`--no-viz` 关闭） |
| `python example/python/dual_arm_logistics.py` | 双臂物流往返：两实例 Track，同时出发，到达即接下一段 |
| `python example/python/ball_track_demo.py` | 双臂各追一个小球：两实例 Track + `MirRealtimeSource`；`--mode ruckig|fast|optimize|predictive`（默认 optimize）、`--compare`、默认回放两臂轨迹与两球（`--no-viz` 关闭）、`--plot` 保存曲线 |

## 6. 路线

当前实现包括实时层闭环（参考策略 + CBF + 发送环；Regulate 下即 SCM）和预注册固定形状障碍的位姿更新。完整产品仍缺三项能力：**动态拓扑或点云环境、笛卡尔目标入口、在线选择绕行方向**。前两项依赖 MORA 接口，明细见 [mora_todo.md](mora_todo.md)，建议顺序如下：

```text
① 点云 → 多凸块（MORA，C++）     先离线 PLY 打通「分解 → 距离查询」
② ReplaceSource + 读者快照（MORA）静态 CAD 仍在，相机层可热替换
③ 少分配的 DetectCollision（MORA）给 16 ms 窗留出算术时间
④ 本库 CollisionQuery 改读快照     CBF 公式不动
⑤ 本库 setCartesianGoal           调现有 C12A IK，只包一层，不重写 IK
⑥ 规划层 / 绕行方向切换       离线 RRT 已实现（0.2.0）；剩线程、数据交接缓存、停滞触发（threads.md）
⑦ 延迟标定 + 真机闭环验收          按 protocol 的四步验收
```

⑤ 不依赖 ①–④；⑥ 的离线部分（0.2.0，见 §8）不依赖动态快照，上线版还需要 ④ 的动态快照与停滞诊断；⑦ 贯穿始终。感知线程与实时层的角色边界在 [threads.md](threads.md)。

顺滑（快速抖动）的根因与分期路线见 [survey.md](survey.md) §5：短期修求解器截断与窗间 jerk 连续性，中期参考轨迹 + QP 安全滤波分层，长期 HOCBF / 终端约束。不改变 ①–⑦ 的排期，短期项可穿插进行。

被明确排除的东西：把预测时域拉到秒级、在实时层注入切向偏置（零空间逃逸率的完整注入点分析见 [sgr_nullspace_escape.md](sgr_nullspace_escape.md)）、把 OcTree / ESDF 当实时层几何、在本库实现凸分解或第二份场景图。理由分别见 [regulate.md](regulate.md) §8、[survey.md](survey.md) §4。

实时层与规划层的职责边界见[设计前提](README.md#设计前提)。

## 7. 已完成记录：0.1.0 动态障碍位姿缓存

本节记录 0.1.0 已完成的设计和验收结果，不是待执行计划。当前路线以第 6 节为准。

### 7.1 交付范围

0.1.0 没有接点云或环境快照，只处理**启动时已经注册、形状和数量固定、运行中只改变世界位姿**的动态障碍。调用方慢线程默认每 200 ms 产生一帧障碍位姿，MicroiMPC 的 16 ms 实时线程在窗首应用最新帧，再用 SCM 重解 QP。

0.1.0 已交付以下能力：

- `dynamic_obstacles.h` 定义数据约定、单生产者/单消费者、只保留最新一帧的缓存、全量校验和诊断。

- `SceneLoaderOptions::dynamic_device_ids` 将动态设备注册为 `ObjectGroup`。

- `CollisionQuery::applyDynamicFrame` 应用位姿帧；`MicroiMPC::submitDynamicObstacleFrame` 提交普通数据。实时线程在窗首读取最新帧并重置接触迟滞。

- Python 绑定、单元测试和真实场景闭环测试已经覆盖“障碍靠近后余量变小、移远后恢复”。

- `tools/probe_dynamic_frames` 生成测试帧；`dynamic_obstacle_cbf.py` 运行真实 SCM 并记录命令。

- `scene_viz --dynamic` 将命令和障碍快照组装成 MORA `PathVisualizationTrack`。查看器只支持左右键逐帧查看，不参与控制决策。

这里的“避障”仍是 SCM：障碍挡住目标方向时减速、停住并上报；障碍移开后继续朝原关节目标运动。不做 RRT、绕行方向切换或自动绕行。

```text
程序生成的障碍轨迹（默认 5 Hz，可配置）
    │
    ▼
调用方慢线程：生成 DynamicObstacleFrame
    │  单生产者单消费者、只保留最新一帧的缓存；不调用 MORA
    ▼
16 ms 实时线程：窗首取最新帧 → SetTransform → reset hysteresis
    │
    ▼
MORA DetectCollision（自动刷新 broadphase）→ CBF → SCM → 16×1 ms
```

### 7.2 为什么先做位姿缓存

MORA 的 `ObjectsBase::SetTransform()` 已经更新 FCL transform 和 AABB；下一次 `DetectCollision()` 会先执行 `CollisionChecker::Update()`，因此移动已有障碍不需要改 MORA。真正的并发约束是 MORA 环境非线程安全：慢线程不能一边 `SetTransform`，实时线程一边查询。

0.1.0 采用**位姿缓存 + 实时线程应用**：

- 慢线程只写普通数据，不持有或修改 `PlanEnvironment`。
- 实时线程独占 MORA 环境，只在一个 16 ms 窗开始时应用完整帧，然后查询。
- 不需要 clone、双环境或原子环境快照；新增成本只发生在有新版本的窗。
- 接口按“版本化环境更新”设计，不把 MORA `SetTransform` 暴露给调用方。未来点云后端可把同一消费语义换成不可变快照，而不改变 SCM。

这条路线只适合固定形状/数量的障碍。点云分解会改变凸块数量和拓扑，仍留给后续版本的快照后端。

### 7.3 数据约定

```cpp
struct DynamicObstaclePose {
 ObstacleId id;
 mora::SE3 tf_world_obstacle;
};

struct DynamicObstacleFrame {
 std::uint64_t sequence;
 SteadyTime source_time;
 std::array<DynamicObstaclePose, kMaxDynamicObstacles> poses;
 std::size_t size;
};
```

- 障碍在启动冷路径注册，ID 稳定且映射到 MORA 已有对象；运行中不增删、不改形状。
- 每帧必须包含全部已注册动态障碍且每个 ID 恰好一次。未知、重复、缺失 ID，非有限位姿，倒退的 sequence/time 都拒绝。
- 第一版 `kMaxDynamicObstacles >= 4`，禁止实时层动态分配。
- 缓存是单生产者/单消费者有界队列；实时线程一次取走，应用 sequence 最大的一帧。生产过快时丢旧帧并计数，不积压历史环境。
- `source_time` 使用单调时钟；诊断分别记录 frame age、sequence、应用时间、丢帧数和拒绝原因。

建议的公开边界是 `submitDynamicObstacleFrame(frame)`；它只复制和校验普通数据，不直接改环境。内部环境应用接口保持私有，为未来 snapshot handle 留出替换点。

### 7.4 调度与安全语义

| 项 | 0.1.0 约定 |
| --- | --- |
| 慢速参考层周期 | 默认 200 ms，可配置；测试 50/100/200/500 ms |
| 过期阈值 | 默认 600 ms，即连续约 3 个默认更新周期没有新帧 |
| 过期动作 | 不再朝目标前进，进入停车/保持并上报；新鲜帧恢复后可继续原目标 |
| 障碍速度 | 每个障碍配置 `max_speed_m_s`，超出相邻帧位移上限则拒绝该帧并停 |
| 帧间余量 | 动态 pair 使用 $d_{dynamic}=v_{obs,max}(t_{age}+T_{window}+t_{brake})$ 追加到安全距离 |
| 同窗一致性 | 每窗最多应用一帧；该窗全部 CBF 行使用同一 sequence |
| hysteresis | 应用新帧后清空 witness hysteresis，避免旧的接触点对绑定到新障碍位姿 |
| 无更新窗 | 不调用 `SetTransform`，直接复用当前环境 |

帧间余量只加到包含动态障碍的 pair，不能抬高所有静态 CAD 行。若余量已使目标方向不可行，正确结果是停，不是用松弛量换取更大的 slack。`max_slack > 1 mm` 仍拒绝在线发送。

### 7.5 实现过程

#### M0：验证 MORA 基础能力

- 在独立测试中注册一个 box，循环 `SetTransform` 后调用 `DetectCollision`，验证距离、最近点和法向随位姿变化。
- 验证 1 个与 4 个障碍的 `SetTransform + DetectCollision` p50/p95/p99；目标是加上现有 QP/fill/gate 后仍小于 16 ms。
- 验证对象 ID 到 MORA 对象的稳定映射，以及 unknown/missing object 的失败行为。

#### M1：固定障碍注册与位姿缓存

- 冷路径注册 `DynamicObstacleSpec{id, mora_object_name, max_speed_m_s}`；只引用 MORA 环境已有对象，不维护第二份几何。
- 实现固定容量、单生产者单消费者缓存、sequence/time 校验、只保留最新一帧的取走语义和 dropped/rejected 计数。
- 先用程序生成的单移动箱体：远离 → 靠近 → 完全阻挡 → 静止 → 移开。

#### M2：SCM 窗首应用

- 在 `computeStep()` 的碰撞查询前调用一次 `applyLatestDynamicFrame()`。
- 只由实时线程执行 MORA `SetTransform`；应用完整帧成功后才更新 active sequence。
- 一帧部分失败时不保留半更新环境：应用前保存旧 pose，失败则全部回滚并进入保持。
- 对动态 pair 加帧间运动余量；增加 过期/速度上限/版本诊断。

#### M3：状态机与恢复

- 状态为 `Fresh`、`StaleStopping`、`StaleHeld`、`FrameRejected`。
- `Fresh → StaleStopping` 后只允许 jerk/acc/vel 连续地刹停；不能直接重复当前位置造成命令导数跳变。
- 新鲜合法帧到达后重新评估 CBF；安全且 slack 未超标时恢复原目标，否则继续保持。
- 障碍完全挡路与过期必须区分诊断，方便未来点云链定位是“真的挡住”还是“环境没更新”。

#### M4：MORA `traj show` 动态障碍（indexed track 已实现）

- MORA `PathVisualizationConfig::SetTracks` 接收每个路径点的机器人关节与完整动态对象快照；该接口只依赖 MORA 自己的 `PathVisualizationTrack` 类型，不依赖 MicroiMPC。

- `PathVisualizationBuilder::LoadEnvironment()` 在创建 OSG 环境节点时保存 `object_name → osg::MatrixTransform` 映射。固定障碍集合在 viewer 启动时建图，运行中不重建 mesh。

- `PathTrackingHandler::Seek` 先应用 indexed object snapshot，再提交机器人索引；任一对象更新失败时整次切换拒绝。

- MORA 只支持 Left/Right 点动当前 track、Up/Down 切换 track；不提供 Live buffer、后台 producer、过期 HUD、播放时钟或自动播放。

- `traj show` 不读取 SCM 实时线程正在修改的 `PlanEnvironment`。MIM 先完成控制并记录同源命令/障碍帧，再构造完整 indexed track；可视化不反向参与安全决策。

- 保持旧 `ShowPath` / `ShowPaths` 调用兼容：没有动态帧来源时行为、键盘控制和碰撞调试与现在相同。

- 每个 sample 必须包含相同完整对象集合；未知/重复对象名或非法 SE3 在 viewer 启动前拒绝，不在运行中增删 OSG 节点。

#### M5：1/4 障碍集成与压力测试

- 单障碍做功能验收；4 障碍做 CBF 行切换、soft-min、opposing 和实时预算压力验收。
- 慢速参考层周期扫 50/100/200/500 ms，障碍速度扫到声明上限；记录最小真实间隙、slack、未收敛、过期次数与 work p50/p95/p99。
- 失败注入：丢帧、重复 sequence、时间倒退、NaN pose、未知/缺失 ID、超速和生产线程退出。

### 7.6 MORA `traj show` 现状与改造方案

MORA 的碰撞环境和 `traj show` 可视化能力要分开看：

- **碰撞支持动态位姿**：已有 `SetTransform` 和查询前 broadphase `Update()`。

- **indexed track 已支持**：MORA viewer 保存直接命名对象对应的 transform node，`Seek(index)` 原子应用同索引的机器人关节与障碍快照；MIM 不再自建或直接移动可视节点。

- **`ObjectGroup` 仍有缺口**：当前 MORA `LoadObjectsTracked` 展开组内几何时不登记组节点，不能用组名驱动整组可视变换。MIM 合成 box/sphere 在 viewer 中注册为同名直接对象；复杂动态设备组要等 MORA 提供组级 tracked node。

- **无在线显示**：MORA 已删除 Live frame/buffer/update callback；OSG 只显示 viewer 启动前构造好的 indexed samples，不与 MIM 控制线程并行。

- **Viser 只作辅助对照**：它已有 `RenderedObject.update_pose()`，可复用相同帧做 Web 展示，但不能替代 0.1.0 对 OSG `traj show` 的交付。

### 7.7 验收标准

| 场景 | 通过条件 |
| --- | --- |
| 静止动态障碍 | 与同位姿静态障碍的 $h$、最近点、法向和 SCM 命令在容差内一致 |
| 单障碍靠近 | sequence 单调，动态余量随 frame age 增长，SCM 连续减速且不穿障 |
| 完全阻挡 | 停车并保持，上报 blocked；不生成切向偏置或隐式 via |
| 障碍移开 | 保留原目标，合法新帧到达后自动恢复 |
| 600 ms 过期 | 连续刹停到保持，上报过期；不拿过期位姿继续前进 |
| 坏帧/超速帧 | 整帧拒绝、环境不半更新、进入安全状态并报告原因 |
| 4 障碍压力 | 无数据竞争、无堆增长；`computeStep + fill + gate` p99 小于 16 ms |
| MORA `traj show` | 机器人轨迹和 1/4 个动态障碍同屏；HUD sequence/age 与控制日志一致，旧静态调用不回归 |
| 控制/显示一致性 | 控制与 viewer 使用相同源 frame sequence；两边可跳帧，但不拼接半帧，也不共享可变环境 |

### 7.8 版本边界

- 点云 IO、滤波、分割、凸分解、动态凸块增删或变形。
- MORA 不可变环境快照、`ReplaceSource` 或双环境交换。
- `traj show` 运行中新增/删除对象或替换 mesh；0.1.0 只更新启动时已有对象的位姿。
- RRT、路图、homotopy、自动切换绕行方向和笛卡尔目标入口。

后续点云版本复用 `DynamicObstacleFrame` 的 序号 / 时间 / 过期 / 诊断语义，但把“固定对象位姿数组”替换为 MORA 发布的不可变环境的快照句柄。届时慢线程构建完整环境，实时线程只原子切换句柄，不再逐对象 `SetTransform`。

## 8. 已完成记录：0.2.0 离线 RRT 路点链

本节记录 0.2.0 已完成的慢速参考层验证。在线规划线程仍属于后续工作。

### 8.1 交付范围

目标形态是 RRT 慢速参考层 + QP 实时层：规划线程在自己的 Scene clone 上做 RRT 或路图搜索，再通过缓存发送下一个路点；实时层只调用 `setGoal` 跟踪。0.2.0 已在线程外验证完整链路，但没有加入规划线程和路点缓存：

```text
RrtPlanner（离线，MORA RRT-Connect，场景 clone）
    │ 路点链 q_0 … q_N（绕行路线类别决策在这里）
    ▼
walkViaChain：挨个 setGoal(via_i) → computeStep 到停稳 → 下一个 via
    │
    ▼
SCM 实时层（每 via 仍是纯 SGR + CBF，看不到整条链）
```

0.2.0 已交付以下能力：

- `RrtPlanner` 封装 MORA RRT-Connect。规划环境来自 `PlanEnvironment::Clone()`，不与实时层共享可变状态。

- `walkViaChain` 对每个路点调用 `setGoal` 和 `computeStep`，停稳后再进入下一路点。slack 超过 `kBarrierHoldM` 或步数超限时中止，并报告路点编号。

- `example/rrt_regulate.cpp` 提供 park→load 演示和 CSV 导出。

- `example/python/realtime.py` 的 `USE_RRT` 对 PSF 和 Regulate 是同一条路点链。Regulate 逐点 `set_goal` 并走预览、可视化和可选实机；PSF 逐点 `update_target`。`USE_RRT=False` 时两条都是起点直达终点。

- C++ 测试覆盖深穿路径、直接连通路径、穿障起点拒绝和真实场景全链走行；Python 绑定由 `tests/python/test_rrt_planner.py` 覆盖。

### 8.2 三个必须同步的配置

离线调通时发现以下三个配置必须保持一致：

#### 规划余量与实时层气隙一致

`RrtPlannerConfig::safe_distance_m` 是 RRT 校验器使用的余量；默认 0 只拒绝穿透。若路点到障碍的距离小于实时层 CBF 气隙，实时层会停在安全约束前，无法判定该路点已经到达。

C12A 装载点的物理净空约为 5.6 mm，因此 15 mm 气隙不可达。演示和测试将规划与执行两端都设为 5 mm。

#### 离线走行使用实机窗口

`walkViaChain` 的每一步都是一个 SGR 窗口，前瞻长度为 `control_period × horizon`。若直接使用通用离线工具的 4 ms 默认值，前瞻只有 64 ms，每窗口在保证能停住的前提下只能推进约 0.49 mrad，整臂实测速度约 1 mrad/s。

代表实机行为时，必须显式设置 16 ms × 16 = 256 ms：`control_period = kAgilebotSegmentPeriodSeconds`、`mpc.horizon = 16`、`mpc.polish = false`。

#### 规划与执行加载同一场景

规划与实时层必须使用相同的 `SceneLoaderOptions`，尤其是 `load_flange_tools`。若 RRT 按裸臂规划，而实时层加载了工具，CBF 可能在目标前约 0.5 rad 处停止，导致路点无法完成。

完整的 RRT 参数说明见 [tuning.md](tuning.md) 第 1 节，包括离散校验分辨率、连接角、局部采样和惰性校验。

其中 `discrete_check_time_s` 只作用于 `kRuckigJoint` 插值和轨迹后校验；默认的 `kLinearJoint` 只使用角度分辨率。

### 8.3 验证数字

| 项 | 结果 |
| --- | --- |
| park→load RRT | 30 ms 量级、3 路点（含首尾）、路径 2.93 rad、min clearance 5.6 mm |
| 直线对照 | 该直线路径穿入机器框架约 37 mm；没有 CBF 时，SGR 无法安全通过（`direct_p2p_cbf` 的既有结论） |
| SCM 全链走行 | 631 步 ≈ 10.1 s，终点误差 8.9 mrad（< 10 mrad settle），min 真实间隙 11.7 mm ≥ 0，slack ≤ 0.95 mm |
| 单测 | 7 个 RRT/走行用例全过（含场景缺失跳过）；全程无穿透断言 |

### 8.4 版本边界

- 规划线程、路点缓存和停滞触发；接口约束已经写入 `threads.md` 第 3、4 节，计划在后续版本接入。
- 实机上 RRT（`RealtimeLoop` 不动；0.2.0 的走行是离线 `computeStep`）。
- RRT 在线重规划 / 经验库（`RetrieveRepairRRT`）、动态障碍参与规划（规划层仍看静态场景 clone）。
- 绕行路线类别锁定与绕行方向翻转抑制（`regulate.md` §8；离线链天然锁定绕行方向，上线才需要）。

## 9. 0.3.0 轨迹能力与安全执行（已实现）

本节是 0.3.0 的**实施计划与状态记录**；现行 PSF 设计见 [psf.md](psf.md)，当时的 Track/Fallback 状态机归档在 `archive/notes/track_fallback_state_machine_0_3_0.md`。它把 [survey.md](survey.md) §5 的中期方向（参考轨迹生成运动、QP 退回安全滤波）实施：`Regulate`（静止目标）保留，新增 `Track`（移动参考轨迹跟踪），持续可回退能力抽为独立安全约定 `StoppableBackup`。`RealtimeLoop` 仍是唯一的 1 ms command 位置流出口，1 ms 填充、校验和 ACK 记账不变。本计划与 §6 的 ①–⑦ 并行推进。

**实施状态**：前置（`ReferenceValidator` / `StoppableBackup`）、A（`PositionMpc::ReferenceMode::kTrack`）、B（`NominalSource` / `MirNominalSource`）以及 C 的 sequence / source time / age、只保留最新一帧的参考窗口缓存、从 command 状态重接续已实现，C++ 测试覆盖前置契约、制动验证、Track 跟踪与运行时模式机，Python 绑定覆盖端到端。**参考走完是正常结束**：在窗口末端停到终点并继续跟踪该端点直到 command 收敛；`stale_after_s = 0` 关闭过期停机（预计算窗口在被走完前一直有效），`backup_message` 报告回退拒绝原因。`TrackConfig` 默认关闭，`Regulate`（SGR）行为不变；本节的“后续阶段”（几何路径、进度管理、在线路径更新）未做，逐轴可停车投影仍不等于碰撞环境下的递归安全证明。

路径点、轨迹采样点和静止目标是三种不同语义：几何路径点是描述，轨迹采样点是时间描述，静止目标是控制语义。原始路径点不直接等价于独立 `setGoal()`。

### 9.1 交付范围

```text
上层目标 / 参考轨迹运动 / 路径进度
        │
        ▼
ReferenceValidator → Governor / MIR → NominalSource
        │  q/v/a/j 参考窗口 + sequence / source time / age
        ▼
MPC-CBF 窗口 QP：Track 代价；CBF 行仍只约束预测 command
        │  候选前缀 + 已验证制动尾段（StoppableBackup）
        ▼
提交：只有实际发送的前缀推进 command 状态、回退缓存和参考进度
        │
        ▼
RealtimeLoop 1 ms command 位置流（不变）
```

- **三种状态**分开维护：`NominalState`（参考，只读）、`FilteredState`（候选，待发）、`CommandState`（已发，下一窗唯一真实起点）；MPC 与参考轨迹生成都从 `CommandState` 接续，不用 nominal 或 servo 当起点。
- **状态机**：参考策略 `ReferencePolicy::{Regulate, Track}` 与安全执行状态 `ExecutionState::{Following, Deviating, FallbackBraking, Held}` 正交维护；`Fallback` 属于执行状态，不是第三种参考。异常制动从最后实际发送的 command 边界接续已验证刹停，policy 保持 Track，制动力走完后进 Held 等待重接续。`Yielding`（降低参考进度）尚未实现。`ControlMode` 仅作兼容压缩视图。（0.3.0 状态机已删除，原文见 `archive/notes/track_fallback_state_machine_0_3_0.md`。）
- **输入准入** `ReferenceValidator`：NaN/Inf、维度错误、时间倒退、非法版本、越界静止目标拒绝并保留上一合法参考；声称可直接执行但导数不一致或超限的轨迹不静默重定时。
- **参考轨迹源** `NominalSource`：包装 MIR（`mirPlanStates` / `RealtimeSignalTracker`）；MIM 实时路径不依赖 MIR 内部状态机，MIR 不读障碍、不决定 CBF 是否满足、不直接改 `CommandState`。
- **诊断**：参考策略 / 执行状态、偏离量、`max_slack`、真实净空、fallback 次数、回退有效性 / 拒绝原因（`backup_message`）、参考 sequence/age 进 TRACE。

### 9.2 安全语义：目标与回退分离

| 参考策略 / 执行状态 | 正常性能目标 | 必须维护的安全条件 |
| --- | --- | --- |
| `Regulate`（策略） | 朝能停住的静止设定点运动 | 候选命令及回退满足约束 |
| `Track`（策略） | 跟踪移动参考轨迹状态，不在每窗主动停车 | 接受动作后仍保留有效回退 |
| `FallbackBraking` / `Held`（执行状态） | 执行已验证的制动方案 | 制动全过程满足约束，持续监控环境有效性 |

- Track 允许 $v_N\ne0$，但要求预测末端落在回退可行域 $\mathcal X_B(t_N)$ 内，且连接段与制动尾段都要验证；验证对象是**实际准备发送的运动**（含求解结果越界限制、limiter、1 ms 填充），验证原始 QP 解后再改命令会破坏验证依据。
- CBF 只约束预测 command 状态，nominal 只进代价；`max_slack > 1 mm` 仍是停止线，不因追参考放宽或用松弛量换取安全约束。
- 动态环境里静止不等于永久安全。回退验证必须声明障碍运动假设、快照 age、通信排队和不可撤销已发前缀的覆盖；旧方案失效且新方案未通过时报告**失去回退依据**，走既有二类停止，不把该动作称为已证明无碰撞的 backup。
- 逐轴可停车区间、软终端惩罚和 brake-aware CBF 都不等于碰撞环境下的递归可行证明；0.3.0 的回退集只是工程内近似，域外状态明确拒绝。

### 9.3 每窗提交协议

1. 初次进入 Track 前，从 command 边界建立并验证初始回退方案。
2. 每窗生成 nominal，QP 给出候选 command 时域。
3. 验证候选连接段及其末端制动尾段；成功才提交第一执行窗，并缓存剩余安全续接。
4. 新候选失败时，在旧方案仍然有效的前提下执行其剩余部分，不临场寻找停车动作。
5. 只有实际提交的命令推进 command 状态、缓存索引与参考进度；缓存绑定场景版本、状态边界和时间有效范围。

### 9.4 开工前置：设计变更同步

引入移动参考和每窗 nominal 重算涉及现有架构边界，编码前先完成文档变更：

- `AGENTS.md` 硬规则与 `product.md` §7：把「MIR 不进每窗 QP / 不做每窗重规划」改为新边界——参考轨迹可每窗重算，安全仍归 CBF，MIR 不读障碍、不参与避障。
- `survey.md` §5、`regulate.md`：写清 SGR 与 Track / Fallback 的关系（SGR 是静止参考 + 静止终端的特例，继续服务静止目标和 Fallback）。
- `docs/README.md` 阅读地图补上本节与设计文档的链接。

### 9.5 分阶段实施

#### 前置：输入准入与能停住的回退基础

- `ReferenceValidator` 与参考调节策略（输入语义、接续策略、进度预算）；不再叠一套与 MIR 重复的逐轴裁剪器。
- `StoppableBackup` 独立安全约定：制动候选生成与验证、续接状态、有效性报告；`Regulate` 继续作为静止目标调节器，二者不直接等同。
- 验收：已验证回退域覆盖非零 v/a、临近关节限位与多接触制动，域外明确拒绝，不承诺任意盒内状态可安全停车；坏输入不产生未经验证的发送；新 QP 失败能接续有效缓存，缓存失效时报告并进入既有停止流程；候选连接段、制动尾段与最终填充全部验证，记录最小真实净空、解析状态限幅比与计算时间。

#### A：移动状态参考

- `PositionMpc` 的静止参考 $q^\star$ 扩为逐窗状态序列 $\{(q_{r,k},v_{r,k},a_{r,k},j_{r,k})\}$；jerk 项写成相对 nominal 的偏差，终端跟踪 nominal 而不是默认 $(v_N,a_N)\to0$。
- 四组限幅范围、CBF 行、松弛、限幅、填充、校验全部复用，CBF 公式不动。
- 验收：Track 不每窗主动停车；空旷环境 command 接近 nominal；CBF 激活后偏离受控；接受的 Track 窗口保留有效安全续接，`Fallback` 能从其 command 边界连续执行；`Regulate` 行为不变。

#### B：MIR nominal adapter

- `NominalSource` 接口 + MIR 包装；从已发 command 状态接续；按控制窗取原生 $v/a/j$；在线更新目标不引入 q/v/a 跳变；提供刹停原语作为 backup 生成基础。
- MIR 不修改 `CommandState`，不直接向 `RealtimeLoop` 发送轨迹。
- 验收：参考轨迹生成失败、过期或无法接续时当窗进 `Fallback`，无未过滤命令下发；生成耗时满足 16 ms 窗预算，或走慢线程只保留最新一帧的缓存并带参考年龄 / 过期语义。

#### C：参考版本与连续切换

- trajectory sequence、source time 与 age、只保留最新一帧的参考窗口缓存、从 command 状态重新接续、过期/切换失败进 `Fallback`（`stale_after_s = 0` 关闭过期停机）；参考走完在末端停到终点并继续跟踪到收敛，不回退。
- 接受窗口后才推进 nominal 时间（允许重定时的参考）；绑定外部时钟的参考不能固定不变，失跟按有效性与回退约定处理。
- 诊断：nominal deviation、progress、rejoin、fallback 计数、`backup_message`。
- 验收：切换与恢复过程无命令跳变；参考过期不产生未经验证的发送；偏离只作诊断上报，不触发回退；参考耗尽后 command 收敛到其末端位置。

### 9.6 验收标准

| 场景 | 通过条件 |
| --- | --- |
| 空旷直达 | 到达时间接近 MIR 基线（差 < 5%）；最小净空不受影响；无新抖动 |
| 擦边通过 | 安全约束激活后命令有界偏离参考轨迹，无穿透，偏离有界 |
| 完全阻挡 | `Fallback` 刹停并保持，上报 `blocked` / `stalled`；不生成隐式路点 |
| 动态障碍移开 | 新参考轨迹通过回退验证后恢复；恢复过程无命令跳变 |
| 参考轨迹失效注入 | 参考轨迹失败 / 过期 当窗进 `Fallback`，无未过滤命令下发 |
| 参考走完 | 在末端停到终点并继续跟踪到收敛（`Track`，不回退），不提前停车 |
| 数值回归 | solve p99 与 SGR 模式同量级；fallback 次数、偏离量、模式进 TRACE |
| 实机回归 | SGR-only 配方四步验收不变；Track 由独立配置开关启用 |

实测（[experiments.md](experiments.md) §8.18）：擦边、完全阻挡、动态障碍移开已闭环；**空旷到达为 MIR 基线的 1.45×，尚未达到 < 5% 的目标**，回归测试守 1.6×。

### 9.7 版本边界

- 几何路径 $q_{path}(s)$、路径投影与进度估计、速度 / 进度调节、在线路径更新与慢速参考层规划衔接（后续阶段）。
- 规划线程 / 路点缓存 / 停滞触发仍按 §8.4 留待后续；Track 不附赠在线重规划。
- 形式化的回退集不变性证明与 PSF 同级递归安全声明；0.3.0 只做有界时间推演的工程验证。
- 动态拓扑 / 点云快照、MORA `ReplaceSource`（0.1.0 边界延续）；笛卡尔目标入口（§6 的 ⑤）照旧独立推进。
- 不做：把 nominal 写进安全论证、在 CBF 行里隐式调速或调路径进度、把原始路径点当独立 `setGoal()`、在实时层做绕行路线类别选择。

## 10. 已完成记录：0.4.0 实时参考与实验求解路径

本节记录 0.4.0 已完成的工作。`Track` / `Fallback` 安全约定仍以第 9 节为准。

0.4.0 已交付：

- **`MirRealtimeSource`**：慢线程把运动目标观测 $(q,v,a)$ 交给 MIR `RealtimeSignalTracker`，采样窗口经缓存进入 Track。`ball_track_demo.py` 用它让双臂各追一个球。
- **Track 代价默认** 与 `realtime.py --strategy psf` 对齐（速度 / 加速度 / jerk = 5 / 1 / 0.1）。
- **PIQP 为产品默认 QP 后端**（Clarabel / OSQP 同库可选）和 **SCP CBF 重线性化**（`scp_iterations=1` 即现状）。
- **双臂演示**：`dual_arm_logistics.py`；`scene_viz --track` 可与 `--dynamic` 同步回放。

未做：几何路径进度、在线路径更新、规划线程、IK 入口、动态拓扑 / 点云快照。Clarabel 与 SCP 不是产品默认。
