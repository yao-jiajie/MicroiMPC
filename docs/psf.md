# 预测安全滤波（PSF）：带时间参考的跟踪与安全滤波

本文描述 **MicroiMPC** 的第二条参考策略：给窗 QP 一段带时间的状态参考 $(q_r, v_r, a_r, j_r)$，QP 在 CBF 行与四阶限幅盒之内尽量贴着它走。学术上对应预测安全滤波（Predictive Safety Filter, PSF；Wabersich 与 Zeilinger，*Automatica* 2021）。

- 选择：`ReferenceStrategy::kMir`（内置 MIR 从目标生成参考）或 `kExternalWindow`（调用方提交采样好的窗口）；
- `MPCSolver` 内部由 `ReferenceMode::kPSF` 区分代价与终端；
- 另一条策略是只给目标位置的可停目标镇定（SGR），见 [regulate.md](regulate.md)。两者共用 CBF 行、限幅盒、候选验收与 1 ms 填充。

运行时是**无状态**的：没有执行状态机，没有逐窗刹停否决，没有 Fallback。0.3.0 的 Track/Fallback 状态机已删除，历史设计见 `archive/notes/track_fallback_state_machine_0_3_0.md`。

---

## 1. 为什么要两层

单层 MPC（例如 SGR 追一个远目标）要在同一个 QP 里同时承担三件互相牵制的事：

1. **顺滑**：jerk 变化要小，避免激振；
2. **机动**：要用足速度、加速度限幅；
3. **安全**：满足非凸几何的 CBF 不等式。

混在一起的代价在实测里都出现过（[survey.md](survey.md)、[experiments.md](experiments.md) §8.13、§8.15）：为兼顾避障而削弱 jerk 正则，解在平坦最优面上跳，窗间加速度反向；最优点贴着限幅盒时，求解残差被放大成抖动；SGR 每窗把末端拉向 $(v_N, a_N) = 0$，自由空间巡航速度只有限幅的 30%–40%。

PSF 把三件事拆到两层：

```text
       【参考生成层】
  MicroiRuckig (MIR) 时间参数化
    • 输入：已提交的 command (q, v, a)、目标 (q, v, a)
    • 输出：全状态参考序列 (q_r, v_r, a_r, j_r)
    • 负责：顺滑与时间最优
                   │
                   ▼  NominalWindow（N+1 个采样点）
       【安全滤波层】
  窗口常 jerk MPC-CBF（16 × 16 ms）
    • 代价：与参考的状态偏差
    • 约束：四阶限幅盒 + 离散 CBF 行
    • 负责：几何避障与物理边界，输出实际 command
```

| 职责 | 承担层 | 依据 |
| :--- | :--- | :--- |
| 顺滑与时间最优 | 参考层（MIR） | jerk 受限的时间最优参数化，$(q, v, a, j)$ 解析连续 |
| 几何安全与限幅 | 滤波层（MPC-CBF） | 远离障碍时基本透传参考；靠近边界时做最小的有界偏离 |

参考只是性能输入，从来不是安全论证。

---

## 2. 目标接口

```python
cfg = mim.MicroiMPCConfig()
cfg.reference_strategy = mim.ReferenceStrategy.MIR
cfg.mir.mode = mim.MirTrackingMode.PREDICTIVE_OPTIMIZED  # default
motion = mim.MicroiMPC()
motion.configure(cfg)
motion.reset(initial_command)
motion.update_target(target_q, target_v, target_a)
step = motion.compute_step()  # 同步生成参考、滤波并提交
```

- `updateTarget(q, v, a)` / Python `update_target()`：关节 rad、rad/s、rad/s²；未给 $v, a$ 时按零。它只校验并写入最新目标，不跑 MIR、QP 或场景查询。笛卡尔目标由调用方先经 MORA IK 转成关节。
- `ReferenceStrategy.REGULATE` 只用目标位置生成 SGR 设定点，忽略 $v, a$；`MIR` 用目标的 $q, v, a$，从已提交 command 刷新参考。
- `MirTrackingMode`：`DIRECT`（Fast + 零预测时间）、`PREDICTIVE_FAST`、`PREDICTIVE_OPTIMIZED`（默认）和 `PREDICTIVE`（四阶 Kalman 预测）。所有模式都要经过 MPC-CBF，不是 MIR 直出。
- `mir.look_ahead_time` 是 MIR 目标预测时间（秒），默认 `0.1`，与控制周期和 MPC horizon 解耦；`adaptive_horizon` 默认开启，根据 jerk 限制和可达性调整预览时间，`max_iterations` 默认 8。低层 `MirRealtimeSource` 使用同一组配置。
- MIR 的 `sampling_time_step` 与 `control_time_step` 都显式设为控制周期；预测终点不是下一窗输出：输出仍采样 P2P 轨迹的开头。低层 `MirRealtimeSource::diagnostics()`（Python 同名）报告实际选中的预测时间、P2P 时长和预测位置，reset/失败后无效。
- 小的单窗 `nominal_error_rad` 不证明 MIR→QP 闭环与纯 MIR 等价：下一窗参考从已提交 QP 状态重生，需另外比较同时间的目标误差与有符号时间偏差。
- 目标不更新时保留最后的目标状态，不按墙钟无限外推位置。
- `setGoal(q)` 在 `kMir` 下等价于 `updateTarget(q)`。

MIR 1.4 迁移：旧 `look_ahead_cycles` 与 `reactiveness` 已删除。需要固定时间预览时，用原来的 `reactiveness * look_ahead_cycles * control_period` 设置 `look_ahead_time`，并将 `adaptive_horizon=False`。低层源的 `optimized` 布尔选择改用 `mode`；无预测对照用 `MirTrackingMode.DIRECT`，它自动禁用自适应。默认 optimize 开启自适应，实际选中时间以诊断为准。

## 3. 所有权与时序

实现整理：`prepareStep()` 是同步主入口，旧 bool 重载仅作弃用兼容包装。Regulate 在周期开始生成一次参考，后续求解不重复生成。MIR 生成诊断集中保存，在 configure/reset/每次刷新时清空；`ControlStepResult.mir_diagnostics_valid` 区分有效 MIR 诊断与非 MIR 路径。`nominal_jerk` 是首未来结点的瞬时值，不能当作整个窗口的平均 jerk。

CBF 外生运动与制动裕度是独立开关：`CbfConfig::enable_external_motion` 控制动态障碍/分实例对方臂的外生速度与位移项；制动裕度由 `safety.margin.brake_margin_knots` / `decay.margin.brake_margin_knots` 分别选择应用位置，库不提供延迟距离项。

发送前的 prepare/gate/send-ACK 失败不需要恢复 command，因为这些步骤没有 commit。发送循环仍从已提交状态快照填充三次式；只有 send/ACK 成功后 commit，错误路径保留停止命令。

- 上层（如视觉线程）只写最新目标。每次 `prepareStep()` 读一次目标快照，然后同步执行 MIR → 参考校验 → MPC-CBF；**没有独立的 MIR 工作线程**。
- 目标快照用短临界区 mutex；MIR 计算期间不持锁。周期中途更新的目标下一周期生效。
- 每周期都重新生成参考，即使目标未变。
- MIR 窗口由时域派生：共 $N+1$ 个状态，$t=0$ 是起点，QP 第 $k$ 个预测结点对应 MIR 的 $t = kT$。默认 $N = 16$、$T = 16$ ms，预测 256 ms；线上仍按 1 ms 采样。只采样需要的区间。
- 参考短于时域时，用 MIR 自己的解析末端延拓补齐：静止末端保持，运动末端按 MIR 终端状态延拓；整窗仍过 `ReferenceValidator`，越限或不一致直接失败。
- `configure` / `reset` / 改限幅需要停下控制循环，不与 update / step 并发。
- MIR、校验、CBF/QP 与发送填充计入同一个 segment 工作预算（默认 16 ms，ACK 除外）。MIR 调用不能被预算抢占；失败不提交，实时循环走现有故障停止；超预算按连续超时看门狗处理。这不是最坏执行时间已获保证的声明。
- `prepareStep()` 不推进 command；发送成功后 `commitStep()` 提交同一组解析 $q/v/a$。离线便利入口 `computeStep()` 立即提交。重复或被改过的候选不能提交。`prepareStep(bool)` 的参数只为源码兼容保留，两种取值行为相同。
- 发送层不再用独立的 MIR 收尾轨迹覆盖 QP 输出；统一发送候选 jerk 的解析三次式。发送周期必须等于 QP 控制周期。

## 4. 数学形式

参考时间契约：内置 MIR 与外部 `NominalWindow` 的样本 0 都是安装时刻的参考状态，
样本 1 对应一个控制周期之后。第一次 QP 求解的结点 `k=1..N` 使用样本 `1..N`。
外部窗口只有 commit 成功才推进一帧；重复 prepare 不推进，新窗口从样本 1 开始。
`nominal_position` 与 `nominal_error_rad` 使用 QP 首结点的同一个样本。
完整时域需要 N+1 个样本；剩余未来样本不足 N 时进入既有端点保持逻辑。
样本时间允许非零起点，但只表达相对时间，不根据 `source_time_s` 自动追赶进度。

`hasGoal()` 表示已被运行时读取的点目标，不证明参考可执行；MIR 生成失败不清除目标。
纯外部窗口不隐式建立点目标，`RealtimeLoop` 的点目标 settle/stall 判据不适用于此输入，
调用方需定义自己的结束条件。`warmupReference()` 用于发送前预热，下一次 prepare
仍从当时的目标与 command 重新生成参考。

决策变量是未来 $N$ 步的分段常 jerk $\mathbf{w} = [w_0^\top, \dots, w_{N-1}^\top]^\top$，预测状态从已提交的 command $(q_0, v_0, a_0)$ 递推（与 [regulate.md](regulate.md) §2 相同）。

### 4.1 代价

$$
J(\mathbf{w}, \boldsymbol{\xi}) = \sum_{k=1}^N \Big( \|q_k - q_{r,k}\|_{W_t}^2 + \|(v_k - v_{r,k})T\|_{W_v}^2 + \|(a_k - a_{r,k})T\|_{W_a}^2 \Big) + \sum_{k=0}^{N-1} \|(w_k - j_{r,k})T\|_{W_j}^2 + \sum_{b} \big( w_{\xi} \xi_b^2 + w_{\xi,1} \xi_b \big)
$$

默认权重：位置 `weight_tracking = 100`，速度、加速度、jerk 偏差 `weight_track_velocity / _acceleration / _jerk = 5 / 1 / 0.1`，松弛二次 / 线性 $10^6 / 10^3$。

三条设计准则：

1. **全状态前馈**：参考必须带 $v_r, a_r$。只罚位置时，优化器把动态参考当成一串静止点，跟踪有相位滞后。
2. **jerk 罚偏差而不罚大小**：罚 $\|w_k - j_{r,k}\|^2$ 而不是 $\|w_k\|^2$。后者会抹平参考里 bang-bang 式的 jerk 切换，破坏时间最优。
3. **时钟与几何分离**：参考时间由参考层推进；安全约束只在当前 command 位形 $q_0$ 处线性化，两者互不依赖。

### 4.2 终端

PSF 不用 SGR 的 $(v_N, a_N) \to 0$ 终端，而是跟踪参考在时域末端的状态，允许非零速度。只有参考本身在末端静止时，终端才自然是静止的。

### 4.3 约束作用在 command 上

CBF 行约束的是预测的 command，不是参考：

$$
\tilde h_{i,0} + g_i^\top (q_k - q_0) + \xi_i \ge \epsilon_{i,k}
$$

因此参考只决定无障碍时想怎么走；CBF 可以让 command 减速、改变局部方向、偏离参考。偏离是滤波层在起作用，只作诊断（`nominal_error_rad`、`active_cbf`）上报，不触发任何回退。CBF 行的构造见 [collision_avoidance_cbf.md](collision_avoidance_cbf.md)。

### 4.4 为什么 PSF 不截断设定点也不过冲

SGR 靠可停设定点投影防过冲。PSF 不截断，靠的是参考：

1. **换向时刻已经排好**：MIR 生成参考时已按 jerk 受限的时间最优解算出减速开始和换向的时刻；
2. **速度前馈直接施加制动**：参考进入减速段时 $v_{r,k}$ 主动下降，速度偏差项立刻把 command 往下拉，不需要等位置误差变号。

这也说明「没观察到过冲」依赖参考质量。参考本身冲过目标（比如外部窗口给错了），PSF 会照着冲过去，只要不撞、不超限。

## 5. 安全边界与候选验收

命令的约束来自 CBF 行和位置、速度、加速度、加加速度的上下界。参考跟踪代价用于性能优化，诊断量用于报告运行情况；当前实现的保证范围见下表。

- **候选验收**：提交的 command 是 QP 三次式的解析末端，不做单分量截断。`MPCSolver` 的位置 / 速度行带弦裕度，加速度行再扣求解器容差裕度 $10 \times \max(\varepsilon_{\mathrm{abs}}, \varepsilon_{\mathrm{rel}}) \times j_{\max} T$，合法解落在盒内。求解器交出越界的点（例如未收敛的迭代）时，`computeStep()` 以 `kLimitViolation` 整窗拒绝；发送侧的解析门再按 $10^{-3}$ 相对容差复核 1 ms 采样。`SafetyLimiter::clampCommand()` 仍作为独立工具保留，不在提交路径上。
- **松弛量**：衡量所建软 CBF 约束的放宽量，不是几何碰撞距离，也不证明硬约束问题不可行；有限罚权重和求解残差都会产生正松弛。`max_slack` 升高表示约束放宽量增大，调用方应上报并停止或重新设定目标。运行时没有隐式停止阈值，调用方需要明确停止策略。
- **验证对象是实际要发的运动**：包含 jerk 盒的处理和 1 ms 填充。MIR 窗内可能有 jerk 切换，而 QP 每窗只有一个常 jerk，两者并不相同；参考的离散误差和实际填充都在验收范围内。

保证层级：

| 层级 | 依据 | 现状 |
| --- | --- | --- |
| command 运动学可执行 | 最终 1 ms command 的解析 $q/v/a/j$、窗口边界与关节限幅检查 | 已实现 |
| 局部碰撞约束 | 接触梯度、覆盖、线性化误差、数值误差、采样间裕度 | QP 结点上成立；两结点之间的净空下探是诊断（`min_barrier_h`），不是故障 |
| 递归可行性 | 终端不变集 $x_N \in \mathcal{X}_f$ | 未建立；见下 |

理论上，要保证任意时刻都有安全可行解，应在时域末端加受控不变集约束 $x_N \in \mathcal{X}_f \subset \mathcal{S}_{\mathrm{viable}}$。这个集合一般不是现成的线性约束。0.3.0 曾用 QP 之后的有限时间刹停推演来近似（`StoppableBackup`），已删除；现在没有递归可行性声明。硬 CBF 与衰减率对可行性的影响见 [collision_avoidance_cbf.md](collision_avoidance_cbf.md) §6 与 [experiments.md](experiments.md) §10。

## 6. 参考结束、缺失与过期

| 情况 | 行为 |
| --- | --- |
| 内置 MIR 还没有目标 | 保持当前 command |
| MIR 生成失败 | 返回错误，不复用旧目标的窗口 |
| 外部窗口耗尽 | 正常结束：以窗口末端位置为锚点，持续收敛到它 |
| 外部参考过期（只在 `stale_after_s > 0` 时判断，默认 0） | 以当前 command 为锚点，保持在原地 |

保持与外部窗口结束调用 `installHoldReference()`；MIR 生成失败直接返回错误，不调用保持逻辑。保持锚点每周期经 `regulateSetpoint` 投影（`sgr.enabled` 默认开启），构造零 $v/a/j$ 的静止参考。因此参考跟踪阶段与结束保持阶段采用不同的目标构造方式，不能根据一次平稳到达就推断系统不需要停车约束。

CBF 默认允许松弛，参考生成本身不构成递归可行性或连续碰撞安全证明。

## 7. MIR 的边界

MicroiRuckig（MIR）是 jerk 受限的时间最优轨迹生成库。在本库里它只是开环运动学生成器：

- **可以**：每周期在 QP 之前从已提交 command 生成参考窗口（`kMir`）；离线时间参数化与对照基准（`mirPlan` / `mirPlanStates`）；为外部窗口合成接续段（`MirNominalSource`、`MirRealtimeSource`）。
- **不可以**：进入每窗 QP 本身；读取障碍或判断 CBF 是否满足；改写状态估计器里的 command；直接向 `RealtimeLoop` 发送轨迹。

进入本库的参考都应满足：

1. 从最后实际提交的 command $(q, v, a)$ 接续；
2. 给连续的状态参考，而不只是位置点；
3. 接续段 $q/v/a$ 连续、jerk 有界；jerk 连续是额外的平滑要求，不是分段常 jerk 模型默认保证的；
4. 带 sequence、source time 与 age；
5. 生成耗时计入窗预算。

合成轨迹一律经 MIR，不手写曲线，也不从位置差分回推导数。

**曾研究但未实现：不经 QP 的 MIR 候选修正。** 设想是扰动中间边界状态 $(v_{\mathrm{mid}}, a_{\mathrm{mid}}, \tau)$，让 MIR 重建时间最优段，再对候选做稠密净空与离散 CBF 衰减的后置验收并选优，从而绕开距离线性化和高阶几何导数。结论：这是非凸局部搜索，找不到合格候选并不证明安全轨迹不存在；几何查询次数随候选数成倍增加，16 ms 内能否完成没有数据；还需要一条可原样执行的制动约定，而本库已删除备刹机制。因此只适合作为离线研究分支，主路径仍是稀疏 QP 加 PSF。原稿归档在 `archive/notes/mir_nonconvex_cbf_filter.md`。

示例：`example/python/realtime.py --strategy psf`（单臂，`--mode direct|optimize-fast|optimize|predictive`），`example/python/dual_arm.py --mode 6d|12d --reference ...`，`example/python/dual_arm_logistics.py`，`example/python/ball_track_demo.py`（双臂各追一球，默认 optimize，`--compare` 对比四种模式，历史数据见 [experiments.md](experiments.md) §8.19）。

## 8. 输入准入

参考输入、参考生成、命令安全是三条不同的责任边界：

```text
原始目标 / 外部窗口
  → Validator：格式、边界、时间与版本
  → MIR：从实际 command 生成状态一致的参考
  → QP：限幅盒与 CBF 约束下的候选 command
  → 候选验收 / 发送校验
  → 提交 command
```

| 输入情况 | 处理 |
| --- | --- |
| NaN/Inf、维度错误、时间倒退、非法版本、越界目标 | 拒绝，保留原合法目标 |
| 声称可直接执行、但 $q/v/a/j$ 不一致或超限的外部窗口 | 拒绝；不静默改变时间约定 |
| 合法但过激的目标，例如突变或反向 | MIR 从实际 command 生成受限接续，原始信号不直接成为 command |
| 几何上穿障的参考 | 不当作安全路径；只有过了 CBF 与验收的候选才执行 |

不要再叠一套与 MIR 重复的逐轴 $q/v/a/j$ 限幅器：分别对各阶导数限幅会破坏状态一致性，低通也不保证 jerk、净空或可停。

理想的硬约束可行问题里，过激但有限的参考只进代价，不会破坏约束。但当前实现有软 CBF、局部线性化、数值容差，所以不能以此省略输入准入和最终验收。

## 9. 三种状态

| 状态 | 是什么 | 在代码里 |
| --- | --- | --- |
| 名义（Nominal） | 参考源提出的运动 $(q, v, a, j, t)$ | `reference::NominalState` / `NominalWindow` |
| 候选（Filtered） | QP 解出、尚未发送的状态 | `prepareStep()` 的结果 |
| 已提交（Command） | 已经发出、作为下一窗起点的状态 | `StateEstimator` 里的 command，由 `commitStep()` / `setCommandState` 写入 |

名义只作参考；候选只待发送；只有已提交的 command 才是下一窗 MPC 与 MIR 的起点。

## 10. 参考时间与进度（未实现部分）

需要区分墙钟、参考时间、command 时间与路径进度。CBF 让 command 减速时，如果参考时间照常推进，参考会越过实际状态，恢复时产生大跳变。

- 内置 MIR 每周期从实际 command 重新生成，天然不积累这种差距；
- 外部窗口按提交进度逐窗消费，每提交一窗前进一个采样；
- 路径几何与进度分离（$q_{\mathrm{nom}} = q_{\mathrm{path}}(s)$，$\dot s \ge 0$）、遇阻时降低进度（原设计里的 `Yielding`）、在线路径更新都**未实现**。改变进度时必须同步改导数（$v = q_s \dot s$，$a = q_{ss} \dot s^2 + q_s \ddot s$），不能只放慢位置索引。进度调节属于参考管理，不应隐式写进 CBF 行。

## 11. 低层接口与迁移

- `PositionMpc` 已更名为 `mpc::MPCSolver`（Python `MPCSolver`），头文件 `microi_mpc/mpc/mpc_solver.h`，不保留旧名；`MpcConfig` / `MpcOutput` 保留。
- 预采样轨迹仍可用 `ReferenceStrategy.EXTERNAL_WINDOW` + `submitTrackReference()`：低层 / 离线入口，只保留最新一帧，不参与内部目标生成。
- `MicroiMPCConfig` 不再有 `reference_policy` 字段；该枚举只作为 `runtime_status()` / `ControlStepResult` 的运行态诊断。
- `realtime.py --strategy psf` 已不再构造 MIR 源或提交窗口。硬件启停与连接管理继续用 `RealtimeLoop` / transport，没有第二套生命周期。

## 12. 原则

1. 静止目标（SGR）和移动参考（PSF）是两种不同的控制语义；SGR 在 PSF 里只负责参考过期时的原地保持。
2. MIR 生成参考，MPC-CBF 生成最终 command。
3. CBF 约束预测 command，不约束参考本身。
4. 每个窗口都从最后实际提交的 command 开始。
5. 原始路径点不能直接等价于一串独立的 `setGoal()`。
6. 局部安全只在 QP 结点上成立；全局绕行路线（从障碍哪一侧过去）属于慢层。
7. 具体工艺由上层提供路径、目标与约束，本库保持通用：**把不同来源的参考运动转化为受约束、可监控、可停止的关节位置流。**
