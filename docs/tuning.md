# 实机部署与控制参数调优规程（Tuning Guide）

## 摘要

当前配置迁移：安全行（Safety）与衰减行（Decay）使用统一结点选择器 `KnotSelection`，分别选择硬约束和制动裕度生效的结点。同一接触对的软约束共享松弛变量，罚权重由 `cbf.slack` 设置。CBF 的延迟距离裕度已删除，下文含 `brake_delay_s` 的旧配置仅作追溯。新接口和可停包络限制见 [collision_avoidance_cbf.md](collision_avoidance_cbf.md)。

本指南为 **MicroiMPC** 在标准工业机器人工作站（以 JBT C12A 为基准平台）上的实时参数配置、频域与时域动力学权衡、接触几何灵敏度标定以及异常故障诊断提供规范化准则。

参数分为五个递进层级：
1. **二次规划求解器代数层（MpcConfig）**：决定 ADMM / 内点法数值收敛精度与加加速度平滑度；
2. **控制屏障函数几何层（CbfConfig）**：决定构型空间安全余量衰减率与减速预留裕度；
3. **碰撞检测拓扑层（CollisionQuery::Config）**：决定候选几何特征对采样率与激活包络；
4. **运行时层（MicroiMPCConfig）**：参考策略（`reference_strategy`）与 SGR 设定点投影；
5. **参考层（TrackConfig / MirTrackingConfig）**：参考的过期判定与 MIR 跟踪模式（运行时无状态，没有刹停准入）。

另有离线 RRT 规划参数（§4）。所有推荐参数均基于 [experiments.md](experiments.md) 的实测消融数据；旧配置的对照数据已移到 [experiments.md](experiments.md) §12。

---

## 1. 基准参数配置（16 ms 窗口 × 16 步时域）

```text
┌──────────────────────────────── 工业生产标称推荐配置 ────────────────────────────────┐
│  • 控制时域步长: POINTS = 16, dt = 16 ms, horizon = 16 (绝对前瞻 256 ms)              │
│  • 目标跟踪加权: weight_tracking = 100.0, weight_jerk = 1.0 (平抑窗间加速度符号翻转)   │
│  • 求解器: qp_backend = PIQP, solver_eps_abs = 1e-6, max_solver_iterations = 200      │
│           (solver_eps_rel = 1e-4 只对 OSQP 生效)                                      │
│  • 安全松弛加权: cbf.slack.weight_quadratic = 1e6, cbf.slack.weight_linear = 1e3 (精确罚函数) │
│  • 几何安全包络: safe_distance_m = 0.015 m, activation_distance_m = 0.500 m          │
│  • 离散衰减约束: decay.gamma = 0.05, constrained_step_stride = 4                     │
│  • 制动预留裕度: Safety AFTER_FIRST, Decay ALL（共享制动裕度，无延迟项）              │
└───────────────────────────────────────────────────────────────────────────────────────┘
```

---

## 2. 参数分层详解与理论敏感度分析

### 2.1 MpcConfig（二次规划优化器核心参数）

| 参数配置项 | 生产标称值 | 理论调节机制与物理含义 | 经验选型依据与实测结论 |
| :--- | :---: | :--- | :--- |
| `qp_backend` | **`kPiqp`** | QP 后端：`kPiqp` / `kClarabel` / `kOsqp`。 | 选型与计时见 [qp_solver_backends.md](qp_solver_backends.md)。以下 `solver_*` 中标注 OSQP 的项只对 OSQP 生效。 |
| `solver_eps_abs`<br>`solver_eps_rel` | **$10^{-6}$**<br>**$10^{-4}$** | 求解终止容差。`eps_abs` 对三个后端生效（Clarabel 映射为对偶间隙和可行性容差）；`eps_rel` 只用于 OSQP。 | 终止容差不能代替物理单位下的约束验收。OSQP 旧配置中使用 $10^{-3}$ 时出现候选越限，收紧到 $10^{-6}$ 后未收敛率达到 $94\%$；所测内点法从 1e-4 收紧至 1e-8 时仅增加约 2 次迭代。 |
| `max_solver_iterations` | **$200$** | 单控制窗口内 ADMM 最大投影迭代步数上限。 | 达到上限通常源于矩阵病态条件数，单纯增大上限会导致单步耗时达 $173\,\mathrm{ms}$，不可作为实时修复手段。 |
| `weight_jerk` | **$1.0$** | 对加加速度幅值的二次惩罚（$\|w T\|^2$），用于平滑运动。 | 改善决策变量的正则化，减少相邻窗口间的加加速度跳变。在该实验中，由 0.5 升至 1.0 将大幅跳变窗口数由 6 降至 2、符号反转由 9 降至 1；设为 2.0 时执行时间延长 $60\%$。 |
| `weight_tracking` | **$100.0$** | 关节空间位置目标偏差的二次型惩罚。 | 与 `weight_jerk = 1.0` 配合，在已测场景中兼顾跟踪响应与平滑性；设为 50 时观察到明显跟随滞后。 |
| `weight_velocity`<br>`weight_acceleration` | **$0.0$ / $0.0$** | 速度与加速度导数状态的中间正则化项。 | 在 $16\,\mathrm{ms}$ 预测步长下实测对平滑无正向贡献，导数平抑完全由加加速度正则承担。 |
| `solver_warm_start` | **`true`** | 利用上一轮求解信息初始化当前优化迭代（OSQP）。 | 使用 OSQP 时建议保持开启。关闭后，在深度干涉场景中末端构型误差由 $10.8\,\mathrm{mrad}$ 增大至 $635\,\mathrm{mrad}$。 |
| `solver_scaling` | **$0$** | OSQP 内部集成的 Ruiz 等比矩阵平衡。 | **强制保持关闭**。矩阵预处理因数在初始化阶段按全零约束行固化，动态环境下反而恶化条件数，耗时翻倍。 |
| `solver_adaptive_rho` | **`true`** | ADMM 增广拉格朗日步长自适应调节（OSQP）。 | **用 OSQP 时强制常开**。关闭自适应后，超过 $99\%$ 的控制周期触发最大迭代截断，极值加加速度失控越界。 |

---

### 2.2 CbfConfig（控制屏障函数与空间安全几何参数）

| 参数配置项 | 生产标称值 | 理论调节机制与物理含义 | 经验选型依据与实测结论 |
| :--- | :---: | :--- | :--- |
| `enabled` | `false` | 安全屏障行使能总开关（默认需显式开启）。 | 在基准调试阶段关闭 CBF 可解耦分析纯动力学算法问题（`probe_tune cbf-off`）。 |
| `max_rows` | **$12$** | QP 约束矩阵中为安全约束预留的最大固定行数。 | 固化稀疏矩阵模式以支持无动态分配热重载；行数上限直接决定稀疏矩阵分解开销。 |
| `constrained_step_stride` | **$4$** | 预测时域内安全约束抽样步长间隔。 | 步长 4 与全步长（stride=1）在几何间隙上完全等效（差值 $<0.1\,\mathrm{mm}$），但节约近 $45\%$ 求解时间；若步长 $>4$ 则存在采样间穿透风险。 |
| `decay.knots`<br>`decay.gamma` | **`FIRST`**<br>**$0.05$** | 离散时间一阶 CBF 衰减的位置与收缩因子。 | 控制余量下降速率上限（单窗最大允许消耗约 $5\%$ 安全余量），对应连续时间时间常数 $\approx 3.1\,\mathrm{s}^{-1}$；`ALL` 扩展到每个相邻结点。 |
| `safety.margin.growth_per_step_m` | **$0.5\,\mathrm{mm}$** | 预测时域向远端延伸时的空间安全包络线性膨胀率。 | 线性补偿远端预测点脱离当前切空间时由几何曲率产生的截断误差。 |
| `safety.margin.brake_margin_knots`<br>`decay.margin.brake_margin_knots` | **`AFTER_FIRST`**<br>**`ALL`** | 分行的制动裕度应用位置，共享同一个按 command 速度计算的制动距离。 | 将三阶系统相对阶先验折算为有效距离 $\tilde{h} = h - \frac{v_n^2}{2 a_n}$（延迟项已删除）。 |
| `cbf.slack.weight_quadratic`<br>`cbf.slack.weight_linear` | **$10^6$**<br>**$10^3$** | 同一接触对共享松弛变量的二次与线性罚权重。 | 线性项在 $\xi=0$ 处提供正的右导数，二次项加强对大松弛量的惩罚。有限权重不保证松弛量归零；精确罚性质还需要权重足够大等条件。 |

---

### 2.3 CollisionQuery::Config（几何查询引擎参数）

| 参数配置项 | 生产标称值 | 理论调节机制与物理含义 | 经验选型依据与实测结论 |
| :--- | :---: | :--- | :--- |
| `safe_distance_m` | **$15\,\mathrm{mm}$** | 机械臂外表面与环境障碍物之间的几何安全硬阈值。 | 工业单元标准配置；实测真实几何最小物理间隙。 |
| `activation_distance_m` | **$500\,\mathrm{mm}$** | 触发建立 CBF 约束行的构型空间包围搜索半径。 | **理论下界必须完全包络最大刹停距离**（$d_{\mathrm{brake}} \approx 0.33 \sim 0.42\,\mathrm{m}$）；低于 $250\,\mathrm{mm}$ 会引发高速冲刺下的行违约。 |
| `self_activation_distance_m` | **$250\,\mathrm{mm}$** | 机械臂自身连杆间自碰撞检测触发半径。 | 自碰撞安全硬间隙在底层固定为 $1\,\mathrm{mm}$，通过宽搜索半径早期捕捉自干涉趋势。 |
| `witness_hysteresis_m` | **$0.0\,\mathrm{mm}$** | 接触特征对几何迟滞切换阈值。 | 抑制多面体棱角处见证点剧烈跳动；当前平滑由软最小（Soft-Min）连续化聚合统一吸收。 |
| `max_rows_per_group` | **$2$** | 每个活动连杆/工具保留的最大接触特征数。 | 保证多面体多面逼近时不发生几何遮挡漏检；若配置为 1 存在穿透案例。 |

---

## 3. 实机标准化调参顺序决策树

在工业工作站现场部署时，严禁无序并发调节参数，必须严格执行以下四步解耦验证协议：

```text
  【第一阶段：纯运动学闭环与求解器收敛性验证】
    • 动作：强制关闭 CBF (--no-cbf / probe_tune cbf-off)
    • 目标：调节 eps_abs (标称 1e-4) 与 weight_jerk (标称 1.0)
    • 验收准则：OSQP 连续未收敛率 < 5%，相邻窗口加加速度符号翻转频次 <= 1 次，无机械抖动。
                    │
                    ▼ 通过
  【第二阶段：单边障碍物静态几何与安全裕度标定】
    • 动作：开启 CBF，机械臂低速 (speed=0.2) 靠近静态障碍物
    • 目标：观测松弛量 max_slack 与真实最小几何间隙 min_barrier_h
    • 验收准则：在减速驻留全过程中，松弛量恒为 0.0 mm，无虚假松弛告警。
                    │
                    ▼ 通过
  【第三阶段：全动态特性与端到端通信延迟注入】
    • 动作：开启实时轨迹记录 (--trace)，提升运行速度至 1.0x 全速
    • 目标：自 TRACE 日志中提取 sent_time 与 FeedbackJointState 交叉相关系数
    • 诊断：servo_delay_s 仅作发送环观测记录；CBF 已无延迟距离项，不再写入控制参数。
                    │
                    ▼ 通过
  【第四阶段：死锁、相向夹击与全局调度联动验证】
    • 动作：构造对向狭缝或完全阻挡工况
    • 目标：核查 opposing_rows 与 stalled 状态位触发逻辑
    • 验收准则：机械臂在安全距离外平稳停稳并上报停滞，由调用方交给慢层（离线 RRT）重规划。
```

---

## 4. RrtPlanner 参数（离线慢层）

RRT（快速扩展随机树，一种采样规划方法）只在离线 / 规划线程跑，不进 16 ms 窗；这些参数影响的是**能否解出路径、路径长短、路点能不能走通**，不影响实时预算。`configure()` 逐项校验；MORA 侧字段的映射见 `planner/rrt_planner.cpp::solveRrt`。规划余量 `safe_distance_m` 与实时层安全距离 `collision.safe_distance_m` 必须一致（roadmap §8.2）。

| 参数 | 默认 | 作用 | 备注 |
| --- | --- | --- | --- |
| `expand_step_size_rad` | 0.4 | 树每次生长步长 [rad]；大=探索快、窄缝易跳过 | MotionPlan 接口同名默认 |
| `goal_threshold_rad` / `goal_bias` | 0.01 / 0 | 到达判定；向终点采样的概率 | goal_bias 大=直路快、绕行差 |
| `max_time_s` / `max_iteration` | 5.0 / 100000 | 单次求解墙钟 / 采样预算 | 求解器按 max_iteration 预分配节点存储，不要设太大 |
| `safe_distance_m` | 0 | RRT 独立使用时的校验余量；0 表示只拒绝穿透 | 用于 `walkViaChain` 时必须显式设为与实时层安全距离相同，避免规划与执行采用两套安全标准 |
| `pose_clearance_m` | 0 | 起终点自身必须有的余量 | |
| `discrete_check_resolution_rad` / `_m` / `time_step_s` | 0.1 / 0.01 / 0.02 | 边离散校验的角 [rad] / 笛卡尔 [m] / 时间 [s] 分辨率 | **时间项 `discrete_check_time_s` 可配**：只作用于 `kRuckigJoint` 插值与 `post_check_trajectory` 的轨迹离散；`kLinearJoint` 只用角分辨率。MotionPlan 接口没暴露它，这里补齐 |
| `joint_step_size_limit` | 0.2 | 单段插值的关节步长上限 [rad]（`kLinearCartesian` 时防奇异） | |
| `check_order` | `HeadAsymptotic` | 边校验顺序；Asymptotic 稀疏→加密，长边先定位失败区 | MotionPlan 硬编码 HeadAsymptotic |
| `move_type` | `LinearJoint` | 状态间插值方式；`RuckigJoint`/`LinearCartesian` 会启用时间/距离分辨率 | 参考实现同默认 |
| `post_check_trajectory` | false | 解出后对时间参数化轨迹再校验（更严更慢） | |
| `batch_size` / `joint_weight` | 100 / 空 | 每批采样数；逐关节采样权重（空=均匀） | |
| `lazy_validation` | false | 生长只验顶点、连接后验边 | 大树上省时间，长无效边浪费 |
| `connect_progress_angle` | 2π/3 | 连接尝试的方向角阈值 [0, π] | 聚焦对向树 / 终点；π 允许任意方向（曾测 2π/3 的 4 个路点的路径松弛量 1.16 mm 超标） |
| `reward_local_sampling_probability` | 0.6 | 奖赏节点局部高斯采样概率 | 0 时树无偏；0.6 更容易在窄缝中找到路径、路径更贴近障碍 |
| `gaussian_sampling_radius_rate` | 3.0 | 局部高斯半径 × expand step | |
| `maximum_allowable_node_cost` | inf | 节点代价上限，超出则剪枝 | 配合自定义节点代价 |
| `number_of_multithreading` | 0（自动） | RRT 并行度；1=确定性单线程 | 0 = max(1, 核数−2)，同参考实现 |
| `try_one_shot` / `sample_in_informed_set` | true / true | 先试直连；首解后进 informed set | |
| `simplify_level` | `Strong` | 路径简化强度 | 参考实现同默认 |
| `seed_mode` / `random_seed` | `New` / 0 | 种子策略 | `Fixed` + 非 0 seed 可复现；sweep_rrt_seed.py 表明成功率随 seed 波动 |
| `sanity_check_{option,problem,start,goal}` | 全 true | 求解前自检 | 关掉只用于诊断 |
| `dump_detail_info` | false | 保留全部树节点（`RrtPlan.sampled_nodes`） | 占用内存 |
| `serialize_dump` / `serialization_on_failure` | false / false | 把求解 JSON 写入文件（MORA 日志目录旁） | 失败分析用 |
| `logger_level` | `Brief` | 求解日志量级 | |

**三个必须同步的参数**（沿路点链逐个执行时交接的前提，roadmap §8.2）：`safe_distance_m` = 实时层安全距离；`control_period × horizon` = 实机控制配置（16 ms × 16）；两端 `SceneLoaderOptions` 一致（尤其 `load_flange_tools`）。

旧配置（4 ms / 32 ms 窗）的对照数据只用于追溯默认值来源，见 [experiments.md](experiments.md) §12。

## 5. 工具与症状对照

| 症状 | 工具 | 参数 |
| --- | --- | --- |
| 轨迹抖动 / 窗间 jerk 翻转 | `probe_tune` 的 **Δw50 / maxΔw/j 列**（相邻窗口实际执行 jerk 的差值） | 当前先核对 $w_j=1$；同一连杆的非对向 CBF 行切换可试已实现的 soft-min（默认关闭） |
| 归一化 jerk 超过上界（`max_w0_tilde>1`） | `probe_jerk_clip`（扫描迭代上限、eps、polish 和 $w_j$） | 历史数据中 $w_j\ge0.05$ 后不再超出上界；只改 eps 无效 |
| 大量窗口达到迭代上限 | `probe_jerk_clip` 和 `probe_tune` 的收敛率列 | 检查 eps、约束步长和预测步数；旧配置中 stride 1→4 将均值 18.8 ms 降至 7.6 ms，N=64 则超出预算 |
| CBF 最近接触对反复切换 / 松弛量反复 | `probe_hysteresis`（topΔ/setΔ/2nd-1st mm） | `witness_hysteresis_m`、`max_rows_per_group`（K=1 会穿透，别用） |
| 单个参数影响 | `probe_tune`（cost/cbf/slack/geom/**term/solver/window** 七组） | 对应组 |
| 沉降时间 / 巡航占用 | `bench_regulate [speed] [dt] [points] [max_s] [iters] [horizon]` | SPEED、horizon、points |
| 墙案例回退验证 | `probe_cbf_wall`、`probe_solver_sensitivity` | — |
| 新旧版本行为差异 | `compare_head_cbf`（同源双编译对比） | — |

## 6. 已完成工作与剩余问题

### 6.1 已完成

- 已加入跨窗口 jerk 变化、终端权重、求解器设置、窗长和 stride 的自动扫参。
- soft-min 行聚合已经实现并完成保守性、接触对切换和对向保护测试；当前默认关闭。
- 当前 16×16 默认值已经通过完整 `RealtimeLoop` 和 1 ms 填充复测。

### 6.2 剩余问题

- 停到终点前偶尔会出现单窗口 `stalled`，需要区分真正停滞和接近终点时的低速状态。
- 旧 32 ms 配置曾在所有窗口报告对向安全约束。将 `opposing_rows` 用作自动重规划触发器前，必须在当前 16×16 配置上重新测量连续窗口分布。

## 7. 实机前调参要点（§3 的简版）

1. **先关闭 CBF（`--no-cbf` / `probe_tune cbf-off`）**：先调整 eps 和 $w_j$，使求解器基本收敛且跨窗口 jerk 没有异常跳变。这样可以先排除几何因素。

2. **启用 CBF**：观察松弛量与 `min_barrier_h`；松弛量反复变化时检查见证点迟滞（hysteresis）与软最小聚合（soft-min）；松弛量突然升高时检查制动裕度配置和相对闭合速度。当前 API 已删除 `brake_delay_s`。

3. **看 `work` 与 `limit` 比**（协议验收第 3 步）：work 稳定 < 一窗，limit≈1 不超过上界。

4. **改变绕行方向或更换目标**：出现持续 `opposing_rows`，或 `max_slack>1 mm` 时，停止并交给上层重新规划；不要通过放宽 QP 安全约束继续接近。

5. 数字变了就重跑对应 probe 并更新本文 §1–§2 与 [experiments.md](experiments.md)。
