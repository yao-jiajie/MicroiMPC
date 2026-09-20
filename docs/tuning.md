# 实机部署与控制参数调优规程（Tuning Guide）

## 摘要

本指南为 **MicroiMPC** 在标准工业机器人工作站（以 JBT C12A 为基准平台）上的实时参数配置、频域与时域动力学权衡、接触几何灵敏度标定以及异常故障诊断提供规范化准则。

参数分为五个递进层级：
1. **二次规划求解器代数层（MpcConfig）**：决定 ADMM / 内点法数值收敛精度与加加速度平滑度；
2. **控制屏障函数几何层（CbfConfig）**：决定构型空间安全余量衰减率与减速预留裕度；
3. **碰撞检测拓扑层（CollisionQuery::Config）**：决定候选几何特征对采样率与激活包络；
4. **运行时状态机层（MicroiMPCConfig）**：决定人工平衡设定点投影与异常降级策略；
5. **动态参考跟踪与前向验证层（TrackConfig）**：决定名义时序跟随带宽与确定性刹停准入。

所有推荐参数均基于 [experiments.md](experiments.md) 的实测消融数据。

---

## 1. 标准生产环境基准参数配方（16 ms 窗口 × 16 步时域）

```text
┌──────────────────────────────── 工业生产标称推荐配置 ────────────────────────────────┐
│  • 控制时域步长: POINTS = 16, dt = 16 ms, horizon = 16 (绝对前瞻 256 ms)              │
│  • 目标跟踪加权: weight_tracking = 100.0, weight_jerk = 1.0 (平抑窗间加速度符号翻转)   │
│  • 求解器容差: solver_eps_abs = solver_eps_rel = 1e-4, max_solver_iterations = 200    │
│  • 安全松弛加权: slack_weight_quadratic = 1e6, slack_weight_linear = 1e3 (精确罚函数) │
│  • 几何安全包络: safe_distance_m = 0.015 m, activation_distance_m = 0.500 m          │
│  • 离散衰减约束: decay_gamma = 0.05, constrained_step_stride = 4                     │
│  • 制动预留裕度: enable_brake_margin = true, brake_delay_s = 0.0 (待实机交叉标定)      │
└───────────────────────────────────────────────────────────────────────────────────────┘
```

---

## 2. 参数分层详解与理论敏感度分析

### 2.1 MpcConfig（二次规划优化器核心参数）

| 参数配置项 | 生产标称值 | 理论调节机制与物理含义 | 经验选型依据与实测结论 |
| :--- | :---: | :--- | :--- |
| `solver_eps_abs`<br>`solver_eps_rel` | **$10^{-4}$** | ADMM 算子分裂算法原始与对偶终止公差。 | **必须严格落入单步加加速度盒内**（$16\,\mathrm{ms}$ 下对应 $40\,\mu\mathrm{rad}$）。若放宽至 $10^{-3}$，限幅盒被击穿；若设为 $10^{-6}$，未收敛率激增至 $94\%$。 |
| `max_solver_iterations` | **$200$** | 单控制窗口内 ADMM 最大投影迭代步数上限。 | 达到上限通常源于矩阵病态条件数，单纯增大上限会导致单步耗时达 $173\,\mathrm{ms}$，不可作为实时修复手段。 |
| `weight_jerk` | **$1.0$** | 决策量常加加速度的能量耗散惩罚（$\|w T\|^2$）。 | **消除平坦极小值超曲面上解的非唯一性**。由 0.5 升至 1.0 将大跳窗由 6 降至 2、符号反转由 9 降至 1；若设为 2.0，动作过分平缓，执行时间延长 $60\%$。 |
| `weight_tracking` | **$100.0$** | 关节空间位置目标偏差的二次型惩罚。 | 与 `weight_jerk = 1.0` 形成灵敏度与顺滑性的帕累托最优折中；设为 50 会产生明显跟随滞后。 |
| `weight_velocity`<br>`weight_acceleration` | **$0.0$ / $0.0$** | 速度与加速度导数状态的中间正则化项。 | 在 $16\,\mathrm{ms}$ 预测步长下实测对平滑无正向贡献，导数平抑完全由加加速度正则承担。 |
| `solver_warm_start` | **`true`** | 利用上一时域最优解作为当前优化初始迭代点。 | **工业环境强制常开**。关闭后在深度干涉场景下解质量急剧崩塌（末端构型误差由 $10.8\,\mathrm{mrad}$ 恶化至 $635\,\mathrm{mrad}$）。 |
| `solver_scaling` | **$0$** | OSQP 内部集成的 Ruiz 等比矩阵平衡。 | **强制保持关闭**。矩阵预处理因数在初始化阶段按全零约束行固化，动态环境下反而恶化条件数，耗时翻倍。 |
| `solver_adaptive_rho` | **`true`** | ADMM 增广拉格朗日步长自适应调节。 | **强制常开**。关闭自适应后，超过 $99\%$ 的控制周期触发最大迭代截断，极值加加速度失控越界。 |

---

### 2.2 CbfConfig（控制屏障函数与空间安全几何参数）

| 参数配置项 | 生产标称值 | 理论调节机制与物理含义 | 经验选型依据与实测结论 |
| :--- | :---: | :--- | :--- |
| `enabled` | `false` | 安全屏障行使能总开关（默认需显式开启）。 | 在基准调试阶段关闭 CBF 可解耦分析纯动力学算法问题（`probe_tune cbf-off`）。 |
| `max_rows` | **$12$** | QP 约束矩阵中为安全约束预留的最大固定行数。 | 固化稀疏矩阵模式以支持无动态分配热重载；行数上限直接决定稀疏矩阵分解开销。 |
| `constrained_step_stride` | **$4$** | 预测时域内安全约束抽样步长间隔。 | 步长 4 与全步长（stride=1）在几何间隙上完全等效（差值 $<0.1\,\mathrm{mm}$），但节约近 $45\%$ 求解时间；若步长 $>4$ 则存在采样间穿透风险。 |
| `decay_gamma` | **$0.05$** | 离散时间一阶 CBF 首步衰减收缩因子。 | 控制余量下降速率上限（单窗最大允许消耗约 $5\%$ 安全余量），对应连续时间时间常数 $\approx 3.1\,\mathrm{s}^{-1}$。 |
| `margin_growth_per_step_m` | **$0.5\,\mathrm{mm}$** | 预测时域向远端延伸时的空间安全包络线性膨胀率。 | 线性补偿远端预测点脱离当前切空间时由几何曲率产生的截断误差。 |
| `enable_brake_margin`<br>`brake_delay_s` | **`true`**<br>**$0.0\,\mathrm{s}$** | 解析减速预留裕度与端到端延迟补偿项。 | 将三阶系统相对阶先验折算为有效距离 $\tilde{h} = h - \frac{v_n^2}{2 a_n} - v_n \tau$。实机调试需写入交叉相关实测延迟 `servo_delay_s`。 |
| `slack_weight_quadratic`<br>`slack_weight_linear` | **$10^6$**<br>**$10^3$** | 安全松弛变量的精确双惩罚系数。 | 线性项 $10^3$ 提供非零次梯度下界，保证可行域内松弛绝对归零；二次项 $10^6$ 确保松弛仅作为绝对极限下的受控降级手段。 |

---

### 2.3 CollisionQuery::Config（几何查询引擎参数）

| 参数配置项 | 生产标称值 | 理论调节机制与物理含义 | 经验选型依据与实测结论 |
| :--- | :---: | :--- | :--- |
| `safe_distance_m` | **$15\,\mathrm{mm}$** | 机械臂外表面与环境障碍物之间的几何安全硬阈值。 | 工业单元标准配置；实测真实几何最小物理间隙。 |
| `activation_distance_m` | **$500\,\mathrm{mm}$** | 触发建立 CBF 约束行的构型空间包围搜索半径。 | **理论下界必须完全包络最大刹停距离**（$d_{\mathrm{brake}} \approx 0.33 \sim 0.42\,\mathrm{m}$）；低于 $250\,\mathrm{mm}$ 会引发高速冲刺下的行违约。 |
| `self_activation_distance_m` | **$100\,\mathrm{mm}$** | 机械臂自身连杆间自碰撞检测触发半径。 | 自碰撞安全硬间隙在底层固定为 $1\,\mathrm{mm}$，通过宽搜索半径早期捕捉自干涉趋势。 |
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
    • 标定：将识别出的实际滞后时长写入 CbfConfig::brake_delay_s (通常为 20~60 ms)。
                    │
                    ▼ 通过
  【第四阶段：死锁、相向夹击与全局调度联动验证】
    • 动作：构造对向狭缝或完全阻挡工况
    • 目标：核查 opposing_rows 与 stalled 状态位触发逻辑
    • 验收准则：机械臂在安全距离外平稳停稳并上报停滞，全局规划线程正确接管并重规划。
```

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

**三个必须同步的参数**（沿路点链逐个执行时交接的前提，roadmap §8.2）：`safe_distance_m` = 实时层安全距离；`control_period × horizon` = 实机配方（16 ms × 16）；两端 `SceneLoaderOptions` 一致（尤其 `load_flange_tools`）。

## 2. 旧配方对照实验数据（只用于追溯）

本节解释现有默认值的来源，不提供当前实机参数。现行 16 ms × 16 配方以文首默认表和 [experiments.md](experiments.md) §16 为准；不同窗长、预测步数或求解容差之间不能横向比较收敛率。

表中缩写：`conv` 是求解器正常收敛的窗口比例；$\xi_{\max}$ 是最大安全约束松弛量；`opp` 是检测到对向安全约束的窗口数；`Δw50` 是 jerk 跨窗口变化超过 50% 上限的次数；`remain` 是结束时仍未到达终点的最大关节距离。

**eps（200 迭代，4 ms 窗，`direct_p2p_cbf`）**：

| eps | 无 CBF 时达到迭代上限 | 有 CBF 时达到迭代上限 | 间隙 | 松弛量 | 目标误差 |
| --- | --- | --- | --- | --- | --- |
| 1e-6 | 69% | 94% | +9.8 mm | 0.008 mm | 14.1 mrad |
| 1e-5 | 7% | 70% | +10.1 mm | 0.006 mm | 13.0 mrad |
| **3e-5** | **2%** | **66%** | +10.4 mm | 0.007 mm | 12.9 mrad |
| 1e-4 | 1% | 52% | +12.6 mm | 1.570 mm | 11.9 mrad |

**weight_jerk（eps 3e-5）**：从 0 增至 0.5 后，无 CBF 时达到迭代上限的窗口从 42 降至 0；启用 CBF 时从 1332 降至 780。跨窗口大幅 jerk 跳变消失，目标误差从 0.05 mrad 增至 9.9 mrad。

**已排除的方案**：重新启用 scaling、按梯度范数逐窗归一化 CBF 行、增大 rho、关闭 adaptive rho、只提高迭代上限。polish 在当前 16×16 配方中没有观察到平滑收益，因此默认关闭；这是计算成本取舍，不属于错误方案。

**weight_jerk 的速度不变性（CBF off，park→load，T=32 ms，N=16，wt=100，四个 SPEED × 三个 wj）**：wj=0.5 在 speed 1.0/0.4/0.1/0.05 下全部 conv≈100%、求解最快（0.26 vs 1.07 ms）、Δw50 降 40–70%、沉降窗数更少（99→79）。原因：决策量是 $w/j_{\max}$，代价比 $(w_t/w_j)\cdot\mathrm dt^4$ 与限幅缩放无关。残余 Δw50（52–78 次）是 SGR 可停设定点重投影的合法换向，不是求解器噪声。wj=0.1 是中间值，效果不如 0.5 好。

**probe_jerk_clip（park→load，speed 0.4，T=16 ms，wj=0）**：归一化 jerk 超过 $1+10^{-6}$ 的窗口占比，随迭代上限 200 / 400 / 1000 / 4000 分别为 48.9% / 25.8% / 19.7% / 23.2%。当 $w_j\ge 0.05$ 时不再超过上界，且所有窗口均正常收敛。eps 3e-5 与 1e-6 的结果接近，说明 jerk 权重是主要因素。注意在该旧配方中，$w_j=0.5$ 会使运动变慢，8 s 内未到达目标。

**probe_tune（产品配方 park→load，speed 0.05，T=32 ms，N=32，CBF on，stride 1）**：

| 组 | 关键读数 |
| --- | --- |
| base as-script | conv 0%、opp 187/187（对向安全约束每窗都在）、ξmax 2.24 mm、均值 18.8 ms、Δw50=46、未沉降（remain 1.9） |
| cbf-off | conv 54.5%、均值 2.3 ms、Δw50=31 |
| wj=0 / 0.05 / 0.5 | Δw50 **82 / 60 / 46**，maxΔw/j 2.9/2.9/2.8——wj 只能减轻、不能消除（CBF 行本身的换向还在） |
| stride=4 | 均值 **7.6 ms**（stride 1 为 18.8）、ξ 2.67——该旧配方的 stride 1 让均值逼近 32 ms 窗预算，conv 仍是 0% |
| K=1（max_rows_per_group） | ξmax 23 mm、**hmin −13.8 mm 穿透**——该配方至少 K=2 |
| act=50mm | ξmax 45 mm、hmin −7.6 mm——激活半径放大反而更差 |
| Q=1e4 | ξmax 11.7 mm、**hmin −1.0 mm**——松弛量惩罚太弱，安全约束守不住 |
| grow=2mm | ξmax 42.7 mm、Δw50 135——余量增长是负担 |
| scale=1mm | 归一化 $\lVert w_0\rVert$ 达到 **1.31**，超过上界 1，说明行系数放大后矩阵条件变差；scale=100mm 时安全约束相对更弱，$\xi=3.6$ mm |
| term（tf/tv/ta） | 与基线近似相同；终端权重组在该扫描范围内没有可重复影响 |
| solver adap-off | 归一化 $\lVert w_0\rVert$ 达到 **1.10**，超过上界 1；关闭热启动时 Δw50 从 46 降至 32，但深度穿透场景的安全指标明显恶化；rho=1 时 Δw50 增至 57 |
| window N=8 | conv 96.3%、均值 0.30 ms、Δw50=1、但 remain 2.7（进度差）；N=64 均值 76 ms 超预算 |
| window T=64ms | Δw50=90、ξ 4.8——长窗更多跳变 |

## 3. 工具与症状对照

| 症状 | 工具 | 参数 |
| --- | --- | --- |
| 线抖动 / 窗间 jerk 翻转 | `probe_tune` 的 **Δw50 / maxΔw/j 列**（每窗首窗 jerk 跨窗差） | 当前先核对 $w_j=1$；同 link 非对向 CBF 行切换可试已实现的 soft-min（默认关闭） |
| 归一化 jerk 超过上界（`max_w0_tilde>1`） | `probe_jerk_clip`（扫描迭代上限、eps、polish 和 $w_j$） | 历史数据中 $w_j\ge0.05$ 后不再超出上界；只改 eps 无效 |
| 大量窗口达到迭代上限 | `probe_jerk_clip` 和 `probe_tune` 的收敛率列 | 检查 eps、约束步长和预测步数；旧配方中 stride 1→4 将均值 18.8 ms 降至 7.6 ms，N=64 则超出预算 |
| CBF 最近接触对反复切换 / 松弛量反复 | `probe_hysteresis`（topΔ/setΔ/2nd-1st mm） | `witness_hysteresis_m`、`max_rows_per_group`（K=1 会穿透，别用） |
| 单个参数影响 | `probe_tune`（cost/cbf/slack/geom/**term/solver/window** 七组） | 对应组 |
| 沉降时间 / 巡航占用 | `bench_regulate [speed] [dt] [points] [max_s] [iters] [horizon]` | SPEED、horizon、points |
| 墙案例回退验证 | `probe_cbf_wall`、`probe_solver_sensitivity` | — |
| 新旧版本行为差异 | `compare_head_cbf`（同源双编译对比） | — |

## 4. 已完成工作与剩余问题

### 已完成

- 已加入跨窗口 jerk 变化、终端权重、求解器设置、窗长和 stride 的自动扫参。
- soft-min 行聚合已经实现并完成保守性、接触对切换和对向保护测试；当前默认关闭。
- 当前 16×16 默认值已经通过完整 `RealtimeLoop` 和 1 ms 填充复测。

### 剩余问题

- 停到终点前偶尔会出现单窗口 `stalled`，需要区分真正停滞和接近终点时的低速状态。
- 旧 32 ms 配方曾在所有窗口报告对向安全约束。将 `opposing_rows` 用作自动重规划触发器前，必须在当前 16×16 配方上重新测量连续窗口分布。

## 5. 实机前调参顺序

1. **先关闭 CBF（`--no-cbf` / `probe_tune cbf-off`）**：先调整 eps 和 $w_j$，使求解器基本收敛且跨窗口 jerk 没有异常跳变。这样可以先排除几何因素。

2. **开 CBF**：看松弛量与 `min_barrier_h`；松弛量反复 → hysteresis/soft-min；松弛量一次冲高 → 制动裕度（brake_delay、margin）。

3. **看 `work` 与 `limit` 比**（协议验收第 3 步）：work 稳定 < 一窗，limit≈1 不超过上界。

4. **改变绕行方向或更换目标**：出现持续 `opposing_rows`，或 `max_slack>1 mm` 时，停止并交给上层重新规划；不要通过放宽 QP 安全约束继续接近。

5. 数字变了就重跑对应 probe 并更新 §2 与 experiments.md。
