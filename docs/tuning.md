# 调参指南

本文先给当前推荐参数，再给历史对照实验数据、诊断工具和实机（上机柜）调参顺序。算法依据见 [survey.md](survey.md) §8 与 [experiments.md](experiments.md) §15；除非另有说明，实验使用 OSQP（二次规划求解器）1.0.5、C12A 单元和 200 次迭代上限。

这些参数只调整实时控制层（快层）的平滑性、安全余量、计算时间和停车行为，不能代替全局规划，见[设计前提](README.md#设计前提)。

默认实机配方：`POINTS=16`（16 ms 窗，`PLAN_DT = SAMPLE_DT × POINTS`）、`horizon=16`、`weight_tracking=100`、`weight_jerk=1`、`weight_velocity=weight_acceleration=0`、`eps=1e-4`、`slack_Q/L=1e6/1e3`、`safe=15 mm`、`hysteresis=0`、`brake_delay=0`、`cbf_check_stride=0`。选择依据见 [experiments.md](experiments.md) 第 16 节；本文第 2 节只保留旧配方的追溯数据。

## 1. 当前参数说明

### MpcConfig（二次规划 QP 本体）

| 参数 | 默认 | 作用 | 已测结论（16 个预测点 × 16 ms 窗长） |
| --- | --- | --- | --- |
| `solver_eps_abs` / `solver_eps_rel` | **1e-4** | ADMM（OSQP 使用的交替方向乘子法）终止容差（无量纲）。必须落在 jerk 限幅范围内（判据见 experiments §6） | 16×16（16 个预测点 × 16 ms 窗长）配方与 `slack_L=1e3` 联用：未收敛 4.1%，松弛量（slack，允许安全约束被临时突破的惩罚项，正常应为 0）0.425 mm；**1 ms QP 禁用** |
| `max_solver_iterations` | 200 | ADMM 迭代次数上限 | 达到上限时应先检查终止容差和矩阵条件数；单纯提高上限曾使求解时间增至 173 ms，不能作为实时修复 |
| `weight_jerk` | **1.0** | 窗内 jerk 正则项，用于在解不唯一时选出平稳解 | 16×16：0.5→1.0 把大跳窗 6→2、符号翻转 9→1；2.0 稍平滑但运行约慢 60% |
| `weight_tracking` | **100** | 跟踪强度 | 与 `weight_jerk=1` 是本轮速度/平滑折中；50 更平滑但明显更慢 |
| `weight_velocity` / `weight_acceleration` | **0 / 0** | v、a 正则 | 16×16 在 0–2 内无可重复收益；平滑由 jerk 正则承担 |
| `weight_terminal_velocity` / `_acceleration` / `terminal_weight_factor` | 10 / 1 / 5 | 终端 $(v_N,a_N)\to 0$ 与末端跟踪加权 | 在当前配方的扫描范围内未观察到可重复差异；末端换向主要不是由这三个权重决定 |
| `polish` | **false** | 做一次额外分解，让松弛量更小 | 16×16 无平滑收益；默认关闭以省一次分解 |
| `solver_warm_start` | true | 热启动（把上一窗口的解作为本窗口初值） | **必须开启**：关闭后，深度穿透案例的目标误差从 10.8 mrad 增至 635 mrad，最小间隙从 +13.0 mm 降至 +2.1 mm；达到迭代上限时，热启动解明显更可靠 |
| `solver_scaling` | 0 | OSQP 自带的 Ruiz 均衡 | **保持 0**。因数在 setup 阶段按全零安全约束行固定不变，重新启用无效且 peak 翻倍（experiments §15b） |
| `solver_rho` / `solver_adaptive_rho` | 0.1 / true | ADMM 步长 | rho 在 0.1–1.0 内差异很小；**自适应必须开启**，关闭后 99% 窗口达到迭代上限，归一化 jerk 最大达到 1.10，超过约束上界 1 |
| `horizon` | 16 | 前瞻窗数 | bench_regulate 可以扫描；$H=NT$ 决定可停车集合（从当前状态出发，能在位置、速度、加速度限幅内停下来的状态集合）与过冲（regulate.md §1） |
| `dt` | **16 ms** | 窗长 | 决定 jerk 限幅范围与容差之比；**改 dt 必须重查 eps 判据** |

### CbfConfig（安全约束行）

| 参数 | 默认 | 作用 | 已测结论 |
| --- | --- | --- | --- |
| `enabled` | false | 开关 | 关闭 CBF（控制屏障函数，衡量离碰撞还有多少安全余量的函数）的运行，用于分离求解器问题和几何问题（`probe_tune cbf-off`） |
| `max_rows` | **12** | QP 保留行数（sparsity 固定） | 行数直接乘求解时间 |
| `constrained_step_stride` | **4** | 约束密度 | 16×16 下 stride 1/2/4 无平滑差异；1 更慢，4 省求解时间。>4 有穿透案例 |
| `decay_gamma` | 0.05 | 第一窗口最多可消耗约 5% 的当前余量；值越大，允许接近得越快 | 历史 probe 扫过 0 / 0.2；当前值与制动裕度配合使用 |
| `margin_epsilon_m` / `margin_growth_per_step_m` | 0 / **0.5 mm/step** | 每个预测点（QP 时域上的离散时刻，每个预测点间隔一个控制窗）的余量 | 保持现有默认 |
| `enable_brake_margin` / `brake_delay_s` | true / **0** | 扣除刹停距离与延迟行程 | 未标定默认 0，不扣除延迟项；16×16 扫描 0–200 ms 差异小。有反馈后写入实测 `servo_delay_s`；开关的仿真评估与边界见 [brake_margin_evaluation.md](brake_margin_evaluation.md) |
| `barrier_length_scale_m` | 10 mm | 行归一化（界 O(1)、容差不再是物理违约） | probe_tune 扫 1 / 100 mm；**按窗除以梯度范数的归一化已证伪**（eps_abs 绝对容差被放大 60 倍，experiments §15b） |
| `slack_weight_quadratic` / `_linear` | **1e6 / 1e3** | 松弛量代价 | 16×16：L=1e3 将未收敛率约 51%→4.1%，峰值松弛量 0.425 mm；L=0 时松弛量更大，L≥3e3 时矩阵条件数变差 |

### CollisionQuery::Config（几何/行供给）

| 参数 | 默认 | 作用 | 已测结论 |
| --- | --- | --- | --- |
| `safe_distance_m` | **15 mm** | 环境安全距离 | 当前单元默认 |
| `activation_distance_m` | **500 mm** | 环境/臂间建行半径 | 小于安全距离和制动行程会漏掉该提前建立的行 |
| `self_activation_distance_m` | **100 mm** | 自碰撞建行半径（安全距离固定 1 mm） | 自碰撞候选对按此半径早期进入行池 |
| `witness_hysteresis_m` | **0** | 新接触对必须明显更近时才替换旧接触对 | 当前 16×16 测试未观察到稳定收益；如出现接触对频繁切换，可从 1 mm 开始扫描 |
| `max_rows_per_group` | **2** | 每组 top-K | K=1 有漏检/穿透案例 |

### 运行时（MicroiMPCConfig / RealtimeLoopConfig）

| 参数 | 默认 | 作用 |
| --- | --- | --- |
| `sgr.enabled` | **开** | SGR（可停设定点调节）的可停设定点投影 + 近目标 MIR（MicroiRuckig，参考轨迹生成库）停到终点。关则直接瞄准 `setGoal()`（regulate.md §3 过冲形式），只作对照 |
| `max_consecutive_unconverged` | 0（关） | 连续多个窗口未收敛时升级为停止。当前 16×16 配方未收敛率约 4.1%；启用前应按本机连续分布设置阈值，不能只看总比例 |
| `cbf_check_stride` | 0 | 逐样净空诊断（占用播放窗时间），只用于诊断 |
| `drain_after_last` / `drain_after_last_s` | true / **0.060** | 末包播完再断 TCP。开反馈（`use_feedback`）时观察 `FeedbackJointState.time_stamp`，超过最后采样即提前结束（证明播完）；无反馈按 60 ms ≈ 上一段 + 本段 + 余量计时。ACK 只代表入队，不要只等一个窗口就断开连接（protocol §2） |
| `nullspace_cost.enabled / gain / tangent_step_rad / yield_band_rad / preferred_position_rad` | **关** / 0 / 0 / 0.05 / 关节限幅范围中心 | 实验性：保持 SGR 设定点不变，在 QP 中加入有界切向次级代价，见 [sgr_nullspace_escape.md](sgr_nullspace_escape.md) §6.2。该项使 Hessian 变稠密，平均求解时间增加 18%；[当前零空间实验](experiments.md#当前零空间实验)没有观察到到达收益，因此默认关闭 |

### TrackConfig / ReferenceMode（0.3.0 Track）

Track 默认关闭；`mpc.reference_mode = kTrack` 选择移动参考语义，`track.enabled` 打开参考轨迹窗口（nominal，即 MIR 生成的期望轨迹；`NominalWindow`）输入与 `StoppableBackup` 验收。验收标准见 [trajectory_tracking_visual_guidance.md](trajectory_tracking_visual_guidance.md)、[nominal_trajectory_filter.md](nominal_trajectory_filter.md)；本节暂无独立对照实验数据，保持默认。

| 参数 | 默认 | 作用 | 备注 |
| --- | --- | --- | --- |
| `mpc.reference_mode` | `kRegulate` | 静止设定点（SGR）或移动的参考状态序列 | 参考缓存中没有状态序列时，QP 按 Regulate 方式解释 |
| `mpc.weight_track_velocity` / `_acceleration` / `_jerk` | 5 / 1 / 0.1 | 参考速度 / 加速度 / jerk 偏差权重 | 与 `weight_tracking` 同尺度；位置偏差始终用 `weight_tracking`（默认 100）。配方与 `track_realtime.py` 一致 |
| `track.enabled` | false | 打开 Track 输入、参考窗口缓存（单生产者、单消费者、只保留最新一帧）与回退状态机 | 关闭时 `submitTrackReference()` 被拒，运行时停在 Regulate |
| `track.deviation_budget_rad` | 0.05 | command 与参考轨迹的最大允许偏差 [rad] | 超限判定该参考轨迹不可执行：上报、执行已验证刹停、等新参考轨迹，不继续增大偏差 |
| `track.stale_after_s` | 0.6 | 参考轨迹的 age（自生成后经过的时长）超时 [s] | 0 表示关闭过期停机：预计算窗口在被执行完前一直有效；动态场景建议 >0 |
| `track.verify_backup` | true | 每窗从提交端点推演一次刹停并验证 | 拒绝的窗口不发送，改用回退制动并报 `backup_message` |
| `track.backup_max_duration_s` | 3.0 | 制动推演时长上限 [s] | 超时即“无有效回退” |
| `track.backup_collision_stride` | 0 | 制动推演每 N 个采样做一次碰撞检查 | 0 = 只查运动学；MORA（提供机器人运动学与碰撞查询的库）每次查询都会分配内存，开启它会占用 16 ms 预算 |
| `track.backup_dt` | 0 | 制动推演采样周期 [s] | 0 取 `control_period` |

`example/python/track_realtime.py` 的 `REPLAN_*` 参数演示慢线程参考轨迹生成策略：`fallback`、`max_slack ≥ kBarrierHoldM`、偏差接近预算（仅 CBF 开启时）触发从当前 command 状态重新生成，`REPLAN_MIN_GAP` 只做防抖；无 CBF 或 CBF 未介入时零重规划。

### RrtPlannerConfig（RRT，快速扩展随机树，慢速参考层，0.2.0）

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
