# 调参指南

旋钮地图 + 已测结论 + 工具与症状对照 + 没做的。算法依据见 [survey.md](survey.md) §8 与 [experiments.md](experiments.md) §15；本机数字全部来自 OSQP 1.0.5、C12A 单元、200 迭代上限（除非注明）。

**前提（默认已知，不需要实验验证）：局部梯度没有全局视野。** 本指南的所有旋钮都是局部行为旋钮（平滑、slack、预算、切向滑、正确停住）；它们不会、也不需要让快层获得全局绕行能力——全局到达只在专门设计的机制（RRT 慢层 / 规划层）里。不要为"局部机制没有全局能力"设计调参实验。

默认上柜配方：`POINTS=16`（16 ms 窗，`PLAN_DT = SAMPLE_DT × POINTS`）、`horizon=16`、`weight_tracking=100`、`weight_jerk=1`、`weight_velocity=weight_acceleration=0`、`eps=1e-4`、`slack_Q/L=1e6/1e3`、`safe=15 mm`、`hysteresis=0`、`brake_delay=50 ms`、`cbf_check_stride=0`。`tools/probe_tune_16x16.cpp` 走完整 `RealtimeLoop` 和 1 ms cubic fill；本轮选择数据在 §2。

## 1. 旋钮地图

### MpcConfig（QP 本体）

| 旋钮 | 默认 | 作用 | 已测结论 |
| --- | --- | --- | --- |
| `solver_eps_abs` / `solver_eps_rel` | **1e-4** | ADMM 终止容差（无量纲）。必须落在 jerk 盒内（判据见 experiments §6） | 16×16 配方与 `slack_L=1e3` 联用：未收敛 4.1%，slack 0.425 mm；**1 ms QP 禁用** |
| `max_solver_iterations` | 200 | 迭代上限；触顶=「ADMM 停在哪算哪」 | 提上限不是修复（16000 迭代 173 ms，见 mpc_config.h 注释）；先查 eps 与 conditioning |
| `weight_jerk` | **1.0** | 窗内 jerk 正则，解非唯一性的解药 | 16×16：0.5→1.0 把大跳窗 6→2、符号翻转 9→1；2.0 稍平滑但运行约慢 60% |
| `weight_tracking` | **100** | 跟踪强度 | 与 `weight_jerk=1` 是本轮速度/平滑折中；50 更平滑但明显更慢 |
| `weight_velocity` / `weight_acceleration` | **0 / 0** | v、a 正则 | 16×16 在 0–2 内无可重复收益；平滑由 jerk 正则承担 |
| `weight_terminal_velocity` / `_acceleration` / `terminal_weight_factor` | 10 / 1 / 5 | 终端 $(v_N,a_N)\to 0$ 与末端跟踪加权 | probe_tune term 组：对本配方无感（≈baseline）；末端换向机制不在这三个权重上 |
| `polish` | **false** | 一次额外分解换干净松弛 | 16×16 无平滑收益；默认关以省一次分解 |
| `solver_warm_start` | true | 相邻窗暖启动 | **必须 true**：冷解在温和食谱上显得跳变更少，但深穿案例触顶窗的冷迭代是废的（goal error 10.8→635 mrad、间隙 +13.0→+2.1 mm）；暖启动是触顶窗可用的前提 |
| `solver_scaling` | 0 | OSQP 自带 Ruiz 均衡 | **保持 0**。因数在 setup 按全零 CBF 槽冻结，重开无效且 peak 翻倍（experiments §15b） |
| `solver_rho` / `solver_adaptive_rho` | 0.1 / true | ADMM 步长 | rho 0.1–1.0 几乎不动；**adaptive 必须开**（关掉触顶 99% 且 \|w0\| 出盒到 1.10） |
| `horizon` | 16 | 前瞻窗数 | bench_regulate 可扫；$H=NT$ 决定可停集与过冲（regulate.md §1） |
| `dt` | **16 ms** | 窗长 | 决定 jerk 盒与容差之比；**改 dt 必须重查 eps 判据** |

### CbfConfig（屏障行）

| 旋钮 | 默认 | 作用 | 已测结论 |
| --- | --- | --- | --- |
| `enabled` | false | 开关 | 关 CBF 的裸跑是调参基线（probe_tune `cbf-off`） |
| `max_rows` | **12** | QP 保留行数（sparsity 固定） | 行数直接乘求解时间 |
| `constrained_step_stride` | **2** | 约束密度 | 16×16 下 stride 1/4 无平滑收益；1 更慢，4 只省时间。>4 有穿透案例 |
| `decay_gamma` | 0.05 | 一阶衰减率（类 K 系数离散化 ~0.004，现用值更激进，靠制动裕度托底） | probe_tune 扫 0 / 0.2 |
| `margin_epsilon_m` / `margin_growth_per_step_m` | 0 / **0.5 mm/step** | 每结点余量 | 保持现有默认 |
| `enable_brake_margin` / `brake_delay_s` | true / **0.050** | 扣刹停距离与延迟行程 | 16×16 扫 0–200 ms 差异小；默认 50 ms，真机应替换成实测 servo 延迟 |
| `barrier_length_scale_m` | 10 mm | 行归一化（界 O(1)、容差不再是物理违约） | probe_tune 扫 1 / 100 mm；**按窗除以梯度范数的归一化已证伪**（eps_abs 绝对容差被放大 60 倍，experiments §15b） |
| `slack_weight_quadratic` / `_linear` | **1e6 / 1e3** | 松弛代价 | 16×16：L=1e3 将未收敛率约 51%→4.1%，峰值 slack 0.425 mm；L=0 slack 更大，L≥3e3 conditioning 变差 |

### CollisionQuery::Config（几何/行供给）

| 旋钮 | 默认 | 作用 | 已测结论 |
| --- | --- | --- | --- |
| `safe_distance_m` | **15 mm** | 环境气隙 | 当前单元默认 |
| `activation_distance_m` | **150 mm** | 建行半径 | 小于安全距离和制动行程会漏掉该提前建立的行 |
| `witness_hysteresis_m` | **0** | 新对必须更近才替换 | soft-min 与 hysteresis 在本轮无收益；需要时按 1 mm 起扫 |
| `max_rows_per_group` | **2** | 每组 top-K | K=1 有漏检/穿透案例 |

### 运行时（MicroiMPCConfig / RealtimeLoopConfig）

| 旋钮 | 默认 | 作用 |
| --- | --- | --- |
| `control_period` / `points_per_segment` / `sample_period_s` | 16 ms / 16 / 1 ms（柜上） | 16 ms 窗 × 1 ms 线样；QP 只在结点 |
| `max_consecutive_unconverged` | 0（关） | 连续触顶升级停。**默认关**；若开启，注意带 CBF 时 36–66% 窗仍触顶，阈值别设太小 |
| `cbf_check_stride` | 0 | 逐样净空诊断（吃播放窗），只用于诊断 |
| `drain_after_last` / `drain_after_last_s` | true / **0.060** | 末包播完再断 TCP。开反馈（`use_feedback`）盯 `FeedbackJointState.time_stamp` 越过最后采样即提前结束（证明播完）；无反馈按 60 ms ≈ 上一段 + 本段 + 余量计时。ACK 只代表入队，别只等一窗就拆（protocol §2） |
| `nullspace_cost.enabled / gain / tangent_step_rad / yield_band_rad / preferred_position_rad` | **关** / 0 / 0 / 0.05 / 关节盒中心 | 实验性：SGR 设定点不动，QP 加有界切向次级 cost（[sgr_nullspace_escape.md](sgr_nullspace_escape.md) §6.2）。Hessian 稠密化（每窗重分解，实测 solve mean +18%、max ~4.1 ms 仍在 16 ms 窗内）；同方向来源、同门限的 A/B 无到达收益（experiments §19/§20），**默认保持关**；到达能力仍由 RRT 换边提供 |

### RrtPlannerConfig（RRT 慢层，0.2.0）

RRT 只在离线 / 规划线程跑，不进 16 ms 窗；这些旋钮影响的是**解出来没有、路径长短、via 走不走得通**，不影响实时预算。`configure()` 逐项校验；MORA 侧字段的映射见 `planner/rrt_planner.cpp::solveRrt`。规划余量 `safe_distance_m` 与快层气隙 `collision.safe_distance_m` 必须一致（roadmap §8.2）。

| 旋钮 | 默认 | 作用 | 备注 |
| --- | --- | --- | --- |
| `expand_step_size_rad` | 0.4 | 树每次生长步长 [rad]；大=探索快、窄缝易跳过 | MotionPlan 接口同名默认 |
| `goal_threshold_rad` / `goal_bias` | 0.01 / 0 | 到达判定；向终点采样的概率 | goal_bias 大=直路快、绕行差 |
| `max_time_s` / `max_iteration` | 5.0 / 100000 | 单次求解墙钟 / 采样预算 | 求解器按 max_iteration 预分配结点存储，别设太大 |
| `safe_distance_m` | 0 | RRT 校验余量 [m]；0=只挡穿墙 | **必须 ≤ 快层气隙**，否则 via 进不去（roadmap §8.2） |
| `pose_clearance_m` | 0 | 起终点自身必须有的余量 | |
| `discrete_check_resolution_rad` / `_m` / `time_step_s` | 0.1 / 0.01 / 0.02 | 边离散校验的角 [rad] / 笛卡尔 [m] / 时间 [s] 分辨率 | **时间项 `discrete_check_time_s` 可配**：只作用于 `kRuckigJoint` 插值与 `post_check_trajectory` 的轨迹离散；`kLinearJoint` 只用角分辨率。MotionPlan 接口没暴露它，这里补齐 |
| `joint_step_size_limit` | 0.2 | 单段插值的关节步长上限 [rad]（`kLinearCartesian` 时防奇异） | |
| `check_order` | `HeadAsymptotic` | 边校验顺序；Asymptotic 稀疏→加密，长边先定位失败区 | MotionPlan 硬编码 HeadAsymptotic |
| `move_type` | `LinearJoint` | 状态间插值方式；`RuckigJoint`/`LinearCartesian` 会启用时间/距离分辨率 | 参考实现同默认 |
| `post_check_trajectory` | false | 解出后对时间参数化轨迹再校验（更严更慢） | |
| `batch_size` / `joint_weight` | 100 / 空 | 每批采样数；逐关节采样权重（空=均匀） | |
| `lazy_validation` | false | 生长只验顶点、连接后验边 | 大树上省时间，长无效边浪费 |
| `connect_progress_angle` | 2π/3 | 连接尝试的方向角阈值 [0, π] | 聚焦对向树 / 终点；π 允许任意方向（曾测 2π/3 的 4-via 路径 slack 1.16 mm 越线） |
| `reward_local_sampling_probability` | 0.6 | 奖赏结点局部高斯采样概率 | 0 树无偏；0.6 窄缝更敢钻、路径更贴壁 |
| `gaussian_sampling_radius_rate` | 3.0 | 局部高斯半径 × expand step | |
| `maximum_allowable_node_cost` | inf | 结点代价上限，超出剪枝 | 配合自定义结点代价 |
| `number_of_multithreading` | 0（自动） | RRT 并行度；1=确定性单线程 | 0 = max(1, 核数−2)，同参考实现 |
| `try_one_shot` / `sample_in_informed_set` | true / true | 先试直连；首解后进 informed set | |
| `simplify_level` | `Strong` | 路径简化强度 | 参考实现同默认 |
| `seed_mode` / `random_seed` | `New` / 0 | 种子策略 | `Fixed` + 非 0 seed 可复现；sweep_rrt_seed.py 表明成功率随 seed 波动 |
| `sanity_check_{option,problem,start,goal}` | 全 true | 求解前自检 | 关掉只用于诊断 |
| `dump_detail_info` | false | 保留全部树结点（`RrtPlan.sampled_nodes`） | 吃内存 |
| `serialize_dump` / `serialization_on_failure` | false / false | 求解 JSON 落盘（MORA 日志目录旁） | 失败分析用 |
| `logger_level` | `Brief` | 求解日志量级 | |

**三个必须同步的旋钮**（走链交接的前提，roadmap §8.2）：`safe_distance_m` = 快层气隙；`control_period × horizon` = 柜上配方（16 ms × 16）；两端 `SceneLoaderOptions` 一致（尤其 `load_flange_tools`）。

## 2. 已测结论速查（OSQP 1.0.5）

**eps（200 迭代，4 ms 窗，`direct_p2p_cbf`）**：

| eps | 裸跑触顶 | CBF 触顶 | 间隙 | slack | goal err |
| --- | --- | --- | --- | --- | --- |
| 1e-6 | 69% | 94% | +9.8 mm | 0.008 mm | 14.1 mrad |
| 1e-5 | 7% | 70% | +10.1 mm | 0.006 mm | 13.0 mrad |
| **3e-5** | **2%** | **66%** | +10.4 mm | 0.007 mm | 12.9 mrad |
| 1e-4 | 1% | 52% | +12.6 mm | 1.570 mm | 11.9 mrad |

**weight_jerk（eps 3e-5）**：0 → 0.5 时裸跑触顶 42→0、CBF 1332→780，窗间大跳变清零，goal err 0.05→9.9 mrad。

**已证伪**：scaling 重开（冻结因数）、CBF 行按窗归一化（eps_abs 语义）、rho 调大、adaptive 关掉、polish 关掉、纯提迭代上限。

**weight_jerk 的速度不变性（CBF off，park→load，T=32 ms，N=16，wt=100，四个 SPEED × 三个 wj）**：wj=0.5 在 speed 1.0/0.4/0.1/0.05 下全部 conv≈100%、求解最快（0.26 vs 1.07 ms）、Δw50 降 40–70%、沉降窗数更少（99→79）。原因：决策量是 $w/j_{\max}$，代价比 $(w_t/w_j)\cdot\mathrm dt^4$ 与限幅缩放无关。残余 Δw50（52–78 次）是 SGR 可停设定点重投影的合法换向，不是求解器噪声。wj=0.1 是中间档，不如 0.5 干净。

**probe_jerk_clip（park→load，speed 0.4，T=16 ms，wj=0）**：`max_w0>1+1e-6` 的窗占比 48.9%（200 iters）→ 25.8%（400）→ 19.7%（1k）→ 23.2%（4k）；**wj≥0.05 全部归零且 conv 100%**。eps 3e-5 行与 1e-6 行几乎一致（wj 支配出盒率）。注意 wj=0.5 在该配方下 settle=0（正则拖慢沉降，8 s 内到不了 goal）。

**probe_tune（产品配方 park→load，speed 0.05，T=32 ms，N=32，CBF on，stride 1）**：

| 组 | 关键读数 |
| --- | --- |
| base as-script | conv 0%、opp 187/187（对向屏障每窗都在）、ξmax 2.24 mm、均值 18.8 ms、Δw50=46、未沉降（remain 1.9） |
| cbf-off | conv 54.5%、均值 2.3 ms、Δw50=31 |
| wj=0 / 0.05 / 0.5 | Δw50 **82 / 60 / 46**，maxΔw/j 2.9/2.9/2.8——wj 缓减不根除（CBF 行本身的换向还在） |
| stride=4 | 均值 **7.6 ms**（stride 1 为 18.8）、ξ 2.67——stride 1 新默认让均值逼近 32 ms 窗预算，conv 仍是 0% |
| K=1（max_rows_per_group） | ξmax 23 mm、**hmin −13.8 mm 穿透**——该配方至少 K=2 |
| act=50mm | ξmax 45 mm、hmin −7.6 mm——激活半径放大反而更差 |
| Q=1e4 | ξmax 11.7 mm、**hmin −1.0 mm**——松弛太软守不住 |
| grow=2mm | ξmax 42.7 mm、Δw50 135——余量增长是负担 |
| scale=1mm | \|w0\| **1.31 出盒**（行系数放大，conditioning 恶化）；scale=100mm 更软（ξ 3.6 mm，>1mm 仅 16 窗） |
| term（tf/tv/ta） | 全部 ≈ baseline——终端权重组对这个配方无感 |
| solver adap-off | \|w0\| **1.10 出盒**；warm-off Δw50 46→**32**（每窗冷解反而更一致）；rho=1 Δw50→57 |
| window N=8 | conv 96.3%、均值 0.30 ms、Δw50=1、但 remain 2.7（进度差）；N=64 均值 76 ms 超预算 |
| window T=64ms | Δw50=90、ξ 4.8——长窗更多跳变 |

## 3. 工具与症状对照

| 症状 | 工具 | 旋钮 |
| --- | --- | --- |
| 线抖动 / 窗间 jerk 翻转 | `probe_tune` 的 **Δw50 / maxΔw/j 列**（每窗首窗 jerk 跨窗差） | wj 0→0.5（缓减）；CBF 行换向靠 soft-min（未做） |
| ADMM 出盒（`max_w0_tilde>1`） | `probe_jerk_clip`（iters/eps/polish/wj 扫，含 3e-5 行） | wj≥0.05 即归零；eps 无效 |
| 大量触顶（conv% 低） | `probe_jerk_clip` conv% 列、`probe_tune` conv% 列 | eps；stride（1→4 均值 18.8→7.6 ms）；N（64 超预算） |
| CBF 最近对反复切换 / slack 反复 | `probe_hysteresis`（topΔ/setΔ/2nd-1st mm） | `witness_hysteresis_m`、`max_rows_per_group`（K=1 会穿透，别用） |
| 单旋钮影响 | `probe_tune`（cost/cbf/slack/geom/**term/solver/window** 七组） | 对应组 |
| 沉降时间 / 巡航占用 | `bench_regulate [speed] [dt] [points] [max_s] [iters] [horizon]` | SPEED、horizon、points |
| 墙案例回退验证 | `probe_cbf_wall`、`probe_solver_sensitivity` | — |
| 新旧版本行为差异 | `compare_head_cbf`（同源双编译对比） | — |

## 4. 还没做的（缺口）

1. ~~窗间 jerk 跳变没有工具在测~~ **已补**：`probe_tune` 的 Δw50 / maxΔw/j 两列（首窗 jerk 跨窗差，阈值 0.5·j_max）。
2. ~~终端权重组未扫~~ **已补**（term 组：tf/tv/ta），首批结论：对 park→load 配方无感（≈baseline）——末端换向的机制不在这三个权重上，见 5.1。
3. ~~eps×weight_jerk 联合~~ **已补**：probe_jerk_clip 新行（e3e5/e3e5-wj0.5/e1e-5-wj0.5/e3e5-400），结论：wj 支配出盒率，eps 3e-5 与 1e-6 无差。
4. ~~warm_start、rho/adaptive 没固化~~ **已补**（solver 组）：adap-off 出盒 1.10、warm-off 跳变更少、rho=1 更差。
5. ~~horizon/points 缺自动扫~~ **已补**（window 组：N=8/64、T=16/64 ms）。
6. ~~stride 1 × eps 3e-5 复测~~ **已答**：stride 1 均值 18.8 ms 逼近 32 ms 预算、conv 仍 0%，stride 4 为 7.6 ms——stride 新默认要重新权衡。
7. ~~soft-min 行聚合~~ **已实现**（`soft_min_temperature_m`，0=关）：单元级验证齐全（保守性、换手、对向护栏）；真实场景近距对集中在贴框区（probe_softmin_case 找到 140/404 位形），闭环远离该区时指标不变。剩余 Δw50/opp 的主要贡献者是**跨 link 对向动力学**，不在 soft-min 职责内——它的杠杆是 opposing→停/换目标语义（7.2.3）或规划层换边。
8. **wj=0.5 与 stall 标记的交互**：阻尼着陆在 settle 判定前可能有一窗读作 stalled（v、a 同时低于阈值）——诊断噪音，非故障；上柜日志里偶发 stalled=1 不必当停滞处理。
9. **opp=187/187**：产品配方每窗都在报对向屏障（`opposing_rows` 常亮）——stall 信号的意义与处理未验证（按设计应上报换目标，但该配方并未卡死）。

## 5. 上柜前调参顺序

1. **裸跑（`--no-cbf` / probe_tune `cbf-off`）**：先调 eps、wj 让裸跑收敛（conv%≈100）且窗间 Δw 干净——不带几何，最快迭代。
2. **开 CBF**：看 slack 与 `min_barrier_h`；slack 反复 → hysteresis/soft-min；slack 一次冲高 → 制动裕度（brake_delay、margin）。
3. **看 `work` 与 `limit` 比**（协议验收第 3 步）：work 稳定 < 一窗，limit≈1 不越界。
4. **换边/目标**：`opposing_rows` 或 `max_slack>1 mm` 上报即停或换目标，不在 QP 里硬拗。
5. 数字变了就重跑对应 probe 并更新 §2 与 experiments.md。
