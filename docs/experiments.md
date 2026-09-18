# 实验与选型依据

本文只记**测过、因此这样选**。算法与公式见 [regulate.md](regulate.md)，几何合同见 [collision_avoidance_cbf.md](collision_avoidance_cbf.md)，现在代码在跑什么见 [roadmap.md](roadmap.md)。

数字来自本库离线闭环、直连 P2P、上柜日志与求解器专项测试。更换机械臂、求解容差或窗长后，不能直接比较不同表中的收敛次数。本文中的 slack 指屏障松弛量。

实验遵守统一的[设计前提](README.md#设计前提)：快层只测平滑性、安全余量、计算时间、切向滑动和正确停车；全局到达只在 RRT 或规划层实验中评价。

窗口 QP 形式审计（非 CBF 工程项：归一化、行缩放、弦余量、代价单位、热启动、稀疏复用、参数化网格；CBF 行形式：SCP、stride、soft-min、γ、slack、后端交互）单列在 [qp_form_report.md](qp_form_report.md)，工具 `tools/probe_qp_form.py` 与 `tools/probe_dual_arm_horizon.py`。

## 双臂单步预测与碰撞激活距离（2026-09-17）

后续的多配置、1 ms 解析样本、严格停稳与回退对照见
[双臂 N=1 验证记录](n1_dual_arm_experiments.md)。初步发现了可完成原 demo
条件的 12D 候选，但严格停稳及回退未通过，不能只改 N 就替代现有配方。

固定 `dual_arm.py` 的交叉点对、Track 模式、16 ms 控制窗，改变
`HORIZON` 和 `collision.activation_distance_m`。安全间距保持 30 mm，
自碰撞激活距离保持 10 mm；每次最多运行 420 窗。以下只分析这组
闭环运行的约束可行性，不用它评价局部控制器的全局绕行能力。

| N | 环境/臂间激活距离 | 12D 统一 Track | 6D 两实例 Track |
| --- | --- | --- | --- |
| 1 | 0.15 m | 87 窗后标记 blocked；最大 slack 5.25 mm | 第 58 次计算报告不可行 |
| 1 | 0.25 m | 第 187 次计算报告不可行 | 第 63 次计算报告不可行 |
| 1 | 0.50 m | 第 189 次计算报告不可行 | 第 116 次计算报告不可行 |
| 1 | 1.00 m | 第 187 次计算报告不可行 | 第 115 次计算报告不可行 |
| 1 | 关闭 CBF（对照） | 213 窗到达，采样最小臂间距离 −32.24 mm | 420 窗内未到达，采样最小臂间距离 −107.65 mm |
| 16 | 0.25 m | 266 窗到达，采样最小臂间距离 +45.25 mm | 本轮未重复 |

在每次 `compute_step()` 调用前读取 command 的 q/v/a，按
`PositionMpc` 的首窗硬限幅计算允许的 jerk 区间，包括位置收紧量
`a_max*T²/8` 和速度收紧量 `j_max*T²/8`。表中所有报告不可行的
运行都出现了速度约束与 jerk 约束无交集，状态均为有限数。

例如 N=1、12D、激活距离 0.25 m 时，第 1 轴失败前：
`v=1.953832747 rad/s`、`a=4.079999439 rad/s²`，限幅为
`v_max=2 rad/s`、`a_max=6 rad/s²`、`j_max=60 rad/s³`。
下一窗的速度为 `v_next=v+a*T+j*T²/2`。即使使用 `j=-60`，
也会得到约 `2.01143 rad/s`，超过原始速度限幅；按 QP 收紧后的
速度限幅，需要 `j<=-164.318 rad/s³`，与 `j>=-60` 冲突。

因此，提高碰撞激活距离会改变轨迹和失败时刻，但本轮 0.25→0.5→1 m
都没有消除故障。不能把这次问题归因于“激活距离太小”。CBF 会改变
闭环状态，但失败处的硬限幅冲突即使去掉碰撞约束也存在。
活跃 CBF 行的松弛变量没有上限，不能解释为“松弛超上限导致不可行”。

这说明当前配方下，单窗末端满足限幅不等于下一窗仍然有解。要支持
N=1，需进一步核对候选 command 的后续减速能力、Track 制动验证与
QP 收紧限幅的一致性，以及失败后的制动接续。不能据此断言单步
CBF 原理不可行，也不能仅放宽松弛代价就认为问题已解决。

`dual_arm_common.py` 当前按实验需求设为 N=1；这不是通过验证的推荐
配方。原先通过的对照为 N=16；16×1 ms 发送采样和 16 ms 控制窗不变。

## QP 后端：OSQP vs Clarabel（2026-09-17）

### 接入方式

`MICROI_MPC_BUILD_CLARABEL=ON` 加
`MICROI_MPC_CLARABEL_DIR=<Clarabel.cpp 源码树>` 时，CMake 调
`cargo build` 构建 `rust_wrapper` 的静态库并把 `ClarabelSolver` 编进
`microi_mpc`；不需要 `cbindgen`（仓库自带生成好的头文件）。OSQP 仍是
默认后端，两者按 `MpcConfig::qp_backend`（Python `QpBackend`）逐实例选择，
`microi_mpc.has_clarabel()` 报告当前构建是否可用。

Clarabel 后端是**一次一解**：`l ≤ Ax ≤ u` 每次按有限上下界展开成非负锥行
（`PositionMpc` 的保留行与激活模式逐窗变化，锥的行集不能固定），
重新构造问题再求解，不使用 Clarabel 的 `update_*`，也没有热启动。
因此下面的计时对 Clarabel 偏保守，对 OSQP 偏有利。

实验口径与
[N=1 记录](n1_dual_arm_experiments.md)一致：交叉点对、16 ms 窗、Track、
安全间距 30 mm、激活 0.25 m；`tools/probe_dual_arm_horizon.py --backend`
逐窗记录解析样本、限幅、求解时间与收敛状态。同一 `build-clarabel`
里两个后端跑同一份场景代码；`ctest` 100% 通过。

### 闭环对照

`solve` 为 `ControlStepResult::solve_time_ms`；`iters` 为求解器迭代数；
`nonconv` 为未报告完全收敛的窗口数（OSQP 触到 200 次上限）。

| 场景 | 后端 | 到达 | 窗数 | 1 ms 最小 h | solve mean / p99 / max | iters mean | nonconv |
| --- | --- | --- | ---: | ---: | --- | ---: | ---: |
| N=1 默认（失败对照） | OSQP | 否 | 186 | +57.8 mm | 0.17 / 2.35 / 2.64 ms | 40.6 | 9 |
| N=1 默认（失败对照） | Clarabel | 否 | 186 | +57.9 mm | 0.36 / 0.82 / 1.00 ms | 13.7 | 0 |
| N=1 候选（gap 1 / dev 0.01） | OSQP | 是 | 907 | +24.2 mm | 0.16 / 1.27 / 1.94 ms | 28.6 | 10 |
| N=1 候选 | Clarabel | 是 | 877 | +29.0 mm | 0.36 / 0.78 / 1.14 ms | 14.9 | 0 |
| N=16 | OSQP | 是 | 266 | +15.3 mm | 2.18 / 7.03 / 7.11 ms | 52.3 | 30 |
| N=16 | Clarabel | 是 | 266 | +15.2 mm | 8.14 / 12.23 / 14.85 ms | 14.1 | 0 |
| 反向返回 | OSQP | 是 | 451 | +0.7 mm | 0.21 / 0.89 / 3.66 ms | 29.0 | 2 |
| 反向返回 | Clarabel | 是 | 456 | +0.7 mm | 0.43 / 1.19 / 1.80 ms | 13.8 | 0 |
| 小 P2P | OSQP | 是 | 76 | +287.1 mm | 0.07 / 0.12 / 0.13 ms | 25.0 | 0 |
| 小 P2P | Clarabel | 是 | 76 | +287.1 mm | 0.32 / 0.48 / 0.50 ms | 11.0 | 0 |
| 两实例 6D（失败对照） | OSQP | 否 | 62×2 | −79.2 mm | 0.11 / 0.42 / 0.46 ms | 64.3 | 10 |
| 两实例 6D（失败对照） | Clarabel | 否 | 63×2 | −78.3 mm | 0.28 / 0.55 / 0.62 ms | 13.7 | 0 |
| SGR（停稳对照） | OSQP | 否 | 1250 | +388.3 mm | 0.05 / 0.08 / 0.13 ms | 25.0 | 0 |
| SGR（停稳对照） | Clarabel | 否 | 1250 | +388.3 mm | 0.21 / 0.25 / 0.32 ms | 11.0 | 0 |

对 N=1 候选与 N=16 还跑了逐 1 ms 采样的 MORA 复核（`--dense`），
Clarabel 的最小 h 分别为 +29.0 mm / +15.2 mm，无未知查询，和 OSQP
同量级；6D 穿透与关 CBF 穿透两个失败对照在两个后端上都一样，
说明那两处不是求解器造成的。

### 同一位形的单窗对照

在交叉中途位形（两臂间距近、9 条 CBF 行激活、零初速、直接给交叉目标）
只解第一窗，这是屏障最紧的极端 QP，不是正常飞行窗口；两个后端都从
同一初始状态出发：

| 后端 | 迭代 | solve | slack | 与对方的 |Δjerk|∞ |
| --- | ---: | ---: | ---: | --- |
| OSQP，200 次上限（产品默认） | 200（截断） | 7.81 ms | 38.54 mm | 32.9 rad/s³（\|jerk\|∞ = 74.2） |
| OSQP，2000 次上限 | 1075 | 31.90 ms | 45.894 mm | 0.53 rad/s³（\|jerk\|∞ = 80） |
| Clarabel | 14 | 9.60 ms | 45.899 mm | 同上 |

OSQP 在默认上限下停在一个远离最优的点（slack 差 7.4 mm），Clarabel
14 次迭代到最优；把 OSQP 上限放到 1075 次后两者终点一致到 0.53 rad/s³
（约 0.7%）。闭环里 OSQP 未收敛窗口占 1–12%，没有出现失稳，但说明
「上限截断的随机性」真实存在，Clarabel 把它消掉了。

### 容差扫描

`--solver-eps` 同时写两个后端的 `solver_eps_abs/rel`（Clarabel 映射到
`tol_gap_abs/rel` 与 `tol_feas`）。N=1 候选上：Clarabel 1e-4 / 1e-6 / 1e-8
的 iters mean 14.9 / 15.9 / 17.0，solve 0.36 / 0.35 / 0.40 ms，轨迹与
最小 h 基本不变；OSQP 在 N=16 上从 1e-4 提到 1e-6 时 iters 52.3 → 100.8、
未收敛 30 → 39 窗、solve 2.18 → 3.94 ms。收敛精度对 IPM 是廉价旋钮，
对 200 次上限的 ADMM 则会直接改变截断点的质量。

### 结论

1. **两个后端在闭环里的决策基本一致**：N=16 最小 h 差 0.1 mm，
   反向/小 P2P 完全一致；差异来自 OSQP 截断窗口进入闭环后的分叉。
2. **Clarabel 消掉了迭代截断**：所有对照里每个窗口都报告收敛，hard
   窗口 14–17 次迭代；OSQP 默认配方有 2–39 个截断窗口。
3. **速度是 OSQP 的优势**：大 QP（12D、N=16）mean 2.18 vs 8.14 ms，
   小 N=1 QP mean 0.16 vs 0.36 ms，靠热启动和稀疏复用；Clarabel 每次
   冷启动，但小 QP 的 p99 更低（0.78 vs 1.27 ms），尾部更稳。
4. **当前不换**：OSQP 在 16 ms 预算内的常规窗口更快，且安全逻辑
   （限幅、CBF、备刹）与后端无关；Clarabel 值得留作「截断窗口、
   hard 窗口、离线核算」的对照与备用后端。要换，前提是先把
   one-shot 改成分块 `update_*`（固定锥结构）或接受 N=16 的 ~8 ms mean。

复现：

```bash
cmake -S . -B build-clarabel -DCMAKE_BUILD_TYPE=Release \
  -DMICROI_MPC_BUILD_PYTHON_MODULE=ON \
  -DMICROI_MPC_BUILD_CLARABEL=ON \
  -DMICROI_MPC_CLARABEL_DIR=/path/to/Clarabel.cpp
cmake --build build-clarabel -j$(nproc)
PYTHONPATH=build-clarabel python3 tools/probe_dual_arm_horizon.py \
  --horizon 16 --backend clarabel --output /tmp/clarabel_n16.json
PYTHONPATH=build-clarabel python3 tools/probe_dual_arm_horizon.py \
  --gap 1 --deviation .01 --backend clarabel --dense --output /tmp/clarabel_n1.json
```

对照 OSQP 把 `--backend clarabel` 换成 `--backend osqp`（同一构建即可，
两个后端都在 `build-clarabel` 里）。本轮原始 JSON 在
`/tmp/opencode/backend_study/`，不作为永久资产。

## Clarabel 热启动与变慢的结构原因（2026-09-17）

**本库用的是 Clarabel 的 QP 特例（锥形式）**：二次目标 + `NonnegativeConeT`
把 `l ≤ Ax ≤ u` 写成 `Ax + s = b, s ≥ 0`；没有使用 SOC/指数/PSD 等一般锥。
等价于一个 QP，只是走了它的锥规划接口。

**结论：Clarabel 不支持热启动。** 源码依据（本地 `Clarabel.rs` v0.11.1）：

- `src/solver/core/solver.rs` 的 `solve()` 每次开头都走 `default_start()`，
  初始点由一次 KKT 求解（对称锥）或单位初始化给出，没有任何接收外部
  原对偶迭代的入口；
- C++ 包装的 `DefaultSettings` 里没有 `warm_start` 之类的设置项；
- `update_P/A/q/b` 只替换问题数据（`data_updating.rs`），下次求解仍是
  `default_start`，不复用上一次的迭代点。

这解释了与 OSQP 的计时差异，而且三项是叠加的：

1. **没有迭代复用。** 滚动的窗口 QP 数据逐窗只变一点，OSQP 从上一窗的
   解出发（热启动 + 稀疏因子复用），Clarabel 每窗从零开始。
2. **本库接入是一次一解。** `l ≤ Ax ≤ u` 每次按有限上下界展开成非负锥行：
   两侧盒子约束各拆成两行，`A` 的行数约翻倍；每窗还要重做 Eigen→CSC
   拷贝、KKT 符号/数值分解与初始点求解。N=16 的 12D QP 上，由容差扫描
   估计固定开销约 3 ms、每次 IPM 迭代约 0.37 ms。
3. **迭代本身的成本不同。** 实测 N=16：OSQP 52.3 次迭代 / 2.18 ms（每次
   ~0.04 ms，ADMM 迭代便宜且摊销了热启动）；Clarabel 14.1 次 / 8.14 ms
   （每次 ~0.58 ms，含摊销的固定开销，每次迭代要解一个 KKT 系统）。
   容差 1e-4 → 1e-8 只让 Clarabel 多约 2 次迭代，所以“精度高”不是变慢
   的主因。

要让 Clarabel 有竞争力，需要固定锥结构（未用行用零系数加正 `b` 挂起）、
用 `update_*` 只更新数据、避免每窗重建；即便如此也不会有 ADMM 那样的
迭代热启动。因此产品默认仍是 OSQP。

## SCP：每个碰撞结点都要重新线性化吗（2026-09-17）

当前实现每窗只在 q0 查一次几何，得到一对 `(h, g)`，所有受约束结点共用
`h_k ≈ h0 + g'(q_k − q0)`（`position_mpc.cpp` 8.x 节）。SCP 实验在第一次
求解后按解预测受约束结点 `q_s`，逐点查询 MORA、为该步重锚
`(h_s, g_s, q_s)` 后再解一次，最多 `CbfConfig::scp_iterations` 次；重锚
**不必每个结点都做**：`CbfConfig::scp_stride` 控制每隔几个受约束步重锚
一次，末结点始终包含（与 `constrained_step_stride` 的“末步必含”一致）。
两者默认都是 1 / 关闭。跨位形按 `link_index` + 自碰标志 + h 最接近原行
匹配同一接触；匹配不上或 stride 跳过的步保留 q0 锚；刹车裕度仍按当前
command 速度，只改变线性化点。

本轮只在 N=16（受约束结点 {1,5,9,13,16}，最长 256 ms）评估；N=1 单结点
不属于这套 stride 的适用场景，早前的探针也显示“预测结点 + 只重解一次”
在该任务上不安全（放宽停止线后曾穿透 24.7 mm），因此不做为配方。

### 结果（同一场景、dense 采样检查真实余量）

| 配置 | 重锚结点 | 真实最小 h | 预测 slack | 窗数 | compute_step 墙钟 mean / p99 |
| --- | ---: | ---: | ---: | ---: | --- |
| 单锚（默认） | 0 | +15.2 mm | 2.99 mm | 266 | 2.70 / 7.77 ms |
| SCP×2，stride 1 | 5 | +7.3 mm | 0.00 mm | 301 | 7.10 / 18.18 ms |
| SCP×2，stride 2 | 3 | +12.4 mm | 0.00 mm | 273 | 6.42 / 17.07 ms |
| SCP×2，stride 3 | 3 | +11.5 mm | 0.00 mm | 285 | 6.12 / 18.90 ms |
| **SCP×2，stride 5** | **2（首、末）** | **+12.3 mm** | **0.00 mm** | **273** | **5.82 / 16.02 ms** |

- 只要重锚（哪怕只重锚首末两点），预测 slack 就从 3.0 mm 归零，说明
  单锚在长结点上确实偏保守；真实最小余量从 15.2 mm 收紧到 11.5–12.4 mm
  （stride ≥ 2）或 7.3 mm（全结点），全程为正、无穿透。
- **成本与结点数不成正比**：stride 5（2 个结点）和 stride 1（5 个结点）的
  墙钟都在 6–7 ms 量级，因为多出来的开销主要是“两趟求解 + 重锚后闭环
  更长时间处于屏障激活区”，不是单纯查询次数。末结点是漂移最大、最值
  得重锚的一个。
- **结论**：不要每步都重锚。stride 取 5（只重锚首末）就能拿到主要收益；
  若愿意付全结点的查询，再考虑 stride 1。当前 SCP 仍是默认关闭的实验
  开关，上产品前还需要：迭代到锚点自洽或加信赖域、重锚后逐点复核真实
  余量、并重新标定 slack 停止线。

复现：

```bash
# 单锚基线 / 逐结点 / 隔几步（N=16，末步必含）
PYTHONPATH=build-clarabel python3 tools/probe_dual_arm_horizon.py \
  --horizon 16 --scp 1 --dense --output /tmp/scp_base.json
PYTHONPATH=build-clarabel python3 tools/probe_dual_arm_horizon.py \
  --horizon 16 --scp 2 --scp-stride 5 --dense --output /tmp/scp_s5.json
```

本轮原始 JSON 在 `/tmp/opencode/scp_stride/`，不作为永久资产。

## 当前零空间实验

以下两组是 0.2.0 的零空间机制结论。其他章节按设计问题编号，其中包含旧配方数据；每组数据都必须连同窗长、权重和求解器配置一起阅读。当前默认配方见第 16 节。

### 1. 正面阻挡：次级代价不能替代换边

`microi_mpc_nullspace_escape_experiment` 在固定 park→load 场景比较两种模式：基线 SGR+CBF，以及启用 `NullspaceCostConfig` 的次级切向代价。SGR 设定点保持不变，次级项只影响 QP 代价。

该关节直线路径穿入机器框架约 37 mm。测试采用 16 ms × 16、5 mm 气隙，不提供 RRT 路点，并在 `max_slack > 1 mm` 时立即停止。偏好方向统一取 C12A 关节盒中心。

同一场景还测试过设定点偏置机制。$\kappa\ge0.5$ 时，设定点逐窗跳变 82–88 mrad，跨窗口 jerk 放大约 7 倍，因此该机制已经删除，见 [sgr_nullspace_escape.md](sgr_nullspace_escape.md) §6.1。

次级代价公式如下。其中 $G$ 是本窗口强制屏障行的梯度矩阵，$P_G=I-G^\dagger G$，$d_{\perp,k}=k d_\perp$，$d_\perp$ 受 `tangent_step_rad` 限制。

$$
J=J_{SGR}+\frac\beta2\sum_k\|P_G(q_k-q_0)-d_{\perp,k}\|^2.
$$

| 模式 | 结果 | 停止窗 | 进度 | 最小 $h$ | 最大 slack | 跨窗 jerk | 设定点跳变 | 求解时间，均值 / 峰值 |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| baseline | safety-stop | 103 | 33.755% | +14.460 mm | 1.020878 mm | 6.6 | 52.9 mrad | 0.88 / 3.50 ms |
| cost β=50 | safety-stop | 112 | 31.673% | +14.459 mm | 1.140759 mm | 7.3 | 52.9 mrad | 1.04 / 4.07 ms |
| cost β=500 | safety-stop | 150 | 19.436% | +14.845 mm | 1.039816 mm | 39.0 | 52.9 mrad | 1.10 / 3.96 ms |

读数：

1. **cost 结构上干净**：设定点跳变与 baseline 相同（52.9 mrad），β=50 时跨窗 jerk 与 baseline 同量级；β=500 时投影器摆动开始抖（39.0）。代价是 Hessian 稠密化——solve mean +18%、max 4.07 ms，仍在 16 ms 窗内但不再免费。
2. **cost 解决不了正面阻挡**：β=500 沿墙切向滑了 150 窗（min h 从 14.46 → 14.85 mm，确实远离了墙）但进度反而更差（19.4%）——**切向滑发生了，方向没人选**。

结论：**单个正面阻挡实验不能证明切向绕行"数学上无解"，只能证明快层机制不会自己选绕行方向**——有限障碍沿切向逐步绕过是可能的，缺的是方向选择与全局到达保证，那正是 RRT 换边的职责。默认保持关闭；到达能力由慢层提供。实验是确定性的，但求解器末位会使数值有小量浮动。

### 2. 有限障碍：次级代价是否有收益

上一组正面阻挡实验只能说明次级代价不会主动选择绕行方向。为判断它在有限障碍旁是否有收益，`microi_mpc_nullspace_finite_obstacle` 将 0.08 m 立方箱放在一条原本无阻挡的 start→goal 路径上。起点和终点净空大于 8 mm，直线路径在中段穿入箱体 5–17 mm；测试扫描 7 个偏好方向，并沿用 slack > 1 mm 的停止门限：

| 场景 | 模式 | 结果 | 步数 | 终点误差 | 最小净空 | 最大 slack |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| 无箱 | baseline | settled | 299 | 9.456 mrad | 16.4 mm | ~0 |
| 箱挡中段 | baseline | **settled** | 272 | 9.844 mrad | 10.5 mm | 0.058 mm |
| 箱挡中段 | cost β=50 × 7 方向 | settled | 271–273 | 9.09–9.73 mrad | 10.5 mm | 0.060 mm |
| 箱挡末段 | baseline | **settled** | 298 | 9.213 mrad | 13.0 mm | ~0 |
| 箱挡末段 | cost β=50 × 7 方向 | settled | 297–300 | 9.24–9.73 mrad | 13.0 mm | ~0 |

读数：

1. **有限障碍上被动机制就够了**：关节直线本就不是笛卡尔直线，SCM 的最小干预性质（只削法向、切向照走）让命令自然绕箱滑过——baseline 有箱与无箱同量级到达（272–299 步）。这是 sgr_nullspace_escape.md §1.1 被动零空间的实证：**旁边有缝时，快层本来就能过**。
2. **cost 无实测增益**：7 个方向来源全部与 baseline 同量级（差异在噪声内）。原因：有限障碍的绕行方向由跟踪代价自身提供，切向偏好没有独立信息可用。它的价值只剩结构（到达/屏障/偏好分开管理），不是性能。

综合以上两组实验：**在这台 6 轴 C12A 上，次级代价没有表现出可重复收益**。有限障碍已由被动切向运动处理，正面阻挡则需要慢层选择路线。该参数只保留为 7 轴冗余研究接口，默认关闭。

## 其他设计选择的实验依据

### 1. 将远目标直接填入整个预测窗口会过冲

把 $q_g$ 直接写进每个预测步的位置误差，等于只在长度 $H$ 内做点镇定。从最高速度刹停约需 $v_{\max}/a_{\max}\sim 0.3\,\mathrm{s}$，而柜上 $H=256\,\mathrm{ms}$ 不能覆盖完整制动过程。优化器因此倾向于使用较大加速度接近 $q_g$，滚动执行后产生过冲。

未截断时，空旷短程过冲可到几十 mrad；单元上会穿透并拉起近米级 slack。截到 jerk 可停集合之后，空旷短程过冲约 $0.1\,\mathrm{mrad}$。加大步长正则只能整体变慢，补不上缺失的时域。$v_{\max}/a_{\max}$ 对限幅的整体缩放不变。

结论：改问题形式（先投影再镇定），不是调权重。

---

### 2. 可停集必须含 jerk

把每轴当成带速度、加速度盒的双积分器，得到的是真实可停集的**外近似**。短时域上 jerk 往往更紧。C12A 轴 0、旧窗 $H=64\,\mathrm{ms}$：双积分器说 静止到静止 约 $6.1\,\mathrm{mrad}$，jerk 盒只允许约 $0.49\,\mathrm{mrad}$。设定点若放在乐观端，QP 停不住，只能拿位置项换终端代价，过冲回来。

现在 `restReachableInterval` 按 $v,a,j$ 三盒一起算。刹不住时两端收到时域内全力制动位移，不瞄准全程刹停点——瞄准刹停点会让 QP 为了够着它而滑行，速度掉不下来。

---

### 3. 填充必须是解析三次式

GBT 只认 1 ms 位置。QP 出的是窗常 jerk $w_0^*$。若用位置命中式末速 $3\Delta q/T$ 去填，窗末速度比「本窗平均 $\Delta q/T$」大三倍，下一窗又重新瞄准，闭环变成极限环。park→load 在 SPEED=0.4 时曾 30 s 不收敛。

改成解析三次式，并钳到 jerk 盒、末端加速度盒与可停不变量之后：SPEED 0.4 → 2.59 s（同条件 MIR 基线 2.64 s），0.8 → 1.50 s，1.0 → 1.41 s。窗末 $(q,v,a)$ 写回估计器必须用解析值，不要后向差分。

---

### 4. 着陆看剩余行程最长的轴

窗常 jerk 在目标附近会在 jerk 盒两端 bang-bang。终局交给一次 `mirPlanStates`，播完不再瞄准。

若等**所有轴**都进入可停集再切，会被已经锁住的短轴拖住；长轴此时已经在跟终端代价刹车，比 MIR 同步着陆慢。代码只看剩余行程最长的那一轴（lead）：它进集且 `can_stop` 就切。MIR 会把其余轴排到同一时长。规划失败则继续三次式，下一窗再试。

---

### 5. 反向速度时锁在当前 $q$

可停区间若整段落在远离目标一侧，`sat(q_g-q, lo, hi)` 会把设定点放到速度前方。窗口每一结点都瞄准它，QP 被要求继续朝那个方向加速，追赶目标一直在前方。锁 $q^\star=q$ 之后窗口变成刹车。`can_stop=false` 时同样锁在 $q$。

---

### 6. ADMM 容差必须落在 jerk 盒里

位置对 $w$ 的增益是 $T^3/6$。停止容差必须小于 $j_{\max}T^3$。旧默认 `eps_abs=1e-3` 在 4 ms 量级已经比盒粗（约 2.08 倍）。闭环最小间隙会随迭代上限在 $+9.9$ / $-19.0$ / $-150.5$ mm 之间跳。改为 `1e-6` 后同组落到 $+10.1$ / $+10.2$ / $+10.5$ mm；`direct_p2p_cbf` 间隙 $+7.4\to+10.1$ mm。

加大 `max_solver_iterations` 不是修复。看 `solver_primal_residual`，不要跨容差比较 `solver_converged` 计数。柜上示例关掉 polish（同线程一次额外分解；关它主要是避免 `printf`，不是抢核）。

CBF 行除掉 `barrier_length_scale_m`（默认 10 mm），否则容差写在米上可以停出毫米级违约。

---

### 7. 解完必须把 $\tilde w$ 钳回 $[-1,1]$

OSQP 返回的是 ADMM 的 $x$。关 polish 或触到迭代上限时可以略微出 jerk 盒，曾观察到 $|w/j_{max}|=1.07$。因此 decode 必须先把 jerk 块钳回 $[-1,1]$，再用该决策量解析填充 1 ms frame；发送校验直接检查 frame 携带的 q/v/a/j。钳的是 jerk 块，松弛变量不动。

---

### 8. OSQP `scaling=0`

带预留零行（未激活的屏障槽把 $\xi$ 上界钉在 0）时，Ruiz 等比缩放会病态。`solver_scaling=0`。未收敛当安全事件。

---

### 9. 屏障松弛必须是二次加线性

同一个 $\xi\ge 0$：$w_\xi\xi^2+w_{\xi,1}\xi$，当前默认 $10^6$ / $10^3$。

仅有二次项时，$\xi=0$ 处梯度为零，ADMM 会残留一丝正松弛。线性项是精确罚：0 处沿正方向的次梯度下界为 $w_{\xi,1}>0$。可行时 $\xi=0$；冲突时二次项管大穿透。

相对当前 $w_t=100$：$1\,\mu\mathrm{m}$ 的 $\xi$ 使 $J_\xi\approx 10^{-3}$；$1\,\mathrm{mm}$ 使 $J_\xi\approx 2$，约等于单轴 $0.14\,\mathrm{rad}$ 跟踪误差的代价。松弛仍然是最后手段，不会为了少量跟踪收益主动购买屏障违约。

`max_slack` > 1 mm 或几何余量 $h<0$：上报，换目标或停止。

---

### 10. 直连 P2P：CBF 保持安全余量，但不规划绕行

在 4 个真实点位、12 组测试和 $d_{\mathrm{safe}}=5$ mm 的条件下，全程无穿透。未加 CBF 的参考最深穿透 36.8 mm；启用 CBF 后最小余量约为 +10 mm。这说明 CBF 能阻止继续接近障碍，但不代表它会规划绕行。直线路径深度穿透时，正确行为是停在障碍前。

---

### 11. 线上 1 ms 不再查净空

安全承诺在 QP 结点。曾对 32 点逐点 `barrierAt`，把 `gate` 打到 14–35 ms，抽空点缓存后 ACK 超时。`cbf_check_stride` 默认 0。两清结点之间的间隙下探记入 `min_barrier_h`，默认不是故障（`stop_on_sample_penetration` 关）。差分限幅校验仍在。

当前单元（56 个静态凸块 + 4 个法兰工具）完整 `queryCbfRows`（距离 + 12 行点 Jacobian）约 0.7 ms / 位形。`DetectCollision` 会分配，热路径抖的是 malloc，不是算术。

---

### 12. 必须最近对，不能只取第一个命中结果

`compute_distance_early_exit = false`。early-exit 给的不是最近对，不能建 CBF。环境 $d_{\mathrm{safe}}$ 只扣一次（`CollisionQuery::Config`）；自碰撞永远 1 mm。不要在 `CbfConfig` 里再扣。

---

### 13. 巡航速度占用是可停要求，不是权重拖慢

柜上 $H=256\,\mathrm{ms}$、C12A 典型 $a/j=0.1\,\mathrm{s}$：可停上界把轴 0 收到约 $0.94\,\mathrm{rad/s}$（$v_{\max}=2$ 的 47%），轴 4 约 $1.56\,\mathrm{rad/s}$（$v_{\max}=3.14$ 的 50%）。再叠终端静止项和屏障，SPEED=1.0 的实测巡航常落在速度盒的 30–40%。

`regulate_realtime.py` 的 `SPEED` 同时缩 $v,a,j$。SPEED=0.1 与 1.0 相对**各自缩放盒**的占用几乎一样：速度约 38%、加速度约 80%、jerk 贴盒。这是 静止到静止 在 jerk 盒下的 bang-bang，预期如此。该组历史测量使用 $w_j=0$，柜上示例当时抬到 0.05；当前库默认已是 $w_j=1$，用于抑制非唯一解和窗间换向，见 §15–16。

如果 CSV 只保留 9 位小数，三阶差分会显著放大量化误差，得到虚假的大 jerk。这是日志精度问题，不表示实际命令超过约束。应直接检查解析 jerk $w$，或提高位置的输出精度。

---

### 14. 上柜窗是 16 ms，不是 1 ms QP

带屏障的 QP 不能对每个 1 ms 采样点单独求解。当前每包包含 16 个 1 ms 采样点，控制窗口为 16 ms，预测步数 $N=16$，即前瞻 256 ms。旧 32 ms 配方在深穿路径上产生 12–29 mm slack 和大量 jerk 换向；改为 16 ms 后，控制器更早更新设定点，slack 回到 1 mm 告警线以内。

把 $H$ 拉到 2 s：变量上千、求解数十至数百毫秒，窗后段线性化失真，长时域可能更穿。缺的是换边，不是把预测时域拉长。

---

### 15. 顺滑：容差、非唯一性与窗间 jerk（OSQP 1.0 复测）

症状「慢的不抖、快的不行」在本机上量化后，落在三个互相独立的问题上：ADMM 在迭代上限截断、jerk 解的非唯一性、以及窗间 jerk 不连续。全部在 `direct_p2p_cbf`（柜上窗设置，200 迭代，OSQP 1.0.5）上测量。

**（a）eps 1e-6 导致大量窗口达到迭代上限。** 不含 CBF 时有 1471/2138 个窗口达到上限，启用 CBF 后为 2007/2138。达到上限时，实际误差由最后一次 ADMM 迭代决定，不等于配置的终止容差。将 `eps_abs=eps_rel` 改为 3e-5 后，不含 CBF 的计数降至 42，启用 CBF 后降至约 1300，同时保持间隙 +10.4 mm、slack 0.007 mm。该结果属于旧 32 ms 配方；当前 16×16 默认见第 16 节。

**（b）重新启用 OSQP 均衡无效。** `scaling=10` 没有减少达到迭代上限的窗口，峰值求解时间反而从 4.5 ms 增至 11 ms。原因是 Ruiz 缩放因子在 `setup` 时按初始矩阵确定，而当时预留的 CBF 行全为零；后续逐窗写入的梯度无法参与缩放。因此保持 `scaling=0`。按梯度范数逐窗归一化 CBF 行虽然降低了数值 slack，却会放大绝对容差对应的物理违约，也没有改善收敛计数，因此不采用。

**（c）jerk 非唯一性是线抖动的主因。** `weight_jerk=0` 时位置跟踪误差只有 1e-4 rad，但相邻窗 jerk 以 ±50–100 rad/s³ 满幅翻转（>50 跳变 113 次/2138 窗，带 CBF 475 次），线上加速度 ±0.3–0.7 rad/s² 高频抖动。旧 32 ms 配方用 `weight_jerk=0.5` 清零这组大跳；当前 16×16 默认进一步改为 1.0，见 §16。

**结论与分工（旧 32 ms 基线）**：eps 3e-5 解决「截断随机性」；weight_jerk 0.5 解决「解不唯一导致的线抖动」；两者互不替代。当前默认由 §16 的完整 `RealtimeLoop` 扫参接替。

---

### 16. 16×16 默认配方扫参（2026-09）

`tools/probe_tune_16x16.cpp` 固定 C12A 当前场景、`SPEED=0.3`、16 ms 播放窗、$N=16$ 和 15 mm 气隙，运行完整 `RealtimeLoop`、16 个 1 ms 三次式采样以及段末状态写回。先要求 slack < 1 mm、能够到达目标且总计算时间小于 16 ms，再比较未收敛率与跨窗口 jerk。

| 配方 | slack | 未收敛 | jerk 大跳窗 / 符号翻转 | RMS $\Delta j/j_{max}$ | 求解时间，均值 / 峰值 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 旧脚本（wt=100, wv=wa=wj=0.5, soft=10 mm, delay=150 ms） | 0.367 mm | 53.8% | 6 / 9 | 0.065 | 5.46 / 11.71 ms |
| 新默认（wt=100, wj=1, wv=wa=0, soft=0, delay=50 ms, Q/L=1e6/1e3, eps=1e-4） | 0.425 mm | **4.1%** | **2 / 1** | **0.025** | **3.27 / 5.82–6.45 ms** |

新默认重复两次得到相同窗数、slack、未收敛率和 jerk 计数。`wj=2` 的 RMS 降到 0.020，但运行约慢 60%；`max_solver_iterations=400` 只把未收敛 4.1% 降到 2.9%，peak 升到 8.96 ms，均未选。soft-min 0/5 mm 在此场景结果接近，20/50 mm 会把保守偏差放大成 7.5/21.9 mm slack，故默认保持 0。

---

### 17. 历史单球基线：5 Hz 动态闭环与 MORA 点动（2026-09）

以下数字是当时冻结的单球配方，不是当前脚本默认值。`dynamic_obstacle_cbf.py` 当时使用 32 ms 控制窗、16 步预测、SPEED=0.05、15 mm 环境气隙。目标为 $q_2=0$、$q_3=0.79$ rad；动态球半径 70 mm，球心沿 $(1.31,y,0.503)$ m 往返。16 s 确定性运行应用 80 个动态帧，球成为最近对 13/500 窗，最小 $h=+6.88$ mm，最大 slack 0.74 mm；其他 pair 最小 $h=+16.17$ mm。当前脚本默认 4 球、20 Hz、150 mm 半径，其安全数字必须单独重测，不能沿用本节。

脚本记录 1 ms 实际命令并按 32 ms 抽样为 viewer 点，同时保存障碍帧。scene_viz 将障碍帧按机器人点的时间索引重采样为 MORA `PathVisualizationTrack`；用户通过 Left/Right 点动，MORA 在同一次索引切换中原子应用机器人关节和完整障碍快照。该 viewer 不提供自动播放或 Live 流；安全数值来自 MIM 闭环，不来自 OSG collision highlight。

---

### 18. 0.3.0 Track 验收测量（2026-09，离线合成墙与动态障碍）

跑法：`ctest --test-dir build -R microi_mpc_tests`（用例 `TrackMode*` / `TrackModeCbf*` / `MicroiMpcTrack*`）。MPC 级场景为 16 ms × 16、`weight_tracking=100`、当时 `weight_track_jerk=1`（库默认现为速度/加速度/jerk = 5 / 1 / 0.1）、slack 1e6/1e3、合成屏障行；runtime 级用仓库 C12A 场景加 `addDynamicBox`。

| 场景 | 测量 | 结论 |
| --- | --- | --- |
| 空旷直达 | MIR 参考进入 10 mrad 带宽 464 ms；Track 收敛（$\|q-g\|<10$ mrad 且 $\|v\|<20$ mrad/s）672 ms，比值 **1.45×** | §9.6 的“到达时间差 < 5%”**未达到**：Track 有 QP 稳态滞后，回归测试守 1.6×，不把 1.45× 当通过 |
| 擦边（对角墙 $q_0+q_1\le0.5$，目标恰在墙上） | 终点 $[0.287,0.197]$（目标 $[0.3,0.2]$），最小 $h=+18.3$ mm，命令-名义最大偏离 46.8 mrad（预算 50 mrad），预测行最大松弛 14.7 mm | 无穿透、偏离在预算内；slack 是 QP 对预测行的松弛，不等于几何穿透（实测 $h$ 始终为正） |
| 完全阻挡（墙 $h_0=10$ mm，参考仍去 0.4 rad） | 终点 10.2 mm，最小 $h=-0.35$ mm，max slack 0.66 mm < 1 mm 停止线，驻留偏离 0.39 rad | 屏障与 1 mm 工程线成立；0.39 rad 驻留偏离就是 runtime 触发 `Fallback` 的信号 |
| 动态障碍移开（runtime + 位姿邮箱） | 门挡在腕部路径上 → `Fallback`；门移开 10 m 后从 command 状态提交新窗 → 重入 `Track`，10 mrad 内收敛，`rejoin_rejections=0`，应用 2 帧 | §9.6「动态障碍移开」链路闭环 |

局限：擦边与完全阻挡是单墙合成场景；真实单元里的多接触、擦边换边仍按 roadmap §9.7 留给后续规划层。到达时间若要压到 5%，需要调 Track 权重或名义速度，不在本轮改动范围。

---

### 19. 小球跟踪三种 MIR 慢线程参考对比（2026-09，`ball_track_demo.py --compare`）

跑法：`python3 example/python/ball_track_demo.py --compare`。现在是双臂各追一个球：两套 6 轴 Track + `MirRealtimeSource`，每窗刷新对臂位姿。16 ms 窗、`weight_tracking=100`、CBF 气隙 30 mm；`ruckig` = `reactiveness=0`（MIR direct Ruckig 行为）、`fast` / `optimize` = `RealtimeTrackingMode::{Fast,Optimized}`、`reactiveness=1.0`、`look_ahead_cycles=6`。两条 10 s 关节空间小球（0.11–0.17 Hz，相位错开，前馈 0.2 s）。下表仍是改双臂追球之前、左臂单追 + 右臂停在挡路位姿的数字（`--free-other-arm` 为当时把挡路臂挪开），双臂同时跟踪的数字待重测。

| 模式 | 追上 [s] | 稳态 TCP 均值 [mm] | 全程 TCP 均值 [mm] | p99 求解 [ms] | max slack [mm] |
| --- | ---: | ---: | ---: | ---: | ---: |
| ruckig（reactiveness=0），挡路 | 1.60 | 4.05 | 12.60 | 3.77 | 2.34 |
| fast，挡路 | 0.46 | 15.10 | 19.44 | 2.98 | 2.65 |
| optimize，挡路 | 0.46 | 15.10 | 19.44 | 3.53 | 2.65 |
| ruckig，`--free-other-arm` | 0.90 | 1.39 | 7.53 | 2.40 | 0.00 |
| fast，`--free-other-arm` | 0.46 | 12.45 | 16.91 | 2.61 | 0.00 |
| optimize，`--free-other-arm` | 0.46 | 12.45 | 16.91 | 2.56 | 0.00 |

- **直连 Ruckig 的稳态跟随最紧，但抗挡路最差。** 无预测时稳态 TCP 1.39 mm；挡路后 4.05 mm、追上从 0.90 s 变 1.60 s。Fast/Optimized 有 6 窗预测，追上恒定 0.46 s，挡路只把稳态误差从 12.45 抬到 15.10 mm。
- **Fast 与 Optimized 在这条平滑小球上逐点同轨迹**（指标四位一致；Optimized 多做候选搜索，p99 略高）。用 0.3–0.5 Hz、幅值更大的合成目标做单测时两者才分开（200 周期内最大位置差 0.115 mm，180/200 周期不同），所以在本 demo 上看不到区别是信号不够激烈，不是开关没生效。
- 三种模式均无 `Fallback`；挡路只表现为 slack 与跟踪误差上升（`--free-other-arm` 时 slack 为 0）。要更硬的阻挡效果，当时是调大 `OTHER_ARM_Q` 的侵入量（例如 j1 到 -50° 会让 QP 持续买 43 mm slack）。现行 demo 已改成双臂同时跟踪，对臂是运动中的另一条臂而不是固定挡块。
