# 名义轨迹 + 窗口 QP 安全滤波（B 方案）

本文展开「MIR / Ruckig 在线名义轨迹 + MPC-CBF 窗口 QP 安全滤波」的工程方案，即 [survey.md](survey.md) §8.2 中期方向的具体化。0.3.0 已按本文落地（`ReferenceMode::kTrack`、`NominalSource`、`ReferenceValidator`、`StoppableBackup`），设计变更已同步 `AGENTS.md` 与 `product.md`；本文保留接口合同与验收口径，实现状态以 [roadmap.md](roadmap.md) §9 为准。CBF 公式、几何合同、发送门禁均不变，变的只有 QP 的参考和失败回退。

相关：预测安全滤波（Wabersich & Zeilinger, Automatica 2021）、scheduled PSF（Saccani 等, 2026）、RMPCC（Yoon 等, IROS 2025）、离散时间 CBF-MPC（Zeng 等, 2021）。

## 1. 动机

现状 SGR 的 QP 同时承担三件事：顺滑、速度、安全。由此产生的问题已在 [survey.md](survey.md) §8.1 实测：

- jerk 解非唯一、ADMM 截断随机性、active 对切换、解完钳位——快速时解贴盒，这些误差被放大成结构激励；
- rest-to-rest 的 bang-bang 本身不抖，抖的是换向时刻不精确，而精确换向只能由名义轨迹给；
- 巡航速度被可停要求压在速度盒的 30–40%（[regulate.md](regulate.md) §4.3）。

分层后职责变为：

| 职责 | 承担者 |
| --- | --- |
| 顺滑与速度 | 名义层（MIR / Ruckig 在线，精确时间参数化） |
| 安全与限幅 | 滤波层（MPC-CBF 窗口 QP，CBF 公式不动；Regulate 下即 SCM） |
| 失败回退 | SGR（可停设定点 / 刹停），并向规划层上报 |

空旷时命令接近名义；障碍附近 QP 产生有界偏离；被挡时切回 SGR 停住，等慢层新名义。全局换边仍属规划层。

## 2. 架构与模式

```text
上层目标 / RRT via / 示教路径
        │
        ▼
名义层：MIR 在线（从已发 command 状态重算）
  输入：(q,v,a)、目标 / 路点、限幅
  输出：q_r(t), v_r(t), a_r(t), j_r(t)（按控制窗采样）
        │
        ▼
滤波层：MPC-CBF 窗口 QP（16×16）
  参考 = 名义状态序列（带前馈 v/a）
  约束 = 四盒 + CBF 预测行 + 衰减行 + 松弛
  终端 = 回退可停集（工程 rollout 版）
        │
        ▼
发送层：1 ms 三次式填充 + 解析 q/v/a/j 门禁 + 末端状态写回（不变）
```

模式机（`computeStep()` 内部状态，只在诊断里暴露）：

| 模式 | 进入条件 | 行为 |
| --- | --- | --- |
| `Nominal` | 屏障未激活，解与名义偏差小于预算 | 跟踪名义；名义源每窗更新 |
| `Deviating` | 屏障激活、QP 可行、偏差小于预算 | 有界偏离名义；继续更新名义源 |
| `Fallback` | slack > `kBarrierHoldM`、不可行、未收敛、名义失败 / stale | 切 SGR 刹停，上报 `blocked` / `stalled`，等新名义 |
| `Landed` | 名义末端进入可停集 | 播完名义着陆（或 MIR 落地轨迹），一次即止 |

侧别一旦偏离，一段时间内不许翻转；翻转是规划层决策（[regulate.md](regulate.md) §11.1）。

## 3. 数学形式

决策量与植物同现状：未来 $N$ 窗常 jerk $\mathbf{w}=[w_0^\top,\ldots,w_{N-1}^\top]^\top$，结点状态 $q_k,v_k,a_k$ 由当前**已发 command** $(q_0,v_0,a_0)$ 递推（[regulate.md](regulate.md) §6）。

目标函数把静态参考 $q^\star$ 换成名义状态序列 $\{(q_{r,k},v_{r,k},a_{r,k},j_{r,k})\}$：

$$
\begin{aligned}
J=&\sum_{k=1}^{N} w_t\lVert q_k-q_{r,k}\rVert_2^2
+\sum_{k=1}^{N} w_v\lVert (v_k-v_{r,k})T\rVert_2^2
+\sum_{k=1}^{N} w_a\lVert (a_k-a_{r,k})T\rVert_2^2\\
&+\sum_{k=0}^{N-1} w_j\lVert (w_k-j_{r,k})T\rVert_2^2
+w_{tv}\lVert v_N-v_{r,N}\rVert_2^2
+w_{ta}\lVert (a_N-a_{r,N})T\rVert_2^2
+\sum_b\bigl(w_\xi\xi_b^2+w_{\xi,1}\xi_b\bigr).
\end{aligned}
$$

三条约定：

1. **参考必须是状态序列，带前馈 $v_r,a_r$。** 只把 $q_{r,k}$ 写进位置项会退化成滞后跟踪：QP 看到的不是"这窗该在哪、以多快经过"，而是"追一个移动的点"。
2. **jerk 项写成偏差 $(w_k-j_{r,k})$。** 现状 $w_j\lVert w_k\rVert^2$ 会把名义的 bang-bang 抹平；名义模式想要的是"贴着名义、只抑制非唯一性"，不是额外平滑。
3. **走不走时间轴由名义定，不改变安全论证。** 屏障行仍写在 $q_0$ 的线性化上，与名义无关。

约束与现状完全相同：逐轴逐结点四盒 + CBF 预测安全行 + 衰减行 + 每对接触一个松弛（[regulate.md](regulate.md) §8–9）。

**终端条件**是相对现状的新增项。现状只有软终端惩罚 $(v_N,a_N)\to0$；B 方案需要显式检查，才能把"窗末可停"从工程兜底升级为可行性论证：

$$
q_N \in \mathrm{restReachableInterval}(v_N,a_N)\ \cap\ \mathcal{S}_{\mathrm{safe}},
\qquad (v_N,a_N)\to 0\ \text{或}\ (v_{r,N},a_{r,N}).
$$

- 工程版：每个窗末做一次确定性 jerk-limited brake rollout，检查全程盒与真实净空；不通过就不发送本窗（或直接进 `Fallback`）。
- 形式版（后续）：证明回退集不变性，才可声称 PSF 同级递归可行；在此之前文档只能写"工程近似"。

**为什么 §3 的过冲论证不适用于名义模式。** [regulate.md](regulate.md) §3 的失效针对静态目标：时域 $H=256\,\mathrm{ms}$ 远小于从最高速刹停的 $v_{\max}/a_{\max}\sim0.3\,\mathrm{s}$，优化器为减小位置误差会过冲。名义模式带前馈 $(v_{r,k},a_{r,k})$，短时域只需跟踪局部片段，减速过程由名义承担；可行性由 MIR 的盒与 jerk 连续保证。

**与 SGR 的关系。** SGR 是 $q_{r,k}\equiv q^\star$（静态参考）+ 终端静止的特例。因此代码改动集中在参考构造与目标函数，CBF 行、制动裕度、松弛、求解器装配全部复用。

## 4. MIR 接口合同

名义层必须提供：

1. **状态接续**：从任意 $(q,v,a)$ 重生成。滤波偏离后用**已发 command 状态**作输入，不用名义状态，避免两个状态互相追逐。
2. **窗对齐采样**：按控制窗（16 ms）取 $(q_r,v_r,a_r,j_r)$；MIR 的 `SamplingMode::Continuous` 已给原生 v/a/j，不要后向差分。
3. **在线更新目标 / 路点**，拼接不引入新的 q/v/a 跳变。
4. **刹停原语**：从任意 $(q,v,a)$ 生成 jerk-limited rest-to-rest，作为 backup 生成器和工程终端检查的实现基础。
5. （中期）**路径参数化**：输出 $q_r(s)$ 与单调进度 $s(t)$，允许上层调速而不被固定时间轴牵引（RMPCC）；这也是 scheduled PSF 的"进度调度"入口。

MIR 不做：CBF、碰撞查询、同伦选择、路点修改。障碍与安全永远是滤波层的事。

接口草图（命名按项目惯例，落地时细化）：

```cpp
struct NominalSample
{
    JointPosition q{};
    JointPosition v{};
    JointPosition a{};
    JointPosition j{};
};

class NominalSource
{
   public:
    virtual ~NominalSource() = default;

    virtual void reset(const JointPosition &q, const JointPosition &v,
                       const JointPosition &a) = 0;
    virtual bool setGoal(const JointPosition &q_goal) = 0;
    virtual bool setViaChain(std::span<const JointPosition> vias) = 0;

    virtual bool sampleWindow(double t0, double dt, int n,
                              std::vector<NominalSample> &out) = 0;

    virtual bool brakeToRest(const JointPosition &q, const JointPosition &v,
                             const JointPosition &a, double max_time,
                             std::vector<NominalSample> &out) = 0;
};
```

MIR 在线单次规划约微秒级，可以放快线程同步调用（从窗首状态生成），也可以放慢线程 + latest-only 邮箱；后者必须配 age/stale 语义（复用 0.1.0 动态帧的做法），慢层路径延后到 P2。

## 5. 切换与回退逻辑

| 条件 | 动作 |
| --- | --- |
| 屏障未激活且偏差 < 预算 | `Nominal`，正常跟踪 |
| 屏障激活、求解可行、偏差 < 预算 | `Deviating`，有界偏离 |
| slack > `kBarrierHoldM` / `max_slack` / 未收敛 / 名义失败 | `Fallback`：SGR 刹停，上报并停止跟踪名义 |
| 名义末端进入可停集 | `Landed`，播完着陆，一次即止 |
| 新名义到达 | 通过首窗终端检查且非 stale 才接受 |
| 偏离预算超限 | 判定该名义同伦不可执行 → 上报规划层重规划，不继续拉大偏离 |

**偏离预算是核心新参数**：定义名义与滤波命令的偏差上限（逐轴 rad 或任务空间 mm）。小于预算时滤波只是"绕一点、慢一点"；超过预算说明名义的绕行方向已经不可用，正确动作是停车 + 重规划，而不是让 QP 无限偏离。

## 6. 安全论证与不变量

- 保证位置不变：**QP 结点**上的硬盒与 CBF 行；1 ms 填充的间隙下探仍是诊断（`min_barrier_h`），不是故障。
- 解析 q/v/a/j 门禁、发送前 `SafetyLimiter`、`max_slack > kBarrierHoldM` 停发：全部不变。
- 名义**不进入安全论证**：它只出现在目标函数里。屏障行、制动裕度、安全距离都不引用 nominal，这是"外置可验证盾"的边界（AEGIS / PSF 式）。
- 相对阶 3 仍由制动裕度处理（[regulate.md](regulate.md) §8.4），不引入 HOCBF。
- 终端检查（§3）是新增的工程级递归可行近似；形式化声明要等回退集不变性证明，暂不写进保证。
- 自适应余量（servo 误差分位、障碍速度、延迟）按 [survey.md](survey.md) §7.2.1 叠加，与名义模式正交。

## 7. 与现有代码的改动点

| 路径 | 改动 |
| --- | --- |
| `include/microi_mpc/mpc/mpc_config.h` | 新增偏差参考权重 $w_v,w_a,w_j$、偏离预算、终端检查开关 |
| `src/mpc/position_mpc.cpp` | 参考从静态 $q^\star$ 扩为逐结点状态序列；线性项与 $P$ 的相应项 |
| `src/runtime/microi_mpc.cpp` | `NominalSource` 生命周期、模式机、Fallback 切 SGR |
| `src/reference/` 或新 `src/nominal/` | `NominalSource` 接口 + MIR 在线包装 |
| `src/runtime/realtime_loop.cpp` | 着陆由名义承担；1 ms 填充、门禁、状态写回不动 |
| `reference()` 语义 | 返回当前窗实际参考：名义模式是 $q_{r,k}$，SGR 是设定点 |

Python 绑定只暴露配置与诊断（模式、偏离量、fallback 计数），不跑 RT 环（硬规则 4）。

## 8. 分期落地

**P0 离线验证（无热路径改动）**

1. 用 MIR 生成一组无障碍名义 CSV（空旷、擦边、深穿三组路径）。
2. 现有 QP 只改参考与目标函数，逐窗滤波，与纯 SGR 对照。
3. 验收：空旷到达时间接近 MIR 基线；擦边偏离有界且无穿透；深穿停在障碍前且 `stalled` 正确上报。
4. 指标：RMS $\Delta j/j_{\max}$、jerk 符号翻转、solve p99、最小真实净空、slack、到达时间（[survey.md](survey.md) §8.3 的对照口径）。

**P1 在线名义 + Fallback（已落地）**

1. `NominalSource` 同步跑在快线程，从窗首已发状态生成。
2. 模式机与 fallback 上报；偏离预算与终端检查生效。
3. 验收动态障碍：靠近 → 偏离；完全阻挡 → `Fallback` 停；移开 → 新名义恢复。

**P2 路径参数与规划线程（未落地）**

1. MIR 输出 $q_r(s)$ + 进度 $s(t)$，接受上层调速（RMPCC）。
2. 规划线程经 via 邮箱提交名义，停滞事件触发重规划（[threads.md](threads.md)）。
3. 侧别锁定与翻转抑制在规划层实现。

**回归门槛**：P1 合入前，SGR-only 模式的所有现有测试与上柜配方必须保持原行为；名义模式由独立配置开关启用。

## 9. 风险与边界

1. **同名但不同义的"名义"**：名义必须同伦安全；被挡只能停或重规划，滤波不会换边。
2. **状态互追**：名义源永远从已发 command 状态重算；禁止用名义状态或 servo 当 QP 起点（[product.md](product.md) §6、硬规则 5）。
3. **名义 stale**：动态障碍场景下名义可能瞬间失效；用 age 阈值降速/停，复用动态帧 stale 语义。
4. **规则冲突（已解决）**：`product.md` §7 与 `AGENTS.md` 已写明新边界——名义可重算、安全仍归 CBF、MIR 不读障碍、不参与避障。
5. **预算**：现状 16×16 带 CBF 的 QP 约 3.3 ms mean / 6.5 ms peak；名义生成通常远小于此。不要借机拉长时域、加 NLP 或把 γ 变成决策变量。
6. **不碰**：笛卡尔 tracking cost（名义在关节空间）、learned solver、ESDF / 点云几何、把安全做进生成器内部。

## 10. 验收标准

| 场景 | 通过条件 |
| --- | --- |
| 空旷直达 | 到达时间与 MIR 基线的差 < 5%；最小净空不受影响；无新抖动 |
| 擦边通过 | 屏障激活后命令有界偏离名义，无穿透，偏离在预算内 |
| 完全阻挡 | `Fallback` 刹停，上报 `blocked` / `stalled`；不生成隐式 via |
| 动态障碍移开 | 新名义通过终端检查后恢复；恢复过程无命令跳变 |
| 名义失效注入 | 名义失败 / stale 时当窗进 `Fallback`，无未过滤命令下发 |
| 数值回归 | solve p99 与 SGR 模式同量级；fallback 次数、偏离量、模式进入 TRACE |
| 上柜回归 | SGR-only 配方四步验收不变；名义模式独立开关 |

## 参考资料

- K. P. Wabersich, M. N. Zeilinger, "A predictive safety filter for learning-based control of constrained nonlinear dynamical systems," Automatica, 2021.
- D. Saccani, H. Shen, L. Furieri, G. Ferrari-Trecate, "Safety-Aware Performance Boosting for Constrained Nonlinear Systems," arXiv:2603.19361, 2026.
- J. Yoon, W.-J. Baek, J. Park, "Reactive Model Predictive Contouring Control for Robot Manipulators," IROS 2025, arXiv:2508.09502.
- J. Zeng, B. Zhang, K. Sreenath, "Safety-Critical Model Predictive Control with Discrete-Time Control Barrier Function," 2021, arXiv:2007.11718.
- [survey.md](survey.md) §7–§8、[regulate.md](regulate.md) §3 / §8 / §11、[product.md](product.md) §7。
