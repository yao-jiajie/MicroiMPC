# 参考轨迹 + 窗口二次规划（QP）安全滤波（B 方案）

本文展开「MIR（MicroiRuckig，轨迹生成库）/ Ruckig 在线参考轨迹 + MPC-CBF 窗口 QP 安全滤波」的工程方案（其中 MPC 是模型预测控制，CBF 是控制障碍函数，用来衡量离碰撞还有多少安全余量；QP 是二次规划），即 [survey.md](survey.md) §8.2 中期方向的具体化。0.3.0 已按本文实现（`ReferenceMode::kTrack`、`NominalSource`、`ReferenceValidator`、`StoppableBackup`），设计变更已同步 `AGENTS.md` 与 `product.md`；本文保留接口约定与验收口径，实现状态以 [roadmap.md](roadmap.md) §9 为准。CBF 公式、几何约定、发送校验均不变，变的只有 QP 的参考和失败回退。

相关：预测安全滤波（Wabersich & Zeilinger, Automatica 2021）、scheduled PSF（Saccani 等, 2026）、RMPCC（Yoon 等, IROS 2025）、离散时间 CBF-MPC（Zeng 等, 2021）。

## 1. 动机

现状 SGR（Stoppable-Goal Regulation，可停目标调节）的 QP 同时承担三件事：顺滑、速度、安全。由此产生的问题已在 [survey.md](survey.md) §8.1 实测：

- jerk 解非唯一、ADMM（交替方向乘子法，一种优化求解方法）截断随机性、活跃约束对切换、求解后把越界量限制回限幅范围——快速时求解结果贴着限幅边界，这些误差被放大成结构激励；
- 静止到静止 的 bang-bang 本身不抖，抖的是换向时刻不精确，而精确换向只能由参考轨迹给出；
- 巡航速度被可停车要求压在速度限幅的 30–40%（[regulate.md](regulate.md) §4.3）。

分层后职责变为：

| 职责 | 承担者 |
| --- | --- |
| 顺滑与速度 | 参考轨迹层（MIR / Ruckig 在线，精确时间参数化） |
| 安全与限幅 | 滤波层（MPC-CBF 窗口 QP，CBF 公式不动；Regulate 下即 SCM，也就是 SGR 与 CBF 的组合） |
| 失败回退 | SGR（可停目标调节，即可停车设定点 / 刹停），并向规划层上报 |

空旷时命令接近参考轨迹；障碍附近 QP 产生有界偏离；被挡时切回 SGR 停住，等慢速参考层（慢层）给出新参考轨迹。全局改变绕行方向仍属规划层。

## 2. 架构与模式

```text
上层目标 / RRT（快速扩展随机树，一种采样规划器）路点 / 示教路径
        │
        ▼
参考轨迹层：MIR 在线（从已发送的 command 状态重新计算）
  输入：(q,v,a)、目标 / 路点、限幅
  输出：q_r(t), v_r(t), a_r(t), j_r(t)（按控制窗采样）
        │
        ▼
滤波层：MPC-CBF 窗口 QP（16×16，即 16 个预测点 × 16 ms 窗长）
  参考 = 参考状态序列（带前馈 v/a）
  约束 = 盒约束（位置、速度、加速度、jerk 的限幅范围）+ CBF 预测安全约束行 + 衰减约束行 + 松弛量（slack，允许安全约束被临时突破的惩罚项，正常应为 0）
  终端 = 回退可停车集合（工程推演版）
        │
        ▼
发送层：1 ms 三次式填充 + 解析 q/v/a/j 校验 + 末端状态写回（不变）
```

模式状态机（`computeStep()` 内部状态，只在诊断里暴露）：

| 模式 | 进入条件 | 行为 |
| --- | --- | --- |
| `Nominal` | 安全约束未激活，解与参考轨迹偏差小于预算 | 跟踪参考轨迹；参考轨迹来源每窗更新 |
| `Deviating` | 安全约束激活、QP 可行、偏差小于预算 | 有界偏离参考轨迹；继续更新参考轨迹来源 |
| `Fallback` | 松弛量 > `kBarrierHoldM`、不可行、未收敛、参考轨迹失败 / 过期 | 切换到 SGR 刹停，上报 `blocked` / `stalled`，等新参考轨迹 |
| `Landed` | 参考轨迹末端进入可停车集合 | 执行完参考轨迹的收尾停稳（或 MIR 的停到终点轨迹），一次即止 |

绕行方向一旦偏离，一段时间内不许翻转；翻转是规划层决策（[regulate.md](regulate.md) §11.1）。

## 3. 数学形式

决策量与现有做法一致：未来 $N$ 窗每窗一个常值 jerk $\mathbf{w}=[w_0^\top,\ldots,w_{N-1}^\top]^\top$，预测点（QP 时域上的离散时刻，每个预测点间隔一个控制窗）状态 $q_k,v_k,a_k$ 由当前**已发送的 command** $(q_0,v_0,a_0)$ 递推（[regulate.md](regulate.md) §6）。

目标函数把静态参考 $q^\star$ 换成参考状态序列 $\{(q_{r,k},v_{r,k},a_{r,k},j_{r,k})\}$：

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
2. **jerk 项写成偏差 $(w_k-j_{r,k})$。** 现状 $w_j\lVert w_k\rVert^2$ 会把参考轨迹的 bang-bang 抹平；参考轨迹模式想要的是"贴着参考轨迹、只抑制非唯一性"，不是额外平滑。
3. **走不走时间轴由参考轨迹定，不改变安全论证。** 安全约束行仍写在 $q_0$ 的线性化上，与参考轨迹无关。

约束与现状完全相同：逐轴逐预测点的盒约束（位置、速度、加速度、jerk 的限幅范围）+ CBF 预测安全约束行 + 衰减约束行 + 每对接触一个松弛量（[regulate.md](regulate.md) §8–9）。

**终端条件**是相对现状的新增项。现状只有软终端惩罚 $(v_N,a_N)\to0$；B 方案需要显式检查，才能把"窗末可停"从工程保底升级为可行性论证：

$$
q_N \in \mathrm{restReachableInterval}(v_N,a_N)\ \cap\ \mathcal{S}_{\mathrm{safe}},
\qquad (v_N,a_N)\to 0\ \text{或}\ (v_{r,N},a_{r,N}).
$$

- 工程版：每个窗末做一次确定性的 jerk 受限刹停推演，检查全程盒约束与真实净空；不通过就不发送本窗（或直接进 `Fallback`）。
- 形式版（后续）：证明回退集不变性，才可声称 PSF 同级递归可行；在此之前文档只能写"工程近似"。

**为什么 §3 的过冲论证不适用于参考轨迹模式。** [regulate.md](regulate.md) §3 的失效针对静态目标：时域 $H=256\,\mathrm{ms}$ 远小于从最高速刹停的 $v_{\max}/a_{\max}\sim0.3\,\mathrm{s}$，优化器为减小位置误差会过冲。参考轨迹模式带前馈 $(v_{r,k},a_{r,k})$，短时域只需跟踪局部片段，减速过程由参考轨迹承担；可行性由 MIR 的限幅范围与 jerk 连续性保证。

**与 SGR 的关系。** SGR 是 $q_{r,k}\equiv q^\star$（静态参考）+ 终端静止的特例。因此代码改动集中在参考构造与目标函数，CBF 约束行、制动裕度、松弛量、求解器装配全部复用。

## 4. MIR 接口约定

参考轨迹层必须提供：

1. **状态接续**：从任意 $(q,v,a)$ 重新生成。滤波偏离后用**已发送的 command 状态**作输入，不用参考轨迹状态，避免两个状态互相追逐。
2. **窗对齐采样**：按控制窗（16 ms）取 $(q_r,v_r,a_r,j_r)$；MIR 的 `SamplingMode::Continuous` 已给原生 v/a/j，不要后向差分。
3. **在线更新目标 / 路点**，拼接不引入新的 q/v/a 跳变。
4. **刹停原语**：从任意 $(q,v,a)$ 生成 jerk 受限的静止到静止轨迹，作为回退生成器和工程终端检查的实现基础。
5. （中期）**路径参数化**：输出 $q_r(s)$ 与单调进度 $s(t)$，允许上层调速而不被固定时间轴牵引（RMPCC）；这也是 scheduled PSF 的"进度调度"入口。

MIR 不做：CBF、碰撞查询、绕行路线类别选择（从障碍哪一侧绕过去这种离散选择）、路点修改。障碍与安全永远是滤波层的事。

接口草图（命名按项目惯例，实现时细化）：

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

MIR 在线单次规划约微秒级，可以放实时线程（快层）同步调用（从窗首状态生成），也可以放慢线程 + 只保留最新一帧的参考窗口缓存（单生产者、单消费者）；后者必须配参考年龄 / 过期语义（复用 0.1.0 动态帧的做法），慢速参考层的路径延后到 P2。

## 5. 切换与回退逻辑

| 条件 | 动作 |
| --- | --- |
| 安全约束未激活且偏差 < 预算 | `Nominal`，正常跟踪 |
| 安全约束激活、求解可行、偏差 < 预算 | `Deviating`，有界偏离 |
| 松弛量 > `kBarrierHoldM` / `max_slack` / 未收敛 / 参考轨迹失败 | `Fallback`：SGR 刹停，上报并停止跟踪参考轨迹 |
| 参考轨迹末端进入可停车集合 | `Landed`，执行完收尾停稳，一次即止 |
| 新参考轨迹到达 | 通过首窗终端检查且非过期才接受 |
| 偏离预算超限 | 判定该参考轨迹的绕行路线类别不可执行 → 上报规划层重规划，不继续增大偏离 |

**偏离预算是核心新参数**：定义参考轨迹与滤波命令的偏差上限（逐轴 rad 或任务空间 mm）。小于预算时滤波只是"绕一点、慢一点"；超过预算说明参考轨迹的绕行方向已经不可用，正确动作是停车 + 重规划，而不是让 QP 无限偏离。

## 6. 安全论证与不变量

- 保证位置不变：**QP 预测点**上的硬盒约束与 CBF 约束行；1 ms 填充的间隙下探仍是诊断（`min_barrier_h`），不是故障。
- 解析 q/v/a/j 校验、发送前 `SafetyLimiter`、`max_slack > kBarrierHoldM` 停发：全部不变。
- 参考轨迹**不进入安全论证**：它只出现在目标函数里。安全约束行、制动裕度、安全距离都不引用参考轨迹，这是"外置可验证盾"的边界（AEGIS / PSF 式）。
- 相对阶 3 仍由制动裕度处理（[regulate.md](regulate.md) §8.4），不引入 HOCBF（高阶 CBF）。
- 终端检查（§3）是新增的工程级递归可行近似；形式化声明要等回退集不变性证明，暂不写进保证。
- 自适应余量（servo 误差分位、障碍速度、延迟）按 [survey.md](survey.md) §7.2.1 叠加，与参考轨迹模式正交。

## 7. 与现有代码的改动点

| 路径 | 改动 |
| --- | --- |
| `include/microi_mpc/mpc/mpc_config.h` | 新增偏差参考权重 $w_v,w_a,w_j$、偏离预算、终端检查开关 |
| `src/mpc/position_mpc.cpp` | 参考从静态 $q^\star$ 扩为逐预测点状态序列；线性项与 $P$ 的相应项 |
| `src/runtime/microi_mpc.cpp` | `NominalSource` 生命周期、模式状态机、Fallback 切换到 SGR |
| `src/reference/` 或新 `src/nominal/` | `NominalSource` 接口 + MIR 在线包装 |
| `src/runtime/realtime_loop.cpp` | 收尾停稳由参考轨迹承担；1 ms 填充、校验、状态写回不动 |
| `reference()` 语义 | 返回当前窗实际参考：参考轨迹模式是 $q_{r,k}$，SGR 是设定点 |

Python 绑定只暴露配置与诊断（模式、偏离量、fallback 计数），不跑实时控制环（RT 环；硬规则 4）。

## 8. 分阶段实现

**P0 离线验证（无实时路径改动）**

1. 用 MIR 生成一组无障碍参考轨迹 CSV（空旷、擦边、深穿三组路径）。
2. 现有 QP 只改参考与目标函数，逐窗滤波，与纯 SGR 对照。
3. 验收：空旷到达时间接近 MIR 基线；擦边偏离有界且无穿透；深穿停在障碍前且 `stalled` 正确上报。
4. 指标：RMS $\Delta j/j_{\max}$、jerk 符号翻转、solve p99、最小真实净空、松弛量、到达时间（[survey.md](survey.md) §8.3 的对照口径）。

**P1 在线参考轨迹 + Fallback（已实现）**

1. `NominalSource` 同步跑在实时线程，从窗首已发送状态生成。
2. 模式状态机与 fallback 上报；偏离预算与终端检查生效。
3. 验收动态障碍：靠近 → 偏离；完全阻挡 → `Fallback` 停；移开 → 新参考轨迹恢复。

**P2 路径参数与规划线程（未实现）**

1. MIR 输出 $q_r(s)$ + 进度 $s(t)$，接受上层调速（RMPCC）。
2. 规划线程经路点缓存（单生产者、单消费者、只保留最新一帧）提交参考轨迹，停滞事件触发重规划（[threads.md](threads.md)）。
3. 绕行方向锁定与翻转抑制在规划层实现。

**回归要求**：P1 合入前，SGR-only 模式的所有现有测试与实机（上机柜）配方必须保持原行为；参考轨迹模式由独立配置开关启用。

## 9. 风险与边界

1. **同名但不同义的"名义"**：参考轨迹必须保证绕行路线类别内的安全；被挡只能停或重规划，滤波不会自己改变绕行方向。
2. **状态互追**：参考轨迹来源永远从已发送的 command 状态重新计算；禁止用参考轨迹状态或伺服（servo）反馈当 QP 起点（[product.md](product.md) §6、硬规则 5）。
3. **参考轨迹过期**：动态障碍场景下参考轨迹可能瞬间失效；用参考年龄阈值降速/停，复用动态帧的过期语义。
4. **规则冲突（已解决）**：`product.md` §7 与 `AGENTS.md` 已写明新边界——参考轨迹可重新计算、安全仍归 CBF、MIR 不读障碍、不参与避障。
5. **预算**：现状 16×16 带 CBF 的 QP 约 3.3 ms mean / 6.5 ms peak；参考轨迹生成通常远小于此。不要借机拉长时域、加 NLP（非线性规划）或把 γ 变成决策变量。
6. **不碰**：笛卡尔 tracking cost（参考轨迹在关节空间）、learned solver、ESDF / 点云几何、把安全做进生成器内部。

## 10. 验收标准

| 场景 | 通过条件 |
| --- | --- |
| 空旷直达 | 到达时间与 MIR 基线的差 < 5%；最小净空不受影响；无新抖动 |
| 擦边通过 | 安全约束激活后命令有界偏离参考轨迹，无穿透，偏离在预算内 |
| 完全阻挡 | `Fallback` 刹停，上报 `blocked` / `stalled`；不生成隐式路点 |
| 动态障碍移开 | 新参考轨迹通过终端检查后恢复；恢复过程无命令跳变 |
| 参考轨迹失效注入 | 参考轨迹失败 / 过期时当窗进入 `Fallback`，无未过滤命令下发 |
| 数值回归 | solve p99 与 SGR 模式同量级；fallback 次数、偏离量、模式进入 TRACE |
| 实机（上机柜）回归 | SGR-only 配方四步验收不变；参考轨迹模式独立开关 |

## 参考资料

- K. P. Wabersich, M. N. Zeilinger, "A predictive safety filter for learning-based control of constrained nonlinear dynamical systems," Automatica, 2021.
- D. Saccani, H. Shen, L. Furieri, G. Ferrari-Trecate, "Safety-Aware Performance Boosting for Constrained Nonlinear Systems," arXiv:2603.19361, 2026.
- J. Yoon, W.-J. Baek, J. Park, "Reactive Model Predictive Contouring Control for Robot Manipulators," IROS 2025, arXiv:2508.09502.
- J. Zeng, B. Zhang, K. Sreenath, "Safety-Critical Model Predictive Control with Discrete-Time Control Barrier Function," 2021, arXiv:2007.11718.
- [survey.md](survey.md) §7–§8、[regulate.md](regulate.md) §3 / §8 / §11、[product.md](product.md) §7。
