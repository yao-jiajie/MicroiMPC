# MicroiMPC 讲义：从可停目标镇定到预测安全滤波

本讲义是给新成员的入门导读，按「为什么这样做」的顺序串起整套方法。推导不在这里展开：

- 可停目标镇定（SGR）的完整推导：[regulate.md](regulate.md)
- 预测安全滤波（PSF）的接口与数学：[psf.md](psf.md)
- CBF 的几何、裕度、高相对阶与硬约束：[collision_avoidance_cbf.md](collision_avoidance_cbf.md)
- 窗 QP 怎么写、三种求解器怎么解：[qp_solver_backends.md](qp_solver_backends.md)
- 所有数字的出处：[experiments.md](experiments.md)

读完应能回答四个问题：为什么决策量是 jerk；为什么追远目标要先投影到可停集合；为什么带时间的参考不截断也不容易过冲；CBF 能保证什么、不能保证什么。

---

## 1. 三条工程前提

1. **控制柜只收 1 ms 位置。** Agilebot GBT 按固定 1 ms 接收关节位置，随流下发的速度、加速度只用作伺服前馈，控制柜不检查跨周期的导数连续性和限幅。所以所有物理限幅与平滑性都要由本库自己保证，并且约束的是**命令**序列，不是伺服反馈。
2. **几何信息是局部的。** MORA / FCL 每次只返回当前位形附近的带符号距离 $h(q)$ 和法向 Jacobian $\nabla_q h$，不包含非凸障碍背后的连通性。实时层天生看不见绕行路线。
3. **时域比刹车短。** 为了给求解留时间，控制窗 $T=16$ ms、预测 $N=16$ 步，前瞻 $H=NT=256$ ms。而最高速度下完全刹停约需 $t_{\mathrm{brake}}\approx v_{\max}/a_{\max}+a_{\max}/j_{\max}\approx 0.33$–$0.43$ s。$H<t_{\mathrm{brake}}$，朴素地追目标会过冲。

在这三条前提下，QP 生成满足运动学限幅的候选命令，SGR 设定点或带时间参考用于安排减速，CBF 约束局部接近运动，规划层负责搜索绕行路径。各项保证的条件与当前限制见下文。

## 2. 窗口常 jerk MPC

决策量是每个预测窗内恒定的 jerk $\mathbf{w}=[w_0^\top,\dots,w_{N-1}^\top]^\top\in\mathbb{R}^{Nn}$，状态按三重积分器精确递推：

$$
a_{k+1}=a_k+w_kT,\quad
v_{k+1}=v_k+a_kT+\tfrac12w_kT^2,\quad
q_{k+1}=q_k+v_kT+\tfrac12a_kT^2+\tfrac16w_kT^3.
$$

几个要点：

- 初值 $(q_0,v_0,a_0)$ 是上一窗**实际发送**的解析末状态，不是伺服反馈，也不是位置差分；
- jerk 在求解器里归一化为 $\tilde w=w/j_{\max}\in[-1,1]$，减小各轴量级差带来的数值条件问题；
- 位置、速度、加速度、jerk 四阶限幅都是硬约束，位置和速度行带弦高裕度，覆盖结点之间的 1 ms 采样；
- 每窗只执行第一段：用解析三次式填出 16 个 1 ms 点，窗末 $(q,v,a)$ 写回估计器，下一窗从这里接着解。

代价函数取决于用哪种参考：SGR 跟一个静止设定点并把末端拉回静止；PSF 跟一段带时间的状态参考。两者共用动力学、限幅、CBF 和发送链路。

## 3. SGR：先投影，再镇定

**为什么不能直接追远目标。** 把真实目标 $q_g$ 写进每个预测点，优化器只看得到 256 ms 内的位置误差。完整的刹车超出时域，最优解倾向于先冲过去，把停车留给下一窗；滚动执行就是过冲。加大 jerk 权重只会整体变慢，补不上时域里缺的那段刹车。空旷短程实测过冲几十 mrad（[experiments.md](experiments.md) §2、§8.1）。

**改设定点，不改权重。** 对每个轴，按当前 $(v,a)$ 和 $v/a/j$ 三类限幅算出时域内能到达、并且能停下来的位移区间 $[\underline d_j,\overline d_j]$，把目标投影进去：

$$
q^\star_j=\operatorname{sat}\!\left(q_{0,j}+\operatorname{sat}(q_{g,j}-q_{0,j},\underline d_j,\overline d_j),\ q_{\min,j},q_{\max,j}\right).
$$

- 目标已在集合内：直接用真实目标；
- 目标在集合外：取朝目标方向最远、仍能停住的点；
- 速度与目标方向相反，或时域内停不住（`can_stop=false`）：锁在当前位置，先刹车。

必须考虑 jerk：只用速度、加速度算出的集合在短时域下会偏大一个数量级（experiments §8.2）。每窗都是一个「从当前运动到末端静止」的计划，但只执行第一窗，所以整体是连续滚动的 to-rest 计划，不是一串静止到静止。

代价是巡航速度：每窗都要能在 256 ms 内停下，SPEED=1.0 的实测巡航常在速度限幅的 30%–40%（experiments §8.13）。这是停车能力的要求，不是权重拖慢的。推导、三种可停性的区别、与 MPC for tracking 的关系见 [regulate.md](regulate.md)。

## 4. PSF：不只给终点，而是给一段运动

PSF 把参考换成带时间的状态序列 $(q_{r,k},v_{r,k},a_{r,k},j_{r,k})$，由 MicroiRuckig（MIR）从已提交的 command 生成。同样去一个固定终点，参考已经排好了「加速、巡航、减速、静止」：

```text
q_r(t)           连续向目标推进，最后停在目标
v_r(t)           升高 → 保持 → 降低 → 0
a_r(t), j_r(t)   给出怎么完成这些速度变化
```

QP 每次只看这条运动的一段，但这一段已经带着减速安排。**短时域不用自己从远目标反推整个速度规划。**

### 4.1 为什么带时间参考会惩罚提前到达

下表只是说明代价方向的示意：

| 某个预测时刻 | 直接追固定目标 | 跟带时间的参考 |
| --- | --- | --- |
| 最终目标 | 1.0 rad | 1.0 rad |
| 该时刻的位置参考 | 1.0 rad | 0.2 rad |
| 预测位置从 0.2 变成 0.4 rad | 误差变小 | 误差变大 |

对固定远目标，「再往前一点」通常是进展；对带时间的参考，「跑得比时间表快」本身就是误差。参考开始减速时 $v_{r,k}$ 下降，速度偏差项立刻把 command 往下拉，不需要等位置误差变号。这是 PSF 减少盲目追赶的原因，而不是多了一个刹车开关。

### 4.2 代价变了什么

$$
J=\sum_{k=1}^{N}\Big[w_q\|q_k-q_{r,k}\|^2+w_vT^2\|v_k-v_{r,k}\|^2+w_aT^2\|a_k-a_{r,k}\|^2\Big]
+\sum_{i=0}^{N-1}w_jT^2\|w_i-j_{r,i}\|^2+J_{\mathrm{slack}}
$$

默认 $w_v/w_a/w_j=5/1/0.1$。与 SGR 相比：跟的是参考状态而不只是目标和零速度；jerk 罚的是与参考 jerk 的偏差，而不是 jerk 本身；没有 SGR 的终端静止项，窗末允许非零速度。

### 4.3 带前馈不等于直接执行 MIR

参考只进代价，实际 jerk 仍由 QP 在约束和 CBF 下决定。即使 MIR 轨迹本身满足限幅，QP 也未必能精确复现：MIR 的 jerk 切换可以落在一个 16 ms 窗内部，而 QP 每窗只有一个常 jerk；再加上采样对齐、权重、限幅和碰撞修正都会产生偏差。正确的说法是「给了 QP 更完整的运动信息」。

### 4.4 为什么看起来没过冲，以及它不保证什么

要把「沿参考运动」和「最后收敛」分开看：

- **运动中**：减速由参考源排好，QP 跟对应状态。QP 并没有看到时域之外，是参考源在规划时考虑了终点，并把结果编码进当前可见的一段；
- **结束与保持**：外部窗口耗尽、参考过期或还没有目标时，运行时以一个锚点做静止保持，锚点每窗都经 SGR 投影到可停集合。所以「PSF 到点平稳停住」同时包含了参考的减速安排和末端投影。

没观察到过冲不等于排除了过冲。command 已高速逼近而新目标留的刹车距离不够、移动目标突然反向、CBF 修正打乱了原来的速度安排、采样与延迟差异，都可能让 command 超前于参考。对称误差代价不能证明单调收敛。

### 4.5 已经有 MIR，为什么还要 MPC-CBF

MIR 回答「希望怎么运动」，不读障碍；MPC-CBF 回答「当前场景下能否这样运动」。空旷时 QP 尽量少改参考；靠近障碍时 command 可以偏离参考（`active_cbf`、`nominal_error_rad` 报告），偏离是滤波在起作用，不触发任何回退。

运行时是**无状态**的：0.3.0 的每窗备刹推演、`FallbackBraking` / `Held` 执行状态机都已删除，安全只来自 CBF 行和限幅盒。接口、时序与参考结束的处理见 [psf.md](psf.md)。

### 4.6 三种「可停性」不要混用

| | 含义 | 在哪里 |
| --- | --- | --- |
| 时域内可停区间 | 给定 $(v,a)$，时域 $H$ 内能停下的位移范围 | SGR 的 `restReachableInterval` / `regulateSetpoint` |
| 参考里的减速 | 带时间的 $(q_r,v_r,a_r,j_r)$ 提前排好的减速 | PSF 的 MIR 参考 |
| 受控不变集 | 末端状态存在一条无碰、有界输入的刹停轨迹 | 理论概念（[collision_avoidance_cbf.md](collision_avoidance_cbf.md) §6.3），当前未作为约束实现 |

「当前状态存在一条可行的刹停轨迹」不等于「会停在目标前」：前者只关心无碰和限幅，冲过目标仍然算可停。目标不过冲来自 SGR 投影或参考的减速安排，不来自刹停验证。

## 5. CBF：局部几何进 QP

对一个碰撞对取 $h(q)=d(q)-d_{\mathrm{safe}}$，安全集 $\{h\ge0\}$。法向 Jacobian $\nabla_q h=J_v^\top\hat n$，$\hat n$ 指向间隙增大的方向。`CollisionQuery` 做完整最近距离查询（关 early exit）、每个 link 或工具组留最近两对、丢掉梯度过小的退化行、最多 12 对进 QP。

**相对阶是 3。** 对只依赖位置的 $h(q)$，加加速度输入首次出现在三阶时间导数 $h^{(3)}$ 中。高阶 CBF（HOCBF）可构造关于 jerk 的线性约束，但需要距离函数的二阶、三阶导数（MORA 当前不提供）；最近特征切换处这些导数可能不存在，安全约束也可能与运动学限幅冲突。本库采用以下局部近似（接口见 [collision_avoidance_cbf.md](collision_avoidance_cbf.md)）：

1. **制动裕度**：在配置选择的结点，从几何安全余量中扣除当前闭合速度对应的近似制动距离，$\tilde h=h-\max(0,v_n)^2/(2a_n^{\mathrm{eff}})$。当前 API 已删除延迟位移项；默认首步 Safety 不扣该裕度；
2. **一阶线性化**：$\tilde h(q_k)\approx\tilde h_0+g^\top(q_k-q_0)$，对 jerk 是仿射的；
3. **两类行**：抽查预测点的安全行 $\tilde h_0+g^\top(q_k-q_0)+\xi_b\ge\varepsilon_k$，以及首窗衰减行 $g^\top(q_1-q_0)+\xi_b\ge-\gamma\tilde h_0$（$\gamma=0.05$）。

**松弛量。** 同一接触对的软约束共享一个 $\xi_b\ge0$，代价为 $w_\xi\xi_b^2+w_{\xi,1}\xi_b$（默认权重 $10^6/10^3$）。硬约束不含松弛变量。线性罚项在权重足够大等条件下可具有精确罚性质，但有限权重与求解残差仍可能产生正松弛量；$\xi>0$ 不能单独证明硬约束问题不可行，也不等于真实穿透。调用方应监测 `max_slack` 和几何余量，明确停止或重新设定目标的阈值；运行时没有隐式阈值。

**对向行不能合并。** 门框、夹持、窄通道里两条梯度近似相反，合并成一行（例如 soft-min）梯度会抵消。它们分行保留，实时层允许停住，再通过 `opposing_rows` / `stalled` 报告给调用方。

**约束作用于选定结点。** QP 检查的是预测结点上的线性化不等式；软行还包含松弛量。因此即使结点约束通过，也不能直接证明真实几何无碰。两结点之间观测到的净空下降记入 `min_barrier_h`，默认用于诊断；是否停止由配置决定。求解成功不构成连续时间全路径无碰证明。

## 6. 求解与发送

- 三个 QP 后端都编进库：PIQP（近端内点法，产品默认）、Clarabel（内点法）、OSQP（ADMM，热启动），由 `MpcConfig::qp_backend` 选择。稀疏结构在构造时一次确定，运行时只更新数值（[qp_solver_backends.md](qp_solver_backends.md)）；
- 候选验收：提交的是 QP 三次式的解析末端，不做单分量截断；越限的候选整窗拒绝（`kLimitViolation`）；
- 实时路径拆为 `prepareStep()` 与 `commitStep()`：先生成参考、查几何、解 QP、填 16 个 1 ms 点并做解析状态检查，**发送成功后**才提交。离线 `computeStep()` 立即提交；
- TCP :5604 发轨迹段收 ACK，UDP :5605 收伺服反馈。ACK 只表示入队，不表示播完；
- 任何求解、填充、校验或通信失败都回滚窗口状态并发二类停止。场景加载和求解器冷启动必须在建立发送节奏之前完成。

协议细节见 [protocol_agilebot_realtime.md](protocol_agilebot_realtime.md)，线程与缓存见 [threads.md](threads.md)。

## 7. 关键实验结论

| 设计项 | 观测 | 结论 | [experiments.md](experiments.md) |
| --- | --- | --- | --- |
| 直接追远目标 | 空旷短程几十 mrad 过冲 | 先投影到考虑 jerk 的可停集合 | §2、§8.1 |
| 可停集合忽略 jerk | 短时域偏乐观一个数量级 | 必须同时算 $v/a/j$ | §8.2 |
| $w_j=0$ | 相邻窗 jerk 满幅翻转 | jerk 正则消除近似非唯一解 | §3、§8.15 |
| 16×16 历史基准配置 | 未收敛 4.1%，求解 3.27 / ~6 ms | 用于说明参数选取依据 | §8.16 |
| 线上 1 ms 逐点查碰撞 | 每窗多 14–35 ms | 只约束 QP 结点，采样点作诊断 | §8.11 |
| 关刹车裕度 | 刹车距离超过前瞻时穿透近 1 rad | 裕度默认开，激活半径要覆盖刹车距离 | §9 |
| N=1 单步前瞻 | 186 窗后 QP 不可行 | 不能直接替代 N=16 | §11 |

每个数字都应连同其窗口长度、权重和求解器配置一起阅读；旧配置的数据不能作为当前默认配置的验收结果。

## 8. 慢层衔接：局部安全不等于全局到达

park 到 load 的关节直线深度穿过机床框架，实时层会在障碍前停住，这是正确行为，不是控制失败。离线 `RrtPlanner` 在场景 clone 上生成关节路点链，`walkViaChain` 逐个 `setGoal`，实时层仍只做 SGR + CBF。RRT 负责「从障碍哪一侧绕」这种离散选择，实时层负责每个局部路段的安全执行。

规划与执行必须用一致的安全距离、工具几何和场景加载选项，否则慢层给出的路径可能被实时层判为不可行。实时层的零空间次级代价在 6 轴 C12A 上没有实测收益，默认关闭（[sgr_nullspace_escape.md](sgr_nullspace_escape.md)）。

## 9. 能力边界

已实现：jerk-aware SGR；窗口常 jerk MPC 与三个 QP 后端；静态场景与最多四个固定形状动态障碍的 CBF；内置 MIR 目标跟踪（`updateTarget`）与外部采样窗口；prepare / commit 发送、解析 1 ms 填充与状态校验、ACK 与反馈处理；离线 RRT-Connect 路点链与逐路点执行；12 轴统一双臂模型。

未实现：`MicroiMPC` 上的 MORA IK 入口；点云到凸块的在线转换；动态场景拓扑替换；规划线程、路点缓存与停滞后的在线重规划；参考路径进度管理（`Yielding` 调速）；时延补偿；终端受控不变集约束。

SGR 或带时间参考用于安排目标接近与减速，MPC 在限幅内生成候选命令，CBF 根据局部几何限制接近运动，并报告松弛量或停滞。绕行路径搜索属于规划层；局部控制和路径规划各自的可行性条件都需要满足。

## 10. 怎么读实验

单看位置曲线贴得近、最终停住，还分不清是哪一层起了作用。至少对齐这些量：

| 问题 | 看什么 |
| --- | --- |
| 是否提前减速 | 参考与 command 的 $q/v/a/j$，参考开始减速的时刻 |
| 是否靠末端投影停车 | 参考结束（hold）切换时刻、`sgr.enabled`、尾部参考 |
| 滞后还是超前 | 有符号跟踪误差；固定目标单轴还要看是否越过目标 |
| 是否因障碍改变运动 | `active_cbf`、间隙、`max_slack`、`nominal_error_rad` |
| 是否在跟参考 | `reference_policy`、`nominal_error_rad`、`reference_age_s` |

固定目标到达慢并不能证明从未超调；往复移动目标的 TCP 误差模长也分不出滞后、超前还是侧向避障。不需要设计「证明局部 CBF 不能全局绕障」的实验，那是架构前提。

## 11. 相关工作

- **离散时间 CBF-MPC**（Zeng、Zhang、Sreenath，2021）：在预测时域里直接写离散 CBF，与本库「预测点加 CBF 行」的形式最接近。区别是它的示例多为二阶模型，本库相对阶为 3，所以还需要可停设定点和刹车裕度。
- **预测安全滤波**（Wabersich、Zeilinger，*Automatica* 2021）：接收任意参考输入，滚动判断能否安全执行，不能则修改。本库 PSF 沿用了这个结构，但没有显式的终端安全集约束，因此不能宣称同等的递归可行性。Saccani 等（arXiv:2603.19361，2026）的 scheduled PSF 让性能层在安全约束内调节下降率；对本库的启示是慢层提交参考时可以同时给出进度调度，最终否决权仍在实时层。
- **HOCBF**（Xiao、Belta，CDC 2019）：任意高相对阶的递归构造，是分析三阶问题的直接参考；本库目前不照搬的原因见本文 §5。Lanza 等（arXiv:2606.04790，2026）的 model-free 高阶 CBF 尚未解决 1 ms 位置流、最近对切换与三阶几何导数问题。
- **RMPCC**（Yoon、Baek、Park，arXiv:2508.09502，IROS 2025）：用路径参数代替时间进度，误差分解为 lag 与 contouring，CBF 处理障碍、自碰与奇异。启示是参考路径可以承担运动生成、QP 退为安全滤波；但它仍以已有路径为前提，且非线性求解规模不能直接套到 16 ms 窗。
- **D-SafeMPC**（Sayar 等，arXiv:2607.10842，2026）：扩散采样中用 CBF / CLF 梯度引导并在每步插入 MPC 投影。更适合作为慢层候选轨迹生成的参考，扩散采样不适合进 16 ms 实时路径。
- **BarrierIK**（Guler 等，arXiv:2603.01705，ICRA 2026）：命令融合之后在 IK 层做 CBF 过滤，用温度缩放的 log-sum-exp 聚合多障碍约束。动机与本库 soft-min 相近，但聚合不能覆盖对向约束，本库仍需先检测对向关系再分行保留。

## 参考资料

- D. Limón, I. Alvarado, T. Alamo, E. F. Camacho, "MPC for Tracking Piecewise Constant References for Constrained Linear Systems," *Automatica*, 2008.
- J. J. Kuffner, S. M. LaValle, "RRT-Connect: An Efficient Approach to Single-Query Path Planning," ICRA, 2000.
- A. D. Ames et al., "Control Barrier Function Based Quadratic Programs for Safety Critical Systems," *IEEE TAC*, 2017.
- W. Xiao, C. Belta, "[Control Barrier Functions for Systems with High Relative Degree](https://arxiv.org/abs/1903.04706)," CDC, 2019.
- J. Zeng, B. Zhang, K. Sreenath, "[Safety-Critical Model Predictive Control with Discrete-Time Control Barrier Function](https://arxiv.org/abs/2007.11718)," 2021.
- K. P. Wabersich, M. N. Zeilinger, "[A Predictive Safety Filter for Learning-Based Control of Constrained Nonlinear Dynamical Systems](https://arxiv.org/abs/1812.05506)," *Automatica*, 2021.
- D. Saccani, H. Shen, L. Furieri, G. Ferrari-Trecate, "[Safety-Aware Performance Boosting for Constrained Nonlinear Systems](https://arxiv.org/abs/2603.19361)," arXiv:2603.19361, 2026.
- B. Stellato et al., "OSQP: An Operator Splitting Solver for Quadratic Programs," *Mathematical Programming Computation*, 2020.
