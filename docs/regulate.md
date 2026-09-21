# 可停目标镇定（SGR: Stoppable-Goal Regulation）算法规程

## 摘要

本规程阐述 **MicroiMPC** 在点对点运动引导下的核心控制算法——**可停目标镇定**（Stoppable-Goal Regulation, SGR，代码枚举对应 `ReferencePolicy::kRegulate` 模式）。
当上层调度系统或视觉感知仅给出单一的远端关节目标构型 $q_g \in \mathbb{R}^n$ 而不提供连续时序参数化轨迹时，算法在每个离散控制窗口（实机标称 $T = 16\,\mathrm{ms}$）内，首先基于加加速度（jerk）物理饱和限制，将目标点**严格非线性投影至当前构型的相空间可停车集合（Rest-Reachable Set）**内，构造无超调的人工平衡设定点 $q^\star$；继而建立包含预测时域常加加速度二次规划（QP）与离散控制屏障函数（CBF），通过末端导数收敛约束 $(v_N, a_N) \to (0, 0)$，实现严格有界、无过冲且局部无碰的连续控制输出。

当激活环境碰撞安全约束时，整套闭环控制架构定义为 **SCM（SGR-CBF-MPC）**。理论背景见 [survey.md](survey.md)，高相对阶理论分析见 [hocbf_and_hard_cbf_analysis.md](hocbf_and_hard_cbf_analysis.md)。

---

## 1. 状态空间、控制量与符号系统

### 1.1 符号约定表

| 符号系统 | 物理与数学量纲 | 严格定义与控制含义 |
| :--- | :--- | :--- |
| $T$ | 时间 $\mathrm{s}$ | 滚动预测控制器的宏步执行周期（实时机柜标称 $16\,\mathrm{ms}$；离线参考基准可配置为 $4\,\mathrm{ms}$）。 |
| $N$ | 正整数标量 | 预测时域步数（Horizon Steps，标称配置 $N = 16$）。 |
| $H = NT$ | 时间 $\mathrm{s}$ | 离散预测时域总长度（标称值 $16 \times 0.016 = 0.256\,\mathrm{s}$）。 |
| $\Delta t_{\mathrm{wire}}$ | 时间 $\mathrm{s}$ | 底层通信传输周期（固定为 $1\,\mathrm{ms}$），窗口内轨迹通过解析三次多项式重采样展开。 |
| $q_0, v_0, a_0$ | $\mathrm{rad}, \mathrm{rad/s}, \mathrm{rad/s^2}$ | 当前窗口起始时刻**实际下发并执行**的解析状态（来自内部状态估计器，非伺服测量反馈）。 |
| $q_g$ | 角度 $\mathrm{rad}$ | 上层任务系统给定的全局期望目标位形。 |
| $q^\star$ | 角度 $\mathrm{rad}$ | 经相空间可停车集合算子投影后，当前控制窗口实际追踪的人工平衡设定点。 |
| $\mathbf{w} \in \mathbb{R}^{Nn}$ | $\mathrm{rad/s^3}$ | 控制器决策变量：各预测步上的分段常加加速度（jerk）序列向量。 |
| $v_{\max}, a_{\max}, j_{\max}$ | 正实数向量 | 关节各轴物理动力学对称饱和上限（由 JBT C12A URDF 极限确定）。 |
| $h(q)$ | 长度 $\mathrm{m}$ | 几何表面带符号欧几里得距离减去预设安全间距 $d_{\mathrm{safe}}$。 |
| $\tilde{h}$ | 长度 $\mathrm{m}$ | 扣除基于接近速度与最大减速度的制动预留裕度后的有效安全余量。 |
| $\xi_b$ | 长度 $\mathrm{m}$ | 对应第 $b$ 对几何接触对的非负软约束松弛变量（Slack Variable）。 |

---

## 2. 状态递推模型与常加加速度（Jerk）参数化

以机械臂各关节加加速度（jerk）为直接控制优化变量。设关节自由度为 $n$（单臂 $n=6$；统一双臂 $n=12$）。决策变量由时域内 $N$ 个控制步的常数加加速度拼接而成：
$$\mathbf{w} = \begin{bmatrix} w_0^\top, & w_1^\top, & \dots, & w_{N-1}^\top \end{bmatrix}^\top \in \mathbb{R}^{Nn}$$

在每个离散控制窗 $k \in \{0, \dots, N-1\}$ 内部，加加速度恒为常数 $w_k$，状态按精确三次多项式积分链递推：
$$\begin{aligned}
a_{k+1} &= a_k + w_k T \\
v_{k+1} &= v_k + a_k T + \frac{1}{2} w_k T^2 \\
q_{k+1} &= q_k + v_k T + \frac{1}{2} a_k T^2 + \frac{1}{6} w_k T^3
\end{aligned}$$

### 2.1 显式矩阵卷积构造
将时域内所有预测点的状态直接显式表示为初始状态 $x_0 = [q_0^\top, v_0^\top, a_0^\top]^\top$ 与决策变量 $\mathbf{w}$ 的仿射变换：
$$Q = \mathcal{S}_q x_0 + \mathcal{T}_q \mathbf{w}, \quad V = \mathcal{S}_v x_0 + \mathcal{T}_v \mathbf{w}, \quad A = \mathcal{S}_a x_0 + \mathcal{T}_a \mathbf{w}$$
其中下三角 Toeplitz 矩阵 $\mathcal{T}_q, \mathcal{T}_v, \mathcal{T}_a$ 的元素直接由上述积分系数生成。
初始状态 $x_0$ 严格取自上一周期实际发送给底层的解析状态末端，从而在数学上消除由于离散数值截断带来的加速度阶跃冲击。

---

## 3. 静态未截断设定的失效机理：时域截断与动态过冲

一种朴素的 MPC 设定是将目标函数直接配置为收敛至未截断的全局目标 $q_g$：
$$\min_{\mathbf{w}} \sum_{k=1}^N \|q_k - q_g\|^2 + \dots$$

### 3.1 动力学过冲的必然性数学证明
设当前构型与目标距离较大，机械臂以最大能力加速至巡航速度 $v_{\max}$。此时将速度减至零所需的物理最短刹停时间为：
$$t_{\mathrm{brake}} \approx \frac{v_{\max}}{a_{\max}} + \frac{a_{\max}}{j_{\max}}$$
在 C12A 标准机型上，典型轴参数 $v_{\max} = 2.0\,\mathrm{rad/s}, a_{\max} = 6.0\,\mathrm{rad/s^2}, j_{\max} = 60.0\,\mathrm{rad/s^3}$：
$$t_{\mathrm{brake}} \approx \frac{2.0}{6.0} + \frac{6.0}{60.0} = 0.333 + 0.100 = 0.433\,\mathrm{s}$$

然而实际控制器的离散预测时域仅为 $H = NT = 16 \times 0.016 = 0.256\,\mathrm{s}$。由于 **$H < t_{\mathrm{brake}}$**：
1. 在长度为 $H$ 的局部优化时域内部，二次型误差项 $\|q_k - q_g\|^2$ 占据主导，拉动末端状态向 $q_g$ 靠近；
2. 由于时域末端不足以容纳完整的减速弧段，控制器无法在时域边界规划出足以归零速度的反向减速控制曲线；
3. 滚动优化执行首步后，机械臂携带有极高的无法在剩余距离内停稳的残余动量，当距离目标较近时必然冲过目标点，诱发大幅度反向振荡（Overshoot）。

该缺陷源于**有限预测时域对高阶积分系统的截断效应**，无法通过调节加权矩阵权重消除。解决此问题的严谨理论途径，是对目标施加相空间可停车集合投影。

---

## 4. 基于相空间动力学饱和的可停车集合（Rest-Reachable Set）

### 4.1 精确解析可停集合推导
定义单轴在一维相空间中的精确可停车状态集 $\mathcal{X}_{\mathrm{rest}}(H)$。从当前状态 $(q_0, v_0, a_0=0)$ 出发，施加 bang-bang 加加速度曲线，在未来时域 $H$ 内能够使速度、加速度同时归零的最大单向位移区间为 $[\underline{d}, \overline{d}]$。

刹停过程分为两种对称形态：
1. **三角形加减速相轨迹**（未达到极限加速度即需换向归零）：
   $$|v_0| \le \frac{a_{\max}^2}{j_{\max}} \implies t_{\mathrm{stop}} = 2\sqrt{\frac{|v_0|}{j_{\max}}}, \quad d_{\mathrm{stop}} = |v_0|\sqrt{\frac{|v_0|}{j_{\max}}}$$
2. **梯形加减速相轨迹**（加速度达到最大物理饱和边界并维持一段平台）：
   $$|v_0| > \frac{a_{\max}^2}{j_{\max}} \implies t_{\mathrm{stop}} = \frac{|v_0|}{a_{\max}} + \frac{a_{\max}}{j_{\max}}, \quad d_{\mathrm{stop}} = \frac{|v_0|^2}{2a_{\max}} + \frac{|v_0| a_{\max}}{2j_{\max}}$$

在时域长度 $H$ 的硬约束下：
- **当 $t_{\mathrm{stop}} > H$ 时**：系统在当前时域内物理上无法完全停稳。此时将可停位移上界严格截断为**时域内按极大值原理执行全力制动所能达到的实际位移** $d_{\mathrm{brakeWithin}}(H)$，并置不可停标志位 `can_stop = false`。
- **当 $t_{\mathrm{stop}} \le H$ 时**：允许系统在刹停后利用剩余时间进一步反向机动，严格计算加速-巡航-制动所能到达的极值位移上界。

### 4.2 设定点投影映射（Artificial Equilibrium）
通过非线性饱和算子计算当前窗口内有效的人工平衡设定点 $q^\star \in \mathbb{R}^n$：
$$q^\star_j = \mathrm{sat}_{\left[q_{\min,j}, \, q_{\max,j}\right]} \left( q_{0,j} + \mathrm{sat}_{\left[\underline{d}_j, \, \overline{d}_j\right]} \left( q_{g,j} - q_{0,j} \right) \right)$$

- **目标在可停集内**：$q^\star = q_g$，设定点保持静止，预测末端约束驱动机械臂以极低抖动平滑入场；
- **目标在可停集外**：设定点被限制在相轨迹边界上，随着机械臂前行，设定点以光滑相速度滚动向前推进，从机理上杜绝超调。

---

## 5. 优化二次规划（QP）标准型装配

在每个控制周期，求解如下大型凸二次规划：

$$\min_{\mathbf{w} \in \mathbb{R}^{Nn}, \, \boldsymbol{\xi} \in \mathbb{R}^B} \quad \frac{1}{2} \mathbf{w}^\top P_{\mathbf{w}} \mathbf{w} + q_{\mathbf{w}}^\top \mathbf{w} + \sum_{b=1}^B \left( w_{\xi} \xi_b^2 + w_{\xi,1} \xi_b \right)$$

### 5.1 目标函数构成与权重标定
目标函数展开为：
$$J = \sum_{k=1}^N w_{t,k} \|q_k - q^\star\|_2^2 + \sum_{k=0}^{N-1} w_j \|w_k T\|_2^2 + w_{tv} \|v_N\|_2^2 + w_{ta} \|a_N T\|_2^2 + \sum_{b=1}^B \left( w_{\xi} \xi_b^2 + w_{\xi,1} \xi_b \right)$$

| 参数符号 | 标称值 | 理论作用机制与物理含义 |
| :--- | :--- | :--- |
| $w_t$ | $100.0$ | 构型空间位置追踪二次惩罚项。 |
| $w_j$ | $1.0$ | 加加速度能量耗散惩罚项；消除 QP 解在平坦最优超平面上的非唯一性，平抑窗间加速度换向抖动。 |
| $w_{tv}$ | $10.0$ | 预测时域末端速度惩罚项（Terminal Penalty），驱动 $v_N \to 0$。 |
| $w_{ta}$ | $1.0$ | 预测时域末端加速度惩罚项，驱动 $a_N \to 0$。 |
| $w_{\xi}$ | $10^6$ | 控制屏障函数松弛变量的二次惩罚系数（保证松弛为极其昂贵的代价）。 |
| $w_{\xi,1}$| $10^3$ | 松弛变量的线性惩罚项（精确罚函数项，消灭 $\xi=0$ 处的解漂移，确保可行域内松弛绝对归零）。 |

---

## 6. 碰撞安全约束与离散时间控制屏障函数（CBF）

### 6.1 离散时间屏障不等式构建
设当前几何模块返回第 $b$ 个活动接触对在当前构型处的距离值 $h_0$ 与法向雅可比 $g = \nabla_q h(q_0) \in \mathbb{R}^n$。
对预测步 $k$ 处的位移增量 $s_k = q_k - q_0$ 进行一阶泰勒展开，并结合系统相对阶为 3 的物理事实引入**制动预留裕度（Brake-Aware Margin）**：
$$\tilde{h}_0 = h(q_0) - \frac{v_n^2}{2 a_n} - v_n \cdot t_{\mathrm{delay}}$$
其中 $v_n = \max(0, -g^\top v_0)$ 为沿接触法向的闭合速度，$a_n$ 为沿该法向投影的保守极值减速度。

在优化问题中注入两类屏障约束行：
1. **多步预测安全包络行**（针对预测点 $k \in \{1, 5, 9, 13, 16\}$，采用步长抽样降低维度）：
   $$g^\top s_k + \xi_b \ge \varepsilon_k - \tilde{h}_0, \quad \varepsilon_k = \varepsilon_0 + k \cdot \delta_{\mathrm{margin}}$$
2. **首步衰减行（Decay Constraint）**：
   $$g^\top s_1 + \xi_b \ge -\gamma_{\mathrm{cbf}} \tilde{h}_0, \quad \gamma_{\mathrm{cbf}} = 0.05$$
   该项对应连续时间一阶 CBF 条件 $\dot{h} \ge -\beta h$ 在宏步 $T$ 下的离散等价形式。

### 6.2 动力学四阶限幅盒约束（Kinematic Box Constraints）
对于所有预测点 $k = 1, \dots, N$ 及所有关节自由度 $j = 1, \dots, n$，严格施加动力学多胞体硬边界：
$$q_{\min,j} + \Delta q_{\mathrm{chord}} \le q_{k,j} \le q_{\max,j} - \Delta q_{\mathrm{chord}}$$
$$-v_{\max,j} + \Delta v_{\mathrm{chord}} \le v_{k,j} \le v_{\max,j} - \Delta v_{\mathrm{chord}}$$
$$-a_{\max,j} \le a_{k,j} \le a_{\max,j}$$
$$-j_{\max,j} \le w_{k,j} \le j_{\max,j}$$
其中 $\Delta q_{\mathrm{chord}} = \frac{1}{8} a_{\max} T^2$、$\Delta v_{\mathrm{chord}} = \frac{1}{8} j_{\max} T^2$ 为**离散采样弦高裕度（Chord Margin）**，从几何上严格覆盖 16 ms 节点之间 1 ms 连续多项式插补的极值下探。

---

## 7. 实时生成、连续性保证与收尾停稳工作流

### 7.1 滚动窗口执行循环（Receding Horizon Loop）
每个标称 $16\,\mathrm{ms}$ 控制周期执行如下严格时序操作：
1. **状态更新**：自状态估计器中提取上一控制窗末端的解析状态 $(q_0, v_0, a_0)$；
2. **设定点投影**：计算相空间可停车区间 $[\underline{d}, \overline{d}]$，映射生成单窗人工平衡点 $q^\star$；
3. **环境碰撞查询**：在当前位形下执行 FCL 凸多面体包围盒查询，获取前 $B$ 个最近距离与雅可比；
4. **QP 增量更新与求解**：更新稀疏矩阵向量线性项，通过 OSQP 实施热启动（Warm-start）迭代求解，输出最优加加速度 $w_0^*$ 并截断至饱和界；
5. **解析展开插值**：利用解析积分公式，将首窗区间 $t \in [0, T]$ 均匀离散采样生成 16 个 $1\,\mathrm{ms}$ 连续位置指令点；
6. **状态回写**：将 $t = T$ 处的解析状态 $(q(T), v(T), a(T))$ 闭环写回状态估计器，作为下一周期的递推起点。

### 7.2 终局收尾停稳（Terminal Landing）
当剩余行程最大关节（Lead Joint）进入精确可停车区间且满足可停判定时，系统触发终局停稳协议：
- 脱离滚动二次规划循环，调用 MIR（MicroiRuckig）时间最优规划器生成一条单段高阶解析刹停轨迹；
- 沿时间轴完整播放该停稳轨迹，直至机械臂完全静止于目标构型。该机制消除了二次规划在终点平衡邻域因梯度过小产生的数值爬行（Creeping）现象。

绕行需要选择从障碍哪一侧通过，窗口 QP 无法仅凭当前梯度作出这个离散决策。0.2.0 已支持离线 RRT（快速扩展随机树，一种采样式路径规划方法）路点链，再由 `walkViaChain` 沿路点链逐个调用 `setGoal`；在线规划线程和停滞触发重规划尚未实现。零空间方法为什么不能替代绕行方向的选择，见 [sgr_nullspace_escape.md](sgr_nullspace_escape.md)；整体能力边界见[设计前提](README.md#设计前提)。

不要在实时层注入切向偏置或多种子 $\nabla h$。单层把 $H$ 拉到 2 s 变量上千、求解数十至数百毫秒，而且窗后段线性化失真。缺的是绕行方向的选择，不是把预测时域拉长，也不是再叠一层慢速层的 QP。

规划跑在另一条慢线程，用自己的 Scene clone，通过路点缓存（单生产者、单消费者，只保留最新一帧）送入 via 路点。不要和实时层共用可变环境。见 [threads.md](threads.md)。

**路图是预处理，离线 RRT 一条轨迹不是主控。** 为静态场景铺稀疏路图、作为终端代价或「有没有解」的基准，与在线避障不矛盾。把一次性 RRT 轨迹当主路径，和「只给目标」冲突，环境一变整条就要重新绑定。

若规划层采用序列凸化，应使用硬约束和松弛量，并只在终端加入目标吸引；中间点持续吸引目标会把轨迹重新拉向直线。非凸问题的绕行方向受初值影响，需要多个候选初值并在选定后保持绕行方向。MPPI（一种采样型模型预测控制方法）需要 GPU 和高吞吐批量几何查询，而当前逐对凸体查询不适合这种计算模式，且仍需实时层用硬约束保底。

MORA（本项目使用的运动学与碰撞库）已有 RRT-Connect、lazy 校验、shortcut、经验库。粗校验只挡穿墙，浅擦留给实时层 CBF。障碍会动：树会作废，要能重规划。绕行路线类别锁定；失败保持 → 减速 → 告警。终态由上层显式解除。

触发（实时层只读）：连续 $K$ 窗残差不降、安全约束激活或松弛量升高、速度已进入可停车范围 → 标停滞。绕行方向一旦选定，一段时间内不许翻转。

不要用标量速度增益去「补偿」控制柜的跟随特性（旧原型量级 2）。求解器看到的 $v$ 和实机上的不一致，安全约束的论证从这里断。控制柜特性用延迟和制动裕度显式建模。

## 12. 与相关方法

- Zeng 等（ACC 2021）的「目标进每步代价」在开阔空间、低阶模型、时域够制动时成立。这里针对位置命令层、时域短于制动、且带 jerk 盒。

- 设定点对应 Limón 等（Automatica, 2008）的人工平衡。这里的平衡点限定为静止点，投影在优化之外闭式完成。

- 时间最优 静止到静止 可达集是经典结果。旧稿用双积分器外近似；现在把 jerk 限幅范围也写进同一区间。

- 实现上确是「MPC 加 CBF」，但不宜用这个名字指代本模式：文献里的标准写法正是第 3 节论证会过冲的那种。区分性落在设定点上，故称可停目标镇定（SGR），CBF 打开时称 SCM。

- 纯 MPC（不加入限幅安全约束）只适用于轨迹已离线验证的工位。

- 速度级 CLF（控制李雅普诺夫函数）-CBF 形态上「只给目标」，但相对阶不匹配：假定速度可瞬变，失败退路「发零速」在位置流上是 jerk 违规。不借控制律，可留作离线对照基线。详细对比见 [survey.md](survey.md)。

## 13. 调用入口与代码地图

### 13.1 入口

命名目标一律 `setGoal`（Regulate）。0.3.0 的移动参考走 `submitTrackReference(window)`，两者互斥：`setGoal` 会切回 Regulate。除 Track 外不要注入时间轴参考。笛卡尔位姿先 MORA 逆解，再 `setGoal`。

```text
configure(cfg)
    │
    └─ setGoal(q)     越界当场拒绝，原目标不动
```

- `configure()` 之前 `setGoal` 可以：先记下，配置后生效。
- 没有 `setGoal` 就 `computeStep()`，返回 `kSessionNotReady`。
- `reference()` 里是本窗跟踪目标：SGR 开时是可停设定点，关时是未截断的 $q_g$。不是时间轴。

### 13.2 不是引导的东西

| 名字                            | 实际是什么                                                                   |
| ------------------------------- | ---------------------------------------------------------------------------- |
| `WorkspacePlanner`            | 离线评起点→终点直线，穿障拒绝                                               |
| `mirPlan` / `mirPlanStates` | 只排时间（路点 q/v/a 固定不变）：收尾停稳、离线时间参数化与对照基准，不进每窗 QP |
| MORA IK                         | 笛卡尔 → 关节，发生在 `setGoal` 之前                                      |

### 13.3 代码地图

| 路径 | 内容 |
| ------------------------------------------ | ----------------------------- |
| `src/reference/regulate_setpoint.cpp` | 可停区间与$q^\star$ |
| `include/microi_mpc/mpc/mpc_config.h` | 权重与求解器容差 |
| `src/mpc/position_mpc.cpp` | 基函数、$P,A$、按限幅范围裁剪、CBF 行 |
| `src/mpc/osqp_solver.cpp` | setup / update / solve |
| `src/cbf/cbf_constraint_builder.cpp` | 制动裕度、截行 |
| `src/runtime/microi_mpc.cpp` | `setGoal` / `computeStep` |
| `src/runtime/realtime_loop.cpp` | 1 ms 填充、lead 轴收尾停稳、校验 |
| `tests/test_regulate_setpoint.cpp` | 可停区间单测 |

示例入口：

| 入口                                           | 说明                           |
| ---------------------------------------------- | ------------------------------ |
| `example/regulate_realtime.cpp`              | 实机 16×1 ms                  |
| `example/python/regulate_realtime.py`        | 预演后上实机                   |
| `example/python/dynamic_obstacle_cbf.py`     | 固定拓扑动态障碍闭环与 MORA 点动 |
| `example/python/teach_pendant.py`            | 示教器记关节（不是引导）       |

## 14. 0.3.0 Track 与 SGR 的关系

0.2.0 的 Regulate 是 0.3.0 Track（现名 PSF，预测安全滤波）的静止特例：参考窗口 $\{q_{r,k}\equiv q^\star\}$（$v_r=a_r=j_r=0$）+ 静终端。PSF 把参考换成带时间的状态序列，代价增加 $q/v/a/j$ 前馈与偏差项，终端跟踪参考轨迹（nominal，即 MIR 生成的期望轨迹）而不是强制 $(v_N,a_N)\to0$；CBF 行、四个限幅范围、松弛量、限幅与 1 ms 填充完全复用（`ReferenceMode::{Regulate, PSF}`）。参考失效（缺失或 `stale_after_s` 过期）时，运行时用 SGR 的可停车保持设定点把当前 command 停在原地；`StoppableBackup` 与 `Fallback` 执行状态已在 PSF 重构中删除。

安全边界不因 Track 变化：CBF 只约束预测 command，参考轨迹只进代价；`max_slack` 阈值、发送校验和二类停止不变。参考的准入检查与参考窗口缓存见 [trajectory_tracking_visual_guidance.md](trajectory_tracking_visual_guidance.md)。
