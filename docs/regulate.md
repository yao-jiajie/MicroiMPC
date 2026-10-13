# 可停目标镇定（SGR: Stoppable-Goal Regulation）算法规程

## 摘要

本规程阐述 **MicroiMPC** 在点对点运动引导下的核心控制算法——**可停目标镇定**（Stoppable-Goal Regulation, SGR，由 `ReferenceStrategy::kRegulate` 选择）。它是两条参考策略之一，另一条是带时间参考的预测安全滤波，见 [psf.md](psf.md)。
当上层调度系统或视觉感知仅给出单一的远端关节目标构型 $q_g \in \mathbb{R}^n$ 而不提供连续时序参数化轨迹时，算法在每个离散控制窗口（实机标称 $T = 16\,\mathrm{ms}$）内，首先基于加加速度（jerk）物理饱和限制，将目标点**严格非线性投影至当前构型的相空间可停车集合（Rest-Reachable Set）**内，构造无超调的人工平衡设定点 $q^\star$；继而建立包含预测时域常加加速度二次规划（QP）与离散控制屏障函数（CBF），通过末端导数收敛约束 $(v_N, a_N) \to (0, 0)$，实现严格有界、无过冲且局部无碰的连续控制输出。

当激活环境碰撞安全约束时，整套闭环控制架构定义为 **SCM（SGR-CBF-MPC）**。理论背景见 [survey.md](survey.md)，CBF 行与高相对阶分析见 [collision_avoidance_cbf.md](collision_avoidance_cbf.md)。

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

### 3.1 短时域直接跟踪的过冲机制
设当前构型与目标距离较大，机械臂以最大能力加速至巡航速度 $v_{\max}$。此时将速度减至零所需的物理最短刹停时间为：
$$t_{\mathrm{brake}} \approx \frac{v_{\max}}{a_{\max}} + \frac{a_{\max}}{j_{\max}}$$
在 C12A 标准机型上，典型轴参数 $v_{\max} = 2.0\,\mathrm{rad/s}, a_{\max} = 6.0\,\mathrm{rad/s^2}, j_{\max} = 60.0\,\mathrm{rad/s^3}$：
$$t_{\mathrm{brake}} \approx \frac{2.0}{6.0} + \frac{6.0}{60.0} = 0.333 + 0.100 = 0.433\,\mathrm{s}$$

然而实际控制器的离散预测时域仅为 $H = NT = 16 \times 0.016 = 0.256\,\mathrm{s}$。由于 **$H < t_{\mathrm{brake}}$**：
1. 在长度为 $H$ 的局部优化时域内部，二次型误差项 $\|q_k - q_g\|^2$ 占据主导，拉动末端状态向 $q_g$ 靠近；
2. 由于时域末端不足以容纳完整的减速弧段，控制器无法在时域边界规划出足以归零速度的反向减速控制曲线；
3. 滚动优化执行首步后，机械臂可能保留无法在剩余距离内消除的速度和加速度；当目标距离较近时，命令可能越过目标点，并在后续窗口产生反向修正。该机制说明了过冲风险，但具体幅度取决于初始状态、权重和限幅。

该缺陷源于**有限预测时域对高阶积分系统的截断效应**，无法通过调节加权矩阵权重消除。增大 jerk 权重可以让运动整体变慢，但补不上预测时域里缺失的停车过程；若目标方向上还有障碍，提前耗尽的制动余量会迫使 CBF 动用松弛量。解决此问题的途径是改变设定点，即对目标施加相空间可停车集合投影，而不是继续调跟踪权重。

### 3.2 三种「可停性」不能混用

「可停」在本库里指三件不同的事，SGR 只用到第一种：

| 层级 | 含义 | 本库对应 |
| :--- | :--- | :--- |
| 时域内可停的设定点 | 给定当前 $(v_0, a_0)$，在时域 $H$ 内能让速度、加速度都归零的位移区间 | SGR 的 `regulateSetpoint`，$q^\star \in \mathcal{X}_{\mathrm{rest}}(q_0, v_0, a_0, H)$ |
| 参考自带的减速 | 参考本身是带时间的 $(q_r, v_r, a_r, j_r)$，减速段和换向时刻已经排好 | PSF 与 MIR 名义窗口，见 [psf.md](psf.md) |
| 受控不变集 | 预测末端状态是否存在一条无碰撞、有界输入的刹停轨迹 | 理论对照；原来的 `StoppableBackup` 已删除 |

「当前状态存在一条可行的刹停轨迹」不等于「能停在目标点前」。受控不变集只检查无碰撞与执行器有界：冲过 $q_g$ 但没有撞、没有超限，它仍判安全。所以 SGR 的无过冲来自设定点投影，不来自任何刹停校验；PSF 的无过冲来自参考自带的减速。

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
- **目标在可停集外**：设定点被限制在相轨迹边界上，随着机械臂前行，设定点沿可停边界向目标推进；在模型和离散执行条件满足时，可降低短时域过冲风险，但不构成任意场景下的无过冲证明；
- **当前速度背离目标**：若投影会让设定点进一步远离目标，设定点锁在当前位置，先制动；
- **时域内停不住**（`can_stop = false`）：同样优先制动。

区间必须显式计入 jerk 限幅。只用速度、加速度两层约束时，短时域下的集合明显偏大：设定点落在近似集合内，真实 QP 却未必停得住。

### 4.3 滚动执行不是一串独立的静止到静止轨迹

每个窗口都规划一条「从当前运动状态到预测末端静止」的轨迹，但只执行第一窗。下一窗从实际发出的解析末态重新投影、重新求解。整体是一串首尾相接的 to-rest 计划，设定点随运动前推，速度不会在窗与窗之间归零。代价是巡航速度受限：设定点必须一直保持在时域内可停的范围里，时域越短，允许的巡航速度越低。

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
| $w_j$ | $1.0$ | 加加速度幅值的二次正则项，用于减小相邻窗口的解跳变并改善运动平滑性。 |
| $w_{tv}$ | $10.0$ | 预测时域末端速度惩罚项（Terminal Penalty），驱动 $v_N \to 0$。 |
| $w_{ta}$ | $1.0$ | 预测时域末端加速度惩罚项，驱动 $a_N \to 0$。 |
| $w_{\xi}$ | $10^6$ | 控制屏障函数松弛变量的二次惩罚系数，用于增大大松弛量的代价。 |
| $w_{\xi,1}$| $10^3$ | 松弛变量的线性惩罚项；在权重足够大等条件下具有精确罚作用，但有限数值求解不能保证松弛量严格为零。 |

---

## 6. 碰撞安全约束与离散时间控制屏障函数（CBF）

### 6.1 CBF 行（接口）

SGR 与 PSF 共用同一组 CBF 行，推导在 [collision_avoidance_cbf.md](collision_avoidance_cbf.md)。对 SGR 只需要知道三件事：

- 每个活动接触对给出距离 $h_0$ 与梯度 $g = \nabla_q h(q_0)$，预测步上的约束是 $g^\top (q_k - q_0) + \xi_b \ge \cdots$，右端扣掉制动预留裕度 $v_n^2 / (2 a_n)$；
- 另有一条首步衰减行 $h_1 \ge (1-\gamma) h_0$，默认 $\gamma = 0.05$；
- 松弛变量 $\xi_b$ 由第 5 节的二次与线性罚项惩罚；`max_slack` 上升表示软 CBF 约束需要更大的放宽量，应上报并停止或重新设定目标。该量不等于真实穿透深度，也不能单独证明硬约束问题不可行。

启用 CBF 时，这一组合称为 SCM（SGR-CBF-MPC）。

### 6.2 位置、速度、加速度与加加速度的上下界（Kinematic Box Constraints）
对于所有预测点 $k = 1, \dots, N$ 及所有关节自由度 $j = 1, \dots, n$，施加关节运动学硬约束：
$$q_{\min,j} + \Delta q_{\mathrm{chord}} \le q_{k,j} \le q_{\max,j} - \Delta q_{\mathrm{chord}}$$
$$-v_{\max,j} + \Delta v_{\mathrm{chord}} \le v_{k,j} \le v_{\max,j} - \Delta v_{\mathrm{chord}}$$
$$-a_{\max,j} \le a_{k,j} \le a_{\max,j}$$
$$-j_{\max,j} \le w_{k,j} \le j_{\max,j}$$
其中 $\Delta q_{\mathrm{chord}} = \frac{1}{8} a_{\max} T^2$、$\Delta v_{\mathrm{chord}} = \frac{1}{8} j_{\max} T^2$ 为**离散采样弦高裕度（Chord Margin）**，从几何上严格覆盖 16 ms 节点之间 1 ms 连续多项式插补的极值下探。

---

## 7. 实时生成与连续性

### 7.1 滚动窗口执行循环（Receding Horizon Loop）

每个 16 ms 控制周期执行：

1. **状态读取**：从状态估计器取上一窗实际发出的解析末态 $(q_0, v_0, a_0)$，不用伺服反馈；
2. **设定点投影**：计算可停区间 $[\underline{d}, \overline{d}]$，得到本窗的 $q^\star$；目标的 $v, a$ 在 Regulate 下被忽略；
3. **碰撞查询**：CBF 打开时，在当前位形查询 MORA 凸体最近点对，得到距离与梯度；
4. **QP 求解**：装配第 5、6 节的问题，由 `MpcConfig::qp_backend` 选定的后端求解（默认 PIQP，见 [qp_solver_backends.md](qp_solver_backends.md)）；
5. **候选验收**：解码出的解析 $q/v/a/j$ 过物理行检查，越出数值余量则整窗 `kLimitViolation`，不改单个分量；
6. **1 ms 展开**：用首窗常 jerk 三次式生成 16 个 1 ms 位置点，线上的速度、加速度取解析值；
7. **提交**：离线 `computeStep()` 直接提交；柜上 `RealtimeLoop` 先 `prepareStep()`，发送成功后才 `commitStep()`，把 $t = T$ 的解析状态写回状态估计器。

### 7.2 末端收敛

末端不再切到单独的 MIR 收尾轨迹，发送层也不会覆盖 QP 输出。目标进入可停集后 $q^\star = q_g$，终端速度、加速度罚项继续把 $(v_N, a_N)$ 拉向零，QP 自己完成入场。

## 8. 局部性与慢层衔接

绕行需要选择从障碍哪一侧通过，窗口 QP 无法仅凭当前梯度作出这个离散决策。0.2.0 已支持离线 RRT（快速扩展随机树，一种采样式路径规划方法）路点链，再由 `walkViaChain` 沿路点链逐个调用 `setGoal`；在线规划线程和停滞触发重规划尚未实现。整体能力边界见 [README.md](README.md) 的「控制架构设计基石」一节。

不要在实时层注入切向偏置或多种子 $\nabla h$。单层把 $H$ 拉到 2 s 变量上千、求解数十至数百毫秒，而且窗后段线性化失真。缺的是绕行方向的选择，不是把预测时域拉长，也不是再叠一层慢速层的 QP。

规划跑在另一条慢线程，用自己的 Scene clone，通过路点缓存（单生产者、单消费者，只保留最新一帧）送入 via 路点。不要和实时层共用可变环境。见 [threads.md](threads.md)。

**路图是预处理，离线 RRT 一条轨迹不是主控。** 为静态场景铺稀疏路图、作为终端代价或「有没有解」的基准，与在线避障不矛盾。把一次性 RRT 轨迹当主路径，和「只给目标」冲突，环境一变整条就要重新绑定。

若规划层采用序列凸化，应明确硬约束与松弛变量的用途；本设计倾向只在终端加入目标吸引，避免中间点代价持续将路径拉向直线。非凸问题的绕行方向受初值影响，需要比较候选初值，并在执行中保持所选方向。MPPI（路径积分模型预测控制）通常依赖大量并行采样与批量几何查询，当前逐对凸体查询不适合这种计算模式；其候选命令仍需通过实时层的约束验收。

MORA（本项目使用的运动学与碰撞库）已有 RRT-Connect、lazy 校验、shortcut、经验库。粗校验只挡穿墙，浅擦留给实时层 CBF。障碍会动：树会作废，要能重规划。绕行路线类别锁定；失败保持 → 减速 → 告警。终态由上层显式解除。

触发（实时层只读）：连续 $K$ 窗残差不降、安全约束激活或松弛量升高、速度已进入可停车范围 → 标停滞。绕行方向一旦选定，一段时间内不许翻转。

不要用标量速度增益去「补偿」控制柜的跟随特性（旧原型量级 2）。求解器看到的 $v$ 和实机上的不一致，安全约束的论证从这里断。控制柜特性用延迟和制动裕度显式建模。

## 9. 与相关方法

- Zeng 等（ACC 2021）的「目标进每步代价」在开阔空间、低阶模型、时域够制动时成立。这里针对位置命令层、时域短于制动、且带 jerk 盒。

- 设定点对应 Limón 等（Automatica, 2008）的人工平衡。这里的平衡点限定为静止点，投影在优化之外闭式完成。

- 时间最优 静止到静止 可达集是经典结果。旧稿用双积分器外近似；现在把 jerk 限幅范围也写进同一区间。

- 实现上确是「MPC 加 CBF」，但不宜用这个名字指代本模式：文献里的标准写法正是第 3 节论证会过冲的那种。区分性落在设定点上，故称可停目标镇定（SGR），CBF 打开时称 SCM。

- 纯 MPC（不加入限幅安全约束）只适用于轨迹已离线验证的工位。

- 速度级 CLF（控制李雅普诺夫函数）-CBF 形态上「只给目标」，但相对阶不匹配：假定速度可瞬变，失败退路「发零速」在位置流上是 jerk 违规。不借控制律，可留作离线对照基线。详细对比见 [survey.md](survey.md)。

- 零空间与切向滑动：CBF 行激活时，QP 的修正是最小干预，只削减法向分量，切向不受罚，所以目标本身带切向分量时机械臂会沿障碍表面滑动。但正面受阻时，局部一阶信息里没有能减小目标误差的方向，「往哪边绕」是离散决策；6 轴臂上任务零空间与安全零空间的交集只有零，任何避障动作都会改变末端位姿。零空间代价（`NullspaceCostConfig`，实验开关，默认关）只能改善局部滑动，不能替代慢层重规划。推导、定理与实验见 [sgr_nullspace_escape.md](sgr_nullspace_escape.md)。

## 10. 调用入口与代码地图

### 10.1 入口

`ReferenceStrategy::kRegulate` 下，命名目标用 `setGoal(q)`，等价的新入口是 `updateTarget(q)`（目标的 $v, a$ 被忽略）。策略为 `kMir` 时 `setGoal` 等价于 `updateTarget(goal)`，走 PSF；`kExternalWindow` 用 `submitTrackReference(window)`。笛卡尔位姿先 MORA 逆解，再给关节目标。

```text
configure(cfg)
    │
    └─ setGoal(q)     越界当场拒绝，原目标不动
```

- `configure()` 之前 `setGoal` 可以：先记下，配置后生效。
- 没有 `setGoal` 就 `computeStep()`，返回 `kSessionNotReady`。
- `reference()` 里是本窗跟踪目标：SGR 开时是可停设定点，关时是未截断的 $q_g$。不是时间轴。

### 10.2 不是引导的东西

| 名字                            | 实际是什么                                                                   |
| ------------------------------- | ---------------------------------------------------------------------------- |
| `WorkspacePlanner`            | 离线评起点→终点直线，穿障拒绝                                               |
| `mirPlan` / `mirPlanStates` | 只排时间（路点 q/v/a 固定不变）：离线时间参数化与对照基准，不进每窗 QP |
| MORA IK                         | 笛卡尔 → 关节，发生在 `setGoal` 之前                                      |

### 10.3 代码地图

| 路径 | 内容 |
| ------------------------------------------ | ----------------------------- |
| `src/reference/regulate_setpoint.cpp` | 可停区间与$q^\star$ |
| `include/microi_mpc/mpc/mpc_config.h` | 权重与求解器容差 |
| `src/mpc/mpc_solver.cpp` | 基函数、$P,A$、按限幅范围裁剪、CBF 行 |
| `src/mpc/clarabel_solver.cpp` / `piqp_solver.cpp` / `osqp_solver.cpp` | 三个 QP 后端 |
| `src/cbf/cbf_constraint_builder.cpp` | 制动裕度、截行 |
| `src/runtime/microi_mpc.cpp` | `setGoal` / `updateTarget` / `computeStep` |
| `src/runtime/realtime_loop.cpp` | 1 ms 填充、prepare/commit、发送校验 |
| `tests/test_regulate_setpoint.cpp` | 可停区间单测 |

示例入口：

| 入口                                           | 说明                           |
| ---------------------------------------------- | ------------------------------ |
| `example/regulate_realtime.cpp`              | 实机 16×1 ms                  |
| `example/python/realtime.py --strategy regulate` | 预演后上实机                   |
| `example/python/dynamic_obstacle_cbf.py`     | 固定拓扑动态障碍闭环与 MORA 点动 |
| `example/python/teach_pendant.py`            | 示教器记关节（不是引导）       |

## 11. SGR 与 PSF 的关系

SGR 可以看成 PSF 的静止特例：参考窗口取 $\{q_{r,k} \equiv q^\star\}$、$v_r = a_r = j_r = 0$，再加静止终端。PSF 把参考换成带时间的状态序列 $(q_r, v_r, a_r, j_r)$，代价里加上速度、加速度、jerk 的前馈偏差项，终端跟踪参考而不是强制 $(v_N, a_N) \to 0$。两者在 `MPCSolver` 里由 `ReferenceMode::{Regulate, PSF}` 区分；CBF 行、四阶限幅盒、松弛量、候选验收与 1 ms 填充完全共用。

| | SGR | PSF |
| --- | --- | --- |
| 选择 | `ReferenceStrategy::kRegulate` | `kMir` 或 `kExternalWindow` |
| 输入 | 目标位置 $q_g$ | 目标 $(q, v, a)$，MIR 同步生成 $N+1$ 个参考点；或外部窗口 |
| 无过冲来自 | 可停设定点投影 | 参考自带的减速 |
| 终端 | $(v_N, a_N) \to 0$ | 跟踪参考末态，可以非零 |
| 巡航速度 | 受时域内可停的范围限制 | 由参考决定 |

运行时是无状态的：没有执行状态机，也没有逐窗刹停否决（原来的 `StoppableBackup` 与 Fallback 已删除）。PSF 的参考缺失或过期（只在 `stale_after_s > 0` 时判过期）时，运行时用本节的可停设定点把当前 command 保持在原地，这是 SGR 在 PSF 里唯一的角色。

安全边界不因策略变化：CBF 只约束预测 command，参考只进代价；`max_slack` 阈值、发送校验和二类停止不变。PSF 的参考生成、校验和时序见 [psf.md](psf.md)。
