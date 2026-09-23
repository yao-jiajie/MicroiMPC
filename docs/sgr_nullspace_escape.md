# 构型空间零空间流形分析与切向避障机制研究

## 摘要

本专题研究深入探讨 **MicroiMPC** 在反应式避障中的流形正交投影与零空间控制机制：
1. **当前 SGR 控制内核是否具备零空间自运动避障能力？**
2. **在控制屏障函数（CBF）约束的切向超平面上，零空间投影的微分代数结构是什么，存在哪些控制量注入途径？**
3. **在非冗余机械臂（标准 6 自由度 JBT C12A）上，为何任何形式的局部切向逃逸偏置都会不可避免地退化为对全局同伦路线的伪启发式猜测？**

实测数据见 [experiments.md](experiments.md) §7，数学结论支撑了本库架构准则：“实时层专注于局部动力学安全，全局绕行同伦决策严格交由上层拓扑规划器”。

> **现状与历史（2026-09）**
>
> - **现状**：代码里只保留一个次级代价机制 `mpc::NullspaceCostConfig`（§5、§6.2），实现在 `src/mpc/mpc_solver.cpp`，默认关闭，只作研究接口；6 轴 C12A 上没有实测收益。对照程序：`example/nullspace_escape_experiment.cpp`、`example/nullspace_finite_obstacle.cpp`。
> - **历史**：设定点偏置（bias）机制曾实现，实测有害，已删除（§3.1、§6.1）。§4.1 的速度级代价注入从未实现。
> - SGR 本身的推导见 [regulate.md](regulate.md)；松弛量与 CBF 行的关系见 [collision_avoidance_cbf.md](collision_avoidance_cbf.md) §5.3。

---

## 1. 核心理论结论速览

1. **SGR 控制内核具备被动切向滑动能力，但不存在主动零空间逃逸**：
   当安全约束处于活动集（Active Set）时，QP 求解器的最优修正属于**最小范数干预（Minimal-Intervention Principle）**——优化器仅在几何法向负梯度方向削减分量，切向子空间速度不受惩罚。若上层追踪目标自身蕴含切向分量，机械臂将自然沿障碍物表面产生滑动。
2. **局部避障的本质瓶颈在于离散拓扑决策，而非零空间自由度匮乏**：
   在正面完全受阻的强非凸阻挡场景中，局部一阶零空间不包含任何能够减小目标误差的下降方向。沿切向绕过有限障碍在运动学上可行，但“向左绕还是向右绕”属于构型空间的非凸离散决策。强行在实时层引入局部梯度偏置，极易诱发极限环振荡或陷入局部虚假极小点。
3. **6 自由度机械臂任务零空间与安全零空间的空交集**：
   在 7 自由度及以上冗余臂中，存在既不改变末端任务位姿、又能驱使肘部避障的零空间自运动（$\ker J_{\mathrm{task}} \cap \ker J_{\mathrm{cbf}} \neq \{0\}$）；而在 6 自由度机械臂上，两者的交集严格为零空间退化点 $\{0\}$。任何关节避障动作必然引起末端任务位姿的强耦合偏移。

---

## 2. 微分流形正交投影与零空间代数结构

设机械臂关节构型空间自由度为 $n$（标准机型 $n=6$）。几何接触对在构型空间中的带符号欧氏距离为 $h(q)$，法向约束梯度定义为：
$$g \triangleq \nabla_q h(q) = J_v(q)^\top \hat{n} \in \mathbb{R}^n$$

### 2.1 无权正交投影算子
在欧几里得度量下，构型空间切空间发生直和正交分解：
$$\mathbb{R}^n = \operatorname{span}\{g\} \oplus \ker g^\top$$

定义作用于关节速度或位移增量的无权正交投影矩阵 $P \in \mathbb{R}^{n \times n}$：
$$P = I_n - \frac{g g^\top}{g^\top g}$$

该算子具备对称幂等性（Symmetric & Idempotent）：
$$P^\top = P, \quad P^2 = P, \quad \operatorname{Im}(P) = \ker g^\top, \quad g^\top P = 0$$

任意关节速度向量 $\dot{q} \in \mathbb{R}^n$ 可严格正交分解为：
$$\dot{q} = \dot{q}_\parallel + \dot{q}_\perp = \underbrace{\frac{g (g^\top \dot{q})}{g^\top g}}_{\text{法向穿透/远离分量}} + \underbrace{P \dot{q}}_{\text{切向等间隙滑移分量}}$$

- **法向分量 $\dot{q}_\parallel$**：唯一决定距离时间变化率的大小，$\dot{h} = g^\top \dot{q} = g^\top \dot{q}_\parallel$；
- **切向分量 $\dot{q}_\perp$**：在几何一阶近似下一阶距离变分为零，即 $\left. \frac{d}{dt} h(q + \tau \dot{q}_\perp) \right|_{\tau=0} = 0$。

### 2.2 零空间子空间的物理组成
$$\ker g^\top = \underbrace{\ker J_v}_{\text{不动最近点自运动子空间}} \oplus \underbrace{\{ \dot{q} \mid J_v \dot{q} \perp \hat{n}, \; J_v \dot{q} \neq 0 \}}_{\text{三维笛卡尔切向滑动子空间}}$$

- $\dim(\ker g^\top) = n - 1$（6 轴机械臂为 5 维）；
- 雅可比矩阵 $J_v(q) \in \mathbb{R}^{3 \times n}$ 的秩至多为 3。对于近端连杆的碰撞接触，雅可比具有高度结构稀疏性（远端未动连杆对应的雅可比列全为零），远端关节天然构成零空间的自由基底。

---

## 3. 实时优化中零空间控制量的注入途径与批判分析

理论上存在三类向控制优化器注入零空间逃逸趋势的途径：

```text
  【途径 1：设定点预加零空间偏置】
  q_goal_mod = q_goal + κ * P * (q_pref - q_goal)
  • 评价：【已被实验证伪并彻底废弃】。逐轴可停车集合投影会破坏正交性，且导致末端严重脱轨。

  【途径 2：目标函数代价各向异性投影】
  J_ns = w_ns * || P * (q - q_pref) ||^2
  • 评价：引入虚假局部极小值，使 QP 的 Hessian 矩阵稠密化，增加 18% 求解时间，到达率无改善。

  【途径 3：双层任务优先级零空间投影】
  w = w_cbf + P_cbf * w_task
  • 评价：在 6 自由度非冗余构型下，与底层物理限幅盒产生强冲突，诱发不可行解。
```

### 3.1 设定点预偏置方案的失效机理（已废弃）
早期曾尝试将期望构型在设定点生成前投影：$\tilde{q}_g = q_g + \kappa P(q_{\mathrm{pref}} - q_g)$。
实测表明该机制具有破坏性副作用：
1. **正交性破坏**：经过非线性可停车集合饱和算子 $\mathrm{sat}_{[\underline{d}, \overline{d}]}(\cdot)$ 后，关节逐轴截断导致输出不再正交于 $g$，引入了未受控的法向违规位移；
2. **虚假偏置引入**：在正面阻挡测试中，偏置项强行将目标拉向侧面，诱发设定点在相邻周期发生 $80 \sim 90\,\mathrm{mrad}$ 的剧烈跳跃，最终触发底层急停。该接口（`NullspaceEscapeConfig`）已从代码库中永久移除。

---

## 4. 架构定论与演进准则

1. **6 轴工业机械臂切向避障的物理本质**：
   在无多余运动学冗余度的机型上，任何试图规避障碍的切向滑动，都必须以牺牲末端任务跟踪精度为代价。
2. **确定性工程分工**：
   MicroiMPC 实时控制内核维持**纯净的无偏置二次规划结构**：
   - 依赖 CBF 法向半空间约束实现物理临界的无碰刹停；
   - 依赖目标函数二次型跟踪实现自然而平滑的被动切向滑行；
   - 遭遇不可通行的死锁障碍时，依赖停滞检测（`stalled`）向调度层报警，由异步规划器通过 RRT-Connect 算法重新求解全局同伦路线。这一原则确保了控制系统的数学简洁性与工业可验证性。

```text
零空间逃逸率的四个注入点：

① 实时层 QP 代价注入（4.1）   不做（AGENTS 硬规则 + 论证）
② 有界次级 cost（4.2）       实时层 QP 内半正定（PSD）项，默认关、实测无收益
③ IK（逆运动学）冗余解析（4.3）  慢速层：q_goal 里选偏好配置     ──► setGoal
④ RRT 余量代价（4.4）       慢速层：路点几何远离障碍            ──► 路点链
```

### 4.1 实时层 QP 代价注入（速度级偏置）——排除

把逃逸率放进代价：$J \mathrel{+}= -\alpha\, g^\top x$（线性吸引）或 $-\alpha(g^\top x - b)$（活跃时吸引），或对切向方向的二次吸引 $-\alpha(x^\top t)^2$（$t \in \ker g^\top$ 由启发式选）。排除理由：

1. **绕行路线类别决策被塞进局部代价**：方向由"哪一对最近"决定，即由当前位形决定——"多种子 $\nabla h$"的变体。
2. **方向相反的安全约束行互相吸引 → 抖动**：$g_1^\top g_2 < 0$ 时线性吸引沿 $g_1$ 推、再沿 $g_2$ 拉，逐窗翻转。
3. **安全约束从约束变成目标**："安全约束只保证不撞、不保证到达"的分层语义被破坏，`max_slack` 停机判据失去含义。
4. **投影器逐窗跳变**：$g$ 每窗随见证对变化，jerk 决策的输入逐窗跳。
5. **CBF 保证稀释**：硬约束行仍在，但 ADMM（交替方向乘子法，一种优化求解方法）把硬约束行当软约束行处理的误差路径变多。

### 4.2 有界次级 cost——受控实验参数（已实现，§6.2）

SGR 设定点不变，QP 代价加入有界切向半正定项（`NullspaceCostConfig`）；公式、gain 语义与实验数据见 §6.2。6 轴实验未观察到收益，见 [experiments.md](experiments.md) §7，仅保留为研究接口。

### 4.3 停到终点 / IK 冗余解析——慢速层正确入口

$$
q = q_0 + J_t^\dagger\big(p_{des} - f(q_0)\big) + \big(I - J_t^\dagger J_t\big)\,\nabla_q \varphi(q)
$$

$\varphi$ 为次要判据：可操作度、关节居中、或净空 $\varphi(q) = \sum_i w_i h_i(q)$（把逃逸率变成配置选择，而不是速度指令）。对应产品入口是 MORA IK 的冗余解析 / 臂角参数化（`ComputeIKWithOrientationConstraint` 一族 + 未来 7 轴 arm-angle 接口），种子仍取当前 command。解出的 $q_{goal}$ 直接进 `setGoal`，实时层完全不用改；$\varphi$ 里可以用昂贵的 FK（正运动学）/距离查询，不进 16 ms 窗。

### 4.4 规划器余量代价——RRT 路点上的逃逸

`RrtPlanner` 的节点代价（已有 `maximum_allowable_node_cost` 接口）加净空项：

$$
c(q) = w_1\,\|q - q_{goal}\| + w_2\,\psi\!\big(d(q)\big),
\qquad
\psi(d) = \max\big(0,\; d_{ref} - d\big),
$$

或采样侧偏置（informed 采样 / `joint_weight` 抬高冗余轴）。产出仍是关节路点链，经 `walkViaChain` 沿路点链逐个投给实时层——RRT 本来就在整个 $N$ 维空间采样，零空间逃逸只是"多采、优选远离障碍的配置"，是 0.2.0 已实现架构的直系延伸。

### 4.5 先做诊断，不做控制改动

建议的纯测量量（窗末算，不改变 QP；当前实现只实现了后两个）：

| 量 | 定义 | 看什么 |
| --- | --- | --- |
| 正交占比 | $\rho = \|\Delta q_\perp\|/\|\Delta q\|$（$g$ 用窗首行） | 安全约束活跃时 QP 实际用了多少零空间 |
| 投影器跳变 | $\delta_P = \|P_k - P_{k-1}\|_F$ | 见证对切换的剧烈程度；决定 $\kappa$ 该不该开 |
| 逃逸余量 | $s = g^\top\Delta q - b$ | 逐窗安全余量分布；$s<0$ 的窗就是动用松弛量换取可行性的窗 |

## 5. 纯 cost 方案：完整推导

把"零空间项 + CBF 项全放代价"推导到底。两条主定理：**零影响定理**（5.3）与 **epigraph 等价定理**（5.4）。记号：$x$ 为窗位移（与 jerk 决策线性相关 $x = Bw + c$），$r$ 为窗参考位移，$g$ 为窗首安全约束梯度，$b = \gamma h(q_0) + \varepsilon + \text{margin}$。

### 5.1 问题形式

$$
\min_{x}\quad
\underbrace{\tfrac12\|x - r\|_W^2}_{\text{跟踪}}
+ \underbrace{\tfrac{w_{ns}}{2}\|P(x - v)\|_W^2}_{\text{零空间次要任务}}
+ \underbrace{\rho_1 s + \tfrac{\rho_2}{2}s^2}_{\text{CBF 惩罚}}
$$

$$
\text{s.t.}\quad s \ge b - g^\top x,\quad s \ge 0,\quad \text{盒约束（推导中省略，不影响结论）}
$$

$\|y\|_W^2 = y^\top W y$；$v$ 是零空间偏好（偏好位形方向或切向滑方向）。

### 5.2 引理：两个投影器的代数事实

无权投影 $P$：对称幂等，$\operatorname{Im} P = \ker g^\top$（证：$Px = x \iff \frac{g\,g^\top x}{g^\top g} = 0 \iff g^\top x = 0$），且 $g^\top P = (Pg)^\top = 0$——**投影后的量在安全约束方向上分量为零**。加权投影 $P_W$：$P_W g = 0$，但 $\operatorname{Im} P_W \subsetneq \ker g^\top$ 且 $g^\top P_W \neq 0$（§2.2 警告的代数根源）。

### 5.3 主定理：零空间代价对最优逃逸率的影响为零的充要条件

拉格朗日量（约束写作 $b - g^\top x - s \le 0$、$s \ge 0$，乘子 $\lambda, \mu \ge 0$）：

$$
L = \tfrac12\|x-r\|_W^2 + \tfrac{w_{ns}}2\|P(x-v)\|_W^2 + \rho_1 s + \tfrac{\rho_2}2 s^2 + \lambda\,(b - g^\top x - s) - \mu s
$$

对 $x$ 求稳：$W(x - r) + w_{ns}\,\underbrace{P^\top W P\,(x - v)}_{= \nabla_x J_{ns}} - \lambda g = 0$。关键一步：**左乘 $g^\top W^{-1}$**（沿对偶方向 $W^{-1}g$ 取分量，即逃逸率的梯度方向）：

$$
g^\top(x - r) + w_{ns}\,\underbrace{g^\top W^{-1} P^\top W P\,(x-v)}_{\text{泄漏项}} - \lambda\,g^\top W^{-1}g = 0
$$

泄漏项 $= (P W^{-1} g)^\top\, W P(x-v)$（$P$ 对称）。零条件：$P\,W^{-1}g = W^{-1}g - \frac{g\,(g^\top W^{-1}g)}{g^\top g} = 0 \iff W^{-1}g \parallel g \iff g$ 是 $W$ 的特征向量。

> **零影响定理。** 零空间代价 $J_{ns} = \frac{w_{ns}}{2}\|P(x-v)\|_W^2$ 对最优逃逸率 $g^\top x$ 无影响的充要条件是 $g$ 为跟踪度量 $W$ 的特征向量；一般 $W$ 下它以 $\|PW^{-1}g\|$ 的规模泄漏。用 $P_W$ 或配错范数都必然泄漏。

特例 $W = wI$（**本库正是如此**：`weight_tracking` 是标量 $\times I$）：

$$
\nabla_x J_{ns} = w_{ns} w\,P(x-v),
\qquad
g^\top \nabla_x J_{ns} = w_{ns} w\,\underbrace{g^\top P}_{=0}(x-v) = 0
$$

KKT 左乘 $g^\top$ 后零空间项整个消失：

$$
\boxed{\,g^\top x = g^\top r + \lambda\,g^\top W^{-1}g\,}
$$

最优逃逸率由 $(r, \lambda, g, W)$ 完全决定——**$w_{ns}$ 与偏好 $v$ 不出现**；它们只把解在水平超平面 $\{x : g^\top x = \text{const}\}$ 内重新分配，$\lambda$ 只由安全约束 + 跟踪决定。

显式解（$W = wI$）：求稳方程为 $(I + w_{ns}P)\,x = r + \tfrac{\lambda}{w}g + w_{ns}Pv$，用 $(I + aP)^{-1} = I - \tfrac{a}{1+a}P$（幂等性验证）以及 $Pg = 0$：

$$
\boxed{x = r + \tfrac{\lambda}{w}\,g + \alpha\,P(v - r),\qquad \alpha = \frac{w_{ns}}{1 + w_{ns}}}
$$

检验 $g^\top x = g^\top r + \tfrac{\lambda}{w}g^\top g$ ✓。极限：$w_{ns}\to\infty$（$\alpha\to 1$）时零空间任务完全接手 $P$ 分量，逃逸率完全不变；$w_{ns}\to 0$ 回到纯跟踪解。$v$ 的 $g$ 分量在进入 $P$ 的瞬间被消去——**偏好对安全约束方向没有任何影响**，这是零空间成本的全部安全性来源。

**定理边界。** 零影响定理适用于**单行、无额外耦合约束**的简化模型。真实 MPC（模型预测控制）有多条安全约束行、逐轴限幅、跨时间动力学与终端项：不能因为 `weight_tracking` 是标量，就推出次级 cost 对**实际命令的逃逸率和松弛量零影响**。任何此类机制都要验证实际命令（含 1 ms 填充与限幅之后），而不是只验证投影代数。

### 5.4 次定理：代价里的 CBF 惩罚 = 硬约束行 + 松弛量变量（epigraph 等价）

对固定 $x$，关于 $s$ 的最小化：

$$
\min_{s \ge \max(0,\,v)}\ \rho_1 s + \tfrac{\rho_2}{2}s^2,\qquad v = b - g^\top x
$$

目标在 $s^* = -\rho_1/\rho_2 < 0$ 处取无约束最小，可行集 $[\max(0,v), \infty) \subset (-\rho_1/\rho_2, \infty)$，目标在该区间单调增，故约束最小在左边界：

$$
\boxed{s^* = \max(0,\, b - g^\top x)}
$$

即 hinge $\rho_1\max(0,v) + \tfrac{\rho_2}{2}\max(0,v)^2$ 与"硬约束行 $g^\top x \ge b - s$，$s\ge0$，代价 $\rho_1 s + \tfrac{\rho_2}{2}s^2$"是**逐点同一个最优化问题**。OSQP（本库使用的二次规划求解器）只能解后者（线性约束 + 二次代价），所以**"把 CBF 写进 cost"的实现最终必然会带一个松弛量变量**——这就是本库 `CbfConfig::slack_weight_linear/quadratic` 的数学身份。纯 cost 版与现状的差别只剩：读不到显式 $s$ 做诊断、加不了 $s \le s_{\max}$ 硬限制。

**均衡违约（三段结构）。** $W = I$、$w_{ns} = 0$ 时 $x = r + \lambda g$（沿 $+g$ 逃逸）。$s>0$ 时 $\mu=0$，对 $s$ 的稳性给 $\lambda = \rho_1 + \rho_2 s$。记未受约束的违约 $v_0 = b - g^\top r$，逐段解 KKT：

| 区域 | 条件 | 解 |
| --- | --- | --- |
| 未激活 | $v_0 \le 0$ | $\lambda = 0$，$x = r$，$s = 0$，$\mu = \rho_1$ |
| **精确惩罚区** | $0 < v_0 \le \rho_1\|g\|^2$ | $s = 0$，$\lambda = v_0/\|g\|^2$，$x = r + \tfrac{v_0}{\|g\|^2}g$：安全约束**严格满足**（$g^\top x = b$） |
| 溢出区 | $v_0 > \rho_1\|g\|^2$ | $s^* = \dfrac{v_0 - \rho_1\|g\|^2}{1 + \rho_2\|g\|^2}$，$\lambda = \rho_1 + \rho_2 s^*$ |

三个结构结论：

1. **$\rho_1$ 是精确惩罚容量**：只要违约需要的对偶 $\lambda = v_0/\|g\|^2$ 不超过 $\rho_1$，L1 项就把安全约束当硬约束**精确满足**（中间区域 $s=0$ 且行取等）。这不是死区——不是"忽略小违约"，而是"小违约零成本修复"。$\rho_1$ 太小才进入溢出区，违约按斜率 $1/(1+\rho_2\|g\|^2)$ 增长。

2. **$\rho_2$ 无上界、无奇点**（分母 $1+\rho_2\|g\|^2$ 恒正）：$\rho_2\to\infty$ 时 $s\to 0$、$\lambda \to v_0/\|g\|^2$，逐点收敛到硬约束行解；实际只受条件数限制（Hessian 里 $\rho_2$ 相对跟踪权过大时 OSQP 变慢——本库调参实测与此一致）。**保留硬约束行的理由因此是前向不变性证明与诊断（$s$ 可读、可限制），不是数值稳定性。**

3. **提前刹不来自惩罚形状，来自 $b$**：$b = \gamma h(q_0) + \text{margin} > 0$ 每窗都为正，等于把"撞线"的定义提前到当前 $h$ 的衰减线上；惩罚项只决定修复的容量（$\rho_1$）与溢出后的刚度（$\rho_2$）。若想要代价形状本身提供光滑的提前施压，用 softplus：

$$
J_{cbf} = \frac{\rho}{\beta}\log\big(1 + e^{\beta(b - g^\top x)}\big),\qquad
\nabla_x J_{cbf} = -\rho\,\sigma\big(\beta(b - g^\top x)\big)\,g
$$

$\sigma$ 为 sigmoid：在 $v = 0$ 附近宽度 $1/\beta$ 内连续施压，无拐角、无分段，但 Hessian $\rho\beta\sigma(1-\sigma)gg^\top$ 依赖 $x$——不是二次型，OSQP 里只能逐窗线性化（SCP）或用分段线性近似，故只作对照参考，不进 QP。

### 5.5 合体与逐窗实现

纯 cost 方案（$W = wI$，$w = w_{track}$；单活跃行，$v_0 > \rho_1\|g\|^2$）的闭式解：

$$
\boxed{x = r + \tfrac{\lambda}{w}\,g + \alpha\,P(v - r)},
\qquad
\lambda = \rho_1 + \rho_2 s,\quad
s = \frac{v_0 - \rho_1\|g\|^2}{1 + \rho_2\|g\|^2},\quad
\alpha = \tfrac{w_{ns}}{1 + w_{ns}}
$$

实现逐窗只需：用窗首 $g$ 算 $P$（一次秩 1 更新）、Hessian 增项 $w_{ns}P^\top W P$（$W$ 标量时 $= w_{ns}w_{track}P$，秩 $N-1$）、松弛量约束行照旧。约束与不变量全部不动：盒约束（位置、速度、加速度、jerk 的限幅范围）、jerk 限幅、可停车设定点、`max_slack` 停机判据。**唯一新增自由度是 $\alpha$ 在零空间里的分配，且它被证明不影响逃逸率。**

### 5.6 与裁决的衔接

- 5.3 的零影响定理把"零空间代价安全"从口号变成条件：**投影必须用 $P$（无权、全零空间），跟踪度量须使 $g$ 为其特征向量（本库标量 `weight_tracking` 天然满足）**。这也是 §3.1 用 $P$ 不用 $P_W$ 的原因。
- 5.4 证明"纯 cost 的 CBF"就是去掉 $s_{\max}$ 限制的现状，等价性逐点成立；保留硬约束行的理由是前向不变性与诊断，数值上两者同病。
- 即便全在 cost 上，4.1 的排除结论不变：$-\alpha g^\top x$ 线性吸引项依然把绕行路线类别决策塞进局部代价，零影响定理不适用（它不经过 $P$）。

## 6. 现状实现与实验数据

唯一保留的实验参数是 **cost**（`mpc::NullspaceCostConfig`：`mpc_solver.cpp` 里的 Hessian 稠密化 + 逐窗 P 更新），默认关。`example/nullspace_escape_experiment.cpp` / `nullspace_finite_obstacle.cpp` 做对照；诊断量经 `ControlStepResult` / Python 绑定暴露。曾实现过的 bias 机制已删除，教训见下。

### 6.1 已删除的 bias 机制与它的教训

基于可停点镇定的偏置（`q_{goal} \to q_{goal} + gain\cdot P(q_{pref}-q_{goal})` 再经过 `regulateSetpoint`）曾实现并测试，结论是有害，已从库中删除，数据见 [experiments.md](experiments.md) §7.1。它留下三条设计约束：

1. **小 gain ≠ 低通**：gain 只缩小幅度，没有时间记忆，无法过滤投影方向的高频切换（见证对每窗跳时 $P\delta$ 方向照样逐窗跳）。

2. **$g^\top bias = 0$ 不等于最终控制不影响安全约束**：管线是 $q_g \to q_g + b \to R(q,v,q_g+b) \to QP$，$R$ 为逐轴可停投影；QP 实际收到的参考变化 $\Delta q_s = R(q,v,q_g+b) - R(q,v,q_g)$ 一般有 $g^\top\Delta q_s \neq 0$——各轴独立限幅破坏跨轴比例。反例：$g=(1,1)$、$b=(0.2,-0.2)$、原参考 $(0.9,0)$、盒 $[-1,1]$：限幅后得到 $(1,-0.2)$，实际变化法向分量 $-0.1$。测到的正交残差只证明投影函数正确，不证明经过 SGR、QP、限幅后的命令仍正交。

3. **固定远端目标无自动避让**：偏置持续存在时原目标未必还是闭环平衡点，开关切换会来回拉扯——不是调小 gain 能解决的。

### 6.2 cost 机制：保留原始 SGR 设定点 + 受限凸次级代价

```text
q_s = R(q, v, q_g) 不变，
J = J_SGR + (beta/2) Σ_k || P_G (q_k - q_0) - d_perp,k ||^2
```

$G$ 为本窗强制 CBF 约束行的梯度堆叠，$P_G = I - G^\dagger G$（公共零空间投影）；$d_{\perp,k} = k\cdot d_\perp$，$d_\perp$ 是 `P_G(q_{pref}-q_0)` 按 `tangent_step_rad` 限幅的有界切向步。CBF 约束行、动力学限幅、松弛量阈值全都不动；代价是半正定（PSD）二次项，QP 保持凸。实现要点（`mpc_solver.cpp`）：

- 稠密 6×6 耦合块**在构造时以结构零预留**（窗口对 × 关节对，共 $\sum_k \tfrac{k(k+1)}2\cdot 36$ 个上三角槽位），逐窗改写数值、`updateMatrixValues(&P, &A)`——P 每窗变化迫使 OSQP 每窗重新分解（内点法后端本来就每窗分解）。

- 无强制行 / gain=0 / 预算=0 时整项写零（含与跟踪模式重叠的槽位写回 `base` 常值），等于不存在。

- **避让**：按当前窗设定点与命令的距离线性淡出（`yield_band_rad`），临近到达时偏好逐渐减弱，由跟踪目标主导。

- 已知代价：公共零空间可能过于保守（行多时 $P_G$ 接近 0）；行集/秩切换使投影器不连续；方向来源问题依旧（`preferred_position_rad` 的需求没有消失）。

与 bias 的本质区别（这正是保留 cost、删除 bias 的结构理由）：bias 把次要偏好变成了 SGR 的主目标（先改目标、再逐轴限幅，语义混乱）；cost 里 SGR 仍面对真实目标，次级运动在 QP 内与实际动力学共同分配。加权求和不是严格任务优先级——偏好仍可能增加终点误差和松弛量，这是它靠近目标必须避让的原因。

### 6.3 实验结论

数据表只在 [experiments.md](experiments.md) §7 保留一份，这里只记读法。

**正面阻挡**（park→load 直线深穿机器框架约 37 mm，16 ms × 16、5 mm 安全距离，方向来源取关节限幅范围中心，不提供 RRT 路点，`max_slack > 1 mm` 立即停止；§7.1）：cost 的设定点跳变与 baseline 相同、β=50 时跨窗 jerk 同量级（比已删除的 bias 干净），但 Hessian 稠密化让 solve mean +18%（max 4.07 ms，仍在 16 ms 窗内）；cost β=500 沿墙切向滑了 150 窗（min h 14.46→14.85 mm，确实远离墙）但进度更差（19.4%）——**切向滑发生了，方向没人选**。

**有限障碍实验**：将有限箱放在一条原本无阻挡的直线路径上，并扫描 7 个偏好方向。无次级代价的基线均能到达目标，说明被动切向运动已经覆盖该场景；加入次级代价后的结果与基线相当，没有可重复收益（experiments §7.2）。

**结论：单个正面阻挡实验不能证明切向绕行数学上无解，只能证明实时层机制不会自己选绕行方向。** 默认保持关闭；到达能力由 RRT 提供绕行方向。下一步有价值的 A/B 应使用相同方向来源、相同运动预算、相同安全阈值和完整 `RealtimeLoop`，同时比较到达率、1 ms 净空、松弛量、跨窗 jerk、目标跳变和计算耗时。

## 7. 结论

- **SGR 现状不实现主动零空间逃逸，且 6 轴上也不该实现**：设定点级 bias 已实测有害并删除（§6.1）；其余注入点（3.2/3.3）是实时层代价注入，同样排除。

- **cost（6.2）是保留的实验路线**：SGR 面对真实目标、次级运动与动力学在 QP 内共同分配、PSD 保持凸性；代价是 Hessian 稠密化（实测 solve mean +18%，仍在 16 ms 窗内）与方向来源问题依旧。实测无收益（§6.3），保留只作研究接口。

- **避障的瓶颈不是零空间利用率，是绕行方向决策**：被动切向滑已经满负荷，缺的是"往哪条切向/哪一侧"的离散决策——归慢速层（`RrtPlanner` 路点链 + 未来规划线程）。单个正面阻挡实验的失败不能证明切向绕行数学上无解。

- 冗余臂（7 轴）是主动零空间机制作为受控实验的唯一正当场景（任务零空间与安全约束零空间有交集）；与现状 6 轴无关。

- 与既有结论一致："实时层不加切向偏置"（[regulate.md](regulate.md) §8、[survey.md](survey.md) §4、AGENTS 硬规则）。
