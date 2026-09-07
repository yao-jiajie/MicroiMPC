# SGR 与零空间逃逸：问题、机制、推导、现状实现

本文是零空间逃逸的单一入口，回答三个问题：① 现在的 SGR（可停目标镇定）能不能实现零空间逃逸、把避障做得更好？② 零空间逃逸的数学机制是什么、有哪些注入点、各自的取舍？③ 本库现状实现的零空间设定点偏置（`NullspaceEscapeConfig`）是什么、测出了什么。

结论先行：

- **SGR 现状有被动零空间行为、没有主动逃逸**：屏障激活时 QP 的修正是最小干预（只削法向、切向照走）；任何主动零空间利用在 6 轴上都会退化为绕行偏置（同伦注入），属被排除项。
- **避障的瓶颈不是零空间利用率，是换边**：零空间逃逸只对"旁边有缝"有效（而旁边有缝时被动切向滑已经在走），对"前面有墙"数学上无解。真正缺的是慢层的一次离散换边决策。
- **现状实现**（`NullspaceEscapeConfig`，默认关）是 §3.1 设定点偏置的落地：零影响定理保证它对逃逸率一阶无感，实验数据（experiments.md §19）证明 6 轴正面阻挡场景无安全收益——默认保持关闭，到达能力仍由 RRT 换边提供。

记号：$N$ 轴臂（产品 $N=6$；7 轴冗余为假想目标），$g \triangleq \nabla_q h = J_v^\top \hat n \in \mathbb R^N$，$P = I - gg^\top/g^\top g$。

## 1. SGR 三件套与零空间现状

| 件 | 公式 / 行为 | 与零空间的关系 |
| --- | --- | --- |
| 可停设定点 | $q_s = \text{regulateSetpoint}(q, v, q_{goal})$：逐轴把目标投进 jerk 可停区间；速度反指时锁在 $q$ | **逐轴、无跨轴结构**——投影不知道任何方向信息 |
| 窗 QP | $\min \tfrac12\|x - q_s\|_W^2 + \tfrac{w_j}{2}\|\cdot\|^2 + \text{终端}(v_N,a_N)\to 0$，决策 = 每窗常 jerk | 跟踪 + 正则 + 终端**全部各向同性**（标量权） |
| CBF 硬行 | $g^\top x \ge b = \gamma h(q_0) + \varepsilon + \text{margin}$，slack 惩罚 | 唯一的方向信息，且只作为**约束**出现 |

### 1.1 被动零空间：屏障激活时 QP 的修正是最小干预

单活跃行、标量 $W = wI$ 时（§5.4 的精确惩罚区），窗解是

$$
x = r + \lambda g,\qquad \lambda = v_0/\|g\|^2,\qquad v_0 = b - g^\top r
$$

即：跟踪想要的位移 $r$ 里，**只有 $g$ 方向的分量被削掉补齐**（法向退），零空间分量 $P r$ **原样通过**。所以现状里切向滑、远端关节运动这些零空间运动本来就发生——只要跟踪本身想要它们：

> **SGR 的被动零空间行为：法向被挡多少就退多少，切向一点不拦。**

### 1.2 主动利用为零

代价里没有任何一项奖励零空间运动：跟踪只朝 $q_s$、jerk 正则与终端项各向同性、$q_s$ 由逐轴投影给出（$g$ 根本不在设定点里）。QP 从不**主动**在零空间里找路——它只会被动地"让路"。

## 2. 零空间数学

### 2.1 逃逸率预算

连续形式下 $h$ 沿关节速度的变化率是 $\dot h = g^\top \dot q$。本库的窗是**位置窗**（QP 决策 = 每窗常 jerk，窗位移 $x = q_N - q_0$），屏障行（简化核心形式）是

$$
g^\top x \;\ge\; b, \qquad b = \gamma\,h(q_0) + \varepsilon + \text{margin},
$$

即"一窗内见证点沿法向至少退出 $b$ 米"。$g^\top x$ 就是**逃逸率在窗上的离散化**。

### 2.2 正交投影

$\mathbb R^N = \operatorname{span}\{g\} \oplus \ker g^\top$，无权投影 $P = I - gg^\top/g^\top g$ 对称幂等，满足 $\operatorname{Im} P = \ker g^\top$（全部 $N-1$ 维）与 $g^\top P = 0$。任意窗位移唯一分解：

$$
x = x_\parallel + x_\perp,
\qquad
x_\parallel = \frac{g\,(g^\top x)}{g^\top g}\ (\text{逃逸率全部来源}),
\qquad
x_\perp = Px\ (\text{对 } h \text{ 一阶无感}).
$$

加权投影 $P_W = I - \frac{gg^\top W^{-1}}{g^\top W^{-1}g}$ 只有一半的性质：$P_W g = 0$，但 $\operatorname{Im} P_W = \{x : g^\top W^{-1}x = 0\}$ 只是 $\ker g^\top$ 的 $W$-正交**切片**，且 $g^\top P_W \neq 0$——经它投影的量仍带屏障方向分量。§5.3 的推导证明：**"对逃逸率零影响"的代价项必须用无权 $P$ 且跟踪度量为标量（或 $g$ 是 $W$ 的特征向量）**；用 $P_W$ 或配错范数，在 $W \neq I$ 时都会向逃逸率漏分量。这不是口味问题，由零影响定理决定。

### 2.3 零空间里装了什么

$$
\ker g^\top = \underbrace{\ker J_v}_{\text{不动见证点}} \oplus \underbrace{\{\dot q : \dot p \perp \hat n,\ \dot p\neq 0\}}_{\text{切向滑动}}
$$

$\dim \ker g^\top = N-1$；$\dim\ker J_v \ge N-3$（$J_v$ 秩至多 3）。7 轴臂上至少 4 维自运动根本不移动见证点。

### 2.4 6 轴适用吗：屏障零空间与任务零空间的交集

先纠正一个直觉：屏障行零空间维数 6 轴是 5、7 轴是 6——**只差 1，不是本质区别**。真正决定性的三个事实：

1. **$J_v$ 是稀疏的**。见证点在 $k$ 号连杆上时只有关节 $1..k$ 移动它，所以 $g$ 的支撑集 $\subseteq \{1..k\}$；$g_j = 0$ 的远端关节在 $P$ 下恒等——远端 $N-k$ 维**天然**属于零空间且完全自由。
2. **近端子空间里的切向滑只有 2 维**：见证点 3 维，法向约束占 1 维，切向平面剩 2 维。
3. **关键区别在交集，不在维数**：任务零空间 $\ker J_{\text{task}}$（不动末端执行器的自运动）7 轴 $\ge 1$ 维、6 轴 $= 0$（IK 只给有限解）。7 轴存在 $\ker g^\top \cap \ker J_{\text{task}} \neq \{0\}$——可以**既不撞又不动末端**地自运动；6 轴交集只有 $0$——零空间里的任何运动都动末端。

因此 6 轴上：**机制适用**（零影响定理与 $N$ 无关）；**"冗余解析"不适用**（无自运动，偏好位形与任务冲突，零空间项只会拉末端偏离任务——就是换边/绕行）；**真正可用的去处在慢层**（RRT / IK 在规划时选腕部摆位，快层照旧只做硬屏障 + 跟踪）。C12A 恰是 6 轴，这条结论对产品现状是决定性的。

## 3. 在 SGR 内做主动零空间逃逸：三个口子与场景对照

### 3.1 设定点级零空间偏置（唯一不破坏可停不变量的口子）

把偏好位形在零空间里混进目标：

$$
\tilde q_{goal} = q_{goal} + \kappa\, P\big(q_{pref} - q_{goal}\big),\qquad 0 \le \kappa \le 1,
$$

然后照常走 `regulateSetpoint` 可停投影 → QP 跟踪被偏置的设定点。

**可停不变量保留的论证**：偏置后的 $\tilde q_{goal}$ 只是一个新目标点；`regulateSetpoint` 对任何目标点都返回逐轴在可停区间内的设定点，反速锁死逻辑不变——SGR 安全论证一字不改。这是它被列为"受控实验旋钮"而不是"排除项"的原因。

**但**：① 6 轴上 $q_{pref}$ 无意义（无自运动），$\kappa P(q_{pref}-q_{goal})$ 必然把末端拉离任务——就是**绕行偏置**（同伦决策塞进快层设定点，AGENTS 排除的"切向偏置"直系变体）；② $P$ 逐窗随见证对跳变 → 设定点跳 → jerk 尖峰（低通/冻结 $\kappa$ 只是减小不是消除）；③ "该往哪个切向"必须由 $q_{pref}$ 或启发式给出，6 轴上任何这类启发式都是局部同伦猜测。

风险与约束表：

| 风险 | 缓解 |
| --- | --- |
| $P$ 逐窗跳变（见证对切换）→ 目标跳 → jerk 尖峰 | $\kappa$ 一阶低通 + 见证对 hysteresis；切换窗冻结 $\kappa=0$ |
| 偏置把目标推出位置盒 / 可停集 | `regulateSetpoint` 已有的盒检查兜底；$\kappa$ 上限随 $h$ 收紧 |
| 对向行时 $P$ 在两个 $g$ 间来回 | 对向行已触发停发（`opposing_rows`），偏置同样停 |
| 6 轴上没有可用的 $q_{pref}$ | 仅冗余臂（7 轴）有意义；6 轴 C12A 上 $P$ 只会引入绕行偏置，禁用 |
| 逃逸不是到达 | 只解决"冗余自由度怎么摆"，不解决"被挡住怎么绕"——那仍是规划层的事 |

### 3.2 代价各向异性（用 $g$ 的支撑稀疏性）

利用 §2.4 的稀疏性把终端项 / 正则按 $g$ 支撑加权（远端关节更自由），或把跟踪权重在零空间放大（$W \gets W + w_{ns}P$）。数学可行，但这是**快层代价注入**（§4.1 的排除族）：方向偏好进 QP，同伦混入局部代价，对向行互吸；远端关节照样参与同伦，排除理由不因"只动远端关节"而减弱。

### 3.3 切向滑的"强化"（把被动变主动）

现状是被动的（跟踪想走切向才走）；改成在代价里奖励当前切向分量就是 $-\alpha(x^\top t)^2$ 型项，$t$ 的选取又是局部启发式。与 3.2 同类，排除。

### 3.4 场景对照：瓶颈不是零空间

| 场景 | 零空间里有没有路 | 现状 SGR 行为 | 零空间逃逸能帮什么 |
| --- | --- | --- | --- |
| 浅擦（直线轻擦障碍） | 有（切向 + 远端） | 局部梯度把命令推离表面，继续走（regulate.md §11） | **不需要**：被动滑已足够 |
| 侧面逼近（动态障碍从旁靠近） | 有（切向） | CBF 削法向、切向照走；移开后恢复 | **不需要**：被动滑已足够 |
| 深穿 / 正面挡 | **没有**：障碍在法向上，零空间里不存在"绕过"方向（绕过 = 换一条链，是离散决策） | 停住，残差不收敛，上报（正确行为） | **帮不了**：零空间逃逸的定义域里就没有这个解 |

"旁边有缝"时切向滑已经被动满负荷，"前面有墙"时零空间无解——缺的从来都是换边。

## 4. 注入点全景与裁决

```text
零空间逃逸率的四个去处：

① 快层 QP 代价注入（4.1）   不做（AGENTS 硬规则 + 论证）
② 设定点偏置（3.1，4.2）    快层外代数变换，默认关、有数据才开
③ IK 冗余解析（4.3）        慢层：q_goal 里选偏好配置        ──► setGoal
④ RRT 余量代价（4.4）       慢层：路点几何远离障碍            ──► via 链
```

### 4.1 快层 QP 代价注入（速度级偏置）——排除

把逃逸率放进代价：$J \mathrel{+}= -\alpha\, g^\top x$（线性吸引）或 $-\alpha(g^\top x - b)$（活跃时吸引），或对切向方向的二次吸引 $-\alpha(x^\top t)^2$（$t \in \ker g^\top$ 由启发式选）。排除理由：

1. **同伦被塞进局部代价**：方向由"哪一对最近"决定，即由当前位形决定——"多种子 $\nabla h$"的变体。
2. **对向行互相吸引 → 抖**：$g_1^\top g_2 < 0$ 时线性吸引沿 $g_1$ 推、再沿 $g_2$ 拉，逐窗翻转。
3. **屏障从约束变成目标**："屏障不撞、不保证到达"的分层语义被破坏，`max_slack` 停机判据失去含义。
4. **投影器逐窗跳变**：$g$ 每窗随见证对变化，jerk 决策的输入逐窗跳。
5. **CBF 保证稀释**：硬行仍在，但 ADMM 把硬行当软行处理的误差路径变多。

### 4.2 设定点级偏置——受控实验旋钮（已落地，§6）

公式见 §3.1；落地实现、gain 语义与实验数据见 §6。

### 4.3 着陆 / IK 冗余解析——慢层正确入口

$$
q = q_0 + J_t^\dagger\big(p_{des} - f(q_0)\big) + \big(I - J_t^\dagger J_t\big)\,\nabla_q \varphi(q)
$$

$\varphi$ 为次要判据：可操作度、关节居中、或净空 $\varphi(q) = \sum_i w_i h_i(q)$（把逃逸率变成配置选择，而不是速度指令）。对应产品入口是 MORA IK 的冗余解析 / 臂角参数化（`ComputeIKWithOrientationConstraint` 一族 + 未来 7 轴 arm-angle 接口），种子仍取当前 command。解出的 $q_{goal}$ 直接进 `setGoal`，快层一个字不用改；$\varphi$ 里可以用昂贵的 FK/距离查询，不进 16 ms 窗。

### 4.4 规划器余量代价——RRT 路点上的逃逸

`RrtPlanner` 的结点代价（已有 `maximum_allowable_node_cost` 挂钩）加净空项：

$$
c(q) = w_1\,\|q - q_{goal}\| + w_2\,\psi\!\big(d(q)\big),
\qquad
\psi(d) = \max\big(0,\; d_{ref} - d\big),
$$

或采样侧偏置（informed 采样 / `joint_weight` 抬高冗余轴）。产出仍是关节路点链，经 `walkViaChain` 逐 via 投给快层——RRT 本来就在整个 $N$ 维空间采样，零空间逃逸只是"多采、优选远离障碍的配置"，是 0.2.0 已落地架构的直系延伸。

### 4.5 先做诊断，不做控制改动

建议的纯测量量（窗末算，不改变 QP；当前实现只落地了后两个）：

| 量 | 定义 | 看什么 |
| --- | --- | --- |
| 正交占比 | $\rho = \|\Delta q_\perp\|/\|\Delta q\|$（$g$ 用窗首行） | 屏障活跃时 QP 实际用了多少零空间 |
| 投影器跳变 | $\delta_P = \|P_k - P_{k-1}\|_F$ | 见证对切换的剧烈程度；决定 $\kappa$ 该不该开 |
| 逃逸余量 | $s = g^\top\Delta q - b$ | 逐窗安全余量分布；$s<0$ 的窗就是 slack 买单的窗 |

## 5. 纯 cost 方案：完整推导

把"零空间项 + CBF 项全放代价"推导到底。两条主定理：**零影响定理**（5.3）与 **epigraph 等价定理**（5.4）。记号：$x$ 为窗位移（与 jerk 决策线性相关 $x = Bw + c$），$r$ 为窗参考位移，$g$ 为窗首屏障梯度，$b = \gamma h(q_0) + \varepsilon + \text{margin}$。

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

无权投影 $P$：对称幂等，$\operatorname{Im} P = \ker g^\top$（证：$Px = x \iff \frac{g\,g^\top x}{g^\top g} = 0 \iff g^\top x = 0$），且 $g^\top P = (Pg)^\top = 0$——**投影后的量在屏障方向上分量为零**。加权投影 $P_W$：$P_W g = 0$，但 $\operatorname{Im} P_W \subsetneq \ker g^\top$ 且 $g^\top P_W \neq 0$（§2.2 警告的代数根源）。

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

最优逃逸率由 $(r, \lambda, g, W)$ 完全决定——**$w_{ns}$ 与偏好 $v$ 不出现**；它们只把解在水平超平面 $\{x : g^\top x = \text{const}\}$ 内重新分配，$\lambda$ 只由屏障 + 跟踪决定。

显式解（$W = wI$）：求稳方程为 $(I + w_{ns}P)\,x = r + \tfrac{\lambda}{w}g + w_{ns}Pv$，用 $(I + aP)^{-1} = I - \tfrac{a}{1+a}P$（幂等性验证）以及 $Pg = 0$：

$$
\boxed{x = r + \tfrac{\lambda}{w}\,g + \alpha\,P(v - r),\qquad \alpha = \frac{w_{ns}}{1 + w_{ns}}}
$$

检验 $g^\top x = g^\top r + \tfrac{\lambda}{w}g^\top g$ ✓。极限：$w_{ns}\to\infty$（$\alpha\to 1$）时零空间任务完全接管 $P$ 分量，逃逸率纹丝不动；$w_{ns}\to 0$ 回到纯跟踪解。$v$ 的 $g$ 分量在进入 $P$ 的瞬间被杀死——**偏好在屏障方向上死路一条**，这是零空间成本的全部安全性来源。

### 5.4 次定理：代价里的 CBF 惩罚 = 硬行 + slack 变量（epigraph 等价）

对固定 $x$，关于 $s$ 的最小化：

$$
\min_{s \ge \max(0,\,v)}\ \rho_1 s + \tfrac{\rho_2}{2}s^2,\qquad v = b - g^\top x
$$

目标在 $s^* = -\rho_1/\rho_2 < 0$ 处取无约束最小，可行集 $[\max(0,v), \infty) \subset (-\rho_1/\rho_2, \infty)$，目标在该区间单调增，故约束最小在左边界：

$$
\boxed{s^* = \max(0,\, b - g^\top x)}
$$

即 hinge $\rho_1\max(0,v) + \tfrac{\rho_2}{2}\max(0,v)^2$ 与"硬行 $g^\top x \ge b - s$，$s\ge0$，代价 $\rho_1 s + \tfrac{\rho_2}{2}s^2$"是**逐点同一个最优化问题**。OSQP 只能解后者（线性约束 + 二次代价），所以**"把 CBF 写进 cost"的实现必然长回 slack 变量的样子**——这就是本库 `CbfConfig::slack_weight_linear/quadratic` 的数学身份。纯 cost 版与现状的差别只剩：读不到显式 $s$ 做诊断、加不了 $s \le s_{\max}$ 硬钳。

**均衡违约（三段结构）。** $W = I$、$w_{ns} = 0$ 时 $x = r + \lambda g$（沿 $+g$ 逃逸）。$s>0$ 时 $\mu=0$，对 $s$ 的稳性给 $\lambda = \rho_1 + \rho_2 s$。记未受约束的违约 $v_0 = b - g^\top r$，逐段解 KKT：

| 区域 | 条件 | 解 |
| --- | --- | --- |
| 未激活 | $v_0 \le 0$ | $\lambda = 0$，$x = r$，$s = 0$，$\mu = \rho_1$ |
| **精确惩罚区** | $0 < v_0 \le \rho_1\|g\|^2$ | $s = 0$，$\lambda = v_0/\|g\|^2$，$x = r + \tfrac{v_0}{\|g\|^2}g$：屏障**严格满足**（$g^\top x = b$） |
| 溢出区 | $v_0 > \rho_1\|g\|^2$ | $s^* = \dfrac{v_0 - \rho_1\|g\|^2}{1 + \rho_2\|g\|^2}$，$\lambda = \rho_1 + \rho_2 s^*$ |

三个结构结论：

1. **$\rho_1$ 是精确惩罚容量**：只要违约需要的对偶 $\lambda = v_0/\|g\|^2$ 不超过 $\rho_1$，L1 项就把屏障当硬约束**精确满足**（中间区域 $s=0$ 且行取等）。这不是死区——不是"忽略小违约"，而是"小违约零成本修复"。$\rho_1$ 太小才进入溢出区，违约按斜率 $1/(1+\rho_2\|g\|^2)$ 增长。
2. **$\rho_2$ 无上界、无奇点**（分母 $1+\rho_2\|g\|^2$ 恒正）：$\rho_2\to\infty$ 时 $s\to 0$、$\lambda \to v_0/\|g\|^2$，逐点收敛到硬行解；实际只受条件数限制（Hessian 里 $\rho_2$ 相对跟踪权过大时 OSQP 变慢——本库调参实测与此一致）。**保留硬行的理由因此是前向不变性证明与诊断（$s$ 可读、可钳），不是数值稳定性。**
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

实现逐窗只需：用窗首 $g$ 算 $P$（一次秩 1 更新）、Hessian 增项 $w_{ns}P^\top W P$（$W$ 标量时 $= w_{ns}w_{track}P$，秩 $N-1$）、slack 行照旧。约束与不变量全部不动：盒约束、jerk 盒、可停设定点、`max_slack` 停机判据。**唯一新增自由度是 $\alpha$ 在零空间里的分配，且它被证明不碰逃逸率。**

### 5.6 与裁决的衔接

- 5.3 的零影响定理把"零空间代价安全"从口号变成条件：**投影必须用 $P$（无权、全零空间），跟踪度量须使 $g$ 为其特征向量（本库标量 `weight_tracking` 天然满足）**。这也是 §3.1 用 $P$ 不用 $P_W$ 的原因。
- 5.4 证明"纯 cost 的 CBF"就是去掉 $s_{\max}$ 钳的现状，等价性逐点成立；保留硬行的理由是前向不变性与诊断，数值上两者同病。
- 即便全在 cost 上，4.1 的排除结论不变：$-\alpha g^\top x$ 线性吸引项依然把同伦决策塞进局部代价，零影响定理不适用（它不经过 $P$）。

## 6. 现状实现与实验数据

§3.1 的设定点偏置已作为实验旋钮落地，默认关。代码：`include/microi_mpc/reference/nullspace_escape.h`、`src/reference/nullspace_escape.cpp`、`MicroiMPCConfig::nullspace_escape`、`ControlStepResult` 的两个诊断量、`example/nullspace_escape_experiment.cpp`（park→load 直达 SGR 的 A/B）、`tests/test_nullspace_escape.cpp`。

### 6.1 gain 的作用原理

$$
\delta = q_{pref} - q_{goal}, \qquad bias = gain \cdot \underbrace{\Big(\delta - \frac{g\,g^\top\delta}{g^\top g}\Big)}_{= P\delta}, \qquad \tilde q_{goal} = q_{goal} + bias
$$

1. **投影先于增益**：括号里是无权投影器，先把偏好方向里的屏障梯度分量杀掉（$g^\top P\delta = 0$）。所以 gain **永远碰不到逃逸率**——均匀的 box 缩放（乘标量）也不破坏正交性，`gradient_dot_bias_m` 就是留作验证的诊断量。这是零影响定理（5.3）在实现侧的体现。
2. **gain 是引导目标上的插值比例，不是积分**：$\tilde q_{goal} = q_{goal} + gain\cdot P\delta$ 是目标空间里从 $q_{goal}$ 到 $q_{goal}+P\delta$ 的线性插值；每窗从固定的 goal 和当前最近 CBF 行**从头重算**，不累积，方向只随见证对轻微摆动——小 gain 自带低通。
3. **gain ≤ 1 是安全语义**：保证 $\tilde q_{goal}$ 落在 $[q_{goal},\, q_{goal}+P\delta]$ 段内不越偏好点，box_scale 再保证不出位置盒——`regulateSetpoint` 永远收到盒内目标，逐轴可停不变量一字不改。`configure()` 校验 gain ∈ (0, 1]、要求 CBF 开启、偏好位形在盒内。

接入点：`computeStep()` 里 `collectCbfRows()` 之后 `installRegulateReference(true)`——用最近行 `cbf_rows_.front()` 做投影；`opposing_rows_` 时整窗禁用偏置。诊断量 `nullspace_bias_norm_rad` / `nullspace_gradient_dot_bias_m` 每窗写入 `ControlStepResult`（Python 绑定同名只读）。

### 6.2 实验结论（experiments.md §19）

`microi_mpc_nullspace_escape_experiment` 在固定 park→load 场景（直线深穿机器框架约 37 mm）做直达 SGR 对照：16 ms × 16、5 mm 气隙，偏好位形取关节盒中心，不提供 RRT 路点，按产品门限 `max_slack > 1 mm` 立即停止：

| $\kappa$ | 结果 | 停止窗 | 向目标进度 | 最小 $h$ | 最大 slack |
| ---: | --- | ---: | ---: | ---: | ---: |
| 0 | safety-stop | 103 | 33.755% | +14.460 mm | 1.020878 mm |
| 0.25 | safety-stop | 103 | 33.755% | +14.460 mm | 1.020878 mm |
| 0.50 | safety-stop | 104 | 34.126% | +14.460 mm | 1.020976 mm |
| 1.00 | safety-stop | 105 | 31.320% | +14.467 mm | 1.147530 mm |

投影正交残差最大 $3.66\times10^{-16}$ m——实现确实没有向当前屏障法向注入一阶分量；但 $\kappa=0.5$ 仅多推进 0.371 个百分点，仍在几乎同一位置触发安全停止。若忽略 1 mm 门限继续跑，$\kappa=0.5$ 会在约 1005 窗到达 9.9 mrad，但最大 slack 约 3.18 mm——购买屏障换到达，不能上线。

**结论：6 轴设定点零空间偏置在该正面阻挡场景没有安全收益。默认保持关闭；到达能力仍由 RRT 换边提供。** 这与 §3.4 的场景表一致：正面挡墙时零空间里没有路，偏置唯一能做的就是沿表面爬一点点。

## 7. 结论

- **SGR 现状不实现主动零空间逃逸，且 6 轴上也不该实现**：可停不变量唯一允许的口子（3.1）在 6 轴上退化为绕行偏置，属被排除的同伦注入；其余口子（3.2/3.3）是快层代价注入，同样排除。
- **避障的瓶颈不是零空间利用率，是换边**：被动切向滑已经满负荷，缺的是"往哪条切向/哪一侧"的离散决策——归慢层（`RrtPlanner` 路点链 + 未来规划线程）。
- 冗余臂（7 轴）是设定点偏置作为受控实验的唯一正当场景（任务零空间与屏障零空间有交集）；与现状 6 轴无关。
- 与既有结论一致："快层不加切向偏置"（regulate.md §11.1、survey.md §4、AGENTS 硬规则）。
