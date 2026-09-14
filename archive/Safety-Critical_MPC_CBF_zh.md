# 基于离散时间控制屏障函数的安全关键模型预测控制

Jun Zeng\*、Bike Zhang\*、Koushil Sreenath

\* 作者贡献相同，姓名按字母序排列。

作者单位：美国加州大学伯克利分校机械工程系，CA 94720。邮箱：{zengjunsjtu, bikezhang, koushils}@berkeley.edu

本研究部分得到美国国家科学基金会资助，编号 CMMI-1931853。

代码：https://github.com/HybridRobotics/MPC-CBF

原文：arXiv:2007.11718v3 [eess.SY]，2021 年 3 月 23 日。

---

## 摘要

机器人系统的最优性能通常出现在状态与输入约束的边界附近。模型预测控制（MPC）是处理这类运行约束的常用策略，但安全对 MPC 仍是开放问题：它需要保证系统始终留在某个不变集内。为了在集合不变性的意义下同时获得安全与最优性能，我们提出一种利用离散时间控制屏障函数（CBF）的安全关键模型预测控制策略，用 CBF 保证安全，用 MPC 追求最优性能。我们分析了该控制设计的可行性与稳定性，并在二维双积分器避障上验证其性质。算法还在竞技赛车数值算例中得到验证：自车能够超越其他赛车。

---

## I. 引言

### A. 动机

安全关键最优控制与规划是机器人应用的基本问题之一。为了在保证安全的同时达到最优性能，需要在一个优化问题中紧耦合可能相互冲突的控制目标与安全准则。近期有工作用控制屏障函数来表述该问题，但只用当前状态、不做预测，见 [1]、[2]，得到的是贪心控制策略。模型预测控制能给出不那么贪心的策略，因为它把未来状态信息纳入考虑。然而，预测控制框架里的安全准则通常被写成欧氏范数下的距离约束，例如机器人与障碍的距离大于安全裕度。这条距离约束在整条预测视界的可达集与障碍相交之前，并不会真正限制优化。换句话说，机器人在靠近障碍之前不会采取避障动作。一种办法是加长视界，但这会增加优化的计算复杂度。

我们通过把模型预测控制与离散时间控制屏障函数直接统一到同一个优化问题中来应对上述挑战。由此得到一种安全关键模型预测控制表述，本文称为 MPC-CBF。在该表述中，即使视界上的可达集离障碍还很远，CBF 约束也能迫使系统开始避障。我们用二维双积分器验证该控制设计，并展示该方法能让赛车在比赛中与其他车辆安全竞争，见图 1。

**图 1：** 所提出的安全关键模型预测控制用于竞技赛车。棕色为自车，橙色为其他赛车，自车在保持指定目标速度的同时从右侧和左侧超车。闭环轨迹为黑色，预测开环轨迹为红色，蓝色实线为赛道边界。(a) 第一次超车（全赛道 / 局部放大）；(b) 第二次超车（全赛道 / 局部放大）。

### B. 相关工作

**1) 模型预测控制。** MPC 广泛用于机械臂操作与运动 [3]、[4] 等机器人系统，以在满足不同约束的同时达到最优性能。把机器人部署到真实任务中，最重要的准则之一是安全。已有一些考虑系统安全的模型预测控制工作 [5]–[7]。MPC 语境下的安全准则通常写成优化问题中的约束 [8]、[9]，例如障碍约束与执行器限制。一个具体场景是避障。多数文献用简化模型做碰撞避免，并在多种欧氏范数下考虑距离约束 [10]–[12]，本文称之为 MPC-DC。

然而，欧氏范数下的避障约束在机器人离障碍较远时并不会限制其运动。为了让机器人在远离障碍时就开始避障，通常需要更长的视界，从而增加优化时间。这促使我们表述一类新的模型预测控制：用 CBF 约束在优化过程中限制机器人运动，从而在集合不变性的意义下保证安全。最近 [13] 把模型预测控制与控制李雅普诺夫函数结合起来以保证稳定性。

**2) 控制屏障函数。** CBF 近来被用来通过考虑系统动力学来保证集合不变性，并蕴含安全集的前向不变。进一步，[14] 提出通过二次规划把控制李雅普诺夫函数（CLF）与控制屏障函数统一起来（CLF-CBF-QP），作为连续时间系统的安全关键控制设计。该方法可作为带安全关键约束的实时优化控制器部署，见 [1]、[15]、[16]。除连续时间外，CBF 的表述也被推广到离散时间系统（DCLF-DCBF）[2]。

**3) 带控制屏障函数的模型预测控制。** 已有工作试图结合 MPC 与 CBF 的优点。[17] 在 MPC 中使用障碍函数，把约束转成代价，但与安全关键控制无关。[5] 把连续时间 CBF 作为约束放进离散时间 MPC。[6] 把 MPC 与 CBF 分别作为高层规划器与底层跟踪器，二者在不同层级分开处理。

受上述 MPC 与 CBF 工作启发，DCLF-DCBF 可以通过纳入未来状态预测来改进，从而得到更好的控制策略。这促使我们研究在 CBF 约束下的预测控制设计。本文关注应用于模型预测控制的离散时间 CBF 表述，从而在 MPC 中编码由离散时间 CBF 得到的安全。

### C. 贡献

本文贡献如下。

- 提出面向安全关键任务的 MPC-CBF 控制设计，安全关键约束由离散时间控制屏障函数施加。
- 分析该控制设计的稳定性，并从 MPC 可达集与沿视界的 CBF 约束所强制的安全集之间的集合相交，定性讨论可行性。
- 表明所提方法优于 MPC-DC 与 DCLF-DCBF：它为 DCLF-DCBF 增加预测能力以改进性能，同时通过离散时间 CBF 约束在集合不变性的意义下保证安全。
- 用二维双积分器避障验证控制设计的性质。算法具有一般适用性，并在更复杂场景中验证：MPC-CBF 使车辆在赛道上行驶，同时安全超越其他车辆。

### D. 论文结构

第 II 节给出模型预测控制与控制屏障函数的背景。第 III 节介绍利用离散时间控制屏障函数的安全关键模型预测控制设计（MPC-CBF），分析稳定性与可行性，并讨论与 DCLF-DCBF、MPC-DC 的关系。第 IV 节用二维双积分器避障与赛车竞赛算例验证控制设计及其性质。第 V 节给出结论。

---

## II. 背景

所提出的安全关键模型预测控制设计建立在模型预测控制与控制屏障函数之上。本节给出必要预备知识。

### A. 模型预测控制

考虑将如下离散时间控制系统调节到原点：

$$
x_{t+1}=f(x_t,u_t)
$$

其中 $x_t\in\mathcal{X}\subset\mathbb{R}^n$ 为时刻 $t\in\mathbb{Z}_+$ 的状态，$u_t\in\mathcal{U}\subset\mathbb{R}^m$ 为控制输入，$f$ 局部 Lipschitz。

假设当前时刻 $t$ 可获得状态 $x_t$ 的完整测量或估计。然后在时刻 $t$ 求解一个有限时域最优控制问题。存在安全准则（例如避障）时，障碍通常写成距离约束。有限时域最优控制表述见 (2)。

**MPC-DC：**

$$
\begin{aligned}
J_t^*(x_t)=\min_{u_{t:t+N-1|t}}\;&
p(x_{t+N|t})+\sum_{k=0}^{N-1}q(x_{t+k|t},u_{t+k|t})\\
\text{s.t.}\quad
&x_{t+k+1|t}=f(x_{t+k|t},u_{t+k|t}),\quad k=0,\ldots,N-1\\
&x_{t+k|t}\in\mathcal{X},\quad u_{t+k|t}\in\mathcal{U},\quad k=0,\ldots,N-1\\
&x_{t|t}=x_t\\
&x_{t+N|t}\in\mathcal{X}_f\\
&g(x_{t+k|t})\ge 0,\quad k=0,\ldots,N-1
\end{aligned}
$$

其中 $x_{t+k|t}$ 表示在时刻 $t$ 预测的 $t+k$ 时刻状态，由当前状态 $x_t$（2d）出发、将输入序列 $u_{t:t+N-1|t}$ 作用于系统动力学 (2b) 得到。(2a) 中 $q(x_{t+k|t},u_{t+k|t})$ 与 $p(x_{t+N|t})$ 分别称为阶段代价与终端代价，$N$ 为时域。(2c) 为状态与输入约束；(2f) 中函数 $g$ 表示安全准则的距离约束，可在多种欧氏范数下定义。(2e) 施加终端约束。

记 $u_{t:t+N-1|t}^*=\{u_{t|t}^*,\ldots,u_{t+N-1|t}^*\}$ 为 (2) 在时刻 $t$ 的最优解。用该输入得到的优化轨迹称为开环轨迹。然后将 $u_{t:t+N-1|t}^*$ 的第一个元素作用于系统 (1)。反馈控制律为

$$
u(t)=u_{t|t}^*(x_t)
$$

有限时域最优控制问题 (2) 在下一时刻 $t+1$ 根据新估计状态 $x_{t+1|t+1}=x_{t+1}$ 重复求解，从而得到模型预测控制策略。用 (3) 得到的轨迹称为闭环轨迹。更多细节见 [18]。

### B. 控制屏障函数

下面给出将与模型预测控制一起用于第 III 节控制设计的离散时间控制屏障函数。

对安全关键控制，我们把集合 $\mathcal{C}$ 定义为连续可微函数 $h:\mathcal{X}\subset\mathbb{R}^n\to\mathbb{R}$ 的超水平集：

$$
\mathcal{C}=\{x\in\mathcal{X}\subset\mathbb{R}^n:h(x)\ge 0\}
$$

全文将 $\mathcal{C}$ 称为安全集。函数 $h$ 是控制屏障函数（CBF）[1]，若对所有 $x\in\partial\mathcal{C}$ 有 $\partial h/\partial x\neq 0$，且存在扩展 $\mathcal{K}_\infty$ 函数 $\gamma$，使得对控制系统 (1)，$h$ 满足

$$
\exists\,u\quad\text{s.t.}\quad
\dot h(x,u)\ge -\gamma(h(x)),\qquad \gamma\in\mathcal{K}_\infty
$$

该条件可推广到离散时间：

$$
\Delta h(x_k,u_k)\ge -\gamma h(x_k),\qquad 0<\gamma\le 1
$$

其中 $\Delta h(x_k,u_k):=h(x_{k+1})-h(x_k)$。满足约束 (6) 则有 $h(x_{k+1})\ge(1-\gamma)h(x_k)$，即控制屏障函数 $h(x)$ 的下界以速率 $1-\gamma$ 指数下降。

**注 1：** 在 (6) 中我们把 $\gamma$ 定义为标量，而不是 (5) 中的 $\mathcal{K}_\infty$ 函数。一般地，在离散时间域 $\gamma$ 也可以是一类 $\mathcal{K}$ 函数，且对任意 $h(x)$ 满足 $0<\gamma(h(x))\le h(x)$。但本文继续使用标量形式的 $\gamma$，以简化后续讨论的记号。

除系统安全外，我们也关心用反馈控制律 $u$ 在控制李雅普诺夫函数 $V$ 下镇定系统，即

$$
\exists\,u\quad\text{s.t.}\quad
\dot V(x,u)\le -\alpha(V(x)),\qquad \alpha\in\mathcal{K}
$$

同样可推广到离散时间：

$$
\Delta V(x_k,u_k)\le -\alpha V(x_k),\qquad 0<\alpha\le 1
$$

其中 $\Delta V(x_k,u_k):=V(x_{k+1})-V(x_k)$。类似地，控制李雅普诺夫函数的上界以速率 $1-\alpha$ 指数下降。

离散时间控制李雅普诺夫函数与控制屏障函数可以统一到一个优化程序（DCLF-DCBF）中，从而同时达到控制目标并保证系统安全。该表述首先由 [2] 提出，如下。

**DCLF-DCBF：**

$$
\begin{aligned}
u_k^*=\argmin_{(u_k,\delta)\in\mathbb{R}^{m+1}}\;&
u_k^\top H(x)u_k+l\cdot\delta^2\\
&\Delta V(x_k,u_k)+\alpha V(x_k)\le\delta\\
&\Delta h(x_k,u_k)+\gamma h(x_k)\ge 0\\
&u_k\in\mathcal{U}
\end{aligned}
$$

其中 $H(x)$ 为正定矩阵，且对 $x$ 逐点可微。$l>0$，$\delta\ge 0$ 为松弛变量，允许在 CLF 与 CBF 约束冲突时控制李雅普诺夫函数增长。若 $h(x_0)\ge 0$ 且 $0<\gamma\le 1$，则 (4) 中的安全集 $\mathcal{C}$ 沿采用控制器 (9) 的离散时间系统轨迹不变。

---

## III. 控制设计

给出模型预测控制与控制屏障函数的背景后，本节表述安全关键模型预测控制逻辑。

### A. 表述

考虑将离散时间系统 (1) 调节到目标状态，同时在集合不变性的意义下保证安全。所提出的控制逻辑 MPC-CBF 在每一时刻 $t$ 求解如下带视界 $N$ 的约束有限时域最优控制问题。

**MPC-CBF：**

$$
\begin{aligned}
J_t^*(x_t)=\min_{u_{t:t+N-1|t}}\;&
p(x_{t+N|t})+\sum_{k=0}^{N-1}q(x_{t+k|t},u_{t+k|t})\\
\text{s.t.}\quad
&x_{t+k+1|t}=f(x_{t+k|t},u_{t+k|t}),\quad k=0,\ldots,N-1\\
&x_{t+k|t}\in\mathcal{X},\quad u_{t+k|t}\in\mathcal{U},\quad k=0,\ldots,N-1\\
&x_{t|t}=x_t\\
&x_{t+N|t}\in\mathcal{X}_f\\
&\Delta h(x_{t+k|t},u_{t+k|t})\ge -\gamma h(x_{t+k|t}),\quad k=0,\ldots,N-1
\end{aligned}
$$

其中 (10d) 为初值约束，(10b) 为系统动力学，(10c) 为沿视界的状态 / 输入约束。终端集约束写在 (10e)（原文此处写作 (2e)）。(10f) 中的 CBF 约束用于保证与离散时间控制屏障函数相联系的安全集 $\mathcal{C}$ 前向不变，其中 $\Delta h$ 的定义与 (6) 相同。这里

$$
\Delta h(x_{t+k|t},u_{t+k|t})=h(x_{t+k+1|t})-h(x_{t+k|t})
$$

**图 2：** MPC-CBF 的可行性。可达集 $\mathcal{R}_k$ 从初值 $x_t$ 沿视界传播。对开环中的视界步 $k$，水平集 $\partial S_{\mathrm{cbf},k}$ 用不同颜色画出，对应三种 $\gamma$；每个 $S_{\mathrm{cbf},k}$ 位于相应水平集的左侧，由不同颜色的箭头标出。

(10) 在时刻 $t$ 的最优解是输入序列 $u_{t:t+N-1|t}^*=[u_{t|t}^*,\ldots,u_{t+N-1|t}^*]$。然后施加优化向量的第一个元素：

$$
u(t)=u_{t|t}^*(x_t)
$$

该约束有限时域最优控制问题 (10) 在时刻 $t+1$ 根据新状态 $x_{t+1|t+1}$ 重复求解，从而得到滚动时域控制策略：安全关键模型预测控制（MPC-CBF）。

若系统为线性，则 (10b) 中的动力学约束可以是线性的；若 $\mathcal{X}$ 与 $\mathcal{U}$ 分别定义为状态空间与输入空间中的多面体，则 (10c) 也可以是线性的。(10f) 中的离散时间控制屏障函数约束一般非凸，除非 CBF 是线性的。这使 (10) 中的整个优化一般成为非线性规划（NLP）。

### B. 稳定性

在 DCLF-DCBF 中，控制李雅普诺夫函数作为优化约束 (9b) 引入，并在代价函数 (9a) 中对应一个松弛变量。这样可以用 CLF 表示控制目标，并与 CBF 统一到同一个优化中。在我们的 MPC-CBF 控制设计中，(10a) 的终端代价 $p(x_{t+N|t})$ 本身就是一个控制李雅普诺夫函数，在线性系统的温和假设下可用来保证闭环稳定性 [18, 定理 12.2]。一般而言，非线性 MPC 以及 MPC-CBF 的严格稳定性证明仍是开放挑战。更细致的分析见 [19]。

### C. 可行性

对 (2) 中定义的 MPC-DC [18]、[20] 以及其他一般 NLP [21, 第 11 章]，递归可行性一般得不到保证。本文基于集合分析定性讨论 MPC-CBF 的可行性问题。由于优化 (10) 可能是 NLP，我们关心在何种情形下该优化可行，即约束 (10b)–(10f) 下的可行集非空。

给定 (10d) 中的当前状态 $x_t$，视界步 $k$ 的可达集定义为状态空间中满足 (10b) 系统动力学、(10c) 输入 / 状态约束以及 (10d) 初值条件的可达区域。该可达集 $\mathcal{R}_k$ 对视界步 $k$ 定义为：

$$
\begin{aligned}
\mathcal{R}_k=\{\,
&x_{t+k|t}\in\mathcal{X}:\forall i=0,\ldots,k-1,\\
&x_{t+i+1|t}=f(x_{t+i|t},u_{t+i|t}),\\
&x_{t+i|t}\in\mathcal{X},\; u_{t+i|t}\in\mathcal{U},\; x_{t|t}=x_t\,\}
\end{aligned}
$$

我们还定义满足 (10f) 中 CBF 约束以及 (10d) 初值条件的状态空间集合为

$$
S_{\mathrm{cbf},k}=\bigl\{\,x\in\mathcal{X}:
h(x)-h(x_{t+k-1|t})\ge -\gamma h(x_{t+k-1|t})\bigr\}
$$

其中 $S_{\mathrm{cbf},k}$ 描述沿开环轨迹每一步满足控制屏障函数约束 (10f) 的 $h$ 的超水平集。$S_{\mathrm{cbf},k}$ 还依赖于最优值 $x_{t+k-1|t}$，而后者依赖于指标 $k-1$ 之前各节点的状态与输入。

给定初值 $x_t$，我们在状态空间中示意 $\mathcal{R}_k$ 与 $S_{\mathrm{cbf},k}$，见图 2。于是优化 (10) 的可行性转化为：对所有 $k=1,\ldots,N$，视界每一步的可行集 $\mathcal{R}_k$ 与满足 CBF 约束的 $h(x)$ 超水平集 $S_{\mathrm{cbf},k}$ 的交集是否非空。

**注 2：** 当 $h$ 是有效控制屏障函数时，$S_{\mathrm{cbf},k}$ 非空。进一步，若按 [18, 定理 11.2] 把 $\mathcal{X}$ 选为控制不变集，则 $\mathcal{R}_k$ 也保证非空。

为更好理解该问题，我们把控制屏障函数约束的水平集画成

$$
\partial S_{\mathrm{cbf},k}=\bigl\{\,x\in\mathcal{X}:h(x)=(1-\gamma)h(x_{t+k-1|t})\bigr\}
$$

并给出若干 $\gamma$ 的选择。超水平集 $S_{\mathrm{cbf},k}$ 是这些水平集左侧的区域；图 2 给出机器人从左向右接近障碍的例子。可以看到，若 $\gamma$ 相对较小，$S_{\mathrm{cbf},k}$ 会变小。此时系统往往更安全，因为 CBF 的衰减率更小，但若 $\gamma$ 过小，$\mathcal{R}_k$ 与 $S_{\mathrm{cbf},k}$ 的交集可能为空。当 $\gamma$ 变大时，状态空间中 $S_{\mathrm{cbf},k}$ 的区域增大，优化更可能可行；但若 $\gamma$ 过大，优化过程中 CBF 约束可能并不激活。此时 $\mathcal{R}_k$ 会成为 $S_{\mathrm{cbf},k}$ 的真子集。

**注 3：** 当 $\gamma$ 相对较小时，MPC-CBF 控制器使 (4) 中安全集 $\mathcal{C}$ 的一个更小子集不变，因而更安全，但也可能使优化不可行。更大的 $\gamma$ 使优化更可能可行，但 CBF 约束在优化中可能不激活。我们期望适当选择 $\gamma$，使这两个集合的交集非空，并且成为 $\mathcal{R}_k$ 的真子集。这导致 $\gamma$ 的选择在安全与可行性之间权衡。如何自动选择 $\gamma$ 仍是开放挑战。

**注 4：** 给定 $x_t$、$\mathcal{X}$、$\mathcal{U}$，可以选取一个 $\gamma$ 以在安全与可行性之间折中。但随着系统演化，该 $\gamma$ 可能不再满足安全需求，也不能再保证优化可行。因此，对固定的 $\gamma$，我们一般只有逐点可行性；持久可行的表述仍是开放问题，属于未来工作。

### D. 与 DCLF-DCBF 的关系

当 $N=1$ 时，(10) 可简化为关于一步系统输入 $u_k^*$ 的优化：

$$
\begin{aligned}
u_k^*=\argmin_{u_k\in\mathbb{R}^m}\;&
p\bigl(f(x_k,u_k)\bigr)+q(x_k,u_k)\\
&\Delta h(x_k,u_k)+\gamma h(x_k)\ge 0\\
&u_k\in\mathcal{U}
\end{aligned}
$$

其中 $p(f(x_k,u_k))$ 与 $q(x_k,u_k)$ 是我们在 (10a) 中见过的终端代价与阶段代价。优化 (14) 与 DCLF-DCBF 表述 (9) 相似。阶段代价 $q(x_k,u_k)$ 最小化系统输入，类似于 (9a) 中的 $u_k^\top H(x)u_k$。终端代价最小化控制李雅普诺夫函数 $p(f(x_k,u_k))$，而不是使用 (9b) 那样的 CLF 约束。由于不再使用 CLF 约束，也就不需要 (9a) 中的 $\delta$ 这类松弛变量来保证可行性。

**注 5：** 由于 (9b) 中的 CLF 约束被转移到 $N=1$ 时 (14) 的代价函数中，(14) 的表述变得类似于 DCLF-DCBF。概括地说，我们的 MPC-CBF 表述在预测 $N=1$ 时以与 DCLF-DCBF 相似的方式运行。

### E. 与 MPC-DC 的关系

当 $\gamma$ 趋近其上界 1 时，(10f) 中的 CBF 约束变为

$$
h(x_{t+k+1|t})\ge 0
$$

若 (2f) 中的 $g(x)$ 与 $h(x)$ 相同，这些 CBF 约束与 (2f) 中定义的距离约束几乎相同，只差一个视界步：CBF 约束写在下一预测视界步，而不是当前视界步。此外，MPC-DC 表述中每一步的可行集变为 $\mathcal{R}_k\cap\mathcal{C}$；而如前所述，MPC-CBF 表述中每一步的可行集是 $\mathcal{R}_k\cap S_{\mathrm{cbf},k}$。注意 $S_{\mathrm{cbf},k}$ 是 $\mathcal{C}$ 的子集。因此 (10) 中的 MPC-CBF 表述比 MPC-DC 有更小的安全集。

若可达集 $\mathcal{R}_k$ 是安全集 $\mathcal{C}$ 的真子集，则 (2f) 中的距离约束在优化 (2) 中不激活，如图 3a 所示。换句话说，直到视界上的可达集与不安全区域相交（即可达集与障碍相交，如图 3b），距离约束都不会在优化 (2) 中激活。使用我们的 MPC-CBF 表述，只要机器人趋向接近障碍，并适当选择 $\gamma$，(10f) 中的 CBF 约束就能始终限制可达集 $\mathcal{R}_k$。此时即使 $\mathcal{R}_k$ 是 $\mathcal{C}$ 的真子集，可达集仍可被它与 $S_{\mathrm{cbf},k}$ 的交集所约束，如图 3a。

**图 3：** 对 MPC-CBF，视界每一步的可行集是 $\mathcal{R}_k$ 与 $S_{\mathrm{cbf},k}$ 的交集，着黄色。对 MPC-DC，每一步的可行集是 $\mathcal{R}_k$ 与 $\mathcal{C}$ 的交集，红边标出。可以清楚看到，MPC-CBF 以更小的不变集比 MPC-DC 更安全。此外，当机器人仍远离障碍时，距离约束可能不激活，如图 (a)，此时 $\mathcal{R}_k$ 是 $\mathcal{C}$ 的子集。即使机器人远离障碍，只要适当选择 $\gamma$，CBF 约束仍能限制机器人的可达集 $\mathcal{R}_k$，见图 (a)、(b)。

**注 6：** 我们只在机器人朝障碍运动时讨论约束激活，即存在控制输入 $u$ 使 $h(f(x,u))<h(x)$。当机器人远离障碍时，距离约束与 CBF 约束都不激活；这很直观，因为此时机器人始终安全。

**注 7：** 在更小集合不变性的意义下，我们的 MPC-CBF 表述比 MPC-DC 更安全：可以看到 $\mathcal{R}_k\cap S_{\mathrm{cbf},k}$ 是 $\mathcal{R}_k\cap\mathcal{C}$ 的真子集，如图 3。

**注 8：** 实践中为加快优化，可能需要使用更短的视界。为了达到与 (2) 中 MPC-DC 表述相近的性能，可以在 (10) 的 MPC-CBF 控制设计中采用更小的 $\gamma$，并使用更短的视界。这有助于降低避障优化的复杂度，见图 4e。

---

## IV. 算例

给出 MPC-CBF 控制设计后，我们用二维双积分器避障对其进行数值验证并分析其性质，再把该控制器应用到竞技赛车问题。MPC-CBF / MPC-DC / DCLF-DCBF 问题使用求解器 IPOPT [22]、[23]。

### A. 二维双积分器避障

考虑线性离散时间二维双积分器

$$
x_{k+1}=Ax_k+Bu_k
$$

采样时间 $\Delta t$ 取 $0.2\,\mathrm{s}$。

按 (10)、(11) 为二维双积分器设计 MPC-CBF 以避开障碍，阶段代价与终端代价为

$$
q(x_k,u_k)=x_k'Qx_k+u_k'Ru_k,\qquad
p(x_N)=x_N'Px_N
$$

其中 $Q=10\cdot I_4$，$R=I_2$，$P=100\cdot I_4$。系统服从状态约束 $\mathcal{X}$ 与输入约束 $\mathcal{U}$：

$$
\mathcal{X}=\{x_k\in\mathbb{R}^n:x_{\min}\le x_k\le x_{\max}\},\qquad
\mathcal{U}=\{u_k\in\mathbb{R}^m:u_{\min}\le u_k\le u_{\max}\}
$$

上下界为

$$
x_{\max},x_{\min}=\pm 5\cdot I_{4\times 1},\qquad
u_{\max},u_{\min}=\pm I_{2\times 1}
$$

对离散时间控制屏障函数约束 (10f)，我们选择二次屏障函数做避障：

$$
h_k=(x_k(1)-x_{\mathrm{obs}})^2+(x_k(2)-y_{\mathrm{obs}})^2-r_{\mathrm{obs}}^2
$$

其中 $x_{\mathrm{obs}}$、$y_{\mathrm{obs}}$、$r_{\mathrm{obs}}$ 描述障碍的 $x/y$ 坐标与半径，$x_{\mathrm{obs}}=-2\,\mathrm{m}$，$y_{\mathrm{obs}}=-2.25\,\mathrm{m}$，$r_{\mathrm{obs}}=1.5\,\mathrm{m}$，在图 4 中画成红圆。起点与目标分别为 $(-5,-5)$ 与 $(0,0)$，在图 4 中分别标为蓝色与红色菱形。

**图 4：** 用不同控制设计让二维双积分器避开障碍。障碍为红圆，起点与目标位于 $(-5,-5)$ 与 $(0,0)$，分别标为蓝色与红色菱形。(a) DCLF-DCBF 控制器；(b) MPC-CBF，$N=1$；(c) MPC-CBF，$N=8$ 且 $\gamma=0.5$；(d) MPC-DC，$N=8$，以及四个 $N=8$、不同 $\gamma$ 的 MPC-CBF 控制器；(e) 三个 $N=5$、不同 $\gamma$ 的 MPC-CBF 控制器，以及三个不同视界 $N$ 的 MPC-DC 控制器。注意对 $N=5$，当状态接近障碍边界时 MPC-DC 变得不可行，因此其轨迹未画入 (e)。

**1) 与 DCLF-DCBF 的比较。** 为比较所提出的 MPC-CBF 与 DCLF-DCBF，我们按 (9) 为同一避障任务设计 DCLF-DCBF 控制器。

DCLF-DCBF 的设计中，用 (16) 的 $R$ 作为 (9) 的 $H$，以保证对输入有相同惩罚。DCLF-DCBF 的离散时间 CBF 约束与 MPC-CBF 相同。由于模型预测控制中的终端代价 $p$ 充当控制李雅普诺夫函数，我们把 MPC-CBF 算例中的 $p$ 选为用来构造 (9) 中离散时间 CLF 约束的控制李雅普诺夫函数。基于这些选择，比较 DCLF-DCBF 控制器与 MPC-CBF 控制器是公平的。

MPC-CBF 与 DCLF-DCBF 的仿真结果见图 4a、4b、4c。轨迹用带小圆圈的黑线表示，每个圆圈代表一步。图 4a 给出 $\gamma=0.4$ 的 DCLF-DCBF 控制器轨迹：系统直到靠近障碍才开始避障。图 4b 给出视界 $N=1$、$\gamma=0.4$ 的 MPC-CBF 控制器轨迹，与 DCLF-DCBF 控制器的轨迹相似。根据第 III-D 节的分析，DCLF-DCBF 与 $N=1$ 的 MPC-CBF 性能几乎相同，该仿真验证了这一点。图 4c 给出视界 $N=8$、$\gamma=0.4$ 的 MPC-CBF 控制器轨迹。可以看到该控制器能比 DCLF-DCBF 控制器更早驱动系统避开障碍。并且在这三个控制器中，它是唯一能在有限仿真时间内到达目标位置的。

**2) 与 MPC-DC 的比较。** 按 (2) 设计 MPC-DC 控制器，参数与前面给出的 MPC-CBF 相同，只是把离散时间 CBF 约束换成 (2f) 中的欧氏范数距离约束 $g$。函数 $g$ 与 (17) 定义的 $h$ 表达式相同。

图 4d、4e 给出 MPC-CBF 与 MPC-DC 的比较仿真。图 4d 中，$\gamma=0.1,0.2,0.3,1.0$ 的 MPC-CBF 控制器分别用蓝、橙、黄、紫线表示。MPC-DC 控制器的轨迹为黑色虚线。随着 $\gamma$ 减小，系统更早开始避障，这意味着如第 III-C 节所分析的更小安全集；另一方面，MPC-DC 的轨迹最靠近障碍。我们还注意到 MPC-DC 与 $\gamma=1$ 的 MPC-CBF 轨迹几乎相同，这验证了第 III-E 节的分析。

图 4e 给出 $N=5$、不同 $\gamma$ 的 MPC-CBF 控制器轨迹，以及不同视界 $N$ 的 MPC-DC 控制器轨迹。我们注意到更小 $\gamma$ 的 MPC-CBF 与更大视界 $N$ 的 MPC-DC 都能让系统更早避开障碍。这验证了第 III-C 节的分析：MPC-CBF 中更小的 $\gamma$ 与 MPC-DC 中更大的 $N$ 都使轨迹更早偏离障碍。我们还观察到，即使视界 $N$ 极大（例如 $N=30$），系统也只在靠近障碍时才有明显的避障行为。相反，相对较小的 $\gamma$ 就能让系统在远离障碍时就开始避障。

在图 4e 中，$N=5$、$\gamma=0.25$ 的 MPC-CBF 开始转向避障的行为与 $N=7$ 的 MPC-DC 相似。该性质在注 8 中讨论。由于离散时间 CBF 强制安全集不变，它允许用更小 $N$、更小 $\gamma$ 的 MPC-CBF 达到与更大 $N$ 的 MPC-DC 相当的性能。

**表 I：** 按预测视界、计算时间、相对障碍的最小距离以及代价积分，对 MPC-DC 与 MPC-CBF 做基准比较。MPC-DC 需要更长视界，否则系统只有在靠近障碍时才有明显避障行为。

| 控制器 | 状态 | $N$ | $\gamma$ | 均值 / 标准差 (s) | 最小距离 | 代价 |
|---|---|---|---|---|---|---|
| MPC-CBF | 已解 | 5 | 0.1 | $0.028\pm 0.012$ | 1.483 | 7.620 |
| MPC-CBF | 已解 | 5 | 0.2 | $0.028\pm 0.011$ | 0.791 | 7.464 |
| MPC-CBF | 已解 | 5 | 0.3 | $0.028\pm 0.011$ | 0.441 | 8.314 |
| MPC-CBF | 已解 | 5 | 0.4 | $0.028\pm 0.011$ | 0.288 | 8.292 |
| MPC-CBF | 已解 | 5 | 0.5 | $0.028\pm 0.010$ | 0.110 | 8.813 |
| MPC-DC | 不可行 | 5 | — | NaN | NaN | NaN |
| MPC-DC | 已解 | 7 | — | $0.033\pm 0.013$ | 0.000 | 9.102 |
| MPC-DC | 已解 | 15 | — | $0.048\pm 0.016$ | 0.000 | 8.537 |
| MPC-DC | 已解 | 30 | — | $0.062\pm 0.031$ | 0.000 | 8.528 |

表 I 从预测视界、计算时间、到障碍的最小距离以及沿轨迹的代价积分 $\sum_k u_k^\top u_k\Delta t$ 对 MPC-CBF 与 MPC-DC 做基准。可以看到 MPC-CBF 更短的预测视界带来更少的计算时间。MPC-DC 总是到达障碍边界；而 MPC-CBF 能按不同 $\gamma$ 自动设置安全裕度。在该具体场景中，MPC-CBF 沿轨迹的代价积分一般小于 MPC-DC。

### B. 竞技赛车

我们已用二维双积分器评估 MPC-CBF 设计，并与 DCLF-DCBF、MPC-DC 比较性能。接下来在更复杂场景中实现 MPC-CBF：竞技赛车。先前一些赛车控制工作 [24]、[25] 只考虑赛道上的静态障碍，而我们用 MPC-CBF 处理其他车辆这类动态障碍。

**1) 车辆模型。** 我们用曲线坐标描述竞赛中自车与其他车辆的车辆状态。本文使用 [26, 第 2 章] 的非线性侧向车辆动力学模型作为系统动力学

$$
x_{t+1}=f(x_t,u_t)
$$

其中 $x_t$、$u_t$ 表示时刻 $t$ 的状态与输入，定义为

$$
x_t=[v_{x t},\,v_{y t},\,\varphi_t,\,e_{\varphi t},\,s_t,\,e_{y t}]^\top,\qquad
u_t=[a_t,\,\delta_t]^\top
$$

其中 $s_t$ 为沿赛道中心线行驶的曲线距离，$e_{y t}$ 与 $e_{\varphi t}$ 为车辆相对路径的横向偏差与航向角误差。$v_{x t}$、$v_{y t}$、$\varphi_t$ 分别为曲线坐标系下的纵向速度、侧向速度与横摆角速度。图 5 给出该曲线坐标状态的示意。输入为纵向加速度 $a_t$ 与转向角 $\delta_t$。比赛中假设有 $K$ 辆赛车与自车竞争，用上标 $i$ 区分第 $i$ 辆（$i=1,2,\ldots,K$）竞争车辆与自车，见图 5。实现细节见附录 A。

**图 5：** 曲线坐标下自车与前车的表示。

**2) 控制设计。** 按 (10) 为该竞技赛车算例设计 MPC-CBF。阶段代价函数设计为

$$
\begin{aligned}
q(x_{t+k|t},u_{t+k|t})
&=(x_{t+k|t}-x_r)^\top Q(x_{t+k|t}-x_r)
+u_{t+k|t}^\top R u_{t+k|t}
\end{aligned}
$$

其中 $x_r=(v_t,0,0,0,0,0)$，$Q=\mathrm{diag}(10,0,0,0,0,10)$，$R=\mathrm{diag}(1,1)$。该代价函数让自车以目标速度 $v_t$ 跟踪中心线，同时最小化相对中心线的跟踪误差。

超越其他赛车的动作写成 (10f) 中的 CBF 约束。在时刻 $t$，每个 CBF $h_t^i$ 表示位于 $(s_t,e_{y t})$ 的自车与位于 $(s_t^i,e_{y t}^i)$ 的第 $i$ 辆其他赛车之间的安全准则，在曲线坐标中描述，见图 5。我们选择如下四次形式的 CBF：

$$
h_t^i=\frac{(s_t-s_t^i)^4}{(2l_1)^4}+\frac{(e_{y t}-e_{y t}^i)^4}{(2l_2)^4}-1
$$

其中假设包括自车在内的所有赛车形状为长 $2l_1$、宽 $2l_2$ 的矩形。注意我们假设对 $(s_t,e_{y t})$ 与 $(s_t^i,e_{y t}^i)$ 有完美估计。

**3) 仿真与结果。** 比赛中期望自车以目标速度 $v_t=0.6\,\mathrm{m/s}$ 跟踪中心线。MPC-CBF 视界 $N=12$，以 10 Hz 更新。系统动力学以 1000 Hz 仿真，控制器采样时间为 $0.1\,\mathrm{s}$。自车用非线性侧向车辆动力学模型仿真，控制设计则使用沿中心线线性化的动力学。仿真中部署若干赛车与自车竞争。为更好说明结果，图 1 给出带局部放大的超车快照。自车以初速 $v_0=0.2\,\mathrm{m/s}$ 从中心线原点出发，两辆其他赛车在自车前方。两车以 $0.2\,\mathrm{m/s}$ 运动，并保持相对中心线的恒定横向偏差 $e_y^i$，其中 $e_y^1=0.1\,\mathrm{m}$，$e_y^2=-0.1\,\mathrm{m}$。图 1 表明 MPC-CBF 允许自车在左右两个方向安全比赛并超车。图 6 给出速度曲线，黑色虚线为目标速度。可以看到自车在竞技赛车过程中始终试图赶上目标速度。图 1 中可以观察到两次超越前方赛车的动作。由于两辆赛车相对中心线的横向偏差相反，自车分别以右转和左转完成超车。

**图 6：** 仿真中一圈比赛的速度曲线。黑色虚线为目标速度 $v_t=0.6\,\mathrm{m/s}$。

---

## V. 结论

本文提出一种安全关键模型预测控制设计，以滚动时域方式使用离散时间控制屏障函数约束来保证安全。我们分析了其稳定性与可行性，并描述了它与 MPC-DC、DCLF-DCBF 的关系。为验证分析，我们用二维双积分器做避障，从中可以看到 MPC-CBF 优于 MPC-DC 与 DCLF-DCBF。所提出的控制逻辑还应用到更复杂场景：竞技赛车，其中自车能够比赛并安全超越其他赛车。

---

## 致谢

感谢 Ugo Rosolia 富有洞见的讨论。

---

## 参考文献

[1] A. D. Ames, J. W. Grizzle, and P. Tabuada, “Control barrier function based quadratic programs with application to adaptive cruise control,” IEEE CDC, 2014.

[2] A. Agrawal and K. Sreenath, “Discrete Control Barrier Functions for Safety-Critical Control of Discrete Systems with Application to Bipedal Robot Navigation,” RSS, 2017.

[3] F. R. Hogan and A. Rodriguez, “Reactive planar non-prehensile manipulation with hybrid model predictive control,” IJRR, 2020.

[4] N. Scianca, D. De Simone, L. Lanari, and G. Oriolo, “MPC for humanoid gait generation: Stability and feasibility,” IEEE T-RO, 2020.

[5] T. D. Son and Q. Nguyen, “Safety-critical control for non-affine nonlinear systems with application on autonomous vehicle,” IEEE CDC, 2019.

[6] U. Rosolia and A. D. Ames, “Multi-rate control design leveraging control barrier functions and model predictive control policies,” IEEE Control Systems Letters, 2020.

[7] U. Rosolia, A. Singletary, and A. D. Ames, “Unified multi-rate control: from low level actuation to high level planning,” arXiv:2012.06558, 2020.

[8] Y. Yoon, J. Shin, H. J. Kim, Y. Park, and S. Sastry, “Model-predictive active steering and obstacle avoidance for autonomous ground vehicles,” Control Engineering Practice, 2009.

[9] J. V. Frasch 等, “An auto-generated nonlinear MPC algorithm for real-time obstacle avoidance of ground vehicles,” ECC, 2013.

[10] V. Turri 等, “Linear model predictive control for lane keeping and obstacle avoidance on low curvature roads,” ITSC, 2013.

[11] U. Rosolia, S. De Bruyne, and A. G. Alleyne, “Autonomous vehicle control: A nonconvex approach for obstacle avoidance,” IEEE TCST, 2016.

[12] X. Zhang, A. Liniger, and F. Borrelli, “Optimization-based collision avoidance,” IEEE TCST, 2020.

[13] R. Grandia, A. J. Taylor, A. Singletary, M. Hutter, and A. D. Ames, “Nonlinear Model Predictive Control of Robotic Systems with Control Lyapunov Functions,” RSS, 2020.

[14] A. D. Ames 等, “Control barrier functions: Theory and applications,” ECC, 2019.

[15] G. Wu and K. Sreenath, “Safety-critical and constrained geometric control synthesis using control Lyapunov and control barrier functions for systems evolving on manifolds,” ACC, 2015.

[16] Q. Nguyen 等, “3d dynamic walking on stepping stones with control barrier functions,” IEEE CDC, 2016.

[17] A. G. Wills and W. P. Heath, “Barrier function based model predictive control,” Automatica, 2004.

[18] F. Borrelli, A. Bemporad, and M. Morari, *Predictive control for linear and hybrid systems*. Cambridge University Press, 2017.

[19] F. Allgöwer and A. Zheng, *Nonlinear model predictive control*. Birkhäuser, 2012.

[20] L. Grüne and J. Pannek, *Nonlinear model predictive control: theory and algorithms*, 2011.

[21] S. Boyd and L. Vandenberghe, *Convex optimization*. Cambridge University Press, 2004.

[22] A. Wächter and L. T. Biegler, “On the implementation of an interior-point filter line-search algorithm for large-scale nonlinear programming,” Mathematical Programming, 2006.

[23] L. T. Biegler and V. M. Zavala, “Large-scale nonlinear programming using ipopt,” Computers & Chemical Engineering, 2009.

[24] A. Liniger, A. Domahidi, and M. Morari, “Optimization-based autonomous racing of 1:43 scale RC cars,” Optimal Control Applications and Methods, 2015.

[25] R. Verschueren 等, “Towards time-optimal race car driving using nonlinear MPC in real-time,” IEEE CDC, 2014.

[26] R. Rajamani, *Vehicle dynamics and control*. Springer, 2011.

[27] U. Rosolia and F. Borrelli, “Learning how to autonomously race a car: a predictive control approach,” IEEE TCST, 2019.

---

## 附录 A. 赛车实现

如第 IV 节所述，车辆动力学由 Frenet 参考系下曲线坐标的运动学模型描述。车辆离散时间模型在时刻 $t$ 做欧拉离散，如下：

$$
\begin{aligned}
v_{x,t+1}&=v_{xt}+d_t\Bigl(a_t-\frac{1}{m}F_{yf t}\sin(\delta_t)+\varphi_t v_{yt}\Bigr)\\
v_{y,t+1}&=v_{xt}+d_t\Bigl(\frac{1}{m}\bigl(F_{yf t}\cos(\delta_t)+F_{yr t}\bigr)-\varphi_t v_{xt}\Bigr)\\
\varphi_{t+1}&=\varphi_t+d_t\Bigl(\frac{1}{I_z}\bigl(l_f F_{yf t}\cos(\delta_t)\bigr)-l_r F_{yr t}\Bigr)\\
e_{\psi,t+1}&=e_{\psi t}+d_t\Biggl(
\varphi_t-\frac{v_{xt}\cos(e_{\psi t})-v_{yt}\sin(e_{\psi t})}{1-\kappa(s_t)e_{yt}}\,\kappa(s_t)
\Biggr)\\
s_{t+1}&=s_t+d_t\Biggl(
\frac{v_{xt}\cos(e_{\psi t})-v_{yt}\sin(e_{\psi t})}{1-\kappa(s_t)e_{yt}}
\Biggr)\\
e_{y,t+1}&=e_{yt}+d_t\bigl(v_{xt}\sin(e_{\psi t})+v_{yt}\cos(e_{\psi t})\bigr)
\end{aligned}
$$

其中 $\kappa(s_t)$ 为曲率，$F_{yf t}$、$F_{yr t}$ 为时刻 $t$ 前、后轮胎侧向力：

$$
F_{yf t}=2D_f\sin\bigl(C_f\arctan(B_f\alpha_{ft})\bigr),\qquad
F_{yr t}=2D_r\sin\bigl(C_r\sin(C_r\arctan(B_r\alpha_{rt}))\bigr)
$$

（原文后轮公式如此排版。）轮胎侧偏角与系统状态、输入的关系为

$$
\alpha_{ft}=\delta_t-\arctan\Bigl(\frac{v_{yt}+l_f\varphi_t}{v_{xt}}\Bigr),\qquad
\alpha_{rt}=-\arctan\Bigl(\frac{v_{yt}-l_f\varphi_t}{v_{xt}}\Bigr)
$$

上式中 $l_f,l_r,B_f,B_r,C_f,C_r,D_f,D_r,m,I_z$ 为车辆参数。

我们指出该运动学模型高度非线性，不能直接用来写 (10b) 中的系统动力学约束。我们转而采用 [27] 提出的数据驱动方法。首先用 PID 控制器仿真车辆系统跟踪中心线：

$$
\delta_t=-k_1 e_{yt}-k_2 e_{\psi t},\qquad
a_t=k_3(v_d-v_{xt})
$$

其中 $v_d$ 可为任意正的用户定义目标速度。该 PID 控制器让车辆以目标速度跟踪赛道中心线。

然后，线性时不变动力学写为

$$
x_{t+1}=Ax_t+Bu_t
$$

其中 $A$ 与 $B$ 用 [27] 的回归方法，在我们用 PID 控制器仿真得到的轨迹上计算。该过程用时不变线性模型 (22) 近似高度非线性动力学，完全数据驱动，无需系统参数的先验知识。该线性化动力学 (22) 用于 CBF 约束所依赖的动力学 (10b)，从而减轻数值仿真的计算负担。
