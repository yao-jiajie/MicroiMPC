# 窗 QP 的三种求解算法：ADMM、齐次自对偶内点法与近端内点法

本文说明 MicroiMPC 的三个 QP 后端（OSQP、Clarabel、PIQP）在数学上如何求解同一道窗二次规划，以及这些算法性质在本库的实时闭环里表现为什么现象。前半部分是算法原理，后半部分是本库的接线、实测与选型。

后端由 `MpcConfig::qp_backend` 选择（`kOsqp` / `kClarabel` / `kPiqp`），三者都编进库，产品默认是 Clarabel。锥形式的扩展能力、其他候选求解器与构建注意见 §10，问题形式与条件数审计见 [qp_form_report.md](qp_form_report.md)，数字出处是 [experiments.md](experiments.md) §5 与 `CHANGELOG.md` 0.4.0。

---

## 1. 问题陈述

### 1.1 窗 QP

每个 16 ms 控制周期求解

$$
\begin{aligned}
\min_{x\in\mathbb{R}^n} \quad & f(x) = \tfrac12 x^\top P x + q^\top x \\
\text{s.t.} \quad & l \le Ax \le u,
\end{aligned}
\tag{1}
$$

其中 $P \succeq 0$，$l_i \in \mathbb{R}\cup\{-\infty\}$，$u_i \in \mathbb{R}\cup\{+\infty\}$。决策量 $x = (\tilde w, \xi)$：$\tilde w = w / j_{\max}$ 是未来 $N$ 拍的无量纲常 jerk，$\xi \ge 0$ 是 CBF 松弛。约束矩阵 $A$ 分三块：

1. 由常 jerk 三次式递推得到的 $q, v, a, j$ 盒子。它们对 $\tilde w$ 是线性的，因为 $(q_k, v_k, a_k)$ 是 $(q_0, v_0, a_0)$ 与 $\tilde w_{0:k-1}$ 的仿射函数；
2. CBF 安全行 $g_k^\top \Delta q_k + \xi_k \ge b_k$ 与衰减行，梯度 $g_k$ 来自 MORA 的最近点对；
3. 预留但当前未启用的 CBF 槽位，写作 $l_i = -\infty,\ u_i = +\infty$。

稀疏结构在 `configure` 时冻住，数值每窗重写。换后端不改变 (1) 本身：参考、CBF 线性化、松弛权都不动。

### 1.2 最优性条件

引入乘子 $y \in \mathbb{R}^m$，(1) 的 KKT 条件是

$$
\begin{aligned}
& Px + q + A^\top y = 0, \\
& l \le Ax \le u, \\
& y_i \ge 0 \ \text{若}\ (Ax)_i = u_i,\quad y_i \le 0 \ \text{若}\ (Ax)_i = l_i,\quad y_i = 0 \ \text{若}\ l_i < (Ax)_i < u_i .
\end{aligned}
\tag{2}
$$

(1) 是凸问题，满足 (2) 的 $x$ 就是全局最优。三个算法的区别在于用什么方式逼近 (2)，以及在逼近途中停下时，返回的点违反 (2) 的哪一部分：

- ADMM 在停机前的迭代点满足投影后的可行性，违反的是一致性 $Ax = z$ 与平稳性；
- 内点法在停机前的迭代点严格满足松弛与乘子的正性，违反的是互补性，不可行起点的版本还同时违反原可行性。

这一差别直接决定了本库物理验收看到的现象（§5）。

### 1.3 本库特有的数值结构

- **权重跨度大**：跟踪权 $10^2$、jerk 权 $10^{-1}$，松弛二次权 $10^6$、线性权 $10^3$，Hessian 的对角元跨七个数量级；
- **约束近似线性相关**：同一最近点对在相邻结点上的梯度 $g_k$ 方向很接近；位置、速度、加速度盒又都是同一组 $\tilde w$ 的累积和；
- **活动集随窗变化**：CBF 行每窗重新查询，行的数值与有效数都在变；
- **时间预算硬**：一个窗 16 ms，还要留给碰撞查询、MIR 参考与 1 ms 填充。

---

## 2. OSQP：算子分裂与交替方向乘子法

### 2.1 分裂

OSQP（Stellato 等，2020）引入辅助变量 $z = Ax$，把 (1) 写成

$$
\min_{x, z} \ \tfrac12 x^\top P x + q^\top x + \mathcal{I}_{\mathcal{C}}(z)
\quad \text{s.t.} \quad Ax = z,
\qquad \mathcal{C} = [l, u],
$$

其中 $\mathcal{I}_{\mathcal{C}}$ 是盒子的指示函数。二次部分光滑，指示函数不光滑但投影 $\Pi_{\mathcal{C}}$ 是逐分量截断，代价 $O(m)$。ADMM 把这两部分交替处理。

### 2.2 迭代

对罚参数 $\rho > 0$、近端参数 $\sigma > 0$ 与松弛因子 $\alpha \in (0, 2)$，OSQP 的一步是

$$
\begin{aligned}
&\begin{bmatrix} P + \sigma I & A^\top \\ A & -\rho^{-1} I \end{bmatrix}
\begin{bmatrix} \tilde x^{k+1} \\ \nu^{k+1} \end{bmatrix}
=
\begin{bmatrix} \sigma x^k - q \\ z^k - \rho^{-1} y^k \end{bmatrix}, \\
&\tilde z^{k+1} = z^k + \rho^{-1}\left(\nu^{k+1} - y^k\right), \\
&x^{k+1} = \alpha \tilde x^{k+1} + (1-\alpha) x^k, \\
&z^{k+1} = \Pi_{\mathcal{C}}\!\left(\alpha \tilde z^{k+1} + (1-\alpha) z^k + \rho^{-1} y^k\right), \\
&y^{k+1} = y^k + \rho\left(\alpha \tilde z^{k+1} + (1-\alpha) z^k - z^{k+1}\right).
\end{aligned}
\tag{3}
$$

第一行的系数矩阵是拟定的（quasi-definite），对任意对称置换都存在 $LDL^\top$ 分解，不需要主元选取。$\rho$、$\sigma$、$P$、$A$ 不变时，它只分解一次，之后每步是两次三角回代加一次投影，单步代价 $O(\operatorname{nnz}(L))$。这就是 ADMM 单步便宜的原因。

### 2.3 收敛

(3) 可以看作对一个平均算子做不动点迭代（Douglas–Rachford 分裂）。对凸问题，只要 (1) 可解，迭代就收敛，任意初值都可以。收敛速率在一般凸情形下是次线性的：原 / 对偶残差的遍历平均以 $O(1/k)$ 下降。满足强凸或误差界一类条件时是线性的，但线性收缩因子由问题条件数和 $\rho$ 共同决定。本库的问题条件数差（§1.3），因此前几十步下降很快，最后几位小数很慢，这就是常说的「尾巴」。

停机判据是

$$
\|Ax^k - z^k\|_\infty \le \varepsilon_{\text{abs}} + \varepsilon_{\text{rel}} \max\{\|Ax^k\|_\infty, \|z^k\|_\infty\},
$$

$$
\|Px^k + q + A^\top y^k\|_\infty \le \varepsilon_{\text{abs}} + \varepsilon_{\text{rel}} \max\{\|Px^k\|_\infty, \|A^\top y^k\|_\infty, \|q\|_\infty\}.
$$

迭代上限先到时，返回的是最后一次迭代点。这个点的 $z^k$ 在盒子内，但 $x^k$ 本身只满足 $Ax^k \approx z^k$，差多少由截断那一步的原残差决定。

### 2.4 自适应罚参数、均衡与抛光

- **自适应 $\rho$**：按原残差与对偶残差之比调整 $\rho$，使两者同量级。每改一次 $\rho$，(3) 的系数矩阵就要重新分解；
- **Ruiz 均衡**：求解前对 $P, A$ 做对角缩放 $D, E$，降低条件数。缩放因子在 `setup` 时根据当时的矩阵算出；
- **抛光（polish）**：根据当前的乘子符号猜活动集，在约化 KKT 系统上解一次等式约束 QP，把解推到高精度。它要额外一次分解，而且活动集猜错时不起作用。

### 2.5 不可行判定

OSQP 通过相邻迭代差 $\delta y^k = y^k - y^{k-1}$、$\delta x^k = x^k - x^{k-1}$ 检测不可行（Banjac 等，2019）。问题原不可行时，$\delta y^k$ 收敛到一个满足 $A^\top \delta y = 0$、$u^\top \max(\delta y, 0) + l^\top \min(\delta y, 0) < 0$ 的方向，这就是 Farkas 证书。这个判据是渐近的：差分序列需要足够多步才稳定到可判定的程度。在 200 步上限下，不可行的窗通常还没触发证书就先打满迭代。从外面看，它和「可行但没算完」都是 `OSQP_MAX_ITER_REACHED`。

### 2.6 热启动

ADMM 对初值没有要求，所以把上一窗的 $(x, z, y)$ 平移一拍作为本窗初值是自然的做法。相邻两窗的最优解只相差 16 ms 的状态演化，初值离不动点很近，稳态窗口几十步就停。这是 ADMM 在嵌入式 MPC 里被广泛采用的主要原因。

---

## 3. 内点法与 Clarabel

### 3.1 障碍与中心路径

把 (1) 的每个有限界写成带非负松弛的等式：

$$
Ax + s = b, \qquad s \ge 0,
\tag{4}
$$

这里 $b$ 由有限的 $u_i$ 与 $-l_i$ 叠成，对应的 $A$ 行带正负号。对偶变量记为 $z \ge 0$。KKT 条件的互补部分 $s_i z_i = 0$ 是非光滑的。内点法把它扰动成

$$
Px + q + A^\top z = 0,\qquad Ax + s = b,\qquad s \circ z = \mu \mathbf{1},\qquad (s, z) > 0,
\tag{5}
$$

对每个 $\mu > 0$，(5) 有唯一解 $(x(\mu), s(\mu), z(\mu))$。这条曲线叫中心路径；$\mu \to 0$ 时它收敛到 (1) 的最优解。$\mu$ 等价于对数障碍 $-\mu \sum_i \log s_i$ 的权。

### 3.2 牛顿步与预测–校正

在当前点对 (5) 线性化，得到

$$
\begin{bmatrix} P & A^\top \\ A & -W \end{bmatrix}
\begin{bmatrix} \Delta x \\ \Delta z \end{bmatrix}
= \begin{bmatrix} r_x \\ r_z \end{bmatrix},
\qquad W = \operatorname{diag}(s / z),
\tag{6}
$$

再由 $\Delta z$ 回代出 $\Delta s$。步长取「到边界比例」规则：沿方向走到使某个 $s_i$ 或 $z_i$ 归零的最大步长，再乘 $\tau \approx 0.99$，保证新点严格在内部。Mehrotra 预测–校正先解一次 $\mu = 0$ 的仿射方向，用它估计能下降多少，再取中心化参数 $\sigma = (\mu_{\text{aff}} / \mu)^3$，并加二阶校正项解一次同样的系数矩阵。两次求解共用一次分解。

理论上，短步路径跟随法达到 $\varepsilon$ 精度需要 $O(\sqrt{m}\log(1/\varepsilon))$ 步。实用的预测–校正通常 10 到 50 步，几乎与问题规模无关，而且在最优点附近呈超线性收敛。

### 3.3 每步必须重新分解

(6) 的对角块 $W$ 每步都变，所以每步都要重新做数值分解。符号分解可以复用，因为稀疏结构不变。$\mu \to 0$ 时，活动约束的 $s_i \to 0$、$z_i$ 有界，$W_{ii} \to 0$；非活动约束的 $W_{ii} \to \infty$。$W$ 越来越病态，实现上要靠静态正则、动态正则与迭代精化维持分解的数值稳定。内点法的单步代价因此远大于 ADMM，但步数少一到两个数量级。

### 3.4 为什么内点法难热启动

内点法的收敛依赖迭代点靠近中心路径，即各分量的 $s_i z_i$ 相近。上一窗的最优解在活动约束上几乎满足 $s_i z_i = 0$，贴着边界。拿它当初值时，第一次牛顿方向会立刻撞到边界，步长被到边界比例规则压得极小，迭代要先花很多步回到中心。这是内点法热启动研究的已知难点。工程上常见的做法仍然是每次冷启动，从一个良好居中的点出发。

### 3.5 Clarabel：齐次自对偶嵌入

Clarabel（Goulart 与 Chen，2024）求解的是带二次目标的锥规划

$$
\min_x \ \tfrac12 x^\top P x + q^\top x \quad \text{s.t.}\quad Ax + s = b,\ s \in \mathcal{K},
$$

$\mathcal{K}$ 是非负锥、二阶锥、指数锥、幂锥与半定锥的笛卡尔积。本库只用非负锥，即 (4)。

它不直接解 (5)，而是解一个齐次自对偶嵌入（HSDE）：引入标量 $\tau \ge 0$、$\kappa \ge 0$，把原问题、对偶问题与对偶间隙条件合成一个总是可行的齐次系统。二次目标使嵌入里间隙那一行含有 $x^\top P x / \tau$ 这一项，因此它不再是线性锥规划里那种纯线性齐次系统，这是 Clarabel 相对早期锥求解器的扩展之处。嵌入的解有两种结局：

- $\tau > 0$：$(x, s, z) / \tau$ 就是原问题的最优原 / 对偶解；
- $\tau = 0,\ \kappa > 0$：得到一条射线，它是原不可行或对偶不可行的证书。原不可行的证书是满足 $A^\top z = 0$、$b^\top z < 0$、$z \in \mathcal{K}^*$ 的 $z$。

不可行因此不需要额外判据，它在同一次内点迭代里以 $\tau \to 0$ 的形式出现，步数与可行问题相当。本库日志里的 `status = 2` 就是这种原不可行证书。

非负锥上的 Nesterov–Todd 缩放就是 $W = \operatorname{diag}(\sqrt{s/z})$ 的对称形式。线性系统用 QDLDL 分解，配静态与动态正则、迭代精化。Clarabel 默认先做 Ruiz 均衡；本库的包装保留这个默认。因为每窗都重新构造问题，缩放随当窗数据重算，不会出现 OSQP 那种缩放被第一窗冻住的问题。

---

## 4. PIQP：近端乘子法与内点法的结合

### 4.1 动机

标准内点法的 KKT 矩阵 (6) 在约束线性相关时会奇异或接近奇异：$A$ 行秩不足时，$\begin{bmatrix} P & A^\top \\ A & -W \end{bmatrix}$ 在 $W$ 的活动部分趋零时失去正则性。本库的 CBF 行、近似平行的相邻结点梯度、累积形式的盒子都会造成这种结构（§1.3）。

### 4.2 近端乘子法

PIQP（Schwan、Jiang、Kuhn、Jones，2023）基于 Pougkakiotis 与 Gondzio（2021）的内点–近端乘子法（IP-PMM）。以等式约束 $Ax = b$ 为例（不等式加松弛后同理），近端乘子法在第 $k$ 次外层迭代求解

$$
\min_x \ \mathcal{L}_{\rho,\delta}(x;\ \xi^k, \lambda^k)
= f(x) - (\lambda^k)^\top (Ax - b) + \tfrac{1}{2\delta}\|Ax - b\|^2 + \tfrac{\rho}{2}\|x - \xi^k\|^2,
$$

其中 $\xi^k$ 是上一次的原变量估计，$\lambda^k$ 是乘子估计，$\rho > 0$ 是原近端参数，$\delta > 0$ 是对偶正则参数。原近端项使子问题强凸；$\tfrac{1}{2\delta}$ 那一项是增广拉格朗日罚，它的对偶形式是对乘子加近端项 $\tfrac{\delta}{2}\|\lambda - \lambda^k\|^2$。子问题解出后令 $\xi^{k+1} = x$，$\lambda^{k+1} = \lambda^k - \delta^{-1}(Ax - b)$。原近端项与对偶近端项分别给原、对偶两侧加了正则，外层迭代的收敛不要求约束线性无关。

IP-PMM 的关键是不把每个子问题解到底：每次外层迭代只做一步内点牛顿步，同时减小障碍参数 $\mu$ 和正则参数 $\rho, \delta$。牛顿系统变成

$$
\begin{bmatrix}
P + \rho I & A^\top & G^\top \\
A & -\delta I & 0 \\
G & 0 & -(W + \delta I)
\end{bmatrix},
\tag{7}
$$

对任意 $\rho, \delta > 0$ 都是拟定的，因此 $LDL^\top$ 分解始终存在，与 $A$、$G$ 的秩无关。这就是 PIQP 在病态与约束相关问题上稳健的来源。Pougkakiotis 与 Gondzio 在其假设下给出了该方法的多项式迭代复杂度。

### 4.3 PIQP 的问题形式与停机

PIQP 直接接受

$$
\begin{aligned}
\min_x \quad & \tfrac12 x^\top P x + c^\top x \\
\text{s.t.} \quad & Ax = b,\quad h_l \le Gx \le h_u,\quad x_l \le x \le x_u .
\end{aligned}
$$

双边不等式是原生的：每一行有上下两个松弛与乘子，但仍是同一条 $G$ 行，不需要像 (4) 那样把一行拆成两行。它也是不可行起点内点法，初始点不必原可行。

停机要求三项同时满足：原残差、对偶残差、对偶间隙。每一项是绝对或相对容差满足其一即可。不可行判定来自近端更新的停滞：乘子长时间不再更新、原近端残差比值超过阈值（默认 0.9），同时正则化后的原残差已经很小，就报原不可行。对偶不可行同理。

### 4.4 与 Clarabel 的差别

两者都是内点法，都有不可行证书，每步都重新分解。差别在：

- **约束形式**：Clarabel 把有限的双边行拆成两条非负锥行；PIQP 保留一条 range 行。行数不同，KKT 规模不同；
- **正则来源**：Clarabel 靠 HSDE 保证有解，靠静态 / 动态正则保证分解；PIQP 靠近端项 $\rho, \delta$ 让 (7) 在结构上就拟定；
- **锥**：Clarabel 能扩展到二阶锥等；PIQP 只解 QP；
- **热启动**：PIQP 支持无分配的 `update` 再解，可以接近上一次的解重新开始；Clarabel 没有这个接口。

---

## 5. 算法性质在本库里表现为什么

### 5.1 截断点的含义不同

| | 截断 / 停机时违反的是 | 本库看到的现象 |
| --- | --- | --- |
| OSQP | $Ax = z$ 的一致性与平稳性 | $x$ 解码出的 jerk 可以探出盒子，交叉基准上 $\max\lvert w/j_{\max}\rvert = 1.07$；加速度行越出物理余量时整窗 `kLimitViolation`（`status = 7`） |
| Clarabel | 只在 `Solved` 时交出点 | 容差内，盒子内；否则求解失败，不交候选 |
| PIQP | `Solved` 时同上；`MAX_ITER` 时不可行起点的原残差还没收敛 | 候选交出，由物理行验收决定能否执行 |

本库不在一个分量上修补后发出去。任何后端的候选都要过同一道物理行验收：硬的 $q/v/a/j$ 行越出数值余量，整窗拒绝。

### 5.2 不可行的表现不同

松弛权有限时，CBF 行总可以用 $\xi$ 买可行，所以真正的原不可行来自硬的运动学盒，或硬 CBF（松弛锁零）。OSQP 在短上限下很难给出证书（§2.5），看起来像没收敛；Clarabel 和 PIQP 在十几到几十步内给出证书（§3.5、§4.3）。硬 CBF 时，这一差别就是「这道题无解」与「ADMM 还没算完」之间的差别。

### 5.3 热启动与条件数

ADMM 的优势完全来自热启动（§2.6）。本库测过：深穿场景上关掉 `solver_warm_start`，目标误差从 10.8 mrad 涨到 635 mrad，间隙从 +13.0 mm 收到 +2.1 mm。

ADMM 对条件数敏感（§2.3）。本库又不得不关掉 OSQP 的 Ruiz 均衡：CBF 行在 `setup` 时是零行，均衡因子按零行算出，之后写进来的梯度被错误缩放。代价是病态窗更容易在 200 步内走不完。同一条贴墙运动，均衡开着时 16000 步能留 15.4 mm 间隙，200 步会穿到 −51.2 mm，截断点并不遵守 CBF 行；16000 步本身要 173 ms。

两种内点法每窗重新构造问题，缩放或正则随当窗数据走，不受这一限制。

### 5.4 容差

内点法在最优点附近超线性收敛，收紧容差只多几步：Clarabel 从 $10^{-4}$ 收到 $10^{-8}$ 大约多两步，$10^{-6}$ 相对 $10^{-4}$ 大约多 0.5 ms。ADMM 的线性尾巴使同样的收紧在 200 步上限下更常打满。

库默认 `solver_eps_abs = 1e-6`，`solver_eps_rel = 1e-4`。相对容差只给 OSQP 用，所以选中 OSQP 时实际停机点仍靠近 $10^{-4}$。Clarabel 把 `solver_eps_abs` 映射到 `tol_gap_abs`、`tol_gap_rel`、`tol_feas`；PIQP 的 `eps_abs` 与 `eps_rel` 都取 `solver_eps_abs`。

---

## 6. 本库的接线

| | 交给求解器的形式 | 每窗怎么调用 | 迭代打满 | 墙钟上限 |
| --- | --- | --- | --- | --- |
| OSQP | 原样 $l \le Ax \le u$ | 第一次 `setup`，之后只更新 $q, l, u$ 与变化的 $A$ 数值；热启动开 | 交出候选 | 无 |
| Clarabel | 有限界拆成非负锥，行数约翻倍 | 每窗重建，冷启动，默认均衡 | 不交候选 | `clarabel_time_limit_s`，超时即失败 |
| PIQP | 一行对应一条 range 行；两边都开的槽位在 `setup` 前删掉；$x_l, x_u$ 不用 | 每窗新建求解器，`setup` + `solve`，冷启动；`update` 接口没用 | 交出候选 | 无，只有 `max_iter` |

PIQP 的删行值得单独说明：两边都超过 $10^{30}$ 的行若留在 $G$ 里，PIQP 会把它清零并逐行打警告；在 `setup` 前删掉与之等价，且少一次无用的预条件与分解。PIQP 调用稀疏接口（稀疏 LDL），不用稠密 Cholesky，也不用面向多级 MPC 的 `sparse_multistage`。

状态映射：

| 后端 | 接受为候选 | 直接失败 |
| --- | --- | --- |
| OSQP | `SOLVED`、`SOLVED_INACCURATE`、`MAX_ITER_REACHED` | 原 / 对偶不可行（含 inaccurate）、非凸 |
| Clarabel | `Solved`、`AlmostSolved` | 其余，含原不可行（2）、迭代上限、超时 |
| PIQP | `PIQP_SOLVED`（1）、`PIQP_MAX_ITER_REACHED`（−1） | 原 / 对偶不可行、数值问题、其余 |

OSQP 与 PIQP 的截断点都可能在验收时被拒；Clarabel 截断直接失败。三者的 `converged` 诊断都只在完全收敛时为真。

---

## 7. 实测

### 7.1 16×16 交叉基准（OSQP 与 Clarabel）

出处 [experiments.md](experiments.md) §5，旧配方，两边容差都是 $10^{-4}$。PIQP 当时还没接上：

| | 均值 | P99 | 平均迭代 | 触迭代上限 | jerk 相对盒子 |
| --- | ---: | ---: | ---: | ---: | --- |
| OSQP，热启动 | 0.78 ms | 2.33 ms | 43 | 4.1% | 最大 1.07，要事后夹 |
| Clarabel，冷启动 | 1.85 ms | 3.60 ms | 14 | 0 | $\le 1$ |

带 CBF 的 $N=16$ 大窗：OSQP 均值 2.18 ms、30 个窗未收敛；Clarabel 均值 8.14 ms、峰值 14.85 ms、未收敛 0。最小间隙两边都约 +15 mm。

最紧的一窗（9 条 CBF、零初速、直接给交叉目标）：OSQP 在 200 步停在松弛 38.5 mm，Clarabel 14 步到 45.9 mm；把 OSQP 放到 1075 步后，两边 jerk 差到 0.53 rad/s³。截断去掉之后是同一个最优点，这与 §1.2 的凸性论证一致：分叉来自截断，不来自问题。

Clarabel 在 $N=16$ 上慢，是三项叠加：

1. **没有迭代复用**。Clarabel.rs v0.11.1 的 `solve()` 每次都从 `default_start()` 出发，没有接收外部原对偶初值的入口；`update_P/A/q/b` 只替换数据，下次仍从默认初值开始。
2. **本库一次一解**。每窗按有限界重新展开非负锥（行数约翻倍），重做 Eigen 到 CSC 的拷贝、KKT 符号与数值分解和初始点求解。由容差扫描估计，12 轴 $N=16$ 的固定开销约 3 ms，每次内点迭代约 0.37 ms。
3. **单步贵**。OSQP 52.3 步 / 2.18 ms，约 0.04 ms 一步；Clarabel 14.1 步 / 8.14 ms，摊销固定开销后约 0.58 ms 一步。容差从 $10^{-4}$ 收到 $10^{-8}$ 只多约 2 步，精度不是变慢的主因。

要缩短 Clarabel 的时间，需要固定锥结构（未用的行用零系数加正的 $b$ 占住）、只用 `update_*` 改数据、避免每窗重建；即便如此也得不到 ADMM 那种迭代热启动。

### 7.2 双臂窗（PIQP 与 Clarabel）

出处 `CHANGELOG.md` 0.4.0。运动与 §7.1 不同，没有 OSQP 列，不能和 §7.1 横比：

| | 12 轴，均值 / P99 | 6 轴，每道 QP |
| --- | --- | --- |
| PIQP | 11.0 / 14.8 ms | 4.2 ms |
| Clarabel | 16.4 / 20.9 ms | 7.1–8.0 ms |

差距与 §4.4 的结构差别一致：Clarabel 的 KKT 行数约翻倍，PIQP 保留 range 行。12 轴上 PIQP 的 P99 已经贴近 16 ms 窗。

### 7.3 双臂交叉闭环

2026-09-22，`example/python/dual_arm.py --mode 6d --backend clarabel`（参考 `direct`）：没有再出现加速度盒上的 `kLimitViolation`，136 窗到达，末端误差 1.5 mrad；臂间最小距离 −57.8 mm，峰值松弛 237 mm，每个窗都有 CBF 行起作用。两实例 6 轴的失败对照里，OSQP 与 Clarabel 的最小间隙都在 −78 mm 附近。

---

## 8. 换后端不能解决的问题

**松弛。** 松弛权有限时，(1) 的精确最优解可以就是「把松弛买满、几何上已经穿进去」。求解精度只决定解得多接近这个最优点，不改变最优点本身。§7.3 的穿入在 Clarabel 下仍然存在；PIQP 解到 `PIQP_SOLVED` 时面对的是同一组松弛行，穿入不会因为少拆几行锥而消失。

**递归可行性。** 单窗解得准不等于闭环跑得完。衰减率 $\gamma = 0.2$ 叠加 Clarabel 的一组闭环在第 33 窗停下（[qp_form_report.md](qp_form_report.md) §8）：失败原因从 `kLimitViolation` 换成了求解失败。PIQP 若停在 `MAX_ITER`，还可能走 OSQP 那条路：点交出来，再被物理行拒绝。

**局部性。** 三个求解器都只求 (1) 的最优解，(1) 只看见当前这几条 $\nabla h$。绕到障碍另一侧是慢层的事。

**时间预算。** 内点法的单步代价（§3.3）在大窗上显现：Clarabel 在 $N=16$、CBF 打开时峰值 14.9 ms；双臂 12 轴 PIQP 的 P99 14.8 ms，Clarabel 20.9 ms。空窗且热启动有效时，OSQP 仍然最短。

---

## 9. 选型

产品默认 Clarabel，是用每窗的时间换两件事：截断点不再探出盒子，以及同一套锥代码以后能加二阶锥。若这道题永远只是盒式约束，PIQP 少一次行翻倍，双臂计时更短，并且在约束相关时有结构上的正则；它在本库里没有热启动接线，也没有墙钟上限。OSQP 保留作热启动对照，它是三者中唯一在稳态窗口靠热启动把均值压到 1 ms 以内的后端。

使用方式：

- C++：`MpcConfig::qp_backend = QpBackend::kOsqp / kClarabel / kPiqp`；
- Python：`cfg.mpc.qp_backend = mim.QpBackend.OSQP / CLARABEL / PIQP`；
- 示例：`example/python/dual_arm.py --backend osqp|clarabel|piqp`，`example/python/dual_arm_logistics.py` 与 `example/python/track_realtime.py` 顶部的 `BACKEND`；
- 同题对照：被拒的窗可以冻住后换后端重放，`replay_rejected_qp(backend, max_iter, tol)`。这排除了闭环热启动历史的影响，是比较三种算法的干净方式；
- 容差扫描：`tools/benchmark_solver_eps.py`。

只对某个后端有意义的旋钮：

| 旋钮 | 生效后端 |
| --- | --- |
| `polish`、`solver_rho`、`adaptive_rho`、`solver_scaling`、`solver_warm_start`、`solver_eps_rel` | OSQP |
| `clarabel_time_limit_s` | Clarabel |
| `solver_eps_abs`、`max_solver_iterations` | 三者都用 |

`weight_jerk` 三者都要保留。它消除的是代价在 jerk 方向上的非唯一性，与任何求解器的截断无关。

---

## 10. 锥扩展、其他候选与工程注意

### 10.1 Clarabel 有、本库暂时用不上的能力

这些是 Clarabel 的真实优势，但当前的窗 QP 用不上：

| 能力 | 为何现在用不上 |
| --- | --- |
| 二阶锥（SOCP） | 没有 $\lVert v_{\mathrm{tcp}}\rVert_2\le v_{\max}$、力矩椭球、笛卡尔球。产品目标在关节；笛卡尔目标经 IK 后再给关节目标 |
| 半定锥 / 弦分解 | 快层不做线性矩阵不等式，不估计椭球不变集 |
| 指数锥 / 幂锥 | 没有相对熵、几何规划、风险度量进实时层 |
| 任意精度 | 实时路径只用 `double` |
| CVXPY 默认求解器 | 实时路径是 C++17，不经 Python 建模 |
| 公开测试集上整体更快 | Maros–Mészáros 与锥测试集不是 16×16 C12A 窗，不能外推成柜上更快 |

以后若把关节速度限幅换成 TCP 速率锥，或把协方差约束写进 QP，二阶锥才成为产品能力。那是改问题，不是换求解器的附赠。若这道题永远只是盒式约束，Clarabel 相对 PIQP 的差异化就变薄，应按实测精度与时间来选。

### 10.2 相邻候选

| 求解器 | 类型 | 对本库 |
| --- | --- | --- |
| ProxQP | 增广拉格朗日，机器人方向 | 同样瞄准小规模精确 QP，热启动表现可能更接近 OSQP；未接入 |
| QPALM | 增广拉格朗日 | 高精度 QP，无锥；未接入 |
| HPIPM | 利用 Riccati 结构的内点法 | 面向标准线性时变 MPC；本库决策是常 jerk 窗，约束写成稠密的累积形式，用不上这种阶段结构 |
| SQP / IPOPT | 非线性规划外环 | 动力学已是线性常 jerk，套一层等于多解同一个 QP |
| Gurobi / MOSEK | 商业内点法 | 离线对照可以；实时路径的许可与内存分配不合适 |

### 10.3 工程注意

- **构建**：Clarabel.cpp v0.11.1（含 Clarabel.rs 与 `cargo vendor` 的全部 crate）在 `thirdparty/Clarabel.cpp`，是必编依赖，需要 rustc $\ge 1.70$，断网可编。PIQP v0.6.4 在 `thirdparty/piqp`，header-only 加模板实例化，没有 Rust。OSQP 走系统或 vcpkg 的 `find_package(osqp)`。升级步骤见 `thirdparty/README.md`。
- **线程**：三者都用自带的单线程分解（OSQP、Clarabel 用 QDLDL，PIQP 用改写的 SuiteSparse LDL），不和 MORA 抢核。不要打开 Clarabel 的 faer 或多线程 BLAS。
- **分配**：Clarabel 与 PIQP 当前每窗重建问题，求解路径上有堆分配；这与「实时路径预分配」的规则有差距，上柜前要么改成固定结构加 `update_*`，要么确认分配时间计入窗预算。见 [threads.md](threads.md)。
- **许可**：OSQP 与 Clarabel 是 Apache-2.0，PIQP 是 BSD-2-Clause。分发时保留各自的版权声明与许可文本。

---

## 参考文献

1. B. Stellato, G. Banjac, P. Goulart, A. Bemporad, S. Boyd. OSQP: An operator splitting solver for quadratic programs. *Mathematical Programming Computation*, 12(4):637–672, 2020.
2. G. Banjac, P. Goulart, B. Stellato, S. Boyd. Infeasibility detection in the alternating direction method of multipliers for convex optimization. *Journal of Optimization Theory and Applications*, 183:490–519, 2019.
3. S. Boyd, N. Parikh, E. Chu, B. Peleato, J. Eckstein. Distributed optimization and statistical learning via the alternating direction method of multipliers. *Foundations and Trends in Machine Learning*, 3(1):1–122, 2011.
4. P. J. Goulart, Y. Chen. Clarabel: An interior-point solver for conic programs with quadratic objectives. arXiv:2405.12762, 2024.
5. S. Mehrotra. On the implementation of a primal-dual interior point method. *SIAM Journal on Optimization*, 2(4):575–601, 1992.
6. Y. Ye, M. J. Todd, S. Mizuno. An $O(\sqrt{n}L)$-iteration homogeneous and self-dual linear programming algorithm. *Mathematics of Operations Research*, 19(1):53–67, 1994.
7. Y. Nesterov, M. J. Todd. Self-scaled barriers and interior-point methods for convex programming. *Mathematics of Operations Research*, 22(1):1–42, 1997.
8. R. Schwan, Y. Jiang, D. Kuhn, C. N. Jones. PIQP: A proximal interior-point quadratic programming solver. *62nd IEEE Conference on Decision and Control (CDC)*, 1088–1093, 2023.
9. S. Pougkakiotis, J. Gondzio. An interior point-proximal method of multipliers for convex quadratic programming. *Computational Optimization and Applications*, 78:307–351, 2021.
10. J. Nocedal, S. J. Wright. *Numerical Optimization*, 2nd ed., Springer, 2006.
