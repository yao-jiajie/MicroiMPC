# Clarabel：能力清单与对本库的含义

本文罗列 [Clarabel](https://clarabel.org/stable/) 公开文档与论文里声明的全部能力，并逐条对照本库当前的窗口凸 QP（二次规划）与求解器 OSQP（开源二次规划求解器）。**不是实施计划，也不是已测结论。** 求解器仍是 OSQP；本页只回答「换成 Clarabel 能得到什么、得不到什么」。后端已作为可选实验路径接入（`MICROI_MPC_BUILD_CLARABEL` + `QpBackend`），首轮 OSQP 对照实测见 [experiments.md](experiments.md#qp-后端osqp-vs-clarabel2026-09-17)。

相关：[survey.md](survey.md) §8.2（精确小 QP 候选）、[regulate.md](regulate.md) §6–9（问题形式）、[experiments.md](experiments.md) §6/§8/§15–16（OSQP 实测）、[threads.md](threads.md)（实时路径单线程）。

官方主页：[clarabel.org/stable](https://clarabel.org/stable/)。论文：Goulart & Chen, *Clarabel: An interior-point solver for conic programs with quadratic objectives*, [arXiv:2405.12762](https://arxiv.org/abs/2405.12762)。Oxford Control 组。Apache 2.0。

## 1. 它解什么

Clarabel 是**凸锥规划的原对偶内点法**，用针对二次目标特化的齐次嵌入。标准形：

$$
\begin{aligned}
\min_{x,s}\quad
&\tfrac12 x^\top P x + q^\top x \\
\text{s.t.}\quad
& A x + s = b,\qquad s \in \mathcal{K}
\end{aligned}
$$

$P=P^\top\succeq 0$。$\mathcal{K}$ 是若干凸锥的笛卡尔积。OSQP 的盒式约束 $l\le Ax\le u$ 可以改写成非负锥 / 零锥，因此**本库每一窗的问题仍是同一个凸 QP**，不是 SQP，也不是 NLP。SQP 是非线性规划外环，内环才调用 QP 求解器；Clarabel 和 OSQP 都只做内环。

实现：原生 Julia / 原生 Rust；Rust 版提供 Python、C、C++、R 接口。CVXPY ≥ 1.5 把 Clarabel 作为 LP / SOCP 的默认求解器。

## 2. 官方声明的全部能力

下面按官方功能页与论文列出，不按对本库是否立刻有用筛选。

### 2.1 问题类（比 OSQP 宽）

| 能力 | 说明 |
| --- | --- |
| LP | $P=0$，线性规划 |
| QP | 凸二次目标 + 线性/锥约束；**本库当前形态** |
| SOCP | 二阶锥（Lorenz 锥）：$\lVert x\rVert_2 \le t$ |
| SDP | 半定锥；Julia 版完整，Rust 版经 BLAS |
| 指数锥 | $ye^{x/y}\le z$（$y>0$） |
| 幂锥 / 广义幂锥 | $x^\alpha y^{1-\alpha}\ge\lvert z\rvert$ |

OSQP 只做 LP/QP（线性盒式约束）。Clarabel 的锥集合覆盖 ECOS / SCS / MOSEK 那一类锥规划，QP 只是子集。

### 2.2 二次目标不经上境图改写

标准齐次自对偶嵌入（HSDE，ECOS / 早期 SCS / 部分锥 IPM（内点法））天然服务**线性**目标。二次目标通常要写成

$$
\min\; t \quad\text{s.t.}\quad \lVert P^{1/2}x\rVert_2^2 \le t
$$

再塞进二阶锥。$P$ 半定或有数值负特征值时，$P^{1/2}$ 失败或病态。Clarabel 把 MCP 齐次嵌入特化到二次目标，**$P$ 直接进 KKT**，不做上境图。论文把这一点当作相对 ECOS/MOSEK 在 QP 测试集上更快、更少失败的主因。

对本库：代价已经是 $\tfrac12 x^\top Px+q^\top x$，OSQP 也是直接处理 $P$。这条优势是相对 **ECOS 式 HSDE**，不是相对 OSQP。

### 2.3 齐次嵌入：不可行可证伪

内点法走嵌入问题，原问题不可行时返回 `PrimalInfeasible` / `DualInfeasible` 及证书，而不是「迭代停在某个近似点」。状态包括 `Solved`、`PrimalInfeasible`、`DualInfeasible`、`MaxIterations`、`MaxTime`。

OSQP（ADMM，交替方向乘子法）在不可行时没有同等级的证书；触到迭代上限会交回当前 iterate。本库把未收敛当安全事件，正是因为那个 iterate **不保证**满足 CBF（控制屏障函数，衡量离碰撞还有多少安全余量的函数）行。

对本库的折扣：安全约束带 $\xi\ge 0$ 后 QP **按构造常可行**——用松弛量换取可行性。这里松弛量（slack）指允许安全约束被临时突破、并为此付出惩罚的变量，正常应为 0。Clarabel 的不可行检测只有在关掉松弛量、或硬行互相矛盾时才变成产品信号。现配方里它主要变成「`Solved` vs `MaxIterations`」的简单两种情况，而不是新的不可行分支。

### 2.4 高精度：内点法 vs ADMM 尾部

ADMM / 一阶分裂（OSQP、SCS）在中等精度时代价低，高精度尾部差。原对偶内点法以牛顿步跟中心路径，小问题通常 10–30 次迭代收敛到 $10^{-8}$–$10^{-10}$。

这是对本库**最硬的一条**，见 §3。

### 2.5 任意精度

Julia：`Float32` / `Float64` / `BigFloat`。Rust：`f32` / `f64`。同一套算法可换标量类型。

本库实时路径使用 `double` + 16 ms 墙钟，BigFloat 没有位置。`f32` 未测，且 jerk 的限幅范围在 1 ms 量级只有 $0.06\,\mu\mathrm{rad}$，降精度会先影响限幅的论证。

### 2.6 线性代数后端

- 默认：自带 QDLDL（与 OSQP 同源的拟定 LDL，论文为正则化做了扩展）。轻、无外部库、开源。
- 静态正则保证 $K$ 拟定，即使 $P$ 缺秩；动态正则把主元推离 0。**稀疏模式只依赖问题结构，首次分解之后可不再分配。**
- 可选：`faer-rs` 多线程超节点 LDL；SDP 用可选 BLAS；Julia 还可接 CHOLMOD / Pardiso / HSL MA57。

对本库：默认 QDLDL 与现在 `OSQP_ALGEBRA_BUILTIN` 同族，不引入 MKL 线程池，符合 [threads.md](threads.md)「实时路径不创工作线程」。打开 faer/BLAS 才会碰到现有禁令。

### 2.7 数据热更新（结构不变）

在**维数和稀疏模式不变**时，可更新 $P,q,A,b$ 的数值（全量或按索引部分写）。$P$ 只写上三角。锥类型集合不能改。`presolve_enable` 或 `chordal_decomposition_enable` 为真时禁止更新。

这与 `OsqpSolver::update` / `updateMatrixValues` 是同一类约定：CBF 行在 `setup` 预留结构零，逐窗改数值。 Clarabel 侧必须 **关掉 presolve / chordal**，否则本库的预留行模式不可用。

### 2.8 终止回调与时间上限

可设迭代上限、时间上限，以及每步回调（提前停）。实机（上机柜）的 16 ms 时间上限可以写成求解器自己的 `MaxTime`，而不是只靠外层看 `solve_time_ms`。

### 2.9 SDP 弦分解

大半定锥按团树拆成小块。本库没有 SDP 约束，用不上；而且开了就不能走 §2.7 的数据更新。

### 2.10 工程与生态

| 项 | 内容 |
| --- | --- |
| 许可 | Apache 2.0（与 OSQP 同级） |
| 语言 | Julia / Rust 原生；C/C++ FFI（本库可链） |
| 建模 | CVXPY 默认 LP/SOCP 求解器 |
| 论文结论 | 标准 QP/锥测试集上相对一批开源和商业求解器更快、更稳；**二次目标子集优势最大** |
| 下载 | 论文称发布后数百万次（生态信号，不是本库测时） |

许可不是相对 OSQP 的优势。C++ 可链是相对「只有 Python」的优势，对本库成立。

## 3. 对本库当前 QP 真正用得上的优势

本库每一窗（见 [regulate.md](regulate.md) §6–9）：

- 决策 $\tilde w\in\mathbb{R}^{Nn}$ 加 $B$ 个松弛量，$\sim 96+B$ 变量（6 轴、$N=16$）
- $P\succeq 0$ 二次跟踪 + jerk 正则 + slack 二次项
- 常 jerk 动力学对决策量仿射 → 四盒（位置、速度、加速度、jerk 的限幅范围）与 CBF 半空间都是 $l\le Ax\le u$
- 结构一次 `setup`，每窗改 $q,l,u$ 和 CBF 行数值

在这个形态上，Clarabel 相对 **现在的 OSQP 用法** 能兑现的只有下面几条。

### 3.1 消除 ADMM 截断随机性（主收益）

16×16（16 个预测点 × 16 ms 窗长）默认 `eps=1e-4`、200 迭代，未收敛率仍约 **4.1%**（[experiments.md](experiments.md) §16）。未收敛窗的残差由最后一次 ADMM 迭代决定，**不等于**配置的 `eps`。快速靠近限幅边界时，这一点被放大成窗间 jerk 抖动（[survey.md](survey.md) §8.1）。

内点法把同一道小 QP 收到 $10^{-8}$ 量级时：

- `solver_converged` 应接近恒真，未收敛不再是常态安全事件
- 容差不必再在「限幅范围内够细」和「200 步到得了」之间折中；1e-4 配方是为 ADMM 量的
- 1 ms QP 上 `eps=1e-4` 已比 jerk 的限幅范围粗 33 倍（[mpc_config.h](../include/microi_mpc/mpc/mpc_config.h) 注释）；内点法按限幅范围去设容差，不必靠截断混过去

[survey.md](survey.md) §8.2 把 Clarabel 和 ProxQP、QPALM 并列，指的就是这一条：小 QP 精确解，直接消截断随机性。

### 3.2 解完后不必再把 $|\tilde w|$ 限制回 1 以内

OSQP 在关 polish 或触上限时曾测到 $|w/j_{\max}|=1.07$（experiments §6）。decode 必须先把 jerk 块限制到 $[-1,1]$，再解析填充。这一步限制不可微，也是抖动源之一。

高精度可行解落在限幅范围内，这种越界限制会更少触发。安全层仍要保留这道限制：换了求解器，限幅范围仍是硬约束。

### 3.3 不再受 Ruiz 预留行缩放问题的影响

`solver_scaling=0` 是因为 OSQP 的均衡因子在 `setup` 时按**全零 CBF 槽**固定算好，随后写入的梯度不参与缩放，开 scaling 反而会破坏安全约束、变慢（experiments §8、§15b）。

Clarabel 每步分解当前 KKT，不依赖「在 `setup` 时固定不变的行尺度」。预留零行仍在，但不会以同一种方式污染整窗均衡。这条是「少一个 OSQP 特有陷阱」，不是新控制律。

### 3.4 病态 slack 权

$w_\xi=10^6$、$w_{\xi,1}=10^3$ 相对跟踪权 $10^2$，Hessian 条件数差几个数量级。ADMM 的 $\rho$ 要追这个尺度（本库还开了 `adaptive_rho`，追一次就重分解）。内点法用 NT 尺度 + 正则化 LDL，对这类「硬安全约束 + 软跟踪」通常比 ADMM 稳。未在本库矩阵上测过。

### 3.5 状态码语义对齐安全事件

`Solved` / `MaxIterations` / `MaxTime` / 不可行证书比 OSQP 的 `status_val` + 残差更好接入现有检查：未收敛、残差大、`max_slack` 被抬起。若未来去掉松弛量做硬 CBF，不可行证书能区分「无运动」和「算到一半」。

### 3.6 同结构热更新，可继续预留 CBF 行

关 presolve / chordal 之后，逐窗改 $P$（零空间 cost 开时）、$A$（CBF 梯度）、$q,b$ 与现在相同。不必每窗重新分析稀疏。论文称首次 LDL 之后可不再分配——与「预分配求解器工作区」的硬规则同向，**仍需在 C++ FFI 上核实无隐式分配**。

### 3.7 墙钟可交给求解器

`MaxTime` 可直接限制在 `segment_wall_budget_s` 内。OSQP 只有迭代上限，时间是事后量的。这是工程便利，不是精度。

### 3.8 默认后端不引入线程池

自带 QDLDL、单线程牛顿步，和现在 builtin OSQP 一样不跟 MORA 抢核。前提是不要打开 faer / 多线程 BLAS。

## 4. 官方有、本库暂时用不上的能力

这些是 Clarabel 的真实优势，只是**当前用不上**。写在这里以免和 §3 混在一起。

| 能力 | 为何现在用不上 |
| --- | --- |
| SOCP | 没有 $\lVert v_{\mathrm{tcp}}\rVert_2\le v_{\max}$、力矩椭球、笛卡尔球。产品目标在关节；笛卡尔经 IK 后 `setGoal` |
| SDP / 弦分解 | 实时控制层（快层）不做 LMI（线性矩阵不等式）、不估计椭球不变集 |
| 指数锥 / 幂锥 | 没有相对熵、几何规划、风险度量进实时层 |
| 任意精度 / BigFloat | 实时 `double` |
| CVXPY 默认求解器 | 实时路径是 C++17，不经 Python 建模 |
| 比 ECOS 更快的 QP | 比较对象不是 OSQP；本库已经直接处理 $P$ |
| 商业测试集「整体更快」 | Maros–Mészáros / 锥库，不是 16×16 C12A 窗；**不能外推成实机（上机柜）更快** |

以后若把关节速度限幅收成 TCP 速率锥、或把协方差约束写进 QP，SOCP 才变成产品能力。那是改问题，不是换求解器的附赠。

## 5. 换成 Clarabel 不会自动得到的，以及代价

### 5.1 不是免费加速

16×16 已测 OSQP 均值 **3.3 ms**、峰值 **6.5 ms**，在 16 ms 预算内。内点法每次迭代分解 KKT，热启动弱。空窗（安全约束未激活、结构简单）时 ADMM 热启动（把上一窗口的解作为本窗口初值）往往代价更低。Clarabel 的优势场景是**靠近限幅边界 / 病态 / 要高精度**的窗，不是所有窗都更快。没在本库矩阵上测之前，不得把「论文更快」写成实机配方。

### 5.2 热启动是真风险

`solver_warm_start=true` 在本库是安全依赖：深穿案例上冷启动把目标误差从 10.8 mrad 增加到 **635 mrad**，间隙从 +13.0 mm 收缩到 +2.1 mm（`mpc_config.h`）。ADMM 把上一窗 iterate 当本窗初值几乎免费；内点法的中心路径初值差一个数量级，热启动研究有、工程默认弱。

若 Clarabel **冷启动也能在预算内 `Solved`**，这条风险消失。若不能，换求解器首先影响的是闭环表现，而不是先让跟踪变顺。替换前的检查必须包括：同一深穿用例、冷/热两种初值、峰值仍 $<16$ ms。

### 5.3 约束要改写成锥

$l\le Ax\le u$ 拆成 $Ax+s=b$、$s\in\mathcal{K}_{\ge 0}\times\{0\}\times\cdots$。盒式约束、等式、CBF 行各对应一块锥。`OsqpSolver` 不能 drop-in。装配、测试、残差口径都要重写。

### 5.4 一部分调参方式不再适用

`eps`、`rho`、`adaptive_rho`、`polish`、`scaling`、200 迭代上限是 ADMM 的参数。Clarabel 换成障碍参数、正则 $\epsilon$、KKT 容差、迭代/时间上限。16×16 扫参表（experiments §16）不能直接搬。`weight_jerk` 仍然要：它解决的是代价非唯一的问题，不是求解器截断。

### 5.5 FFI / 分配 / 构建

Rust 核心 + C++ wrapper（Clarabel.cpp）。要核：实时路径无堆分配、无隐式 rayon/BLAS 线程、CMake 可复现、wheel 可打包（与现在 bundle OSQP 同级）。Apache 2.0 不构成新的法务优势。

### 5.6 松弛仍在，安全论证不变

换求解器**不改变** CBF 线性化、用松弛量换取安全约束可行性、局部没有全局视野。[survey.md](survey.md) §7.4：learned 求解器不上实时路径是可验证性，Clarabel 仍是确定性凸求解器，这条拒绝不适用；但「精确解 ≠ 全局绕行」仍适用。

## 6. 和相邻选项的位置

| | 角色 | 对本库 |
| --- | --- | --- |
| OSQP（现状） | ADMM QP，热启动强，中等精度 | 已测、预算内；4% 未收敛 + 超出限幅后要再做限制 |
| **Clarabel** | 二次目标锥 IPM | 精确小 QP、锥扩展、C++ 可链；热启动弱 |
| ProxQP | 增广拉格朗日，机器人向 | 同样瞄准精确小 QP，热启动表现可能更接近现状 |
| QPALM | 增广拉格朗日 | 高精度 QP，无锥 |
| PIQP | proximal IPM，纯 QP | 病态 QP 测试集最硬之一；无 SOCP |
| HPIPM | 结构 Riccati IPM | 标准线性时变 MPC（模型预测控制）；本库是常 jerk 窗，利用不上这种结构 |
| SQP / IPOPT | NLP 外环 | 动力学已是线性常 jerk，套了等于多解同一个 QP |
| Gurobi / MOSEK | 商业 IPM | 离线对照可以，实时路径的许可与内存分配不合适 |

若目标只是「把现在这道盒式约束 QP 解准」，ProxQP / PIQP / Clarabel 都在候选名单，Clarabel 的差异化是**同一套代码以后能加锥**。若永远不打算写 SOCP，差异化变薄，应依据实测精度和热启动表现来选。

## 7. 若要换，最小工程面

1. 把 $l\le Ax\le u$ 编成锥：非负锥（盒式约束与 CBF 不等式）、零锥（若有等式）。
2. 新 `ClarabelSolver`（或求解器接口）实现 `setup` / `update` / `updateMatrixValues` / `solve`；`presolve=false`。
3. 默认 QDLDL、单线程；时间上限对准窗预算。
4. 重测：park→load、深穿、16×16 扫参表全部指标（slack、未收敛、jerk 跳、均值/峰值 ms）、冷启动深穿不得回归 635 mrad。
5. `weight_jerk` 与 slack 权另扫，不能沿用 ADMM 的 eps 故事。
6. 文档：`threads.md` 实时路径图、`tuning.md` 参数表、`technical.md` 依赖行。

未做上述对照之前，不把 Clarabel 写进默认配方。

## 8. 一句话

Clarabel 的完整优势是：**原生二次目标的锥内点法**（QP 只是其中一类）+ **高精度与不可行证书** + **结构不变的数据更新** + **Apache / C++ / 自带 QDLDL**。落到本库，能当真的只有「小凸 QP 解准，从而削弱 ADMM 截断、超出限幅后的再限制、预留行缩放」这三件事；锥、任意精度、弦分解、CVXPY 生态是储备能力。它替代不了 SQP，也还没有实机测时证明它比现在的 3.3 ms OSQP 更快。
