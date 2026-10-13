# 面向机械臂的反应式模型预测轮廓控制（RMPCC）

Junheon Yoon、Woo-Jeong Baek、Jaeheung Park

原文：arXiv:2508.09502v1 [cs.RO]，2025 年 8 月 13 日。IROS 2025。

---

## 摘要

本文提出一种机械臂路径跟随框架：反应式模型预测轮廓控制（RMPCC）。它能在动态环境中以 100 Hz 避开障碍、奇异位形与自碰撞。许多路径跟随方法依赖时间参数化，在遵守运动学极限及其他约束的同时处理碰撞与奇异回避时表现吃力；做规避机动时，期望路径与实际位置之间的误差会变得很大。因此本文把参考路径用路径参数表示，并用 RMPCC 做优化。具体地，引入控制屏障函数（CBF）以在动态环境中避碰与避奇异。基于雅可比的线性化与 Gauss-Newton Hessian 近似，使非线性 RMPCC 能以 100 Hz 求解，比当时最先进方法快约 10 倍。实验表明该框架能在真实场景中处理动态障碍，轮廓误差与加速度都较低。

---

## I. 引言

机械臂广泛用于焊接、喷涂、插孔装配等工业与研究任务，这些任务要求精确的路径跟随。与点到点任务不同，路径跟随要求连续贴住整条轨迹，约束更多。精确跟随是安全高效执行的前提，同时必须处理运动学限制以及奇异、碰撞等安全因素。

一种做法是把参考路径按时间参数化再跟踪。这类方法通常做成两层：高层轨迹生成器以较低频率生成无碰、无奇异轨迹；底层跟踪器以较高频率算控制输入。但这种结构往往难设计。把避障放在高层，更新慢，反应差；放在底层，又会在严格时序下做出突然修正。

另一种做法是用空间变量（例如弧长）而不是时间来参数化参考路径，并常与模型预测控制结合，称为模型预测轮廓控制（MPCC）。与时间参数化不同，MPCC 不对路径进度施加严格时间约束，更适合多约束环境。

本文提出 RMPCC：利用 MPCC 的优点，在多种约束下做稳健路径跟随。它用路径参数最小化相对参考路径的偏差，用 CBF 处理约束。与人工势场（APF）相比，CBF 的回避更平滑、更稳定，对名义轨迹的侵入更小。再加雅可比线性化，计算大约比 SOTA 快 10 倍，使 100 Hz 实时成为可能。仿真与真机实验表明，该方法能在 7 自由度机械臂上避开自碰、外部障碍与奇异。

后文结构：第 II 节回顾路径跟随；第 III 节预备知识；第 IV 节给出 RMPCC 及避碰约束；第 V 节讨论使 100 Hz 成为可能的雅可比线性化；第 VI 节实验；第 VII 节结论。

**图 1：** RMPCC 框架让装有液体的杯子沿参考路径（绿线）运动，同时以 100 Hz 避开奇异、自碰以及一个动态障碍（红箭头）。

---

## II. 相关工作

### A. 时间参数化的路径跟随

采样规划因概率完备而常用，但计算时间长、还要平滑，难以上线。TrajOpt、RelaxedIK 等优化方法在离散时刻施加无碰约束，再用几何近似延到连续时间，但多约束与非线性使计算很重。

为减负，有人用 MPC 做实时轨迹跟踪。Lee 等给出兼顾层级任务与奇异回避的实时 MPC，跟踪更平滑。但高层规划反应慢、底层时序严，动态条件下跟踪往往不稳。许多避障 MPC 主要面向点到点，对路径跟随帮助有限。时间参数化在实验中也常导致突然规避，并偏离参考路径。用路径参数通常更反应、更稳。

### B. 路径参数化的路径跟随

与强制时间约束的轨迹跟踪 MPC 不同，路径参数化的跟随 MPC（即 MPCC）在时间上更灵活。它已用于自动驾驶赛车绕圈、四旋翼跟复杂路径，以及机械臂跟参考并抗扰动。但这些工作多只跟位置，或假定姿态误差可忽略，安全约束也往往只有关节盒或跟踪误差界，没有显式避碰，复杂环境里不够用。

BoundMPC 用 Lie 理论同时处理位置与姿态误差并遵守笛卡尔约束，但非线性很强，控制频率大约只有 10 Hz，难以及时处理动态障碍。它还把 APF 写进代价；相对 CBF，APF 在避障时更容易侵入名义运动。

本文框架用 CBF 处理动态变化、障碍与自碰，频率 100 Hz。贡献概括为：

1. RMPCC 把 CBF 写进路径跟随，同时回避奇异、自碰与外部碰撞。
2. 雅可比线性化加 Gauss-Newton Hessian 近似达到 100 Hz，约为 SOTA 的 10 倍。

---

## III. 预备知识

### A. 模型预测轮廓控制（MPCC）

MPCC 用路径参数 $s\in\mathbb{R}$ 参数化路径，使 $p_r(s)=[x_r(s),\,y_r(s),\,z_r(s)]^\top$。要准确跟随，应最小化轮廓误差 $e_c$：机器人位置 $p_{ee}$ 与参考路径上投影点 $p_r(s_{\mathrm{proj}})$ 之间的欧氏误差（见图 2）。$s_{\mathrm{proj}}$ 不好直接求，于是引入近似 $\hat s$，其动力学为

$$
\hat s_{k+1}=\hat s_k+v_{s,k}\Delta t+\frac12\dot v_{s,k}\Delta t^2
$$

$$
v_{s,k+1}=v_{s,k}+\dot v_{s,k}\Delta t
$$

其中 $\dot v_{s,k}$ 是最优控制问题里的虚拟控制。适当调节 $\dot v_{s,k}$ 可使 $\hat s$ 收敛到 $s_{\mathrm{proj}}$。$s_{\mathrm{proj}}$ 与 $\hat s$ 之差定义为滞后误差 $e_l$。OCP 内不知道 $s_{\mathrm{proj}}$，因此把 $e_c$、$e_l$ 近似为

$$
e=p_r(\hat s)-p_{ee},\qquad
\hat e_l=\bigl(t(\hat s)^\top e\bigr)t(\hat s),\qquad
\hat e_c=e-\hat e_l
$$

其中 $t(\hat s)\in\mathbb{R}^3$ 是路径在 $p_r(\hat s)$ 处的切向量。当 $\hat e_l\to 0$ 时，$\hat e_c$ 收敛到真实 $e_c$。因此 MPCC 靠最小化 $\hat e_c$ 与 $\hat e_l$ 做准确跟随。下文省略帽号。

**图 2：** 滞后误差 $e_l$（绿）、轮廓误差 $e_c$（棕）以及总误差 $e$（红）。投影参数 $s_{\mathrm{proj}}$ 定义为使轮廓误差最小。虚线为近似误差 $\hat e_c$、$\hat e_l$。

### B. 控制屏障函数（CBF）

考虑 $\dot x=f(x,u)$。连续可微函数 $h$ 度量安全（例如自碰最小距离），安全集 $C=\{x:h(x)\ge 0\}$。若对所有 $t$ 有 $x(t)\in C$，则 $C$ 前向不变，系统安全。CBF 通过二次规划修正名义输入 $k(x,t)$：

$$
\min_u\ \frac12\|u-k(x,t)\|_2^2
\quad\text{s.t.}\quad
\dot h(x,u)\ge -\gamma(h(x))
$$

其中 $\gamma$ 为 $\mathcal{K}_\infty$ 函数。若 $h$ 只依赖广义坐标 $z$，则 $\dot h=\nabla_z h(z)^\top\dot z$。本文对 $\gamma$ 采用松弛屏障函数（RBF）：

$$
\mathrm{RBF}(h)=
\begin{cases}
-\log(h+1) & h\ge\delta \\
\beta(h;\delta) & h<\delta
\end{cases}
$$

其中 $\beta$ 为二次函数，且 $\gamma(h)=-\mathrm{RBF}(h)$。于是约束写成

$$
c_h(z)=\mathrm{RBF}(h(z))-\nabla_z h(z)^\top\dot z\le 0
$$

### C. SO(3) 流形

路径同时含平移与姿态，姿态用旋转矩阵 $R\in\mathrm{SO}(3)$ 表示。$\mathrm{SO}(3)$ 在单位元处的切空间是 $\mathfrak{so}(3)$。映射 $(\cdot)^\wedge:\mathbb{R}^3\to\mathfrak{so}(3)$ 与 $(\cdot)^\vee$ 在向量与反对称矩阵之间转换。指数 / 对数映射为

$$
\mathrm{Exp}:\mathbb{R}^3\to\mathrm{SO}(3),\quad \varphi\mapsto\exp(\varphi^\wedge)
$$

$$
\mathrm{Log}:\mathrm{SO}(3)\to\mathbb{R}^3,\quad R\mapsto\log(R)^\vee
$$

对初值旋转施加小转角 $\delta\varphi$：

$$
R=\mathrm{Exp}(\delta\varphi)\,R_{\mathrm{init}}
$$

对数映射的一阶近似为

$$
\mathrm{Log}\bigl(\mathrm{Exp}(\varphi)\mathrm{Exp}(\delta\varphi)\bigr)\approx\varphi+J_r^{-1}(\varphi)\,\delta\varphi
$$

其中 $J_r(\varphi)^{-1}$ 是 $\mathrm{SO}(3)$ 右雅可比的逆。指数映射还有

$$
\mathrm{Exp}(\varphi)\,R=R\,\mathrm{Exp}(R^\top\varphi)
$$

---

## IV. 反应式 MPCC（RMPCC）表述

RMPCC 是考虑运动学约束的 SE(3) 路径跟随策略。图 3 为整体框架。

### A. 路径样条

与弧长参数化不同，RMPCC 用归一化参数 $s\in[0,1]$，因为用弧长表示姿态不容易。给定 $P$ 个等间距路点 $T_{\mathrm{ref},1},\ldots,T_{\mathrm{ref},P}$，位置用三阶连续可微样条 $\rho_i(s)$，姿态用 $\varphi_i(s)$ 与 $\mathrm{Exp}(\cdot)$ 插值。每个参考位姿 $T_{\mathrm{ref},i}\in\mathrm{SE}(3)$ 含位置 $p_{\mathrm{ref},i}$ 与姿态 $R_{\mathrm{ref},i}$。

$$
p_r(s)=\rho_i(s),\qquad s_i\le s\le s_{i+1}
$$

$$
R_r(s)=R_{\mathrm{ref},i}\,\mathrm{Exp}(\varphi_i(s)),\qquad s_i\le s\le s_{i+1}
$$

其中

$$
\varphi_i(s)=\alpha_i(s)\,\mathrm{Log}(R_{\mathrm{ref},i}^\top R_{\mathrm{ref},i+1})
$$

$\alpha_i$ 为三次多项式，满足 $\alpha_i(s_i)=\alpha_i'(s_i)=\alpha_i'(s_{i+1})=0$ 且 $\alpha_i(s_{i+1})=1$。

### B. 系统模型

状态为关节角 $q\in\mathbb{R}^n$，输入为关节速度 $\dot q\in\mathbb{R}^n$。末端位置 $p_{ee}$ 与姿态 $R_{ee}$ 由正运动学得到，线速度 / 角速度由雅可比给出：

$$
\begin{bmatrix}v_{ee}\\ \omega_{ee}\end{bmatrix}
=
\begin{bmatrix}J_{\mathrm{pos}}(q)\\ J_{\mathrm{ori}}(q)\end{bmatrix}
\dot q
=J_{ee}(q)\,\dot q
$$

路径参数也进入系统。状态与输入定义为

$$
x=[q,\,s,\,v_s]^\top\in\mathbb{R}^{n+2},\qquad
u=[\dot q,\,\dot v_s]^\top\in\mathbb{R}^{n+1}
$$

连续时间模型是线性时不变的：

$$
\dot x=A_c x+B_c u
$$

离散化为

$$
x_{k+1}=e^{A_c\Delta t}x_k+(e^{A_c\Delta t}-I)A_c^{-1}B_c u_k=f(x_k,u_k)
$$

其中 $\Delta t$ 为机器人采样周期。

### C. 代价函数

滚动时域 OCP 的代价为阶段代价之和：

$$
J(x_{1:N},u_{1:N-1})=L_f(x_N)+\sum_{k=1}^{N-1}L(x_k,u_k)
$$

阶段 / 终端代价由三项相加：轮廓与滞后 $L_{\mathrm{cont}}$、姿态误差 $L_{\mathrm{ori}}$、输入正则 $L_{\mathrm{input}}$。

轮廓与滞后：

$$
L_{\mathrm{cont}}(x)=w_c\|e_c(x)\|_2^2+w_l\|e_l(x)\|_2^2+w_{v_s}(v_{\mathrm{desired}}-v_s)^2
$$

姿态误差：

$$
L_{\mathrm{ori}}(x)=w_o\|e_o(x)\|_2^2,\qquad
e_o(x)=\mathrm{Log}\bigl(R_r(s)^\top R_{ee}(q)\bigr)\in\mathbb{R}^3
$$

输入正则（防止臂动得过猛）：

$$
L_{\mathrm{input}}(u_k,u_{k-1})
=w_{\dot q}\|\dot q_k\|_2^2+w_{\Delta\dot q}\|\Delta\dot q_k\|_2^2+w_{\dot v_s}\dot v_{s,k}^2
$$

其中 $k=1$ 时 $\Delta\dot q_k=0$，否则 $\Delta\dot q_k=\dot q_k-\dot q_{k-1}$。

### D. 约束

安全运行施加三类约束，形式同第 III-B 节的 $c_h$。

**避奇异。** 可操作度须高于阈值：

$$
h_{\mathrm{sing}}(q)=\mu(q)-\epsilon_{\mathrm{sing}}\ge 0
$$

$$
\mu(q)=\sqrt{\det\bigl[J_{ee}(q)J_{ee}(q)^\top\bigr]}
$$

**自碰。** 杆件间最小距离须高于阈值：

$$
h_{\mathrm{self}}(q)=d_{\mathrm{self}}(q)-\epsilon_{\mathrm{self}}\ge 0
$$

$d_{\mathrm{self}}$ 由神经网络预测，见附录 I。

**环境碰撞。** 对 $L$ 根杆，与球形障碍中心的距离须高于半径加裕度：

$$
h_{\mathrm{env},l}(q,p_{\mathrm{obs}})=d_{\mathrm{env},l}(q,p_{\mathrm{obs}})-r_{\mathrm{obs}}-\epsilon_{\mathrm{env}}\ge 0
$$

$d_{\mathrm{env},l}$ 用 Neural-JSDF：网络输入障碍位置 $p_{\mathrm{obs}}$ 与关节角 $q$，输出最小距离。

最终 OCP 为

$$
\begin{aligned}
\min_{x_{1:N},\,u_{1:N-1}}\quad
&L_f(x_N)+\sum_{k=1}^{N-1}L(x_k,u_k,u_{k-1})\\
\text{s.t.}\quad
&x_1=x_{\mathrm{initial}}\\
&x_{k+1}=f(x_k,u_k)\\
&x_{\min}\le x_k\le x_{\max},\quad u_{\min}\le u_k\le u_{\max}\\
&\mathrm{RBF}(h_{\mathrm{sing}}(q_k))\le\nabla_q h_{\mathrm{sing}}(q_k)^\top\dot q_k\\
&\mathrm{RBF}(h_{\mathrm{self}}(q_k))\le\nabla_q h_{\mathrm{self}}(q_k)^\top\dot q_k\\
&\mathrm{RBF}(h_{\mathrm{env},l}(q_k,p_{\mathrm{obs}}))\le\nabla_q h_{\mathrm{env},l}(q_k)^\top\dot q_k
\end{aligned}
$$

其中 $1\le k\le N-1$，$1\le l\le L$。$N$ 为预测时域长度。

**图 3：** RMPCC 框架示意。系统模型、路径样条与 CBF 进入滚动时域优化；雅可比线性化与 Gauss-Newton Hessian 近似使 100 Hz 求解成为可能。

---

## V. 通过雅可比线性化

为实时求解非线性 OCP，采用 SQP。需要阶段代价 $L$ 与约束 $c_h$ 的梯度与 Hessian。$e_c$、$e_l$、$e_o$ 的二阶导很贵，因此用 Gauss-Newton：丢掉二阶项，只算雅可比。

总误差与切向的雅可比为

$$
\frac{\partial e}{\partial x}=\bigl[J_{\mathrm{pos}},\ -t,\ 0\bigr],\qquad
\frac{\partial t}{\partial x}=\bigl[0,\ n,\ 0\bigr]
$$

其中 $n$ 是切向对 $s$ 的导数（路径法向）。于是

$$
\frac{\partial e_l}{\partial x}=(t^\top e)\frac{\partial t}{\partial x}+t e^\top\frac{\partial t}{\partial x}+t t^\top\frac{\partial e}{\partial x}
$$

$$
\frac{\partial e_c}{\partial x}=\frac{\partial e}{\partial x}-\frac{\partial e_l}{\partial x}
$$

姿态误差雅可比（推导见附录 II）：

$$
\frac{\partial e_o}{\partial x}
\approx
\bigl[
J_r^{-1}(e_o)\,R_{ee}^\top J_{\mathrm{ori}},\quad
-J_r^{-1}(e_o)\,R_{ee}^\top\varphi_i',\quad
0
\bigr]
$$

约束 $c_h$ 对 $x$ 的梯度近似为（省略 $\nabla_x(\nabla_x h^\top\dot q)$ 以省计算）

$$
\nabla_x c_h
\approx
\Bigl[\frac{d\mathrm{RBF}(h)}{dh}\nabla_q h(q)^\top,\ 0,\ 0\Bigr]^\top
$$

对 $u$：

$$
\nabla_u c
=\bigl[-\nabla_q h(q)^\top,\ 0\bigr]^\top
$$

---

## VI. 验证实验

### A. 实验设置

7 自由度 Panda 装在移动底座上（实验中底座不用），见图 4。QP 求解器用 OSQP，全部实验 100 Hz。参数见表 I。参考路径为三维双纽线，障碍为半径 16 cm 的球，用 ArUco 标记感知。本文假定感知已独立完成，且 $p_{\mathrm{obs}}$、$r_{\mathrm{obs}}$ 准确。

**表 I：** RMPCC 参数。


| 参数      | 值  | 参数               | 值    | 参数                       | 值    |
| --------- | --- | ------------------ | ----- | -------------------------- | ----- |
| $N$       | 10  | $w_o$              | 100   | $\epsilon_{\mathrm{sing}}$ | 0.018 |
| $w_c$     | 500 | $w_{\dot q}$       | 0.002 | $\epsilon_{\mathrm{self}}$ | 1 cm  |
| $w_l$     | 100 | $w_{\Delta\dot q}$ | 10    | $\epsilon_{\mathrm{env}}$  | 1 cm  |
| $w_{v_s}$ | 2   | $w_{\dot v_s}$     | 0.1   | $v_{\mathrm{desired}}$     | 0.05  |

### B. 基线与指标

对比对象是同样写了 CBF 约束、但按时间参数化的轨迹跟踪 MPC（TT-MPC）。BoundMPC 等路径参数方法模型、表述与频率都不同，不宜直接比。

六项指标：末端加速度 $\dot v_{ee}$（平滑）、轮廓误差 $e_c$、姿态误差 $e_o$，以及可操作度 $\mu$、自碰最小距离 $d_{\mathrm{self}}$、环境最小距离 $d_{\mathrm{env}}=\min_l d_{\mathrm{env},l}$。

### C. 结果与讨论

表 III：关键步骤耗时。平均 8.71 ms，落在 100 Hz 周期内。偶发超过 10 ms（每轮实验 2–3 次），用上一拍输入兜住。一半以上时间花在 $d_{\mathrm{env}}$ 及其梯度上，因为网络大。

图 6：$\mu$、$d_{\mathrm{self}}$、$d_{\mathrm{env}}$ 始终高于阈值，说明奇异与碰撞回避生效。

约 5–15 s：臂后撤，第 4、5 杆靠近底座，自碰风险。随后接近奇异（TT-MPC 约 15–20 s，RMPCC 约 20–25 s）。最后动态障碍出现在路径上（TT-MPC 约 20–30 s，RMPCC 约 25–37 s）。

两边都用 CBF 保安全，跟踪差很多。表 II：TT-MPC 末端加速度最大 $4.18\,\mathrm{m/s}^2$，突然；RMPCC 不超过 $1.06\,\mathrm{m/s}^2$。TT-MPC 最大轮廓 / 姿态误差为 22.27 cm / 0.416 rad；RMPCC 为 1.61 cm / 0.0226 rad。

原因是 RMPCC 能实时改 $s$。TT-MPC 跟固定时间参考，不能轻易减速或倒退避障，只能大幅偏离参考。RMPCC 按臂的状态调节 $s$（图 7），运动更平滑、误差更小。

**表 II：** 三类回避场景下 TT-MPC 与 RMPCC 的最大 / 平均末端加速度、轮廓误差、姿态误差。


| 问题 | 控制器 | $\max\dot v_{ee}$ | $\mathrm{mean}\,\dot v_{ee}$ | $\max e_c$ (cm) | $\mathrm{mean}\,e_c$ (cm) | $\max e_o$ (rad)    | $\mathrm{mean}\,e_o$ (rad) |
| ---- | ------ | ----------------- | ---------------------------- | --------------- | ------------------------- | ------------------- | -------------------------- |
| 自碰 | TT-MPC | 2.83              | 0.423                        | 5.12            | 3.28                      | 0.124               | 0.0368                     |
| 自碰 | RMPCC  | 0.644             | 0.0878                       | 0.105           | 0.0672                    | $2.38\times10^{-3}$ | $1.254\times10^{-3}$       |
| 奇异 | TT-MPC | 0.450             | 0.0906                       | 22.27           | 8.18                      | 0.0108              | $1.35\times10^{-3}$        |
| 奇异 | RMPCC  | 0.865             | 0.0937                       | 0.370           | 0.158                     | $7.59\times10^{-3}$ | $2.06\times10^{-3}$        |
| 环境 | TT-MPC | 4.18              | 0.760                        | 16.2            | 9.02                      | 0.416               | 0.138                      |
| 环境 | RMPCC  | 1.06              | 0.138                        | 1.61            | 0.348                     | 0.0226              | $5.72\times10^{-3}$        |

**表 III：** 各步计算时间 $T_{\mathrm{comp}}$（ms）。


|                            | min  | max  | mean |
| -------------------------- | ---- | ---- | ---- |
| 总计                       | 5.96 | 16.7 | 8.71 |
| $d_{\mathrm{self}}$ 及梯度 | 0.56 | 5.05 | 0.72 |
| $d_{\mathrm{env}}$ 及梯度  | 3.71 | 13.6 | 4.90 |
| 线性化                     | 0.30 | 4.49 | 0.47 |
| 求解 OCP                   | 0.78 | 5.73 | 1.82 |

---

## VII. 结论与展望

本文给出动态环境下的机械臂路径跟随框架 RMPCC。相对只跟位置、安全约束很少的方法，它同时压位置与姿态误差，并回避奇异、自碰与外部动态障碍。Gauss-Newton 加雅可比线性化使 100 Hz 可靠运行，计算约为 SOTA 的 10 倍。

真机条件下轮廓误差与姿态误差都低；相对 TT-MPC，突然运动明显减少。适合要求在动态不确定条件下安全、精确操作的工业或协作场景。

当前局限是依赖准确的障碍感知。未来工作把感知不确定（噪声、分辨率）直接写进 RMPCC。

---

## 附录 I. 自碰距离网络

用 Panda 精确几何生成数据。关节盒内均匀随机采样 1000 万位形：40% 碰撞、10% 在 5 cm 内、50% 自由空间，有符号距离由 FCL 计算。全连接 ReLU 网络最小化 RMSE，近碰样本加重罚。输入 $q_{\mathrm{in}}=[q,\cos q,\sin q]\in\mathbb{R}^{3n}$。两层隐层，256 与 64 神经元。1000 轮后验证 RMSE：总体 3.09 cm（自由空间 1.66 cm，近碰 1.24 cm，碰撞 4.5 cm）。

---

## 附录 II. 姿态误差雅可比推导

在 $s_{\mathrm{init}}$、$q_{\mathrm{init}}$ 处对 $e_o$ 做一阶展开。$R_r(s)$、$R_{ee}(q)$ 相对初值做无穷小转动 $\delta\varphi$、$\delta\phi$。利用指数映射性质与 $\mathrm{Log}$ 的一阶近似，得到

$$
e_o(x)
\approx
\bar e_o
-J_r^{-1}(\bar e_o)\,\bar R_{ee}^\top\bar\varphi_i'\,\delta s
+J_r^{-1}(\bar e_o)\,\bar R_{ee}^\top\bar J_{\mathrm{ori}}\,\delta q
$$

此即正文 (30) 的来源。

---

## 参考文献（节选）

- J. Lee 等, ICRA 2023：实时 MPC 与奇异容忍层级任务。
- T. Faulwasser 等, IEEE TCST 2016：工业机械臂非线性预测路径跟随。
- A. Romero 等, IEEE T-RO 2022：四旋翼时间最优 MPCC。
- T. Oelerich 等, IJRR 2025：BoundMPC。
- A. D. Ames 等, ECC 2019：CBF 综述。
- M. Koptev 等, IEEE RA-L 2022：Neural-JSDF。
- A. Singletary 等, IROS 2021：CBF 与 APF 对比。
