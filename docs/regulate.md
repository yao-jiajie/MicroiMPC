# 可停目标镇定（SGR）

<!-- markdownlint-disable MD060 -->

本文说明**可停目标镇定**（Stoppable-Goal Regulation，SGR；代码中对应 `Regulate` 模式）。上层只给关节目标位形，不提供随时间展开的参考。每个播放窗口先把目标限制到“预测时域内能够到达并停住”的范围，再写入目标函数，并要求预测末端 $(v,a)\to 0$。

发出的命令是一系列滚动更新的短程停车计划，不是对既有轨迹的跟随。启用 CBF 后，整套快层称为 **SCM（SGR-CBF-MPC）**。选型依据见 [survey.md](survey.md)，实验数据见 [experiments.md](experiments.md)，几何合同见 [collision_avoidance_cbf.md](collision_avoidance_cbf.md)。

## 0. 机制概述

控制器在每个**播放窗**（柜上 $T=16\,\mathrm{ms}$）求解一次二次规划。决策量是未来 $N$ 个窗的常 jerk，约束是关节的位置、速度、加速度、加加速度盒与碰撞屏障。GBT 只认 1 ms 位置流：QP 不在线上逐点求，发送层把第一窗三次式按 1 ms 求值。

关键在「可停」：目标先截到本时域内到得了并且停得住，再写进目标函数。索引不前进（没有时间轴；若让索引前进，窗口会退化成跟踪当前命令）。`MicroiMPCConfig::sgr.enabled` 默认开；关掉则每窗瞄准裸 $q_g$（第 3 节的过冲形式），且 `RealtimeLoop` 不再切 MIR 着陆。只作对照，不上柜默认配方。

下文依次给出记号、问题设定、不做截断为何失效、可停集合与设定点、预测与目标函数、屏障如何经松弛进入代价、滚动与发送，以及能力边界（含未实现的换边层）。

## 1. 记号与术语

### 1.1 符号

| 符号                           | 含义                                                                                                      |
| ------------------------------ | --------------------------------------------------------------------------------------------------------- |
| $T$                          | QP 播放窗周期，柜上与 `MpcConfig` 默认均为 $16\,\mathrm{ms}$；离线参考采样默认仍为 $4\,\mathrm{ms}$ |
| $N$                          | 预测窗数，默认$16$                                                                                      |
| $H=NT$                       | 预测时域。柜上$256\,\mathrm{ms}$                                                                        |
| $\Delta t_{\mathrm{wire}}$   | 线采样，固定$1\,\mathrm{ms}$                                                                            |
| $q_0,v_0,a_0$                | 当前**已发**命令及其解析速度、加速度                                                                |
| $q_g$                        | 上层给定的关节目标                                                                                        |
| $q^\star$                    | 投影后的可停设定点                                                                                        |
| $w_k$                        | 第$k$ 窗的常 jerk，决策量                                                                               |
| $v_{\max},a_{\max},j_{\max}$ | 速度、加速度、加加速度上限                                                                                |
| $h$                          | 碰撞间隙：有符号距离减安全距离                                                                            |
| $\tilde h$                   | 扣除制动裕度后的余量，QP 看到的是它                                                                       |
| $\xi_b$                      | 第$b$ 对接触的屏障松弛                                                                                  |

立项稿把决策量写成每拍位置增量 $u_k$、把控制周期写成 $4\,\mathrm{ms}$、时域 $64\,\mathrm{ms}$。柜上改成窗常 jerk 之后，植物是三次式，时域是 $256\,\mathrm{ms}$。下面按代码写。

### 1.2 术语

**命令位置。** 控制器自己下发的位置序列，不是伺服反馈。限幅与连续性都定义在它上面。

**盒约束。** 逐轴、逐结点的区间型不等式。硬盒不带松弛，必须满足。

**松弛。** 软化某条不等式的非负变量。屏障写成「允许差一点，差多少进代价」。$\xi>0$ 是运动学盒与屏障无法同时满足，要上报，不是继续靠近的许可。

**控制屏障约束。** 要求间隙下降速率有界的不等式。局部条件，只涉及当前接触对及其梯度。

**见证点。** 最近对里位于运动体一侧的点。$\nabla_q h$ 在该点算。

**制动裕度。** 从 $h$ 里预先扣除的一段距离，按接近速度、可用减速度与端到端延迟估计。避免「约束要的减速度超过 $a_{\max}$」。

**静止到静止。** 起点与终点速度、加速度均为零。

**人工平衡。** 真实目标在当前时域内不可镇定时，先取一个时域内可镇定的中间平衡点当设定点，随滚动逼近真实目标。参见 Limón 等（Automatica, 2008）。

**bang-bang。** 最优控制量贴约束边界并在边界间切换。加加速度受限的时间最优 rest-to-rest 即为此形态。

**同伦类。** 无碰位形空间里可连续形变、不穿越障碍的路径等价类。「从左侧绕还是右侧绕」是离散决策，局部梯度跨不过去。

**过冲。** 命令越过目标位形的最大幅度。

## 2. 问题设定

被控对象在命令层是积分器链：QP 直接决策 jerk，并解析积分得到位置、速度和加速度。发送层使用并检查同一份 q/v/a/j 状态，不从位置样本重新构造导数。

SGR 没有时间轴。整个预测窗瞄准同一个静止设定点，并要求窗末停住。

GBT 固定 1 ms。带屏障的 QP 峰值约 3 ms，不能逐个线点求。柜上 $T=16\,\mathrm{ms}$、$N=16$。

## 3. 未截断设定点的失效机理

一种直接写法是把 $q_g$ 写进每个预测步的位置误差，即在长度 $H$ 上做点镇定。离散时间 MPC-CBF 文献里较常见（Zeng 等，ACC 2021）。

隐含前提是时域覆盖制动。从最高速度刹停大约

$$
t_{\mathrm{brake}}=\frac{v_{\max}}{a_{\max}}\sim 0.3\,\mathrm{s},
$$

远大于柜上 $H=256\,\mathrm{ms}$，也远大于旧的 $64\,\mathrm{ms}$ 窗。预测窗口不能覆盖完整制动过程，优化器会优先减小位置误差，滚动执行后产生过冲。若目标与当前位置之间存在障碍，较高的接近速度还会耗尽制动余量，迫使屏障使用正松弛量。

这一失效与权重无关。$v_{\max}/a_{\max}$ 对限幅的整体缩放不变。加大步长正则只能整体变慢，补不上缺失的时域。截断前后的过冲实测见 [experiments.md](experiments.md) §1。

结论是改问题形式，不是调参数。

## 4. 时域可停集合

### 4.1 构造思路

设定点取为人工平衡：时域 $H$ 内可达且可停。按轴解耦。

立项稿把每轴当成带速度、加速度盒的双积分器，**jerk 不参与**该集合，得到的是真实可停集的外近似。短时域上 jerk 往往更紧（双积分器与 jerk 盒的差一个数量级以上，见 [experiments.md](experiments.md) §2）。设定点若放在乐观端，QP 停不住，只能拿跟踪换终端代价，过冲回来。

现在 `restReachableInterval(v, v_max, a_max, j_max, H)` 按三盒一起算。集合不再是外近似。刹不住时两端收成**时域内**全力制动位移（不是全程刹停点），`can_stop=false`。

### 4.2 一维（jerk 盒）

当前速度先夹进 $v_{\max}$。从 $(|v|,a=0)$ 刹停：

$$
t_{\mathrm{stop}}=\begin{cases}
2\sqrt{|v|/j_{\max}} & |v|\le a_{\max}^2/j_{\max}\\
|v|/a_{\max}+a_{\max}/j_{\max} & \text{否则}
\end{cases}
$$

$$
d_{\mathrm{stop}}=\begin{cases}
\mathrm{sign}(v)\,|v|\sqrt{|v|/j_{\max}} & \text{三角形}\\
\mathrm{sign}(v)\bigl(|v|^2/(2a_{\max})+|v|a_{\max}/(2j_{\max})\bigr) & \text{梯形}
\end{cases}
$$

相对当前位形的可停位移区间 $[\underline d,\overline d]$ 按方向分别取“在 $H$ 内能够完成机动并停住的最远位移”：

- $t_{\mathrm{stop}}>H$：区间收到 `brakeWithin`——时域内按盒全力减速能走多远，不超过全程 $d_{\mathrm{stop}}$。瞄准全程刹停点会让 QP 为了够着它而滑行，速度掉不下来。
- $t_{\mathrm{stop}}\le H$：候选取大——先滑后刹、先刹再从静止再跳、或一条加速–滑行–制动。反向时先刹停，剩余时间按从静止出发处理。
- 窗短到两段 jerk 斜坡都铺不开（$H<2a_{\max}/j_{\max}$）时，从静止出发的 hop 被 jerk 盒封在 $j_{\max}H^3/32$。

实现见 `src/reference/regulate_setpoint.cpp`。

### 4.3 稳态速度

滚动进入巡航后，每次设定点仍须在 $H$ 内可停，故 $t_{\mathrm{stop}}(v)\le H$。梯形段上

$$
|v|\;\lesssim\;a_{\max}\bigl(H-a_{\max}/j_{\max}\bigr).
$$

柜上 $H=256\,\mathrm{ms}$、C12A 典型 $a/j=0.1\,\mathrm{s}$：轴 0 约 $0.94\,\mathrm{rad/s}$（$v_{\max}=2$ 的 47%），轴 4 约 $1.56\,\mathrm{rad/s}$（$v_{\max}=3.14$ 的 50%）。再叠终端静止项和屏障，实测巡航常落在速度盒的 30–40%。这是可停要求的代价，不是权重把 Regulate 拖成跟轨迹（详见 [experiments.md](experiments.md) §13）。旧稿的 $|v|\lesssim a_{\max}T$（$T=64\,\mathrm{ms}$）是双积分器、短窗时的同族上界。

## 5. 设定点投影

$$
q^\star_j=\mathrm{sat}\Big(q_{0,j}+\mathrm{sat}(q_{g,j}-q_{0,j},\;\underline d_j,\;\overline d_j),\;q_{\min,j},\;q_{\max,j}\Big)
$$

- $q_g$ 已在集合内：$q^\star=q_g$，后续各窗瞄准同一点，终端项收到静止。
- $q_g$ 在集合外：$q^\star$ 取朝目标最远的可停点，随滚动前移。
- 速度与 $q_g-q$ 反向，且夹取结果比 $q$ 更远离 $q_g$：锁 $q^\star=q$，窗口变成刹车，避免追赶目标一直悬在速度前方（QP 的窗输出只是被追赶的目标，不是落点；窗内填充朝它逼近，下一窗重新瞄准）。`can_stop=false` 时也锁在 $q$（紧急制动位移仍由区间本身表达）。

越关节盒的 $q_g$ 在 `setGoal` 当场拒绝。轴间耦合（碰撞）由屏障承担，不进这个投影。

## 6. 预测模型

臂轴 $n=6$。决策量是未来 $N$ 窗的常 jerk：

$$
\mathbf{w}=[w_0^\top,\ldots,w_{N-1}^\top]^\top\in\mathbb{R}^{Nn}
$$

$$
\begin{aligned}
a_{k+1}&=a_k+w_k T\\
v_{k+1}&=v_k+a_k T+\tfrac12 w_k T^2\\
q_{k+1}&=q_k+v_k T+\tfrac12 a_k T^2+\tfrac16 w_k T^3
\end{aligned}
$$

窗 $i$ 对结点 $k$（$i<k$）的基函数，令 $m=k-1-i$：位置系数为 $1/6+m/2+m^2/2$，速度系数为 $m+1/2$，加速度系数为 $1$，再分别乘 $T^3,T^2,T$。$q_0,v_0,a_0$ 来自已发送命令，而不是决策变量；若忽略这些状态，就等于每个窗口都假设从静止开始，第一窗口 jerk 会受到过强限制。

OSQP 内部求解 $\tilde w=w/j_{\max}$，约束为 $|\tilde w|\le 1$。ADMM 返回值可能因终止误差略微超过该范围，因此求解后先将 jerk 分量限制到 $[-1,1]$，再恢复物理单位。启用屏障时，最多为 $B$ 对接触各保留一个 $\xi_b\ge 0$。

旧稿的 $u_k=\Delta q$、$v=u/\Delta t$、$a=\Delta u/\Delta t$ 是同一套差分植物的增量形式。窗常 jerk 与 1 ms 三次式填充是同一条曲线，结点上的 $q,v,a$ 与填充解析值一致。

求解器装配：`PositionMpc` 构造时 `setup(P, q, A, l, u)` 一次成型，之后每窗 `update → solve`，只取 $w_0^\star$（钳盒）出窗末 $q$；1 ms 填充用同一条三次式。运行中不用 $q^{\mathrm{servo}}$ 当下一窗起点。未收敛、残差大、或 `max_slack` 抬起当安全事件；加大迭代上限不是修复。

## 7. 目标函数

窗口内 $N$ 个位置参考都是同一个 $q^\star$。索引不前进：没有时间轴；若让索引前进，窗口会退化成跟踪当前命令。

$$
\begin{aligned}
J=&\sum_{k=1}^{N} w_{t,k}\lVert q_k-q^\star\rVert_2^2
+\sum_{k=1}^{N} w_s\lVert v_k T\rVert_2^2
+\sum_{k=1}^{N} w_a\lVert a_k T\rVert_2^2
+\sum_{k=0}^{N-1} w_j\lVert w_k T\rVert_2^2\\
&+w_{tv}\lVert v_N\rVert_2^2
+w_{ta}\lVert a_N T\rVert_2^2
+\sum_b\bigl(w_\xi\xi_b^2+w_{\xi,1}\xi_b\bigr).
\end{aligned}
$$

末步跟踪 $w_{t,N}=\gamma w_t$，其余 $w_{t,k}=w_t$。步长 / 加速度项按 $vT$、$aT$ 计，与旧增量形式的 $\lVert u\rVert^2$、$\lVert\Delta u/\Delta t\rVert^2$ 同量纲。

| 参数                | 库默认             | 作用                                     |
| ------------------- | ------------------ | ---------------------------------------- |
| $w_t$             | 100                | 位置跟踪                                 |
| $w_s$             | 0                  | 速度正则；当前配方关闭                   |
| $w_a$             | 0                  | 加速度正则；当前配方关闭                 |
| $w_j$             | 1                  | jerk 正则；抑制非唯一解和窗间换向        |
| $\gamma$          | 5                  | 末步跟踪加强                             |
| $w_{tv},w_{ta}$   | 10, 1              | 终端$(v,a)\to 0$                       |
| $w_\xi,w_{\xi,1}$ | $10^6$, $10^3$ | 屏障松弛。比跟踪高数个数量级             |

rest-to-rest 在 jerk 盒下本就是 bang-bang，过冲来自时域不足而不是缺正则；但 $w_j=0$ 时 jerk 解存在明显非唯一性，容易在相邻窗口满幅换向。当前默认 $w_j=1$ 用于选出更平滑的解，不改变可停形式。测量依据见 [experiments.md](experiments.md) §15–16。

没有笛卡尔跟踪项。$P$ 在构造时一次成型；逐窗变的是 $q^\star$ 和线性项（含 $q_0,v_0,a_0$ 与当前屏障行）。

OSQP 写 $\tfrac12 x^\top Px+q^\top x$。内部 $\xi=s_\xi\tilde\xi$、$s_\xi=1/\sqrt{w_\xi}$，松弛块曲率与 $\tilde w$ 同量级。

## 8. 碰撞屏障如何进入目标函数

屏障本身不进 $J$。没有 $-w_h h$ 或 $\lVert h\rVert^2$。碰撞是关于 $w$ 的半空间；只有被允许违反时，$\xi$ 才进最后一项：

$$
h,\;\nabla_q h
\;\longrightarrow\;
\text{关于 }w\text{ 的半空间}
\;\longrightarrow\;
\operatorname{slack}(\xi)
\;\longrightarrow\;
w_\xi\xi^2+w_{\xi,1}\xi.
$$

几何怎么给出 $(h,\nabla_q h)$、制动裕度怎么扣，见 [collision_avoidance_cbf.md](collision_avoidance_cbf.md)。QP 看到的是 $\tilde h$。

### 8.1 硬形式不可行

线性化 $\tilde h(q_k)\approx\tilde h_0+g^\top s_k$，$s_k=q_k-q_0$ 对 $w$ 仿射。两类行：

| 类型     | 形式                                                    | 实现                                                                             |
| -------- | ------------------------------------------------------- | -------------------------------------------------------------------------------- |
| 预测安全 | $\tilde h_0+g^\top s_k+\xi_b\ge\varepsilon_k$         | 默认 stride 4，末步必含；$\varepsilon_k=\varepsilon_0+k\cdot 0.5\,\mathrm{mm}$ |
| 衰减     | $g^\top s_1+\xi_b\ge-\gamma_{\mathrm{cbf}}\tilde h_0$ | 只加第一窗，$\gamma_{\mathrm{cbf}}=0.05$                                       |

衰减是离散 $\dot h\ge-\beta h$；柜上 $T=16\,\mathrm{ms}$ 相当于 $\beta\approx 3.1\,\mathrm{s^{-1}}$。旧稿写成 $g^\top u_0\ge-\gamma h$，是增量植物上的同一行。

写成硬约束时，接近障碍会不可行（减速能力有限、线性化有误差），位置流上没有可下发的命令。必须软化。

### 8.2 松弛是唯一进入 $J$ 的量

每对接触一个 $\xi_b\ge 0$，量纲是米。窗内该对的全部安全行与衰减行共用它。未激活槽把 $\xi$ 上界钉在 0，避免空行给别的行买自由度。

可行时 $J_\xi=0$，碰撞约束不增加目标函数代价。发生冲突时 $J_\xi>0$，优化器在偏离 $q^\star$ 和使用正松弛量之间权衡。

### 8.3 权衡

一对接触、一步位移，略去正则：

$$
\min_{s,\,\xi\ge 0}
\; w_t\lVert q_0+s-q^\star\rVert_2^2+w_\xi\xi^2+w_{\xi,1}\xi
\quad\text{s.t.}\quad
g^\top s+\xi\ge\varepsilon-\tilde h.
$$

无障碍最优指向 $q^\star$，记 $s_{\mathrm{free}}$。

- $g^\top s_{\mathrm{free}}\ge\varepsilon-\tilde h$：$\xi=0$，屏障不起作用。
- 半空间与硬盒相交：边际买 $\xi$ 的代价在 0 处已是 $w_{\xi,1}=10^3$，把 $s$ 投回边界更便宜。$\xi=0$，$J$ 的升高全来自跟踪。这是正常避障，代价里看不见碰撞。
- 半空间与硬盒不相交：运动学约束已限制 $s$，只能使用 $\xi=\varepsilon-\tilde h-g^\top s_{\mathrm{box}}>0$。此时 $J_\xi$ 衡量运动学约束与屏障约束的不兼容程度。

第三种才是松弛要覆盖的。当前 $w_\xi=10^6$、$w_{\xi,1}=10^3$，相对 $w_t=100$ 仍使松弛成为最后手段，不会为了少量跟踪收益主动购买屏障违约。量级换算见 [experiments.md](experiments.md) §9。

线性项是精确罚。仅有二次项时，$\xi=0$ 处梯度为零，ADMM 会残留一丝正松弛。加上 $w_{\xi,1}\xi$ 后，0 处沿正方向的次梯度下界为 $w_{\xi,1}>0$；大于该行作为硬约束时的对偶乘子，则可行时 $\xi=0$。

`max_slack>kBarrierHoldM`（1 mm）或几何 $h<0$：上报，换目标或停。

### 8.4 相对阶

决策量是 $w$，$h$ 对它的相对阶是 3。一阶离散 CBF 假定下一步就能改接近速度，jerk 盒下不成立。不写高阶 CBF（会对 $w$ 变成二次 / 三次）。先从余量扣掉刹停距离和延迟行程，再把一阶行写在 $\tilde h$ 上。接近速度是当前命令的已知量，对 $w$ 仍线性。

## 9. 其余约束

对每个结点、每个轴：位置、速度、加速度、jerk 硬盒。界按行缩放写在 $l,u$ 上，避免 $A$ 里系数跨数量级。

位置是三次、速度是二次，结点盒盖不住窗内采样。位置行按 $|q''|\le a_{\max}$ 收进 $a_{\max}T^2/8$，速度行按 $|v''|\le j_{\max}$ 收进 $j_{\max}T^2/8$（chord margin）。加速度在窗内线性，结点即全域。jerk 是决策量自己的盒。

出 QP 后再经 `SafetyLimiter`：四盒求交一次夹，优先级位置 > 速度 > 加速度 > jerk。

$\lvert\nabla h\rvert$ 过小的行不激活（见证点靠近转轴）。屏障只约束沿 $\nabla_q h$ 的接近，不含「空隙在哪一侧」。

CBF 行除掉 `barrier_length_scale_m`（默认 10 mm），否则 `eps_abs` 写在米上可以停出毫米级违约。`solver_scaling=0`：带预留零行时 Ruiz 会病态。未收敛当安全事件。容差必须落在 jerk 盒 $jT^3$ 以内——旧默认 `1e-3` 在 4 ms 量级比盒还粗，闭环会随迭代上限在穿透与守住之间跳，分析见 [experiments.md](experiments.md) §6。看 `solver_primal_residual`，不要跨容差比较 `solver_converged` 计数。

安全承诺在 **QP 结点**。1 ms 填充默认不查净空。两清结点之间的间隙下探是诊断，默认不是故障。

## 10. 滚动与发送

每个播放窗：

1. 由当前 $(q,v)$ 计算 $q^\star$，并将同一个设定点写入所有预测结点；

2. 查询接触，建屏障行（含制动裕度）；

3. 更新线性项与边界，热启动求解，只取第一窗 $w_0^*$，钳回 $\lvert\tilde w\rvert\le 1$；

4. 发送层按解析三次式填 1 ms：
   $$
   q(t)=q_0+v_0 t+\tfrac12 a_0 t^2+\tfrac16 w_0 t^3,\quad
   v(t)=v_0+a_0 t+\tfrac12 w_0 t^2,\quad
   a(t)=a_0+w_0 t
   $$

5. 解析 frame 门禁：逐个检查待发的 q/v/a/j 关节盒（本库自检，不是柜端要求）；

6. 末帧解析 $(q,v,a)$ 写回估计器。不要后向差分，也不要用位置命中式末速 $3\Delta q/T$。

**着陆。** 剩余行程最长的那一轴（lead）进入 `restReachableInterval` 且 `can_stop` 后，一次 `mirPlanStates` 排出着陆轨迹并播完，不再重新瞄准。等所有轴都锁再切，会被短轴拖住，长轴已经在跟终端代价刹车，比 MIR 慢。规划失败则继续三次式，下一窗再试。

滚动的整体效果是一串短程 rest-to-rest 的拼接：目标在集合外时设定点前移；进入后锁定，终端项把 $(v,a)$ 收到零。

## 11. 性质与能力边界

设定点按轴截断，屏障在 $q_0$ 线性化。两者都不改同伦类。

- 关节直线只轻擦障碍：局部梯度能把命令推离表面，可以直接 `setGoal(q_g)`。
- 直线深穿、或动态障碍挡住当前通路：停在障碍前，残差不收敛。不要加大接近速度或放宽屏障。
- 加长 $H$ 不自动会绕。窗后段线性化失真，长时域可能更穿。
- 一旦出现正松弛量，快层保持制动，只报告 slack 和最小间隙，不自行修改设定点。恢复运动需要重新 `setGoal` 或完成停止流程。

手眼协同里，视觉更新的是下一个 $q_g$ 或下一帧凸块，不是给快层一条笛卡尔曲线。

### 11.1 换边由慢层负责

绕行需要选择从障碍哪一侧通过，窗口 QP 无法仅凭当前梯度作出这个离散决策。0.2.0 已支持离线 RRT 路点链，再由 `walkViaChain` 逐点调用 `setGoal`；在线规划线程和停滞触发重规划尚未实现。零空间为什么不能替代换边，见 [sgr_nullspace_escape.md](sgr_nullspace_escape.md)；整体能力边界见[设计前提](README.md#设计前提)。

不要在快层注入切向偏置或多种子 $\nabla h$。单层把 $H$ 拉到 2 s 变量上千、求解数十至数百毫秒，而且窗后段线性化失真。缺的是换边，不是把预测时域拉长，也不是再叠一层慢 QP。

规划跑在另一条线程，用自己的 Scene clone，经邮箱投 via。不要和快层共用可变环境。见 [threads.md](threads.md)。

**路图是预处理，离线 RRT 一条轨迹不是主控。** 静态单元铺稀疏路图、当终端代价或「有没有解」的基准，与在线避障不矛盾。把一次性 RRT 轨迹当主路径，和「只给目标」冲突，环境一变就要整条重绑。

若规划层采用序列凸化，应使用硬约束和松弛，并只在终端加入目标吸引；中间结点持续吸引目标会把轨迹重新拉向直线。非凸问题的绕行方向受初值影响，需要多个候选初值并在选定后保持侧别。MPPI 需要 GPU 和高吞吐批量几何查询，而当前逐对凸体查询不适合这种计算模式，且仍需快层硬约束兜底。

MORA 已有 RRT-Connect、lazy 校验、shortcut、经验库。粗校验只挡穿墙，浅擦留给快层 CBF。障碍会动：树会作废，要能重规划。同伦锁定；失败保持 → 减速 → 告警。终态由上层显式解除。

触发（快层只读）：连续 $K$ 窗残差不降、屏障激活或 slack 抬头、速度已在可停盒 → 标停滞。侧别一旦选定，一段时间内不许翻转。

不要用标量速度增益去「补偿」柜子跟随（旧原型量级 2）。求解器看见的 $v$ 和线上的不一致，屏障论证从这里断。柜子特性用延迟和制动裕度显式建模。

## 12. 与相关方法

- Zeng 等（ACC 2021）的「目标进每步代价」在开阔空间、低阶模型、时域够制动时成立。这里针对位置命令层、时域短于制动、且带 jerk 盒。

- 设定点对应 Limón 等（Automatica, 2008）的人工平衡。这里的平衡点限定为静止点，投影在优化之外闭式完成。

- 时间最优 rest-to-rest 可达集是经典结果。旧稿用双积分器外近似；现在把 jerk 盒写进同一区间。

- 实现上确是「MPC 加 CBF」，但不宜用这个名字指代本模式：文献里的标准写法正是第 3 节论证会过冲的那种。区分性落在设定点上，故称可停目标镇定（SGR），CBF 打开时称 SCM。

- 纯 MPC（无限幅屏障）只适用于轨迹已离线验证的工位。

- 速度级 CLF-CBF 形态上「只给目标」，但相对阶不匹配：假定速度可瞬变，失败退路「发零速」在位置流上是 jerk 违规。不借控制律，可留作离线对照基线。详细对比见 [survey.md](survey.md)。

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
- `reference()` 里是本窗跟踪目标：SGR 开时是可停设定点，关时是裸 $q_g$。不是时间轴。

### 13.2 不是引导的东西

| 名字                            | 实际是什么                                                                   |
| ------------------------------- | ---------------------------------------------------------------------------- |
| `WorkspacePlanner`            | 离线评起点→终点直线，穿障拒绝                                               |
| `mirPlan` / `mirPlanStates` | 只排时间（路点 q/v/a 冻结）：终局着陆、离线时间参数化与对照基准，不进每窗 QP |
| MORA IK                         | 笛卡尔 → 关节，发生在 `setGoal` 之前                                      |

### 13.3 代码地图

| 路径 | 内容 |
| ------------------------------------------ | ----------------------------- |
| `src/reference/regulate_setpoint.cpp` | 可停区间与$q^\star$ |
| `include/microi_mpc/mpc/mpc_config.h` | 权重与求解器容差 |
| `src/mpc/position_mpc.cpp` | 基函数、$P,A$、钳盒、CBF 行 |
| `src/mpc/osqp_solver.cpp` | setup / update / solve |
| `src/cbf/cbf_constraint_builder.cpp` | 制动裕度、截行 |
| `src/runtime/microi_mpc.cpp` | `setGoal` / `computeStep` |
| `src/runtime/realtime_loop.cpp` | 1 ms 填充、lead 轴着陆、门禁 |
| `tests/test_regulate_setpoint.cpp` | 可停区间单测 |

示例入口：

| 入口                                           | 说明                           |
| ---------------------------------------------- | ------------------------------ |
| `example/regulate_realtime.cpp`              | 上柜 16×1 ms                  |
| `example/python/regulate_realtime.py`        | 预演后上柜                     |
| `example/python/dynamic_obstacle_cbf.py`     | 固定拓扑动态障碍闭环与 MORA 点动 |
| `example/python/teach_pendant.py`            | 示教器记关节（不是引导）       |

## 14. 0.3.0 Track 与 SGR 的关系

0.2.0 的 Regulate 是 0.3.0 Track 的静止特例：参考窗口 $\{q_{r,k}\equiv q^\star\}$（$v_r=a_r=j_r=0$）+ 静终端。Track 把参考换成带时间的状态序列，代价增加 $q/v/a/j$ 前馈与偏差项，终端跟踪 nominal 而不是强制 $(v_N,a_N)\to0$；CBF 行、四盒、松弛、限幅与 1 ms 填充完全复用（`ReferenceMode::{Regulate, Track}`）。`Fallback` 回到 SGR 的静止语义，并优先执行已验证的 `StoppableBackup` 制动 rollout，没有可用 rollout 时才用可停保持。

安全边界不因 Track 变化：CBF 只约束预测 command，nominal 只进代价；`max_slack` 门限、发送门禁和二类停止不变。参考准入、名义邮箱、最迟窗口进度与每窗回退验证见 [trajectory_tracking_visual_guidance.md](trajectory_tracking_visual_guidance.md)。
