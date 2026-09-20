# MicroiMPC 系统架构、控制理论与安全屏障技术讲义

## 摘要

本讲义系统阐述 **MicroiMPC** 面向工业机器人（以 JBT C12A 六自由度机械臂为基准硬件）手眼协同作业的**全栈控制理论、状态空间规划、构型空间安全屏障与实时通信架构**。

讲义围绕四个核心控制命题展开：
1. **优化列式与代数拓扑**：模型预测控制（MPC）在分段常加加速度（jerk）决策空间下的状态转移方程、目标函数与四阶物理盒约束；
2. **相空间渐近收敛保证**：在无显式时序轨迹输入下，可停目标镇定（SGR）如何通过相空间可停车集合投影构造无超调人工平衡点；
3. **构型空间几何屏障映射**：基于欧几里得距离与见证点几何雅可比的一阶控制屏障函数（CBF）构建、相对阶 3 减速预留裕度与精确罚函数松弛机制；
4. **系统分层与并发隔离**：实时控制内核（16 ms 宏周期 / 1 ms 微周期）、慢速全局拓扑规划层（RRT-Connect）与底层硬件通信时序之间的解耦契约。

---

## 1. 系统控制命题与工程公理

### 1.1 物理与控制通道的三大基本约束

1. **底层微秒级位置流接收特性**：
   机器人底层驱动控制柜（Agilebot GBT）严格接收固定周期 $\Delta t_{\mathrm{wire}} = 1\,\mathrm{ms}$ 的关节位置设定值。伴随下发的速度与加速度仅用于底层伺服环路的前馈控制，控制柜**不执行跨周期的动力学导数连续性与饱和截断**。因此，指令流的所有物理限幅与高阶平滑性必须由上位控制算法提供自洽性数学保证。
2. **感知几何信息的局部灵敏度本质**：
   在任意控制周期，三维几何引擎（MORA/FCL）仅能返回当前构型邻域内的局部带符号欧几里得距离 $h(q)$ 及其外法向接触雅可比 $\nabla_q h(q)$。该信息仅描述当前位形局部梯度方向，**不包含非凸障碍物后方的全局拓扑连通性**。
3. **时域截断与物理制动不对称性**：
   为兼顾凸优化求解器的计算延迟（标准配置求解时间约 $1 \sim 3\,\mathrm{ms}$），控制宏步设为 $T = 16\,\mathrm{ms}$，预测时域步数设为 $N = 16$，绝对前瞻时间为：
   $$H = N T = 16 \times 0.016\,\mathrm{s} = 0.256\,\mathrm{s}$$
   而机械臂在物理极值速度下完成完全受控刹停所需的时间 $t_{\mathrm{brake}} \approx \frac{v_{\max}}{a_{\max}} + \frac{a_{\max}}{j_{\max}} \approx 0.33 \sim 0.43\,\mathrm{s}$。
   由于 **$H < t_{\mathrm{brake}}$**，有限时域截断导致朴素的目标追踪优化器必然面临终端动能无法在时域内收敛的动力学过冲风险。

---

## 2. 预测时域常加加速度（Jerk）二次规划内核

设关节自由度为 $n$（单臂 $n=6$）。以各轴分段常加加速度向量序列为直接决策变量：
$$\mathbf{w} = \begin{bmatrix} w_0^\top, & w_1^\top, & \dots, & w_{N-1}^\top \end{bmatrix}^\top \in \mathbb{R}^{Nn}$$

### 2.1 精确三重积分状态转移模型
在预测时域步长 $T$ 内，$w_k$ 恒定，状态沿解析三次多项式方程精确演化：
$$\begin{aligned}
a_{k+1} &= a_k + w_k T \\
v_{k+1} &= v_k + a_k T + \frac{1}{2} w_k T^2 \\
q_{k+1} &= q_k + v_k T + \frac{1}{2} a_k T^2 + \frac{1}{6} w_k T^3
\end{aligned}$$

- **初始状态自洽性**：时域初值 $(q_0, v_0, a_0)$ 严格绑定上一控制周期实际下发的第 16 个毫秒采样点的解析值，隔离闭环伺服编码器测量噪声与通信滞后对高阶导数的影响；
- **变量非量纲化平衡**：决策量在优化器内部变换为 $\tilde{w}_j = w_j / j_{\max, j} \in [-1, 1]$，消除由于各关节物理极值差异诱发的条件数畸变。

---

## 3. 相空间可停车集合与人工平衡设定点投影（SGR）

为根除有限时域截断导致的动力学过冲，系统在将目标点注入优化器前，执行相空间可停车集合投影算子：

```text
  全局目标构型 q_g 
         │
         ▼
  ┌───────────────── 相空间动力学解析投影算子 ─────────────────┐
  │  1. 考虑加速度与加加速度饱和极限，计算当前制动相轨迹        │
  │  2. 求解时域 H 内可达且能够将速度、加速度完全归零的极值位移 │
  │     [d_min_j, d_max_j]                                      │
  └──────────────────────────────┬──────────────────────────────┘
                                 │
                                 ▼
                     人工平衡设定点 q* (当前窗无超调目标)
```

### 3.1 一维极限相轨迹解析推导
对每个关节独立求解，从状态 $(v_0, a_0=0)$ 出发，施加 bang-bang jerk 饱和控制达到完全静止的最短时间与位移为：
$$t_{\mathrm{stop}} = \begin{cases} 2\sqrt{\frac{|v_0|}{j_{\max}}}, & |v_0| \le \frac{a_{\max}^2}{j_{\max}} \\ \frac{|v_0|}{a_{\max}} + \frac{a_{\max}}{j_{\max}}, & |v_0| > \frac{a_{\max}^2}{j_{\max}} \end{cases}$$

$$d_{\mathrm{stop}} = \operatorname{sgn}(v_0) \cdot \begin{cases} |v_0|\sqrt{\frac{|v_0|}{j_{\max}}}, & \text{三角形相轨迹} \\ \frac{|v_0|^2}{2 a_{\max}} + \frac{|v_0| a_{\max}}{2 j_{\max}}, & \text{梯形相轨迹} \end{cases}$$

当 $t_{\mathrm{stop}} > H$ 时，可停车集合上界直接收紧为时域内全力制动能够到达的位移 $d_{\mathrm{brakeWithin}}(H)$。设定点 $q^\star$ 随机械臂运动平滑滚动前推，彻底消灭末端过冲振荡。

---

## 4. 控制屏障函数（CBF）在优化内核中的代数装配

在二次规划中，几何安全约束并不作为直接惩罚项进入目标函数，而是表述为对决策量 $\mathbf{w}$ 的线性半空间不等式组。

### 4.1 制动预留裕度与相对阶降维
由于距离函数对加加速度的系统相对阶为 3，算法引入解析制动预留裕度构造有效安全余量 $\tilde{h}$：
$$\tilde{h}_0 = h(q_0) - \frac{\max(0, v_n)^2}{2 a_n^{\mathrm{eff}}} - \max(0, v_n) \tau_{\mathrm{delay}}$$
- 法向闭合速度：$v_n = -\nabla_q h(q_0)^\top v_0$；
- 保守减速度下界：$a_n^{\mathrm{eff}} = a_{\min} \|\nabla_q h(q_0)\|_2$。

### 4.2 精确双惩罚松弛量机制（Exact Penalty Formulation）
优化器针对第 $b$ 个活动接触对引入非负松弛标量 $\xi_b \ge 0$：
$$g_b^\top (q_k - q_0) + \xi_b \ge \varepsilon_k - \tilde{h}_0$$
目标函数中的安全松弛惩罚为：
$$J_{\mathrm{slack}} = \sum_{b=1}^B \left( w_{\xi} \xi_b^2 + w_{\xi,1} \xi_b \right)$$
- **线性项 $w_{\xi,1} = 10^3$（精确罚函数）**：提供非零次梯度下界，保证在可行域内部 $\xi_b$ 严格恒等于零，杜绝数值漂移；
- **二次项 $w_{\xi} = 10^6$**：确保松弛仅作为极端工况下的渐近降级手段。当 $\xi_b > 1\,\mathrm{mm}$ 时触发系统停滞报警。
| MPC | 终端位置权重倍率 | 5 |
| 求解器 | `eps_abs` / `eps_rel` | $10^{-4}$ / $10^{-4}$ |
| CBF | 环境安全距离 | 15 mm |
| CBF | 自碰撞安全距离 | 1 mm |
| CBF | 安全约束行上限 | 12 |
| CBF | 每组最近对上限 | 2 |
| CBF | 预测点（QP 时域上的离散时刻，每个预测点间隔一个控制窗）步长 | 2 |
| CBF | 制动延迟裕度 | 0 |
| CBF | 松弛量二次 / 线性权重 | $10^6$ / $10^3$ |
| CBF | 安全约束长度归一化尺度 | 10 mm |
| 安全 | 松弛量停止阈值 | 1 mm |
| 通信 | 轨迹采样周期 | 1 ms |
| 通信 | 每段采样点数 | 16 |

环境安全距离由 `CollisionQuery` 扣除一次，不能在 `CbfConfig` 中重复扣除。实机示例把 ACK 超时配置为 0.15 s；这与通用客户端结构体的初始值不是同一层配置。

## 2. 窗口常 jerk MPC

### 2.1 决策变量

设机械臂关节数为 $n=6$。每个预测窗口内的 jerk 保持不变，决策变量为

$$
\mathbf{w}=
\begin{bmatrix}
w_0^\top & w_1^\top & \cdots & w_{N-1}^\top
\end{bmatrix}^\top
\in\mathbb{R}^{Nn}.
$$

状态按三重积分器递推：

$$
\begin{aligned}
a_{k+1} &= a_k+w_kT,\\
v_{k+1} &= v_k+a_kT+\frac{1}{2}w_kT^2,\\
q_{k+1} &= q_k+v_kT+\frac{1}{2}a_kT^2+\frac{1}{6}w_kT^3.
\end{aligned}
$$

窗口初始状态 $(q_0,v_0,a_0)$ 来自上一段实际发送命令的解析末状态，而不是伺服反馈。原因是所有连续性约束都定义在命令序列上；若改用伺服状态，QP 的初值就与本库自己维护的命令历史不一致。

实现中将 jerk 归一化为

$$
\tilde w_j=\frac{w_j}{j_{\max,j}},
$$

从而得到简单的盒约束 $|\tilde w_j|\le 1$（盒子约束指位置、速度、加速度、jerk 的限幅范围）。OSQP（一种求解二次规划的开源求解器）返回后仍需把 jerk 分量限制到 $[-1,1]$，避免迭代误差变成线上超限。

### 2.2 目标函数

在一个预测窗口内，所有位置预测点都跟踪同一个 SGR 设定点 $q^\star$，而不是一条随时间前进的参考轨迹。目标函数可写为

$$
\begin{aligned}
J ={}& \sum_{k=1}^{N} w_{t,k}\lVert q_k-q^\star\rVert_2^2
+\sum_{k=1}^{N} w_v\lVert v_kT\rVert_2^2
+\sum_{k=1}^{N} w_a\lVert a_kT\rVert_2^2 \\
&+\sum_{k=0}^{N-1} w_j\lVert w_kT\rVert_2^2
+w_{tv}\lVert v_N\rVert_2^2
+w_{ta}\lVert a_NT\rVert_2^2 \\
&+\sum_b\left(w_\xi\xi_b^2+w_{\xi,1}\xi_b\right).
\end{aligned}
$$

其中末步位置权重为普通位置权重的 5 倍。当前 $w_v=w_a=0$；速度和加速度只在预测终端被惩罚。这样既允许中间过程正常运动，又推动窗口末端回到静止。

jerk 正则项的作用不是改变可停车集合（从当前状态出发，能在位置、速度、加速度限幅内停下来的状态集合），而是在多组近似等价的解中选择更平滑的一组。实验表明，若 $w_j=0$，相邻窗口的 jerk 容易在盒约束两端反复切换。

### 2.3 硬约束

每个预测点都满足关节位置、速度、加速度和 jerk 的盒约束：

$$
q_{\min}\le q_k\le q_{\max},\qquad
|v_k|\le v_{\max},\qquad
|a_k|\le a_{\max},\qquad
|w_k|\le j_{\max}.
$$

这些约束不带松弛量。位置是三次函数，速度是二次函数，仅约束窗口端点可能漏掉窗口内部的极值。因此实现对位置和速度边界加入弦高裕度，使预测点约束能够覆盖 1 ms 采样区间。

QP 之后还有 `SafetyLimiter` 和发送前解析状态校验。它们是执行层的最后检查，不代替 QP 内的约束。

## 3. 可停车目标镇定 SGR

### 3.1 为什么不能直接追远目标

如果把真实目标 $q_g$ 直接写入每个预测点，优化器只看得到 256 ms 内的位置误差。由于完整制动过程可能超出时域，最优解倾向于快速接近目标，而把停车问题留给下一次滚动求解。重复执行后会产生过冲；若目标方向上存在障碍，还会提前耗尽制动余量，迫使 CBF 使用松弛量。

这不是单纯的权重问题。增大 jerk 权重可以让运动整体变慢，但不能补上预测时域中缺失的停车过程。解决方法是改变设定点，而不是继续调跟踪权重。

### 3.2 时域内可停车集合

SGR 对每个关节独立计算一个位移区间

$$
[\underline d_j,\overline d_j],
$$

其含义是：从当前 $(v_j,a_j)$ 出发，在时域 $H$ 内满足速度、加速度和 jerk 三类约束，并能回到静止状态时，可到达的位移范围。

这里必须显式考虑 jerk。若只使用速度和加速度约束，短时域下得到的集合会明显偏大，设定点虽然在近似集合内，真实 QP 却未必能够停住。

真实目标在该区间上的投影为

$$
q_j^\star=
\operatorname{sat}\left(
q_{0,j}+\operatorname{sat}
\left(q_{g,j}-q_{0,j},\underline d_j,\overline d_j\right),
q_{\min,j},q_{\max,j}
\right).
$$

其物理含义很直接：

- 目标已在可停车集合内时，直接以真实目标为设定点；
- 目标在集合外时，取朝目标方向最远、但仍能在时域内停住的点；
- 当前速度与目标方向相反，且投影会使设定点进一步远离目标时，将设定点锁在当前位置，先制动；
- 当前状态无法在时域内完全停车时，同样优先制动，并报告 `can_stop=false`。

### 3.3 滚动执行与末段收尾停稳

每个窗口都规划一条“从当前运动状态到预测末端静止”的轨迹，但实际只执行第一窗口。因此，整个过程不是许多彼此独立的静止到静止轨迹，而是一系列连续滚动的 to-rest 计划。

当剩余行程最长的关节进入可停车区间后，系统尝试调用 `mirPlanStates` 生成一次性的多轴同步收尾停稳轨迹。规划成功后完整播放，不再逐窗重新瞄准；规划失败则继续使用 MPC，下一窗口再尝试。

MIR 只负责在目标固定不变之后做时间参数化，不参与每个窗口的 QP，也不决定目标位形。

## 4. CBF 的几何输入

### 4.1 安全余量与梯度

对一个碰撞对，定义

$$
h(q)=d(q)-d_{\mathrm{safe}},
$$

其中 $d(q)$ 是有符号最近距离，$d_{\mathrm{safe}}$ 是要求保留的安全距离。安全集合为

$$
\mathcal C=\{q\mid h(q)\ge 0\}.
$$

关节梯度由最近接触对的分离法向和运动侧最近点 Jacobian 得到：

$$
\nabla_q h=J_v^\top\hat n.
$$

$J_v$ 只取最近点 Jacobian 的线速度部分，$\hat n$ 指向间隙增大的方向。$\nabla_q h$ 的第 $j$ 个分量表示关节 $j$ 正向转动一个单位角度时，间隙的一阶变化量。

### 4.2 查询流程

`CollisionQuery` 的处理顺序如下：

1. 对 MORA 场景中的凸体进行完整最近距离查询，关闭 early exit；
2. 根据最近点和法向计算点 Jacobian，得到 $\nabla_q h$；
3. 每个 link 或工具组保留最近的两对接触；
4. 丢弃梯度过小、关节运动难以改变间隙的退化行；
5. 按剩余余量排序，最多保留 12 对进入 QP。

静态障碍从设备 URDF 声明的凸分解片段加载。动态障碍与静态障碍使用同一查询链；运行期只允许更新预注册刚体的世界位姿。点云、分割和在线凸分解属于 MORA，不在 MicroiMPC 中重复实现。

最近距离可写为多个局部距离函数的下包络：

$$
d(q)=\min_i d_i(q).
$$

因此距离值通常连续，但最近特征切换时梯度可以不连续。迟滞和可选 soft-min 可以缓和接触对切换，但不能把局部几何变成全局路径信息。

## 5. CBF 如何进入 QP

### 5.1 从连续条件到离散条件

标准一阶 CBF 条件为

$$
\dot h+\beta h\ge 0,
$$

它保证安全余量不会以过快的速度下降。但 MicroiMPC 的决策量是 jerk，而 $h$ 只依赖位置，一阶 CBF 不能直接约束 jerk。

#### 为什么相对阶是 3

command 层模型为

$$
\dot q=v,\qquad \dot v=a,\qquad \dot a=w,
$$

其中 $w$ 是 jerk。令

$$
g(q)=\nabla_q h(q),\qquad
H_h(q)=\nabla_q^2 h(q),\qquad
\mathcal T_h(q)=\nabla_q^3 h(q).
$$

在最近接触特征保持不变、$h$ 三次可微的局部邻域内，对 $h(q)$ 连续求导可得

$$
\dot h=g^\top v,
$$

$$
\ddot h=v^\top H_hv+g^\top a,
$$

$$
h^{(3)}=g^\top w+3a^\top H_hv+\mathcal T_h[v,v,v].
$$

jerk $w$ 直到 $h^{(3)}$ 中才显式出现，因此距离安全约束相对于当前控制量的相对阶为 3。

#### 三阶 HOCBF（高阶控制屏障函数）的标准形式

高阶 CBF 递归定义为

$$
\begin{aligned}
\psi_0 &= h,\\
\psi_1 &= \dot\psi_0+\alpha_1(\psi_0),\\
\psi_2 &= \dot\psi_1+\alpha_2(\psi_1),\\
\psi_3 &= \dot\psi_2+\alpha_3(\psi_2)\ge 0,
\end{aligned}
$$

并要求初始状态位于

$$
\psi_0\ge0,\qquad \psi_1\ge0,\qquad \psi_2\ge0
$$

的交集中。若取线性 class-$\mathcal K$ 函数 $\alpha_i(s)=k_i s$，最终约束可展开为

$$
h^{(3)}
+(k_1+k_2+k_3)\ddot h
+(k_1k_2+k_1k_3+k_2k_3)\dot h
+k_1k_2k_3h
\ge0.
$$

代入 $h^{(3)}$ 后，约束对当前 jerk 仍然是仿射的：

$$
g^\top w\ge
-3a^\top H_hv
-\mathcal T_h[v,v,v]
-c_2\ddot h-c_1\dot h-c_0h,
$$

其中 $c_2=k_1+k_2+k_3$、$c_1=k_1k_2+k_1k_3+k_2k_3$、$c_0=k_1k_2k_3$。因此，HOCBF 并非不能写进 QP；困难在于右端所需几何量和可行性条件。

以一维关节朝固定边界运动为例，令安全余量

$$
h(q)=q_{\mathrm{wall}}-q,
$$

并取 $k_1=k_2=k_3=\lambda>0$。此时

$$
\dot h=-v,\qquad \ddot h=-a,\qquad h^{(3)}=-w,
$$

三阶 HOCBF 退化为一个 jerk 上界：

$$
w\le -3\lambda a-3\lambda^2v+\lambda^3h.
$$

当机器人以正速度接近边界时，$v>0$ 会压低允许 jerk；当前加速度仍朝向边界时，$a>0$ 会进一步收紧约束；距离 $h$ 较大时，$\lambda^3h$ 则允许更多运动。这个例子说明 HOCBF 同时编码了距离、接近速度和加速度，比只约束 $h$ 更早开始制动。

对真实机械臂，$h(q)$ 不是上述线性函数。它由最近凸体对、最近点和法向共同决定，因此 $H_h$、$\mathcal T_h$ 以及接触特征切换都必须进入实现；这正是理论公式和当前工程接口之间的主要差距。

#### 当前为什么不采用 HOCBF

**高阶几何导数不可用。** MORA 当前稳定提供 $h$、分离法向和点 Jacobian，因此可以得到 $g=\nabla_q h$，但不提供 $H_h$ 和 $\mathcal T_h$。用有限差分估计这些量需要多次碰撞查询，会增加 16 ms 实时路径的计算量和数值噪声。

**最近距离不是全局光滑函数。** 实际安全约束是多个候选距离的下包络：

 $$
 h(q)=\min_i h_i(q).
 $$

 当最近接触对或接触面切换时，$h$ 的梯度可以跳变，Hessian 和三阶导数甚至不存在。HOCBF 的连续可微前提只在固定见证特征的局部区域成立。

**高阶安全集合可能与输入限幅范围冲突。** HOCBF 不只要求 $h\ge0$，还要求 $\psi_1,\psi_2\ge0$。若机械臂已经以较高速度接近障碍，jerk、加速度和速度限幅范围可能无法同时恢复这些条件，仍然需要松弛量、备用制动策略和不可行上报。

**连续时间证明不能直接覆盖采样执行。** HOCBF 条件通常按连续动力学推导，而本系统每 16 ms 更新一次 QP、每 1 ms 发送一个位置点。若采用 HOCBF，还需要证明离散求解、1 ms 保持和通信延迟下的采样间安全，而不能只验证连续公式。

因此，当前实现使用只依赖 $h$ 和 $g$ 的近似：

$$
 ilde h(q_k)\approx
 ilde h_0+g^\top(q_k-q_0),
$$

并通过制动裕度预先扣除当前速度、可用减速度和链路延迟对应的停车距离。这一方法比正式 HOCBF 更保守，但与现有几何接口和实时预算相容。HOCBF 并未被理论上排除；当几何后端能够稳定提供高阶导数，并完成采样时间与输入限幅范围下的可行性验证后，可以作为减少制动裕度保守性的研究方向。

任意相对阶 HOCBF 的经典构造可参考 Xiao 和 Belta 的 [Control Barrier Functions for Systems with High Relative Degree](https://arxiv.org/abs/1903.04706)。

首先从几何余量中扣除当前接近速度对应的制动距离和链路延迟行程：

$$
\tilde h=
h-
\frac{\max(0,v_n)^2}{2a_n^{\mathrm{eff}}}
-\max(0,v_n)\tau_{\mathrm{delay}},
$$

其中

$$
v_n=-\nabla_q h^\top v^{\mathrm{cmd}}.
$$

只有机械臂正在接近障碍时才扣除该余量。$\tau_{\mathrm{delay}}$ 默认为 0：未标定前不扣延迟行程。获得真实反馈后，用 command 与 servo 历史的交叉相关结果写入 `brake_delay_s`。

随后对预测点进行一阶线性化：

$$
\tilde h(q_k)\approx
\tilde h_0+\nabla_q h^\top(q_k-q_0).
$$

由于 $q_k-q_0$ 是 jerk 序列的仿射函数，这条约束对 QP 决策变量仍是线性的。

### 5.2 两类安全约束行

**预测安全行**要求抽查的预测点保留逐步增加的余量：

$$
\tilde h_0+
g^\top(q_k-q_0)+\xi_b
\ge \varepsilon_k,
$$

其中 $g=\nabla_q h$。默认每隔两个预测点添加一行，并始终包含最后一个预测点。

**首窗口衰减行**限制下一窗口最多消耗当前余量的一部分：

$$
g^\top(q_1-q_0)+\xi_b
\ge -\gamma_{\mathrm{cbf}}\tilde h_0.
$$

当前 $\gamma_{\mathrm{cbf}}=0.05$。它允许机械臂平滑接近障碍，同时使允许的接近量随剩余余量减小。

### 5.3 为什么需要松弛量

安全约束行使用非负松弛量 $\xi_b$：

$$
\xi_b\ge 0.
$$

同一接触对的所有预测安全行和衰减行共用一个松弛量。其代价为

$$
J_\xi=w_\xi\xi_b^2+w_{\xi,1}\xi_b.
$$

二次项抑制较大违约；当线性罚权重高于对应硬约束的最优对偶乘子时，线性项构成精确罚，使可行问题的最优松弛量回到零。没有激活的接触槽位会把对应松弛量固定为零。

松弛量的含义不是“允许继续碰近一点”，而是“运动学硬约束与安全约束已经不能同时满足”。因此：

- $\xi_b>0$ 需要记录和监控；
- `max_slack > 1 mm` 时应停止或重新规划；
- 几何上 $h<0$ 时应作为安全事件处理。

### 5.4 对向约束与 soft-min

当两条激活梯度近似相反时，常见于门框、夹持和狭窄通道：

$$
\nabla h_2\approx-\alpha\nabla h_1.
$$

若将它们聚合为一行，混合梯度可能接近零，安全约束会失去方向信息。因此，对向约束必须分行保留，并各自使用松弛量。实时层允许在这种情况下停住，再通过 `opposing_rows` 和 `stalled` 向慢速层报告。

非对向接触可以选择使用 log-sum-exp soft-min 平滑切换：

$$
h_{\mathrm{soft}}=-\epsilon
\log\sum_i\exp\left(-\frac{h_i}{\epsilon}\right).
$$

该值不大于真实最小值，因此是保守近似。当前默认关闭，因为现有 16×16（16 个预测点 × 16 ms 窗长）配方中没有观察到稳定收益；对向行无论如何都不能聚合。

## 6. 求解器与实时发送

### 6.1 一次装配，逐窗更新

OSQP 求解标准形式

$$
\min_x\ \frac{1}{2}x^\top Px+q^\top x,
\qquad
\text{s.t.}\quad l\le Ax\le u.
$$

`PositionMpc` 构造时一次性确定稀疏结构、安全约束槽位和内存布局。运行时只更新设定点、初始状态、边界和安全约束行数据，然后热启动（把上一窗口的解作为本窗口初值）求解。固定结构避免在 16 ms 实时路径上重复分配和符号分解。

安全约束槽位在初始化时是零行，而 OSQP 的 Ruiz 缩放因子在初始化阶段确定。后续写入的安全约束梯度无法被初始化缩放正确反映，因此当前配置保持 `solver_scaling=0`。CBF 行另外除以 10 mm 的长度尺度，使求解容差不直接对应“多少米的物理违约”。

### 6.2 发送流程

每个执行窗口按以下顺序运行：

1. 根据当前命令状态计算 SGR 设定点；
2. 应用最新动态障碍位姿并查询接触对；
3. 构造 CBF 行，更新并求解 QP；
4. 取第一窗口 jerk，并限制到 jerk 限幅范围内；
5. 用解析三次式生成 16 个 1 ms 采样点；
6. 对每个待发 frame 的解析位置、速度、加速度和 jerk 做关节限幅范围校验；
7. 发送轨迹段并处理 ACK；
8. 将实际发送段末的解析 $(q,v,a)$ 写回状态估计器。

窗口内的解析轨迹为

$$
\begin{aligned}
q(t)&=q_0+v_0t+\frac{1}{2}a_0t^2+\frac{1}{6}w_0t^3,\\
v(t)&=v_0+a_0t+\frac{1}{2}w_0t^2,\\
a(t)&=a_0+w_0t.
\end{aligned}
$$

线上默认不对 16 个填充点逐点查询碰撞，因为 MORA 查询的额外开销会侵占播放预算。CBF 的约束预测点是 QP 预测点；1 ms 采样间的最小间隙作为诊断量记录，解析 q/v/a/j 校验始终开启。

### 6.3 通信语义

TCP :5604 用于发送轨迹段并接收 ACK，UDP :5605 用于伺服反馈。ACK 表示轨迹段已入队，不表示已经播放完成。因此末段发送后不能立即断开：有反馈时以反馈时间戳判断播放完成，没有反馈时使用保守的等待时间。

任何求解、填充、校验或通信失败都会回滚窗口状态，并发送二类停止。场景加载和求解器冷启动必须在建立实时发送节奏之前完成。

## 7. 实验依据

### 7.1 当前 16×16（16 个预测点 × 16 ms 窗长）配方

固定 C12A 场景、`SPEED=0.3`、15 mm 环境安全距离的完整 `RealtimeLoop` 扫参结果如下。

| 配方 | 最大 slack | 未收敛窗口 | jerk 大跳 / 翻转 | 求解时间，均值 / 峰值 |
| --- | ---: | ---: | ---: | ---: |
| 旧配方 | 0.367 mm | 53.8% | 6 / 9 | 5.46 / 11.71 ms |
| 当前配方 | 0.425 mm | 4.1% | 2 / 1 | 3.27 / 5.82–6.45 ms |

当前配方在 16 ms 播放窗口内保留了填充、校验和通信记账余量。该结果只适用于 16 ms × 16 的配置，不能直接外推到 1 ms QP 或其他预测时域。

### 7.2 关键对照实验结论

| 设计项 | 观测结果 | 结论 |
| --- | --- | --- |
| 直接跟踪远目标 | 空旷场景出现几十 mrad 过冲 | 必须先投影到考虑 jerk 的可停车集合 |
| 可停车集合忽略 jerk | 短时域可达范围偏乐观一个数量级 | 能否停住必须同时考虑 $v/a/j$ 约束 |
| $w_j=0$ | 相邻窗口 jerk 频繁满幅翻转 | jerk 正则用于消除近似非唯一解 |
| 关闭热启动 | 边界工况误差和间隙显著恶化 | 固定结构和热启动是实时求解的一部分 |
| 对 1 ms 点逐点查碰撞 | 单窗口增加约 14–35 ms | 线上只约束 QP 预测点，采样点用于离线诊断 |
| soft-min 取较大温度 | 保守偏差和 slack 增大 | 默认关闭，需要场景证据再启用 |

### 7.3 实时层与慢速层衔接

park 到 load 的关节直线路径会深度穿过机床框架，局部 SCM 会在障碍前停止。离线 `RrtPlanner` 在独立场景 clone 上生成关节路点链后，`walkViaChain` 逐个设置路点，实时层仍只执行 SGR + CBF。

该实验说明两点：

- CBF 在深度阻挡前停住是正确行为，不是控制失败；
- RRT 提供绕行路线类别（从障碍哪一侧绕过去这种离散选择）的选择，SCM 负责每个局部路段的安全执行。

规划和执行必须使用一致的安全距离、工具几何和场景加载选项，否则慢速层给出的路径可能被实时层判为不可行。

## 8. 能力边界与后续工作

### 8.1 已实现

- jerk-aware SGR；
- 窗口常 jerk MPC 与 OSQP 热启动；
- 静态场景和固定形状动态障碍的 CBF；
- 解析 1 ms 填充、解析状态校验、ACK 和反馈处理；
- 离线 RRT-Connect 路点链及逐路点执行；
- 0.3.0 Track：MIR 参考窗口（参考轨迹 nominal，即 MIR 生成的期望轨迹）+ 只保留最新一帧的缓存（单生产者、单消费者）+ 每窗 `StoppableBackup` 验证，异常进 `Fallback` 并可从 command 状态重新接续（`TrackConfig` 默认关闭，SGR 行为不变）。

### 8.2 尚未实现

- `setCartesianGoal` 和 MORA IK（逆运动学）入口；
- 点云到多凸块的在线转换；
- 动态障碍拓扑替换和不可变场景快照（某一时刻的场景数据副本）；
- 规划线程、路点缓存（只保留最新一帧）和停滞触发后的在线重规划；
- 参考路径进度管理 / `Yielding` 调速；
- MORA 碰撞查询实时路径的完整预分配。

### 8.3 结论

MicroiMPC 的核心不是“用 MPC 自动绕开所有障碍”，而是把三个职责明确分开：

1. SGR 只给出当前时域内可达且能停住的目标；
2. MPC 在关节运动学约束内生成可执行命令；
3. CBF 根据局部几何否决不安全方向，并在无法兼容时报告松弛量或停滞。

这套结构能够给出局部、可解释、可监控的安全行为。全局到达需要慢速层规划提供新的关节路点；感知侧需要 MORA 提供稳定的凸体场景数据副本。明确这些边界，比继续向实时层叠加启发式绕行规则更重要。

## 9. 前沿工作对照

以下工作与 MicroiMPC 的问题设置并不完全相同，但分别提供了路径参数化、安全生成和约束平滑三个可参考方向。

### 9.1 RMPCC：以路径参数代替时间参考

Yoon、Baek 和 Park 提出的 RMPCC（Reactive Model Predictive Contouring Control）将参考轨迹表示为路径参数，而不是固定的时间进度，并将误差分解为沿路径方向的 lag error 和垂直路径方向的 contouring error。该方法使用 CBF 同时处理外部障碍、自碰撞和奇异位形，通过 Jacobian 线性化与 Gauss-Newton Hessian 近似实现 100 Hz 求解，并在动态障碍真机实验中验证。论文已被 IROS 2025 接收。

对 MicroiMPC 的启示是：中期可以让参考路径承担运动生成，QP 退为允许有限偏离的安全滤波器，避免避障时被固定时间进度牵引。但 RMPCC 仍以已有路径为前提，不能替代慢速层对绕行路线类别的选择；其非线性求解规模和 100 Hz 预算也不能直接套用到 GBT 的 16 ms 窗口。

论文：[Reactive Model Predictive Contouring Control for Robot Manipulators](https://arxiv.org/abs/2508.09502)，arXiv:2508.09502，2025。

### 9.2 D-SafeMPC：生成模型与可验证安全层协同

Sayar 等提出 D-SafeMPC，在反向扩散过程中使用 CBF 和 CLF 梯度引导采样，并在每个去噪步骤插入 MPC 投影。其目标是减少扩散模型产生不可行初值时 MPC 难以收敛的问题。论文在 Franka 的四类动静态障碍场景及 sim-to-real 实验中报告了安全性、任务成功率和规划效率的提升，并公开了代码与实验配置。

该工作支持“生成策略负责候选运动，独立模型层负责安全约束”的分层思路。对 MicroiMPC 而言，它更适合作为未来慢速层轨迹生成器的参考，而不是替换当前实时层：扩散采样和多次投影不适合进入 16 ms 实时路径，安全责任仍应保留在可独立验证的 CBF/MPC 层。

论文：[D-SafeMPC: Diffusion-Driven Safe Model Predictive Control with Discrete-Time Control Barrier Functions](https://arxiv.org/abs/2607.10842)，arXiv:2607.10842，2026。

### 9.3 BarrierIK：在命令融合之后进行 CBF 过滤

Guler 等提出 BarrierIK，用于共享自主和遥操作中的后融合安全过滤。即使人工命令与自主命令各自无碰撞，线性混合后的命令仍可能不安全，因此该方法在命令融合之后的 IK 层施加位置增量形式的 CBF 约束。论文还使用温度缩放的 log-sum-exp 聚合多障碍约束，以减轻约束切换的不连续性，并通过仿真与 VR 用户研究验证。论文已被 ICRA 2026 接收。

这与 MicroiMPC 的 soft-min 行聚合具有相近动机：都希望降低最近接触对切换造成的梯度跳变。但 BarrierIK 的聚合不能直接覆盖 MicroiMPC 的对向约束。对向梯度混合后可能接近零，因此本项目仍需先检测对向关系，再分行保留安全约束。

论文：[A Safety-Aware Shared Autonomy Framework with BarrierIK Using Control Barrier Functions](https://arxiv.org/abs/2603.01705)，arXiv:2603.01705，2026。

### 9.4 HOCBF：直接处理高相对阶安全约束

Xiao 和 Belta 将 CBF 推广到任意高相对阶约束，通过递归构造一组屏障函数，使满足最终 HOCBF 不等式的控制输入保持这些集合的交集前向不变。这是分析 MicroiMPC 三阶相对阶问题最直接的理论参考。

MicroiMPC 目前没有照搬该构造。对 $h(q)$ 连续求导到 jerk 显式出现时，约束会依赖距离的高阶几何导数、当前速度和加速度；最近接触特征切换还会破坏这些导数的连续性。当前 MORA 只稳定提供距离、法向和点 Jacobian，因此工程上先采用制动裕度和预测位移线性化。

近期的 model-free 高阶 CBF 研究尝试降低对完整动力学模型和状态测量的依赖。Lanza 等的方法可处理任意相对阶，并在 7 轴机械臂的相对阶 2 问题上验证；但它尚未解决本项目的离散 1 ms 位置流、最近对切换和三阶几何导数可用性问题，更适合作为后续研究方向。

论文：

- [Control Barrier Functions for Systems with High Relative Degree](https://arxiv.org/abs/1903.04706)，Xiao、Belta，CDC 2019；
- [A model-free approach to control barrier functions for higher-order systems](https://arxiv.org/abs/2606.04790)，Lanza 等，arXiv:2606.04790，2026。

### 9.5 离散时间 CBF-MPC：与当前安全约束行形式最接近

Zeng、Zhang 和 Sreenath 将离散时间 CBF 直接写入 MPC，在预测时域内同时处理性能目标、状态约束和安全集合不变性，并分析可行性与稳定性。该框架与 MicroiMPC“在预测点加入 CBF 行”的形式最接近。

两者的关键区别是：论文示例主要使用二阶模型，而 MicroiMPC 的控制量是 jerk，距离安全约束对控制量的相对阶为 3。因此，本项目还需要能停住的设定点和制动裕度，不能只把标准离散 CBF 不等式原样移植进来。

论文：[Safety-Critical Model Predictive Control with Discrete-Time Control Barrier Function](https://arxiv.org/abs/2007.11718)，Zeng、Zhang、Sreenath，2021。

### 9.6 预测安全滤波：与可停车的 backup 最接近

Wabersich 和 Zeilinger 的预测安全滤波器接收任意参考控制输入，并通过滚动优化判断该输入能否安全执行；若不能，则修改输入，并依靠持续更新的安全策略维持状态和输入约束。

这一结构与 MicroiMPC 的长期方向高度一致：MIR、RRT 或上层策略产生参考运动，SCM 只负责过滤危险动作。SGR 的考虑 jerk 的可停车集合可视为一种 backup 机制，但当前实现尚未把“预测末端进入可验证安全终端集”写成显式约束，因此不能直接宣称具备该论文同等的递归可行性保证。

论文：[A predictive safety filter for learning-based control of constrained nonlinear dynamical systems](https://arxiv.org/abs/1812.05506)，Wabersich、Zeilinger，Automatica，2021。

Saccani 等在 2026 年进一步提出 scheduled PSF（带调度的预测安全滤波器）：性能控制器不仅提交参考输入，还在安全约束内调节 Lyapunov 下降率。论文证明该结构继承基础 PSF 的安全性和稳定性，同时扩大可实现的安全稳定轨迹集合，并用移动障碍倒立摆展示暂时绕行动作。

对 MicroiMPC 的启示不是让实时层自己决定绕行，而是允许慢速层在提交参考路点或轨迹时，同时提供受约束的“进度调度”信息。SCM 仍保留最终否决权。该论文依赖预稳定 PSF 及其终端条件，而当前 SCM 尚未具备同等形式化条件，因此只能作为架构方向。

论文：[Safety-Aware Performance Boosting for Constrained Nonlinear Systems](https://arxiv.org/abs/2603.19361)，Saccani、Shen、Furieri、Ferrari-Trecate，arXiv:2603.19361，2026。

## 参考资料

- `docs/regulate.md`：SGR、目标函数和 QP 装配；

- `docs/collision_avoidance_cbf.md`：几何约定与碰撞查询；

- `docs/experiments.md`：实验数据和参数选择；

- `docs/protocol_agilebot_realtime.md`：GBT 实时轨迹协议；

- `docs/threads.md`：线程与缓存边界；

- D. Limón, I. Alvarado, T. Alamo, E. F. Camacho, “MPC for Tracking Piecewise Constant References for Constrained Linear Systems,” Automatica, 2008；

- J. J. Kuffner, S. M. LaValle, “RRT-Connect: An Efficient Approach to Single-Query Path Planning,” ICRA, 2000；

- A. D. Ames 等, “Control Barrier Function Based Quadratic Programs for Safety Critical Systems,” IEEE Transactions on Automatic Control, 2017；

- W. Xiao, C. Belta, “Control Barrier Functions for Systems with High Relative Degree,” CDC, 2019；

- J. Zeng, B. Zhang, K. Sreenath, “Safety-Critical Model Predictive Control with Discrete-Time Control Barrier Function,” 2021；

- K. P. Wabersich, M. N. Zeilinger, “A Predictive Safety Filter for Learning-Based Control of Constrained Nonlinear Dynamical Systems,” Automatica, 2021；

- D. Saccani, H. Shen, L. Furieri, G. Ferrari-Trecate, “Safety-Aware Performance Boosting for Constrained Nonlinear Systems,” arXiv:2603.19361, 2026；

- B. Stellato 等, “OSQP: An Operator Splitting Solver for Quadratic Programs,” Mathematical Programming Computation, 2020。
