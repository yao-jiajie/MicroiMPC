# GJK-CBF 论文研读与精读报告

> **论文题目**：*GJK-CBF: Control Barrier Functions for Convex Rigid Body Collision Avoidance on SE(3)*  
> **论文作者**：Yi-Hsuan Chen, Shuo Liu, Wei Xiao, Michael Otte, Calin Belta (马里兰大学 UMD、波士顿大学 BU、南洋理工 NTU)  
> **论文出处**：[arXiv:2610.04910](https://arxiv.org/abs/2610.04910) (提交日期: 2026-10-04)  
> **配套视频**：[https://youtu.be/eDvscHhGIj0](https://youtu.be/eDvscHhGIj0)  

---

## 1. 研究背景与核心动机

在机器人自主导航与反应式避障中，**控制屏障函数 (Control Barrier Functions, CBFs)** 是当前实时安全滤波 (Safety Filtering) 的主流数学工具。对于具有复杂 3D 凸体几何的刚体间碰撞避免，现有方法存在两大核心痛点：

1. **可微优化路线 (Differentiable Optimization, diffOpt) 计算代价高**：
   通用凸体之间的最小距离或穿透度量通常被建模为一个凸优化问题。传统基于 CBF 的方法为了得到屏障函数对机器人构型的梯度，通常采用隐函数定理、KKT 条件微扰分析或端到端可微优化求解对偶变量，这在控制周期（如 10~20 ms）内带来了显著的实时计算负担。
2. **包络近似路线 (Bounding Approximations) 过度保守**：
   为避开复杂优化，许多系统采用外接球体、圆柱体或外接椭球体 (Enclosing Ellipsoid)。然而在**狭窄环境**（如穿越狭缝、穿过狭窄门洞、高密度多机对换）中，外接球/椭球会侵占大量无碰自由空间，导致原本可行的轨迹在算法层面被判定为不可行。

**GJK-CBF 的核心目标**：在不使用可微优化、不引入保守包络的前提下，直接基于任意凸刚体的真实几何，构建连续可微且计算极快的安全屏障函数。

---

## 2. 问题数学描述 (Problem Formulation)

设环境中存在 $N$ 个受控机器人与 $M$ 个静止障碍物。

### 2.1 刚体运动学 (Rigid-Body Kinematics)
每个机器人 $k$ 占据空间凸集 $\mathcal{A}_k(g_k)$，其在惯性系 $\mathcal{I}$ 下的位姿为 $g_k = (p_k, R_k) \in \mathrm{SE}(d)$（$d \in \{2, 3\}$）。
体速度控制输入为 $u_k = [v_k^\top, \omega_k^\top]^\top \in \mathcal{U}_k$，运动学方程为：
$$\dot{p}_k = R_k v_k, \quad \dot{R}_k = R_k \widehat{\omega}_k$$
其中 $\widehat{\omega}_k$ 为反对称矩阵映射（$\mathfrak{so}(d)$ 李代数）。

### 2.2 见证点对 (Witness Pair) 与最小距离
对于碰撞对 $(i, j)$，在惯性系下实现最小欧氏距离的点对定义为**见证点对 (Witness Pair)** $w(G_{ij}) = (a_i^*, a_j^*)$：
$$(a_i^*, a_j^*) = \arg\min_{a_i \in \mathcal{A}_i(g_i), a_j \in \mathcal{A}_j(g_j)} \|a_i - a_j\|_2^2$$
两刚体间的真实欧氏距离为：
$$\mathrm{dist}(w(G_{ij})) = \|a_i^* - a_j^*\|_2$$

### 2.3 候选屏障函数 (CBF Candidate)
定义基于最小几何间隙的安全屏障函数：
$$h(G_{ij}) = \|a_i^* - a_j^*\|_2 - d_{\mathrm{safe}}$$
其中 $d_{\mathrm{safe}} > 0$ 为预设安全裕度。安全集定义为：
$$\mathcal{S}_{ij} = \{G_{ij} \in \mathrm{SE}(d) \times \mathrm{SE}(d) \mid h(G_{ij}) \ge 0\}$$

---

## 3. 核心理论推导与关键定理 (Main Results)

### 3.1 严格凸性与 $C^1$ 可微性 (Lemma 1)
- **核心假设 (Assumption ii)**：对于每一个碰撞对 $(i, j)$，**至少有一个物体是严格凸 (Strictly Convex)** 的（即主曲率处处严格大于 0，例如超椭球体或带有微小球半径圆角的多面体）。
- **引理结论**：在上述假设下，只要两物体不发生接触/重叠，**见证点对 $(a_i^*, a_j^*)$ 唯一且连续**；候选屏障函数 $h(G_{ij})$ 关于位姿构型 $G_{ij}$ 满足 **$C^1$ 连续可微**。

### 3.2 见证点相对运动定理 (Theorem 2)
这是论文最核心的理论贡献：**计算 $h$ 的时间导数根本不需要对优化问题求微分，只需将其视为瞬时刚体固结点的相对速度投影！**

屏障函数的时间导数严格满足：
$$\dot{h}_{ij} = J_i u_i + J_j u_j$$

#### (1) 单位分离法向量：
$$n_{ij} = \frac{a_i^* - a_j^*}{\|a_i^* - a_j^*\|_2}, \quad n_{ji} = -n_{ij}$$

#### (2) 见证点在局部机体系中的坐标：
$$\alpha_k^* = R_k^\top (a_k^* - p_k), \quad k \in \{i, j\}$$

#### (3) 体速度雅可比矩阵 (Body-velocity Jacobian $J_k$)：
在 3D ($d=3$) 空间下，算子 $(\alpha^*)^\perp = -(\widehat{\alpha}^*)$，则各刚体的雅可比为：
$$J_i^\top = \begin{bmatrix} R_i^\top n_{ij} \\ (R_i (\alpha_i^*)^\perp)^\top n_{ij} \end{bmatrix} \in \mathbb{R}^6, \quad J_j^\top = \begin{bmatrix} R_j^\top n_{ji} \\ (R_j (\alpha_j^*)^\perp)^\top n_{ji} \end{bmatrix} \in \mathbb{R}^6$$

**物理直观**：
- 平动部分：法向量投影到机体系 $R_i^\top n_{ij}$；
- 转动部分：力臂与法向量的叉乘 $(a_i^* - p_i) \times n_{ij}$。
这一结果直接通过 Danskin 定理 / 包络定理推导得出，说明**几何距离的最优解本身不需要对构型微分，只有位姿显式变化对距离有贡献**。

对于静止障碍物 $o$（$u_o = 0$），退化为单体约束：
$$\dot{h}_{io} = J_i u_i$$

### 3.3 常用姿态坐标系转换
论文给出了该雅可比在工程常用坐标系下的等价映射：
- **欧拉角坐标** $x_E = [p^\top, \eta^\top]^\top$：$J_k^E = J_k \begin{bmatrix} R_k^\top & 0 \\ 0 & T(\eta_k)^{-1} \end{bmatrix}$
- **单位四元数坐标** $x_Q = [p^\top, q^\top]^\top$：$J_k^Q = J_k \begin{bmatrix} R_k^\top & 0 \\ 0 & 2 G(q_k)^\top \end{bmatrix}$

### 3.4 分布式 QP 安全滤波 (Decentralized QP Filter)
针对多机器人系统，引入权责分配系数 $\beta_{ij} \in [0, 1]$（通常取 $0.5$），将成对约束无损拆解为每个机器人各自独立的单机局部 QP：
$$\text{Robot } i: \quad \min_{u_i \in \mathcal{U}_i} \|u_i - u_i^{\mathrm{nom}}\|_{W_i}^2 \quad \text{s.t.} \quad J_i u_i \ge -\beta_{ij} \alpha(h_{ij})$$
两机约束求和直接精确恢复全局 CBF 条件 $\dot{h}_{ij} \ge -\alpha(h_{ij})$。

---

## 4. 仿真实验与结果验证

论文在 MATLAB 环境下完成了三大类代表性实验：

### 4.1 3D 狭缝穿越 (Vertical Slit Navigation)
- **对比对象**：基于旋转支撑超平面的椭球 CBF (*Supporting-Hyperplane-CBF*, Funada 2024)。
- **表现差异**：
  - 传统方法由于必须用外接椭球体完全包裹长方体机器人，导致在穿越狭窄竖直缝隙时，椭球与两侧立柱重叠，被判定为无可行解，机器人被迫大幅向上绕飞；
  - GJK-CBF 直接利用 GJK 在真实多面体表面提取见证点，无任何保守包络膨胀，完美贴合狭缝直线穿过。

### 4.2 2D/3D 多机位置对换 (Position Swapping)
- 6 台椭球/多面体机器人在圆周上执行对称交叉对换。
- 计算耗时统计表明：串行执行所有碰撞对的 GJK 查询并求解各机 QP，全周期耗时稳定在毫秒级，证明了剥离 diffOpt 后的计算高效性。

### 4.3 6-DOF UR5 机械臂关节速度控制
- 机械臂大臂、小臂和两段手腕用 4 个超椭球体 (Superellipsoid, $\rho=4$) 紧致建模；
- 控制输入为关节速度 $u = \dot{q} \in \mathbb{R}^6$；
- 几何雅可比将连杆体速度雅可比转换为关节空间雅可比：$J_{q, \ell} = J_\ell \cdot J_{\mathrm{geom}, \ell}(q)$；
- 机械臂在平滑跟踪 5 阶多项式末端目标的同时，各关节协调避开多面体障碍物。

---

## 5. 论文局限性与开放问题

1. **一阶相对度限制 (Relative Degree 1)**：
   论文基于速度控制模型（一阶运动学）。若面对加速度、力矩或加加速度控制系统，屏障函数相对度变为 2 或 3，直接求导将不可避免地引入距离 Hessian 矩阵及见证点的灵敏度分析。
2. **严格凸假设 (Strict Convexity Requirement)**：
   若两物体均为多面体（非严格凸），当面与面或边与边完全平行时，见证点不唯一，梯度会出现非光滑跳跃。论文明确指出未来工作需要引入广义梯度 (Clarke Generalized Gradient) 或非光滑 CBF 理论来处理面接触。
