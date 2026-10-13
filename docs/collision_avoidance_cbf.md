# 跟踪层控制屏障函数（CBF）与构型空间几何约束规范

## 摘要

### Hard-CBF 数值接受条件（2026-09-21）

CBF 两类约束可独立开关（C++ / Python 同名，默认均为 `true`）：

```python
cfg.cbf.enabled = True
cfg.cbf.enable_safety_rows = True  # 预测节点安全距离行
cfg.cbf.enable_decay_rows = False # 首步距离衰减行
```

在 `configure(cfg)` 之前设置。开关同时适用于 soft/hard 模式；关闭时将对应
行上下界停用，不改变 QP 稀疏结构。两者都关闭时不施加这两类 CBF 约束，
`active_cbf_rows` 为零，但 `cbf.enabled=True` 时仍会进行几何查询及预处理。
`enable_brake_margin` 独立控制送入剩余约束的距离裕度，关闭 decay 不会关闭它。

实验开关 `decay_full_horizon=True`（默认 False）将衰减扩展到全部相邻预测节点：
`h_hat[k] >= (1-gamma)*h_hat[k-1]`。它使用窗口起点的同一 `(h, grad)`，
不随 safety SCP 的逐节点锚点变化，且不受 safety stride 影响。它不包含
未来速度对应制动裕度的重新计算，不保证递归可行。当前实验未跑通且高精度
预算远超 16 ms；见 [experiments.md](experiments.md) §10.6，不要作为默认配方。

`CbfConfig::safety_policy` 选择 slack 行为：`SOFT_RELAXED` 全部可松弛，
`STEP1_EXACT_HARD` 只把 k=1 的预测安全行作为无 slack 硬行（远期 safety 与
decay 行保留 slack），`FULL_HORIZON_HARD` 将全部 slack 锁零。`MPCSolver`
对策略规定为硬的行在 jerk 盒裁剪后重新验算，物理残差超过 10 μm 返回求解
失败。后置 runtime jerk filter 已移除，避免在此检查之后修改 jerk。
该检查不提供递归可行性或真实几何连续时间保证。当前首步衰减条件存在下一窗不可行的实测反例，详见
[experiments.md](experiments.md) §10（Hard-CBF 可行域审计）；理论原因见本文 §6。

### 几何安全行与预测制动裕度（2026-10）

在 `STEP1_EXACT_HARD` 中，首步硬 safety 行使用原始几何净空
`raw_h = signed_distance - safe_distance`，不扣 brake margin；远期软 safety
行及 soft decay 行仍使用 `h = raw_h - brake_margin`（由
`enable_brake_margin` 控制）。`FULL_HORIZON_HARD` 的 safety 行同样使用几何
净空，decay 保持原有制动裕度语义，但其 slack 被锁零。

SCP 为每个选定结点查询一次，并保存该锚点的两套数据；soft-min 分别计算
几何与 brake-aware 的 LSE、梯度和外生速度，以避免混用权重。首步硬下界
不做可达性饱和：几何硬约束确实不可行时仍返回失败，不能把违反原约束
的最优修正报告成“安全解”。几何净空与正处于可停集内是不同的条件。

本规范系统定义 **MicroiMPC** 实时安全跟踪层中**构型空间带符号欧氏距离映射、法向雅可比微分推导、控制屏障函数（CBF）约束组装与接触不连续性处理机制**。

在机器人反应式避障中，CBF 充当将几何物理无碰约束投影到关节控制空间（加加速度 $w$）的核心映射媒介。本层数学职责被严格界定为**构型空间局部安全不变性（Local Invariance）的维护**，不承担全局拓扑绕行决策（见 [README.md#设计前提](README.md#设计前提)）。

---

## 1. 构型空间带符号距离映射与微分雅可比推导

### 1.1 距离与局部灵敏度定义
设机器人关节构型为 $q \in \mathcal{Q} \subset \mathbb{R}^n$。几何计算引擎（MORA/FCL）在三维笛卡尔工作空间中计算各机器人连杆多面体 $\mathcal{O}_{\mathrm{robot}, i}(q)$ 与环境障碍物凸体 $\mathcal{O}_{\mathrm{obs}, j}$ 之间的最小带符号欧几里得距离：
$$d_{ij}(q) = \mathrm{dist}\left(\mathcal{O}_{\mathrm{robot}, i}(q), \; \mathcal{O}_{\mathrm{obs}, j}\right)$$

对于特定的几何接触对，安全余量标量函数 $h(q)$ 定义为：
$$h(q) = d(q) - d_{\mathrm{safe}}$$
其中 $d_{\mathrm{safe}}$ 为预设的构型安全硬裕度（环境接触默认为 `safe_distance_m = 0.015 m`；连杆自碰撞默认为 `kSelfCollisionSafeDistanceM = 0.001 m`）。

根据经典刚体运动学微分几何（链式法则），带符号距离关于关节构型 $q$ 的一阶梯度（法向雅可比向量）解析表达为：
$$\nabla_q h(q) = J_v(q, p_{\mathrm{witness}})^\top \hat{n} \in \mathbb{R}^n$$
- $p_{\mathrm{witness}} \in \mathbb{R}^3$：位于运动侧机器人连杆表面上的最近见证点（Witness Point）；
- $\hat{n} \in \mathbb{R}^3$：见证点处指向机械臂外侧、使两几何体分离的单位外法向向量（$\|\hat{n}\|_2 = 1$）；
- $J_v(q, p_{\mathrm{witness}}) \in \mathbb{R}^{3 \times n}$：见证点在当前构型下的三维线速度几何雅可比矩阵：$\dot{p}_{\mathrm{witness}} = J_v(q) \dot{q}$。

物理量纲：$h(q)$ 单位为米 $[\mathrm{m}]$，$\nabla_q h(q)$ 单位为米每弧度 $[\mathrm{m/rad}]$。

---

## 2. 几何查询工作流与迟滞滤波

每次控制周期在当前命令构型 $q_0$ 处调用 `CollisionQuery::queryCbfRows`：
1. **穷举最近接触搜索（Global Nearest-Pair Search）**：
   底层必须配置 `compute_distance_early_exit = false`。任何提前退出的碰撞检测只能判定“是否存在相交”，无法返回全局最近见证特征对，不能用于构建严谨的 CBF 不等式；
2. **多体接触分组截断（Top-K Grouping）**：
   避免同一活动连杆的次要表面点过度占用 QP 约束行，每个连杆与工具组仅保留距离最近的前 $K$ 对接触（`max_rows_per_group = 2`）；
3. **几何见证点时间迟滞（Witness Hysteresis）**：
   新检测到的接触特征对只有在距离显著小于原活动接触对一定阈值（`witness_hysteresis_m`）时才允许抢占替换，平抑多面体棱角处的数值抖动；
4. **奇异退化梯度剔除（Singular Gradient Rejection）**：
   当 $\|\nabla_q h(q)\|_2 < \epsilon_{\mathrm{grad}}$（默认为 $10^{-2}\,\mathrm{m/rad}$）时，表明见证点恰好落在关节旋转轴线上，关节运动无法改变法向间隙，强制置 `active = false`，杜绝病态行进入 QP。

---

## 3. 动态制动预留裕度（Brake-Aware Margin）

当前分支的接口与公式更新见 [CBF rows 重构说明](terminal_stoppable_cbf_design.md)：Safety / Decay 独立选择初始裕度，统一 KnotSelection 控制作用和硬位置。`brake_delay_s` 及延迟距离项已删除；本节以下带延迟公式和旧策略组合属于历史配方，不能作为新配置说明。

鉴于系统决策量为加加速度（jerk），相对阶为 3，若直接将原始几何间隙 $h$ 写入一阶离散 CBF，优化器将在接近阶段耗尽机械臂物理减速能力。
`CbfConstraintBuilder::brakeAwareMargin` 在约束进入 QP 前，基于当前闭合速度与最坏减速能力执行解析降维投影：

$$\tilde{h} = h - \frac{\max(0, v_n)^2}{2 a_n^{\mathrm{eff}}} - \max(0, v_n) \cdot \tau_{\mathrm{delay}}$$

- **法向闭合速度**：$v_n = -\nabla_q h(q)^\top v_0 = -J_h v_0$。当机械臂远离或切向滑移时（$v_n \le 0$），不施加额外惩罚；
- **有效极限法向减速度**：$a_n^{\mathrm{eff}} = \sum_{j=1}^{n} |\nabla_q h(q)_j| \cdot a_{\max, j}$。此式为关节加速度盒约束 $\ddot{q} \in [-a_{\max}, a_{\max}]$ 沿法向梯度的对偶 $\ell_1$ 投影精确上界，相比原先的各向同性保守下界 $a_{\min}\|\nabla_q h\|_2$，消除了因各轴加速度异构及柯西不等式放缩产生的多余保守裕度；
- **通信时延补偿项**：$\tau_{\mathrm{delay}}$ 填入实测控制回路延迟（`brake_delay_s`），补偿网络指令排队期间的不可撤销位移。

### 3.1 裕度什么时候承重

零时延仿真里关掉裕度（$\tilde h \equiv h$）的消融（数据见 [experiments.md](experiments.md) §9）给出的边界是：

- 在 $N=16$、$T=16$ ms（前瞻 $H=256$ ms）与 $\le 0.4\times$ 限幅的常规速度下，开关裕度的最小间隙差 $\le 1.5$ mm。多预测点的安全行本身已经在前瞻内约束了减速；
- 裕度只在刹停距离超过前瞻行程时承重：

$$
d_{\mathrm{brake}} = \frac{v^2}{2a_{\max}} > d_{\mathrm{horizon}} \approx vH
$$

  这时一阶 CBF 在越过刹停点前都认为下一步安全。合成墙上 $a_{\max}$ 缩到 0.25 倍（$d_{\mathrm{brake}}=1.20$ rad，$d_{\mathrm{horizon}}=0.49$ rad）时，开裕度停在 $+1.8$ mm，关裕度穿透约 $-955$ mm；
- 全速逼近时两种配置都轻微探入 15 mm 设定气隙（$-1.2$ / $-1.8$ mm），真实距离仍 $>13$ mm，来自求解残差与离散步长，不是裕度缺失。

默认保持 `enable_brake_margin = true`。

### 3.2 激活半径的下界

裕度只作用在已激活的行上。接触对若在机械臂进入刹停距离之后才被查到，开不开裕度都会穿透（同一组数据里激活半径 0.5 m 小于 1.2 m 刹停距离时就是这样）。因此激活半径不是自由参数：

$$
d_{\mathrm{activation}} \ge d_{\mathrm{safe}} + \max_{\hat n}\frac{\left(\hat n^\top J_v(q)\, v_{\max}\right)^2}{2a_n^{\mathrm{eff}}} + v_{\max}\tau_{\mathrm{delay}} + \delta_{\mathrm{chord}}
$$

C12A 末端线速度极值约 1.2–1.5 m/s，$a_{\min}=6$ rad/s²，最坏刹停距离约 0.35–0.42 m；加 15 mm 安全距离与时延缓冲，标称激活半径 0.5 m 是全向全速下的下界。降速运行时可按速度平方同比收缩。

---

## 4. 离散控制屏障函数行（CBF Rows）优化装配

在预测时域 $N$ 内，针对状态序列 $q_1, \dots, q_N$，在稀疏二次规划中注入两类屏障约束行：

### 4.1 离散时间首步衰减不等式（Decay Condition）
$$g^\top (q_1 - q_0) + \xi_b \ge -\gamma_{\mathrm{cbf}} \tilde{h}_0$$
该行对应一阶连续时间 CBF 条件 $\dot{h} \ge -\beta h$ 在步长 $T$ 下的离散时间映射（$\gamma_{\mathrm{cbf}} = 0.05$ 对应时间常数 $\beta \approx 3.1\,\mathrm{s}^{-1}$）。

### 4.2 多步前瞻预测包络行（Predictive Safety Bounds）
$$g^\top (q_k - q_0) + \xi_b \ge \varepsilon_k - \tilde{h}_0, \quad \forall k \in \{1, 5, 9, 13, 16\}$$
- **自适应收缩安全界**：$\varepsilon_k = \varepsilon_0 + k \cdot \delta_{\mathrm{margin}}$，随预测步长线性增长，吸收空间一阶泰勒线性化展开远离当前构型时的截断误差；
- **计算复杂度降维**：通过固定步长抽样（`constrained_step_stride = 4`），避免约束行随 $N$ 发生二次膨胀，维持 QP 求解时间在毫秒级预算内。

### 4.3 多锚点重线性化（SCP，实验开关）

§4.2 的所有预测行共用 $q_0$ 处的一对 $(h_0, g_0)$：

$$
h(q_k) \approx h_0 + g_0^\top (q_k - q_0)
$$

预测时间越靠后，$q_k$ 离 $q_0$ 越远。见证点沿圆弧运动、法向在转，单锚外推会在远端出现伪相交，逼求解器买多余的松弛量（N=16 上单锚预测 slack 约 3 mm）。

序列凸规划（SCP）用第 $m$ 轮解出的预测构型做新锚点。取受约束步 $k_s$，令 $q_s = q_{k_s}^{(m)}$，在 $q_s$ 重查几何得 $(h_s, g_s)$。预测构型是决策量的仿射函数 $q_{k_s} = q_0 + s_{\mathrm{free},k_s} + B_{k_s}\mathbf{w}$（$s_{\mathrm{free}}$ 为 $v_0, a_0$ 的零输入响应），代入 $h_s + g_s^\top(q_{k_s} - q_s) \ge \varepsilon_{k_s}$ 得

$$
g_s^\top B_{k_s}\mathbf{w} + \xi_b \ge \varepsilon_{k_s} - h_s + g_s^\top(q_s - q_0) - g_s^\top s_{\mathrm{free},k_s}
$$

与单锚行相比，只是系数由 $g_0^\top B_{k_s}$ 换成 $g_s^\top B_{k_s}$，下界多了锚点位移补偿 $g_s^\top(q_s - q_0)$。稀疏结构不变，后端只做数值更新。

```text
q0 处查几何 → 组装 QP → 第一次求解，得预测轨迹 Q^(0)
      │  scp_iterations > 1
      ▼
对受约束预测点按 scp_stride 抽样（末步必含）：
  q_s = Q^(0)[k_s] → 重查 (h_s, g_s) → 按 link_index + 自碰标志 + 最接近的 h 匹配原行
  → 改写该行系数与下界；匹配不上或被跳过的步保留 q0 锚
      ▼
重解一次 QP
```

配置：`CbfConfig::scp_iterations`（默认 1 = 关）与 `scp_stride`。刹车裕度仍按当前 command 速度计算，只换线性化点。

实测（[experiments.md](experiments.md) §6.1）：双臂探针上只重锚首末两点（stride 5）就把预测 slack 从 3.0 mm 压到 0，墙钟 mean 从 2.7 升到 5.8 ms；全预测点重锚是 7.1 ms，收益相近。不必每个预测点都重锚。§6.2 的单臂 `realtime.py --strategy psf` 不是这个形状：五个受约束结点都重锚之后，松弛从一条长尾巴收成一根更高的尖峰（峰值 78.5 mm → 103 mm），命令态间隙的下探从 −5.4 mm 收到 −0.7 mm，预测松弛没有归零。

不能用于 $N=1$：单步外推没有长时域的收敛阻尼，以未收敛的单步解作锚点会给出乐观估计，早前双臂探针放宽停止阈值后穿透过 24.7 mm。上产品前还缺：迭代到锚点自洽或加信赖域、重锚后逐点复核真实余量、重新标定 slack 停止阈值。

---

## 5. 拓扑非光滑性与几何病态特征处理

### 5.1 距离函数的非光滑跳折（Non-Smooth Distance Metric）
带符号距离场本质由上确界包络给出：$d(q) = \min_i d_i(q)$。
虽然 $d(q)$ 处处连续，但在接触对或几何特征面切换的交界处，$d(q)$ 仅为局部 Lipschitz 连续，**梯度 $\nabla_q h$ 存在离散跳跃**。
系统通过高权重二次松弛项（$w_\xi = 10^6, w_{\xi,1} = 10^3$）吸收见证点跳变瞬间产生的不可行台阶，防止优化器抛出奇异无解。

### 5.2 相向屏障约束与局部死锁检测（Opposing Rows & Stall Detection）
当机械臂穿行于狭窄孔洞或双侧障碍物夹击时，可能同时激活法向相反的两条安全约束行：
$$\nabla_q h_1 \approx -\alpha \nabla_q h_2 \quad (\alpha > 0)$$
- **严禁软最小聚合**：若强行通过 Log-Sum-Exp 聚合对向约束，相反梯度会相互抵消为零，导致控制器对两侧几何壁面完全失明；
- **独立分行保留与停滞判定**：对向行必须作为独立不等式分别进入优化矩阵。
  当优化器检测到内积满足 $\cos(\nabla h_1, \nabla h_2) \le -0.5$（夹角大于 $120^\circ$）时，系统置位 `opposing_rows = true`。若同时伴随指令速度归零且目标未到达，系统判定陷入局部几何死锁（`stalled`）并上报；绕行由调用方交给慢层（`RrtPlanner` 换边重规划），本库没有在线规划线程。

### 5.3 松弛量的含义

松弛量衡量的是对所建 CBF 行的违反，不是几何碰撞距离，也不证明硬问题不可行。`max_slack` 升高说明 QP 在「买」屏障，应上报并停止或改目标。把 CBF 惩罚写进代价，与「硬约束行 + 松弛变量」在 epigraph 意义下等价，推导见 [sgr_nullspace_escape.md](sgr_nullspace_escape.md) §5.4；因此换成代价惩罚并不能绕开这里的松弛语义。

---

## 6. 相对阶 3、HOCBF 与硬约束

本节回答两个理论问题：jerk 输入的机械臂为什么现在不用三阶高阶 CBF（HOCBF）；以及要把 CBF 当硬约束放进 MPC，理论上需要什么。实测对照见 [experiments.md](experiments.md) §10、§11。

### 6.1 相对阶

状态 $x = (q, \dot q, \ddot q) \in \mathbb{R}^{3n}$，输入 $w = q^{(3)}$，三重积分器 $\dot x = f(x) + g(x)w$。对 $h(q)$ 求时间导数：

$$
\dot h = J_h \dot q,\qquad
\ddot h = \dot q^\top H_h \dot q + J_h \ddot q,
$$

$$
h^{(3)} = J_h w + \underbrace{\dot q^\top \mathcal{T}_h(\dot q \otimes \dot q) + 3\ddot q^\top H_h \dot q + \dot J_h \ddot q}_{L_f^3 h}
$$

其中 $J_h = \hat n^\top J_v$，$H_h = \nabla_q^2 h$，$\mathcal{T}_h = \nabla_q^3 h$。$w$ 在三阶导数才首次出现，且 $L_gL_f^2h = J_h \ne 0$（非奇异位形），所以相对阶为 3。

三阶 HOCBF（Xiao 与 Belta，IEEE TAC 2021）取 $\psi_0 = h$，$\psi_i = \dot\psi_{i-1} + \alpha_i(\psi_{i-1})$。线性 $\alpha_i(s) = k_i s$ 时约束为

$$
h^{(3)} + c_2\ddot h + c_1\dot h + c_0 h \ge 0,\quad
c_2 = \textstyle\sum k_i,\; c_1 = \sum_{i<j} k_ik_j,\; c_0 = k_1k_2k_3,
$$

即对 $w$ 的线性半空间 $-J_h w \le L_f^3h + c_2\ddot h + c_1\dot h + c_0 h$。

### 6.2 为什么现在不用三阶 HOCBF

形式上它仍是对 $w$ 线性的约束，但落地有四个障碍：

1. **高阶几何导数拿不到。** MORA / FCL（GJK / EPA）只返回见证点与法向，给得出 $h$ 与 $J_h$，不给 $H_h$，更不给 $\mathcal{T}_h$。有限差分估 $H_h$ 要 $2n$ 次几何查询，估 $\mathcal{T}_h$ 要 $O(n^2)$ 次；单次查询约 0.7–1.5 ms，12 轴双臂一次三阶张量就超过 100 ms。
2. **$C^3$ 假设不成立。** 凸多面体之间最近特征会在顶点-面、棱-棱、面-面之间离散切换。切换处 $\nabla h$ 跳折，$H_h$ 出现冲激，$h^{(3)}$ 发散，约束右端瞬时阶跃，解剧烈振荡。
3. **高阶不变集与执行器盒冲突。** HOCBF 的前向不变性要求初态已在 $\mathcal{C}_3 = \{\psi_0, \psi_1, \psi_2 \ge 0\}$ 内。距障碍 20 mm、以 1.5 rad/s 冲过去时，满足 $\psi_2 \ge 0$ 需要的减速度可达 30 rad/s²，远超 $a_{\max} = 6$ rad/s²，HOCBF 半空间与限幅盒交集为空。
4. **离散采样破坏连续时间证明。** 本系统是 16 ms 窗求解加 1 ms 三次式开环填充；只在结点满足 $\psi_3 \ge 0$ 约束不住两结点之间的下探，相对阶越高越严重。

本库的做法是一阶离散 CBF 加 §3 的代数刹车裕度，再靠 §4.2 的多步预测行在前瞻内隐式处理高相对阶。

### 6.3 CBF 作为硬约束：递归可行性

去掉松弛量（`FULL_HORIZON_HARD`，或旧名 `hard_cbf = true`）后，系统必须满足递归可行性：时刻 $t$ 的 QP 可行，蕴含 $t+1$ 的 QP 也可行。一阶首步衰减行不具备这个性质，实测反例见 [experiments.md](experiments.md) §10。当前产品折中是 `STEP1_EXACT_HARD`：只有 k=1 的预测安全行去除 slack，远期行保留松弛，因此不继承该不可行反例，但也不构成完整不变集证明。理论上有三条路：

**（A）终端受控不变集。** 定义可恢复集

$$
\mathcal{S}_{\mathrm{viable}} = \left\{(q, v, a) \in \mathcal{X}_{\mathrm{box}} \;\middle|\; \exists w(t) \in \mathcal{W}_{\mathrm{box}},\; \forall t \ge 0: h(q(t)) \ge 0,\; (v, a) \to 0 \right\}
$$

在 MPC 末端加 $x_N \in \mathcal{X}_f \subseteq \mathcal{S}_{\mathrm{viable}}$（Borrelli 等，*Predictive Control for Linear and Hybrid Systems*）。证明是标准的平移论证：执行首步后，取 $\tilde W_{t+1} = [w_1^*, \dots, w_{N-1}^*, w_{\mathrm{safe}}(x_N^*)]$，其中 $w_{\mathrm{safe}}$ 是 $\mathcal{X}_f$ 附带的不变控制律（例如 jerk 受限的刹停律）；它对 $t+1$ 的硬问题可行。难点是 $\mathcal{X}_f$ 一般不是现成的线性约束。

**（B）离散时间高阶 CBF。** 在 16 ms 网格上用前向差分代替连续导数：$\Delta^3 h_k + \beta_2\Delta^2 h_k + \beta_1\Delta h_k + \beta_0 h_k \ge \mu_k$，极点由 $P(z) = \prod_i(z - 1 + \gamma_i)$ 选定。采样间下探由三次式给出确定上界

$$
\mu_k \le \tfrac18 T^2\max|a| + \tfrac1{24}T^3|w|
$$

作为管道裕度放在右端。仍只需 $h$ 与 $J_h$，但 $\Delta^2 h$、$\Delta^3 h$ 对 $w$ 是非线性的，要线性化。

**（C）单步安全滤波。** Wabersich 与 Zeilinger（*Automatica* 2021）的双层结构：性能层给 $w_{\mathrm{des}}$，安全层解 $\min \|w - w_{\mathrm{des}}\|^2$ s.t. $w \in \mathcal{W}_{\mathrm{box}}$、$x_{\mathrm{next}}(w) \in \mathcal{S}_{\mathrm{viable}}$。只要当前状态在 $\mathcal{S}_{\mathrm{viable}}$ 内，全力制动总是可行解；$w_{\mathrm{des}}$ 本身安全时安全层透明。注意本库的 PSF（[psf.md](psf.md)）是这一思路的时域版本，但**没有**终端不变集约束，所以不继承这里的递归可行性。本库曾实现过独立的 QP 后置单步滤波器，因接触对突变和制动距离线性化问题删除；现在只保留 `STEP1_EXACT_HARD` 的 k=1 硬行。

可行的演进方向是（A）：用 MIR 在 $(v, a)$ 上算 jerk 受限的精确刹停距离 $d_{\mathrm{stop}}(v, a)$，拟合成分段仿射或凸二次函数，把 $h(q_{k+1}) \ge d_{\mathrm{stop}}(v_{k+1}, a_{k+1})$ 作为硬约束。它替代 §3 的 $v^2/2a$ 近似（后者低估了 jerk 爬升阶段），目前未实现。0.3.0 曾用 QP 之后的有限时间刹停推演近似这件事，已删除（归档见 `archive/notes/track_fallback_state_machine_0_3_0.md`）。

### 6.4 方案对照

| | 现行（N=16，一阶 CBF + 裕度 + 软松弛） | 朴素硬 CBF（N=1，无裕度无松弛） | 长时域硬 CBF（N=16，无松弛） | 终端可停硬约束 | 三阶 HOCBF |
| --- | --- | --- | --- | --- | --- |
| 相对阶处理 | 代数裕度 $v_n^2/2a_n$ | 忽略 | 16 步前瞻隐式处理 | 终端不变集显式处理 | 连续求导到三阶 |
| 几何需求 | $h$、$J_h$ | $h$、$J_h$ | $h$、$J_h$ | $h$、$J_h$ | 另需 $H_h$、$\mathcal{T}_h$ |
| 递归可行性 | 无；不可行时买松弛 | 无；实测 186 窗后不可行 | 无证明 | 有（理论） | 执行器饱和时不可行 |
| 现状 | 产品默认 | 实测否定（experiments §11） | 实测不稳定（experiments §10） | 未实现 | 当前几何库下不可行 |
