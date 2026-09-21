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
预算远超 16 ms；见 `hard_cbf_no_softmin_probe.md`，不要作为默认配方。

`hard_cbf=true` 将 slack 锁零；`PositionMpc` 还对 jerk 盒裁剪后的预测方案
重新验算全部 CBF safety / decay 行，slack 按零处理，物理残差超过 10 μm
返回求解失败。不能仅凭 OSQP 返回了迭代值就宣称硬约束成立。
后置 runtime jerk filter 已移除，避免在此检查之后修改 jerk。
此检查不提供递归可行性或真实几何连续时间保证。当前首步衰减条件存在下一窗不可行的实测反例，详见
[独立 QP 可行域审计](hard_cbf_no_softmin_probe.md)。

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

鉴于系统决策量为加加速度（jerk），相对阶为 3，若直接将原始几何间隙 $h$ 写入一阶离散 CBF，优化器将在接近阶段耗尽机械臂物理减速能力。
`CbfConstraintBuilder::brakeAwareMargin` 在约束进入 QP 前，基于当前闭合速度与最坏减速能力执行解析降维投影：

$$\tilde{h} = h - \frac{\max(0, v_n)^2}{2 a_n^{\mathrm{eff}}} - \max(0, v_n) \cdot \tau_{\mathrm{delay}}$$

- **法向闭合速度**：$v_n = -\nabla_q h(q)^\top v_0 = -J_h v_0$。当机械臂远离或切向滑移时（$v_n \le 0$），不施加额外惩罚；
- **有效极限法向减速度**：$a_n^{\mathrm{eff}} = a_{\min} \|\nabla_q h\|_2$，其中 $a_{\min}$ 为各轴加速度极限的全局保守下界，确保在任意运动方向下制动能力不发生超调估计；
- **通信时延补偿项**：$\tau_{\mathrm{delay}}$ 填入实测控制回路延迟（`brake_delay_s`），补偿网络指令排队期间的不可撤销位移。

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
  当优化器检测到内积满足 $\cos(\nabla h_1, \nabla h_2) \le -0.5$（夹角大于 $120^\circ$）时，系统置位 `opposing_rows = true`。若同时伴随指令速度归零且目标未到达，系统判定陷入局部几何死锁（`stalled`），立即触发上层规划线程执行同伦绕行重规划。
