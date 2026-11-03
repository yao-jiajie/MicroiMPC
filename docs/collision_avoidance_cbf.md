# 跟踪层控制屏障函数（CBF）与构型空间几何约束规范

## 摘要

本文的 Safety/Decay、共享 slack 和冻结几何描述适用于 PIQP / Clarabel / OSQP
原路径。新增 HPIPM 路径使用每个预测结点的硬净空约束，并重新查询、验证候选
几何，不使用本页的衰减行或停车包络，详见 [prediction_geometry.md](prediction_geometry.md)。

本文说明 **MicroiMPC** 实时跟踪层如何将几何距离及其关节空间梯度转换为控制屏障函数（CBF）约束，并介绍接触切换、松弛变量与制动裕度的处理。

CBF 行把局部几何信息表达为关于关节加加速度 $w$ 的线性不等式。实时层负责局部运动约束，全局绕行路径由规划层选择（见 [README.md#设计前提](README.md#设计前提)）。当前实现使用局部线性化、离散预测结点及可选软约束，尚不能据此证明连续时间安全不变性或递归可行性。

---

## 1. 构型空间带符号距离映射与微分雅可比推导

### 1.1 距离与局部灵敏度定义
设机器人关节构型为 $q \in \mathcal{Q} \subset \mathbb{R}^n$。几何计算引擎（MORA/FCL）在三维笛卡尔工作空间中计算各机器人连杆多面体 $\mathcal{O}_{\mathrm{robot}, i}(q)$ 与环境障碍物凸体 $\mathcal{O}_{\mathrm{obs}, j}$ 之间的最小带符号欧几里得距离：
$$d_{ij}(q) = \mathrm{dist}\left(\mathcal{O}_{\mathrm{robot}, i}(q), \; \mathcal{O}_{\mathrm{obs}, j}\right)$$

对于特定的几何接触对，安全余量标量函数 $h(q)$ 定义为：
$$h(q) = d(q) - d_{\mathrm{safe}}$$
其中 $d_{\mathrm{safe}}$ 为预设的几何安全距离（环境接触默认为 `safe_distance_m = 0.015 m`；连杆自碰撞默认为 `kSelfCollisionSafeDistanceM = 0.001 m`）。该距离用于定义安全余量，约束是否允许松弛由 `hard_knots` 决定。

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
   底层配置 `compute_distance_early_exit = false`，返回全局最近见证特征对；
2. **多体接触分组截断（Top-K Grouping）**：
   每个连杆与工具组仅保留距离最近的前 $K$ 对接触（`max_rows_per_group = 8`）；
3. **几何见证点时间迟滞（Witness Hysteresis）**：
   新检测到的接触特征对只有在距离显著小于原活动接触对一定阈值（`witness_hysteresis_m`）时才允许替换；
4. **奇异退化梯度剔除（Singular Gradient Rejection）**：
   当 $\|\nabla_q h(q)\|_2 < \epsilon_{\mathrm{grad}}$（默认为 $10^{-2}\,\mathrm{m/rad}$）时，强制置 `active = false`。

---

## 3. 约束类别与预测结点选择（SafetyRows 与 DecayRows）

CBF 包含安全行（Safety）和衰减行（Decay）两类约束。这里的“行”指 QP 约束矩阵中的一条不等式。两类约束通过结点选择器 `KnotSelection` 指定生效的预测结点：

```cpp
enum class KnotSelection
{
    kNone,       // 不作用
    kFirst,      // 仅作用于首个预测结点 k=1
    kAfterFirst, // 作用于 k > 1 的后续结点
    kAll         // 作用于该行族候选集合中的全部结点
};
```

| 约束类别 | 核心职责 | 数学形式 | 候选结点范围 |
| :--- | :--- | :--- | :--- |
| **SafetyRows（安全行）** | 保证预测位置满足几何净空及局部制动包络 | $\widehat{h}_k + \xi_b \ge \varepsilon_k + M_0 + D(v_k)$ | `constrained_steps` 抽样步 |
| **DecayRows（衰减行）** | 限制屏障量下降速度，平抑接近节奏 | $B_k + \xi_b \ge (1-\gamma) B_{k-1}$ | 全预测结点 $k \in \{1, \dots, N\}$ |

### 3.1 核心配置结构（`CbfConfig`）
```cpp
struct CbfConfig
{
    bool enabled = false;              // CBF 总开关

    SafetyRowsConfig safety;           // 安全行独立配置
    DecayRowsConfig decay;             // 衰减行独立配置

    RowSlackConfig slack;              // 每个接触对共用一份松弛罚权重

    int constrained_steps = 0;         // 抽样末端（0 为全时域）
    int constrained_step_stride = 4;   // 安全行抽样步长
    int scp_iterations = 1;            // SCP 迭代轮数
    int max_rows = 12;                 // 接触行容量
    bool enable_external_motion = true;// 包含外生速度
    double barrier_length_scale_m = 0.01;
};
```

### 3.2 硬约束选择与共享松弛变量（Slack）

松弛变量 $\xi_b\ge0$ 用于放宽接触对 $b$ 的软约束，目标函数惩罚其大小。正松弛量表示模型约束被放宽，不等于真实穿透深度，也不能单独证明无松弛的问题不可行。

1. **分别选择硬约束结点**：
   - Safety 与 Decay 分别通过 `hard_knots` 独立指定哪些结点为**硬约束**；
    - 硬约束在 QP 矩阵中对应的松弛变量系数为零；将 Safety 全部设为硬约束不会禁用软 Decay 的松弛变量。
2. **每个接触对共享单一松弛变量**：
   - 处于同一接触槽位的所有软 Safety 行和软 Decay 行共用同一个非负松弛变量 $\xi_b$；
    - 仅当该接触槽位没有任何启用的软行时，$\xi_b$ 才被固定为零；
   - 求解器变量数严格维持在 $\text{dof} \cdot N + \text{max\_rows}$（6 轴 N=16 128 槽位时为 224），不膨胀变量规模。

---

## 4. 空间裕度（Margin）与速度自适应制动包络

### 4.1 几何空间裕度（Margin）
几何查询输出的 $h(q)$ 已扣除安全距离 $d_{\mathrm{safe}}$。
在 QP 约束中叠加两项显式裕度：
1. **冻结起点制动裕度 $M_0$**：
    由当前命令速度计算闭合速度，并将各关节最大减速度沿距离梯度投影，得到有效法向减速度：
   $$a_n = \sum_{j=1}^{n} |g_j| a_{\max, j}, \quad M_0 = \frac{\max(0, v_{n,0})^2}{2 a_n}$$
   Safety 与 Decay 通过各自的 `margin.brake_margin_knots` 独立选择哪些结点生效。
*(注：当前 API 不再包含原公式中的 `brake_delay_s` 延迟位移项。)*
2. **随预测步数增长的附加裕度**（用于减小线性化误差影响，当前不是已证明的误差上界）：
   $$\varepsilon_k = \varepsilon_0 + k \cdot \delta_{\mathrm{margin}}$$

### 4.2 速度相关可停制动包络（Stoppable Rows）
当在某些结点开启 `safety.stoppable_knots` 时，约束不再假定未来速度不变，而是要求该结点的几何净空必须包络**该结点自身优化出的法向闭合速度所需制动距离**：
$$\widehat{h}_k \ge \varepsilon_k + M_0 + D(c_k), \quad c_k = \max(0, -g^\top v_k - b_{\mathrm{ext}})$$

#### 凸 QP 线性上界构建
在当前状态与 Jerk 盒允许的可达速度区间 $[L_k, U_k]$ 上构造单段弦线上界：
$$\alpha_k = \frac{L_k + U_k}{2 a_n}, \quad \beta_k = -\frac{L_k U_k}{2 a_n}$$
QP 同时施加几何行与速度行：
$$\widehat{h}_k + \xi_b \ge \varepsilon_k + M_0$$
$$\widehat{h}_k + \alpha_k (g^\top v_k + b_{\mathrm{ext}}) + \xi_b \ge \varepsilon_k + M_0 + \beta_k$$
二者联立，在可达速度区间内给出所选制动距离模型的上界，使预测速度进入约束系数，从而限制临近障碍物时的闭合速度。该模型采用局部固定梯度与有效法向减速度，尚未完整计入 jerk 建立减速度的过程及几何曲率变化，因此不能将它直接视为真实无碰制动轨迹的证明。

---

## 5. 衰减率约束（Decay Rows）

衰减行用于约束相邻两步之间屏障值的下降速度，提供接近过程中的平滑阻尼：
$$B_k + \xi_b \ge (1 - \gamma) B_{k-1}, \quad B_k = \widehat{h}_k - M_0$$
首步形式展开为：
$$g^\top (q_1 - q_0) + b T + \xi_b \ge -\gamma (h_0 - M_0)$$

- `decay.knots = kFirst`：仅施加首步衰减；
- `decay.knots = kAll`：对每个预测步 $k=1 \dots N$ 施加相邻结点衰减；
- Decay 行是否为硬约束，由 `decay.hard_knots` 独立指定。

---

## 6. 仓库默认配置

仓库标准推荐默认参数（库 API 默认值；示例脚本可在其上实验覆盖）：
```python
cfg.cbf.safety.knots = mim.KnotSelection.ALL
cfg.cbf.safety.hard_knots = mim.KnotSelection.FIRST
cfg.cbf.safety.stoppable_knots = mim.KnotSelection.NONE
cfg.cbf.safety.margin.brake_margin_knots = mim.KnotSelection.AFTER_FIRST

cfg.cbf.decay.knots = mim.KnotSelection.FIRST
cfg.cbf.decay.hard_knots = mim.KnotSelection.NONE
cfg.cbf.decay.margin.brake_margin_knots = mim.KnotSelection.ALL
```
- **首步 Safety 硬约束**：使用未扣制动裕度的几何安全余量，不含松弛变量；它约束首个预测结点的线性化净空，实际验收受数值容差影响，结点间几何安全需另行检查；
- **后续 Safety 软约束**：含松弛变量，使用制动裕度，限制远端预测结点的接近运动；
- **首步 Decay 软约束**：含松弛变量，使用制动裕度，限制屏障值的下降速度；
- **Stoppable 默认关闭**：如需进行动态制动包络实验，设 `safety.stoppable_knots = ALL` 并关闭 `brake_margin_knots`。

---

## 7. 旧配置平铺接口迁移对照

上一版的平铺字段已全部从 C++ / Python API 删除。下表只作为版本迁移对照，新代码直接配置 Safety / Decay 嵌套结构：

| 旧版接口 | 新版对应配置 | 备注 |
| :--- | :--- | :--- |
| `enable_safety_rows = False` | `safety.knots = NONE` | 关闭安全行 |
| `enable_decay_rows = False` | `decay.knots = NONE` | 关闭衰减行 |
| `decay_full_horizon = True` | `decay.knots = ALL` | 全时域衰减 |
| `STEP1_EXACT_HARD` | `safety.hard_knots = FIRST` | 首步硬约束 |
| `FULL_HORIZON_HARD` | `safety.hard_knots = ALL`, `decay.hard_knots = ALL` | 全时域硬约束 |
| `enable_brake_margin = False` | `safety.margin.brake_margin_knots = NONE`, `decay.margin.brake_margin_knots = NONE` | 关制动裕度 |
| `enable_stoppable_rows = True` | `safety.stoppable_knots = ALL` | 启动动态制动包络 |
| `brake_delay_s` | *(已删除)* | 当前配置不再包含延迟位移项 |
| `slack_weight_*` | `cbf.slack.weight_*` | 共享松弛罚权重 |
