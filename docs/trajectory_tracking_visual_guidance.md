# 动态轨迹跟踪（Track）与前向受控不变安全执行架构（0.3.0）

## 1. 架构定位与理论演进

本架构规范阐述 **MicroiMPC 0.3.0 / PSF 重构后** 对连续**运动参考轨迹（Motion Reference）**的跟踪与主动安全过滤机制。相关组件包括：`ReferencePolicy::kPSF`、输入前置验证器 `ReferenceValidator`，以及基于无锁单生产者-单消费者（SPSC）覆盖写的参考窗口缓存（`NominalReferenceMailbox`）。

> **PSF 重构注记（现行为）**：`ExecutionState` 状态机、`ControlMode` 兼容视图、
> 每窗 `StoppableBackup` 备刹校验与偏差预算回退均已删除。`computeStep()` 现在是一个
> **无状态预测安全滤波器**：CBF 行与四阶限幅盒是安全边界，参考只进性能代价；
> `active_cbf` / `nominal_error_rad` / `reference_age_s` 是纯诊断输出，参考缺失或
> 过期时保持在当前 command。本文中依赖旧状态机 / 备刹协议的段落属于历史设计记录。

### 1.1 从“点镇定”到“连续运动滤波”
在 0.2.0 版本中，MicroiMPC 的核心假设基于**目标静态性**：上层给出离散的目标点 $q_g$，优化器采用 SGR（相空间可停车目标镇定）在每个时域窗口内将设定点强制拉向静止状态（$(v_N, a_N) \to (0, 0)$）。该机制保证了任意单个离散步内的强收敛性，但对于连续时间动态轨迹（如视觉伺服、动目标跟随）存在内生性冲突：
- 连续轨迹要求系统具备持续非零的速度与加速度；
- 静态点镇定在每个控制周期内部都试图将系统减速拉向当前窗口的末端人工平衡点，导致实际轨迹严重滞后于动态参考。

0.3.0 版本的核心目标并非为特定行业场景设计特化控制器，而是建立泛化的**动态参考执行与预测安全滤波（Predictive Safety Filter, PSF）运行时**：

> **核心定义**：
> MicroiMPC 是一个面向动力学受限工业机器人位置指令流的**实时轨迹执行与连续安全过滤内核**。

```text
       【上层输入源】
  连续时序参考轨迹 / 在线视觉动态目标 / 笛卡尔路径
             │
             ▼
  ┌────────────────── 参考管理与准入层 ───────────────────┐
  │  • ReferenceValidator: 导数自洽性、相容性与时钟校验     │
  │  • NominalSource / MIR: 保证 q/v/a/j 连续的时间参数化 │
  └─────────────────────────────────────────────────────┘
             │ 提取局部未来 N 步动态状态序列
             ▼
  ┌────────────── MPC-CBF 预测安全执行内核 ──────────────┐
  │  • 跟踪项：全状态惩罚 ||x_k - x_nom,k||_W^2          │
  │  • 终端条件：允许 v_N != 0, a_N != 0                 │
  │  • 安全闭环：基于接触雅可比的离散时间 CBF 约束       │
  │  • 递归可行性校验：StoppableBackup 前向安全推演      │
  └─────────────────────────────────────────────────────┘
             │
             ▼
     1 ms 连续解析指令流（输出到底层控制柜）
```

---

## 2. 输入能力体系的形式化分类

| 输入模式 | 数学定义形式 | 控制器语义与末端行为 | 适用典型场景 |
| :--- | :--- | :--- | :--- |
| **A. 静态构型目标**<br>`setGoal(q_g)` | $q_g \in \mathbb{R}^n$, $\dot{q}_g = 0$ | **SGR（相空间可停车目标镇定）**：时域内将设定点限制在可停车集合 $\mathcal{X}_{\mathrm{rest}}$ 内，预测时域末端约束速度归零 $(v_N, a_N) \to (0,0)$。 | 点位示教、节拍装配、静态取放。到达后严格保持静止。 |
| **B. 显式时序参考**<br>`submitTrackReference(win)` | $\begin{aligned} & x_{\mathrm{ref}}(t) = [q^\top, v^\top, a^\top, j^\top]^\top \\ & t \in [t_0, t_0 + H_{\mathrm{win}}] \end{aligned}$ | **Track（动态轨迹跟踪）**：时域内最小化与动态参考状态的加权偏差，时域末端允许保持非零巡航速度；**安全性通过受控不变集与前向刹停推演独立验证**。 | 视觉动态伺服、传送带连续跟踪、双臂协调插补。 |
| **C. 几何路径与参数化信号** | 几何弧长流形 $q_{\mathrm{path}}(s)$ 与调度标量 $s(t)$ | **RMPCC / 进度感知跟踪**：将时间跟踪解耦为几何路径偏差与进度推进。当遇到障碍阻挡时自适应降低进度推进率 $\dot{s} \to 0$，障碍消除后恢复。 | 涂胶、弧焊、复杂曲面连续跟随（规划演进中）。 |

---

## 3. 核心理论解耦：目标跟踪与受控不变性（Viability）分离

在经典反应式避障中，将可停性与跟踪目标耦合在同一个目标函数中是导致动态性能退化的根源。0.3.0 正式在数学架构上确立两者解耦：

```text
  【SGR 范式 (0.2.0)】: 可停性作为主控制目标
      当前构型 q0 ──► 寻找时域内可停平衡点 q* ──► 目标函数强制 (v_N, a_N) -> 0

  【Track 范式 (0.3.0)】: 可停性作为外置受控不变集（安全后备约束）
      当前状态 x0 ──► 自由追踪名义参考序列 x_nom ──► 独立前向推演验证 x_N in S_viable
```

### 3.1 状态空间安全回退可行域（Viability Kernel）
令系统状态向量为 $x = [q^\top, v^\top, a^\top]^\top \in \mathbb{R}^{3n}$。定义构型空间与运动学联合约束下的**受控不变集（Viability Kernel）** $\mathcal{X}_B(t)$：
$$\mathcal{X}_B(t) = \left\{ x \in \mathcal{X}_{\mathrm{box}} \;\middle|\; \exists w(\tau) \in \mathcal{W}_{\mathrm{box}}, \; \text{s.t. } \forall \tau \ge t, \; h(q(\tau)) \ge 0, \; \lim_{\tau \to \infty} (v(\tau), a(\tau)) = (0, 0) \right\}$$

该集合刻画了所有**“从当前状态出发，仅依靠执行器内部物理输出能力，存在至少一条连续加加速度有界轨迹，使得全过程不与障碍物发生干涉且最终平稳停稳”**的状态全集。

| 控制模式 | 优化性能目标（Performance Target） | 必须满足的底层安全不变量（Safety Invariant） |
| :--- | :--- | :--- |
| **`Regulate`** | 向相空间投影的人工平衡点 $q^\star$ 渐近收敛 | 优化候选指令在时域内满足盒约束与离散 CBF。 |
| **`Track`** | 最小化与动态名义轨迹 $x_{\mathrm{nom}}$ 的加权状态误差 | **执行首步指令后，预测末端必须严格位于受控不变集内**：$x_N \in \mathcal{X}_B(t_N)$。 |
| **`FallbackBraking`** | 脱离上层参考跟踪，执行已通过检验的确定性刹车轨迹 | 制动轨迹全时域严格满足加速度与加加速度限幅盒，无几何穿透。 |

### 3.2 预测-提交-缓存协议（Predict-Commit-Cache Protocol）
为在离散时间执行器上保证系统的**递归可行性（Recursive Feasibility）**，系统实行两阶段准入协议：
1. **前向联合验证**：在接受并执行第 $k$ 窗预测加加速度序列 $W_k^*$ 前，算法调用 `StoppableBackup` 模块，以预测时域末端 $x_N$ 为初值，前向数值积分生成一段纯刹车轨迹，并对连接段与刹车段联合进行动力学限幅与几何距离离散抽样校验；
2. **安全状态缓存**：仅当联合验证完全通过时，控制器才提交并执行首步控制量 $w_0^*$，同时将剩余的已验证刹车轨迹载入后备缓存区（Fallback Buffer）；
3. **确定性回退兜底**：若在后续任意周期内，上层参考断流、优化求解器超时或新候选指令无法通过安全验证，控制器立即终止跟踪，直接沿后备缓冲区中预存的已验证安全轨迹减速停稳。这一机制使得系统即使在单步优化完全失败时，仍能保持绝对无碰。

---

## 4. 运行状态机与正交架构设计

系统严格遵循**“参考策略（Reference Policy）与执行状态（Execution State）正交解耦”**的软件工程架构：

```text
               ┌───────────────────── ReferencePolicy ─────────────────────┐
               │                                                           │
               │   • kRegulate: 设定点相空间投影，末端强制归零             │
               │   • kPSF: 跟踪连续时间名义状态序列                        │
               └─────────────────────────────┬─────────────────────────────┘
                                             │ 正交组合
                                             ▼
┌────────────────────────────────────── ExecutionState ──────────────────────────────────────┐
│                                                                                            │
│   [Following] ────────── 激活屏障行或接近边界 ──────────► [Deviating]                      │
│     正常跟踪名义参考                                      安全避障，指令产生有界正交偏离   │
│          ▲                                                     │                           │
│          │                                                     ▼                           │
│     恢复合法参考                                      松弛量超限 / 验证失败 / 求解不可行   │
│          │                                                     │                           │
│          │                                                     ▼                           │
│   [Held] ◄────────────── 刹车轨迹执行完毕 ─────────────── [FallbackBraking]                │
│     在当前位形安全驻留保持                                执行已通过检验的确定性刹停轨迹   │
│                                                                                            │
└────────────────────────────────────────────────────────────────────────────────────────────┘
```

- **状态转移确定性**：发生异常时，系统进入 `FallbackBraking` 仅属于执行状态切换，`ReferencePolicy` 保持 `PSF` 语义不丢失。当环境恢复且上层重新提交满足准入条件的参考轨迹时，系统平滑重入 `Following` 状态；
- **偏离不是故障**：`Deviating` 状态下 `q_cmd` 与 `q_nom` 的偏差只作为诊断量（`nominal_error_rad`）上报，不再触发回退。CBF 主动把指令推离名义参考正是滤波层在履职；安全论证来自 CBF 行与已验证的 `StoppableBackup`，而不是跟踪偏差预算。

---

## 5. MicroiRuckig（MIR）在系统中的架构边界与接入规范

MicroiRuckig（MIR）是基于三阶时间最优轨迹生成算法的独立库。在 MicroiMPC 中，**MIR 定位为纯粹的开环运动学生成器，严禁承担安全控制器的职责**：

```text
  【允许调用场景】:
    1. 终点收尾停稳: 目标进入相空间可停集后，生成单段解析刹车轨迹 (mirPlanStates)
    2. 慢速线程动态参考源: MirRealtimeSource 接收外部信号，输出时间参数化序列 NominalWindow
    3. 后备安全推演: StoppableBackup 调用 MIR 生成端到端加加速度受限刹车候选曲线

  【严格禁止行为】:
    1. 严禁进入 16 ms 实时优化主循环，严禁在快层主路径进行在线重规划
    2. 严禁赋予 MIR 读取环境障碍物或计算控制屏障函数 (CBF) 的职责
    3. 严禁由 MIR 直接覆盖写写回估计器状态 CommandState
```

通过这一隔离边界，系统的动力学最优性（由 MIR 在开环时域保证）与高阶无碰安全性（由 MicroiMPC 在闭环滚动中保证）实现了清晰的数学解耦。

demo：`example/python/ball_track_demo.py` 默认走 `mir-realtime`；两条臂各跑一个 6 轴 Track 实例、各追一个小球。`--mode {ruckig,fast,optimize}` 选慢线程参考（`ruckig` = `reactiveness=0` 的 direct Ruckig 行为，`fast` / `optimize` 走 MIR 的两种 `RealtimeTrackingMode`），`--compare` 用同一对小球信号跑三种并输出分臂指标表与叠加误差图（不变量、数字见 [experiments.md](experiments.md) §19），`--python-window` 保留本地解析窗口作为对照；绘图改为 `--plot` 显式开启。每窗用 `set_external_robot_joints` 把对臂预测位姿送入 CBF；默认回放用 `scene_viz --track 0:... --track 1:... --dynamic` 同步回放两臂轨迹和两个球。

### 5.3 MIR 的接入约定

无论使用哪种 MIR 能力，进入 MIM 前都应满足：

1. 从最后实际发送的 command `(q, v, a)` 接续；
2. 提供连续的状态参考，而不只是位置点；
3. 合成接续段保持 q/v/a 连续、jerk 有界，并验证实际 1 ms frame 的解析 q/v/a/j；jerk 连续是额外平滑要求，不是当前分段常 jerk 模型默认保证；
4. 参考版本具有 sequence、source time 和 age；
5. MIR 不读取障碍，也不决定 CBF 是否满足；
6. 生成失败、过期或无法接续时可以进入 Fallback；
7. 生成耗时满足 16 ms 窗口预算，或通过慢线程和只保留最新一帧的参考窗口缓存提供。

MIR 不应直接修改 MIM 的 `CommandState`，也不应直接向 RealtimeLoop 发送轨迹。

### 5.4 输入准入与参考调节

参考输入、参考轨迹生成、命令安全是三条不同的责任边界：

```text
原始参考
  → Validator：格式、边界、时间与版本校验
  → Governor / MIR：状态一致的参考整形、接续或进度调节
  → QP：运动学与 CBF 约束下的候选命令
  → 候选及备刹验证 / 发送校验
  → 提交 command
```

| 输入情况 | 处理语义 |
| --- | --- |
| NaN/Inf、维度错误、时间倒退、非法版本、越界静止目标 | 拒绝输入并保留原合法参考；原参考失效时走回退 |
| 声称可直接执行、但 q/v/a/j 不一致或超限的轨迹 | 拒绝，或在调用方明确允许重定时后重新生成；不能静默改变时间约定 |
| 合法但过激的目标信号，例如突变或反向目标 | 允许 MIR/参考调节器从实际 command 状态生成受限接续，原始信号不直接成为 command |
| 几何上穿障的参考 | 不声明为安全路径；只有经过 CBF 及 backup 验证的候选动作才能执行 |

Governor 不应再叠一套与 MIR 重复的逐轴 q/v/a/j 限幅器：分别对各导数限幅会破坏状态一致性，低通滤波也不保证 jerk、净空或可停性。Governor 负责输入语义、接续策略和进度预算，MIR 负责生成状态一致的运动学候选；涉及合成轨迹时使用 MIR，而不手写曲线。

在理想的硬约束且可行的优化问题中，过激但有限的参考只进入代价，并不会自动破坏约束。但当前实现存在软 CBF、局部线性化、数值容差和求解结果越界后的限制，因此不能以此为由省略输入准入和最终命令验证。安全边界必须独立于参考是否平滑。

## 6. 公共 MPC-CBF 内核在 Track 下的职责

在 Track 模式下，公共 MPC-CBF 安全执行内核变成一个移动参考安全滤波器；`SCM` 这个名字只留给 `Regulate + CBF` 组合。

它的决策变量仍然是未来窗口的常 jerk：

```text
w = [w_0, ..., w_(N-1)]
```

预测状态从当前已发送 command 状态递推：

```text
(q_cmd, v_cmd, a_cmd)
        ↓
q_k(w), v_k(w), a_k(w)
```

目标函数跟踪参考轨迹：

```text
position error
+ velocity error
+ acceleration error
+ jerk deviation
+ CBF slack penalty
```

安全约束作用于预测的 command 状态，而不是参考轨迹状态：

$$
\tilde h_{i,0}+g_i^\top(q_k^{cmd}-q_0)+\xi_i\ge\epsilon_{i,k}
$$

因此：

- 参考轨迹只决定无障碍时想怎样运动；
- command 才是 CBF 实际约束的对象；
- CBF 可以限制速度、改变局部方向或使 command 偏离参考轨迹；这种偏离是滤波层在履职，只作诊断上报，不触发回退。

建议的 Track 目标函数为：

$$
\begin{aligned}
J={}&
\sum_k w_q\|q_k-q_{nom,k}\|^2
+\sum_k w_v\|(v_k-v_{nom,k})T\|^2\\
&+\sum_k w_a\|(a_k-a_{nom,k})T\|^2
+\sum_k w_j\|(w_k-j_{nom,k})T\|^2\\
&+\sum_b(w_\xi\xi_b^2+w_{\xi,1}\xi_b).
\end{aligned}
$$

Track 模式不默认使用当前 SGR 的 `v_N → 0`、`a_N → 0` 终端目标，而是跟踪参考轨迹的终端状态。只有在轨迹末端、Fallback 或明确停车请求时，才切换为静止终端。

### 6.1 性能目标与接受条件分离

上述代价仅描述跟踪偏好，候选还需满足 §3 的完整安全续接条件。可回退集合通常不是现成的线性 QP 约束；第一版可以采用 QP 后的有界时间验证，拒绝未通过的候选并使用有效缓存。后续才研究该集合的保守线性内近似，不能只写一个集合符号就声称实现了终端约束。

松弛量（slack，允许安全约束被临时突破的惩罚项，正常应为 0）衡量的是违反所建安全约束行的程度，不是几何碰撞距离，也不必然证明硬问题不可行：有限罚权重、求解残差也会产生正松弛量。当前 1 mm 停止阈值是工程阈值，不是零违反或无碰撞定理。Track 应记录 `max_slack`、物理单位残差、真实净空、偏离量和回退有效性；超过阈值的候选不得以继续追参考为由发送。

验证对象必须是**实际准备发送的运动**，包含求解结果 jerk 越界后的限制、任何 limiter 修正和 1 ms 填充。验证原始 QP 解后再修改命令，会破坏对应的验证依据。MIR 窗内可能存在 jerk 切换，而当前 QP 每窗只有一个常 jerk，二者并不天然相同；参考离散误差及实际填充均需验证。

### 6.2 保证层级

| 层级 | 需要建立的依据 |
| --- | --- |
| 命令运动学可执行 | 最终 1 ms command 的解析 q/v/a/j、窗口边界和关节限幅检查 |
| 局部碰撞约束 | 正确接触梯度、接触覆盖、线性化误差界、数值误差和采样间验证或保守裕度 |
| 持续可回退 | 候选连接段 + 制动尾段、缓存移位与有效性、场景运动假设 |

当前 CBF 主要约束预测点的局部线性模型，默认不逐个验证 1 ms 点的碰撞净空；不能直接将其写成连续时间无碰撞保证。有限采样的刹停推演也只是工程验证，只有覆盖采样间运动、模型/感知误差并证明终端不变性等条件后，才可声称相应的递归安全性。

## 7. Command、参考轨迹（Nominal）和 Filtered 状态

底层必须明确维护三种状态：

### 7.1 NominalState

MIR 或其他参考源提出的运动状态：

```cpp
struct NominalState
{
    JointPosition position;
    JointPosition velocity;
    JointPosition acceleration;
    JointPosition jerk;
    double time_s;
    std::uint64_t sequence;
};
```

### 7.2 FilteredState

安全执行内核求出的、尚未发送的候选状态：

```cpp
struct FilteredState
{
    JointPosition position;
    JointPosition velocity;
    JointPosition acceleration;
    JointPosition jerk;
    double nominal_error;
    double max_slack;
};
```

### 7.3 CommandState

已经实际发送、作为下一窗口起点的状态：

```cpp
struct CommandState
{
    JointPosition position;
    JointPosition velocity;
    JointPosition acceleration;
    SteadyTime sent_time;
};
```

状态关系必须是：

```text
NominalState
    只作为参考

FilteredState
    只作为待发送候选

CommandState
    才是下一窗口 MPC 和 MIR 接续的真实起点
```

## 8. 参考时间和进度管理

Track 模式必须区分：

```text
wall time
参考轨迹时间
command time
path progress
```

如果 CBF 使实际 command 减速或停止，而参考轨迹时间仍然继续前进，参考最终会越过实际状态，恢复时产生大幅跳变。

因此 0.3.0 至少需要“接受窗口后推进”的时间语义：

```text
正常跟踪：参考轨迹时间正常推进
安全偏离：降低参考轨迹推进速度
Fallback：参考轨迹时间或路径进度不再更新
恢复：从 command 状态重新接续参考轨迹
```

这里的暂停/降速只适用于允许重定时的参考。对于绑定外部时钟的信号，时间不能由 MIM 固定不变，应报告失跟并按有效性与回退约定处理。改变路径进度时必须同步更新导数，例如 $v=q_s\dot s$、$a=q_{ss}\dot s^2+q_s\ddot s$；不能只减慢位置索引而沿用原速度和加速度。Fallback 停止更新的是任务进度，而不是瞬间让 command 位置停下。

长期可以将参考改为几何路径和独立进度：

$$
q_{nom}=q_{path}(s),\qquad \dot s\ge0
$$

这样安全层可以降低 `s` 的推进速度，而不需要修改路径几何。路径进度调节属于参考管理器，不应在 CBF 约束行中隐式实现。

## 9. 运行状态机

实现状态：运行时以正交的 `ReferencePolicy::{Regulate, PSF}`（参考策略）与 `ExecutionState::{Following, Deviating, FallbackBraking, Held}`（安全执行状态）表达，加上“参考执行完后在端点停稳并收敛”的 `track_landing_` 子状态；`Fallback` 不再是第三种参考模式，而是保持 PSF policy 的执行状态，经只保留最新一帧的参考窗口缓存从 command 状态接续新参考轨迹即本节的 `Rejoin`。`Deviating` 已显式建模（安全约束激活且指令偏离名义参考）；`Yielding`（降低参考进度）尚未实现。`ControlMode` 仅作为迁移期兼容压缩视图保留。

```text
Idle
  ├─ Regulate：静止目标调节
  └─ Track：移动参考跟踪

Track
  ├─ Nominal：正常跟踪
  ├─ Deviating：CBF 产生有限偏离
  ├─ Yielding：降低参考进度
  └─ Fallback：切换到受限刹停

Fallback
  ├─ Braking：连续减速
  ├─ Held：安全保持
  └─ Rejoin：重新接续新参考轨迹
```

建议触发条件：

| 条件 | 动作 |
| --- | --- |
| CBF 未激活，偏离小 | `Nominal` |
| CBF 激活，指令偏离名义参考 | `Deviating` |
| 障碍接近但仍可安全减速 | `Yielding` |
| 松弛量超限、QP 不可行、参考轨迹失效 | `Fallback` |
| 参考轨迹过期或路径版本无法接续 | `Fallback` |
| 轨迹结束或收到停车请求 | 静止终端 / `Held` |
| 当前轨迹持续不可执行 | 保持有效回退/停车并请求慢速参考层（慢层）更新；新参考验证通过后才 `Rejoin` |

## 10. 0.3.0 的实现边界

### 0.3.0 前置：输入准入与可停回退基础

先建立 `ReferenceValidator`、参考调节策略和独立 `StoppableBackup` 的约定，再开放 Track。`StoppableBackup` 负责生成/验证制动候选、保存续接状态并报告有效性；SGR 继续作为静止目标调节器，二者不直接等同。

验收包含：

- 在已验证的回退可行域内覆盖非零 v/a、临近关节限位及多接触制动；域外状态明确拒绝，不承诺任意盒内状态都可安全停车；
- NaN、过激目标、反向目标、导数不一致、过期参考和坏版本不会产生未经验证的发送；
- 新 QP 失败时能接续有效缓存；场景改变使缓存失效时能报告并进入既有停止流程；
- 候选连接段、制动尾段和最终填充均被验证，记录最小真实净空、解析状态限幅比及计算时间；
- 缓存提交、发送失败和不可撤销的已发送前缀有一致的状态语义。

### 0.3.0-A：移动状态参考

先不接复杂路径和视觉，仅将 `PositionMpc` 的静止位置参考扩展为：

```text
q_ref[k], v_ref[k], a_ref[k], j_ref[k]
```

使用由 MIR 合成的参考和已校验的外部轨迹做闭环验证；异常参考用于准入和回退测试。

验收：

- Track 模式不会在每个窗口主动停车；
- 空旷环境中 command 接近参考轨迹；
- CBF 激活后 command 偏离受控；
- 接受的 Track 窗口保留有效安全续接，Fallback 能从其 command 边界连续执行；
- 现有 Regulate 模式行为不变。

### 0.3.0-B：MIR 参考轨迹适配器（nominal adapter）

增加 MIM 自己的 `NominalSource` 接口，封装 MIR 类型：

```text
mirPlanStates / MIR tracking
        ↓
NominalSource
        ↓
ReferenceWindow
        ↓
PositionMpc
```

MIM 不在 MPC 实时路径中直接依赖 MIR 内部状态机。

### 0.3.0-C：参考版本和连续切换

增加：

- trajectory sequence；
- source time 和 age；
- 单生产者、单消费者、只保留最新一帧的参考窗口缓存；
- 从 command 状态重新接续；
- 参考过期和切换失败的 Fallback；
- 参考轨迹偏差（nominal deviation）、进度和重新接续（rejoin）诊断。

### 后续阶段：路径进度与在线路径更新

在移动状态参考稳定后，再增加：

- 几何路径 `q_path(s)`；
- 路径投影和进度估计；
- 速度 / 进度调节；
- 在线路径局部更新；
- 与慢速层规划和动态环境场景数据副本衔接。

## 11. 论文和产品中的抽象表述

MIM 可以抽象成两层能力：

### 11.1 参考运动执行（Nominal motion execution）

执行上层提供的运动参考，包括：

- 静止关节目标；
- 时间参数化轨迹；
- 在线运动目标；
- 路径进度产生的局部参考。

### 11.2 Predictive safety filtering

在实际 command 状态上进行：

- 关节位置、速度、加速度和 jerk 限制；
- 局部 CBF 安全约束；
- 制动裕度；
- 对向约束和松弛量诊断；
- 终端可停检查；
- 安全停车和恢复。

因此 MIM 的核心能力不是“点到点”或“某一种工艺轨迹”，而是：

> **把不同来源的参考运动转化为受约束、可监控、可安全停止的关节位置流。**

## 12. 核心原则

1. 静止目标和移动参考是两种不同的控制语义；
2. SGR 继续服务于静止目标和安全回退，不作为移动参考的默认目标；
3. MIR 生成参考轨迹，MPC-CBF 安全执行内核生成最终 command；
4. CBF 约束预测 command，不约束参考轨迹本身；
5. 任何下一窗口都从最后实际发送的 command 状态开始；
6. 原始路径点不能直接等价于独立 `setGoal()`；
7. 局部安全和持续可回退是需要按 §6.2 建立证据的设计目标，不把当前 SGR 或 CBF 近似等同于无条件保证；全局绕行路线类别选择（从障碍哪一侧绕过去这种离散选择）属于慢速层；
8. 具体行业任务由上层提供路径、目标和工艺约束，MIM 保持通用执行能力。

**总结：不要求每个正常跟踪窗口都停下来，但只有保留经过验证的安全续接与刹停能力的候选运动，才允许成为新的 command。**
