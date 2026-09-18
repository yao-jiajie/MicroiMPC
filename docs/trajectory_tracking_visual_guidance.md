# 0.3.0 MIM 轨迹能力与安全执行架构

## 1. 文档定位

本文是 **0.3.0 的设计正文**。`Track` / `Fallback`、`ReferenceValidator`、`StoppableBackup` 与单生产者、单消费者、只保留最新一帧的参考窗口缓存已实现并通过测试（`include/microi_mpc/reference/nominal_*.h`、`stoppable_backup.h`；运行时见 `include/microi_mpc/runtime/microi_mpc_runtime.h` 的 `TrackConfig`、`ReferencePolicy`、`ExecutionState`）。参考策略（`Regulate` / `Track`）与安全执行状态（`Following` / `Deviating` / `FallbackBraking` / `Held`）的正交表达见 [reference_execution_architecture_refactor.md](reference_execution_architecture_refactor.md)。0.2.0 的 `Regulate` 算法见 [regulate.md](regulate.md)，行为不变。§10 的 A/B/C 是已实现的分期验收口径；**路径进度管理、`Yielding` 进度调节与在线路径更新仍未实现**。

0.2.0 的 MIM（MicroiMPC）主要以关节目标为输入，使用 SGR（Stoppable-Goal Regulation，可停目标调节）和 SCM（SGR-CBF-MPC，其中 CBF 是控制障碍函数，用来衡量离碰撞还有多少安全余量）完成关节空间的安全点到点运动。

0.3.0 的核心不是为某一个行业增加一套专用控制器，而是扩展 MIM 对**运动参考**的处理能力：除了静止目标，还能安全地执行一段连续运动参考，并在参考不可执行时连续减速、停车和恢复。

MIM 的通用定位是：

> **面向受限关节位置流的实时运动执行与安全过滤运行时。**

它接收上层提供的目标或参考运动，使用统一的关节限制、CBF、命令状态和实时发送链路，输出最终可执行的 1 ms 关节位置流。

```text
上层目标 / 参考运动 / 路径进度
              ↓
参考管理与状态接续
              ↓
MPC（模型预测控制）-CBF 安全执行内核（Regulate + CBF 时为 SCM）
              ↓
1 ms command 位置流
```

具体应用可以是任意需要连续运动、在线修正或动态避障的任务。应用层定义任务含义，MIM 只定义参考如何被安全执行。

## 2. MIM 的三类输入能力

### 2.1 静止目标

输入是一个关节目标位形：

```text
q_goal
    ↓
SGR 可停目标调节
    ↓
SCM
    ↓
在目标处停住
```

这是 0.2.0 的 `setGoal()` 语义，适合目标定位、路点执行和明确要求到达后停止的动作。

在该模式下，可停性是正常运动目标的一部分：MIM 会把远目标投影到当前预测时域内能够到达并停住的范围。

### 2.2 带时间的运动参考

输入是带时间轴的状态序列：

```text
(q_ref(t), v_ref(t), a_ref(t), j_ref(t))
```

它表示一段连续运动，不表示每个采样点都要停住。MIM 在每个控制窗口提取未来参考，并通过公共 MPC-CBF 安全执行内核生成尽量接近该参考的实际 command。

```text
时间轨迹
    ↓
参考轨迹
    ↓
MPC-CBF filter
    ↓
连续 command
```

在该模式下，正常目标是保持运动参考；可停性转为安全回退能力，而不是每个窗口的参考轨迹目标。

### 2.3 几何路径或在线目标信号

输入可以是：

- 不带时间的几何路径；
- 不断更新的局部目标；
- 来自外部系统的运动状态信号；
- 带版本和时间戳的参考轨迹。

这类输入首先需要由上层或参考管理器转换成局部连续的参考状态：

```text
路径 / 在线目标信号
    ↓
路径进度与参考管理
    ↓
局部 q_ref/v_ref/a_ref/j_ref
    ↓
MPC-CBF 安全执行内核
```

MIM 不直接把原始离散点当成独立静止目标。路径点是几何描述，轨迹采样点是时间描述，静止目标是控制语义，三者必须分开。

## 3. 核心控制语义：正常跟踪与安全可停分离

当前 SGR 的逻辑是：

```text
每个窗口计算可停静止目标 q_star
    ↓
预测末端趋向 v=0, a=0
    ↓
只执行第一窗口
    ↓
下一窗口重新计算
```

该逻辑适合静止目标，但对移动参考会产生结构性冲突：参考要求持续运动，而控制器每个窗口都在准备停住。

0.3.0 应将两个概念分离：

```text
正常运动：跟踪移动的参考轨迹
安全属性：始终存在受限刹停或安全回退能力
异常状态：执行刹停并进入保持
```

因此：

```text
0.2.0 Regulate：stoppability 是正常目标
0.3.0 Track：stoppability 是安全 backup
Fallback：stoppability 重新成为当前目标
```

### 3.1 不取消可停性，而是拆开目标与安全条件

SGR 的静止设定点投影回答“本窗应瞄准哪个可停目标”；通用安全回退回答“接受这个动作后，是否仍有一条可执行且无碰撞的停车方案”。两者不能互相替代。

| 模式 | 正常性能目标 | 必须维护的安全条件 |
| --- | --- | --- |
| `Regulate` | 朝可停静止设定点运动 | 候选命令及回退满足约束 |
| `Track` | 跟踪移动的参考状态 | 接受动作后仍保留有效回退 |
| `Fallback` | 执行已验证的制动方案 | 制动全过程满足约束，持续监控环境有效性 |

**不能只关闭 SGR 投影和零终端代价，再把任意信号交给 QP（二次规划）。** 改成 Track 的前提是补齐参考准入、候选命令验证和持续有效的 backup。

同时，当前逐轴可停车区间、软终端速度/加速度惩罚和 brake-aware CBF 并不等于已经证明了碰撞环境下的递归可行性。SGR 投影提供运动调节依据；无碰撞回退必须另行验证，尤其要考虑当前非零加速度、关节位置边界、多接触和动态障碍。

### 3.2 可回退集合是状态集合

令 $x=(q,v,a)$，定义设计中的回退可行域：

$$
\mathcal X_B(t)=\{x\mid \exists\,\pi_B:\ \text{从 }x\text{ 出发的制动全过程满足运动学与碰撞约束，并到达允许的静止状态}\}.
$$

它不是单纯的关节目标区间。逐轴到得了并停得住，并不说明联动制动轨迹不会碰撞。工程实现可用确定性的制动策略生成候选，并保守验证；验证成功的状态只构成安全回退域的一个内近似，验证失败不等于数学上不存在其他停车方案。

Track 的目标是允许 $v_N\ne0$，同时要求预测末端 $x_N\in\mathcal X_B(t_N)$，并验证连接当前状态与该终端的整段候选运动。回退时间可以长于 MPC 的正常预测时域；若仍要求高速状态必须在同一个短时域内停住，原来的速度瓶颈仍然存在。

### 3.3 每窗维护方案，而不是失败后才寻找停车方案

建议采用“候选前缀 + 已验证安全续接”的提交协议：

1. 初次进入 Track 前，从 command 边界状态建立并验证初始回退方案。
2. 每窗生成参考轨迹，由 QP 给出候选 command 时域。
3. 验证候选时域及其末端制动尾段；成功后才允许提交第一执行窗，并缓存剩余的安全续接方案。
4. 新候选失败时，在旧方案仍然有效的前提下执行其剩余部分，而不是等待一个新的 QP 临时找到停车动作。
5. 只有实际提交的命令才能推进 command 状态、缓存续接索引和参考进度。缓存绑定场景版本、状态边界和时间有效范围。

末端刹停推演单独通过，不足以证明当前到末端的连接安全；只有同时验证连接段与制动尾段，才能形成完整的工程回退依据。缓存的安全续接可能先执行先前验证的运动再制动；若要求“下一窗立即制动”，则还须在该执行边界验证立即制动方案。

动态环境中的静止状态不一定永久安全。回退验证必须声明障碍速度/运动范围、某一时刻的场景数据副本（快照）的 age、通信排队和已提交命令造成的不可撤销时间，以及实际跟随误差的覆盖假设。任意突然出现或持续逼近的障碍不能靠“机器人能停住”获得无条件安全保证。旧方案失效且新方案未通过时，报告失去回退依据，并按现有运行时失败约定处理二类停止；不能把这一动作称为已证明无碰撞的 backup。

## 4. 统一运行模型

本节按“窗口的参考是什么”展开，是概念上的分区。实现上前两者是正交的 `ReferencePolicy`（参考策略），`Fallback` 则是 `ExecutionState` 中的保护状态：进入回退时 `Track` policy 不丢失，只有执行状态切换（见 [reference_execution_architecture_refactor.md](reference_execution_architecture_refactor.md)）。

### 4.1 Regulate

参考是一个静止可停设定点：

```text
q_ref[k] = q_star
v_ref[k] = 0
a_ref[k] = 0
```

QP 继续使用当前 SGR 的可停目标投影和静止终端逻辑。

### 4.2 Track

参考是未来窗口内的运动状态：

```text
q_ref[k] = q_nom[k]
v_ref[k] = v_nom[k]
a_ref[k] = a_nom[k]
j_ref[k] = j_nom[k]
```

QP 不再把每个窗口的末端强制拉向静止，而是跟踪参考轨迹的状态和运动趋势。

### 4.3 Fallback（执行状态）

参考切换为受 jerk 限制的刹停或保持轨迹：

```text
当前 command 状态
    ↓
jerk 受限的刹停
    ↓
安全保持
```

Fallback 可以复用 SGR 的可停计算与 MIR 的状态接续能力，但必须从最后实际发送的 command 边界接续已验证方案。MIR 的制动生成接口、非零加速度支持及边界行为需要核验，不能仅因存在 `plan` 或 `update` 就视为已有通用无碰撞刹停原语。

## 5. MIR 在 MIM 中的正确位置

MIR 是参考运动生成器，不是 MIM 的安全控制器。

### 5.1 `mirPlan()` / `mirPlanStates()`

当前 MIM 已经使用这两个接口完成一次性时间参数化，得到带有 `q/v/a/jerk` 的轨迹采样。它们适合：

- 预先生成整段时间轨迹；
- 离线验证和回放；
- 终端着陆；
- 作为 Track 模式的初始参考轨迹来源。

### 5.2 `RealtimeSignalTracker`

当前 MIR 的 `RealtimeSignalTracker` 接口接收：

```cpp
update(current, target)
```

本机安装头文件表明：其 Fast 模式进行目标预测和一次 P2P 求解，Optimized 模式在固定候选预算下搜索预测时间，输出下一状态和一段 Ruckig 轨迹。因此它适合实时目标信号跟随，也可以作为局部参考轨迹生成器，但它不是直接消费整条带路径进度的 path tracker。

不能把路径点默认包装成速度、加速度均为零的 `RealtimeGoal`，否则会引入反复减速倾向。提供正确的移动目标状态可以避免这一特定问题，但信号跟随器仍不自动保证经过整条几何路径。

实现：`reference::MirRealtimeSource`（`include/microi_mpc/reference/mir_realtime_source.h`）已把这一循环包成慢线程 API：

- `trackTo(target q/v/a, current q/v/a, sequence)` → `setRealtimeGoal` + `update` → `sampleTrajectorySegments(Continuous)` → `NominalWindow`；
- 采样网格、v/a/j 限幅投影与 `MirNominalSource` 一致，窗口可直接 `submit_track_reference()`，实时控制层（快层）的 Track + CBF + `StoppableBackup` 不变；
- `RealtimeConfig`（mode / reactiveness / look_ahead_cycles）经 `MirRealtimeSourceConfig` 暴露，Python 绑定同名；
- 调用方每 N 窗重发一次窗口（demo 为 128 ms / 32 帧窗口）。跟随器对移动目标有固有滞后，调用方把观测信号前馈一个相位提前即可（demo `BALL_LEAD_S = 0.2 s`，TCP 平均跟随误差约 2 mm）。

demo：`example/python/ball_track_demo.py` 默认走 `mir-realtime`；两条臂各跑一个 6 轴 Track 实例、各追一个小球。`--mode {ruckig,fast,optimize}` 选慢线程参考（`ruckig` = `reactiveness=0` 的 direct Ruckig 行为，`fast` / `optimize` 走 MIR 的两种 `RealtimeTrackingMode`），`--compare` 用同一对小球信号跑三种并输出分臂指标表与叠加误差图（不变量、数字见 [experiments.md](experiments.md) §19），`--python-window` 保留本地解析窗口作为对照。每窗用 `set_external_robot_joints` 把对臂预测位姿送入 CBF；`--viz` 用 `scene_viz --track 0:... --track 1:... --dynamic` 同步回放两臂轨迹和两个球。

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
| 几何上穿障的参考 | 不声明为安全路径；只有经过 CBF、偏离预算及 backup 验证的候选动作才能执行 |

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
- CBF 可以限制速度、改变局部方向或使 command 偏离参考轨迹；
- 偏离超过预算时进入 Fallback 或请求重规划。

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

实现状态：运行时以正交的 `ReferencePolicy::{Regulate, Track}`（参考策略）与 `ExecutionState::{Following, Deviating, FallbackBraking, Held}`（安全执行状态）表达，加上“参考执行完后在端点停稳并收敛”的 `track_landing_` 子状态；`Fallback` 不再是第三种参考模式，而是保持 Track policy 的执行状态，经只保留最新一帧的参考窗口缓存从 command 状态接续新参考轨迹即本节的 `Rejoin`。`Deviating` 已显式建模（安全约束激活且偏离仍在预算内）；`Yielding`（降低参考进度）尚未实现。`ControlMode` 仅作为迁移期兼容压缩视图保留。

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
| CBF 激活，偏离在预算内 | `Deviating` |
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
