# 参考策略与安全执行架构重构方案

## 1. 背景与目标

当前实现用 `ControlMode::{Regulate, Track, Fallback}` 描述运行状态，同时把带 CBF 的快层称为 **SCM（SGR-CBF-MPC）**。这套表达在只有静止目标时成立；加入移动参考后出现了概念层级冲突：

- `Regulate` / SGR 描述静止目标如何变成可停设定点；
- `Track` 描述带时间的名义状态如何进入 QP；
- `Fallback` 描述参考或候选命令失效后的安全响应；
- jerk MPC、关节盒、CBF、backup 验证和发送门禁是两种参考共同使用的执行内核。

因此，`Regulate`、`Track` 和 `Fallback` 并不是三个同层、互斥的控制算法。前两个是**参考策略**，后一个是**安全执行状态**。继续把 Track 称为“经过 SCM”，会让 SGR 同时表示参考策略和公共快层，无法准确表达架构。

本方案的目标是：

1. 将“想怎样运动”和“当前能否安全执行”拆成两个正交维度；
2. 保留 SGR 对静止目标的精确定义，不把 Track 解释成 SGR 的变体；
3. 为 Regulate 和 Track 定义共同的 MPC-CBF 安全执行内核；
4. 逐步修正 API、诊断和文档，保持现有行为和迁移期兼容性；
5. 不扩大当前安全声明：`StoppableBackup` 和离散碰撞检查仍是工程验证，不是递归可行性或连续时间无碰撞证明。

## 2. 目标概念模型

统一采用三层表达：

```text
上层目标 / 名义运动 / 路径进度
                  |
                  v
Reference Policy（参考策略）
  Regulate / SGR : 静止目标 -> 可停静止设定点
  Track           : 定时 nominal -> 移动状态参考
                  |
                  v
Common Safety Execution Kernel（公共安全执行内核）
  command-state propagation
  jerk MPC + joint boxes + CBF
  candidate / backup validation
  limiter + 1 ms analytic-state gate
                  |
                  v
Execution State（执行状态）
  Following / Deviating / FallbackBraking / Held
                  |
                  v
          1 ms command stream
```

一句话定义：

> Regulate/SGR 与 Track 是运行在同一个 jerk-MPC 安全过滤内核上的两种参考执行策略。SGR 以可停静止设定点为性能目标；Track 以带时间的名义状态为性能目标，并将经验证的可停回退作为候选接受条件。参考策略决定“希望怎样运动”，安全执行内核决定“哪些 command 可以提交”。

### 2.1 参考策略

参考策略只回答 QP 的性能参考是什么，不承担安全状态表达。

| 策略 | 输入 | QP 性能参考 | 终端语义 | 可停性的角色 |
| --- | --- | --- | --- | --- |
| `Regulate` / SGR | 静止关节目标 `q_goal` | 投影后的 `q_star`，窗口内静止 | `(v_N, a_N) -> 0` | 正常运动目标的一部分 |
| `Track` | `NominalWindow(q,v,a,j)` | 带时间的状态序列 | 跟踪 nominal 终端，允许 `v_N != 0` | 候选接受所需的 backup 条件 |

SGR 的定义保持为：**静止目标 + 可停集合投影 + 静止终端调节**。Track 复用动力学模型、QP 和安全约束，但不复用“每窗趋向静止”的参考语义。

### 2.2 安全执行状态

执行状态回答当前候选命令处于什么安全阶段，与参考策略分开：

| 状态 | 含义 |
| --- | --- |
| `Following` | 候选被接受，命令在当前参考策略下正常执行 |
| `Deviating` | CBF 或其他约束使 command 偏离 Track nominal，但仍在偏差和 backup 预算内 |
| `FallbackBraking` | 新候选不可接受，执行已验证的制动续接 |
| `Held` | 制动结束或没有可执行运动，保持静止 command |

`Deviating` 主要对 Track 有诊断意义；Regulate 下可继续通过 barrier/slack 诊断描述约束激活，不必人为制造同名状态。`FallbackBraking` 和 `Held` 可由任一参考策略进入，不属于 Track 本身。

### 2.3 公共安全执行内核

公共内核建议统一称为 **MPC-CBF Safety Filter** 或中文“**MPC-CBF 安全执行内核**”。它包含：

- 从最后已提交 `CommandState(q,v,a)` 开始的解析状态递推；
- 每窗常 jerk 的 MPC；
- q/v/a/j 关节盒；
- 启用时的 CBF 行、松弛和阈值处理；
- QP 后 jerk 钳位、limiter 和 1 ms 三次式填充；
- 对实际准备发送的运动进行门禁；
- Track 候选的 `StoppableBackup` 生成与工程验证；
- 成功发送后才提交 command 状态和参考进度。

术语 `SCM（SGR-CBF-MPC）` 只保留给 **Regulate + CBF** 这一具体组合，不再作为 Track 和公共内核的总称：

```text
Regulate + MPC-CBF Safety Filter = SGR-CBF-MPC（SCM）
Track    + MPC-CBF Safety Filter = nominal-tracking MPC-CBF filter
```

## 3. 目标状态模型

### 3.1 新增两个正交枚举

建议最终形成：

```cpp
enum class ReferencePolicy : std::uint8_t
{
    kRegulate = 0,
    kTrack
};

enum class ExecutionState : std::uint8_t
{
    kFollowing = 0,
    kDeviating,
    kFallbackBraking,
    kHeld
};
```

对外诊断同时返回两个字段：

```cpp
struct RuntimeStatus
{
    ReferencePolicy reference_policy;
    ExecutionState execution_state;
    bool backup_valid;
    double reference_age_s;
    double reference_deviation_rad;
    double max_slack;
};
```

允许的主要组合为：

| `ReferencePolicy` | `ExecutionState` | 典型场景 |
| --- | --- | --- |
| `Regulate` | `Following` | 朝 SGR 可停设定点运动或着陆 |
| `Regulate` | `Held` | 到达目标后保持 |
| `Regulate` | `FallbackBraking` | Regulate 候选失败后的受限停止；若当前实现尚无独立 backup，则先作为后续能力 |
| `Track` | `Following` | 正常跟踪 nominal |
| `Track` | `Deviating` | CBF 激活且偏差仍在预算内 |
| `Track` | `FallbackBraking` | nominal stale、偏差超限或 backup 验证失败 |
| `Track` | `Held` | 回退制动结束，等待可重接续的新 nominal |

### 3.2 `Fallback` 后的参考策略不应丢失

进入 fallback 时保留 `ReferencePolicy::kTrack`，表示故障来自哪一种参考上下文；只把 `ExecutionState` 切为 `kFallbackBraking`。这样诊断能区分：

```text
(Track, FallbackBraking)  移动参考失效，正在制动
(Track, Held)             已停住，等待 Track 重接续
(Track, Following)        新窗口从实际 command 状态接续成功
```

`setGoal()` 明确改变参考策略为 `Regulate`，并清除不再适用的 Track reference/sequence 上下文。`submitTrackReference()` 只有在校验和重接续条件满足后，才使参考策略进入或保持 `Track`；它不能直接把执行状态标成 `Following`，候选和 backup 通过后才能提交该状态。

### 3.3 状态转换

```text
setGoal(valid)
  -> policy = Regulate
  -> state  = Following 或 Held

submitTrackReference(valid and rejoinable)
  -> policy = Track
  -> 候选 + backup 验证成功后 state = Following

Track candidate within deviation budget
  -> state = Following / Deviating

reference stale / deviation over budget / candidate rejected
  -> policy 保持 Track
  -> state = FallbackBraking

verified brake completed
  -> state = Held

new Track window rejoined from actual CommandState
  -> policy = Track
  -> state = Following
```

求解失败、`max_slack` 超阈值或发送门禁失败仍遵循现有失败合同：回滚未提交状态并触发二类停止。没有有效 backup 时，不应把二类停止描述成“已验证的无碰撞 fallback”。

## 4. API 重构

### 4.1 运行时 API

目标接口：

```cpp
ReferencePolicy referencePolicy() const noexcept;
ExecutionState executionState() const noexcept;
RuntimeStatus runtimeStatus() const noexcept;
```

迁移期保留：

```cpp
[[deprecated("Use referencePolicy() and executionState()")]]
ControlMode controlMode() const noexcept;
```

兼容映射只能作为压缩视图：

| 新状态 | 旧 `ControlMode` |
| --- | --- |
| `(Regulate, Following/Held)` | `kRegulate` |
| `(Track, Following/Deviating)` | `kTrack` |
| `(*, FallbackBraking)` | `kFallback` |
| `(Track, Held)` 且等待重接续 | `kFallback` |

该映射会丢失参考策略或细分执行状态，因此新代码和新诊断不得依赖 `ControlMode`。

### 4.2 MPC 配置

`mpc::ReferenceMode` 实际表示目标函数如何解释参考窗口，语义基本正确，但与 runtime 的策略重复。建议分两阶段处理：

1. 先将注释明确为“QP reference interpretation”，由 runtime 配置统一推导，禁止用户分别配置出不一致组合；
2. 再评估将其改为 `ReferenceInterpretation` 或变成 `PositionMpc` 的每次 solve 输入，移除 `track.enabled` 与 `mpc.reference_mode` 必须同步的双开关。

目标配置应只有一个公开选择入口，例如：

```cpp
MicroiMPCConfig config;
config.reference_policy = ReferencePolicy::kTrack;
config.track = TrackConfig{...};
```

`TrackConfig` 继续只保存 Track 特有参数：stale、偏差预算和 backup 验证参数。`SgrConfig` 继续保存 SGR 投影行为。公共 QP 和安全参数仍分别属于 `MpcConfig`、`CbfConfig` 和 limiter/transport 配置。

### 4.3 Python API

Python 同步导出：

```python
ReferencePolicy.REGULATE
ReferencePolicy.TRACK

ExecutionState.FOLLOWING
ExecutionState.DEVIATING
ExecutionState.FALLBACK_BRAKING
ExecutionState.HELD
```

新增 `reference_policy`、`execution_state` 和 `runtime_status` 只读接口。迁移期保留 `ControlMode` 和 `control_mode()`，存根文档明确它是有损兼容视图。

### 4.4 诊断与日志

`SegmentDiagnostics` 应分别记录：

- `reference_policy`；
- `execution_state`；
- `reference_sequence` / `reference_age_s`；
- `reference_deviation_rad`；
- `backup_valid` / `backup_message`；
- `max_slack` / `min_barrier_h`。

状态变化日志使用组合事件，例如：

```text
policy: Regulate -> Track
execution: Following -> Deviating
execution: Deviating -> FallbackBraking (deviation budget exceeded)
execution: FallbackBraking -> Held
execution: Held -> Following (reference rejoined from command state)
```

## 5. 代码改动范围

| 模块 | 主要改动 |
| --- | --- |
| `runtime/microi_mpc_runtime.h` | 新增 `ReferencePolicy`、`ExecutionState`、`RuntimeStatus`；保留旧 `ControlMode` 兼容层 |
| `src/runtime/microi_mpc.cpp` | 将单一 `mode_` 拆成 `reference_policy_` 与 `execution_state_`；集中状态转换 |
| `mpc/mpc_config.h` | 明确 `ReferenceMode` 仅是 QP 参考解释，后续消除重复配置 |
| `src/mpc/position_mpc.cpp` | 保持两套目标函数语义，不引入运行时 fallback 状态判断 |
| `reference/` | SGR 继续生成静止设定点；Nominal/backup 保持独立合同 |
| `src/bindings.cpp` | 导出新枚举、状态接口和兼容弃用说明 |
| `tests/` | 从单枚举断言迁移为策略和执行状态的组合断言 |
| `docs/` | 统一 SCM、SGR、Track、Fallback 的层级和术语 |

运行时状态转换建议收敛到少量具名函数，避免 `computeStep()` 各分支直接写枚举：

```cpp
void selectRegulatePolicy();
Result<void> acceptTrackReference(...);
void enterFollowing();
void enterDeviating();
void enterFallback(FallbackReason reason);
void enterHeld();
```

函数名只是结构建议；实现时应根据现有类边界确定是否需要独立状态机对象。不要为枚举拆分引入新的线程、场景图或 planner 生命周期。

## 6. 分阶段实施

### 阶段 A：术语与诊断模型

1. 新增两个枚举和组合状态查询；
2. 旧 `ControlMode` 由组合状态映射得到，不再作为内部唯一真值；
3. 更新 C++/Python 绑定、存根和诊断字段；
4. 保持控制算法、QP、backup 和发送行为不变。

验收：现有轨迹与数值结果不变；新旧状态接口在现有场景下映射一致。

### 阶段 B：运行时状态转换集中化

1. 把 Regulate/Track 选择与 fallback/held 转换拆开；
2. 明确 `setGoal()`、参考接受、candidate commit、backup reject 和 rejoin 的转换入口；
3. 只有成功提交的窗口才能推进 reference sequence、backup 索引和 `CommandState`；
4. 补充非法组合断言与失败原因。

验收：Track stale、偏差超限、backup 失败、制动完成和重接续均产生明确的组合状态序列。

### 阶段 C：配置去重

1. 引入单一公开 `reference_policy` 配置；
2. runtime 内部据此选择 MPC 参考解释；
3. 弃用 `track.enabled` 与 `mpc.reference_mode` 的双重一致性要求；
4. 提供至少一个发布周期的兼容解析和冲突报错。

验收：用户不能构造“Track enabled 但 QP 按 Regulate 解释”等矛盾配置。

### 阶段 D：清理兼容接口

在明确的破坏性版本中移除 `ControlMode`、旧配置组合和旧 Python 名称。删除前先更新所有示例、工具和文档，并在 changelog 中给出映射表。

## 7. 测试计划

### 7.1 状态机测试

至少覆盖：

| 场景 | 期望策略与状态 |
| --- | --- |
| `setGoal()` 后运动 | `(Regulate, Following)` |
| Regulate 到达并保持 | `(Regulate, Held)` |
| 首个 Track 窗口接受 | `(Track, Following)` |
| CBF 激活且偏差在预算内 | `(Track, Deviating)` |
| nominal stale | `(Track, FallbackBraking)` |
| 偏差超预算 | `(Track, FallbackBraking)` |
| backup 验证失败 | 不提交候选；进入相应 fallback/失败合同 |
| brake 完成 | `(Track, Held)` |
| 新 nominal 从 command 重接续 | `(Track, Following)` |
| Track 中调用 `setGoal()` | 切到 `(Regulate, Following/Held)` 并清理 Track 上下文 |

### 7.2 行为回归

- Regulate/SGR 的设定点、QP 输出、MIR landing 和柜上四步验收保持不变；
- Track 的 nominal 跟踪、偏差预算、stale、reference exhaustion 和 backup 验证保持不变；
- 旧 `controlMode()` 在兼容期返回与历史测试一致的值；
- C++ 和 Python 对同一运行过程报告一致的策略、状态和失败原因；
- 失败窗口不得推进 command、reference sequence 或 backup continuation。

### 7.3 文档一致性检查

全仓术语应满足：

- 只把 `Regulate` 称为 SGR；
- 只把 `Regulate + CBF` 称为 SCM / SGR-CBF-MPC；
- Track 使用“移动参考安全过滤”或“nominal-tracking MPC-CBF filter”；
- Fallback 被称为执行状态或安全响应，不称为第三种参考模式；
- `StoppableBackup` 被称为工程验证，不写成已证明的安全不变集。

## 8. 非目标与边界

本重构不改变以下设计边界：

- 不给 QP 增加笛卡尔 tracking cost；
- 不把 MIR 放进安全论证，也不允许 MIR 修改 `CommandState`；
- 不新增在线 planner 线程、路径进度管理或同伦换边；
- 不实现点云、凸分解或第二套场景图；
- 不因为状态机改名而扩大 CBF、采样间净空或动态障碍下的安全保证；
- 不把 fallback 等同于任意条件下均无碰撞的紧急停止。

## 9. 完成标准

重构完成时应满足：

1. 架构图、API 和诊断都能独立表达参考策略与执行状态；
2. `Regulate`/SGR 和 Track 共用安全执行内核，但不再存在语义继承或命名冲突；
3. `Fallback` 不再与两种参考策略并列为同层概念；
4. 配置不存在需要用户手动同步的重复模式开关；
5. 现有 Regulate 和 Track 控制行为通过回归测试；
6. C++、Python、示例、技术文档、算法文档和 changelog 使用同一套术语。

## 10. 实施状态（2026-09）

| 阶段 | 状态 |
| --- | --- |
| A：术语与诊断模型 | 已实现 |
| B：运行时状态转换集中化 | 已实现 |
| C：配置去重 | 已实现 |
| D：清理兼容接口 | 未做，留待破坏性版本 |

已落地内容：

- `runtime/microi_mpc_runtime.h`：`ReferencePolicy` / `ExecutionState` / `RuntimeStatus`；`ControlStepResult` 同时携带新两维与兼容 `mode`；`controlMode()` 由组合映射得到，不再有内部单一真值。
- `src/runtime/microi_mpc.cpp`：`reference_policy_` 与 `execution_state_` 分开维护；`enterFallbackBraking()` / `enterHeld()` / `installTrackReference()` / `atRestAtSetpoint()` 收敛转换入口；只有成功提交的窗口推进 `track_index_`、`fallback_index_` 和 `CommandState`。`Deviating` 在 `active_cbf_rows > 0 && nominal_error > 0` 时显式进入；Track 参考走完的端点落地仍在 Track 内（`track_landing_`）。
- `MicroiMPCConfig::reference_policy`：configure 解析后写回 `mpc.reference_mode` 与 `track.enabled`，旧双开关按“任一选择 Track 即 Track”兼容解析并打一条弃用提示；原先“两开关必须一致”的硬错误取消。
- `runtime/realtime_loop.h`：`SegmentDiagnostics` 增加 `reference_policy` / `execution_state`，柜上 post-mortem 不需要再从兼容 `ControlMode` 反推。
- 兼容层：`controlMode()` 已标记 `[[deprecated]]`，映射逻辑抽为公开函数 `controlModeFromPolicy(ReferencePolicy, ExecutionState)`；库内部、`ControlStepResult.mode` 与绑定都走该函数，测试只在兼容断言处局部抑制告警。`ControlStepResult.mode` 保留但只作为压缩视图。
- 绑定与示例：`ReferencePolicy` / `ExecutionState` / `RuntimeStatus` 及三个查询接口已导出；两个 Track 示例改用执行状态判断与绘图。
- 测试：`MicroiMpcTrack.*` 覆盖策略与状态组合（Regulate 的 Following/Held、Track 的 stale→FallbackBraking、backup 拒绝、制动力走完→Held、command 状态重接续、`setGoal` 收回策略、动态障碍下的 Deviating），并通过既有全套 C++ / Python 回归。

后续注意：

- `ControlMode` 与 `mpc.reference_mode` / `track.enabled` 旧组合在阶段 D 前保留；新代码不要再新增对它们的依赖。
- `Deviating` 目前是诊断分类，不参与控制决策；若后续把它用于调度（例如降进度），需要重新论证其触发阈值。
- `FallbackBraking` 只有在存在已验证 rollout 时进入；无 rollout 时直接 `Held`，文档与日志不得把后者称为已验证刹停。
