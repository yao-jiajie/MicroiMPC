# MicroiMPC Track：移动参考执行结构（分享稿 v2）

本文是 [team_share.md](team_share.md) 的续篇。上一稿讲的是静止目标的 SCM 主线
（SGR + 窗口 MPC + CBF + 1 ms 发送）；这一稿只讲 **Track：参考会动的时候，
系统怎么接、怎么走、怎么保证安全**。

面向需要读/调 Track 的同事，回答四个问题：

1. 移动参考和静止目标在系统里差在哪一层；
2. 参考从哪里来、什么算合法、怎么传给快层；
3. 快层每一窗怎么走参考、走完了怎么办；
4. 安全论证为什么从"可停"换成"备刹验收"，状态机怎么读。

算法与公式以当前代码为准（`include/microi_mpc/reference/`、
`src/runtime/microi_mpc.cpp`）；完整设计展开见
[trajectory_tracking_visual_guidance.md](trajectory_tracking_visual_guidance.md)
与 [nominal_trajectory_filter.md](nominal_trajectory_filter.md)。

## 摘要

`Regulate`（SGR）的参考是一个静止设定点 $q^\star$；`Track` 的参考是一条**带时间的
状态序列** $\{(q_{r,k},v_{r,k},a_{r,k},j_{r,k})\}$。除此之外两层共用同一套
窗口常 jerk QP、同一套 CBF 行、同一条 1 ms 发送链。

三块结构、三条责任边界：

| 角色 | 谁 | 线程 | 干什么 |
| --- | --- | --- | --- |
| 参考生产 | `NominalSource`（`MirNominalSource` / `MirRealtimeSource`） | 调用方慢线程 | 从**最后已发 command 状态**生成一窗 MIR 轨迹 |
| 参考运输 | `ReferenceValidator` + `NominalReferenceMailbox` | 生产者/快层各一端 | 校验 + 只保留最新的窗口，旧窗丢弃计数 |
| 参考执行 | `MicroiMPC::computeStep()` | 快线程 | 每窗走一格名义，CBF 滤波，备刹验收，提交 command |

三条不能破的约定：

1. **名义不进入安全论证**。安全只由 QP 结点上的 CBF 行和每窗的
   `StoppableBackup` 验收决定；名义只出现在代价里。
2. **永远从最后已发 command 状态接续**，不用名义状态、不用伺服反馈，
   否则两个状态互相追。
3. **参考走完是正常结束**：在窗口末端落地并继续收敛，不是故障回退。
   只有过期、超预算、备刹失败才进 `Fallback`。

## 1. 为什么需要 Track

SGR 把远目标投影到时域内可停集合里，适合"到点停住"。它有三个已知边界：

- 静止到静止的换向时刻由优化器决定，高速时解容易贴盒、换向抖动；
- 巡航速度被"可停"压在速度盒的 30–40%；
- 完全没有"这窗应该在什么时间经过哪里"的信息。

移动参考场景（小球跟随、传送带、视觉引导、伙伴臂交接）需要的是后者。因此把
职责拆开：

| 职责 | 承担者 |
| --- | --- |
| 顺滑与速度、时间参数化 | 名义层（MIR，从 command 状态在线重算） |
| 安全、限幅、局部修正 | 滤波层（同一个 MPC-CBF QP，公式不变） |
| 失败回退 | `StoppableBackup` + `FallbackBraking` / `Held` |

`Regulate` 是 $q_{r,k}\equiv q^\star$、终端回静止的特例；`Track` 是
$q_{r,k}$ 会动、终端跟名义的特例。两者在代码里由
`MicroiMPCConfig::reference_policy` 选择，`configure()` 统一推导
`mpc.reference_mode` 与 `track.enabled`，不会出现两者打架的配置。

## 2. 总体数据流

```text
上层任务 / 视觉 / 伙伴臂状态
   │  （慢线程，非实时安全）
   ▼
NominalSource:  MirNominalSource（定点）
                MirRealtimeSource（移动信号，MIR realtime tracker）
   │  一窗 NominalWindow{q,v,a,j, dt, sequence, source_time_s}
   ▼
ReferenceValidator: 结构 / 四盒 / Taylor 一致性 / sequence 前进
   ▼
NominalReferenceMailbox（SPSC，只保留最新；旧窗丢弃计数）
   │  每窗开头 drain 一次
   ▼
MicroiMPC::computeStep()（快线程）
   ├─ collectCbfRows()：MORA 查询 → 刹车裕度 → 排序截断（CBF 公式不变）
   ├─ PositionMpc::compute()：以名义为参考的窗口常 jerk QP
   ├─ StoppableBackup 验收：从本窗提交末端推演刹停，通过才提交
   ├─ SafetyLimiter + 解析 q/v/a/j 校验
   └─ 1 ms 三次式填充 → RealtimeLoop / AgilebotRealtimeClient → GBT
```

慢线程可以每 N 窗重发一次（demo 用 128 ms 重发、窗口覆盖 512 ms），快层不等
它；只要窗口没被走完，旧窗一直有效（`stale_after_s = 0` 时）。

## 3. 参考合同

### 3.1 数据类型

```cpp
struct NominalState {
    JointPosition position, velocity, acceleration, jerk;  // rad, rad/s, ...
    double time_s;
};
struct NominalWindow {
    std::vector<NominalState> samples;
    double dt;                    // 采样周期，与执行周期一致
    std::uint64_t sequence;       // 每次提交严格 +1
    double source_time_s;         // 生产者单调时钟，邮箱据此算 age
};
```

约定：`samples[k]` 是 `samples[0].time_s + k*dt` 的状态；窗口长度至少覆盖一个
QP 时域，让快层能连续走。

### 3.2 `ReferenceValidator`：合法参考的四个条件

`submitTrackReference()` 进邮箱前先过校验，四类拒绝：

| 类别 | 检查 | 对应 `ReferenceRejectReason` |
| --- | --- | --- |
| 结构 | 非空、`dt>0`、采样时刻均匀落在 dt 网格 | `Empty` / `NonPositiveDt` / `TimeInconsistent` |
| 状态 | q/v/a/j 有限且在各自盒内 | `NonFiniteState` / `PositionOutsideBox` / `VelocityOutsideBox` / `AccelerationOutsideBox` / `JerkOutsideBox` |
| 一致性 | 相邻样本的 Taylor 残差不超过 jerk 盒推出的界（`consistency_scale=1.5`，floor `1e-12`）| `DerivativeInconsistent` |
| 版本 | `sequence` 与 `source_time_s` 相对上一条被接受的窗严格前进 | `SequenceRegression` / `SourceTimeRegression` |

一致性检查是关键：它拒绝"位置列是真的、导数列是装饰"的假状态序列，避免把
一条普通位置轨迹当状态前馈塞进 QP。MIR 原生采样天然满足。

被拒绝的提交**不改邮箱状态**，上一窗继续有效；诊断计数在
`NominalReferenceDiagnostics`，按拒绝原因分开记账。

### 3.3 邮箱：只保留最新

`NominalReferenceMailbox` 与动态障碍位姿邮箱同构：SPSC、`shared_ptr` 传递、
`drain()` 只取最新一窗。生产者连发多窗时，中间未消费的窗记 `dropped`。快层
每窗开头 drain 一次，拿到新窗就从它的第 0 个样本开始走。

## 4. 参考从哪里来

### 4.1 `NominalSource` 接口与合同

```cpp
Result<NominalWindow> planToGoal(command q/v/a, goal, sequence);
```

合同只有一条但最容易被写错：**必须从最后已发 command 状态规划**。名义源不能
从自己上一窗的名义状态续，否则名义与命令两个状态互相追，偏差预算会被自己的
漂移吃光。

### 4.2 `MirNominalSource`：固定目标

内部就是 `mirPlanStates`：固定目标位置，做时间参数化，按控制 dt 均匀采样，
带 `hold_seconds` 静止尾。窗口一次覆盖整段运动，快层顺序走完；中途被打断
（CBF、偏差、fallback）时由调用方从当前 command 状态重规划。

### 4.3 `MirRealtimeSource`：移动信号

目标本身在动时（小球、传送带、伙伴臂末端），用 MIR 的 realtime signal tracker：

```text
track_to(target q/v/a, follower q/v/a, sequence)
  → MIR setRealtimeGoal + update
  → sampleTrajectorySegments(Continuous)
  → NominalWindow
```

关键旋钮（Python `MirRealtimeSourceConfig` 同名）：

| 参数 | 作用 |
| --- | --- |
| `reactiveness` | 目标预测尺度 [0,1]；0 = direct Ruckig 行为（无预测） |
| `look_ahead_cycles` | 预测周期数 |
| `optimized` | `false` = `RealtimeTrackingMode::Fast`；`true` = `Optimized`（固定预算搜索预测时刻） |
| `max_frames` | 每窗保留样本数（demo 32 帧 / 512 ms） |
| `speed_scale` | 时间膨胀，按已缩放 URDF 盒用 1.0 |

跟随器对移动目标有固有滞后：调用方给观测信号加一个相位前馈即可抵消（小球
demo `BALL_LEAD_S = 0.2 s`）。两种模式在同一平滑信号上可能给出同轨迹
（`optimized` 只多花求解时间）；信号更激烈时才会分开。

## 5. 快层如何走参考

### 5.1 QP 里的参考

每个预测结点 $k$ 跟踪 `reference[track_index_ + k - 1]` 的状态，代价从静止
设定点换成名义状态序列：

$$
J=\sum_{k=1}^{N}\Big(
w_t\lVert q_k-q_{r,k}\rVert^2
+w_v\lVert (v_k-v_{r,k})T\rVert^2
+w_a\lVert (a_k-a_{r,k})T\rVert^2\Big)
+\sum_{k=0}^{N-1}w_j\lVert (w_k-j_{r,k})T\rVert^2
+\sum_b\big(w_\xi\xi_b^2+w_{\xi,1}\xi_b\big).
$$

与 SGR 的差别：

- 位置、速度、加速度都相对名义的**偏差**，不是相对一个固定点；
- jerk 项是相对名义 jerk 的偏差，避免把名义的 bang-bang 抹平；
- 终端跟名义自己的 $(v_{r,N},a_{r,N})$，不加"回静止"惩罚。

Track 权重默认 `weight_track_velocity / acceleration / jerk = 5 / 1 / 0.1`
（`weight_tracking` 仍为 100）；CBF 行、盒约束、弦高裕度、屏障松弛与 SGR
完全相同——这也是形式审计 [qp_form_report.md](qp_form_report.md) 的结论：
可调的只有权重与 CBF 行形式，装配骨架不能动。

### 5.2 走一格与着陆

- 每提交一窗，`track_index_++`，下一窗从下一个样本继续；
- 窗口走完（`reference` 剩余不足一个时域）→ 进入 **landing**：
  把窗口末端状态作为固定端点，继续跟踪该端点直到 command 收敛。
  这是正常结束，不是 `Fallback`；
- 名义可以持续刷新：慢线程重发新窗后，快层从新窗第 0 样本重新走。

### 5.3 偏离预算

`nominal_error = max|command − nominal|`（逐轴）。`nominal_error` 超过
`TrackConfig::deviation_budget_rad`（默认 0.05 rad）时，判定该名义在当前
同伦方向不可执行：

- 报告并执行 `FallbackBraking`（用已缓存的备刹推演），等新名义；
- 不继续加大偏差硬追——这是"局部滤波不换边"的边界。

CBF 激活但偏差仍在预算内 = `Deviating`，是滤波在干活，不是故障。

### 5.4 备刹验收：Track 的安全合同

SGR 的安全问题是"能不能停"，Track 的安全问题多一层："**从本窗提交的末端
出发，还存不存在一条刹得住的推演**"。每窗提交前：

1. 取本窗三次式末端 `(q_end, v_end, a_end)`；
2. `StoppableBackup::plan()`：先把当前加速度以 $j_{\max}$ 收到 0，再做
   jerk 受限刹停；推演本身由 `mirPlanStates` 生成；
3. 校验推演样本：有限、四盒内、终止静止、时长不超过 `backup_max_duration_s`；
4. 通过才提交本窗；失败则同窗用 fallback 参考重解并进 `FallbackBraking`。

细节：`start_box_tolerance=1e-3` 容差是给 QP 的求解器容差留的（提交末端可能
在盒外几个 eps，不算状态出域）；`backup_collision_stride` 可选地把推演逐点过
MORA 查询（默认关，MORA 会分配）。这是一次**内近似**验证：通过不代表回退集
完整，但失败一定当作不可用。

### 5.5 1 ms 填充与发送门

QP 给出第一窗常 jerk $w_0$，填充成 16 个 1 ms 点：

$$
q(t)=q_0+v_0t+\tfrac12a_0t^2+\tfrac16w_0t^3,
$$

线上速度/加速度用同一三次式的解析值，不做位置后向差分。发送前
`SafetyLimiter` 与解析 q/v/a/j 校验是执行层最后一道门，与 Regulate 完全共用。

## 6. 状态机

`ReferencePolicy::{Regulate, Track}`（策略）与
`ExecutionState::{Following, Deviating, FallbackBraking, Held}`（执行状态）
正交。`Fallback` 是执行状态，不是第三种参考：制动期间参考策略仍是 `Track`，
制动走完进 `Held`，只有从 command 状态重接续的新窗才能回到 `Following`。

| 状态 | 含义 | 进入条件 | 退出 |
| --- | --- | --- | --- |
| `Following` | 正常跟名义（或 landing 端点） | 无激活 CBF 行或误差为 0 | 偏差/屏障/失败事件 |
| `Deviating` | 屏障激活且命令偏离名义，但仍在预算内 | `active_cbf_rows>0 && nominal_error>0` | 同上 |
| `FallbackBraking` | 执行已验证刹停 | 超偏差预算、备刹失败、过期、参考丢失 | 推演走完 → `Held` |
| `Held` | 无参考，保持当前 command | 制动结束或尚未收到首窗前 | 新窗通过校验并接续 |

`ControlMode`（`Regulate` / `Track` / `Fallback`）只是兼容视图，有损，不表达
"策略 × 状态"两个维度；新代码用 `referencePolicy()` / `executionState()` /
`runtimeStatus()`。

## 7. 调用方编排：没有规划线程

运行时不带规划线程，"走向哪里"由调用方按窗编排，当前主要两种：

**A. 一个 MIR 窗口走一段（`track_realtime.py` / `walkViaChain`）**

```text
plan_to_goal(从 command 状态) → submit_track_reference
loop { compute_step() }
事件驱动重规划：Fallback / slack / 偏差超限 → 从当前 command 状态重规划
```

干净跟踪时一次规划走完，零重规划；被挡时按 `REPLAN_MIN_GAP` 限频重瞄准。

**B. 两臂并发（`dual_arm.py --mode 6d` / `dual_arm_logistics.py`）**

两个 6 轴实例各跑自己的 Track，伙伴臂位姿每窗以"一窗超前"喂进
`set_external_robot_joints`；每个 QP 把伙伴当静态几何（停着时精确，动着时
有界近似）。僵持时调用方插入 hold 打破死锁——这是调度规则，不是控制器行为。
需要真正预测移动伙伴时走 12D 统一 QP。

**C. 移动信号源（`ball_track_demo.py`）**

慢线程每 128 ms 用 `MirRealtimeSource` 重发一窗，三种参考模式
（`ruckig` / `fast` / `optimize`）对比；第二条臂可停在挡路位姿做 CBF A/B。

演示清单：

| 脚本 | 结构 | 用途 |
| --- | --- | --- |
| `example/python/track_realtime.py` | 单臂 + `MirNominalSource` | Track 端到端、事件重规划、diag |
| `example/python/ball_track_demo.py` | 单臂 + `MirRealtimeSource` | 移动信号跟随、三模式对比、挡路 A/B |
| `example/python/rrt_track_pipeline.py` | RRT 链 + 逐点 MIR 窗口 | 慢层路点链 → Track 走行 |
| `example/python/dual_arm.py` | `6d` 双实例 / `12d` 统一 | 双臂交叉，协调/让行 |
| `example/python/dual_arm_logistics.py` | 两个独立 QP + 冻结伙伴 | 并发搬运、死锁打破 |

## 8. 实测

验收（[experiments.md](experiments.md) §18，离线合成墙 / 动态障碍）：

| 场景 | 测量 | 结论 |
| --- | --- | --- |
| 空旷直达 | MIR 参考 464 ms，Track 收敛 672 ms（1.45×） | 有 QP 稳态滞后，回归守 1.6× |
| 擦边（对角墙） | 最小 $h=+18.3$ mm，偏离 46.8 mrad（预算 50） | 无穿透、在预算内 |
| 完全阻挡 | 最小 $h=-0.35$ mm，max slack 0.66 mm，驻留偏离 0.39 rad | 屏障与 1 mm 工程线成立，`Fallback` 信号正确 |
| 动态障碍移开 | 新窗从 command 接续，10 mrad 内恢复，rejoin 拒绝 0 | 恢复链闭环 |

移动目标跟随（[experiments.md](experiments.md) §19，小球 + 挡路臂）：

| 模式 | 追上 [s] | 稳态 TCP [mm] | 说明 |
| --- | ---: | ---: | --- |
| `ruckig`（reactiveness=0） | 1.60 | 4.05 | 稳态最紧，抗挡路最差 |
| `fast` | 0.46 | 15.10 | 预测 6 窗，追上快 |
| `optimize` | 0.46 | 15.10 | 本信号与 fast 同轨迹，仅求解略贵 |

## 9. 边界与未实现

- 没有规划线程：新名义的触发、侧别锁定、停滞换边都在调用方（`walkViaChain`
  式编排），运行时只走当前窗；
- 没有路径进度管理：名义是固定时间轴，不按 $q_r(s)$ + 单调进度 $s(t)$
  调速（RMPCC / scheduled PSF 方向未落地）；
- 名义同伦安全由调用方负责：Track 不会自行换边，被挡就停/等新名义；
- 点云、在线凸分解、IK 入口都不在 Track 层（MORA / 后续 milestone）；
- MIR 不读障碍、不进 QP、不改 `CommandState`；
- SCP CBF 重锚是实验开关，`MpcOutput::min_predicted_h` 在 SCP 下的诊断尚未修
  （见 [qp_form_report.md](qp_form_report.md) §10）。

## 10. 怎么选：Regulate 还是 Track

| 场景 | 选择 | 理由 |
| --- | --- | --- |
| 到点停住、没有时间要求 | `Regulate`（SGR） | 可停目标、换向由 QP 管，链路最短 |
| 视觉/传送带等有时间轴的参考 | `Track` | 需要前馈 v/a 与时间进度 |
| 参考会动态失效（目标被遮挡/移开） | `Track` + `stale_after_s>0` | 过期进 `Fallback`，可重接 |
| 只需要"别撞、能到" | `Regulate` + CBF | Track 的性能收益来自名义质量 |
| 移动伙伴臂共处一室 | `Track` 6d（冻结位姿）/ 12d（统一预测） | 6d 是近似，冲突激烈时用 12D |

## 参考资料

- [team_share.md](team_share.md)：SCM 主线（MPC / SGR / CBF / 发送）
- [trajectory_tracking_visual_guidance.md](trajectory_tracking_visual_guidance.md)：
  Track / Fallback 架构与 MIR 接入合同
- [nominal_trajectory_filter.md](nominal_trajectory_filter.md)：名义轨迹 +
  窗口 QP 滤波的工程展开
- [experiments.md](experiments.md) §18 / §19：Track 验收与跟随实测
- [qp_form_report.md](qp_form_report.md)：窗口 QP 形式审计（哪些能改、哪些不能）
- [tuning.md](tuning.md)：`track.*`、`weight_track_*` 旋钮与症状对照
