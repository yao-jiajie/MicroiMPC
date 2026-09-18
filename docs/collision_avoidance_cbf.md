# 跟踪层 CBF

几何约定与查询。约束行怎么进入 QP（二次规划）、松弛量（slack，允许安全约束被临时突破的惩罚项，正常应为 0）两项、相对阶见 [regulate.md](regulate.md) §8；实测数字见 [experiments.md](experiments.md)。

CBF（控制屏障函数，用来衡量离碰撞还有多少安全余量的函数）只负责局部安全，不负责规划绕行，见 [设计前提](README.md#设计前提)。本文只说明 $h$、$\nabla_q h$、距离查询和安全约束行构造。

## 1. 约定

几何层只交两样：

$$
h(q)=d(q)-d_{\mathrm{safe}},\qquad \nabla_q h=J_v^\top\hat n
$$
$d$ 是有符号最近距离，$\hat n$ 使两体分开，$J_v$ 是运动侧最近点的线速度 Jacobian。单位：$h$ 为米，$\nabla_q h$ 为 m/rad。

静态凸块和动态凸块走同一个 `CollisionQuery`。点云必须先变成凸块，见 [perception.md](perception.md)。

## 2. 查询

`SceneLoader` 读单元 `config.json` → MORA `PlanEnvironment`。`CollisionQuery` 在模型空间位形上：

1. 完整搜索最近距离（`compute_distance_early_exit = false`，即关闭“找到一个结果就提前返回”）。提前返回只能保证找到一对接触，不能保证它是最近接触对，因此不能用来构造 CBF。
2. 最近点 + 法向 → 点 Jacobian → $\nabla_q h$。
3. 每 link / 工具组 top-K；新对必须更近才替换（迟滞）。
4. $|\nabla h|$ 过小的行 `active=false`（转轴附近，关节推不动）。

环境 $d_{\mathrm{safe}}$ 只在 `CollisionQuery::Config::safe_distance_m`。自碰撞永远扣 `kSelfCollisionSafeDistanceM`（1 mm）。不要在 `CbfConfig` 里再扣一次。

当前单元（56 个静态凸块 + 4 个法兰工具）完整查询约 0.7 ms / 位形。不做 ESDF、不做球集当实时控制层（快层）的主要表示。

静态凸块按设备 URDF 里声明的 `<convex>` 片段加载（与 planning 一致），不是扫 `collision/` 目录，也不用单个 `_cvx` 凸包。C12A 机台目录里有 32 个片段、URDF 只声明 2 个；另外 30 个包住机座，扫目录时零位穿透、CBF 不可行，才曾经默认排除该设备。现在按声明加载，机台无需排除。工具同样用声明片段（`kMixGroup`）挂在法兰上，参与碰撞。

`DetectCollision` 会分配，实时路径预分配见 [mora_todo.md](mora_todo.md) §4.5、[threads.md](threads.md)。

## 3. 制动裕度

`CbfConstraintBuilder::brakeAwareMargin` 把接近速度扣进余量，QP 看到 $\tilde h$：

$$
\tilde h = h - \frac{\max(0,v_n)^2}{2a_n^{\mathrm{eff}}} - \max(0,v_n)\,\tau_{\mathrm{delay}}
$$

- $v_n=-\nabla h^\top v^{\mathrm{cmd}}$。离开或相切不扣。
- $a_n^{\mathrm{eff}}=a_{\min}\,|\nabla h|$：各轴 $a_{\max}$ 的最小者投影到 $\nabla h$。
- $\tau_{\mathrm{delay}}$ 默认 0。标定：开反馈跑一次 Regulate，`RealtimeLoopResult::servo_delay_s` 是 sent 样本与 servo 历史的交叉相关延迟（同一线时间轴），把该值填进 `CbfConfig::brake_delay_s`；未标定前不扣延迟行程。

`finalize` 改写 $h\leftarrow\tilde h$，丢掉退化梯度，按余量排序，最多保留 `max_rows` 行（默认 12）。

为什么要扣（相对阶 3）见 [regulate.md](regulate.md) §8.4。

## 4. 在运行时里

```text
loadScene() 在启动阶段调用一次
  → CollisionQuery::queryCbfRows(q_cmd)
  → CbfConstraintBuilder::finalize
  → PositionMpc::compute(..., rows)
```

`CbfConfig::enabled=true` 但未 `loadScene()` 时，`computeStep()` 拒绝。当前已支持预注册、固定形状动态障碍的位姿帧；动态拓扑和点云场景实现后将改读不可变的凸块快照（某一时刻场景数据的完整副本），CBF 公式不变。

动态闭环演示运行 `python3 example/python/dynamic_obstacle_cbf.py --shape sphere`。脚本按控制时间提交固定形状障碍，运行真实 `RealtimeLoop + RecordingTransport`，再把实际命令和同源障碍帧交给 scene_viz。scene_viz 把机械臂路径和按同一索引重采样的完整障碍快照组装成 MORA `PathVisualizationTrack`；MORA 左/右键逐帧切换，机器人和障碍节点在同一次索引切换中原子更新。viewer 不提供 Live 流或自动播放，只显示已经算完的结果，不参与 CBF 决策。

直连 P2P 的实测结论：CBF 能阻止参考继续穿入障碍，但不会规划绕行，见 [experiments.md](experiments.md) 第 10 节。

## 5. 梯度、分段光滑、对向

$\nabla_q h=J_v^\top\hat n$ 是用链式法则组合出来的，不是碰撞库求导。每个分量：只动第 $j$ 轴单位角，间隙大约变多少米。它是局部灵敏度，只在「最近特征归属不变」的邻域内是真梯度。

$$
d(q)=\min_i d_i(q)
$$
值连续，梯度可以跳（换对 / 换面）。这不是噪声：位形动一点点，方向可以折几十度，热启动（把上一窗口的解作为本窗口初值）失效，松弛量被用来吸收前后不一致。迟滞（时间连续层）已有；对与对之间的切换是当前主要的余量消耗；单对内部换面的代价更大，还没做。

**对向。** $\nabla h_2\approx-\alpha\nabla h_1$（夹持、门框、自碰与环境对拉）时，软最小会把梯度抵消成接近 0，看起来像没有约束。必须分行保留，不能合成。实时层的正确行为是分行保留 + 各自使用松弛量 + 允许停住；持续对向且进度为零时，交给负责选择绕行方向的层。不要只留更近的一侧（窄通道会紧贴另一侧）。目标位形自身间隙小于 $d_{\mathrm{safe}}$ 时控制律无解，改点位或夹具。

对向与停滞已实现在线检测：`hasOpposingActiveRows` → `ControlStepResult::opposing_rows`，命令保持不变（$v\approx 0$ 且 $a\approx 0$）且远离目标 → `SegmentDiagnostics::stalled`，每个窗口记录到 TRACE 日志；`RealtimeLoopResult::saw_opposing` / `stalled_segments` 是负责选择绕行方向的层的触发信号。

**已实现的接触对平滑。** `CbfConfig::soft_min_temperature_m>0` 时，同一 link 的非对向接触对使用 log-sum-exp soft-min 聚合；默认值为 0，即关闭。聚合值不大于真实最小值，因而偏保守；对向关系在聚合前检测，对向行始终分行保留。16×16（16 个预测点 × 16 ms 窗长）参数扫描没有观察到稳定收益，因此当前不默认启用。

**仍未实现的局部增强：**

- 薄板 / 凹角：对已激活接触对做反向查询并取较小值。
- 同一接触对内部的换面平滑。

任何光滑值都必须说明误差方向和上界；可能偏乐观时应从余量中扣除。真实距离进入日志，光滑值只参与优化。让函数可导改善的只是局部线性化，不能替代绕行方向的切换。球集在本单元不可行：作业点自身间隙只有毫米，额外外包会把目标推出安全集。
