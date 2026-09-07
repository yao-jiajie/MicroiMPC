# 跟踪层 CBF

几何合同与查询。行怎么进 QP、松弛两项、相对阶见 [regulate.md](regulate.md) §8；实测数字见 [experiments.md](experiments.md)。

**前提（默认已知，不需要实验验证）：局部梯度没有全局视野。** CBF 是局部机制：它保证不撞、不保证到达，也看穿不了障碍。这不是需要实验去验证的假设，而是设计前提；全局绕行只在专门设计的机制（RRT 慢层 / 规划层）里。本文只约定局部行为：$h$ 与 $\nabla_q h$ 的合同、查询、行构造。

## 1. 合同

几何层只交两样：

$$
h(q)=d(q)-d_{\mathrm{safe}},\qquad \nabla_q h=J_v^\top\hat n
$$
$d$ 是有符号最近距离，$\hat n$ 使两体分开，$J_v$ 是运动侧见证点的线速度 Jacobian。单位：$h$ 为米，$\nabla_q h$ 为 m/rad。

静态凸块和动态凸块走同一个 `CollisionQuery`。点云必须先变成凸块，见 [perception.md](perception.md)。

## 2. 查询

`SceneLoader` 读单元 `config.json` → MORA `PlanEnvironment`。`CollisionQuery` 在模型空间位形上：

1. 穷举距离（`compute_distance_early_exit = false`）。early-exit 给的不是最近对，不能建 CBF。
2. 见证点 + 法向 → 点 Jacobian → $\nabla_q h$。
3. 每 link / 工具组 top-K；新对必须更近才替换（迟滞）。
4. $|\nabla h|$ 过小的行 `active=false`（转轴附近，关节推不动）。

环境 $d_{\mathrm{safe}}$ 只在 `CollisionQuery::Config::safe_distance_m`。自碰撞永远扣 `kSelfCollisionSafeDistanceM`（1 mm）。不要在 `CbfConfig` 里再扣一次。

当前单元（56 个静态凸块 + 4 个法兰工具）完整查询约 0.7 ms / 位形。不做 ESDF、不做球集当快层主表示。

静态凸块按设备 URDF 里声明的 `<convex>` 片段加载（与 planning 一致），不是扫 `collision/` 目录，也不用单个 `_cvx` 壳。C12A 机台目录里有 32 个片段、URDF 只声明 2 个；另外 30 个包住机座，扫目录时零位穿透、CBF 不可行，才曾经默认排除该设备。现在按声明加载，机台无需排除。工具同样用声明片段（`kMixGroup`）挂在法兰上，参与碰撞。

`DetectCollision` 会分配，热路径预分配见 [mora_todo.md](mora_todo.md) §4.5、[threads.md](threads.md)。

## 3. 制动裕度

`CbfConstraintBuilder::brakeAwareMargin` 把接近速度扣进余量，QP 看到 $\tilde h$：

$$
\tilde h = h - \frac{\max(0,v_n)^2}{2a_n^{\mathrm{eff}}} - \max(0,v_n)\,\tau_{\mathrm{delay}}
$$

- $v_n=-\nabla h^\top v^{\mathrm{cmd}}$。离开或相切不扣。
- $a_n^{\mathrm{eff}}=a_{\min}\,|\nabla h|$：各轴 $a_{\max}$ 的最小者投影到 $\nabla h$。
- $\tau_{\mathrm{delay}}$ 默认 50 ms。标定：开反馈跑一次 Regulate，`RealtimeLoopResult::servo_delay_s` 是 sent 样本与 servo 历史的交叉相关延迟（同一线时间轴），把该值填进 `CbfConfig::brake_delay_s`；标定前它只是余量。

`finalize` 改写 $h\leftarrow\tilde h$，丢掉退化梯度，按余量排序，截到 `max_rows`（默认 12）。

为什么要扣（相对阶 3）见 [regulate.md](regulate.md) §8.4。

## 4. 在 runtime 里

```text
loadScene() 一次（今天）
  → CollisionQuery::queryCbfRows(q_cmd)
  → CbfConstraintBuilder::finalize
  → PositionMpc::compute(..., rows)
```

`CbfConfig::enabled=true` 但未 `loadScene()`，`computeStep()` 拒绝。动态障碍落地后读当前凸块快照，公式不变。

动态闭环演示运行 `python3 example/python/dynamic_obstacle_cbf.py --shape sphere`。脚本按控制时间提交固定形状障碍，运行真实 `RealtimeLoop + RecordingTransport`，再把实际命令和同源障碍帧交给 scene_viz。scene_viz 把机械臂路径和按同一索引重采样的完整障碍快照组装成 MORA `PathVisualizationTrack`；MORA 左/右键逐帧切换，机器人和障碍节点在同一次索引切换中原子更新。viewer 不提供 Live 流或自动播放，只显示已经算完的结果，不参与 CBF 决策。

直连 P2P 的实测结论：CBF 能守住故意穿障的参考，但不会绕，见 [experiments.md](experiments.md) §10。

## 5. 梯度、分段光滑、对向

$\nabla_q h=J_v^\top\hat n$ 是链式法则拼的，不是碰撞库求导。每个分量：只动第 $j$ 轴单位角，间隙大约变多少米。它是局部灵敏度，只在「最近特征归属不变」的邻域内是真梯度。

$$
d(q)=\min_i d_i(q)
$$
值连续，梯度可以跳（换对 / 换面）。这不是噪声：位形动一点点，方向可以折几十度，热启动失效，松弛被用来吸收前后不一致。迟滞（时间连续层）已有；对与对之间的切换是当前主要余量消耗；单对内部换面更贵，没做。

**对向。** $\nabla h_2\approx-\alpha\nabla h_1$（夹持、门框、自碰与环境对拉）时，软最小会把梯度抵消成接近 0，看起来像没有约束。必须分行保留，不能合成。快层正确行为是分行 + 各自松弛 + 允许停住；持续对向且进度为零，交给换边层。不要只留更近的一侧（窄通道会贴死另一侧）。目标位形自身间隙小于 $d_{\mathrm{safe}}$ 时控制律无解，改点位或夹具。

对向与停滞已在线上检测：`hasOpposingActiveRows` → `ControlStepResult::opposing_rows`，命令冻结（$v\approx 0$ 且 $a\approx 0$）且远离目标 → `SegmentDiagnostics::stalled`，逐窗进 TRACE；`RealtimeLoopResult::saw_opposing` / `stalled_segments` 是换边层的触发信号。

**未做的局部增强**（不动底层查询，只作用在已激活的几对上）：

- 软最小 $h=\mathrm{softmin}_\kappa\{h_i\}$，$\kappa\sim 200\,\mathrm{m}^{-1}$（相差 5 mm 大致对半分权）。软最小恒小于最小值，偏保守。对向簇内不要聚合。
- 薄板 / 凹角：已激活对再做一次反向查询，取小。
- 任何光滑值必须带误差符号与上界；可能乐观时从余量扣除。真距离进日志，光滑值只进优化。
- 不要为可导重建全局解析管线，也不要对全部几何逐点求值。可导改善线性化，不替代换边。球集在本单元不可行：作业点自身间隙只有毫米，再外包会把目标推出安全集。
