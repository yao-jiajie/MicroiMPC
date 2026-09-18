# MORA TODO：手眼协同要环境做什么

给 **cpp_mora**（即 MORA，负责运动学、逆解和碰撞检测的库）的缺口清单。本库实现的是关节空间跟踪；环境整条链归 MORA。本库使用的约定见 [perception.md](perception.md)，线程边界见 [threads.md](threads.md)，整体实现顺序见 [roadmap.md](roadmap.md)。

MicroiMPC 不实现点云、凸分解、第二份场景图。实时控制层（快层）只要凸块上的最近对：

$$
h(q)=d(q)-d_{\mathrm{safe}},\qquad \nabla_q h=J_v^\top\hat n
$$
$\nabla_q h$ 由本库用 MORA 的点 Jacobian 组合得到。MORA **不必**交 $\partial d/\partial q$。

## 1. 职责

```text
调用方 / 相机
        │  世界系点云或深度帧
        ▼
┌────────────── MORA ─────────────────────────────┐
│ 滤波、去机器人自身、分割                          │
│ 在线凸分解 → 若干 ConvexShape                     │
│ 命名动态层：ReplaceSource("camera", hulls)        │
│ 原子快照：读者拿到固定的 PlanEnvironment           │
│ IK：笛卡尔 → 关节（种子 = 当前命令）               │
└──────────────────────┬──────────────────────────┘
                       │ 快照 + IK 结果
                       ▼
               setGoal / CollisionQuery / QP     ← MicroiMPC（QP 即二次规划）
```

| | MORA | MicroiMPC |
| --- | --- | --- |
| 静态单元 CAD / URDF 凸包 | `PlanEnvironment::LoadFromFile` | `SceneLoader` 只读进来 |
| 笛卡尔 → 关节（IK，逆解） | `ComputeClosestIK` 等（C12A 已有单测） | 运行时还未接入 `setCartesianGoal` |
| $d$、最近点、法向 | `DetectCollision`（必须 `early_exit=false`） | 组合出 $h$ 与 $\nabla_q h$ |
| $\partial d/\partial q$ | 不做 | 本库用点 Jacobian |
| 点云占用 | PLY / `Matrix3Xd` → **OcTree** | **不能**当 CBF（控制屏障函数，用来衡量离碰撞还有多少安全余量的函数）几何 |
| 在线凸分解 | **没有**（VHACD 已从 C++ 拿掉） | 不做 |
| 动态层原子替换 / 读者快照（某一时刻场景数据的完整副本） | 只有 `Add`/`Remove`/`SetTransform` | 不做第二份场景 |

OcTree 距离的法向是体素伪影。点云必须先变成凸块，再走和 CAD 凸块同一条穷举最近对。

## 2. 已有、可直接用

| 能力 | API | 备注 |
| --- | --- | --- |
| C12A IK | `ComputeIK` / `ComputeClosestIK` / `ComputeIKWithTolerance` / `ComputeIKWithOrientationConstraint` | `utest/robot/test_robot_kinematics.cpp` 有 C12A |
| FK（正运动学）/ 点 Jacobian | `ComputeFK` / `ComputeJacobian` | 本库 CBF 已在用 |
| 场景装载 | `PlanEnvironment::LoadFromFile` | 静态 CNC 单元 |
| 运行时物体 | `AddObject` / `RemoveObject` / `SetTransform` | 改**形状**只能删再建 |
| 距离 + 接触 | `DetectCollision` + `Contact::{nearest_point,normal,min_distance}` | CBF 必须关闭 early-exit（提前返回） |
| 并行克隆 | `Clone` / `ParallelClone` | 给规划并行，不是动态层读者快照 |
| 点云碰撞 | `PointCloud` → octomap OcTree | 占用 / 布尔碰撞，不当 CBF |
| 单凸包 / 扫掠凸包 | URDF `_cvx.stl`、Qhull swept hull | 不是感知多凸块分解 |
| 绕行方向规划 | RRT-Connect（一种采样式路径规划方法）、经验库、路图 | 后做；实时层不会规划绕行 |

## 3. 没有、会挡路

- `UpdateObject` / 原位点云 `SetPoints`
- C++ 在线多凸块分解（VHACD / COACD 不在 core）
- 点云 → `ConvexShape` 管线
- 命名动态层（`camera` 热替换、不碰静态 CAD）
- 写线程与读线程之间的原子环境快照
- 预分配的 `DetectCollision` 工作区
- 相机 / 深度实时接入、手眼标定（外参可留在调用方）

### 3.1 0.1.0 的位姿更新不被这些缺口阻塞

0.1.0 不处理点云，也不增删或改变障碍形状，只更新启动时已有对象的世界位姿。现有 MORA 已足够：`ObjectsBase::SetTransform()` 更新 FCL transform/AABB 并标记对象 dirty，下一次 `DetectCollision()` 会先执行 `CollisionChecker::Update()` 刷新 broadphase。

并发上仍不能从慢线程直接改实时层的环境。MicroiMPC 的做法是慢线程只发布普通位姿帧，由独占 `PlanEnvironment` 的 16 ms 实时线程在窗口开始时调用 `SetTransform()`。因此 0.1.0 不要求 `ReplaceSource`、读者快照或在线凸分解；这些仍是后续点云版本的 P0。

可视化不是同一种能力。MORA 已提供 `PathVisualizationTrack`：viewer 启动前接收机器人路径和逐索引完整障碍快照，Left/Right 原子切换机器人与障碍。它不提供 Live buffer、后台 producer 或自动播放，也不跨线程读取实时层的 `PlanEnvironment`。当前 tracked loader 不登记 `ObjectGroup` 组节点，因此复杂动态设备的整组点动仍需 MORA 补 group-level tracked node；MIM 合成 box/sphere 使用直接命名对象。

## 4. TODO

### P0 — 没有这些，动态障碍接不上

#### 4.1 在线凸分解（C++ core）

| 项 | 约定 |
| --- | --- |
| 输入 | 世界系点云（`Eigen::Matrix3Xd` 或已有 `PointCloud`） |
| 输出 | 若干 `ConvexShape` / 凸 `MeshObject`（每个点簇多块，不是一个外包凸包） |
| 碰撞 | 进 FCL `Convex`，能执行穷举最近对，和 CAD 凸块同一路径 |
| 预算 | 几十到几百 ms，感知线程，允许分配 |
| 不要 | 用 OcTree 当 CBF 输出；只开放 Python COACD / VHACD |

先用离线 PLY 实现「分解 → 距离查询」这条流程，再接实时点云。

#### 4.2 命名动态层

静态 CAD 一次 `LoadFromFile`，之后不被相机帧覆盖。

```text
ReplaceSource("camera", hulls)   // 原子替换这一路来源
ClearSource("camera")
```

现在改形状只能 `Remove` + `Add`，查询中途会新旧混叠。

#### 4.3 读者快照

分解线程写下一帧，实时层 16 ms 窗口读上一帧。需要双缓冲或克隆出一份**固定不变**的 `PlanEnvironment`。`DetectCollision` 不能和 `Add`/`Remove` 争抢同一棵 FCL 树。`ParallelClone` 是给规划并行用的，要单独约定：「动态层替换后，读者拿到的是完整快照」。线程约定见 [threads.md](threads.md) §6。

### P1 — 查询要配得上 CBF

#### 4.4 动态障碍强制走凸块距离

标了 `camera` 的几何，`calculate_distance + contacts` 必须在 Convex 上计算。OcTree 可以留作粗占用 / 规划布尔碰撞，但要能关闭「用 octree 当最近对」。

#### 4.5 `DetectCollision` 少分配

本库每个窗口都调用，现在会分配内存。16 ms 预算里完整查询约 0.7 ms 是计算时间，malloc 会造成耗时抖动。要预分配 contact 缓冲、可复用的 distance request。

#### 4.6 C12A IK 约定（能力已有，差约定）

- 种子 = 调用方给的参考关节（本库传**当前命令**，不是伺服）
- 失败返回 `IKStatus`，不要偷偷给一组离种子很远的解
- `ComputeClosestIK(..., continuous=false)` 必须落在关节盒内

本库 `setCartesianGoal` 只包这一层，不重写 IK。

### P2 — 点云怎么进 MORA

相机驱动可以仍在外面。手眼标定可以仍在调用方。

#### 4.7 世界系点云入口

`IngestPointCloud(source_id, points, T_world)` 或原位 `SetPoints`。现在构造后不能改点，每帧只能新建 `PointCloudObject`。

#### 4.8 去机器人自身

分解前用当前 $q$ 把臂 / 工具占用的点去掉，否则凸包会包住自己。MORA 已有机器人碰撞体，这步放环境侧。

#### 4.9 深度帧 + 外参（增强，不当 P0）

MORA 至少收「已经变到世界系的点」。若把深度帧和相机外参也收进来，当增强。

### P3 — 以后

- 增量分解（只更新发生变化的那几块）
- 动态层变化后的 RRT / 经验库修复（用于选择绕行方向）
- 感知驱动的自动重规划循环

## 5. 不要做

| 不要 | 原因 |
| --- | --- |
| 在 MORA 里算 $\partial d/\partial q$ | 本库已有 $J_v^\top n$ |
| 把点云 OcTree 当 CBF 主几何 | 法向不稳定 |
| 在 MicroiMPC 再实现凸分解 / 场景图 | 环境归 MORA |
| 用 `Remove`+`Add` 当作热更新 | 查询会看到新旧混叠 |

查询 / IK 里的线程与并行要求（不擅自开线程池、不按调用方传入的 `pthread_t` 跑查询）见 [threads.md](threads.md) §6。

## 6. 本库等接口之后做什么

| MORA 交付 | 本库改动 |
| --- | --- |
| `ReplaceSource` + 快照指针 | `CollisionQuery` 读快照，不再假定 `loadScene` 一次调用后就永远有效 |
| C++ 凸分解 + 凸块距离 | CBF 安全约束行的公式不变 |
| 约定好的 C12A IK | `setCartesianGoal` → `setGoal` |
| 预分配查询 | 16 ms 窗口里减少抖动 |
